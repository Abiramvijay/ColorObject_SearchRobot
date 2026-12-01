"""Random red ball spawner for Gazebo Classic using map clearance checks."""

import random
import time
from typing import Optional, Tuple

from gazebo_msgs.srv import DeleteEntity, GetModelList, SpawnEntity
from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
import tf2_ros

from color_object_search.map_utils import OccupancyMap


RED_BALL_SDF_TEMPLATE = """<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="ball_link">
      <collision name="collision">
        <geometry>
          <sphere>
            <radius>{radius:.4f}</radius>
          </sphere>
        </geometry>
      </collision>
      <visual name="visual">
        <geometry>
          <sphere>
            <radius>{radius:.4f}</radius>
          </sphere>
        </geometry>
        <material>
          <ambient>1 0 0 1</ambient>
          <diffuse>1 0 0 1</diffuse>
          <specular>0.2 0.2 0.2 1</specular>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""


def wait_for_future(node: Node, future, timeout_sec: float = 10.0) -> bool:
    """Spin a node until a ROS 2 future completes or times out."""
    deadline = time.monotonic() + timeout_sec
    while rclpy.ok() and not future.done():
        if time.monotonic() >= deadline:
            return False
        rclpy.spin_once(node, timeout_sec=0.05)
    return future.done()


def pick_random_ball_xy(
    occ_map: OccupancyMap,
    robot_xy: Tuple[float, float] = (-2.0, -0.5),
    min_obstacle_clearance: float = 0.40,
    min_robot_distance: float = 0.90,
    seed: Optional[int] = None,
) -> Optional[Tuple[float, float]]:
    """Sample a random valid (x, y) position in free map space."""
    candidates = occ_map.candidate_points(
        min_clearance=min_obstacle_clearance,
        exclude_point=robot_xy,
        min_exclude_dist=min_robot_distance,
    )
    if not candidates:
        candidates = occ_map.candidate_points(
            min_clearance=0.28,
            exclude_point=robot_xy,
            min_exclude_dist=0.60,
        )
    if not candidates:
        return None
    rng = random.Random(seed)
    return rng.choice(candidates)


def build_ball_spawn_request(
    bx: float,
    by: float,
    entity_name: str = 'red_ball',
    ball_radius: float = 0.10,
) -> SpawnEntity.Request:
    """Create a Gazebo SpawnEntity request for the red sphere."""
    req = SpawnEntity.Request()
    req.name = entity_name
    req.xml = RED_BALL_SDF_TEMPLATE.format(name=entity_name, radius=ball_radius)
    req.reference_frame = 'world'
    req.initial_pose.position.x = float(bx)
    req.initial_pose.position.y = float(by)
    req.initial_pose.position.z = float(ball_radius)
    req.initial_pose.orientation.w = 1.0
    return req


def spawn_random_red_ball(
    node: Node,
    occ_map: OccupancyMap,
    robot_xy: Tuple[float, float] = (-2.0, -0.5),
    entity_name: str = 'red_ball',
    ball_radius: float = 0.10,
    min_obstacle_clearance: float = 0.40,
    min_robot_distance: float = 0.90,
    seed: Optional[int] = None,
) -> Optional[Tuple[float, float]]:
    """Delete any previous ball entity and spawn a red ball at a random free spot."""
    get_models_cli = node.create_client(GetModelList, '/get_model_list')
    delete_cli = node.create_client(DeleteEntity, '/delete_entity')
    spawn_cli = node.create_client(SpawnEntity, '/spawn_entity')

    if not spawn_cli.wait_for_service(timeout_sec=15.0):
        node.get_logger().error('/spawn_entity service not available')
        return None

    # Remove an existing ball if one is already in the world.
    if get_models_cli.wait_for_service(timeout_sec=5.0):
        list_future = get_models_cli.call_async(GetModelList.Request())
        if wait_for_future(node, list_future, timeout_sec=5.0):
            res = list_future.result()
            if res is not None and entity_name in res.model_names:
                if delete_cli.wait_for_service(timeout_sec=5.0):
                    del_req = DeleteEntity.Request()
                    del_req.name = entity_name
                    del_future = delete_cli.call_async(del_req)
                    wait_for_future(node, del_future, timeout_sec=5.0)
                    node.get_logger().info(f'Removed existing "{entity_name}" model')

    coords = pick_random_ball_xy(
        occ_map=occ_map,
        robot_xy=robot_xy,
        min_obstacle_clearance=min_obstacle_clearance,
        min_robot_distance=min_robot_distance,
        seed=seed,
    )
    if coords is None:
        node.get_logger().error('No valid free-space positions found in map')
        return None

    bx, by = coords
    spawn_req = build_ball_spawn_request(
        bx, by, entity_name=entity_name, ball_radius=ball_radius
    )

    spawn_future = spawn_cli.call_async(spawn_req)
    if not wait_for_future(node, spawn_future, timeout_sec=10.0):
        node.get_logger().error('Timed out waiting for /spawn_entity response')
        return None

    spawn_res = spawn_future.result()
    if spawn_res is None or not spawn_res.success:
        msg = spawn_res.status_message if spawn_res else 'null response'
        node.get_logger().error(f'Failed to spawn {entity_name}: {msg}')
        return None

    node.get_logger().info(
        f'Spawned "{entity_name}" at map coordinates ({bx:.3f}, {by:.3f}, {ball_radius:.2f}) '
        f'[clearance={occ_map.clearance_at(bx, by):.2f} m]'
    )
    return bx, by


class BallSpawnerNode(Node):
    """Standalone ROS 2 node that spawns a red ball at a random valid map pose."""

    def __init__(self):
        super().__init__('ball_spawner')
        self.declare_parameter('map_yaml', '')
        self.declare_parameter('entity_name', 'red_ball')
        self.declare_parameter('ball_radius', 0.10)
        self.declare_parameter('min_obstacle_clearance', 0.40)
        self.declare_parameter('min_robot_distance', 0.90)
        self.declare_parameter('fallback_robot_x', -2.0)
        self.declare_parameter('fallback_robot_y', -0.5)
        self.declare_parameter('seed', -1)

        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.pose_pub = self.create_publisher(
            PointStamped, '/spawned_ball_pose', latched_qos
        )
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def _get_robot_xy(self) -> Tuple[float, float]:
        """Try reading robot pose from TF map->base_footprint, else fallback."""
        for _ in range(10):
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                tf_msg = self.tf_buffer.lookup_transform(
                    'map',
                    'base_footprint',
                    rclpy.time.Time(),
                    timeout=Duration(seconds=0.1),
                )
                return (
                    tf_msg.transform.translation.x,
                    tf_msg.transform.translation.y,
                )
            except Exception:
                pass
        return (
            float(self.get_parameter('fallback_robot_x').value),
            float(self.get_parameter('fallback_robot_y').value),
        )

    def run(self) -> int:
        """Spawn the red ball once and publish its ground-truth map pose."""
        map_yaml = str(self.get_parameter('map_yaml').value)
        occ_map = OccupancyMap(map_yaml if map_yaml else None)
        robot_xy = self._get_robot_xy()

        seed_param = int(self.get_parameter('seed').value)
        seed = None if seed_param < 0 else seed_param
        radius = float(self.get_parameter('ball_radius').value)

        coords = spawn_random_red_ball(
            self,
            occ_map=occ_map,
            robot_xy=robot_xy,
            entity_name=str(self.get_parameter('entity_name').value),
            ball_radius=radius,
            min_obstacle_clearance=float(
                self.get_parameter('min_obstacle_clearance').value
            ),
            min_robot_distance=float(
                self.get_parameter('min_robot_distance').value
            ),
            seed=seed,
        )
        if coords is None:
            return 1

        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.point.x = coords[0]
        msg.point.y = coords[1]
        msg.point.z = radius
        self.pose_pub.publish(msg)
        return 0


def main(args=None):
    rclpy.init(args=args)
    node = BallSpawnerNode()
    exit_code = 0
    try:
        exit_code = node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(exit_code)


if __name__ == '__main__':
    main()
