#ifndef COLOR_OBJECT_SEARCH__MOUSE_BALL_SPAWNER_PLUGIN_HPP_
#define COLOR_OBJECT_SEARCH__MOUSE_BALL_SPAWNER_PLUGIN_HPP_

#include <string>

#include <ignition/math/Vector2.hh>
#include <gazebo/common/MouseEvent.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/gui/GuiPlugin.hh>

#ifndef Q_MOC_RUN
#include <gazebo/transport/transport.hh>
#endif

class QLabel;
class QPushButton;

namespace gazebo
{
/// \brief Gazebo GUI plugin that lets users add a red ball by clicking in the 3D world.
class GZ_PLUGIN_VISIBLE MouseBallSpawnerPlugin : public GUIPlugin
{
  Q_OBJECT

public:
  MouseBallSpawnerPlugin();
  ~MouseBallSpawnerPlugin() override;

  void Load(sdf::ElementPtr _elem) override;

private slots:
  void OnToggleMode(bool _checked);
  void OnClearBall();
  void SetStatusText(const QString &_text);

private:
  bool OnMousePress(const common::MouseEvent &_event);
  bool OnMouseRelease(const common::MouseEvent &_event);
  void SpawnBallAt(double _x, double _y);
  void DeleteModelByName(const std::string &_name);
  void UpdateToggleAppearance();

  transport::NodePtr gzNode_;
  transport::PublisherPtr factoryPub_;
  transport::PublisherPtr requestPub_;

  QPushButton *toggleButton_ = nullptr;
  QPushButton *clearButton_ = nullptr;
  QLabel *statusLabel_ = nullptr;

  bool spawnModeActive_ = true;
  bool leftPressed_ = false;
  ignition::math::Vector2i pressPos_;

  double ballRadius_ = 0.10;
  std::string modelPrefix_ = "red_ball";
  std::string lastSpawnedName_;
  unsigned int spawnCounter_ = 0;
};
}  // namespace gazebo

#endif  // COLOR_OBJECT_SEARCH__MOUSE_BALL_SPAWNER_PLUGIN_HPP_
