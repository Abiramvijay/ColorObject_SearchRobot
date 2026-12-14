#include "color_object_search/mouse_ball_spawner_plugin.hpp"

#include <cmath>
#include <iomanip>
#include <sstream>

#include <ignition/math/Plane.hh>
#include <ignition/math/Pose3.hh>
#include <ignition/math/Vector3.hh>
#include <gazebo/gui/GuiIface.hh>
#include <gazebo/gui/MouseEventHandler.hh>
#include <gazebo/msgs/msgs.hh>
#include <gazebo/rendering/UserCamera.hh>

#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QMetaObject>
#include <QPushButton>
#include <QVBoxLayout>

namespace gazebo
{

GZ_REGISTER_GUI_PLUGIN(MouseBallSpawnerPlugin)

MouseBallSpawnerPlugin::MouseBallSpawnerPlugin()
: GUIPlugin()
{
  this->setAttribute(Qt::WA_NoMousePropagation, true);

  auto *mainLayout = new QVBoxLayout(this);
  mainLayout->setContentsMargins(0, 0, 0, 0);

  auto *frame = new QFrame(this);
  frame->setStyleSheet(
    "QFrame {"
    "  background-color: rgba(24, 28, 34, 215);"
    "  border: 1px solid rgba(255, 255, 255, 45);"
    "  border-radius: 6px;"
    "}"
    "QLabel {"
    "  color: #e6edf3;"
    "  background: transparent;"
    "  border: none;"
    "  font-size: 11px;"
    "}"
    "QPushButton {"
    "  border-radius: 4px;"
    "  padding: 5px 10px;"
    "  font-size: 11px;"
    "  font-weight: bold;"
    "}"
  );

  auto *frameLayout = new QVBoxLayout(frame);
  frameLayout->setContentsMargins(8, 8, 8, 8);
  frameLayout->setSpacing(6);

  auto *buttonRow = new QHBoxLayout();
  buttonRow->setSpacing(6);

  this->toggleButton_ = new QPushButton(frame);
  this->toggleButton_->setCheckable(true);
  this->toggleButton_->setChecked(this->spawnModeActive_);
  this->connect(
    this->toggleButton_, SIGNAL(toggled(bool)),
    this, SLOT(OnToggleMode(bool)));

  this->clearButton_ = new QPushButton("Clear", frame);
  this->clearButton_->setStyleSheet(
    "QPushButton { background-color: #3a3f4b; color: #f0f6fc; border: 1px solid #555c6b; }"
    "QPushButton:hover { background-color: #4b5262; }"
  );
  this->connect(
    this->clearButton_, SIGNAL(clicked()),
    this, SLOT(OnClearBall()));

  buttonRow->addWidget(this->toggleButton_);
  buttonRow->addWidget(this->clearButton_);

  this->statusLabel_ = new QLabel(
    "Left-click floor (or Ctrl+Click) to add red ball", frame);
  this->statusLabel_->setWordWrap(true);

  frameLayout->addLayout(buttonRow);
  frameLayout->addWidget(this->statusLabel_);
  mainLayout->addWidget(frame);

  this->UpdateToggleAppearance();
  this->setMinimumWidth(295);
  this->move(10, 10);
  this->adjustSize();
}

MouseBallSpawnerPlugin::~MouseBallSpawnerPlugin()
{
  gui::MouseEventHandler::Instance()->RemovePressFilter("mouse_ball_spawner");
  gui::MouseEventHandler::Instance()->RemoveReleaseFilter("mouse_ball_spawner");
  if (this->gzNode_) {
    this->gzNode_->Fini();
  }
}

void MouseBallSpawnerPlugin::Load(sdf::ElementPtr _elem)
{
  if (_elem) {
    if (_elem->HasElement("ball_radius")) {
      this->ballRadius_ = _elem->Get<double>("ball_radius");
    }
    if (_elem->HasElement("model_prefix")) {
      this->modelPrefix_ = _elem->Get<std::string>("model_prefix");
    }
  }

  this->gzNode_ = transport::NodePtr(new transport::Node());
  this->gzNode_->Init();
  this->factoryPub_ = this->gzNode_->Advertise<msgs::Factory>("~/factory");
  this->requestPub_ = this->gzNode_->Advertise<msgs::Request>("~/request");

  gui::MouseEventHandler::Instance()->AddPressFilter(
    "mouse_ball_spawner",
    boost::bind(&MouseBallSpawnerPlugin::OnMousePress, this, boost::placeholders::_1));
  gui::MouseEventHandler::Instance()->AddReleaseFilter(
    "mouse_ball_spawner",
    boost::bind(&MouseBallSpawnerPlugin::OnMouseRelease, this, boost::placeholders::_1));
}

void MouseBallSpawnerPlugin::UpdateToggleAppearance()
{
  if (!this->toggleButton_) {
    return;
  }
  if (this->spawnModeActive_) {
    this->toggleButton_->setText("Place Red Ball: ON");
    this->toggleButton_->setStyleSheet(
      "QPushButton { background-color: #c93b3b; color: white; border: 1px solid #ef5350; }"
      "QPushButton:hover { background-color: #d94848; }"
    );
  } else {
    this->toggleButton_->setText("Place Red Ball: OFF");
    this->toggleButton_->setStyleSheet(
      "QPushButton { background-color: #2d333b; color: #adbac7; border: 1px solid #444c56; }"
      "QPushButton:hover { background-color: #373e47; }"
    );
  }
}

void MouseBallSpawnerPlugin::OnToggleMode(bool _checked)
{
  this->spawnModeActive_ = _checked;
  this->UpdateToggleAppearance();
  this->SetStatusText(
    _checked
    ? "Left-click floor (or Ctrl+Click) to add red ball"
    : "Mode OFF (hold Ctrl+Click to add red ball)");
}

void MouseBallSpawnerPlugin::OnClearBall()
{
  if (!this->lastSpawnedName_.empty()) {
    this->DeleteModelByName(this->lastSpawnedName_);
    this->lastSpawnedName_.clear();
  }
  if (gui::has_entity_name("red_ball")) {
    this->DeleteModelByName("red_ball");
  }
  this->SetStatusText("Cleared ball. Click floor to place a new red ball");
}

void MouseBallSpawnerPlugin::SetStatusText(const QString &_text)
{
  if (this->statusLabel_) {
    this->statusLabel_->setText(_text);
    this->adjustSize();
  }
}

bool MouseBallSpawnerPlugin::OnMousePress(const common::MouseEvent &_event)
{
  if (_event.Button() == common::MouseEvent::LEFT) {
    this->leftPressed_ = true;
    this->pressPos_ = _event.Pos();
  }
  return false;
}

bool MouseBallSpawnerPlugin::OnMouseRelease(const common::MouseEvent &_event)
{
  const bool wasLeft = this->leftPressed_;
  this->leftPressed_ = false;

  if (!wasLeft || _event.Button() != common::MouseEvent::LEFT) {
    return false;
  }
  if (_event.Dragging()) {
    return false;
  }
  if ((_event.Pos() - this->pressPos_).Length() > 5.0) {
    return false;
  }
  if (!this->spawnModeActive_ && !_event.Control()) {
    return false;
  }

  auto camera = gui::get_active_camera();
  if (!camera) {
    return false;
  }

  ignition::math::Vector3d worldPos;
  const ignition::math::Planed groundPlane(ignition::math::Vector3d::UnitZ, 0.0);
  if (!camera->WorldPointOnPlane(
      _event.Pos().X(), _event.Pos().Y(), groundPlane, worldPos))
  {
    QMetaObject::invokeMethod(
      this, "SetStatusText", Qt::QueuedConnection,
      Q_ARG(QString, "Click on the arena floor to place red ball"));
    return false;
  }

  if (!std::isfinite(worldPos.X()) || !std::isfinite(worldPos.Y()) ||
    std::abs(worldPos.X()) > 15.0 || std::abs(worldPos.Y()) > 15.0)
  {
    QMetaObject::invokeMethod(
      this, "SetStatusText", Qt::QueuedConnection,
      Q_ARG(QString, "Click closer to the arena floor"));
    return false;
  }

  this->SpawnBallAt(worldPos.X(), worldPos.Y());
  return true;
}

void MouseBallSpawnerPlugin::DeleteModelByName(const std::string &_name)
{
  if (!this->requestPub_ || _name.empty()) {
    return;
  }
  msgs::Request *req = msgs::CreateRequest("entity_delete", _name);
  this->requestPub_->Publish(*req);
  delete req;
}

void MouseBallSpawnerPlugin::SpawnBallAt(double _x, double _y)
{
  if (!this->factoryPub_) {
    return;
  }

  ++this->spawnCounter_;
  const std::string modelName =
    this->modelPrefix_ + "_" + std::to_string(this->spawnCounter_);

  std::ostringstream sdf;
  sdf << "<?xml version='1.0'?>\n"
      << "<sdf version='1.6'>\n"
      << "  <model name='" << modelName << "'>\n"
      << "    <static>true</static>\n"
      << "    <pose>" << _x << " " << _y << " " << this->ballRadius_ << " 0 0 0</pose>\n"
      << "    <link name='ball_link'>\n"
      << "      <collision name='collision'>\n"
      << "        <geometry>\n"
      << "          <sphere><radius>" << this->ballRadius_ << "</radius></sphere>\n"
      << "        </geometry>\n"
      << "      </collision>\n"
      << "      <visual name='visual'>\n"
      << "        <geometry>\n"
      << "          <sphere><radius>" << this->ballRadius_ << "</radius></sphere>\n"
      << "        </geometry>\n"
      << "        <material>\n"
      << "          <ambient>1 0 0 1</ambient>\n"
      << "          <diffuse>1 0 0 1</diffuse>\n"
      << "          <specular>0.2 0.2 0.2 1</specular>\n"
      << "        </material>\n"
      << "      </visual>\n"
      << "    </link>\n"
      << "  </model>\n"
      << "</sdf>\n";

  msgs::Factory msg;
  msg.set_sdf(sdf.str());
  msgs::Set(
    msg.mutable_pose(),
    ignition::math::Pose3d(_x, _y, this->ballRadius_, 0.0, 0.0, 0.0));
  this->factoryPub_->Publish(msg);

  if (!this->lastSpawnedName_.empty()) {
    this->DeleteModelByName(this->lastSpawnedName_);
  } else if (gui::has_entity_name("red_ball")) {
    this->DeleteModelByName("red_ball");
  }
  this->lastSpawnedName_ = modelName;

  std::ostringstream status;
  status << std::fixed << std::setprecision(2)
         << "Placed " << modelName << " at (" << _x << ", " << _y << ")";
  QMetaObject::invokeMethod(
    this, "SetStatusText", Qt::QueuedConnection,
    Q_ARG(QString, QString::fromStdString(status.str())));
}

}  // namespace gazebo
