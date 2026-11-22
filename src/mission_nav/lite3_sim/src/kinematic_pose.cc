// Moves its model to the latest pose received on a Gazebo topic.
//
// The mission_nav fake robot computes the robot's motion (gait response,
// ground height and tilt) and sends the true pose here; Gazebo only renders
// the sensors. No physics system is needed: the pose component is set
// directly and marked changed so the rendering picks it up.
//
// SDF: <plugin filename="lite3_kinematic_pose" name="lite3_sim::KinematicPose">
//        <topic>/sim/gz/pose_cmd</topic>
//      </plugin>

#include <memory>
#include <mutex>
#include <string>

#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/math/Pose3.hh>
#include <ignition/msgs/pose.pb.h>
#include <ignition/msgs/Utility.hh>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>

namespace lite3_sim
{
namespace gz = ignition::gazebo;

class KinematicPose
  : public gz::System,
    public gz::ISystemConfigure,
    public gz::ISystemPreUpdate
{
public:
  void Configure(
    const gz::Entity & entity,
    const std::shared_ptr<const sdf::Element> & sdf,
    gz::EntityComponentManager &, gz::EventManager &) override
  {
    model_ = entity;
    const std::string topic =
      sdf->Get<std::string>("topic", "/sim/gz/pose_cmd").first;
    node_.Subscribe(topic, &KinematicPose::OnPose, this);
  }

  void PreUpdate(const gz::UpdateInfo &, gz::EntityComponentManager & ecm)
  override
  {
    ignition::math::Pose3d pose;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!fresh_) {
        return;
      }
      fresh_ = false;
      pose = pose_;
    }
    auto * comp = ecm.Component<gz::components::Pose>(model_);
    if (comp == nullptr) {
      return;
    }
    comp->Data() = pose;
    ecm.SetChanged(
      model_, gz::components::Pose::typeId,
      gz::ComponentState::OneTimeChange);
  }

private:
  void OnPose(const ignition::msgs::Pose & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pose_ = ignition::msgs::Convert(msg);
    fresh_ = true;
  }

  gz::Entity model_{gz::kNullEntity};
  ignition::transport::Node node_;
  std::mutex mutex_;
  ignition::math::Pose3d pose_;
  bool fresh_{false};
};
}  // namespace lite3_sim

IGNITION_ADD_PLUGIN(
  lite3_sim::KinematicPose, ignition::gazebo::System,
  lite3_sim::KinematicPose::ISystemConfigure,
  lite3_sim::KinematicPose::ISystemPreUpdate)
