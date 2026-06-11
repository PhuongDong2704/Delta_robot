#ifndef GZ_DELTA_CONTROLLER2_DELTA_MOTOR_CONTROLLER2_HH_
#define GZ_DELTA_CONTROLLER2_DELTA_MOTOR_CONTROLLER2_HH_

#include <array>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <sdf/Element.hh>

#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/Entity.hh>
#include <ignition/gazebo/EventManager.hh>
#include <ignition/gazebo/EntityComponentManager.hh>

#include <ignition/transport/Node.hh>
#include <ignition/msgs/double.pb.h>
#include <ignition/msgs/double_v.pb.h>

namespace gz_delta_controller2
{

class DeltaMotorController2:
  public ignition::gazebo::System,
  public ignition::gazebo::ISystemConfigure,
  public ignition::gazebo::ISystemPreUpdate
{
public:
  DeltaMotorController2() = default;

  void Configure(
    const ignition::gazebo::Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    ignition::gazebo::EntityComponentManager &_ecm,
    ignition::gazebo::EventManager &_eventMgr) override;

  void PreUpdate(
    const ignition::gazebo::UpdateInfo &_info,
    ignition::gazebo::EntityComponentManager &_ecm) override;

private:
  // =====================================================
  // Full trajectory point stored inside controller2
  // Each point:
  //   t   = time from trajectory start
  //   q   = desired joint position
  //   qd  = desired joint velocity
  //   qdd = desired joint acceleration
  // =====================================================
  struct JointTrajectoryPoint2
  {
    double t{0.0};

    std::array<double, 3> q{0.0, 0.0, 0.0};
    std::array<double, 3> qd{0.0, 0.0, 0.0};
    std::array<double, 3> qdd{0.0, 0.0, 0.0};
  };

  void OnTarget1(const ignition::msgs::Double &_msg);
  void OnTarget2(const ignition::msgs::Double &_msg);
  void OnTarget3(const ignition::msgs::Double &_msg);

  // Old style: receive one target at a time
  void OnJointReference(const ignition::msgs::Double_V &_msg);

  // New style: receive full trajectory once
  void OnJointTrajectory(const ignition::msgs::Double_V &_msg);

  // Sample stored trajectory at time t
  bool SampleTrajectory(
    double t,
    std::array<double, 3> &q_ref,
    std::array<double, 3> &qd_ref,
    std::array<double, 3> &qdd_ref);

  double Clamp(double value, double min_value, double max_value) const;

private:
  ignition::gazebo::Model model_{ignition::gazebo::kNullEntity};

  std::array<std::string, 3> joint_names_{
    "joint_1",
    "joint_2",
    "joint_3"
  };

  std::array<ignition::gazebo::Entity, 3> joint_entities_{
    ignition::gazebo::kNullEntity,
    ignition::gazebo::kNullEntity,
    ignition::gazebo::kNullEntity
  };

  ignition::gazebo::Entity base_entity_{ignition::gazebo::kNullEntity};
  ignition::gazebo::Entity endlink_entity_{ignition::gazebo::kNullEntity};

  std::array<ignition::transport::Node::Publisher, 3> theta_feedback_pubs_;
  std::array<ignition::transport::Node::Publisher, 3> xyz_feedback_pubs_;

  std::array<ignition::transport::Node::Publisher, 3> error_debug_pubs_;
  std::array<ignition::transport::Node::Publisher, 3> omega_debug_pubs_;
  std::array<ignition::transport::Node::Publisher, 3> torque_raw_debug_pubs_;
  std::array<ignition::transport::Node::Publisher, 3> torque_cmd_debug_pubs_;
  std::array<ignition::transport::Node::Publisher, 3> saturated_debug_pubs_;

  int feedback_counter_{0};
  int feedback_decimation_{20};

  // =====================================================
  // Current reference used by torque controller
  // These are updated either by:
  //   1. OnJointReference()
  //   2. SampleTrajectory() in PreUpdate()
  // =====================================================
  std::array<double, 3> targets_{0.0, 0.0, 0.0};
  std::array<double, 3> velocity_targets_{0.0, 0.0, 0.0};
  std::array<double, 3> acceleration_targets_{0.0, 0.0, 0.0};

  std::array<double, 3> integrals_{0.0, 0.0, 0.0};

  // =====================================================
  // Full trajectory storage
  // =====================================================
  std::vector<JointTrajectoryPoint2> trajectory_;

  // Used to ignore repeated copies of the same trajectory.
  int last_trajectory_id_{-1};

  bool trajectory_received_{false};
  bool trajectory_active_{false};

  double trajectory_sim_start_{0.0};
  double trajectory_duration_{0.0};

  std::size_t last_segment_index_{0};

  // =====================================================
  // Saturation statistics
  // =====================================================
  std::array<int, 3> saturation_count_{0, 0, 0};

  // =====================================================
  // PID + acceleration feedforward gains
  // =====================================================
  double kp_{80.0};
  double ki_{0.0};
  double kd_{5.0};

  double ka_{0.0};

  double torque_limit_{20.0};

  bool configured_{false};
  bool targets_initialized_{false};

  bool joint_ref_mode_{false};

  ignition::transport::Node gz_node_;
  std::mutex mutex_;
};

}  // namespace gz_delta_controller2

#endif
