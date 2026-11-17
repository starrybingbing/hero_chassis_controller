#ifndef HERO_CHASSIS_CONTROLLER_HERO_CHASSIS_CONTROLLER_H
#define HERO_CHASSIS_CONTROLLER_HERO_CHASSIS_CONTROLLER_H

#include <array>
#include <memory>
#include <string>

#include <boost/shared_ptr.hpp>
#include <dynamic_reconfigure/server.h>
#include <hero_chassis_controller/HeroChassisControllerConfig.h>
#include <control_toolbox/pid.h>
#include <controller_interface/controller.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <tf/transform_broadcaster.h>
#include <tf/transform_listener.h>
#include <hardware_interface/joint_command_interface.h>
#include <ros/ros.h>
#include <ros/subscriber.h>

namespace hero_chassis_controller {

class HeroChassisController
    : public controller_interface::Controller<hardware_interface::EffortJointInterface> {
 public:
  HeroChassisController() = default;
  ~HeroChassisController() override = default;

  bool init(hardware_interface::EffortJointInterface* effort_joint_interface,
            ros::NodeHandle& root_nh, ros::NodeHandle& controller_nh) override;

  void starting(const ros::Time& time) override;

  void update(const ros::Time& time, const ros::Duration& period) override;

 private:
  void cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg);
    // 用四轮实测转速反算车体速度，积分成位姿并发布
    void publishOdometry(const ros::Duration& period);

    typedef hero_chassis_controller::HeroChassisControllerConfig Config;

    void reconfigureCallback(Config& config, uint32_t level);

    boost::shared_ptr<dynamic_reconfigure::Server<Config>> dyn_server_;

  static constexpr int kWheelNum = 4;

  std::array<hardware_interface::JointHandle, kWheelNum> joint_;
  std::array<control_toolbox::Pid, kWheelNum> pid_;
  std::array<std::string, kWheelNum> joint_names_;

  double target_velocity_[kWheelNum] = {0.0, 0.0, 0.0, 0.0};
  double max_command_{20.0};

  ros::Subscriber cmd_vel_sub_;
  double cmd_vx_{0.0};
  double cmd_vy_{0.0};
  double cmd_wz_{0.0};

  double wheel_radius_{0.07625};
  double half_base_{0.2};
  double half_track_{0.2};

  double odom_pub_timer_{0.0};  // 发布节流：update 1000 Hz，里程计只发 50 Hz
  ros::Time last_odom_time_;     // 上次积分时刻（仿真时间），用于计算真实 dt
  bool use_cmd_vel_{true};
  bool use_global_frame_{false};   // false=底盘坐标系模式, true=全局坐标系模式
    // ---- 里程计新增 ----
    ros::Publisher odom_pub_;
    tf::TransformBroadcaster tf_broadcaster_;
    tf::TransformListener tf_listener_;

    double x_{0.0};      // 世界坐标 x，m
    double y_{0.0};      // 世界坐标 y，m
    double theta_{0.0};  // 航向角，rad，逆时针为正

    double vx_{0.0};  // 实测车体前进速度 m/s
    double vy_{0.0};  // 实测车体左移速度 m/s
    double wz_{0.0};  // 实测车体角速度 rad/s

    std::string odom_frame_{"odom"};
    std::string base_frame_{"base_footprint"};
    bool publish_tf_{true};

};

}  // namespace hero_chassis_controller

#endif  // HERO_CHASSIS_CONTROLLER_HERO_CHASSIS_CONTROLLER_H
