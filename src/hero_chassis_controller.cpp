#include "hero_chassis_controller/hero_chassis_controller.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <geometry_msgs/Twist.h>
#include <pluginlib/class_list_macros.hpp>

namespace hero_chassis_controller {

  void HeroChassisController::cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg) {
    // 回调运行在 ROS 的 spinner 线程里，update() 运行在实时控制线程里。
    double vx = msg->linear.x;
    double vy = msg->linear.y;

    if (use_global_frame_) {
      // 全局坐标系模式：/cmd_vel 给的是世界系速度，先转到车体系
      try {
        tf::StampedTransform transform;
        tf_listener_.lookupTransform(base_frame_, odom_frame_, ros::Time(0), transform);
        tf::Vector3 v_base = transform.getBasis() * tf::Vector3(vx, vy, 0.0);
        vx = v_base.x();
        vy = v_base.y();
      } catch (tf::TransformException& ex) {
        ROS_WARN_THROTTLE(1.0, "全局模式 tf 查询失败: %s", ex.what());
        vx = 0.0;
        vy = 0.0;
      }
    }

    cmd_vx_ = vx;
    cmd_vy_ = vy;
    cmd_wz_ = msg->angular.z;
  }


bool HeroChassisController::init(hardware_interface::EffortJointInterface* effort_joint_interface,
                                 ros::NodeHandle& root_nh, ros::NodeHandle& controller_nh) {
  (void)root_nh;

  XmlRpc::XmlRpcValue joints;
  if (!controller_nh.getParam("joints", joints) ||
      joints.getType() != XmlRpc::XmlRpcValue::TypeArray || joints.size() != kWheelNum) {
    ROS_ERROR("Parameter 'joints' must be a list of %d joint names", kWheelNum);
    return false;
  }

  for (int i = 0; i < kWheelNum; ++i) {
    joint_names_[i] = static_cast<std::string>(joints[i]);
    try {
      joint_[i] = effort_joint_interface->getHandle(joint_names_[i]);
    } catch (const hardware_interface::HardwareInterfaceException& e) {
      ROS_ERROR_STREAM("Cannot get handle for joint '" << joint_names_[i] << "': " << e.what());
      return false;// 找不到的做法
    }
  }

  controller_nh.param("max_command", max_command_, 20.0);

  for (int i = 0; i < kWheelNum; ++i) {
    ros::NodeHandle nh(controller_nh, joint_names_[i]);
    double kp = 0.0, ki = 0.0, kd = 0.0, i_clamp = 0.0;
    if (!nh.getParam("p", kp) || !nh.getParam("i", ki) || !nh.getParam("d", kd)) {
      ROS_ERROR_STREAM("PID gains (p/i/d) missing for joint '" << joint_names_[i] << "'");
      return false;
    }
    nh.param("i_clamp", i_clamp, 0.0);
    pid_[i].initPid(kp, ki, kd, i_clamp, -i_clamp);
    pid_[i].reset();
  }

  // ---- 逆运动学参数 ----
  controller_nh.param("wheel_radius", wheel_radius_, 0.07625);
  controller_nh.param("half_base", half_base_, 0.2);
  controller_nh.param("half_track", half_track_, 0.2);
  controller_nh.param("use_cmd_vel", use_cmd_vel_, true);

  if (wheel_radius_ <= 0.0) {
    ROS_ERROR("wheel_radius must be positive, got %f", wheel_radius_);
    return false;
  }

  if (use_cmd_vel_) {
    // 前导斜杠不能少：写 "cmd_vel" 会被解析成
    // /hero_chassis_controller/cmd_vel，teleop 发的 /cmd_vel 就收不到了
    cmd_vel_sub_ = controller_nh.subscribe(
        "/cmd_vel", 1, &HeroChassisController::cmdVelCallback, this);
    ROS_INFO_STREAM("Subscribed to /cmd_vel, r=" << wheel_radius_
                                                 << " k=" << (half_base_ + half_track_));
  } else {
    double test_velocity = 0.0;
    controller_nh.param("test_velocity", test_velocity, 5.0);
    for (int i = 0; i < kWheelNum; ++i) {
      target_velocity_[i] = test_velocity;
    }
    ROS_WARN_STREAM("use_cmd_vel=false, all wheels locked at " << test_velocity);
  }

  // ---- 里程计 ----
  controller_nh.param<std::string>("odom_frame", odom_frame_, "odom");
  controller_nh.param<std::string>("base_frame", base_frame_, "base_footprint");
  controller_nh.param("publish_tf", publish_tf_, true);
  controller_nh.param("use_global_frame", use_global_frame_, false);
  // 前导斜杠同样不能少，否则会发到 /hero_chassis_controller/odom
  odom_pub_ = controller_nh.advertise<nav_msgs::Odometry>("/odom", 50);

  ROS_INFO_STREAM("HeroChassisController ready");
  dyn_server_.reset(new dynamic_reconfigure::Server<Config>(controller_nh));
  dyn_server_->setCallback(
        [this](Config& config, uint32_t level) { reconfigureCallback(config, level); });
        // config 就是那17个旋钮的当前值；而level是指这次动的是哪一组
  ROS_INFO("Dynamic reconfigure server started");
  return true;
}

void HeroChassisController::starting(const ros::Time& /*time*/) {
  for (int i = 0; i < kWheelNum; ++i) {
    pid_[i].reset();
  }
}

void HeroChassisController::update(const ros::Time& /*time*/, const ros::Duration& period) {
  // 逆运动学：车体三自由度 -> 四个轮子的角速度
  // 索引顺序必须和 yaml 里 joints 数组一致：LF RF LB RB
  if (use_cmd_vel_) {
    const double k = half_base_ + half_track_;
    target_velocity_[0] = (cmd_vx_ - cmd_vy_ - k * cmd_wz_) / wheel_radius_;  // LF
    target_velocity_[1] = (cmd_vx_ + cmd_vy_ + k * cmd_wz_) / wheel_radius_;  // RF
    target_velocity_[2] = (cmd_vx_ + cmd_vy_ - k * cmd_wz_) / wheel_radius_;  // LB
    target_velocity_[3] = (cmd_vx_ - cmd_vy_ + k * cmd_wz_) / wheel_radius_;  // RB
  }

  for (int i = 0; i < kWheelNum; ++i) {
    const double measured = joint_[i].getVelocity();
    const double error = target_velocity_[i] - measured;
    double effort = pid_[i].computeCommand(error, period);
    effort = std::max(-max_command_, std::min(max_command_, effort));
    joint_[i].setCommand(effort);
  }

  publishOdometry(period);
}

void HeroChassisController::publishOdometry(const ros::Duration& period) {
  // ---- 1. 正运动学：四轮实测角速度 -> 车体速度 ----
  // 把逆运动学那四行当方程组解出来：四式相加消去 vy 与 wz 得 vx，其余同理
  const double w0 = joint_[0].getVelocity();  // 左前
  const double w1 = joint_[1].getVelocity();  // 右前
  const double w2 = joint_[2].getVelocity();  // 左后
  const double w3 = joint_[3].getVelocity();  // 右后
  const double k = half_base_ + half_track_;

  vx_ = (w0 + w1 + w2 + w3) * wheel_radius_ / 4.0;
  vy_ = (-w0 + w1 + w2 - w3) * wheel_radius_ / 4.0;
  wz_ = (-w0 + w1 - w2 + w3) * wheel_radius_ / (4.0 * k);

  // ---- 2. 中点法积分：车体速度 -> 世界位姿 ----
  // 用 theta + dtheta/2 处的航向做旋转，比直接用 theta 的误差小一个量级
  // period 是墙钟周期，RTF<1 时会把位移放大；这里改用仿真时间差
  const ros::Time now = ros::Time::now();
  if (last_odom_time_.isZero()) {
    last_odom_time_ = now;
    return;
  }
  const double dt = (now - last_odom_time_).toSec();
  last_odom_time_ = now;
  if (dt <= 0.0) return;

  const double dth = wz_ * dt;
  const double th_mid = theta_ + 0.5 * dth;
  x_ += (vx_ * std::cos(th_mid) - vy_ * std::sin(th_mid)) * dt;
  y_ += (vx_ * std::sin(th_mid) + vy_ * std::cos(th_mid)) * dt;
  theta_ += dth;
  theta_ = std::atan2(std::sin(theta_), std::cos(theta_));  // 归一化到 (-pi, pi]

  // ---- 3. 节流：update 是 1000 Hz，全发会把 tf 和 rosbag 拖死 ----
  odom_pub_timer_ += period.toSec();
  if (odom_pub_timer_ < 0.02) {  // 0.02 s = 50 Hz
    return;
  }
  odom_pub_timer_ = 0.0;

  // ---- 4. 发布 nav_msgs/Odometry ----
  nav_msgs::Odometry odom;
  odom.header.stamp = ros::Time::now();
  odom.header.frame_id = odom_frame_;  // 父坐标系：odom
  odom.child_frame_id = base_frame_;   // 子坐标系：车体
  odom.pose.pose.position.x = x_;
  odom.pose.pose.position.y = y_;
  odom.pose.pose.position.z = 0.0;
  odom.pose.pose.orientation = tf::createQuaternionMsgFromYaw(theta_);
  odom.twist.twist.linear.x = vx_;
  odom.twist.twist.linear.y = vy_;
  odom.twist.twist.angular.z = wz_;
  odom_pub_.publish(odom);

  // ---- 5. 广播 tf：odom -> base_footprint ----
  if (!publish_tf_) {
    return;
  }
  geometry_msgs::TransformStamped tf_msg;
  tf_msg.header = odom.header;
  tf_msg.child_frame_id = base_frame_;
  tf_msg.transform.translation.x = x_;
  tf_msg.transform.translation.y = y_;
  tf_msg.transform.translation.z = 0.0;
  tf_msg.transform.rotation = odom.pose.pose.orientation;
  tf_broadcaster_.sendTransform(tf_msg);
}

}  // namespace hero_chassis_controller

PLUGINLIB_EXPORT_CLASS(hero_chassis_controller::HeroChassisController,
                       controller_interface::ControllerBase)

namespace hero_chassis_controller {

void HeroChassisController::reconfigureCallback(Config& config, uint32_t level)
{
  double p[4]  = {config.left_front_wheel_joint_p, config.right_front_wheel_joint_p,
                  config.left_back_wheel_joint_p,  config.right_back_wheel_joint_p};
  double i[4]  = {config.left_front_wheel_joint_i, config.right_front_wheel_joint_i,
                  config.left_back_wheel_joint_i,  config.right_back_wheel_joint_i};
  double d[4]  = {config.left_front_wheel_joint_d, config.right_front_wheel_joint_d,
                  config.left_back_wheel_joint_d,  config.right_back_wheel_joint_d};
  double ic[4] = {config.left_front_wheel_joint_i_clamp, config.right_front_wheel_joint_i_clamp,
                  config.left_back_wheel_joint_i_clamp,  config.right_back_wheel_joint_i_clamp};

  for (int k = 0; k < 4; ++k) {
    pid_[k].setGains(p[k], i[k], d[k], ic[k], -ic[k]);
  }
  max_command_ = config.max_command;

  ROS_INFO_STREAM("dyn_reconfig: p0=" << p[0] << " i0=" << i[0]
                  << " d0=" << d[0] << " ic0=" << ic[0]);
}

}  // namespace hero_chassis_controller
