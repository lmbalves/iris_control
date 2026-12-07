/**
 * @file pilot_base.hpp
 * @author Luis Alves (lmbalves@gmail.com)
 * @brief Guidance and control shared by acoustic_pilot and estimated_acoustic_pilot.
 *
 * Descend towards the tag while spiralling in, then circle it at a fixed radius, using a
 * Lyapunov guidance vector field for heading. The vehicle pitches its nose along the
 * commanded path (nose down while descending, level at the tag depth); surge speed is the
 * along-path speed so the heave thrusters only trim.
 *
 * The pilots differ only in where the tag comes from. A derived node subscribes to its tag
 * source, writes tag_rel_ (vehicle -> tag, level NED) and sets have_tag_, and overrides:
 *   tagReady()   - whether there is a tag to steer to (default: have_tag_)
 *   predictTag() - propagate tag_rel_ over one control step (default: nothing)
 *
 * Frames: everything is NED. IMU gives the attitude, DVL the body velocity.
 *
 * Output (/iris/controller/cmd_vel, consumed by thrust_setpoints_pub):
 *   linear.x / linear.y : surge / sway force command   (x4 N in thrust_setpoints_pub)
 *   linear.z            : heave force command, +down   (x2 N)
 *   angular.x/y/z       : roll/pitch/yaw angular acceleration [rad/s^2] (x inertia N*m)
 */
#ifndef IRIS_CONTROL_PILOT_BASE_HPP
#define IRIS_CONTROL_PILOT_BASE_HPP

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "stonefish_ros2/msg/dvl.hpp"

#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include <string>

namespace iris_control
{

class PilotBase : public rclcpp::Node
{
public:
    explicit PilotBase(const std::string &node_name);

protected:
    /// True when there is a tag to steer to; otherwise the pilot publishes a zero command.
    virtual bool tagReady() { return have_tag_; }
    /// Propagate tag_rel_ over one control step, given the vehicle velocity in level NED.
    virtual void predictTag(const tf2::Vector3 & /*v_world*/, double /*dt*/) {}

    // Set by the derived node
    tf2::Vector3 tag_rel_{0, 0, 0};   // vehicle -> tag, level NED [m]
    bool have_tag_ = false;

    // Available to the derived node
    tf2::Matrix3x3 R_{1, 0, 0, 0, 1, 0, 0, 0, 1};   // body -> level NED, from the IMU
    bool have_imu_ = false;

private:
    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);
    void dvlCallback(const stonefish_ros2::msg::DVL::SharedPtr msg);
    void controlLoop();

    // ROS
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<stonefish_ros2::msg::DVL>::SharedPtr dvl_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    // State
    tf2::Matrix3x3 dvl_mount_;
    tf2::Vector3 v_body_{0, 0, 0};
    double roll_ = 0.0, pitch_ = 0.0, yaw_ = 0.0;
    double roll_rate_ = 0.0, pitch_rate_ = 0.0, yaw_rate_ = 0.0, integ_u_ = 0.0, integ_w_ = 0.0, integ_r_ = 0.0;
    double integ_roll_ = 0.0, integ_pitch_ = 0.0;

    // Parameters
    double radius_, k_, standoff_, cruise_, k_psi_, r_max_, k_rate_, ki_rate_, k_att_, kd_att_, ki_att_, max_pitch_;
    double k_u_, ki_u_, k_v_, k_z_, w_max_, k_w_, ki_w_, cmd_lin_max_;
};

}  // namespace iris_control

#endif  // IRIS_CONTROL_PILOT_BASE_HPP
