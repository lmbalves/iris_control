/**
 * @file acoustic_pilot.cpp
 * @author Luis Alves (lmbalves@gmail.com)
 * @brief Acoustic (USBL) guidance: descend towards the tag while spiralling in, then
 *        circle it at a fixed radius. Guidance and control are in PilotBase.
 * @version 0.4
 *
 * Tag source: the USBL reports the tag position in the vehicle body frame; it is rotated to
 * a level (world-aligned) NED frame with the IMU attitude and dead-reckoned between pings
 * (USBL autoping is 0.5 Hz) with the DVL velocity.
 */

#include "iris_control/pilot_base.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include <vector>

class AcousticPilot : public iris_control::PilotBase
{
public:
    AcousticPilot() : PilotBase("acoustic_pilot")
    {
        // Sensor mounting (iris_full.scn)
        const auto usbl_xyz = declare_parameter("usbl_offset", std::vector<double>{0.0, 0.0, 0.5});
        usbl_offset_ = tf2::Vector3(usbl_xyz[0], usbl_xyz[1], usbl_xyz[2]);

        usbl_sub_ = create_subscription<visualization_msgs::msg::MarkerArray>(
            "/iris/navigator/usbl", 10,
            std::bind(&AcousticPilot::markerCallback, this, std::placeholders::_1));
    }

private:
    void markerCallback(const visualization_msgs::msg::MarkerArray::SharedPtr msg)
    {
        if (msg->markers.empty() || !have_imu_) return;
        const auto &p = msg->markers[0].pose.position;
        // Tag relative to the vehicle origin, body frame -> level NED frame
        tf2::Vector3 rel_body = tf2::Vector3(p.x, p.y, p.z) + usbl_offset_;
        tag_rel_ = R_ * rel_body;
        have_tag_ = true;
        RCLCPP_INFO(get_logger(), "USBL fix: tag at N%+.2f E%+.2f D%+.2f (range %.2f m)",
            tag_rel_.x(), tag_rel_.y(), tag_rel_.z(), tag_rel_.length());
    }

    // Dead-reckon the tag between USBL pings: the vehicle moves by v_world*dt
    void predictTag(const tf2::Vector3 &v_world, double dt) override { tag_rel_ -= v_world * dt; }

    rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr usbl_sub_;
    tf2::Vector3 usbl_offset_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<AcousticPilot>());
    rclcpp::shutdown();
    return 0;
}
