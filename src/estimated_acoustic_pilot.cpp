/**
 * @file estimated_acoustic_pilot.cpp
 * @author Luis Alves (lmbalves@gmail.com)
 * @brief Acoustic guidance driven by an external tag-position estimate: descend towards the
 *        tag while spiralling in, then circle it at a fixed radius. Guidance and control are
 *        in PilotBase, shared with acoustic_pilot.
 * @version 0.5
 *
 * Difference to acoustic_pilot: this node does NOT read the USBL and does NOT dead-reckon the
 * tag. The tag_range_estimator node (range-only fit while loitering) publishes the
 * vehicle->tag vector in level NED on /iris/tag_rel at 20 Hz, already dead-reckoned. While the
 * estimate has not converged the estimator publishes a virtual tag at the start point, so this
 * node simply orbits that until the real one appears. If /iris/tag_rel goes stale for longer
 * than tag_timeout the pilot holds still.
 */

#include "iris_control/pilot_base.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"

class EstimatedAcousticPilot : public iris_control::PilotBase
{
public:
    EstimatedAcousticPilot() : PilotBase("estimated_acoustic_pilot")
    {
        tag_timeout_ = declare_parameter("tag_timeout", 0.5);     // hold still if no tag_rel for this long [s]

        tag_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
            "/iris/tag_rel", 10,
            std::bind(&EstimatedAcousticPilot::tagCallback, this, std::placeholders::_1));
    }

private:
    void tagCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
    {
        // Vehicle -> tag, level NED, already dead-reckoned by the estimator
        tag_rel_ = tf2::Vector3(msg->point.x, msg->point.y, msg->point.z);
        last_tag_rx_ = now();
        have_tag_ = true;
    }

    bool tagReady() override
    {
        return have_tag_ && (now() - last_tag_rx_).seconds() < tag_timeout_;
    }

    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr tag_sub_;
    rclcpp::Time last_tag_rx_{0, 0, RCL_ROS_TIME};
    double tag_timeout_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<EstimatedAcousticPilot>());
    rclcpp::shutdown();
    return 0;
}
