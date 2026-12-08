#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "yhs_can_interfaces/msg/ctrl_cmd.hpp"

class CmdVelConverter : public rclcpp::Node
{
public:
  CmdVelConverter() : Node("cmd_vel_converter")
  {
    publisher_ = create_publisher<yhs_can_interfaces::msg::CtrlCmd>("/ctrl_cmd", 1);
    subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 1, [this](const geometry_msgs::msg::Twist & msg) {
        constexpr double rad_to_deg = 57.295779513;
        yhs_can_interfaces::msg::CtrlCmd cmd;
        cmd.ctrl_cmd_gear = 6;  // FW-mid 4T4D velocity mode.
        cmd.ctrl_cmd_linear = msg.linear.x;
        cmd.ctrl_cmd_angular = msg.angular.z * rad_to_deg;
        cmd.ctrl_cmd_slipangle = 0.0;
        publisher_->publish(cmd);
      });
  }

private:
  rclcpp::Publisher<yhs_can_interfaces::msg::CtrlCmd>::SharedPtr publisher_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CmdVelConverter>());
  rclcpp::shutdown();
  return 0;
}
