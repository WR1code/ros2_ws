#include <string>

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "robotcar_navigation/nav2_client_utils.hpp"
#include "robotcar_navigation/srv/get_waypoint_by_name.hpp"
#include "std_msgs/msg/string.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("wp_navi_server");

  bool new_command = false;
  std::string waypoint_name;
  auto result_pub = node->create_publisher<std_msgs::msg::String>("waterplus/navi_result", 10);
  auto waypoint_sub = node->create_subscription<std_msgs::msg::String>(
    "waterplus/navi_waypoint", 10,
    [&waypoint_name, &new_command](const std_msgs::msg::String::SharedPtr msg) {
      waypoint_name = msg->data;
      new_command = true;
    });
  auto waypoint_client = node->create_client<robotcar_navigation::srv::GetWaypointByName>(
    "waterplus/get_waypoint_name");
  auto action_client =
    rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(node, "navigate_to_pose");

  rclcpp::Rate rate(30);
  while (rclcpp::ok()) {
    if (new_command) {
      auto request = std::make_shared<robotcar_navigation::srv::GetWaypointByName::Request>();
      request->name = waypoint_name;
      robotcar_navigation::srv::GetWaypointByName::Response::SharedPtr response;
      bool success = false;
      if (robotcar_navigation::call_service<robotcar_navigation::srv::GetWaypointByName>(
          node, waypoint_client, request, response) && !response->name.empty())
      {
        RCLCPP_INFO(
          node->get_logger(), "Navigate to waypoint: %s (%.2f, %.2f)",
          response->name.c_str(), response->pose.position.x, response->pose.position.y);
        success = robotcar_navigation::navigate_to_pose(node, action_client, response->pose);
      }

      std_msgs::msg::String result;
      result.data = success ? "done" : "failure";
      result_pub->publish(result);
      new_command = false;
    }

    rclcpp::spin_some(node);
    rate.sleep();
  }

  rclcpp::shutdown();
  return 0;
}
