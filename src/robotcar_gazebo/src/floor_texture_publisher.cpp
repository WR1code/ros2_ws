#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker.hpp>

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("floor_texture_publisher");

    const auto marker_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    auto marker_pub =
        node->create_publisher<visualization_msgs::msg::Marker>("~/floor_texture", marker_qos);

    const auto model_path = node->declare_parameter<std::string>("model", "");
    const auto width = node->declare_parameter<double>("width", 4.2);
    const auto height = node->declare_parameter<double>("height", 4.2);
    const auto pos_x = node->declare_parameter<double>("pos_x", 0.0);
    const auto pos_y = node->declare_parameter<double>("pos_y", 0.0);
    const auto pos_z = node->declare_parameter<double>("pos_z", 0.001);

    if (model_path.empty()) {
        RCLCPP_ERROR(node->get_logger(), "No model path provided!");
        rclcpp::shutdown();
        return 1;
    }

    auto mesh_resource = model_path;
    if (mesh_resource.rfind("package://", 0) != 0 && mesh_resource.rfind("file://", 0) != 0) {
        mesh_resource = "file://" + mesh_resource;
    }

    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "map";
    marker.header.stamp = node->get_clock()->now();
    marker.ns = "floor_texture";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::MESH_RESOURCE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = pos_x;
    marker.pose.position.y = pos_y;
    marker.pose.position.z = pos_z;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = width;
    marker.scale.y = height;
    marker.scale.z = 1.0;
    marker.mesh_resource = mesh_resource;
    marker.mesh_use_embedded_materials = true;

    // mesh_use_embedded_materials=true 时，模型自带材质优先；颜色主要作为兜底/tint 使用。
    marker.color.r = 1.0;
    marker.color.g = 1.0;
    marker.color.b = 1.0;
    marker.color.a = 1.0;

    RCLCPP_INFO(
        node->get_logger(),
        "Publishing floor mesh: size=%.2f x %.2f, position=(%.2f, %.2f, %.2f), model=%s",
        width,
        height,
        pos_x,
        pos_y,
        pos_z,
        mesh_resource.c_str());

    marker_pub->publish(marker);

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
