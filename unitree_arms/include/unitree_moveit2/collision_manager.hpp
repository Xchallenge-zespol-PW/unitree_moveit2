#pragma once

#include <optional>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <tf2/LinearMath/Vector3.h>
#include <visualization_msgs/msg/marker.hpp>

class CollisionManager
{
public:
    CollisionManager(rclcpp::Node::SharedPtr node);

    // Bez koloru RViz rysuje kostkę kolorem sceny z konfiguracji (Scene Color).
    void addCube(const std::string& cube_id, const geometry_msgs::msg::PoseStamped& cube_pose, double size = 0.05,
                 const std::optional<std_msgs::msg::ColorRGBA>& color = std::nullopt);
    // Dodaje szary stół do sceny kolizji i publikuje ten sam prostopadłościan jako marker na /table_marker.
    void addTable(const std::string& table_id, const geometry_msgs::msg::PoseStamped& table_pose, tf2::Vector3 size);
    void removeObject(const std::string& object_id);
    void removeAllObjects();

private:
    rclcpp::Node::SharedPtr node_;
    moveit::planning_interface::PlanningSceneInterface planning_scene_interface_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr table_marker_publisher_;
    rclcpp::TimerBase::SharedPtr table_marker_timer_;
    std::string main_frame_id_ = "odom";
    rclcpp::Logger logger_;
};