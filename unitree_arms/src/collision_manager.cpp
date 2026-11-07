#include "unitree_moveit2/collision_manager.hpp"

namespace
{
std_msgs::msg::ColorRGBA TableColor()
{
    std_msgs::msg::ColorRGBA color;
    color.r = 0.5f;
    color.g = 0.5f;
    color.b = 0.5f;
    color.a = 0.6f;
    return color;
}
}

CollisionManager::CollisionManager(rclcpp::Node::SharedPtr node)
    : node_(node), logger_(rclcpp::get_logger("CollisionManager"))
{
    table_marker_publisher_ = node_->create_publisher<visualization_msgs::msg::Marker>("table_marker", 1);
}

void CollisionManager::addCube(const std::string& cube_id, const geometry_msgs::msg::PoseStamped& cube_pose, double size,
                               const std::optional<std_msgs::msg::ColorRGBA>& color)
{
    moveit_msgs::msg::CollisionObject collision_object;
    collision_object.header = cube_pose.header; 
    collision_object.id = cube_id;

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = primitive.BOX;
    primitive.dimensions = {size, size, size};

    collision_object.primitives.push_back(primitive);
    collision_object.primitive_poses.push_back(cube_pose.pose);
    collision_object.operation = collision_object.ADD;

    if (color)
    {
        planning_scene_interface_.applyCollisionObject(collision_object, *color);
    }
    else
    {
        planning_scene_interface_.applyCollisionObject(collision_object);
    }
    RCLCPP_INFO(logger_, "Dodano kostkę: %s do sceny kolizji.", cube_id.c_str());
}

void CollisionManager::addTable(const std::string& table_id, 
                              const geometry_msgs::msg::PoseStamped& table_pose, 
                              tf2::Vector3 size)
{
    moveit_msgs::msg::CollisionObject collision_object;
    collision_object.header = table_pose.header;
    collision_object.id = table_id;

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = primitive.BOX;
    primitive.dimensions = {size.x(), size.y(), size.z()};

    collision_object.primitives.push_back(primitive);
    collision_object.primitive_poses.push_back(table_pose.pose);
    collision_object.operation = collision_object.ADD;

    planning_scene_interface_.applyCollisionObject(collision_object, TableColor());
    RCLCPP_INFO(logger_, "Dodano stół: %s do sceny kolizji.", table_id.c_str());

    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = table_pose.header.frame_id;
    marker.ns = table_id;
    marker.type = marker.CUBE;
    marker.action = marker.ADD;
    marker.pose = table_pose.pose;
    marker.scale.x = size.x();
    marker.scale.y = size.y();
    marker.scale.z = size.z();
    marker.color = TableColor();

    // Publikowany cyklicznie, żeby RViz uruchomiony później też go dostał.
    table_marker_publisher_->publish(marker);
    table_marker_timer_ = node_->create_wall_timer(
        std::chrono::seconds(1),
        [this, marker]() {table_marker_publisher_->publish(marker);});
}

void CollisionManager::removeObject(const std::string& object_id)
{
    // applyCollisionObject czeka na potwierdzenie; removeCollisionObjects tylko publikuje,
    // więc plan policzony tuż po nim mógłby jeszcze widzieć obiekt.
    moveit_msgs::msg::CollisionObject collision_object;
    collision_object.id = object_id;
    collision_object.operation = collision_object.REMOVE;

    planning_scene_interface_.applyCollisionObject(collision_object);
    RCLCPP_INFO(logger_, "Usunięto obiekt: %s ze sceny kolizji.", object_id.c_str());
}

void CollisionManager::removeAllObjects()
{
    for (const auto& object_id : planning_scene_interface_.getKnownObjectNames())
    {
        removeObject(object_id);
    }
}