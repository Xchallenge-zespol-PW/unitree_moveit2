#pragma once

#include <atomic>
#include <string>
#include <unordered_map>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp> 

class ArmController 
{
public:
    ArmController(rclcpp::Node::SharedPtr node,
                  const std::string& left_group_name = "left_arm",
                  const std::string& right_group_name = "right_arm",
                  const std::string& both_group_name = "both_arms");

    bool moveSingleArmWithCollisionAvoidance(const std::string& active_arm_name,
                    const geometry_msgs::msg::PoseStamped& target_pose,
                    tf2::Vector3 offset,
                    double position_tolerance = 0.06,
<<<<<<< Updated upstream
                    double orientation_tolerance = 0.1,
                    double planning_time = 5.0);
=======
                    double orientation_tolerance = 0.1);
>>>>>>> Stashed changes

    bool pushCubeWithPilz(const std::string& active_arm_name,
                    tf2::Vector3 push_offset);

    bool moveToPose(const std::string& pose_name);

    // Tylko jedno ramię do jego połowy pozy pose_name z SRDF (pozy są zdefiniowane dla both_arms);
    // drugie ramię stoi. Najpierw Pilz PTP (prosto w przestrzeni przegubów), RRTConnect jako zapas.
    bool moveArmToNamedPose(const std::string& arm_name, const std::string& pose_name);

    // Przejeżdża obiema rękami przez kolejne pozy z SRDF, każdą ruchem Pilz PTP: prosto w przestrzeni
    // przegubów, więc droga dłoni jest z góry znana, a nie losowa jak w RRT. Zaczyna od pozy za
    // ostatnią, w której ręce już stoją (każdy przegub bliżej niż tolerance [rad]).
    bool moveThroughPoses(const std::vector<std::string>& pose_names, double tolerance = 0.05);

    // Obraca talię przez /waist_yaw_controller/joint_trajectory, poza MoveIt: bez planowania
    // i sprawdzania kolizji, więc ramiona powinny wtedy stać w bezpiecznej pozycji.
    // Czeka, aż joint_states pokaże pozycję docelową.
    bool moveWaist(double yaw, double duration);

    // Skalowanie prędkości i przyspieszenia wszystkich kolejnych ruchów ramion (0, 1].
    void setVelocityScaling(double scaling);

    // Przerywa wykonywany ruch ramion i odrzuca wszystkie kolejne ruchy. Bezpieczne z innego wątku.
    void stop();

    geometry_msgs::msg::PoseStamped generateStartPose(
    const geometry_msgs::msg::PoseStamped& target_pose,
    tf2::Vector3 offset);



private:
    bool executePlan(moveit::planning_interface::MoveGroupInterface& move_group,
                     const moveit::planning_interface::MoveGroupInterface::Plan& plan);

    rclcpp::Node::SharedPtr node_;
    moveit::planning_interface::MoveGroupInterface left_arm_;
    moveit::planning_interface::MoveGroupInterface right_arm_;
    moveit::planning_interface::MoveGroupInterface both_arms_;
    
    std::string left_group_name_;
    std::string right_group_name_;
    std::string both_group_name_;
    
    std::unordered_map<std::string, moveit::planning_interface::MoveGroupInterface*> movegroups_;

    // Planer both_arms_ z konfiguracji: moveToPose planuje nim, także po moveThroughPoses.
    std::string both_arms_pipeline_id_;
    std::string both_arms_planner_id_;

    // rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr servo_publisher_;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr waist_publisher_;

    std::atomic<bool> stopped_{false};

    rclcpp::Logger logger_;
};