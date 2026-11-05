#include "unitree_moveit2/arm_controller.hpp"

ArmController::ArmController(rclcpp::Node::SharedPtr node,
                             const std::string& left_group_name,
                             const std::string& right_group_name,
                             const std::string& both_group_name)
    : node_(node),
      left_arm_(node, left_group_name),
      right_arm_(node, right_group_name),
      both_arms_(node, both_group_name),
      logger_(rclcpp::get_logger("ArmController")),
      left_group_name_(left_group_name),
      right_group_name_(right_group_name),
      both_group_name_(both_group_name)
{
    movegroups_[left_group_name_] = &left_arm_;
    movegroups_[right_group_name_] = &right_arm_;
    movegroups_[both_group_name_] = &both_arms_;

    left_arm_.setPlanningTime(5.0);
    left_arm_.setGoalPositionTolerance(0.06);
    left_arm_.setGoalOrientationTolerance(0.1);

    right_arm_.setPlanningTime(5.0);
    right_arm_.setGoalPositionTolerance(0.06);
    right_arm_.setGoalOrientationTolerance(0.1);

    both_arms_.setPlanningTime(5.0);
    both_arms_.setGoalPositionTolerance(0.06);
    both_arms_.setGoalOrientationTolerance(0.1);

    // servo_publisher_ = node_->create_publisher<geometry_msgs::msg::TwistStamped>(
    //     "/servo_node/delta_twist_cmds", 10);
}

geometry_msgs::msg::PoseStamped ArmController::generateStartPose(
    const geometry_msgs::msg::PoseStamped& target_pose, 
    tf2::Vector3 offset)
{
    geometry_msgs::msg::PoseStamped start_pose;
    
    start_pose.header = target_pose.header;
    start_pose.pose.orientation = target_pose.pose.orientation;

    tf2::Quaternion q_target;
    tf2::fromMsg(target_pose.pose.orientation, q_target);

    tf2::Vector3 global_offset = tf2::quatRotate(q_target, offset);

    start_pose.pose.position.x = target_pose.pose.position.x + global_offset.x();
    start_pose.pose.position.y = target_pose.pose.position.y + global_offset.y();
    start_pose.pose.position.z = target_pose.pose.position.z + global_offset.z();

    return start_pose;
}

bool ArmController::moveSingleArmWithCollisionAvoidance(
     const std::string& active_arm_name,
     const geometry_msgs::msg::PoseStamped& target_pose,
     tf2::Vector3 offset)
{
    using moveit::planning_interface::MoveGroupInterface;
    
    if (movegroups_.find(active_arm_name) == movegroups_.end()) {
        RCLCPP_ERROR(node_->get_logger(), "Nieznana nazwa ramienia: %s", active_arm_name.c_str());
        return false;
    }

    moveit::planning_interface::MoveGroupInterface& move_group = *movegroups_[active_arm_name];
    
    geometry_msgs::msg::PoseStamped start_pose = generateStartPose(target_pose, offset);

    move_group.setPoseTarget(start_pose);

    move_group.setPlanningPipelineId("ompl");
    move_group.setPlannerId("RRTConnect");

    RCLCPP_INFO(logger_, "Planning frame (RRTConnect): %s | Target frame: %s", 
                move_group.getPlanningFrame().c_str(), 
                target_pose.header.frame_id.c_str());
                
    MoveGroupInterface::Plan plan_active;
    if (move_group.plan(plan_active) != moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_ERROR(logger_, "Nie udało się zaplanować ruchu (RRTConnect) dla ramienia: %s", active_arm_name.c_str());
        return false;
    }

    move_group.execute(plan_active);
    return true;
}

bool ArmController::pushCubeWithPilz(
     const std::string& active_arm_name,
     tf2::Vector3 push_offset)
{
    using moveit::planning_interface::MoveGroupInterface;
    
    if (movegroups_.find(active_arm_name) == movegroups_.end()) {
        RCLCPP_ERROR(node_->get_logger(), "Nieznana nazwa ramienia: %s", active_arm_name.c_str());
        return false;
    }

    MoveGroupInterface& move_group = *movegroups_[active_arm_name];

    move_group.getCurrentState(10.0);
    
    // Pobieramy aktualną pozycję dłoni (End-Effector) wprost z MoveIt
    geometry_msgs::msg::PoseStamped current_pose = move_group.getCurrentPose();
    geometry_msgs::msg::PoseStamped final_pose = current_pose;
    
    // Dodajemy offset względem aktualnego położenia dłoni
    final_pose.pose.position.x += push_offset.x();
    final_pose.pose.position.y += push_offset.y();
    final_pose.pose.position.z += push_offset.z();

    move_group.setPoseTarget(final_pose);

    // Zabezpieczenia tolerancji dla Pilza
    move_group.setGoalPositionTolerance(0.01);
    move_group.setGoalOrientationTolerance(0.05);

    move_group.setPlanningPipelineId("pilz_industrial_motion_planner");
    move_group.setPlannerId("LIN"); 

    RCLCPP_INFO(node_->get_logger(), "Planning frame (Pilz LIN względny): %s | Aktualna pozycja X: %.3f, Y: %.3f", 
                move_group.getPlanningFrame().c_str(), 
                current_pose.pose.position.x, 
                current_pose.pose.position.y);
    
    MoveGroupInterface::Plan plan_active;
    if (move_group.plan(plan_active) != moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_ERROR(node_->get_logger(), "Nie udało się zaplanować ruchu liniowego (Pilz LIN) dla ramienia: %s", active_arm_name.c_str());
        return false;
    }

    move_group.execute(plan_active);
    return true;
}

bool ArmController::moveToPose(const std::string& pose_name)
{
    both_arms_.setNamedTarget(pose_name);

    moveit::planning_interface::MoveGroupInterface::Plan my_plan;
    bool success = (both_arms_.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);

    if (success) {
        both_arms_.execute(my_plan); //jak nie działa to można async_execute(my_plan)
        RCLCPP_INFO(node_->get_logger(), "Robot powrócił do stałej pozycji!");
        return true;
    } else {
        RCLCPP_ERROR(node_->get_logger(), "Nie udało się zaplanować ruchu do stałej pozycji.");
        return false;
    }
}