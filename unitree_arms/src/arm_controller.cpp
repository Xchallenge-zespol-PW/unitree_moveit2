#include "unitree_moveit2/arm_controller.hpp"

#include <algorithm>
#include <cmath>
#include <map>

#include <algorithm>
#include <chrono>
#include <cmath>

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

    both_arms_pipeline_id_ = both_arms_.getPlanningPipelineId();
    both_arms_planner_id_ = both_arms_.getPlannerId();

    // servo_publisher_ = node_->create_publisher<geometry_msgs::msg::TwistStamped>(
    //     "/servo_node/delta_twist_cmds", 10);

    waist_publisher_ = node_->create_publisher<trajectory_msgs::msg::JointTrajectory>(
        "/waist_yaw_controller/joint_trajectory", rclcpp::SystemDefaultsQoS());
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
     tf2::Vector3 offset,
     double position_tolerance,
<<<<<<< Updated upstream
     double orientation_tolerance,
     double planning_time)
=======
     double orientation_tolerance)
>>>>>>> Stashed changes
{
    using moveit::planning_interface::MoveGroupInterface;
    
    if (movegroups_.find(active_arm_name) == movegroups_.end()) {
        RCLCPP_ERROR(node_->get_logger(), "Nieznana nazwa ramienia: %s", active_arm_name.c_str());
        return false;
    }

    moveit::planning_interface::MoveGroupInterface& move_group = *movegroups_[active_arm_name];
    
    geometry_msgs::msg::PoseStamped start_pose = generateStartPose(target_pose, offset);

    move_group.setPoseTarget(start_pose);

    // Ustawiane przy każdym ruchu, bo pushCubeWithPilz zostawia w move_group własne tolerancje
    move_group.setGoalPositionTolerance(position_tolerance);
    move_group.setGoalOrientationTolerance(orientation_tolerance);
<<<<<<< Updated upstream
    move_group.setPlanningTime(planning_time);

    MoveGroupInterface::Plan plan_active;

    // Najpierw Pilz PTP: prosta w przestrzeni stawów od aktualnej pozy, przewidywalna. RRTConnect losuje
    // drogę w przestrzeni stawów i potrafi przeprowadzić ramię przez dzikie pozy, więc jest tylko zapasem,
    // gdy PTP zahacza o stół albo kostki.
    move_group.setPlanningPipelineId("pilz_industrial_motion_planner");
    move_group.setPlannerId("PTP");
    move_group.setStartStateToCurrentState();
    if (move_group.plan(plan_active) == moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_INFO(logger_, "Dojazd ramienia %s: Pilz PTP", active_arm_name.c_str());
        return executePlan(move_group, plan_active);
    }
=======
>>>>>>> Stashed changes

    move_group.setPlanningPipelineId("ompl");
    move_group.setPlannerId("RRTConnect");

    RCLCPP_INFO(logger_, "Planning frame (RRTConnect): %s | Target frame: %s", 
                move_group.getPlanningFrame().c_str(), 
                target_pose.header.frame_id.c_str());
                
    if (move_group.plan(plan_active) != moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_ERROR(logger_, "Nie udało się zaplanować ruchu (RRTConnect) dla ramienia: %s", active_arm_name.c_str());
        return false;
    }

<<<<<<< Updated upstream
    return executePlan(move_group, plan_active);
=======
    return move_group.execute(plan_active) == moveit::core::MoveItErrorCode::SUCCESS;
>>>>>>> Stashed changes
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
    if (move_group.plan(plan_active) == moveit::core::MoveItErrorCode::SUCCESS) {
        return executePlan(move_group, plan_active);
    }
    RCLCPP_WARN(node_->get_logger(), "Nie udało się zaplanować ruchu liniowego (Pilz LIN) dla ramienia: %s: "
                "próba ścieżką kartezjańską", active_arm_name.c_str());

    // Pilz odrzuca całą prostą, gdy któryś przegub nadgarstka przekracza limit przyspieszenia albo IK
    // gubi się w jednym punkcie. Ścieżka kartezjańska MoveIt idzie tą samą prostą, a czas dostaje
    // z parametryzacji, która spowalnia ruch zamiast go odrzucać.
    constexpr double kEefStep = 0.005;
    constexpr double kMinFraction = 0.95;
    moveit_msgs::msg::RobotTrajectory trajectory;
    const double fraction = move_group.computeCartesianPath({final_pose.pose}, kEefStep, 0.0, trajectory, true);
    if (fraction < kMinFraction) {
        RCLCPP_ERROR(node_->get_logger(), "Ścieżka kartezjańska ramienia %s tylko w %.0f%%", active_arm_name.c_str(),
                     100.0 * fraction);
        return false;
    }

<<<<<<< Updated upstream
    MoveGroupInterface::Plan cartesian;
    cartesian.trajectory_ = trajectory;
    return executePlan(move_group, cartesian);
}

bool ArmController::moveArmToNamedPose(const std::string& arm_name, const std::string& pose_name)
{
    using moveit::planning_interface::MoveGroupInterface;

    if (movegroups_.find(arm_name) == movegroups_.end()) {
        RCLCPP_ERROR(node_->get_logger(), "Nieznana nazwa ramienia: %s", arm_name.c_str());
        return false;
    }
    MoveGroupInterface& move_group = *movegroups_[arm_name];

    const auto named = both_arms_.getNamedTargetValues(pose_name);
    std::map<std::string, double> target;
    for (const std::string& joint : move_group.getActiveJoints()) {
        const auto value = named.find(joint);
        if (value == named.end()) {
            RCLCPP_ERROR(node_->get_logger(), "Poza %s nie ma przegubu %s", pose_name.c_str(), joint.c_str());
            return false;
        }
        target[joint] = value->second;
    }

    // Ramię już w pozie: Pilz nie planuje ruchu o zerowej długości.
    const auto state = move_group.getCurrentState(10.0);
    if (state) {
        double distance = 0.0;
        for (const auto& [joint, value] : target) {
            distance = std::max(distance, std::abs(state->getVariablePosition(joint) - value));
        }
        if (distance < 0.01) {
            return true;
        }
    }

    move_group.setStartStateToCurrentState();
    move_group.setJointValueTarget(target);

    MoveGroupInterface::Plan plan;
    move_group.setPlanningPipelineId("pilz_industrial_motion_planner");
    move_group.setPlannerId("PTP");
    bool success = move_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS;

    // Końcowa walidacja ścieżki RRT czasem ją odrzuca, kolejne losowanie zwykle przechodzi.
    move_group.setPlanningPipelineId("ompl");
    move_group.setPlannerId("RRTConnect");
    for (int attempt = 0; attempt < 3 && !success; ++attempt) {
        success = move_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS;
    }

    if (!success) {
        RCLCPP_ERROR(node_->get_logger(), "Nie udało się zaplanować ruchu ramienia %s do pozy %s.", arm_name.c_str(),
                     pose_name.c_str());
        return false;
    }
    return executePlan(move_group, plan);
=======
    return move_group.execute(plan_active) == moveit::core::MoveItErrorCode::SUCCESS;
>>>>>>> Stashed changes
}

bool ArmController::moveToPose(const std::string& pose_name)
{
    both_arms_.setNamedTarget(pose_name);

    // Końcowa walidacja MoveIt sprawdza ścieżkę gęściej niż RRT i czasem ją odrzuca
    // (Computed path is not valid). Kolejne losowanie zwykle przechodzi, a plan trwa ułamek sekundy.
    constexpr int kPlanningAttempts = 3;

    both_arms_.setStartStateToCurrentState();
    moveit::planning_interface::MoveGroupInterface::Plan my_plan;
    bool success = false;
    for (int attempt = 0; attempt < kPlanningAttempts && !success; ++attempt) {
        success = (both_arms_.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
    }


    if (success) {
        //jak nie działa to można async_execute(my_plan)
<<<<<<< Updated upstream
        if (!executePlan(both_arms_, my_plan)) {
=======
        if (both_arms_.execute(my_plan) != moveit::core::MoveItErrorCode::SUCCESS) {
>>>>>>> Stashed changes
            RCLCPP_ERROR(node_->get_logger(), "Nie udało się wykonać ruchu do stałej pozycji.");
            return false;
        }
        RCLCPP_INFO(node_->get_logger(), "Robot powrócił do stałej pozycji!");
        return true;
    } else {
        RCLCPP_ERROR(node_->get_logger(), "Nie udało się zaplanować ruchu do stałej pozycji.");
        return false;
    }
}

bool ArmController::moveThroughPoses(const std::vector<std::string>& pose_names, double tolerance)
{
    const auto state = both_arms_.getCurrentState(10.0);
    if (!state) {
        RCLCPP_ERROR(node_->get_logger(), "Brak aktualnego stanu robota: ręce zostają na miejscu.");
        return false;
    }

    // Trasa od początku z rąk, które już są dalej na niej, mogłaby je przeprowadzić przez przód.
    std::size_t first = 0;
    for (std::size_t i = 0; i < pose_names.size(); ++i) {
        const auto target = both_arms_.getNamedTargetValues(pose_names[i]);
        if (target.empty()) {
            RCLCPP_ERROR(node_->get_logger(), "Brak pozy %s w SRDF.", pose_names[i].c_str());
            return false;
        }

        double distance = 0.0;
        for (const auto& [joint, value] : target) {
            distance = std::max(distance, std::abs(state->getVariablePosition(joint) - value));
        }
        if (distance < tolerance) {
            first = i + 1;
        }
    }

    both_arms_.setPlanningPipelineId("pilz_industrial_motion_planner");
    both_arms_.setPlannerId("PTP");

    bool success = true;
    for (std::size_t i = first; i < pose_names.size() && success; ++i) {
        both_arms_.setNamedTarget(pose_names[i]);

        moveit::planning_interface::MoveGroupInterface::Plan plan;
        if (both_arms_.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
            RCLCPP_ERROR(node_->get_logger(), "Nie udało się zaplanować ruchu (Pilz PTP) do pozy %s.", pose_names[i].c_str());
            success = false;
        } else if (!executePlan(both_arms_, plan)) {
            RCLCPP_ERROR(node_->get_logger(), "Nie udało się wykonać ruchu do pozy %s.", pose_names[i].c_str());
            success = false;
        }
    }

    both_arms_.setPlanningPipelineId(both_arms_pipeline_id_);
    both_arms_.setPlannerId(both_arms_planner_id_);

    return success;
}

bool ArmController::executePlan(
    moveit::planning_interface::MoveGroupInterface& move_group,
    const moveit::planning_interface::MoveGroupInterface::Plan& plan)
{
    return !stopped_ && move_group.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS;
}

void ArmController::stop()
{
    stopped_ = true;

    // Zdarzenie "stop" zatrzymuje w move_group całe wykonywanie, także ruchy pozostałych grup.
    left_arm_.stop();
}

bool ArmController::moveWaist(double yaw, double duration)
{
    if (stopped_) {
        return false;
    }

    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = {yaw};
    point.time_from_start = rclcpp::Duration::from_seconds(duration);

    trajectory_msgs::msg::JointTrajectory trajectory;
    trajectory.joint_names = {"waist_yaw_joint"};
    trajectory.points.push_back(point);
    waist_publisher_->publish(trajectory);

    // Topic nie zwraca wyniku, więc koniec ruchu rozpoznajemy po stanie przegubu.
    constexpr double kYawTolerance = 0.03;
    constexpr double kExtraWait = 2.0;
    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(duration + kExtraWait));

    while (!stopped_ && rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
        const auto state = left_arm_.getCurrentState(1.0);
        if (state && std::abs(state->getVariablePosition("waist_yaw_joint") - yaw) < kYawTolerance) {
            return true;
        }
        rclcpp::sleep_for(std::chrono::milliseconds(50));
    }

    RCLCPP_WARN(node_->get_logger(), "Talia nie osiągnęła pozycji %.2f rad.", yaw);
    return false;
}

void ArmController::setVelocityScaling(double scaling)
{
    for (auto* move_group : {&left_arm_, &right_arm_, &both_arms_}) {
        move_group->setMaxVelocityScalingFactor(scaling);
        move_group->setMaxAccelerationScalingFactor(scaling);
    }
}