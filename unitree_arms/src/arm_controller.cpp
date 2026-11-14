#include "unitree_moveit2/arm_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>

namespace
{
// Referencja kontrolera starsza niż to nie opisuje już komendy (kontroler publikuje stan co 20 ms).
constexpr double kReferenceMaxAge = 1.0;

// Ścieżka kartezjańska: krok, minimalny ułamek pełnego ruchu i próg skoku w przestrzeni przegubów
// (wielokrotność średniego kroku). Bez progu (0) przeskok IK między gałęziami rozwiązań wykonałby się
// jako szybki obrót ramienia poza prostą, także przez stół, którego w scenie nie ma w czasie pchnięcia.
constexpr double kEefStep = 0.005;
constexpr double kMinFraction = 0.95;
constexpr double kJumpThreshold = 5.0;

// Korekta ugięcia: tolerancja orientacji i największa korekta, którą jeszcze uznaje za ugięcie
// (większa to zwykle blokada o stół albo kostkę).
constexpr double kSagAngleTolerance = 0.03;
constexpr double kMaxSagCorrection = 0.10;
constexpr double kMaxSagAngleCorrection = 0.35;

Eigen::Isometry3d PoseToEigen(const geometry_msgs::msg::Pose& pose)
{
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    transform.translation() = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
    transform.linear() = Eigen::Quaterniond(pose.orientation.w, pose.orientation.x, pose.orientation.y,
                                            pose.orientation.z).normalized().toRotationMatrix();
    return transform;
}

geometry_msgs::msg::Pose EigenToPose(const Eigen::Isometry3d& transform)
{
    geometry_msgs::msg::Pose pose;
    pose.position.x = transform.translation().x();
    pose.position.y = transform.translation().y();
    pose.position.z = transform.translation().z();
    const Eigen::Quaterniond q(transform.rotation());
    pose.orientation.x = q.x();
    pose.orientation.y = q.y();
    pose.orientation.z = q.z();
    pose.orientation.w = q.w();
    return pose;
}

double AngleBetween(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b)
{
    return Eigen::AngleAxisd(a.rotation().transpose() * b.rotation()).angle();
}
}

ArmController::ArmController(rclcpp::Node::SharedPtr node,
                             const std::string& left_group_name,
                             const std::string& right_group_name,
                             const std::string& both_group_name)
    : node_(node),
      left_arm_(node, left_group_name),
      right_arm_(node, right_group_name),
      both_arms_(node, both_group_name),
      left_group_name_(left_group_name),
      right_group_name_(right_group_name),
      both_group_name_(both_group_name),
      logger_(rclcpp::get_logger("ArmController"))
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

    // Referencje kontrolerów ramion: <grupa>_controller (left_arm_controller, right_arm_controller).
    // Best effort pasuje i do niezawodnego, i do zawodnego wydawcy.
    for (const std::string& arm_name : {left_group_name_, right_group_name_}) {
        state_subscriptions_.push_back(node_->create_subscription<control_msgs::msg::JointTrajectoryControllerState>(
            "/" + arm_name + "_controller/controller_state", rclcpp::QoS(1).best_effort(),
            [this, arm_name](const control_msgs::msg::JointTrajectoryControllerState::ConstSharedPtr msg) {
                onControllerState(arm_name, msg);
            }));
    }
}

void ArmController::onControllerState(const std::string& arm_name,
                                      const control_msgs::msg::JointTrajectoryControllerState::ConstSharedPtr& msg)
{
    // Humble wypełnia reference i (przestarzałe) desired tym samym punktem.
    const auto& point = !msg->reference.positions.empty() ? msg->reference : msg->desired;
    if (point.positions.size() != msg->joint_names.size()) {
        return;
    }

    Reference reference;
    reference.received = node_->now();
    for (std::size_t i = 0; i < msg->joint_names.size(); ++i) {
        reference.positions[msg->joint_names[i]] = point.positions[i];
    }

    std::lock_guard<std::mutex> lock(reference_mutex_);
    references_[arm_name] = std::move(reference);
}

void ArmController::setPlanFromCommandedState(bool enabled)
{
    plan_from_commanded_state_ = enabled;
    RCLCPP_INFO(logger_, "Plany ramion startują od stanu %s.", enabled ? "zadanego (referencja kontrolera)" : "zmierzonego");
}

bool ArmController::applyReferences(moveit::core::RobotState& state, const std::vector<std::string>& arm_names)
{
    const rclcpp::Time now = node_->now();
    bool all = true;

    std::lock_guard<std::mutex> lock(reference_mutex_);
    for (const std::string& arm_name : arm_names) {
        const auto reference = references_.find(arm_name);
        if (reference == references_.end() || (now - reference->second.received).seconds() > kReferenceMaxAge) {
            all = false;
            continue;
        }
        for (const auto& [joint, position] : reference->second.positions) {
            if (state.getRobotModel()->hasJointModel(joint)) {
                state.setVariablePosition(joint, position);
            }
        }
    }
    state.update();
    return all;
}

moveit::core::RobotStatePtr ArmController::startState(const std::vector<std::string>& arm_names, double wait)
{
    // Pełny stan robota (także talia, której grupy ramion nie planują) z joint_states.
    auto state = left_arm_.getCurrentState(wait);
    if (!state || !plan_from_commanded_state_) {
        return state;
    }

    if (!applyReferences(*state, arm_names) && !warned_no_reference_.exchange(true)) {
        RCLCPP_WARN(logger_, "Brak świeżej referencji kontrolera któregoś z ramion (/<ramię>_controller/controller_state): "
                    "jego plany startują od stanu zmierzonego.");
    }
    return state;
}

bool ArmController::setStart(moveit::planning_interface::MoveGroupInterface& move_group,
                             const std::vector<std::string>& arm_names)
{
    if (!plan_from_commanded_state_) {
        move_group.setStartStateToCurrentState();
        return true;
    }

    const auto state = startState(arm_names);
    if (!state) {
        move_group.setStartStateToCurrentState();
        return false;
    }
    move_group.setStartState(*state);
    return true;
}

std::optional<Eigen::Isometry3d> ArmController::toPlanningFrame(const moveit::core::RobotState& state,
                                                                const geometry_msgs::msg::PoseStamped& target) const
{
    const Eigen::Isometry3d pose = PoseToEigen(target.pose);
    const std::string& frame = target.header.frame_id;
    if (frame.empty() || frame == state.getRobotModel()->getModelFrame()) {
        return pose;
    }
    if (!state.knowsFrameTransform(frame)) {
        RCLCPP_ERROR(logger_, "Rama %s celu nie jest znana modelowi robota.", frame.c_str());
        return std::nullopt;
    }
    return state.getFrameTransform(frame) * pose;
}

std::string ArmController::planningFrame() const
{
    return left_arm_.getPlanningFrame();
}

std::string ArmController::endEffectorLink(const std::string& arm_name)
{
    const auto move_group = movegroups_.find(arm_name);
    return move_group == movegroups_.end() ? std::string() : move_group->second->getEndEffectorLink();
}

std::optional<Eigen::Isometry3d> ArmController::measuredPose(const std::string& arm_name)
{
    const auto move_group = movegroups_.find(arm_name);
    if (move_group == movegroups_.end()) {
        return std::nullopt;
    }
    const auto state = move_group->second->getCurrentState(1.0);
    if (!state) {
        return std::nullopt;
    }
    return state->getGlobalLinkTransform(move_group->second->getEndEffectorLink());
}

std::optional<Eigen::Isometry3d> ArmController::commandedPose(const std::string& arm_name)
{
    const auto move_group = movegroups_.find(arm_name);
    if (move_group == movegroups_.end()) {
        return std::nullopt;
    }
    const auto state = move_group->second->getCurrentState(1.0);
    if (!state || !applyReferences(*state, {arm_name})) {
        return std::nullopt;
    }
    return state->getGlobalLinkTransform(move_group->second->getEndEffectorLink());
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
     double orientation_tolerance,
     double planning_time)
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
    move_group.setPlanningTime(planning_time);

    MoveGroupInterface::Plan plan_active;

    // Najpierw Pilz PTP: prosta w przestrzeni stawów od aktualnej pozy, przewidywalna. RRTConnect losuje
    // drogę w przestrzeni stawów i potrafi przeprowadzić ramię przez dzikie pozy, więc jest tylko zapasem,
    // gdy PTP zahacza o stół albo kostki. Oba od tego samego stanu startowego (setStart).
    setStart(move_group, {active_arm_name});
    move_group.setPlanningPipelineId("pilz_industrial_motion_planner");
    move_group.setPlannerId("PTP");
    if (move_group.plan(plan_active) == moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_INFO(logger_, "Dojazd ramienia %s: Pilz PTP", active_arm_name.c_str());
        return executePlan(move_group, plan_active);
    }

    move_group.setPlanningPipelineId("ompl");
    move_group.setPlannerId("RRTConnect");

    RCLCPP_INFO(logger_, "Planning frame (RRTConnect): %s | Target frame: %s",
                move_group.getPlanningFrame().c_str(),
                target_pose.header.frame_id.c_str());

    if (move_group.plan(plan_active) != moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_ERROR(logger_, "Nie udało się zaplanować ruchu (RRTConnect) dla ramienia: %s", active_arm_name.c_str());
        return false;
    }

    return executePlan(move_group, plan_active);
}

bool ArmController::linearMove(const std::string& arm_name,
                               moveit::planning_interface::MoveGroupInterface& move_group,
                               const moveit::core::RobotState& start,
                               const geometry_msgs::msg::Pose& target,
                               double partial_fraction,
                               double* fraction)
{
    using moveit::planning_interface::MoveGroupInterface;

    if (fraction != nullptr) {
        *fraction = 0.0;
    }

    if (plan_from_commanded_state_) {
        move_group.setStartState(start);
    } else {
        move_group.setStartStateToCurrentState();
    }

    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = move_group.getPlanningFrame();
    goal.pose = target;
    move_group.setPoseTarget(goal);

    // Zabezpieczenia tolerancji dla Pilza
    move_group.setGoalPositionTolerance(0.01);
    move_group.setGoalOrientationTolerance(0.05);

    move_group.setPlanningPipelineId("pilz_industrial_motion_planner");
    move_group.setPlannerId("LIN");

    MoveGroupInterface::Plan plan_active;
    if (move_group.plan(plan_active) == moveit::core::MoveItErrorCode::SUCCESS) {
        if (!executePlan(move_group, plan_active)) {
            return false;
        }
        if (fraction != nullptr) {
            *fraction = 1.0;
        }
        return true;
    }
    RCLCPP_WARN(node_->get_logger(), "Nie udało się zaplanować ruchu liniowego (Pilz LIN) dla ramienia: %s: "
                "próba ścieżką kartezjańską", arm_name.c_str());

    // Pilz odrzuca całą prostą, gdy któryś przegub nadgarstka przekracza limit przyspieszenia albo IK
    // gubi się w jednym punkcie. Ścieżka kartezjańska MoveIt idzie tą samą prostą, a czas dostaje
    // z parametryzacji, która spowalnia ruch zamiast go odrzucać. Próg skoku obcina ją przed przeskokiem
    // IK do innej gałęzi rozwiązań: taki przeskok to obrót ramienia poza prostą.
    moveit_msgs::msg::RobotTrajectory trajectory;
    const double achieved = move_group.computeCartesianPath({target}, kEefStep, kJumpThreshold, trajectory, true);
    if (achieved < kMinFraction && achieved < partial_fraction) {
        RCLCPP_ERROR(node_->get_logger(), "Ścieżka kartezjańska ramienia %s tylko w %.0f%%", arm_name.c_str(),
                     100.0 * achieved);
        return false;
    }
    if (trajectory.joint_trajectory.points.size() < 2) {
        RCLCPP_ERROR(node_->get_logger(), "Ścieżka kartezjańska ramienia %s jest pusta", arm_name.c_str());
        return false;
    }
    if (achieved < kMinFraction) {
        RCLCPP_WARN(node_->get_logger(), "Ścieżka kartezjańska ramienia %s tylko w %.0f%%: wykonuję tę część",
                    arm_name.c_str(), 100.0 * achieved);
    }

    MoveGroupInterface::Plan cartesian;
    cartesian.trajectory_ = trajectory;
    if (!executePlan(move_group, cartesian)) {
        return false;
    }
    if (fraction != nullptr) {
        *fraction = achieved;
    }
    return true;
}

bool ArmController::pushCubeWithPilz(
     const std::string& active_arm_name,
     tf2::Vector3 push_offset,
     double partial_fraction,
     double* fraction)
{
    if (movegroups_.find(active_arm_name) == movegroups_.end()) {
        RCLCPP_ERROR(node_->get_logger(), "Nieznana nazwa ramienia: %s", active_arm_name.c_str());
        return false;
    }

    moveit::planning_interface::MoveGroupInterface& move_group = *movegroups_[active_arm_name];

    // Poza, od której liczony jest ruch: z planowaniem od stanu zadanego ta, którą trzyma komenda
    // (bez ugięcia), inaczej zmierzona (z ugięciem, które ruch względny dokłada do celu).
    const auto start = startState({active_arm_name});
    if (!start) {
        RCLCPP_ERROR(node_->get_logger(), "Brak aktualnego stanu robota: ramię %s zostaje na miejscu.", active_arm_name.c_str());
        return false;
    }
    Eigen::Isometry3d pose = start->getGlobalLinkTransform(move_group.getEndEffectorLink());

    RCLCPP_INFO(node_->get_logger(), "Planning frame (Pilz LIN względny): %s | Poza %s X: %.3f, Y: %.3f, Z: %.3f | "
                "ruch o (%.3f, %.3f, %.3f)",
                move_group.getPlanningFrame().c_str(), plan_from_commanded_state_ ? "zadana" : "zmierzona",
                pose.translation().x(), pose.translation().y(), pose.translation().z(),
                push_offset.x(), push_offset.y(), push_offset.z());

    pose.translation() += Eigen::Vector3d(push_offset.x(), push_offset.y(), push_offset.z());
    return linearMove(active_arm_name, move_group, *start, EigenToPose(pose), partial_fraction, fraction);
}

bool ArmController::moveLinearTo(const std::string& arm_name,
                                 const geometry_msgs::msg::PoseStamped& target,
                                 double partial_fraction,
                                 double* fraction)
{
    if (movegroups_.find(arm_name) == movegroups_.end()) {
        RCLCPP_ERROR(node_->get_logger(), "Nieznana nazwa ramienia: %s", arm_name.c_str());
        return false;
    }

    moveit::planning_interface::MoveGroupInterface& move_group = *movegroups_[arm_name];
    const auto start = startState({arm_name});
    if (!start) {
        RCLCPP_ERROR(node_->get_logger(), "Brak aktualnego stanu robota: ramię %s zostaje na miejscu.", arm_name.c_str());
        return false;
    }
    const auto goal = toPlanningFrame(*start, target);
    if (!goal) {
        return false;
    }
    return linearMove(arm_name, move_group, *start, EigenToPose(*goal), partial_fraction, fraction);
}

ArmController::Reach ArmController::checkReach(const std::string& arm_name,
                                               const geometry_msgs::msg::PoseStamped& attack,
                                               double hover_height,
                                               const tf2::Vector3& push_offset,
                                               double waist_yaw)
{
    Reach reach;
    const auto group = movegroups_.find(arm_name);
    if (group == movegroups_.end()) {
        RCLCPP_ERROR(node_->get_logger(), "Nieznana nazwa ramienia: %s", arm_name.c_str());
        return reach;
    }
    moveit::planning_interface::MoveGroupInterface& move_group = *group->second;

    const auto start = startState({arm_name}, 1.0);
    if (!start) {
        return reach;
    }
    moveit::core::RobotState state(*start);
    if (state.getRobotModel()->hasJointModel("waist_yaw_joint")) {
        state.setVariablePosition("waist_yaw_joint", waist_yaw);
        state.update();
    }

    const auto goal = toPlanningFrame(state, attack);
    if (!goal) {
        return reach;
    }
    Eigen::Isometry3d hover = *goal;
    hover.translation().z() += std::max(0.0, hover_height);

    // Te same planery co sam ruch, tylko bez wykonania: Pilz PTP do zawisu, Pilz LIN w dół i wzdłuż pchnięcia,
    // ścieżka kartezjańska tam, gdzie LIN zawodzi. Własne rozwiązanie IK i ścieżka kartezjańska z dziesięciu
    // punktów, którą względny próg skoku ucina po pierwszym, źle oceniały osiągalne zejścia (8-9%).
    // Zwraca osiągnięty ułamek drogi i przestawia state na koniec ruchu.
    const auto plan = [&](const Eigen::Isometry3d& target, const char* planner, bool avoid_collisions) {
        move_group.setStartState(state);
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = move_group.getPlanningFrame();
        pose.pose = EigenToPose(target);
        move_group.setPoseTarget(pose);
        move_group.setGoalPositionTolerance(0.01);
        move_group.setGoalOrientationTolerance(0.05);
        move_group.setPlanningPipelineId("pilz_industrial_motion_planner");
        move_group.setPlannerId(planner);

        moveit::planning_interface::MoveGroupInterface::Plan result;
        double fraction = 0.0;
        if (move_group.plan(result) == moveit::core::MoveItErrorCode::SUCCESS) {
            fraction = 1.0;
        } else if (std::string(planner) == "LIN") {
            fraction = move_group.computeCartesianPath({pose.pose}, kEefStep, kJumpThreshold, result.trajectory_,
                                                       avoid_collisions);
        }
        const auto& points = result.trajectory_.joint_trajectory.points;
        if (fraction > 0.0 && !points.empty()) {
            state.setVariablePositions(result.trajectory_.joint_trajectory.joint_names, points.back().positions);
            state.update();
        }
        return fraction;
    };

    // Gdzie PTP nie ma rozwiązania, dojazd planuje RRTConnect: wtedy wystarczy IK zawisu.
    constexpr double kIkTimeout = 0.1;
    const auto* group_model = state.getJointModelGroup(move_group.getName());
    reach.hover = plan(hover, "PTP", true) > 0.0 ||
        (group_model != nullptr && state.setFromIK(group_model, hover, move_group.getEndEffectorLink(), kIkTimeout));
    if (!reach.hover) {
        return reach;
    }
    state.update();
    reach.descent = hover_height > 0.0 ? plan(*goal, "LIN", true) : 1.0;

    if (reach.descent >= kMinFraction) {
        Eigen::Isometry3d end = *goal;
        end.translation() += Eigen::Vector3d(push_offset.x(), push_offset.y(), push_offset.z());
        reach.push = plan(end, "LIN", false);
    }

    move_group.setStartStateToCurrentState();
    return reach;
}

bool ArmController::correctSag(const std::string& arm_name, const geometry_msgs::msg::PoseStamped& target,
                               int iterations, double tolerance, double settle_time)
{
    if (!plan_from_commanded_state_ || iterations <= 0) {
        return true;
    }
    const auto group = movegroups_.find(arm_name);
    if (group == movegroups_.end()) {
        RCLCPP_ERROR(node_->get_logger(), "Nieznana nazwa ramienia: %s", arm_name.c_str());
        return false;
    }
    moveit::planning_interface::MoveGroupInterface& move_group = *group->second;
    const std::string link = move_group.getEndEffectorLink();
    const auto settle = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(settle_time));

    for (int iteration = 0; iteration <= iterations && !stopped_; ++iteration) {
        // Ramię dochodzi do równowagi PD z grawitacją dopiero po ruchu.
        rclcpp::sleep_for(settle);

        const auto measured_state = move_group.getCurrentState(1.0);
        auto commanded_state = move_group.getCurrentState(1.0);
        if (!measured_state || !commanded_state || !applyReferences(*commanded_state, {arm_name})) {
            RCLCPP_WARN(logger_, "Korekta ugięcia ramienia %s pominięta: brak stanu albo referencji kontrolera.", arm_name.c_str());
            return true;
        }
        const auto goal = toPlanningFrame(*measured_state, target);
        if (!goal) {
            return false;
        }

        const Eigen::Isometry3d measured = measured_state->getGlobalLinkTransform(link);
        const Eigen::Isometry3d commanded = commanded_state->getGlobalLinkTransform(link);
        const Eigen::Vector3d error = measured.translation() - goal->translation();
        const Eigen::Vector3d sag = measured.translation() - commanded.translation();
        const double angle = AngleBetween(measured, *goal);

        RCLCPP_INFO(logger_, "Ugięcie ramienia %s (korekta %d): zmierzona - cel (%+.3f, %+.3f, %+.3f) m, %.3f rad; "
                    "zmierzona - zadana (%+.3f, %+.3f, %+.3f) m, %.3f rad",
                    arm_name.c_str(), iteration, error.x(), error.y(), error.z(), angle,
                    sag.x(), sag.y(), sag.z(), AngleBetween(measured, commanded));

        if ((error.norm() < tolerance && angle < kSagAngleTolerance) || iteration == iterations) {
            return true;
        }

        // Komenda, przy której zmierzona poza trafia w cel, jeśli ugięcie (w ramie nadgarstka) się nie zmieni.
        const Eigen::Isometry3d corrected = *goal * measured.inverse() * commanded;
        if ((corrected.translation() - goal->translation()).norm() > kMaxSagCorrection ||
            AngleBetween(corrected, *goal) > kMaxSagAngleCorrection) {
            RCLCPP_WARN(logger_, "Korekta ugięcia ramienia %s przerwana: uchyb jest większy niż ugięcie "
                        "(%.0f mm), ramię opiera się pewnie o stół albo kostkę.", arm_name.c_str(),
                        1000.0 * (corrected.translation() - goal->translation()).norm());
            return true;
        }

        if (!linearMove(arm_name, move_group, *commanded_state, EigenToPose(corrected), 1.0, nullptr)) {
            RCLCPP_WARN(logger_, "Ruch korekty ugięcia ramienia %s się nie udał.", arm_name.c_str());
            return false;
        }
    }
    return true;
}

std::optional<Eigen::Isometry3d> ArmController::descendUntilContact(const std::string& arm_name, double max_descent,
                                                                    double velocity_scaling, double threshold,
                                                                    double settle_time)
{
    using moveit::planning_interface::MoveGroupInterface;

    if (!plan_from_commanded_state_) {
        RCLCPP_WARN(logger_, "Próbkowanie stołu wymaga planowania od stanu zadanego: pominięte.");
        return std::nullopt;
    }
    const auto group = movegroups_.find(arm_name);
    if (group == movegroups_.end()) {
        RCLCPP_ERROR(node_->get_logger(), "Nieznana nazwa ramienia: %s", arm_name.c_str());
        return std::nullopt;
    }
    MoveGroupInterface& move_group = *group->second;
    const std::string link = move_group.getEndEffectorLink();

    // Ugięcie w spoczynku przed ruchem: kontakt to dopiero przyrost ponad nie.
    rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(settle_time)));
    const auto measured_state = move_group.getCurrentState(1.0);
    auto commanded_state = move_group.getCurrentState(1.0);
    if (!measured_state || !commanded_state || !applyReferences(*commanded_state, {arm_name})) {
        RCLCPP_WARN(logger_, "Próbkowanie stołu pominięte: brak stanu albo referencji kontrolera ramienia %s.", arm_name.c_str());
        return std::nullopt;
    }
    const double rest_lag = measured_state->getGlobalLinkTransform(link).translation().z() -
        commanded_state->getGlobalLinkTransform(link).translation().z();

    Eigen::Isometry3d goal = commanded_state->getGlobalLinkTransform(link);
    goal.translation().z() -= max_descent;

    move_group.setStartState(*commanded_state);
    geometry_msgs::msg::PoseStamped target;
    target.header.frame_id = move_group.getPlanningFrame();
    target.pose = EigenToPose(goal);
    move_group.setPoseTarget(target);
    move_group.setGoalPositionTolerance(0.01);
    move_group.setGoalOrientationTolerance(0.05);
    move_group.setPlanningPipelineId("pilz_industrial_motion_planner");
    move_group.setPlannerId("LIN");
    move_group.setMaxVelocityScalingFactor(velocity_scaling);
    move_group.setMaxAccelerationScalingFactor(velocity_scaling);

    MoveGroupInterface::Plan plan;
    const bool planned = move_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS;
    move_group.setMaxVelocityScalingFactor(velocity_scaling_);
    move_group.setMaxAccelerationScalingFactor(velocity_scaling_);
    if (!planned || plan.trajectory_.joint_trajectory.points.empty()) {
        RCLCPP_WARN(logger_, "Próbkowanie stołu: nie udało się zaplanować zejścia ramienia %s o %.3f m.", arm_name.c_str(), max_descent);
        return std::nullopt;
    }

    const double duration = rclcpp::Duration(plan.trajectory_.joint_trajectory.points.back().time_from_start).seconds();
    if (stopped_ || move_group.asyncExecute(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
        return std::nullopt;
    }

    // Kontakt: zadana schodzi dalej, a zmierzona stoi na blacie. Bez niego ruch kończy się sam.
    std::optional<Eigen::Isometry3d> contact;
    double lag = 0.0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(duration + 1.0));
    while (!stopped_ && rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
        rclcpp::sleep_for(std::chrono::milliseconds(10));
        const auto measured = move_group.getCurrentState(0.1);
        if (!measured) {
            continue;
        }
        auto commanded = std::make_shared<moveit::core::RobotState>(*measured);
        if (!applyReferences(*commanded, {arm_name})) {
            continue;
        }
        const Eigen::Isometry3d measured_pose = measured->getGlobalLinkTransform(link);
        lag = measured_pose.translation().z() - commanded->getGlobalLinkTransform(link).translation().z() - rest_lag;
        if (lag > threshold) {
            move_group.stop();
            contact = measured_pose;
            break;
        }
    }

    if (!contact) {
        RCLCPP_WARN(logger_, "Próbkowanie stołu: ramię %s zeszło o %.3f m bez kontaktu (ostatni przyrost %.1f mm).",
                    arm_name.c_str(), max_descent, 1000.0 * lag);
        return std::nullopt;
    }

    RCLCPP_INFO(logger_, "Próbkowanie stołu: kontakt ramienia %s przy nadgarstku na z=%.3f (zadana o %.1f mm niżej niż w spoczynku).",
                arm_name.c_str(), contact->translation().z(), 1000.0 * lag);
    return contact;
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

    // Ramię już w pozie: Pilz nie planuje ruchu o zerowej długości. Z planowaniem od stanu zadanego
    // porównuje komendę: zmierzone ramię stoi od niej dalej o ugięcie.
    const auto state = startState({arm_name});
    if (state) {
        double distance = 0.0;
        for (const auto& [joint, value] : target) {
            distance = std::max(distance, std::abs(state->getVariablePosition(joint) - value));
        }
        if (distance < 0.01) {
            return true;
        }
    }

    setStart(move_group, {arm_name});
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
}

bool ArmController::moveToPose(const std::string& pose_name)
{
    both_arms_.setNamedTarget(pose_name);

    // Końcowa walidacja MoveIt sprawdza ścieżkę gęściej niż RRT i czasem ją odrzuca
    // (Computed path is not valid). Kolejne losowanie zwykle przechodzi, a plan trwa ułamek sekundy.
    constexpr int kPlanningAttempts = 3;

    setStart(both_arms_, {left_group_name_, right_group_name_});
    moveit::planning_interface::MoveGroupInterface::Plan my_plan;
    bool success = false;
    for (int attempt = 0; attempt < kPlanningAttempts && !success; ++attempt) {
        success = (both_arms_.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
    }


    if (success) {
        //jak nie działa to można async_execute(my_plan)
        if (!executePlan(both_arms_, my_plan)) {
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
    const std::vector<std::string> arms{left_group_name_, right_group_name_};
    const auto state = startState(arms);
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
        setStart(both_arms_, arms);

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

bool ArmController::atNamedPose(const std::string& pose_name, double tolerance, const std::string& arm_name)
{
    const auto group = movegroups_.find(arm_name);
    if (!arm_name.empty() && group == movegroups_.end()) {
        return false;
    }
    const auto state = startState({left_group_name_, right_group_name_});
    const auto target = both_arms_.getNamedTargetValues(pose_name);
    if (!state || target.empty()) {
        return false;
    }
    const auto joints = arm_name.empty() ? both_arms_.getActiveJoints() : group->second->getActiveJoints();
    for (const std::string& joint : joints) {
        const auto value = target.find(joint);
        if (value == target.end() || std::abs(state->getVariablePosition(joint) - value->second) >= tolerance) {
            return false;
        }
    }
    return true;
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

    // Topic nie zwraca wyniku, więc koniec ruchu rozpoznajemy po stanie przegubu. W symulacji talia staje
    // 0.035 rad przed celem (PD pod ciężarem wysuniętej ręki); plany biorą potem jej zmierzoną pozycję.
    constexpr double kYawTolerance = 0.05;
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
    velocity_scaling_ = scaling;
    for (auto* move_group : {&left_arm_, &right_arm_, &both_arms_}) {
        move_group->setMaxVelocityScalingFactor(scaling);
        move_group->setMaxAccelerationScalingFactor(scaling);
    }
}
