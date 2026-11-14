#include <algorithm>
#include <chrono>
#include <cstdio>
#include <functional>
#include <moveit/collision_detection/collision_matrix.h>
#include "unitree_moveit2/unitree_moveit_interface.hpp"

namespace
{
constexpr double kCubeSize = 0.05;

// Obecna dłoń w ramce nadgarstka (z URDF): odległość do czubków palców i do grzbietu dłoni.
// Do aktualizacji po wymianie dłoni.
constexpr double kHandTipOffset = 0.1715;
constexpr double kHandBackOffset = 0.008;

constexpr double kAttackClearance = 0.03;  // Szczelina między dłonią a kostką przed pchnięciem
constexpr double kHandTipOverlap = 0.01;   // Palce sięgają tyle za środek kostki, ale nie do następnej
constexpr double kWristAboveCube = 0.04;   // Trzyma spód dłoni nad blatem
constexpr double kPushDistance = 0.05;     // Droga kostki: dłuższa nie mieści się w zasięgu ramienia przy cube_2
constexpr double kRetreatDistance = 0.05;  // Odjazd dłoni od kostki po pchnięciu

// Lewe ramię pcha kostkę w +y, a prawe w -y (grzbietem dłoni, na zewnątrz), bo tak mają największy zasięg.
double pushSide(const std::string& arm_name)
{
    return arm_name == "right_arm" ? -1.0 : 1.0;
}

std::string FormatPosition(const char* label, double x, double y, double z)
{
    char text[96];
    std::snprintf(text, sizeof(text), " %s (%.3f, %.3f, %.3f)", label, x, y, z);
    return text;
}
}

UnitreeMoveitInterface::UnitreeMoveitInterface(rclcpp::Node::SharedPtr node)
    : node_(node),
      arm_controller_(node, "left_arm", "right_arm"),
      collision_manager_(node),
      tf_buffer_(node->get_clock()),
      tf_listener_(tf_buffer_)
{
}

std::optional<geometry_msgs::msg::PoseStamped> UnitreeMoveitInterface::getTransformByName(const std::string& name)
{
    try
    {
        // Poprawione zapytanie TF2 dla ROS 2 Humble z timeoutem jako tf2::duration
        geometry_msgs::msg::TransformStamped transformStamped = tf_buffer_.lookupTransform(
            "pelvis", name, tf2::TimePointZero, tf2::durationFromSec(0.5)
        );

        geometry_msgs::msg::PoseStamped pose;
        pose.header.stamp = transformStamped.header.stamp;
        pose.header.frame_id = "pelvis";
        pose.pose.position.x = transformStamped.transform.translation.x;
        pose.pose.position.y = transformStamped.transform.translation.y;
        pose.pose.position.z = transformStamped.transform.translation.z;
        pose.pose.orientation = transformStamped.transform.rotation;

        return pose;
    }
    catch (const tf2::TransformException &ex)
    {
        RCLCPP_WARN(node_->get_logger(), "Nie udało się pobrać TF dla ramki '%s': %s", name.c_str(), ex.what());
        return std::nullopt;
    }
}

void UnitreeMoveitInterface::init()
{
    RCLCPP_INFO(node_->get_logger(), "Inicjalizacja sceny planowania MoveIt...");
    for(int i = 1; i <= 4; i++)
    {
        std::string new_cube_name = "cube_" + std::to_string(i);
        auto cube_opt = getTransformByName(new_cube_name);

        if(cube_opt.has_value())
        {
            // Przekazujemy cały PoseStamped, bo collision_manager teraz tego oczekuje
            collision_manager_.addCube(new_cube_name, cube_opt.value(), 0.05);
            cubes_pos_[new_cube_name] = cube_opt.value();
        }
        else
        {
            RCLCPP_WARN(node_->get_logger(), "Nie udało się pobrać TF dla kostki: %s", new_cube_name.c_str());
        }
    }

    auto table_opt = getTransformByName("table");
    if(table_opt.has_value())
    {
        collision_manager_.addTable("table", table_opt.value(), tf2::Vector3{1.8, 0.8, 0.72});
    }
    else
    {
        RCLCPP_WARN(node_->get_logger(), "Nie udało się pobrać TF dla stołu.");
    }
}

bool UnitreeMoveitInterface::moveToCube(const std::string& cube_name, const std::string& arm_name)
{
    if (cubes_pos_.find(cube_name) == cubes_pos_.end()) {
        RCLCPP_ERROR(node_->get_logger(), "Nie znaleziono kostki o nazwie: %s", cube_name.c_str());
        return false;
    }

    geometry_msgs::msg::PoseStamped cube_pose = cubes_pos_[cube_name];
    // geometry_msgs::msg::PoseStamped new_pose = arm_controller_.generateStartPose(cube_pose, tf2::Vector3{0.0, 0.10, 0.10});
    // collision_manager_.addCube("test", new_pose);

    // Dłoń staje przy ścianie kostki od strony przeciwnej do kierunku pchania, na wysokości kostki.
    // Pchnięcie startuje z miejsca, w którym dłoń faktycznie stanęła, więc tolerancja musi być
    // wyraźnie mniejsza od kostki.
    return arm_controller_.moveSingleArmWithCollisionAvoidance(
        arm_name,
        cube_pose,
        tf2::Vector3{
            kHandTipOverlap - kHandTipOffset,
            -pushSide(arm_name) * (kCubeSize / 2.0 + kAttackClearance + kHandBackOffset),
            kWristAboveCube},
        0.005,
        0.05);
}

bool UnitreeMoveitInterface::moveWithCube(const std::string& cube_name, const std::string& arm_name)
{
    if (cubes_pos_.find(cube_name) == cubes_pos_.end()) {
        RCLCPP_ERROR(node_->get_logger(), "Nie znaleziono kostki o nazwie: %s", cube_name.c_str());
        return false;
    }

    // Ta sama oś kostki, wzdłuż której moveToCube ustawił dłoń.
    tf2::Quaternion cube_orientation;
    tf2::fromMsg(cubes_pos_[cube_name].pose.orientation, cube_orientation);
    const tf2::Vector3 direction = tf2::quatRotate(cube_orientation, tf2::Vector3{0.0, pushSide(arm_name), 0.0});

    // Dłoń ma dotknąć kostki, a MoveIt odrzuca każdy plan przechodzący przez obiekt kolizyjny.
    collision_manager_.removeObject(cube_name);

    const bool success = arm_controller_.pushCubeWithPilz(arm_name, direction * (kAttackClearance + kPushDistance));

    // Odjazd przed powrotem kostki do sceny: inaczej kolejny plan startowałby w kolizji z dotykaną kostką.
    // Wykonywany także po nieudanym pchnięciu, bo ruch mógł się przerwać przy samej kostce.
    if(!arm_controller_.pushCubeWithPilz(arm_name, -direction * kRetreatDistance))
    {
        RCLCPP_WARN(node_->get_logger(), "Nie udało się odsunąć dłoni ramienia %s od kostki.", arm_name.c_str());
    }

    const geometry_msgs::msg::PoseStamped start_pose = cubes_pos_[cube_name];
    geometry_msgs::msg::PoseStamped new_pose = getTransformByName(cube_name).value_or(start_pose);

    const tf2::Vector3 start_position{start_pose.pose.position.x, start_pose.pose.position.y, start_pose.pose.position.z};
    const tf2::Vector3 new_position{new_pose.pose.position.x, new_pose.pose.position.y, new_pose.pose.position.z};

    // TF może nie pokazywać ruchu (statyczny mock, opóźniona percepcja). Stara pozycja wypadłaby wtedy
    // w miejscu, przez które przejechała dłoń, i kolejny plan startowałby w kolizji.
    if(success && new_position.distance(start_position) < kCubeSize / 2.0)
    {
        const tf2::Vector3 expected_position = start_position + direction * kPushDistance;
        new_pose.pose.position.x = expected_position.x();
        new_pose.pose.position.y = expected_position.y();
        new_pose.pose.position.z = expected_position.z();
    }

    cubes_pos_[cube_name] = new_pose;
    collision_manager_.addCube(cube_name, new_pose, kCubeSize);

    return success;
}

bool UnitreeMoveitInterface::hasTransform(const std::string& name)
{
    // Z buforem na błąd tf2 nie drukuje ostrzeżenia o nieznanej ramce, a czekanie na wizję
    // sprawdza ramki co chwilę.
    std::string error;
    return tf_buffer_.canTransform("pelvis", name, tf2::TimePointZero, &error);
}

void UnitreeMoveitInterface::clearScene()
{
    collision_manager_.removeAllObjects();
    cubes_pos_.clear();
    cube_sizes_.clear();
    cube_colors_.clear();
    table_pose_.reset();
}

void UnitreeMoveitInterface::setCube(const std::string& cube_name, const geometry_msgs::msg::PoseStamped& pose, double size,
                                     const std::optional<std_msgs::msg::ColorRGBA>& color)
{
    cubes_pos_[cube_name] = pose;
    cube_sizes_[cube_name] = size;
    cube_colors_[cube_name] = color;
    collision_manager_.addCube(cube_name, pose, size, color);
}

void UnitreeMoveitInterface::setTable(const geometry_msgs::msg::PoseStamped& pose, const tf2::Vector3& size,
                                      double safety_margin)
{
    table_pose_ = pose;
    table_size_ = size;
    table_margin_ = std::clamp(safety_margin, 0.0, 0.5 * size.z());
    collision_manager_.addTable("table", pose, size);
}

void UnitreeMoveitInterface::placeTable(double drop)
{
    if(!table_pose_)
    {
        return;
    }

    geometry_msgs::msg::PoseStamped pose = *table_pose_;
    tf2::Vector3 size = table_size_;
    const double lowered = std::clamp(drop, 0.0, 0.5 * table_size_.z());
    size.setZ(table_size_.z() - lowered);
    pose.pose.position.z -= 0.5 * lowered;
    collision_manager_.addTable("table", pose, size);
}

bool UnitreeMoveitInterface::moveToAttackPose(
    const std::string& arm_name,
    const geometry_msgs::msg::PoseStamped& attack_pose,
    double position_tolerance,
    double orientation_tolerance,
    double planning_time)
{
    AttackOptions options;
    options.position_tolerance = position_tolerance;
    options.orientation_tolerance = orientation_tolerance;
    options.planning_time = planning_time;
    return moveToAttackPose(arm_name, attack_pose, options);
}

bool UnitreeMoveitInterface::moveToAttackPose(
    const std::string& arm_name,
    const geometry_msgs::msg::PoseStamped& attack_pose,
    const AttackOptions& options)
{
    // Udany plan powstaje w ułamku sekundy, a nieosiągalny cel zużywa cały budżet czasu,
    // którego zadanie ma tylko minutę: stąd krótki domyślny czas planowania.
    geometry_msgs::msg::PoseStamped approach = attack_pose;
    const double hover = std::max(0.0, options.hover_height);
    approach.pose.position.z += hover;

    if(!arm_controller_.moveSingleArmWithCollisionAvoidance(
        arm_name,
        approach,
        tf2::Vector3{0.0, 0.0, 0.0},
        options.position_tolerance,
        options.orientation_tolerance,
        options.planning_time))
    {
        return false;
    }

    // Ugięcie mierzone i poprawiane nad kostką: opadająca dłoń nie dotyka tam stołu.
    if((hover <= 0.0 || options.sag_correction_above) &&
       !arm_controller_.correctSag(arm_name, approach, options.sag_correction_iterations,
                                   options.sag_correction_tolerance, options.settle_time))
    {
        RCLCPP_WARN(node_->get_logger(), "Korekta ugięcia ramienia %s nad pozą ataku się nie udała.", arm_name.c_str());
    }

    if(hover > 0.0)
    {
        logArmPose(arm_name, "Nad pozą ataku", approach);

        // Pionowo w dół od pozy zadanej: z planowaniem od stanu zadanego korekta ugięcia zostaje.
        if(!arm_controller_.pushCubeWithPilz(arm_name, tf2::Vector3{0.0, 0.0, -hover}))
        {
            RCLCPP_WARN(node_->get_logger(), "Zejście ramienia %s do pozy ataku się nie udało.", arm_name.c_str());
            return false;
        }

        if(!arm_controller_.correctSag(arm_name, attack_pose, options.sag_correction_iterations,
                                       options.sag_correction_tolerance, options.settle_time))
        {
            RCLCPP_WARN(node_->get_logger(), "Korekta ugięcia ramienia %s w pozie ataku się nie udała.", arm_name.c_str());
        }
    }

    logArmPose(arm_name, "Poza ataku", attack_pose);
    return true;
}

bool UnitreeMoveitInterface::moveLinearTo(const std::string& arm_name, const geometry_msgs::msg::PoseStamped& pose,
                                          const AttackOptions& options)
{
    if(!arm_controller_.moveLinearTo(arm_name, pose))
    {
        return false;
    }
    if(!arm_controller_.correctSag(arm_name, pose, options.sag_correction_iterations,
                                   options.sag_correction_tolerance, options.settle_time))
    {
        RCLCPP_WARN(node_->get_logger(), "Korekta ugięcia ramienia %s się nie udała.", arm_name.c_str());
    }
    return true;
}

bool UnitreeMoveitInterface::moveLinearBy(const std::string& arm_name, const tf2::Vector3& offset)
{
    return arm_controller_.pushCubeWithPilz(arm_name, offset);
}

std::optional<geometry_msgs::msg::PoseStamped> UnitreeMoveitInterface::probeTable(
    const std::string& arm_name, double max_descent, double velocity_scaling, double threshold, double settle_time)
{
    // Płytka ma dotknąć blatu: z blatem (i jego marginesem) w scenie MoveIt nie zaplanuje zejścia.
    for(const auto& [cube_name, pose] : cubes_pos_)
    {
        collision_manager_.removeObject(cube_name);
    }
    if(table_pose_)
    {
        collision_manager_.removeObject("table");
    }

    const auto contact = arm_controller_.descendUntilContact(arm_name, max_descent, velocity_scaling, threshold, settle_time);

    // Z blatu w górę jeszcze bez stołu w scenie: dłoń leży w jego marginesie, z którego MoveIt nie zaplanuje
    // ruchu. Bez kontaktu z powrotem na wysokość startu (dłoń mogła zejść pod szacowany blat).
    constexpr double kLiftAfterContact = 0.03;
    const double lift = contact ? kLiftAfterContact : max_descent;
    if(!arm_controller_.pushCubeWithPilz(arm_name, tf2::Vector3{0.0, 0.0, lift}))
    {
        RCLCPP_WARN(node_->get_logger(), "Próbkowanie stołu: nie udało się unieść dłoni ramienia %s o %.2f m.",
                    arm_name.c_str(), lift);
    }

    for(const auto& [cube_name, pose] : cubes_pos_)
    {
        collision_manager_.addCube(cube_name, pose, cube_sizes_[cube_name], cube_colors_[cube_name]);
    }
    placeTable(0.0);

    if(!contact)
    {
        return std::nullopt;
    }

    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = arm_controller_.planningFrame();
    pose.header.stamp = node_->now();
    pose.pose.position.x = contact->translation().x();
    pose.pose.position.y = contact->translation().y();
    pose.pose.position.z = contact->translation().z();
    const Eigen::Quaterniond q(contact->rotation());
    pose.pose.orientation.x = q.x();
    pose.pose.orientation.y = q.y();
    pose.pose.orientation.z = q.z();
    pose.pose.orientation.w = q.w();
    return pose;
}

bool UnitreeMoveitInterface::moveWithCubes(
    const std::vector<std::string>& cube_names,
    const std::string& arm_name,
    const tf2::Vector3& hand_offset,
    const tf2::Vector3& cube_offset,
    double retreat_distance,
    const std::vector<std::string>& ignored_cubes,
    double retreat_lift,
    double min_push_fraction,
    double* cube_fraction,
    bool finish_partial)
{
    if(cube_fraction != nullptr)
    {
        *cube_fraction = 0.0;
    }

    std::vector<std::string> released_cubes = cube_names;
    released_cubes.insert(released_cubes.end(), ignored_cubes.begin(), ignored_cubes.end());

    // Dłoń ma dotknąć kostek, a MoveIt odrzuca każdy plan przechodzący przez obiekt kolizyjny.
    for(const auto& cube_name : released_cubes)
    {
        collision_manager_.removeObject(cube_name);
    }

    // Stół zostaje w scenie, obniżony o swój margines: wierzch na prawdziwym blacie. Dłoń, która opadła
    // w margines, nie blokuje wtedy planu, a ścieżka pod blat (przeskok IK) zostaje odrzucona.
    placeTable(table_margin_);

    double hand_fraction = 0.0;
    const bool success = arm_controller_.pushCubeWithPilz(arm_name, hand_offset, min_push_fraction, &hand_fraction);

    // Ścieżka urwana na skoku IK albo granicy zasięgu: od miejsca, w którym stanęła, IK często znajduje
    // dalszą część (inna gałąź rozwiązań od nowego stanu startowego).
    constexpr double kMinRest = 0.1;
    if(success && finish_partial && hand_fraction < 1.0)
    {
        double rest = 0.0;
        RCLCPP_INFO(node_->get_logger(), "Pchnięcie ramieniem %s urwane po %.0f%%: dokańczam resztę drogi.",
                    arm_name.c_str(), 100.0 * hand_fraction);
        if(arm_controller_.pushCubeWithPilz(arm_name, hand_offset * (1.0 - hand_fraction), kMinRest, &rest))
        {
            hand_fraction += (1.0 - hand_fraction) * rest;
        }
    }
    logArmPose(arm_name, "Koniec pchnięcia");

    // Odjazd przed powrotem kostek i stołu do sceny: inaczej kolejny plan startowałby w kolizji z dotykaną
    // kostką albo z marginesem stołu. Wykonywany także po nieudanym pchnięciu, bo ruch mógł się przerwać
    // przy samej kostce.
    const tf2::Vector3 retreat = -hand_offset.normalized() * retreat_distance + tf2::Vector3{0.0, 0.0, retreat_lift};
    if(!arm_controller_.pushCubeWithPilz(arm_name, retreat))
    {
        RCLCPP_WARN(node_->get_logger(), "Nie udało się odsunąć dłoni ramienia %s od kostek.", arm_name.c_str());
    }

    placeTable(0.0);

    // Kostki ruszają dopiero po szczelinie ataku (różnica dróg dłoni i kostek).
    double moved = 0.0;
    if(success)
    {
        const double hand = hand_offset.length();
        const double cube = cube_offset.length();
        moved = cube > 0.0 ? std::clamp((hand_fraction * hand - (hand - cube)) / cube, 0.0, 1.0) : 0.0;
        if(hand_fraction < 1.0)
        {
            RCLCPP_WARN(node_->get_logger(), "Pchnięcie ramieniem %s częściowe: dłoń %.0f%% drogi, kostki %.0f%%.",
                        arm_name.c_str(), 100.0 * hand_fraction, 100.0 * moved);
        }

        for(const auto& cube_name : cube_names)
        {
            auto& position = cubes_pos_[cube_name].pose.position;
            position.x += moved * cube_offset.x();
            position.y += moved * cube_offset.y();
            position.z += moved * cube_offset.z();
        }
    }

    for(const auto& cube_name : released_cubes)
    {
        collision_manager_.addCube(cube_name, cubes_pos_[cube_name], cube_sizes_[cube_name], cube_colors_[cube_name]);
    }

    if(cube_fraction != nullptr)
    {
        *cube_fraction = moved;
    }
    return success;
}

ArmController::Reach UnitreeMoveitInterface::checkReach(
    const std::string& arm_name, const geometry_msgs::msg::PoseStamped& attack_pose, double hover_height,
    const tf2::Vector3& hand_offset, double waist_yaw)
{
    const ArmController::Reach reach =
        arm_controller_.checkReach(arm_name, attack_pose, hover_height, hand_offset, waist_yaw);
    RCLCPP_INFO(node_->get_logger(), "Zasięg ramienia %s przy talii %.2f rad: zawis %s, zejście %.0f%%, pchnięcie %.0f%%",
                arm_name.c_str(), waist_yaw, reach.hover ? "tak" : "nie (IK)", 100.0 * reach.descent,
                100.0 * reach.push);
    return reach;
}

bool UnitreeMoveitInterface::moveWaist(double yaw, double duration)
{
    return arm_controller_.moveWaist(yaw, duration);
}

void UnitreeMoveitInterface::setVelocityScaling(double scaling)
{
    arm_controller_.setVelocityScaling(scaling);
}

void UnitreeMoveitInterface::setPlanFromCommandedState(bool enabled)
{
    arm_controller_.setPlanFromCommandedState(enabled);
}

void UnitreeMoveitInterface::logArmPose(const std::string& arm_name, const std::string& label,
                                        const std::optional<geometry_msgs::msg::PoseStamped>& target)
{
    const auto measured = arm_controller_.measuredPose(arm_name);
    const auto commanded = arm_controller_.commandedPose(arm_name);

    std::string text = label + " (" + arm_name + ", nadgarstek w " + arm_controller_.planningFrame() + "):";
    if(target)
    {
        text += FormatPosition("cel", target->pose.position.x, target->pose.position.y, target->pose.position.z);
    }
    if(commanded)
    {
        text += FormatPosition("zadana", commanded->translation().x(), commanded->translation().y(), commanded->translation().z());
    }
    if(measured)
    {
        text += FormatPosition("zmierzona", measured->translation().x(), measured->translation().y(), measured->translation().z());
    }
    if(commanded && measured)
    {
        const Eigen::Vector3d sag = measured->translation() - commanded->translation();
        text += FormatPosition("ugięcie", sag.x(), sag.y(), sag.z());
    }
    RCLCPP_INFO(node_->get_logger(), "%s", text.c_str());
}

void UnitreeMoveitInterface::stop()
{
    arm_controller_.stop();
}

bool UnitreeMoveitInterface::moveToStart()
{
    return moveWithLiftFallback([this]() { return arm_controller_.moveToPose("safe_pose"); },
                                {"left_arm", "right_arm"}, "safe_pose");
}

bool UnitreeMoveitInterface::moveArmToStart(const std::string& arm_name)
{
    return moveArmToNamedPose(arm_name, "exercise_1_side");
}

bool UnitreeMoveitInterface::moveArmToNamedPose(const std::string& arm_name, const std::string& pose_name)
{
    return moveWithLiftFallback([this, arm_name, pose_name]() { return arm_controller_.moveArmToNamedPose(arm_name, pose_name); },
                                {arm_name}, pose_name);
}

bool UnitreeMoveitInterface::armAtNamedPose(const std::string& arm_name, const std::string& pose_name)
{
    return arm_controller_.atNamedPose(pose_name, 0.05, arm_name);
}

bool UnitreeMoveitInterface::lowerArms(double velocity_scaling)
{
    const double previous = arm_controller_.velocityScaling();
    arm_controller_.setVelocityScaling(velocity_scaling);
    const bool lowered =
        arm_controller_.moveThroughPoses({"exercise_1_start", "exercise_1_side_up", "exercise_1_side", "exercise_1_down"});
    arm_controller_.setVelocityScaling(previous);
    return lowered;
}

bool UnitreeMoveitInterface::moveWithLiftFallback(const std::function<bool()>& move,
                                                  const std::vector<std::string>& arm_names,
                                                  const std::string& pose_name)
{
    if(move())
    {
        return true;
    }

    // Po pchnięciu opadające ramię zostaje czasem w marginesie stołu albo przy przesuniętej kostce:
    // stan startowy jest wtedy w kolizji i żaden plan nie powstaje. Dłonie najpierw jadą prosto w górę,
    // bez stołu i kostek w scenie (ruch pionowy ich nie zahacza), potem druga próba.
    RCLCPP_WARN(node_->get_logger(), "Ruch do %s się nie udał: dłonie najpierw w górę o %.2f m.", pose_name.c_str(), kStartLift);

    for(const auto& [cube_name, pose] : cubes_pos_)
    {
        collision_manager_.removeObject(cube_name);
    }
    if(table_pose_)
    {
        collision_manager_.removeObject("table");
    }

    const auto previous_matrix = allowArmTorsoContact(arm_names);

    // Pełne uniesienie może wyjść poza zasięg albo poza limity przyspieszeń przegubów nadgarstka:
    // wtedy krótsze. Ramię już uniesione zwykle nie da się podnieść i zostaje.
    for(const std::string& arm_name : arm_names)
    {
        bool lifted = false;
        for(const double lift : {kStartLift, 0.5 * kStartLift, 0.25 * kStartLift})
        {
            if(arm_controller_.pushCubeWithPilz(arm_name, tf2::Vector3{0.0, 0.0, lift}))
            {
                lifted = true;
                break;
            }
        }
        if(!lifted)
        {
            RCLCPP_WARN(node_->get_logger(), "Nie udało się unieść dłoni ramienia %s.", arm_name.c_str());
        }
    }

    if(previous_matrix)
    {
        setAllowedCollisions(*previous_matrix);
    }

    for(const auto& [cube_name, pose] : cubes_pos_)
    {
        collision_manager_.addCube(cube_name, pose, cube_sizes_[cube_name], cube_colors_[cube_name]);
    }

    // Opadająca dłoń leży czasem w marginesie stołu nawet po uniesieniu: na czas drugiej próby blat
    // w scenie jest niżej o swój margines (wierzch na prawdziwym blacie, nie niżej: obniżony pod blat
    // przepuszczałby plan przez stół), a potem wraca na swoje miejsce.
    placeTable(table_margin_);

    const bool success = move();

    placeTable(0.0);
    return success;
}

std::optional<moveit_msgs::msg::AllowedCollisionMatrix> UnitreeMoveitInterface::allowArmTorsoContact(
    const std::vector<std::string>& arm_names)
{
    using namespace std::chrono_literals;

    if(!get_scene_client_)
    {
        get_scene_client_ = node_->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
        apply_scene_client_ = node_->create_client<moveit_msgs::srv::ApplyPlanningScene>("/apply_planning_scene");
    }
    if(!get_scene_client_->wait_for_service(1s) || !apply_scene_client_->wait_for_service(1s))
    {
        RCLCPP_WARN(node_->get_logger(), "Brak usług sceny move_group: kontakt z tułowiem zostaje zabroniony.");
        return std::nullopt;
    }

    auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    request->components.components = moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX;
    auto future = get_scene_client_->async_send_request(request);
    if(future.wait_for(2s) != std::future_status::ready)
    {
        RCLCPP_WARN(node_->get_logger(), "move_group nie oddał macierzy kolizji: kontakt z tułowiem zostaje zabroniony.");
        return std::nullopt;
    }
    const moveit_msgs::msg::AllowedCollisionMatrix previous = future.get()->scene.allowed_collision_matrix;

    collision_detection::AllowedCollisionMatrix matrix(previous);
    std::vector<std::string> names;
    matrix.getAllEntryNames(names);
    for(const std::string& arm_name : arm_names)
    {
        // left_arm -> ogniwa left_* ramienia: barki, łokieć, nadgarstek i adapter (dłoń).
        const std::string side = arm_name.substr(0, arm_name.find('_') + 1);
        for(const std::string& link : names)
        {
            const bool arm_link = link.rfind(side, 0) == 0 &&
                (link.find("shoulder") != std::string::npos || link.find("elbow") != std::string::npos ||
                 link.find("wrist") != std::string::npos || link.find("adapter") != std::string::npos ||
                 link.find("hand") != std::string::npos);
            if(arm_link)
            {
                matrix.setEntry(link, "torso_link", true);
            }
        }
    }

    moveit_msgs::msg::AllowedCollisionMatrix allowed;
    matrix.getMessage(allowed);
    setAllowedCollisions(allowed);
    return previous;
}

void UnitreeMoveitInterface::setAllowedCollisions(const moveit_msgs::msg::AllowedCollisionMatrix& matrix)
{
    using namespace std::chrono_literals;

    auto request = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
    request->scene.is_diff = true;
    request->scene.allowed_collision_matrix = matrix;
    auto future = apply_scene_client_->async_send_request(request);
    if(future.wait_for(2s) != std::future_status::ready || !future.get()->success)
    {
        RCLCPP_WARN(node_->get_logger(), "Nie udało się zmienić macierzy kolizji w move_group.");
    }
}

bool UnitreeMoveitInterface::handsUpPose()
{
    return arm_controller_.moveThroughPoses({"exercise_1_side"}) || arm_controller_.moveToPose("exercise_1_side");
}

bool UnitreeMoveitInterface::moveToNamedPose(const std::string& pose_name)
{
    return arm_controller_.moveToPose(pose_name);
}

bool UnitreeMoveitInterface::raiseArmsToStart(bool through_lift)
{
    if (through_lift && !arm_controller_.atNamedPose("exercise_1_down")) {
        return arm_controller_.moveThroughPoses({"exercise_1_lift", "exercise_1_side"});
    }
    return arm_controller_.moveThroughPoses({"exercise_1_side"});
}
