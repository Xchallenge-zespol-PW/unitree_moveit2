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

void UnitreeMoveitInterface::setTable(const geometry_msgs::msg::PoseStamped& pose, const tf2::Vector3& size)
{
    table_pose_ = pose;
    table_size_ = size;
    collision_manager_.addTable("table", pose, size);
}

bool UnitreeMoveitInterface::moveToAttackPose(
    const std::string& arm_name,
    const geometry_msgs::msg::PoseStamped& attack_pose,
    double position_tolerance,
    double orientation_tolerance,
    double planning_time)
{
    // Udany plan powstaje w ułamku sekundy, a nieosiągalny cel zużywa cały budżet czasu,
    // którego zadanie ma tylko minutę: stąd krótki domyślny czas planowania.
    return arm_controller_.moveSingleArmWithCollisionAvoidance(
        arm_name,
        attack_pose,
        tf2::Vector3{0.0, 0.0, 0.0},
        position_tolerance,
        orientation_tolerance,
        planning_time);
}

bool UnitreeMoveitInterface::moveWithCubes(
    const std::vector<std::string>& cube_names,
    const std::string& arm_name,
    const tf2::Vector3& hand_offset,
    const tf2::Vector3& cube_offset,
    double retreat_distance,
    const std::vector<std::string>& ignored_cubes,
    double retreat_lift)
{
    std::vector<std::string> released_cubes = cube_names;
    released_cubes.insert(released_cubes.end(), ignored_cubes.begin(), ignored_cubes.end());

    // Dłoń ma dotknąć kostek, a MoveIt odrzuca każdy plan przechodzący przez obiekt kolizyjny.
    for(const auto& cube_name : released_cubes)
    {
        collision_manager_.removeObject(cube_name);
    }

    // Ramię opada pod własnym ciężarem, więc zmierzona płytka stoi czasem w marginesie stołu: MoveIt
    // odrzuciłby wtedy pchnięcie i odjazd, a dłoń zostałaby przy stole. Pchnięcie jest poziome,
    // a odjazd idzie w górę, więc stół nie jest tu potrzebny.
    if(table_pose_)
    {
        collision_manager_.removeObject("table");
    }

    const bool success = arm_controller_.pushCubeWithPilz(arm_name, hand_offset);

    // Odjazd przed powrotem kostek i stołu do sceny: inaczej kolejny plan startowałby w kolizji z dotykaną
    // kostką albo z marginesem stołu. Wykonywany także po nieudanym pchnięciu, bo ruch mógł się przerwać
    // przy samej kostce.
    const tf2::Vector3 retreat = -hand_offset.normalized() * retreat_distance + tf2::Vector3{0.0, 0.0, retreat_lift};
    if(!arm_controller_.pushCubeWithPilz(arm_name, retreat))
    {
        RCLCPP_WARN(node_->get_logger(), "Nie udało się odsunąć dłoni ramienia %s od kostek.", arm_name.c_str());
    }

    if(table_pose_)
    {
        collision_manager_.addTable("table", *table_pose_, table_size_);
    }

    if(success)
    {
        for(const auto& cube_name : cube_names)
        {
            auto& position = cubes_pos_[cube_name].pose.position;
            position.x += cube_offset.x();
            position.y += cube_offset.y();
            position.z += cube_offset.z();
        }
    }

    for(const auto& cube_name : released_cubes)
    {
        collision_manager_.addCube(cube_name, cubes_pos_[cube_name], cube_sizes_[cube_name], cube_colors_[cube_name]);
    }

    return success;
}

bool UnitreeMoveitInterface::moveWaist(double yaw, double duration)
{
    return arm_controller_.moveWaist(yaw, duration);
}

void UnitreeMoveitInterface::setVelocityScaling(double scaling)
{
    arm_controller_.setVelocityScaling(scaling);
}

void UnitreeMoveitInterface::stop()
{
    arm_controller_.stop();
}

bool UnitreeMoveitInterface::moveToStart()
{
    return arm_controller_.moveToPose("safe_pose");
}

bool UnitreeMoveitInterface::handsUpPose()
{
    return arm_controller_.moveToPose("exercise_1_start");
}

bool UnitreeMoveitInterface::moveToNamedPose(const std::string& pose_name)
{
    return arm_controller_.moveToPose(pose_name);
}

bool UnitreeMoveitInterface::raiseArmsToStart()
{
    return arm_controller_.moveThroughPoses({"exercise_1_side", "exercise_1_side_up", "exercise_1_start"});
}
