#pragma once

#include <atomic>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>
#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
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
                    double orientation_tolerance = 0.1,
                    double planning_time = 5.0);

    // Ruch liniowy dłoni o push_offset (rama planowania) od pozy startowej planu: z planowaniem od stanu
    // zadanego od pozy zadanej (referencja kontrolera), inaczej od zmierzonej. Najpierw Pilz LIN, zapasowo
    // ścieżka kartezjańska z wykrywaniem skoków w przestrzeni przegubów. Ścieżkę kartezjańską krótszą niż
    // 95% wykonuje tylko, gdy obejmuje co najmniej partial_fraction drogi (domyślnie nigdy); *fraction
    // dostaje wykonany ułamek drogi.
    bool pushCubeWithPilz(const std::string& active_arm_name,
                    tf2::Vector3 push_offset,
                    double partial_fraction = 1.0,
                    double* fraction = nullptr);

    // Ruch liniowy dłoni do pozy target (także ze zmianą orientacji), jak pushCubeWithPilz.
    bool moveLinearTo(const std::string& arm_name,
                      const geometry_msgs::msg::PoseStamped& target,
                      double partial_fraction = 1.0,
                      double* fraction = nullptr);

    bool moveToPose(const std::string& pose_name);

    // Tylko jedno ramię do jego połowy pozy pose_name z SRDF (pozy są zdefiniowane dla both_arms);
    // drugie ramię stoi. Najpierw Pilz PTP (prosto w przestrzeni przegubów), RRTConnect jako zapas.
    bool moveArmToNamedPose(const std::string& arm_name, const std::string& pose_name);

    // Przejeżdża obiema rękami przez kolejne pozy z SRDF, każdą ruchem Pilz PTP: prosto w przestrzeni
    // przegubów, więc droga dłoni jest z góry znana, a nie losowa jak w RRT. Zaczyna od pozy za
    // ostatnią, w której ręce już stoją (każdy przegub bliżej niż tolerance [rad]).
    bool moveThroughPoses(const std::vector<std::string>& pose_names, double tolerance = 0.05);

    // Czy obie ręce (albo tylko arm_name) stoją w pozie z SRDF (każdy przegub bliżej niż tolerance [rad]).
    bool atNamedPose(const std::string& pose_name, double tolerance = 0.05, const std::string& arm_name = "");

    double velocityScaling() const { return velocity_scaling_; }

    // Obraca talię przez /waist_yaw_controller/joint_trajectory, poza MoveIt: bez planowania
    // i sprawdzania kolizji, więc ramiona powinny wtedy stać w bezpiecznej pozycji.
    // Czeka, aż joint_states pokaże pozycję docelową.
    bool moveWaist(double yaw, double duration);

    // Skalowanie prędkości i przyspieszenia wszystkich kolejnych ruchów ramion (0, 1].
    void setVelocityScaling(double scaling);

    // Planowanie od stanu zadanego: start każdego planu ramienia to referencja jego JointTrajectoryController
    // (/<ramię>_controller/controller_state), a nie stan zmierzony. Ramię opada pod własnym ciężarem (PD bez
    // kompensacji grawitacji), a JTC zaczyna każdą trajektorię od jej pierwszego punktu: plan od stanu
    // zmierzonego oddaje przy każdym ruchu ugięcie, które poprzednia komenda trzymała, a ruchy względne
    // (pchnięcie, odjazd) liczone od zmierzonej pozy dokładają je do celu. Wymaga w move_group
    // trajectory_execution.allowed_start_tolerance 0 (start planu różni się od zmierzonego o ugięcie).
    // Bez świeżej referencji (starszej niż 1 s) plan startuje od stanu zmierzonego.
    void setPlanFromCommandedState(bool enabled);
    bool planFromCommandedState() const { return plan_from_commanded_state_; }

    // Poza nadgarstka (koniec łańcucha grupy) w ramie planowania: zmierzona z joint_states albo zadana
    // z referencji kontrolera ramienia. Pusta, gdy brak stanu albo referencji.
    std::optional<Eigen::Isometry3d> measuredPose(const std::string& arm_name);
    std::optional<Eigen::Isometry3d> commandedPose(const std::string& arm_name);

    // Korekta ugięcia w pozie target: po settle_time [s] porównuje zmierzoną pozę z zadaną i przesuwa pozę
    // zadaną tak, żeby zmierzona trafiła w target (zadana := target * zmierzona^-1 * zadana), najwyżej
    // iterations razy, aż uchyb położenia spadnie poniżej tolerance [m] (orientacji poniżej 0.03 rad).
    // Tylko z planowaniem od stanu zadanego: inaczej następny ruch względny zgubiłby korektę.
    // Zwraca false, gdy ruch korekcyjny się nie udał; resztkowy uchyb tylko loguje.
    bool correctSag(const std::string& arm_name, const geometry_msgs::msg::PoseStamped& target,
                    int iterations, double tolerance, double settle_time);

    // Opuszcza nadgarstek pionowo od pozy zadanej, najwyżej o max_descent [m], ze skalowaniem prędkości
    // velocity_scaling, aż płytka oprze się o stół: zmierzona wysokość zostaje nad zadaną o więcej niż
    // threshold [m] ponad ugięcie sprzed ruchu. Wtedy zatrzymuje ruch i zwraca zmierzoną pozę nadgarstka
    // z chwili kontaktu (rama planowania); bez kontaktu pustą. Tylko z planowaniem od stanu zadanego.
    std::optional<Eigen::Isometry3d> descendUntilContact(const std::string& arm_name, double max_descent,
                                                         double velocity_scaling, double threshold,
                                                         double settle_time);

    // Zasięg ramienia dla jednego podejścia, bez ruchu: IK zawisu (attack + hover_height w górę) od stanu
    // startowego ramienia z talią ustawioną na waist_yaw, ścieżka kartezjańska zawis -> atak (z obecną sceną)
    // i atak -> atak + push_offset (bez kolizji: pchnięcie zdejmuje kostki ze sceny). Ułamki jak
    // computeCartesianPath, z tym samym progiem skoku co ruchy liniowe.
    struct Reach
    {
        bool hover = false;
        double descent = 0.0;
        double push = 0.0;
    };
    Reach checkReach(const std::string& arm_name, const geometry_msgs::msg::PoseStamped& attack,
                     double hover_height, const tf2::Vector3& push_offset, double waist_yaw);

    // Rama planowania (model) i nazwa ogniwa końcowego grupy.
    std::string planningFrame() const;
    std::string endEffectorLink(const std::string& arm_name);

    // Przerywa wykonywany ruch ramion i odrzuca wszystkie kolejne ruchy. Bezpieczne z innego wątku.
    void stop();

    geometry_msgs::msg::PoseStamped generateStartPose(
    const geometry_msgs::msg::PoseStamped& target_pose,
    tf2::Vector3 offset);



private:
    bool executePlan(moveit::planning_interface::MoveGroupInterface& move_group,
                     const moveit::planning_interface::MoveGroupInterface::Plan& plan);

    // Ruch liniowy z pozy startowej planu do pozy target (rama planowania): Pilz LIN, potem ścieżka kartezjańska.
    bool linearMove(const std::string& arm_name, moveit::planning_interface::MoveGroupInterface& move_group,
                    const moveit::core::RobotState& start, const geometry_msgs::msg::Pose& target,
                    double partial_fraction, double* fraction);

    // Stan startowy planu ramion arm_names: aktualny (zmierzony), a z planowaniem od stanu zadanego
    // przeguby tych ramion z referencji ich kontrolerów. Pusty, gdy MoveIt nie zna stanu robota.
    moveit::core::RobotStatePtr startState(const std::vector<std::string>& arm_names, double wait = 10.0);

    // Ustawia startState(arm_names) jako stan startowy kolejnego planu move_group (bez planowania od stanu
    // zadanego: stan aktualny move_group, jak dotąd).
    bool setStart(moveit::planning_interface::MoveGroupInterface& move_group,
                  const std::vector<std::string>& arm_names);

    // Podmienia w state przeguby ramion arm_names na referencje ich kontrolerów; false, gdy któreś ramię
    // nie ma świeżej referencji (jego przeguby zostają zmierzone).
    bool applyReferences(moveit::core::RobotState& state, const std::vector<std::string>& arm_names);

    // Pozycja docelowa target w ramie planowania.
    std::optional<Eigen::Isometry3d> toPlanningFrame(const moveit::core::RobotState& state,
                                                     const geometry_msgs::msg::PoseStamped& target) const;

    void onControllerState(const std::string& arm_name,
                           const control_msgs::msg::JointTrajectoryControllerState::ConstSharedPtr& msg);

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

    // Referencje kontrolerów ramion (ostatni punkt zadany przez JointTrajectoryController) z czasem odbioru.
    struct Reference
    {
        rclcpp::Time received;
        std::map<std::string, double> positions;
    };
    std::mutex reference_mutex_;
    std::unordered_map<std::string, Reference> references_;
    std::vector<rclcpp::Subscription<control_msgs::msg::JointTrajectoryControllerState>::SharedPtr> state_subscriptions_;
    std::atomic<bool> plan_from_commanded_state_{false};
    std::atomic<bool> warned_no_reference_{false};

    // Ze setVelocityScaling: przywracane po wolnym ruchu descendUntilContact.
    double velocity_scaling_ = 0.1;

    std::atomic<bool> stopped_{false};

    rclcpp::Logger logger_;
};
