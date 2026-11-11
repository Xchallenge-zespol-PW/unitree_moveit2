#pragma once

#include <functional>

#include <string>
#include <unordered_map>
#include <optional>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <moveit_msgs/msg/allowed_collision_matrix.hpp>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>

#include "unitree_moveit2/collision_manager.hpp"
#include "unitree_moveit2/arm_controller.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

class UnitreeMoveitInterface
{
public:
    UnitreeMoveitInterface(rclcpp::Node::SharedPtr node);
    void init();
    bool moveToCube(const std::string& cube_name, const std::string& arm_name);
    bool moveWithCube(const std::string& cube_name, const std::string& arm_name);
    bool moveToStart();

    // Tylko to ramię do jego połowy exercise_1_start (uniesione, poza widokiem kamery); drugie stoi.
    // Pozycja, z której robot ogląda stół, więc tu robiona jest migawka kostek.
    bool moveArmToStart(const std::string& arm_name);
    bool handsUpPose();

    // Obie ręce do pozy z SRDF (group_state grupy both_arms), np. exercise_2_rest.
    bool moveToNamedPose(const std::string& pose_name);

    // Podnosi opuszczone ręce do exercise_1_start bokiem, nie przodem, gdzie stoi stół: wyprostowane
    // na bok (exercise_1_side), obrót wokół własnej osi (exercise_1_side_up), potem w górę.
    // Ruchy Pilz PTP, bez losowania drogi, więc nie wymagają stołu w scenie kolizji.
    bool raiseArmsToStart();

    // Pozycja ramki TF względem pelvis. Pusta, gdy TF jej nie zna.
    std::optional<geometry_msgs::msg::PoseStamped> getTransformByName(const std::string& name);

    // Czy TF zna już ramkę: bez czekania i bez logów.
    bool hasTransform(const std::string& name);

    // Usuwa wszystkie obiekty ze sceny kolizji.
    void clearScene();

    // Ustawia kostkę o krawędzi size w scenie kolizji, w RViz w podanym kolorze.
    void setCube(const std::string& cube_name, const geometry_msgs::msg::PoseStamped& pose, double size,
                 const std::optional<std_msgs::msg::ColorRGBA>& color = std::nullopt);

    // Ustawia stół w scenie kolizji i jako marker RViz. Pose to środek prostopadłościanu.
    void setTable(const geometry_msgs::msg::PoseStamped& pose, const tf2::Vector3& size);

    // Ruch bezkolizyjny nadgarstka (OMPL) do transformaty ataku. Pchnięcie startuje z miejsca, w którym
    // dłoń faktycznie stanęła, więc tolerancja pozycji musi być wyraźnie mniejsza od kostki.
    bool moveToAttackPose(const std::string& arm_name,
                          const geometry_msgs::msg::PoseStamped& attack_pose,
                          double position_tolerance = 0.005,
                          double orientation_tolerance = 0.05,
                          double planning_time = 1.5);

    // Pcha jednym ruchem liniowym (Pilz LIN) wszystkie kostki z cube_names (jedną lub dwie sąsiednie):
    // dłoń jedzie o hand_offset (w ramce pelvis), a po udanym ruchu kostki w scenie przesuwają się o
    // cube_offset. Potem dłoń odsuwa się o retreat_distance wstecz i o retreat_lift w górę. Kostki z
    // cube_names i ignored_cubes oraz stół znikają na ten czas ze sceny kolizji: oba ruchy są proste i
    // nie zbliżają dłoni do stołu, a na prawdziwym robocie ramię opada i jego zmierzony stan bywa już
    // w marginesie stołu, z którego MoveIt nie zaplanuje żadnego ruchu.
    // Zwraca false, gdy nie udało się wykonać pchnięcia.
    bool moveWithCubes(const std::vector<std::string>& cube_names,
                       const std::string& arm_name,
                       const tf2::Vector3& hand_offset,
                       const tf2::Vector3& cube_offset,
                       double retreat_distance,
                       const std::vector<std::string>& ignored_cubes = {},
                       double retreat_lift = 0.0);

    // Obraca talię (yaw w radianach, ruch trwa duration sekund). Ramiona powinny stać w safe_pose:
    // ten ruch nie jest planowany przez MoveIt.
    bool moveWaist(double yaw, double duration);

    // Skalowanie prędkości i przyspieszenia kolejnych ruchów ramion (0, 1].
    void setVelocityScaling(double scaling);

    // Przerywa wykonywany ruch ramion i odrzuca wszystkie kolejne ruchy. Bezpieczne z innego wątku.
    void stop();

private:
    rclcpp::Node::SharedPtr node_;
    ArmController arm_controller_;
    CollisionManager collision_manager_;

    // Narzędzia TF2
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    // Mapa przechowująca pozycje kostek
    std::unordered_map<std::string, geometry_msgs::msg::PoseStamped> cubes_pos_;
    std::unordered_map<std::string, double> cube_sizes_;
    std::unordered_map<std::string, std::optional<std_msgs::msg::ColorRGBA>> cube_colors_;

    // Stół z setTable, żeby wrócił do sceny po pchnięciu.
    std::optional<geometry_msgs::msg::PoseStamped> table_pose_;

    // Pionowe uniesienie dłoni przed drugą próbą powrotu do safe_pose.
    // Ruch move, a gdy się nie uda: arm_names w górę bez stołu i kostek w scenie, potem druga próba
    // przy blacie obniżonym o kReturnTableDrop.
    bool moveWithLiftFallback(const std::function<bool()>& move, const std::vector<std::string>& arm_names,
                              const std::string& pose_name);

    // Na czas uniesienia dopuszcza w scenie kolizje ogniw tych ramion z tułowiem: łokieć opiera się
    // czasem o tułów po pchnięciu przed nim, a ze stanu w kolizji MoveIt nie zaplanuje żadnego ruchu.
    // Zwraca poprzednią macierz do przywrócenia albo nic, gdy scena nie odpowiada.
    std::optional<moveit_msgs::msg::AllowedCollisionMatrix> allowArmTorsoContact(const std::vector<std::string>& arm_names);
    void setAllowedCollisions(const moveit_msgs::msg::AllowedCollisionMatrix& matrix);

    rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr get_scene_client_;
    rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedPtr apply_scene_client_;

    static constexpr double kStartLift = 0.08;
    // O tyle niżej stoi blat w scenie przy drugiej próbie powrotu (margines stołu 1 cm plus zapas).
    static constexpr double kReturnTableDrop = 0.02;
    tf2::Vector3 table_size_;
};
