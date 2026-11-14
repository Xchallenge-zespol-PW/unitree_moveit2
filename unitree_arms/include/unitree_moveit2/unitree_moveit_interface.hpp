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
    // Dojazd do pozy ataku (moveToAttackPose).
    struct AttackOptions
    {
        // Tolerancje celu i czas planowania dojazdu bezkolizyjnego (OMPL/Pilz PTP).
        double position_tolerance = 0.005;
        double orientation_tolerance = 0.05;
        double planning_time = 1.5;

        // > 0: dojazd do pozy o tyle wyżej i stamtąd pionowo w dół (Pilz LIN). Opadająca dłoń nie wjeżdża
        // wtedy w stół przy kostce, a korekta ugięcia odbywa się nad nią.
        double hover_height = 0.0;

        // Korekta ugięcia (ArmController::correctSag) nad pozą ataku i w niej: tyle ruchów korekcyjnych
        // najwyżej, do uchybu tolerance [m], każdy pomiar po settle_time [s]. 0 wyłącza. Działa tylko
        // z planowaniem od stanu zadanego.
        int sag_correction_iterations = 0;
        double sag_correction_tolerance = 0.004;
        double settle_time = 0.5;
        // false: z zawisem korekta tylko w pozie ataku, dłoń przechodzi nad kostką bez pomiaru.
        bool sag_correction_above = true;
    };

    UnitreeMoveitInterface(rclcpp::Node::SharedPtr node);
    void init();
    bool moveToCube(const std::string& cube_name, const std::string& arm_name);
    bool moveWithCube(const std::string& cube_name, const std::string& arm_name);
    bool moveToStart();

    // Tylko to ramię do jego połowy exercise_1_side (w bok, poza widokiem kamery); drugie stoi.
    // Pozycja, z której robot ogląda stół, więc tu robiona jest migawka kostek.
    bool moveArmToStart(const std::string& arm_name);
    // Jak moveArmToStart, do połowy dowolnej pozy pose_name z SRDF.
    bool moveArmToNamedPose(const std::string& arm_name, const std::string& pose_name);
    // Czy ramię stoi w swojej połowie pozy pose_name (bez ruchu).
    bool armAtNamedPose(const std::string& arm_name, const std::string& pose_name);
    // Obie ręce do pozycji startowej exercise_1_side (Pilz PTP, RRTConnect jako zapas).
    bool handsUpPose();

    // Z pozycji startowej (exercise_1_side, także z exercise_1_start) bokiem w dół do exercise_1_down, ze
    // skalowaniem velocity_scaling; potem wraca poprzednie.
    bool lowerArms(double velocity_scaling);

    // Obie ręce do pozy z SRDF (group_state grupy both_arms), np. exercise_2_rest.
    bool moveToNamedPose(const std::string& pose_name);

    // Podnosi opuszczone ręce do pozycji startowej exercise_1_side (wyprostowane w bok, nic nad stołem:
    // regulamin 3.2.6) bokiem, nie przodem, gdzie stoi stół. through_lift: najpierw płytki w górę
    // (exercise_1_lift), chyba że ręce stoją w exercise_1_down; w symulacji przedramiona startują do
    // przodu nad stołem i prosto w bok płytki wjeżdżały w blat.
    // Ruchy Pilz PTP, bez losowania drogi, więc nie wymagają stołu w scenie kolizji.
    bool raiseArmsToStart(bool through_lift = false);

    // Pozycja ramki TF względem pelvis. Pusta, gdy TF jej nie zna.
    std::optional<geometry_msgs::msg::PoseStamped> getTransformByName(const std::string& name);

    // Czy TF zna już ramkę: bez czekania i bez logów.
    bool hasTransform(const std::string& name);

    // Usuwa wszystkie obiekty ze sceny kolizji.
    void clearScene();

    // Ustawia kostkę o krawędzi size w scenie kolizji, w RViz w podanym kolorze.
    void setCube(const std::string& cube_name, const geometry_msgs::msg::PoseStamped& pose, double size,
                 const std::optional<std_msgs::msg::ColorRGBA>& color = std::nullopt);

    // Ustawia stół w scenie kolizji i jako marker RViz. Pose to środek prostopadłościanu, którego wierzch
    // leży safety_margin nad prawdziwym blatem: na czas pchnięcia i drugiej próby powrotu stół zostaje
    // w scenie obniżony o ten margines (wierzch na blacie), a nie znika.
    void setTable(const geometry_msgs::msg::PoseStamped& pose, const tf2::Vector3& size, double safety_margin = 0.0);

    // Ruch bezkolizyjny nadgarstka (OMPL) do transformaty ataku. Pchnięcie startuje z miejsca, w którym
    // dłoń faktycznie stanęła, więc tolerancja pozycji musi być wyraźnie mniejsza od kostki.
    bool moveToAttackPose(const std::string& arm_name,
                          const geometry_msgs::msg::PoseStamped& attack_pose,
                          double position_tolerance = 0.005,
                          double orientation_tolerance = 0.05,
                          double planning_time = 1.5);

    // Jak wyżej, z opcjonalnym dojazdem z góry i korektą ugięcia (AttackOptions).
    bool moveToAttackPose(const std::string& arm_name,
                          const geometry_msgs::msg::PoseStamped& attack_pose,
                          const AttackOptions& options);

    // Ruch liniowy nadgarstka do pozy (pelvis) przy obecnej scenie, potem korekta ugięcia w niej (options).
    bool moveLinearTo(const std::string& arm_name, const geometry_msgs::msg::PoseStamped& pose,
                      const AttackOptions& options);

    // Ruch liniowy nadgarstka o offset (pelvis) od pozy, od której planują ruchy (zadanej albo zmierzonej).
    bool moveLinearBy(const std::string& arm_name, const tf2::Vector3& offset);

    // Próbkowanie stołu: dłoń schodzi pionowo, wolno (velocity_scaling), najwyżej o max_descent, aż płytka
    // oprze się o blat (ArmController::descendUntilContact). Na ten czas stół i kostki znikają ze sceny.
    // Zwraca zmierzoną pozę nadgarstka z chwili kontaktu (pelvis) albo nic, gdy kontaktu nie było.
    std::optional<geometry_msgs::msg::PoseStamped> probeTable(const std::string& arm_name, double max_descent,
                                                              double velocity_scaling, double threshold,
                                                              double settle_time);

    // Pcha jednym ruchem liniowym (Pilz LIN) wszystkie kostki z cube_names (jedną lub dwie sąsiednie):
    // dłoń jedzie o hand_offset (w ramce pelvis), a po udanym ruchu kostki w scenie przesuwają się o
    // cube_offset. Potem dłoń odsuwa się o retreat_distance wstecz i o retreat_lift w górę. Kostki z
    // cube_names i ignored_cubes znikają na ten czas ze sceny kolizji, a stół zostaje obniżony o swój
    // margines: plan nie zejdzie poniżej blatu, a dłoń stojąca w marginesie nie blokuje planu.
    // Ścieżkę kartezjańską krótszą niż pełna wykonuje, gdy obejmuje co najmniej min_push_fraction drogi;
    // *cube_fraction dostaje wtedy ułamek cube_offset, o który kostki faktycznie przejechały (o tyle
    // przesuwają się też w scenie). Z finish_partial urwane pchnięcie dostaje jedną próbę dokończenia
    // reszty drogi od miejsca, w którym stanęło (nowa prosta, nowe IK). Zwraca false, gdy nie udało się
    // wykonać pchnięcia.
    bool moveWithCubes(const std::vector<std::string>& cube_names,
                       const std::string& arm_name,
                       const tf2::Vector3& hand_offset,
                       const tf2::Vector3& cube_offset,
                       double retreat_distance,
                       const std::vector<std::string>& ignored_cubes = {},
                       double retreat_lift = 0.0,
                       double min_push_fraction = 1.0,
                       double* cube_fraction = nullptr,
                       bool finish_partial = false);

    // Sprawdza bez ruchu, czy ramię sięgnie zawisu, zejdzie do pozy ataku i przepcha kostki o hand_offset
    // przy talii obróconej o waist_yaw (ArmController::checkReach); wynik loguje.
    ArmController::Reach checkReach(const std::string& arm_name, const geometry_msgs::msg::PoseStamped& attack_pose,
                                    double hover_height, const tf2::Vector3& hand_offset, double waist_yaw);

    // Obraca talię (yaw w radianach, ruch trwa duration sekund). Ramiona powinny stać w safe_pose:
    // ten ruch nie jest planowany przez MoveIt.
    bool moveWaist(double yaw, double duration);

    // Skalowanie prędkości i przyspieszenia kolejnych ruchów ramion (0, 1].
    void setVelocityScaling(double scaling);

    // Plany ramion od stanu zadanego (ArmController::setPlanFromCommandedState).
    void setPlanFromCommandedState(bool enabled);

    // Loguje cel, pozę zadaną (referencja kontrolera) i zmierzoną nadgarstka ramienia: ugięcie wprost w logu.
    void logArmPose(const std::string& arm_name, const std::string& label,
                    const std::optional<geometry_msgs::msg::PoseStamped>& target = std::nullopt);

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

    // Stół w scenie obniżony o drop (wierzch niżej, spód bez zmian); 0 przywraca go z setTable.
    void placeTable(double drop);

    // Pionowe uniesienie dłoni przed drugą próbą powrotu do safe_pose.
    // Ruch move, a gdy się nie uda: arm_names w górę bez stołu i kostek w scenie, potem druga próba
    // przy blacie obniżonym o jego margines (wierzch na prawdziwym blacie, nie niżej).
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
    tf2::Vector3 table_size_;
    double table_margin_ = 0.0;
};
