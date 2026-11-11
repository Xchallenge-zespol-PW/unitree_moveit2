#ifndef OBSTACLE_REMOVER_NODE_HPP_
#define OBSTACLE_REMOVER_NODE_HPP_

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace xchallenge::ball_knocking
{

/**
 * @brief Węzeł ROS 2 wycinający piłki z chmury lidaru MID-360 dla OctoMapy MoveIt (zadanie 2).
 *
 * Bez niego OctoMapa widziałaby piłki jako przeszkody i MoveIt nie pozwoliłby dłoni ich dotknąć.
 * Reszta chmury (regały, półki, stojaki) przechodzi bez zmian. Piłki wskazuje Logic Node zadania 2
 * (ball_knocking_node w unitree_controllers): przy pozycji roboczej ustawia parametry enabled,
 * mask_frames i live_frames jednym wywołaniem set_parameters_atomically. Odpowiedź serwisu wraca po
 * przyjęciu wartości, więc od następnej chmury maska już działa i Logic Node może wyczyścić OctoMapę.
 *
 * Środki piłek węzeł bierze sam z TF, w ramce każdej chmury:
 *   mask_frames: ramki wycinane zawsze, gdy TF je zna (ball_<n>_start: piłka na piedestale, także
 *     gdy zasłania ją dłoń);
 *   live_frames: ramki wycinane tylko wtedy, gdy są świeże (ball_<n>: wizja publikuje ją tylko, gdy
 *     widzi piłkę; przesunięta, a niezbita piłka nie wraca wtedy do OctoMapy).
 *
 * Parametry:
 *   input_topic, output_topic (tylko przy starcie): chmura lidaru (/utlidar/cloud_livox_mid360) i
 *     wyjście, które czyta sensors_3d_task_2.yaml w g1_moveit (/cloud_filtered). Ramka chmury musi być
 *     w drzewie TF robota: bez tego filtr nie znajdzie piłek, a MoveIt nie wstawi chmury do OctoMapy;
 *   enabled: false = nic nie publikuje (w marszu OctoMapa w ramce pelvis i tak jest bezużyteczna);
 *   mask_frames, live_frames: jak wyżej;
 *   ball_radius [m]: promień piłki (regulamin 3.3.2: średnica 6 cm), mask_margin [m]: zapas na błąd
 *     pozycji z wizji i kalibracji kamery. Wycinana jest kula o promieniu ball_radius + mask_margin;
 *   live_frame_timeout [s]: żywa ramka starsza od chmury o więcej jest pomijana;
 *   publish_rate [Hz]: najwyżej tyle chmur na sekundę, 0 = każda (lidar daje 10 Hz);
 *   voxel_leaf [m]: przerzedzenie wyjścia siatką wokseli, 0 = bez przerzedzania (chmura lidaru jest
 *     rzadka, więc domyślnie wyłączone).
 *
 * Chmura jest przetwarzana tylko wtedy, gdy ktoś subskrybuje output_topic.
 */
class ObstacleRemoverNode : public rclcpp::Node
{
public:
    explicit ObstacleRemoverNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
    // Parametry zmieniane w trakcie pracy: callback chmury bierze ich kopię.
    struct Config
    {
        bool enabled{true};
        std::vector<std::string> mask_frames;
        std::vector<std::string> live_frames;
        double ball_radius{0.03};
        double mask_margin{0.02};
        double live_frame_timeout{0.5};
        double publish_rate{0.0};
        double voxel_leaf{0.0};
    };

    rcl_interfaces::msg::SetParametersResult onParameters(const std::vector<rclcpp::Parameter> & parameters);

    void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);

    // Środki piłek w ramce chmury. Ramki bez TF i nieświeże żywe ramki są pomijane.
    std::vector<geometry_msgs::msg::Point> lookupCentres(
        const Config & config,
        const std::string & cloud_frame,
        const rclcpp::Time & cloud_stamp);

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
    OnSetParametersCallbackHandle::SharedPtr parameters_handle_;

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Wspólne dla callbacku chmury i callbacku parametrów.
    std::mutex mutex_;
    Config config_;

    // Używane tylko przez callback chmury.
    std::optional<rclcpp::Time> last_published_;
};

}  // namespace xchallenge::ball_knocking

#endif  // OBSTACLE_REMOVER_NODE_HPP_
