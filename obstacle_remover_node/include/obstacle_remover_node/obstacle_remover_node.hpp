#ifndef OBSTACLE_REMOVER_NODE_HPP_
#define OBSTACLE_REMOVER_NODE_HPP_

#include <vector>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

// PCL headers
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

// Dołączenie definicji struktur piłek z Twojej logiki
#include "unitree_controllers/ball_knocking/BallKnocking.hpp"

namespace xchallenge::ball_knocking
{

/**
 * @brief Czysta funkcja matematyczna filtrująca punkty piłek z chmury.
 * @param cloud_in Wejściowa chmura punktów PCL.
 * @param balls Referencja do aktualnej tablicy piłek z logiki.
 * @param ball_radius Promień wycięcia (domyślnie 0.025 m dla piłki o średnicy 5 cm).
 * @return pcl::PointCloud<pcl::PointXYZ> Oczyszczona chmura punktów.
 */
pcl::PointCloud<pcl::PointXYZ> filterBallsFromCloud(
    const pcl::PointCloud<pcl::PointXYZ>& cloud_in,
    const std::vector<Ball>& balls,
    double ball_radius = 0.025);

/**
 * @brief Węzeł ROS 2 subskrybujący surową chmurę punktów, usuwający z niej piłki
 *        na podstawie przekazanej tablicy i publikujący oczyszczony strumień.
 */
class ObstacleRemoverNode : public rclcpp::Node
{
public:
    /**
     * @brief Konstruktor węzła.
     * @param balls_reference Wskaźnik lub referencja do zewnętrznej tablicy piłek zarządzanej przez Logic Node.
     */
    explicit ObstacleRemoverNode(const std::vector<Ball>& balls_reference);
    virtual ~ObstacleRemoverNode() = default;

private:
    void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;

    // Referencja do tablicy piłek z Logic Node
    const std::vector<Ball>& balls_ref_;
};

}  // namespace xchallenge::ball_knocking

#endif  // OBSTACLE_REMOVER_NODE_HPP_