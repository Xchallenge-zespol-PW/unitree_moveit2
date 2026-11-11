#include "obstacle_remover_node.hpp"
#include <cmath>

namespace xchallenge::ball_knocking
{

// Definicja czystej funkcji filtrującej
pcl::PointCloud<pcl::PointXYZ> filterBallsFromCloud(
    const pcl::PointCloud<pcl::PointXYZ>& cloud_in,
    const std::vector<Ball>& balls,
    double ball_radius)
{
    pcl::PointCloud<pcl::PointXYZ> cloud_out;
    cloud_out.header = cloud_in.header;
    
    double radius_sq = ball_radius * ball_radius;

    for (const auto& point : cloud_in.points)
    {
        // Pomijamy niepoprawne punkty (NaN)
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
        {
            continue;
        }

        bool remove_point = false;

        // Sprawdzamy punkt względem każdej wykrytej piłki z tablicy
        for (const auto& ball : balls)
        {
            if (ball.state == BallState::kDetected)
            {
                // W tf2::Vector3 współrzędne pobiera się metodami x(), y(), z()
                double bx = ball.start_position.x();
                double by = ball.start_position.y();
                double bz = ball.start_position.z();

                // Kwadrat odległości (szybciej niż pierwiastkowanie)
                double dist_sq = std::pow(point.x - bx, 2) +
                                 std::pow(point.y - by, 2) +
                                 std::pow(point.z - bz, 2);

                if (dist_sq <= radius_sq)
                {
                    remove_point = true;
                    break; // Punkt trafia w obszar piłki, przerywamy pętlę dla tego punktu
                }
            }
        }

        // Jeśli punkt nie koliduje z żadną piłką, zachowujemy go
        if (!remove_point)
        {
            cloud_out.points.push_back(point);
        }
    }

    cloud_out.width = cloud_out.points.size();
    cloud_out.height = 1;
    cloud_out.is_dense = true;

    return cloud_out;
}

// Implementacja metod klasy węzła ROS 2
ObstacleRemoverNode::ObstacleRemoverNode(const std::vector<Ball>& balls_reference)
    : Node("obstacle_remover_node"),
      balls_ref_(balls_reference)
{
    rclcpp::SensorDataQoS qos;

    // Subskrypcja chmury punktów (np. po Rotatorze, temat /scan_out)
    cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "scan_out", qos,
        std::bind(&ObstacleRemoverNode::cloudCallback, this, std::placeholders::_1));

    // Publikacja oczyszczonej chmury (dla MoveIt / Octomapy)
    cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("cloud_filtered", qos);

    RCLCPP_INFO(this->get_logger(), "ObstacleRemoverNode został pomyślnie uruchomiony.");
}

void ObstacleRemoverNode::cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    // 1. Konwersja ROS -> PCL
    pcl::PointCloud<pcl::PointXYZ> cloud_in;
    pcl::fromROSMsg(*msg, cloud_in);

    // 2. Wywołanie czystej funkcji filtrującej z przekazaną tablicą piłek (promień 2.5 cm)
    pcl::PointCloud<pcl::PointXYZ> cloud_out = filterBallsFromCloud(cloud_in, balls_ref_, 0.025);

    // 3. Konwersja PCL -> ROS i publikacja
    sensor_msgs::msg::PointCloud2 output_msg;
    pcl::toROSMsg(cloud_out, output_msg);
    cloud_pub_->publish(output_msg);
}

}  // namespace xchallenge::ball_knocking