#include <memory>
#include <string>
#include <vector>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"

// PCL headers
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

struct BallPosition
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double radius = 0.15;
  bool active = false;
};

class BallRemoverNode : public rclcpp::Node
{
public:
  BallRemoverNode() : Node("ball_remover_node")
  {
    rclcpp::SensorDataQoS qos;

    // Subskrypcja chmury punktów (np. po Rotatorze)
    cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "scan_out", qos,
      std::bind(&BallRemoverNode::cloudCallback, this, std::placeholders::_1));

    // Subskrypcja pozycji piłki z Logic Node 2
    ball_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
      "/logic/ball_position", 10,
      std::bind(&BallRemoverNode::ballCallback, this, std::placeholders::_1));

    // Publikacja oczyszczonej chmury do MoveIt / Octomapy
    cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("cloud_filtered", qos);

    RCLCPP_INFO(this->get_logger(), "BallRemoverNode (bez mutexa) został uruchomiony.");
  }

private:
  void ballCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
  {
    // Proste przypisanie bez blokowania
    current_ball_.x = msg->point.x;
    current_ball_.y = msg->point.y;
    current_ball_.z = msg->point.z;
    current_ball_.active = true;
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    pcl::PointCloud<pcl::PointXYZ> cloud_in;
    pcl::fromROSMsg(*msg, cloud_in);

    pcl::PointCloud<pcl::PointXYZ> cloud_out;
    cloud_out.header = cloud_in.header;

    // Jeśli Logic Node nie podał jeszcze pozycji, przepuszczamy chmurę bez zmian
    if (!current_ball_.active)
    {
      cloud_pub_->publish(*msg);
      return;
    }

    double radius_sq = current_ball_.radius * current_ball_.radius;

    // Filtrowanie punktów
    for (const auto& point : cloud_in.points)
    {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
      {
        continue;
      }

      double dist_sq = std::pow(point.x - current_ball_.x, 2) +
                       std::pow(point.y - current_ball_.y, 2) +
                       std::pow(point.z - current_ball_.z, 2);

      // Jeśli punkt poza kulą piłki – zostaje w chmurze
      if (dist_sq > radius_sq)
      {
        cloud_out.points.push_back(point);
      }
    }

    cloud_out.width = cloud_out.points.size();
    cloud_out.height = 1;
    cloud_out.is_dense = true;

    sensor_msgs::msg::PointCloud2 output_msg;
    pcl::toROSMsg(cloud_out, output_msg);
    cloud_pub_->publish(output_msg);
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr ball_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;

  BallPosition current_ball_;
};

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<BallRemoverNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}