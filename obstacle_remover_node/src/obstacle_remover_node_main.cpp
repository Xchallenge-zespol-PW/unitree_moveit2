#include <memory>

#include "obstacle_remover_node/obstacle_remover_node.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<xchallenge::ball_knocking::ObstacleRemoverNode>());
    rclcpp::shutdown();
    return 0;
}
