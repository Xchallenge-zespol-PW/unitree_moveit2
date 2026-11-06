#include "unitree_moveit2/unitree_moveit_interface.hpp"
#include <rclcpp/executors.hpp>
#include <thread>

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("unitree_test_node");

    // Wymuszenie czasu symulowanego
    node->set_parameter(rclcpp::Parameter("use_sim_time", false));

    // Uruchomienie executora w osobnym wątku, żeby węzeł mógł stale odbierać /clock
    auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    executor->add_node(node);
    std::thread spinner_thread([executor]() {
        executor->spin();
    });

    RCLCPP_INFO(node->get_logger(), "Uruchamianie interfejsu testowego MoveIt...");
    UnitreeMoveitInterface robot_interface(node);
    if(robot_interface.handsUpPose())
    {
        robot_interface.init();
        RCLCPP_INFO(node->get_logger(), "Pozycja rąk w górę ustawiona pomyślnie.");
    }
    else 
    {
        RCLCPP_ERROR(node->get_logger(), "Nie udało się ustawić pozycji rąk w górę. Sprawdź, czy robot jest w stanie początkowym.");
        rclcpp::shutdown();
        return 1;
    }
    
    rclcpp::sleep_for(std::chrono::seconds(5));

    robot_interface.moveToStart();

    rclcpp::sleep_for(std::chrono::seconds(2));

    RCLCPP_INFO(node->get_logger(), "Test: Ruch do cube_1...");
    robot_interface.moveToCube("cube_1", "left_arm");

    RCLCPP_INFO(node->get_logger(), "Test: Pchanie cube_1 za pomocą Pilza...");
    robot_interface.moveWithCube("cube_1", "left_arm");
    robot_interface.moveToStart();

    RCLCPP_INFO(node->get_logger(), "Test: Ruch do cube_1...");
    robot_interface.moveToCube("cube_2", "right_arm");

    RCLCPP_INFO(node->get_logger(), "Test: Pchanie cube_1 za pomocą Pilza...");
    robot_interface.moveWithCube("cube_2", "right_arm");
    robot_interface.moveToStart();

    
    // Sprzątanie wątku i executora po zakończeniu testu
    executor->cancel();
    if (spinner_thread.joinable()) {
        spinner_thread.join();
    }

    rclcpp::shutdown();
    return 0;
}