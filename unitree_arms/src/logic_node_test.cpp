#include "unitree_moveit2/unitree_moveit_interface.hpp"
#include <rclcpp/executors.hpp>
#include <string>
#include <thread>

// W symulacji uruchamiać z: --ros-args -p use_sim_time:=true
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("unitree_test_node");

    // Uruchomienie executora w osobnym wątku, żeby węzeł mógł stale odbierać /clock
    auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    executor->add_node(node);
    std::thread spinner_thread([executor]() {
        executor->spin();
    });

    RCLCPP_INFO(node->get_logger(), "Uruchamianie interfejsu testowego MoveIt...");
    UnitreeMoveitInterface robot_interface(node);

    const auto pushCube = [&](const std::string& cube_name, const std::string& arm_name) {
        RCLCPP_INFO(node->get_logger(), "Test: Ruch do %s...", cube_name.c_str());
        if (!robot_interface.moveToCube(cube_name, arm_name)) {
            RCLCPP_ERROR(node->get_logger(), "Test: Nie udało się dojechać do %s, pomijam pchanie.", cube_name.c_str());
            return false;
        }
<<<<<<< Updated upstream
=======

        RCLCPP_INFO(node->get_logger(), "Test: Pchanie %s za pomocą Pilza...", cube_name.c_str());
        return robot_interface.moveWithCube(cube_name, arm_name);
    };

    robot_interface.init();
    rclcpp::sleep_for(std::chrono::seconds(5));
    bool success = robot_interface.moveToStart();
>>>>>>> Stashed changes

        RCLCPP_INFO(node->get_logger(), "Test: Pchanie %s za pomocą Pilza...", cube_name.c_str());
        return robot_interface.moveWithCube(cube_name, arm_name);
    };

<<<<<<< Updated upstream
    bool success = robot_interface.handsUpPose();

    if (success) {
        RCLCPP_INFO(node->get_logger(), "Pozycja rąk w górę ustawiona pomyślnie.");
        robot_interface.init();
        rclcpp::sleep_for(std::chrono::seconds(5));
        success = robot_interface.moveToStart();
        rclcpp::sleep_for(std::chrono::seconds(2));
    } else {
        RCLCPP_ERROR(node->get_logger(), "Nie udało się ustawić pozycji rąk w górę. Sprawdź, czy robot jest w stanie początkowym.");
    }

    // Po pierwszym błędzie robot nie wykonuje już kolejnych ruchów.
    // Obie kostki z environment_tf.launch.py leżą po lewej stronie, poza zasięgiem prawego ramienia.
    success = success &&
        pushCube("cube_1", "left_arm") &&
        robot_interface.moveToStart() &&
        pushCube("cube_2", "left_arm") &&
=======
    // Po pierwszym błędzie robot nie wykonuje już kolejnych ruchów.
    success = success &&
        pushCube("cube_1", "left_arm") &&
        robot_interface.moveToStart() &&
        pushCube("cube_2", "right_arm") &&
>>>>>>> Stashed changes
        robot_interface.moveToStart();

    if (success) {
        RCLCPP_INFO(node->get_logger(), "Test: Wszystkie ruchy wykonane.");
    } else {
        RCLCPP_ERROR(node->get_logger(), "Test: Przerwany po błędzie.");
    }

    // Sprzątanie wątku i executora po zakończeniu testu
    executor->cancel();
    if (spinner_thread.joinable()) {
        spinner_thread.join();
    }

    rclcpp::shutdown();
    return success ? 0 : 1;
}
