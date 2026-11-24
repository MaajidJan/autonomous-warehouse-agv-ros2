#include <QApplication>
#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "agv_mission_control/main_window.hpp"

int main(int argc, char **argv)
{
    // Initialize ROS 2
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("agv_native_mission_control");

    // Initialize Qt GUI Application
    QApplication app(argc, argv);
    app.setStyle("Fusion");

    AGVMissionControlWindow window(node);
    window.show();

    int result = app.exec();

    // Clean Shutdown
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    return result;
}

