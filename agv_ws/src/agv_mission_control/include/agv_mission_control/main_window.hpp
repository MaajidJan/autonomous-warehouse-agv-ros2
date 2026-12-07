#pragma once

#include <QMainWindow>
#include <QLabel>
#include <QPushButton>
#include <QSlider>
#include <QProgressBar>
#include <QTextEdit>
#include <QLineEdit>
#include <QCheckBox>
#include <QTimer>
#include <memory>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "agv_mission_control/warehouse_radar.hpp"

class AGVMissionControlWindow : public QMainWindow {
    Q_OBJECT

public:
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    explicit AGVMissionControlWindow(rclcpp::Node::SharedPtr node, QWidget *parent = nullptr);
    ~AGVMissionControlWindow() override;

protected:
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;
    void closeEvent(QCloseEvent *event) override;

private slots:
    void processRosEvents();
    void onMapGoalClicked(double x, double y, double yaw);
    void dispatchToStation(int station_idx);
    void togglePatrolLoop();
    void pauseMission();
    void startAutoDocking();
    void sendCustomWaypoint();
    void setTeleopCmd(double vx, double wz);
    void stopRobot();
    void updateVelocitySliders();
    void toggleEmergencyStop();
    void triggerSlipFault();
    void onRaiseLiftClicked();
    void onLowerLiftClicked();
    void onConfirmLiftClicked();
    void onConfirmDropClicked();
    void onResetFaultClicked();
    void onAutoCargoMissionClicked();

private:
    void initUi();
    void logEvent(const QString &text);
    void sendNav2Goal(double x, double y, double yaw);

    // ROS 2 Node & Interfaces
    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr actuator_cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr slip_trigger_pub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_pose_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr raw_image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr speed_scale_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr alert_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr dock_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cargo_cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr agv2_cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr fleet_cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr asrs_cmd_pub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cargo_status_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr cargo_mass_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr lift_height_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr agv2_state_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Pose2D>::SharedPtr agv2_pose_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr agv3_state_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Pose2D>::SharedPtr agv3_pose_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr traffic_zones_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr asrs_state_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Pose2D>::SharedPtr asrs_pose_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr wms_completed_sub_;
    rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
    GoalHandleNav::SharedPtr active_goal_handle_{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Telemetry State
    double robot_x_{0.0};
    double robot_y_{0.0};
    double robot_yaw_{0.0};
    double linear_speed_{0.0};
    double angular_speed_{0.0};
    double total_distance_{0.0};
    double last_x_{0.0};
    double last_y_{0.0};
    bool has_last_pose_{false};

    double battery_pct_{95.0};
    double battery_voltage_{26.4};
    double battery_current_{0.0};
    double speed_scale_{1.0};
    bool is_charging_{false};

    bool is_emergency_stopped_{false};
    bool is_patrol_active_{false};
    int patrol_step_{0};
    int patrol_dwell_ticks_{0};
    bool safety_alert_{false};
    bool has_perception_frame_{false};
    bool has_amcl_pose_{false};
    bool is_navigating_{false};

    double max_linear_vel_{0.60};
    double max_angular_vel_{0.80};

    // Cargo & Lift System State
    QString cargo_status_{"IDLE"};
    float cargo_mass_{0.0f};
    float lift_height_{0.0f};
    bool auto_cargo_mission_active_{false};
    bool auto_cargo_enabled_{false};
    int auto_cargo_step_{0};

    // UI Widgets
    QLabel *state_badge_{nullptr};
    QLabel *battery_label_{nullptr};
    QLabel *pose_label_{nullptr};
    QLabel *speed_label_{nullptr};
    QLabel *safety_badge_{nullptr};
    QPushButton *estop_btn_{nullptr};

    QPushButton *patrol_btn_{nullptr};
    QPushButton *pause_btn_{nullptr};
    QPushButton *dock_btn_{nullptr};
    QPushButton *home_btn_{nullptr};
    QPushButton *inject_slip_btn_{nullptr};

    // Cargo & Lift Deck Controls
    QLabel *cargo_badge_{nullptr};
    QLabel *cargo_mass_lbl_{nullptr};
    QLabel *lift_height_lbl_{nullptr};
    QLabel *align_err_lbl_{nullptr};
    QLabel *fault_banner_lbl_{nullptr};
    QProgressBar *lift_progress_bar_{nullptr};
    QCheckBox *auto_cargo_chk_{nullptr};
    QPushButton *raise_lift_btn_{nullptr};
    QPushButton *lower_lift_btn_{nullptr};
    QPushButton *confirm_lift_btn_{nullptr};
    QPushButton *confirm_drop_btn_{nullptr};
    QPushButton *reset_fault_btn_{nullptr};
    QPushButton *auto_cargo_mission_btn_{nullptr};

    QLineEdit *custom_x_edit_{nullptr};
    QLineEdit *custom_y_edit_{nullptr};
    QLineEdit *custom_yaw_edit_{nullptr};
    QProgressBar *nav_progress_{nullptr};

    WarehouseRadarWidget *radar_widget_{nullptr};

    QLabel *camera_label_{nullptr};
    QSlider *linear_slider_{nullptr};
    QSlider *angular_slider_{nullptr};
    QLabel *linear_val_lbl_{nullptr};
    QLabel *angular_val_lbl_{nullptr};
    QLabel *agv2_status_lbl_{nullptr};
    QLabel *agv3_status_lbl_{nullptr};
    QLabel *asrs_status_lbl_{nullptr};
    QLabel *wms_count_lbl_{nullptr};

    QLabel *led_gazebo_{nullptr};
    QLabel *led_ekf_{nullptr};
    QLabel *led_nav2_{nullptr};
    QLabel *led_amcl_{nullptr};
    QLabel *led_yolo_{nullptr};
    QLabel *led_dock_{nullptr};

    QTextEdit *log_text_{nullptr};
    QTimer *spin_timer_{nullptr};
};

