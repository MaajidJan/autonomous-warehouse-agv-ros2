#include "agv_mission_control/main_window.hpp"

#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QSplitter>
#include <QGroupBox>
#include <QFrame>
#include <QKeyEvent>
#include <QDateTime>
#include <QScrollBar>
#include <cmath>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc/imgproc.hpp>

extern const std::vector<WarehouseStation> NATIVE_STATIONS;

AGVMissionControlWindow::AGVMissionControlWindow(rclcpp::Node::SharedPtr node, QWidget *parent)
    : QMainWindow(parent), node_(node)
{
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // ROS 2 Interfaces
    cmd_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    actuator_cmd_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_actuator", 10);
    estop_pub_ = node_->create_publisher<std_msgs::msg::Bool>("/emergency_stop", 10);
    initial_pose_pub_ = node_->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose", 10);

    // Hardware Emergency Stop & Laser Bumper Trip Listener
    estop_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "/emergency_stop", 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
            if (msg->data && !is_emergency_stopped_) {
                is_emergency_stopped_ = true;
                is_patrol_active_ = false;
                if (nav_client_) {
                    nav_client_->async_cancel_all_goals();
                }
                active_goal_handle_ = nullptr;
                radar_widget_->clearTargetGoal();
                patrol_btn_->setText("▶ START WAREHOUSE PATROL LOOP");
                estop_btn_->setText("✅ RESET EMERGENCY STOP");
                estop_btn_->setStyleSheet("background-color: #238636; color: #ffffff; font-size: 13px; font-weight: 900; padding: 10px 22px; border-radius: 6px; border: 2px solid #2ea043;");
                logEvent("🚨 CRITICAL: HARDWARE E-STOP / BUMPER TRIP! Actuators isolated.");
            }
        });

    // Auto-seed AMCL localization after 1.5s so map->odom TF broadcast is guaranteed
    QTimer::singleShot(1500, this, [this]() {
        geometry_msgs::msg::PoseWithCovarianceStamped p;
        p.header.frame_id = "map";
        p.header.stamp = rclcpp::Time(0);
        p.pose.pose.position.x = 0.0;
        p.pose.pose.position.y = 0.0;
        p.pose.pose.position.z = 0.0;
        p.pose.pose.orientation.w = 1.0;
        p.pose.covariance[0] = 0.25;
        p.pose.covariance[7] = 0.25;
        p.pose.covariance[35] = 0.06;
        initial_pose_pub_->publish(p);
        logEvent("AMCL Initial Pose Seeded at (0.0, 0.0). Global Localization Active.");
    });

    // Global Drift-Free AMCL Map Pose Subscription (REP-105 Industrial Map Frame)
    amcl_pose_sub_ = node_->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/amcl_pose", 10,
        [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
            has_amcl_pose_ = true;
            robot_x_ = msg->pose.pose.position.x;
            robot_y_ = msg->pose.pose.position.y;

            // Quaternion to Yaw
            const auto &q = msg->pose.pose.orientation;
            double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
            double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
            robot_yaw_ = std::atan2(siny_cosp, cosy_cosp);

            radar_widget_->updateRobotPose(robot_x_, robot_y_, robot_yaw_);
        });

    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        "/odometry/filtered", 10,
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
            double px = msg->pose.pose.position.x;
            double py = msg->pose.pose.position.y;

            // If AMCL has not acquired global lock yet, fall back to initial odometry
            if (!has_amcl_pose_) {
                robot_x_ = px;
                robot_y_ = py;

                // Quaternion to Yaw
                const auto &q = msg->pose.pose.orientation;
                double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
                double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
                robot_yaw_ = std::atan2(siny_cosp, cosy_cosp);

                radar_widget_->updateRobotPose(robot_x_, robot_y_, robot_yaw_);
            }

            double lx = msg->twist.twist.linear.x;
            double ly = msg->twist.twist.linear.y;
            linear_speed_ = std::hypot(lx, ly);
            angular_speed_ = msg->twist.twist.angular.z;

            if (has_last_pose_) {
                double dist = std::hypot(px - last_x_, py - last_y_);
                total_distance_ += dist;
            }
            last_x_ = px;
            last_y_ = py;
            has_last_pose_ = true;
        });

    scan_sub_ = node_->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
            double lx = robot_x_ + 0.28 * std::cos(robot_yaw_);
            double ly = robot_y_ + 0.28 * std::sin(robot_yaw_);
            double lyaw = robot_yaw_;

            const std::string src_frame = msg->header.frame_id.empty() ? "laser_frame" : msg->header.frame_id;
            if (tf_buffer_) {
                try {
                    auto tf_stamped = tf_buffer_->lookupTransform("map", src_frame, tf2::TimePointZero);
                    lx = tf_stamped.transform.translation.x;
                    ly = tf_stamped.transform.translation.y;
                    const auto &q = tf_stamped.transform.rotation;
                    lyaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
                } catch (const tf2::TransformException &) {
                    // Fallback to kinematic +0.28m turret offset before TF tree warms up
                }
            }

            std::vector<LidarRaySample> rays;
            rays.reserve(msg->ranges.size());
            float min_r = msg->range_max;

            for (size_t i = 0; i < msg->ranges.size(); ++i) {
                float r = msg->ranges[i];
                double angle = lyaw + (msg->angle_min + static_cast<double>(i) * msg->angle_increment);
                bool valid_hit = std::isfinite(r) && (r > msg->range_min) && (r < msg->range_max);
                float draw_r = valid_hit ? r : std::min(msg->range_max, 14.0f);
                if (valid_hit && r < min_r) {
                    min_r = r;
                }
                rays.push_back(LidarRaySample{
                    lx + static_cast<double>(draw_r) * std::cos(angle),
                    ly + static_cast<double>(draw_r) * std::sin(angle),
                    draw_r,
                    valid_hit
                });
            }
            radar_widget_->updateLidarScan(lx, ly, min_r, rays);
        });

    path_sub_ = node_->create_subscription<nav_msgs::msg::Path>(
        "/plan", 10,
        [this](const nav_msgs::msg::Path::SharedPtr msg) {
            std::vector<std::pair<double, double>> path_pts;
            path_pts.reserve(msg->poses.size());
            for (const auto &p : msg->poses) {
                path_pts.emplace_back(p.pose.position.x, p.pose.position.y);
            }
            radar_widget_->updatePath(path_pts);
        });

    map_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map",
        rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
        [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
            radar_widget_->updateOccupancyGrid(msg);
            logEvent(QString("Static Warehouse Occupancy Grid Map Synchronized (%1x%2 cells, %3m/cell).")
                     .arg(msg->info.width).arg(msg->info.height).arg(msg->info.resolution));
        });

    auto display_image = [this](const sensor_msgs::msg::Image::SharedPtr &msg) {
        if (!msg || msg->data.empty()) return;
        QImage::Format fmt = (msg->encoding == "rgb8") ? QImage::Format_RGB888 : QImage::Format_BGR888;
        QImage q_img(msg->data.data(), msg->width, msg->height, static_cast<int>(msg->step), fmt);
        if (!q_img.isNull() && camera_label_) {
            camera_label_->setPixmap(QPixmap::fromImage(q_img).scaled(
                camera_label_->width(), camera_label_->height(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
        }
    };

    image_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
        "/perception/annotated_image", 10,
        [this, display_image](const sensor_msgs::msg::Image::SharedPtr msg) {
            has_perception_frame_ = true;
            display_image(msg);
        });

    raw_image_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
        "/camera/image_raw", 10,
        [this, display_image](const sensor_msgs::msg::Image::SharedPtr msg) {
            if (!has_perception_frame_) {
                display_image(msg);
            }
        });

    alert_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "/perception/safety_zone_alert", 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
            safety_alert_ = msg->data;
            if (safety_alert_) {
                safety_badge_->setText("⚠️ Safety: OBSTACLE SLOWDOWN");
                safety_badge_->setStyleSheet("font-weight: bold; font-size: 11px; color: #f59e0b;");
            } else {
                safety_badge_->setText("🛡️ Safety: CLEAR");
                safety_badge_->setStyleSheet("font-weight: bold; font-size: 11px; color: #10b981;");
            }
        });

    dock_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/docking/status", 10,
        [this](const std_msgs::msg::String::SharedPtr /*msg*/) {});

    // Fault injection & Hardware Realism Interfaces
    slip_trigger_pub_ = node_->create_publisher<std_msgs::msg::Bool>("/sim/inject_slip", 10);

    battery_sub_ = node_->create_subscription<sensor_msgs::msg::BatteryState>(
        "/battery_state", 10,
        [this](const sensor_msgs::msg::BatteryState::SharedPtr msg) {
            battery_voltage_ = msg->voltage;
            battery_current_ = msg->current;
            battery_pct_ = msg->percentage * 100.0;
        });

    speed_scale_sub_ = node_->create_subscription<std_msgs::msg::Float32>(
        "/perception/speed_scale", 10,
        [this](const std_msgs::msg::Float32::SharedPtr msg) {
            speed_scale_ = msg->data;
        });

    // Industrial Cargo Handling & Multi-Machine Fleet PLC Interfaces
    cargo_cmd_pub_ = node_->create_publisher<std_msgs::msg::String>("/agv/cargo_cmd", 10);
    agv2_cmd_pub_ = node_->create_publisher<std_msgs::msg::String>("/agv2/cmd", 10);
    asrs_cmd_pub_ = node_->create_publisher<std_msgs::msg::String>("/asrs/cmd", 10);

    agv2_state_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/agv2/state", 10,
        [this](const std_msgs::msg::String::SharedPtr msg) {
            if (agv2_status_lbl_) {
                agv2_status_lbl_->setText(QString("AGV-2 Fleet Shuttle: %1").arg(QString::fromStdString(msg->data)));
            }
        });

    agv2_pose_sub_ = node_->create_subscription<geometry_msgs::msg::Pose2D>(
        "/agv2/pose", 10,
        [this](const geometry_msgs::msg::Pose2D::SharedPtr msg) {
            if (radar_widget_) radar_widget_->updateAgv2Pose(msg->x, msg->y, msg->theta);
        });

    asrs_state_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/asrs/state", 10,
        [this](const std_msgs::msg::String::SharedPtr msg) {
            if (asrs_status_lbl_) {
                asrs_status_lbl_->setText(QString("AS/RS Shelf Crane: %1").arg(QString::fromStdString(msg->data)));
            }
        });

    asrs_pose_sub_ = node_->create_subscription<geometry_msgs::msg::Pose2D>(
        "/asrs/pose", 10,
        [this](const geometry_msgs::msg::Pose2D::SharedPtr msg) {
            if (radar_widget_) radar_widget_->updateCranePose(msg->x, msg->y, msg->theta);
        });

    wms_completed_sub_ = node_->create_subscription<std_msgs::msg::Int32>(
        "/wms/completed_pallets", 10,
        [this](const std_msgs::msg::Int32::SharedPtr msg) {
            if (wms_count_lbl_) {
                wms_count_lbl_->setText(QString("WMS Pallets Delivered: %1").arg(msg->data));
            }
        });

    cargo_status_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/agv/cargo_status", 10,
        [this](const std_msgs::msg::String::SharedPtr msg) {
            QString raw_status = QString::fromStdString(msg->data);
            QString fault_detail = "";
            if (raw_status.startsWith("FAULT:")) {
                QStringList parts = raw_status.split(":");
                cargo_status_ = "FAULT";
                if (parts.size() >= 3) {
                    fault_detail = QString("[%1] %2").arg(parts[1], parts.mid(2).join(":"));
                } else if (parts.size() == 2) {
                    fault_detail = parts[1];
                }
            } else {
                cargo_status_ = raw_status;
            }

            if (cargo_badge_) {
                if (cargo_status_ == "LOADED" || cargo_status_ == "TRANSPORT") {
                    cargo_badge_->setText(QString("📦 CARGO: %1").arg(cargo_status_));
                    cargo_badge_->setStyleSheet("font-weight: bold; font-size: 11px; color: #10b981; background: #064e3b; padding: 4px 8px; border-radius: 4px;");
                    radar_widget_->setCargoLoaded(true);
                } else if (cargo_status_ == "LIFTING" || cargo_status_ == "LOWERING" || cargo_status_ == "VERIFY_LOAD" || cargo_status_ == "VERIFY_EMPTY") {
                    cargo_badge_->setText(QString("⚙️ LIFT: %1...").arg(cargo_status_));
                    cargo_badge_->setStyleSheet("font-weight: bold; font-size: 11px; color: #f59e0b; background: #78350f; padding: 4px 8px; border-radius: 4px;");
                } else if (cargo_status_ == "WAIT_OPERATOR_CONFIRM_LIFT") {
                    cargo_badge_->setText("⏳ AWAITING OPERATOR CONFIRM: LIFT");
                    cargo_badge_->setStyleSheet("font-weight: bold; font-size: 11px; color: #fbbf24; background: #78350f; padding: 4px 8px; border-radius: 4px;");
                } else if (cargo_status_ == "WAIT_OPERATOR_CONFIRM_DROP") {
                    cargo_badge_->setText("⏳ AWAITING OPERATOR CONFIRM: DROP");
                    cargo_badge_->setStyleSheet("font-weight: bold; font-size: 11px; color: #38bdf8; background: #0c4a6e; padding: 4px 8px; border-radius: 4px;");
                } else if (cargo_status_ == "FAULT") {
                    cargo_badge_->setText("🚨 CARGO FAULT ACTIVE");
                    cargo_badge_->setStyleSheet("font-weight: bold; font-size: 11px; color: #ef4444; background: #7f1d1d; padding: 4px 8px; border-radius: 4px;");
                } else {
                    cargo_badge_->setText(QString("⚪ CARGO: %1").arg(cargo_status_));
                    cargo_badge_->setStyleSheet("font-weight: bold; font-size: 11px; color: #94a3b8; background: #1e293b; padding: 4px 8px; border-radius: 4px;");
                    radar_widget_->setCargoLoaded(false);
                }
            }

            // Update confirmation buttons (active ONLY in wait states) and fault text
            if (confirm_lift_btn_) {
                bool can_confirm_lift = (cargo_status_ == "WAIT_OPERATOR_CONFIRM_LIFT");
                confirm_lift_btn_->setEnabled(can_confirm_lift);
                confirm_lift_btn_->setStyleSheet(can_confirm_lift
                    ? "background-color: #059669; border-color: #10b981; color: #ffffff; font-weight: bold; padding: 6px; font-size: 11px;"
                    : "background-color: #1e293b; border-color: #334155; color: #64748b; padding: 6px; font-size: 11px;");
            }
            if (confirm_drop_btn_) {
                bool can_confirm_drop = (cargo_status_ == "WAIT_OPERATOR_CONFIRM_DROP");
                confirm_drop_btn_->setEnabled(can_confirm_drop);
                confirm_drop_btn_->setStyleSheet(can_confirm_drop
                    ? "background-color: #0284c7; border-color: #38bdf8; color: #ffffff; font-weight: bold; padding: 6px; font-size: 11px;"
                    : "background-color: #1e293b; border-color: #334155; color: #64748b; padding: 6px; font-size: 11px;");
            }
            if (fault_banner_lbl_) {
                if (cargo_status_ == "FAULT") {
                    QString txt = fault_detail.isEmpty()
                        ? "🚨 FAULT: INTERLOCK TRIPPED (DRIVE/LIFT LOCKED)"
                        : QString("🚨 FAULT %1").arg(fault_detail);
                    fault_banner_lbl_->setText(txt);
                    fault_banner_lbl_->setWordWrap(true);
                    fault_banner_lbl_->setStyleSheet("color: #ef4444; font-weight: bold; background: #450a0a; padding: 4px; border: 1px solid #dc2626; border-radius: 4px; font-size: 10px;");
                } else {
                    fault_banner_lbl_->setText("✅ SYSTEM READY - INTERLOCKS OK");
                    fault_banner_lbl_->setStyleSheet("color: #10b981; font-size: 10px;");
                }
            }
            if (reset_fault_btn_) {
                reset_fault_btn_->setEnabled(cargo_status_ == "FAULT");
            }
        });

    cargo_mass_sub_ = node_->create_subscription<std_msgs::msg::Float32>(
        "/agv/payload_mass", 10,
        [this](const std_msgs::msg::Float32::SharedPtr msg) {
            cargo_mass_ = msg->data;
            if (cargo_mass_lbl_) {
                cargo_mass_lbl_->setText(QString("Payload: %1 kg").arg(static_cast<double>(cargo_mass_), 0, 'f', 1));
            }
        });

    lift_height_sub_ = node_->create_subscription<std_msgs::msg::Float32>(
        "/agv/lift_height", 10,
        [this](const std_msgs::msg::Float32::SharedPtr msg) {
            lift_height_ = msg->data;
            if (lift_progress_bar_) {
                int pct = static_cast<int>((lift_height_ / 0.08f) * 100.0f);
                lift_progress_bar_->setValue(std::clamp(pct, 0, 100));
            }
            if (lift_height_lbl_) {
                lift_height_lbl_->setText(QString("Lift: %1 mm").arg(static_cast<double>(lift_height_ * 1000.0f), 0, 'f', 0));
            }
        });

    // Nav2 Action Client
    nav_client_ = rclcpp_action::create_client<NavigateToPose>(node_, "navigate_to_pose");

    initUi();

    // High-performance timer at 30 Hz (33ms)
    spin_timer_ = new QTimer(this);
    connect(spin_timer_, &QTimer::timeout, this, &AGVMissionControlWindow::processRosEvents);
    spin_timer_->start(33);

    logEvent("Native C++ Mission Control Station Initialized (Zero-GIL Performance Mode).");
    logEvent("Connected to ROS 2 Humble Navigation2, EKF, and YOLO Perception Nodes.");
}

void AGVMissionControlWindow::initUi()
{
    setWindowTitle("Autonomous Warehouse AGV - Native Mission Control Center");
    resize(1360, 840);
    setStyleSheet(R"(
        QMainWindow { background-color: #0d1117; }
        QWidget { color: #f0f6fc; font-family: 'Segoe UI', Arial, sans-serif; }
        QGroupBox {
            border: 1px solid #30363d;
            border-radius: 8px;
            margin-top: 14px;
            font-weight: bold;
            font-size: 11px;
            color: #58a6ff;
            padding: 10px;
            background-color: #161b22;
        }
        QGroupBox::title { subcontrol-origin: margin; left: 12px; padding: 0 4px; }
        QPushButton {
            background-color: #21262d;
            border: 1px solid #363b42;
            border-radius: 6px;
            padding: 8px 14px;
            font-weight: bold;
            font-size: 11px;
            color: #f0f6fc;
        }
        QPushButton:hover { background-color: #30363d; border-color: #58a6ff; }
        QPushButton:pressed { background-color: #1f6feb; color: #ffffff; }
        QTextEdit {
            background-color: #0b0e14;
            border: 1px solid #21262d;
            border-radius: 6px;
            font-family: 'Consolas', monospace;
            font-size: 10px;
            color: #79c0ff;
        }
        QProgressBar {
            border: 1px solid #30363d;
            border-radius: 4px;
            text-align: center;
            background-color: #0d1117;
            color: #f0f6fc;
            font-weight: bold;
            font-size: 10px;
        }
        QProgressBar::chunk { background-color: #238636; border-radius: 3px; }
        QSlider::groove:horizontal { height: 6px; background: #21262d; border-radius: 3px; }
        QSlider::sub-page:horizontal { background: #58a6ff; border-radius: 3px; }
        QSlider::handle:horizontal { background: #f0f6fc; width: 14px; margin: -4px 0; border-radius: 7px; }
    )");

    auto central = new QWidget(this);
    setCentralWidget(central);
    auto main_layout = new QVBoxLayout(central);
    main_layout->setContentsMargins(12, 10, 12, 12);
    main_layout->setSpacing(10);

    // =========================================================================
    // Header Bar
    // =========================================================================
    auto header = new QFrame(this);
    header->setStyleSheet("QFrame { background-color: #161b22; border: 1px solid #30363d; border-radius: 8px; padding: 6px; }");
    auto h_layout = new QHBoxLayout(header);
    h_layout->setContentsMargins(10, 4, 10, 4);

    auto t_box = new QVBoxLayout();
    auto title = new QLabel("AUTONOMOUS WAREHOUSE AGV (NATIVE C++)");
    title->setStyleSheet("font-size: 15px; font-weight: 900; color: #58a6ff; letter-spacing: 1px;");
    auto sub = new QLabel("HIGH-PERFORMANCE INDUSTRIAL AMR FLEET CONTROL");
    sub->setStyleSheet("font-size: 9px; color: #8b949e; font-weight: bold;");
    t_box->addWidget(title);
    t_box->addWidget(sub);
    h_layout->addLayout(t_box);
    h_layout->addSpacing(20);

    state_badge_ = new QLabel("READY - IDLE");
    state_badge_->setStyleSheet("background-color: #064e3b; color: #34d399; font-size: 12px; font-weight: 900; padding: 6px 14px; border-radius: 6px; border: 1px solid #059669;");
    h_layout->addWidget(state_badge_);
    h_layout->addSpacing(15);

    battery_label_ = new QLabel("🔋 Battery: n/a (not simulated)");
    battery_label_->setStyleSheet("font-weight: bold; font-size: 12px; color: #f0f6fc;");
    h_layout->addWidget(battery_label_);

    pose_label_ = new QLabel("📍 Pose: (0.00m, 0.00m, 0.0°)");
    pose_label_->setStyleSheet("font-weight: bold; font-size: 12px; color: #c9d1d9;");
    h_layout->addWidget(pose_label_);

    speed_label_ = new QLabel("⚡ Speed: 0.00 m/s");
    speed_label_->setStyleSheet("font-weight: bold; font-size: 12px; color: #c9d1d9;");
    h_layout->addWidget(speed_label_);

    safety_badge_ = new QLabel("🛡️ Safety: CLEAR");
    safety_badge_->setStyleSheet("font-weight: bold; font-size: 11px; color: #10b981;");
    h_layout->addWidget(safety_badge_);

    h_layout->addStretch();

    estop_btn_ = new QPushButton("🚨 EMERGENCY STOP");
    estop_btn_->setStyleSheet(R"(
        QPushButton { background-color: #da3633; color: #ffffff; font-size: 13px; font-weight: 900; padding: 10px 22px; border-radius: 6px; border: 2px solid #f85149; }
        QPushButton:hover { background-color: #b62324; border-color: #ff7b72; }
    )");
    connect(estop_btn_, &QPushButton::clicked, this, &AGVMissionControlWindow::toggleEmergencyStop);
    h_layout->addWidget(estop_btn_);

    main_layout->addWidget(header);

    // =========================================================================
    // Body Splitter
    // =========================================================================
    auto splitter = new QSplitter(Qt::Horizontal);
    splitter->setChildrenCollapsible(false);

    // COLUMN 1: AUTOMATION & DISPATCH
    auto col1 = new QWidget();
    auto col1_layout = new QVBoxLayout(col1);
    col1_layout->setContentsMargins(0, 0, 4, 0);

    auto auto_box = new QGroupBox("AUTOMATED WAREHOUSE ROUTINES");
    auto auto_l = new QVBoxLayout(auto_box);
    patrol_btn_ = new QPushButton("▶ START WAREHOUSE PATROL LOOP");
    patrol_btn_->setStyleSheet("background-color: #1f6feb; border-color: #388bfd; color: #ffffff;");
    connect(patrol_btn_, &QPushButton::clicked, this, &AGVMissionControlWindow::togglePatrolLoop);
    auto_l->addWidget(patrol_btn_);

    pause_btn_ = new QPushButton("⏸ PAUSE MISSION");
    connect(pause_btn_, &QPushButton::clicked, this, &AGVMissionControlWindow::pauseMission);
    auto_l->addWidget(pause_btn_);

    dock_btn_ = new QPushButton("⚡ AUTO-DOCK TO CHARGER (ArUco ID 42)");
    dock_btn_->setStyleSheet("background-color: #831843; border-color: #be185d; color: #ffffff;");
    connect(dock_btn_, &QPushButton::clicked, this, &AGVMissionControlWindow::startAutoDocking);
    auto_l->addWidget(dock_btn_);

    home_btn_ = new QPushButton("🏠 RETURN TO STAGING HUB");
    connect(home_btn_, &QPushButton::clicked, this, [this]() { dispatchToStation(4); });
    auto_l->addWidget(home_btn_);

    inject_slip_btn_ = new QPushButton("💥 INJECT FLOOR SLIP FAULT (0.7s)");
    inject_slip_btn_->setStyleSheet("background-color: #92400e; border-color: #d97706; color: #fef3c7; font-weight: bold;");
    connect(inject_slip_btn_, &QPushButton::clicked, this, &AGVMissionControlWindow::triggerSlipFault);
    auto_l->addWidget(inject_slip_btn_);

    col1_layout->addWidget(auto_box);

    auto disp_box = new QGroupBox("STATION DISPATCH HUBS");
    auto disp_l = new QVBoxLayout(disp_box);
    for (size_t i = 0; i < NATIVE_STATIONS.size(); ++i) {
        auto btn = new QPushButton(QString("[%1] %2").arg(i + 1).arg(NATIVE_STATIONS[i].name));
        btn->setStyleSheet(QString("border-left: 4px solid %1; text-align: left; padding-left: 10px;").arg(NATIVE_STATIONS[i].color));
        connect(btn, &QPushButton::clicked, this, [this, i]() { dispatchToStation(static_cast<int>(i)); });
        disp_l->addWidget(btn);
    }
    col1_layout->addWidget(disp_box);

    auto cargo_box = new QGroupBox("CARGO LOADING & LIFT DECK CONTROL");
    auto cargo_l = new QVBoxLayout(cargo_box);

    auto cargo_stat_layout = new QHBoxLayout();
    cargo_badge_ = new QLabel("⚪ CARGO: EMPTY");
    cargo_badge_->setStyleSheet("font-weight: bold; font-size: 11px; color: #94a3b8; background: #1e293b; padding: 4px 8px; border-radius: 4px;");
    cargo_mass_lbl_ = new QLabel("Payload: 0.0 kg");
    cargo_mass_lbl_->setStyleSheet("color: #38bdf8; font-weight: bold; font-size: 11px;");
    cargo_stat_layout->addWidget(cargo_badge_);
    cargo_stat_layout->addWidget(cargo_mass_lbl_);
    cargo_l->addLayout(cargo_stat_layout);

    auto lift_gauge_layout = new QHBoxLayout();
    lift_height_lbl_ = new QLabel("Lift: 0 mm");
    lift_height_lbl_->setStyleSheet("font-size: 11px; color: #cbd5e1;");
    lift_progress_bar_ = new QProgressBar();
    lift_progress_bar_->setRange(0, 100);
    lift_progress_bar_->setValue(0);
    lift_progress_bar_->setFixedHeight(14);
    lift_progress_bar_->setTextVisible(false);
    lift_progress_bar_->setStyleSheet("QProgressBar { background-color: #1e293b; border-radius: 4px; } QProgressBar::chunk { background-color: #38bdf8; border-radius: 4px; }");
    lift_gauge_layout->addWidget(lift_height_lbl_);
    lift_gauge_layout->addWidget(lift_progress_bar_);
    cargo_l->addLayout(lift_gauge_layout);

    auto lift_btn_layout = new QHBoxLayout();
    raise_lift_btn_ = new QPushButton("⏏ RAISE LIFT (LOAD)");
    raise_lift_btn_->setStyleSheet("background-color: #065f46; border-color: #059669; color: #ecfdf5; font-weight: bold;");
    connect(raise_lift_btn_, &QPushButton::clicked, this, &AGVMissionControlWindow::onRaiseLiftClicked);

    lower_lift_btn_ = new QPushButton("⏷ LOWER LIFT (UNLOAD)");
    lower_lift_btn_->setStyleSheet("background-color: #1e293b; border-color: #475569; color: #f1f5f9;");
    connect(lower_lift_btn_, &QPushButton::clicked, this, &AGVMissionControlWindow::onLowerLiftClicked);
    lift_btn_layout->addWidget(raise_lift_btn_);
    lift_btn_layout->addWidget(lower_lift_btn_);
    cargo_l->addLayout(lift_btn_layout);

    // Operator Semi-Automatic Confirmation Controls
    auto confirm_btn_layout = new QHBoxLayout();
    confirm_lift_btn_ = new QPushButton("✅ CONFIRM LIFT");
    confirm_lift_btn_->setEnabled(false);
    confirm_lift_btn_->setStyleSheet("background-color: #1e293b; border-color: #334155; color: #64748b; padding: 6px; font-size: 11px;");
    connect(confirm_lift_btn_, &QPushButton::clicked, this, &AGVMissionControlWindow::onConfirmLiftClicked);

    confirm_drop_btn_ = new QPushButton("✅ CONFIRM DROP");
    confirm_drop_btn_->setEnabled(false);
    confirm_drop_btn_->setStyleSheet("background-color: #1e293b; border-color: #334155; color: #64748b; padding: 6px; font-size: 11px;");
    connect(confirm_drop_btn_, &QPushButton::clicked, this, &AGVMissionControlWindow::onConfirmDropClicked);

    confirm_btn_layout->addWidget(confirm_lift_btn_);
    confirm_btn_layout->addWidget(confirm_drop_btn_);
    cargo_l->addLayout(confirm_btn_layout);

    fault_banner_lbl_ = new QLabel("✅ SYSTEM READY - INTERLOCKS OK");
    fault_banner_lbl_->setStyleSheet("color: #10b981; font-size: 10px; padding: 2px;");
    cargo_l->addWidget(fault_banner_lbl_);

    reset_fault_btn_ = new QPushButton("🔄 RESET FAULT");
    reset_fault_btn_->setEnabled(false);
    reset_fault_btn_->setStyleSheet("background-color: #7f1d1d; border-color: #ef4444; color: #ffffff; font-weight: bold; padding: 4px; font-size: 10px;");
    connect(reset_fault_btn_, &QPushButton::clicked, this, &AGVMissionControlWindow::onResetFaultClicked);
    cargo_l->addWidget(reset_fault_btn_);

    auto_cargo_chk_ = new QCheckBox("⚠️ [DEMO ONLY] Autonomous Auto-Handling (Unconfirmed)");
    auto_cargo_chk_->setChecked(false);
    auto_cargo_chk_->setStyleSheet("color: #94a3b8; font-size: 10px; margin-top: 4px;");
    connect(auto_cargo_chk_, &QCheckBox::toggled, this, [this](bool checked) {
        auto_cargo_enabled_ = checked;
        if (cargo_cmd_pub_) {
            std_msgs::msg::String msg;
            msg.data = checked ? "AUTO_ON" : "AUTO_OFF";
            cargo_cmd_pub_->publish(msg);
        }
        logEvent(checked ? "WARNING: Unconfirmed Auto-Cargo Mode ENABLED (Demo Only)." : "Semi-Automatic Mode Active (Operator Confirmation Enforced).");
    });
    cargo_l->addWidget(auto_cargo_chk_);

    auto_cargo_mission_btn_ = new QPushButton("🚀 RUN FULL AUTONOMOUS CARGO MISSION");
    auto_cargo_mission_btn_->setStyleSheet("background-color: #4338ca; border-color: #6366f1; color: #ffffff; font-weight: 900; padding: 8px; font-size: 11px; border-radius: 4px;");
    connect(auto_cargo_mission_btn_, &QPushButton::clicked, this, &AGVMissionControlWindow::onAutoCargoMissionClicked);
    cargo_l->addWidget(auto_cargo_mission_btn_);

    col1_layout->addWidget(cargo_box);

    auto custom_box = new QGroupBox("CUSTOM WAYPOINT DISPATCH");
    auto custom_l = new QGridLayout(custom_box);
    custom_l->addWidget(new QLabel("Target X (m):"), 0, 0);
    custom_x_edit_ = new QLineEdit("0.0");
    custom_l->addWidget(custom_x_edit_, 0, 1);
    custom_l->addWidget(new QLabel("Target Y (m):"), 1, 0);
    custom_y_edit_ = new QLineEdit("0.0");
    custom_l->addWidget(custom_y_edit_, 1, 1);
    custom_l->addWidget(new QLabel("Target Yaw (°):"), 2, 0);
    custom_yaw_edit_ = new QLineEdit("0.0");
    custom_l->addWidget(custom_yaw_edit_, 2, 1);
    auto send_custom = new QPushButton("SEND CUSTOM GOAL");
    connect(send_custom, &QPushButton::clicked, this, &AGVMissionControlWindow::sendCustomWaypoint);
    custom_l->addWidget(send_custom, 3, 0, 1, 2);
    col1_layout->addWidget(custom_box);

    nav_progress_ = new QProgressBar();
    nav_progress_->setValue(100);
    nav_progress_->setFormat("Navigation Status: Idle");
    col1_layout->addWidget(nav_progress_);
    col1_layout->addStretch();
    splitter->addWidget(col1);

    // COLUMN 2: 2D RADAR
    auto map_box = new QGroupBox("WAREHOUSE FLOOR 2D INTERACTIVE RADAR (CLICK TO NAVIGATE)");
    auto map_l = new QVBoxLayout(map_box);
    map_l->setContentsMargins(6, 12, 6, 6);
    radar_widget_ = new WarehouseRadarWidget(this);
    connect(radar_widget_, &WarehouseRadarWidget::goalRequested, this, &AGVMissionControlWindow::onMapGoalClicked);
    map_l->addWidget(radar_widget_);
    splitter->addWidget(map_box);

    // COLUMN 3: AI VISION & TELEOP
    auto col3 = new QWidget();
    auto col3_layout = new QVBoxLayout(col3);
    col3_layout->setContentsMargins(4, 0, 0, 0);

    auto vision_box = new QGroupBox("CAMERA");
    auto vision_l = new QVBoxLayout(vision_box);
    camera_label_ = new QLabel();
    camera_label_->setMinimumSize(320, 200);
    camera_label_->setAlignment(Qt::AlignCenter);
    camera_label_->setStyleSheet("background-color: #0b0e14; border: 1px solid #30363d; border-radius: 6px;");
    camera_label_->setText("Connecting to Camera (/camera/image_raw)...");
    vision_l->addWidget(camera_label_);
    col3_layout->addWidget(vision_box);

    auto teleop_box = new QGroupBox("MANUAL TELEOPERATION CONSOLE");
    auto teleop_l = new QVBoxLayout(teleop_box);
    auto pad_l = new QGridLayout();

    auto btn_fwd = new QPushButton("▲\nFWD");
    btn_fwd->setFixedSize(65, 48);
    connect(btn_fwd, &QPushButton::pressed, this, [this]() { setTeleopCmd(max_linear_vel_, 0.0); });
    connect(btn_fwd, &QPushButton::released, this, &AGVMissionControlWindow::stopRobot);
    pad_l->addWidget(btn_fwd, 0, 1);

    auto btn_left = new QPushButton("◀\nLEFT");
    btn_left->setFixedSize(65, 48);
    connect(btn_left, &QPushButton::pressed, this, [this]() { setTeleopCmd(0.0, max_angular_vel_); });
    connect(btn_left, &QPushButton::released, this, &AGVMissionControlWindow::stopRobot);
    pad_l->addWidget(btn_left, 1, 0);

    auto btn_stop = new QPushButton("🛑\nSTOP");
    btn_stop->setFixedSize(65, 48);
    btn_stop->setStyleSheet("background-color: #8b1113; border-color: #da3633;");
    connect(btn_stop, &QPushButton::clicked, this, &AGVMissionControlWindow::stopRobot);
    pad_l->addWidget(btn_stop, 1, 1);

    auto btn_right = new QPushButton("▶\nRIGHT");
    btn_right->setFixedSize(65, 48);
    connect(btn_right, &QPushButton::pressed, this, [this]() { setTeleopCmd(0.0, -max_angular_vel_); });
    connect(btn_right, &QPushButton::released, this, &AGVMissionControlWindow::stopRobot);
    pad_l->addWidget(btn_right, 1, 2);

    auto btn_rev = new QPushButton("▼\nREV");
    btn_rev->setFixedSize(65, 48);
    connect(btn_rev, &QPushButton::pressed, this, [this]() { setTeleopCmd(-max_linear_vel_, 0.0); });
    connect(btn_rev, &QPushButton::released, this, &AGVMissionControlWindow::stopRobot);
    pad_l->addWidget(btn_rev, 2, 1);
    teleop_l->addLayout(pad_l);

    auto slider_l = new QGridLayout();
    slider_l->addWidget(new QLabel("Max Linear:"), 0, 0);
    linear_slider_ = new QSlider(Qt::Horizontal);
    linear_slider_->setRange(10, 120);
    linear_slider_->setValue(60);
    connect(linear_slider_, &QSlider::valueChanged, this, &AGVMissionControlWindow::updateVelocitySliders);
    slider_l->addWidget(linear_slider_, 0, 1);
    linear_val_lbl_ = new QLabel("0.60 m/s");
    slider_l->addWidget(linear_val_lbl_, 0, 2);

    slider_l->addWidget(new QLabel("Max Angular:"), 1, 0);
    angular_slider_ = new QSlider(Qt::Horizontal);
    angular_slider_->setRange(20, 150);
    angular_slider_->setValue(80);
    connect(angular_slider_, &QSlider::valueChanged, this, &AGVMissionControlWindow::updateVelocitySliders);
    slider_l->addWidget(angular_slider_, 1, 1);
    angular_val_lbl_ = new QLabel("0.80 rad/s");
    slider_l->addWidget(angular_val_lbl_, 1, 2);
    teleop_l->addLayout(slider_l);

    col3_layout->addWidget(teleop_box);

    // Unified Multi-Machine Warehouse Fleet & AS/RS Crane Control Panel
    auto fleet_box = new QGroupBox("FLEET & WAREHOUSE MACHINES (AGV-2 + AS/RS CRANE)");
    auto fleet_l = new QVBoxLayout(fleet_box);
    agv2_status_lbl_ = new QLabel("AGV-2 Fleet Shuttle: IDLE");
    agv2_status_lbl_->setStyleSheet("color: #38bdf8; font-weight: bold; font-size: 10px;");
    asrs_status_lbl_ = new QLabel("AS/RS Shelf Crane: IDLE");
    asrs_status_lbl_->setStyleSheet("color: #facc15; font-weight: bold; font-size: 10px;");
    wms_count_lbl_ = new QLabel("WMS Pallets Delivered: 0");
    wms_count_lbl_->setStyleSheet("color: #34d399; font-weight: bold; font-size: 10px;");
    fleet_l->addWidget(agv2_status_lbl_);
    fleet_l->addWidget(asrs_status_lbl_);
    fleet_l->addWidget(wms_count_lbl_);

    auto btn_agv2_start = new QPushButton("▶ START AGV-2 AUTO-LOOP");
    btn_agv2_start->setStyleSheet("background-color: #0284c7; border-color: #38bdf8; padding: 6px;");
    connect(btn_agv2_start, &QPushButton::clicked, this, [this]() {
        std_msgs::msg::String m; m.data = "START_LOOP";
        if (agv2_cmd_pub_) agv2_cmd_pub_->publish(m);
        logEvent("Fleet Command: AGV-2 Autonomous Pick-and-Drop Loop STARTED.");
    });
    fleet_l->addWidget(btn_agv2_start);

    auto agv2_row = new QHBoxLayout();
    auto btn_agv2_pause = new QPushButton("⏸ PAUSE AGV-2");
    btn_agv2_pause->setStyleSheet("padding: 5px;");
    connect(btn_agv2_pause, &QPushButton::clicked, this, [this]() {
        std_msgs::msg::String m; m.data = "PAUSE";
        if (agv2_cmd_pub_) agv2_cmd_pub_->publish(m);
    });
    auto btn_agv2_home = new QPushButton("🏠 AGV-2 HOME");
    btn_agv2_home->setStyleSheet("padding: 5px;");
    connect(btn_agv2_home, &QPushButton::clicked, this, [this]() {
        std_msgs::msg::String m; m.data = "HOME";
        if (agv2_cmd_pub_) agv2_cmd_pub_->publish(m);
    });
    agv2_row->addWidget(btn_agv2_pause);
    agv2_row->addWidget(btn_agv2_home);
    fleet_l->addLayout(agv2_row);

    auto btn_crane = new QPushButton("🏗️ AS/RS CRANE: PICK SHELF -> CONVEYOR");
    btn_crane->setStyleSheet("background-color: #b45309; border-color: #f59e0b; padding: 6px;");
    connect(btn_crane, &QPushButton::clicked, this, [this]() {
        std_msgs::msg::String m; m.data = "RETRIEVE_NEXT";
        if (asrs_cmd_pub_) asrs_cmd_pub_->publish(m);
        logEvent("AS/RS Crane Command: Retrieving next pallet from High-Bay Shelf -> Inbound Conveyor.");
    });
    fleet_l->addWidget(btn_crane);

    col3_layout->addWidget(fleet_box);
    col3_layout->addStretch();
    splitter->addWidget(col3);

    splitter->setStretchFactor(0, 24);
    splitter->setStretchFactor(1, 52);
    splitter->setStretchFactor(2, 24);
    main_layout->addWidget(splitter, 1);

    // =========================================================================
    // Bottom Health & Activity Log
    // =========================================================================
    auto bottom = new QFrame(this);
    bottom->setStyleSheet("QFrame { background-color: #161b22; border: 1px solid #30363d; border-radius: 8px; padding: 6px; }");
    auto b_layout = new QHBoxLayout(bottom);

    auto led_box = new QGroupBox("SUBSYSTEM HEALTH STATUS");
    auto led_l = new QGridLayout(led_box);
    led_gazebo_ = new QLabel("<span style='color:#10b981; font-size:13px;'>●</span> Gazebo 1000Hz Engine");
    led_ekf_ = new QLabel("<span style='color:#10b981; font-size:13px;'>●</span> EKF 50Hz Odometry");
    led_nav2_ = new QLabel("<span style='color:#10b981; font-size:13px;'>●</span> Nav2 MPPI & Smac");
    led_amcl_ = new QLabel("<span style='color:#10b981; font-size:13px;'>●</span> AMCL Particle Map");
    led_yolo_ = new QLabel("<span style='color:#10b981; font-size:13px;'>●</span> YOLOv8 Perception");
    led_dock_ = new QLabel("<span style='color:#10b981; font-size:13px;'>●</span> ArUco Docking Server");

    led_l->addWidget(led_gazebo_, 0, 0);
    led_l->addWidget(led_ekf_, 0, 1);
    led_l->addWidget(led_nav2_, 0, 2);
    led_l->addWidget(led_amcl_, 1, 0);
    led_l->addWidget(led_yolo_, 1, 1);
    led_l->addWidget(led_dock_, 1, 2);
    b_layout->addWidget(led_box, 30);

    auto log_box = new QGroupBox("MISSION & SAFETY ACTIVITY LOG");
    auto log_l = new QVBoxLayout(log_box);
    log_text_ = new QTextEdit();
    log_text_->setReadOnly(true);
    log_text_->setMaximumHeight(85);
    log_l->addWidget(log_text_);
    b_layout->addWidget(log_box, 70);

    main_layout->addWidget(bottom);
}

AGVMissionControlWindow::~AGVMissionControlWindow()
{
    if (spin_timer_) {
        spin_timer_->stop();
    }
}

void AGVMissionControlWindow::closeEvent(QCloseEvent *event)
{
    if (spin_timer_) {
        spin_timer_->stop();
    }
    QMainWindow::closeEvent(event);
}

void AGVMissionControlWindow::processRosEvents()
{
    if (!rclcpp::ok()) {
        if (spin_timer_) {
            spin_timer_->stop();
        }
        return;
    }

    try {
        rclcpp::spin_some(node_);
    } catch (const std::exception &e) {
        if (spin_timer_) {
            spin_timer_->stop();
        }
        return;
    }

    // Real-time 30 Hz map -> base_footprint TF tracking (eliminates 1 Hz AMCL pose lag)
    if (tf_buffer_) {
        try {
            auto tf_robot = tf_buffer_->lookupTransform("map", "base_footprint", tf2::TimePointZero);
            has_amcl_pose_ = true;
            robot_x_ = tf_robot.transform.translation.x;
            robot_y_ = tf_robot.transform.translation.y;
            const auto &q = tf_robot.transform.rotation;
            robot_yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
            radar_widget_->updateRobotPose(robot_x_, robot_y_, robot_yaw_);
        } catch (const tf2::TransformException &) {
        }
    }

    pose_label_->setText(QString("📍 Pose: (%1m, %2m, %3°)")
        .arg(robot_x_, 5, 'f', 2, ' ')
        .arg(robot_y_, 5, 'f', 2, ' ')
        .arg(robot_yaw_ * 180.0 / M_PI, 5, 'f', 1, ' '));

    speed_label_->setText(QString("⚡ Speed: %1 m/s | Odo: %2 m")
        .arg(linear_speed_, 4, 'f', 2)
        .arg(total_distance_, 5, 'f', 1));

    battery_label_->setText("🔋 Battery: n/a (not simulated)");

    if (safety_alert_) {
        safety_badge_->setText(QString("⚠️ Fusion Slowdown (%1x speed)").arg(speed_scale_, 0, 'f', 2));
        safety_badge_->setStyleSheet("font-weight: bold; font-size: 11px; color: #f59e0b;");
    } else {
        safety_badge_->setText("🛡️ Safety: CLEAR (1.0x speed)");
        safety_badge_->setStyleSheet("font-weight: bold; font-size: 11px; color: #10b981;");
    }

    if (is_emergency_stopped_) {
        // Continuous 30 Hz hard clamping: publish zero to both cmd_vel and cmd_vel_actuator
        geometry_msgs::msg::Twist stop_twist;
        cmd_pub_->publish(stop_twist);
        if (actuator_cmd_pub_) actuator_cmd_pub_->publish(stop_twist);

        std_msgs::msg::Bool estop_msg;
        estop_msg.data = true;
        if (estop_pub_) estop_pub_->publish(estop_msg);

        state_badge_->setText("🚨 EMERGENCY STOPPED");
        state_badge_->setStyleSheet("background-color: #8b1113; color: #ff7b72; font-size: 12px; font-weight: 900; padding: 6px 14px; border-radius: 6px; border: 1px solid #da3633;");
    } else if (is_patrol_active_) {
        state_badge_->setText(QString("PATROL LOOP: %1").arg(NATIVE_STATIONS[patrol_step_].name.split(":")[0]));
        state_badge_->setStyleSheet("background-color: #1f6feb; color: #ffffff; font-size: 12px; font-weight: 900; padding: 6px 14px; border-radius: 6px; border: 1px solid #388bfd;");
    } else if (auto_cargo_mission_active_) {
        state_badge_->setText(QString("CARGO MISSION: STEP %1/4").arg(auto_cargo_step_));
        state_badge_->setStyleSheet("background-color: #4338ca; color: #ffffff; font-size: 12px; font-weight: 900; padding: 6px 14px; border-radius: 6px; border: 1px solid #6366f1;");
    } else if (is_navigating_ || active_goal_handle_ || linear_speed_ > 0.05) {
        state_badge_->setText("NAVIGATING TO GOAL");
        state_badge_->setStyleSheet("background-color: #0c4a6e; color: #7dd3fc; font-size: 12px; font-weight: 900; padding: 6px 14px; border-radius: 6px; border: 1px solid #0284c7;");
    } else {
        state_badge_->setText("READY - IDLE");
        state_badge_->setStyleSheet("background-color: #064e3b; color: #34d399; font-size: 12px; font-weight: 900; padding: 6px 14px; border-radius: 6px; border: 1px solid #059669;");
    }

    if (is_patrol_active_) {
        if (!active_goal_handle_) {
            patrol_dwell_ticks_++;
            if (patrol_dwell_ticks_ < 90) {
                if (patrol_dwell_ticks_ == 1) {
                    logEvent(QString("Simulating cargo transfer at %1 (3s)...").arg(NATIVE_STATIONS[patrol_step_].name));
                }
            } else {
                patrol_dwell_ticks_ = 0;
                patrol_step_ = (patrol_step_ + 1) % NATIVE_STATIONS.size();
                dispatchToStation(patrol_step_);
            }
        }
    }

    // Autonomous Conveyor-to-AGV Pick-and-Drop Transport Mission Sequencer
    if (auto_cargo_mission_active_) {
        if (auto_cargo_step_ == 1) {
            double dist_to_st1 = std::hypot(robot_x_ - 3.85, robot_y_ - 6.50);
            if (dist_to_st1 < 0.65 && !is_navigating_ && linear_speed_ < 0.08) {
                logEvent("Step 2/4: Docked at Inbound Conveyor Port (3.85, 6.5). Handshaking PLC -> Rolling Pallet onto AGV Deck...");
                onRaiseLiftClicked();
                auto_cargo_step_ = 2;
            }
        } else if (auto_cargo_step_ == 2) {
            if (cargo_status_ == "LOADED" || cargo_status_ == "TRANSPORT") {
                logEvent(QString("Step 3/4: Pallet Transferred & Locked on AGV Roller Deck (%1 kg). Navigating to Outbound Conveyor (-3.85, -6.5)...")
                         .arg(static_cast<double>(cargo_mass_), 0, 'f', 1));
                dispatchToStation(2); // Station 3: Outbound Conveyor Dock (-3.85, -6.5)
                auto_cargo_step_ = 3;
            }
        } else if (auto_cargo_step_ == 3) {
            double dist_to_st3 = std::hypot(robot_x_ - (-3.85), robot_y_ - (-6.50));
            if (dist_to_st3 < 0.65 && !is_navigating_ && linear_speed_ < 0.08) {
                logEvent("Step 4/4: Docked at Outbound Conveyor Port (-3.85, -6.5). Rolling Pallet off AGV -> Outbound Belt...");
                onLowerLiftClicked();
                auto_cargo_step_ = 4;
            }
        } else if (auto_cargo_step_ == 4) {
            if (cargo_status_ == "IDLE" || cargo_status_ == "EMPTY") {
                logEvent("=== Conveyor Pick-and-Drop Complete! Outbound Belt clearing pallet; Inbound Conveyor advancing next pallet. Returning Home. ===");
                auto_cargo_mission_active_ = false;
                auto_cargo_step_ = 0;
                dispatchToStation(4); // Home
            }
        }
    } else if (auto_cargo_enabled_) {
        // Continuous hands-free auto handling on station arrival
        double dist_to_st1 = std::hypot(robot_x_ - 4.0, robot_y_ - 6.5);
        if (dist_to_st1 < 0.35 && !is_navigating_ && linear_speed_ < 0.08 && (cargo_status_ == "IDLE" || cargo_status_ == "EMPTY")) {
            logEvent("🤖 [AUTONOMOUS WMS] Centered under Pod #1 at Station 1 (4.0, 6.5). Raising physical lift deck...");
            onRaiseLiftClicked();
        }
        double dist_to_st3 = std::hypot(robot_x_ - (-4.0), robot_y_ - (-6.5));
        if (dist_to_st3 < 0.35 && !is_navigating_ && linear_speed_ < 0.08 && (cargo_status_ == "LOADED" || cargo_status_ == "TRANSPORT")) {
            logEvent("🤖 [AUTONOMOUS WMS] Centered at Station 3 Drop Zone (-4.0, -6.5). Lowering physical lift deck to place pod...");
            onLowerLiftClicked();
        }
    }
}

void AGVMissionControlWindow::dispatchToStation(int station_idx)
{
    if (is_emergency_stopped_) {
        logEvent("Cannot dispatch: Emergency Stop is active!");
        return;
    }
    const auto &st = NATIVE_STATIONS[station_idx];
    logEvent(QString("Dispatching AGV to %1 (X=%2, Y=%3)...").arg(st.name).arg(st.x).arg(st.y));
    radar_widget_->setTargetGoal(st.x, st.y, st.yaw);
    sendNav2Goal(st.x, st.y, st.yaw);
}

void AGVMissionControlWindow::onMapGoalClicked(double x, double y, double yaw)
{
    if (is_emergency_stopped_) {
        logEvent("Cannot navigate: Emergency Stop is active!");
        return;
    }
    logEvent(QString("User clicked map radar at (%1, %2). Navigating...").arg(x, 0, 'f', 2).arg(y, 0, 'f', 2));
    sendNav2Goal(x, y, yaw);
}

void AGVMissionControlWindow::sendCustomWaypoint()
{
    bool ok_x, ok_y, ok_yaw;
    double x = custom_x_edit_->text().toDouble(&ok_x);
    double y = custom_y_edit_->text().toDouble(&ok_y);
    double yaw_deg = custom_yaw_edit_->text().toDouble(&ok_yaw);
    if (!ok_x || !ok_y || !ok_yaw) {
        logEvent("Invalid coordinate numbers in custom dispatch.");
        return;
    }
    double yaw_rad = yaw_deg * M_PI / 180.0;
    radar_widget_->setTargetGoal(x, y, yaw_rad);
    sendNav2Goal(x, y, yaw_rad);
}

void AGVMissionControlWindow::sendNav2Goal(double x, double y, double yaw)
{
    if (!nav_client_->wait_for_action_server(std::chrono::milliseconds(1500))) {
        logEvent("Nav2 action server not responding yet.");
        return;
    }

    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = rclcpp::Time(0);
    goal.pose.pose.position.x = x;
    goal.pose.pose.position.y = y;
    goal.pose.pose.position.z = 0.0;
    goal.pose.pose.orientation.z = std::sin(yaw / 2.0);
    goal.pose.pose.orientation.w = std::cos(yaw / 2.0);

    is_navigating_ = true;
    nav_progress_->setFormat(QString("Navigating to (%1, %2)...").arg(x, 0, 'f', 1).arg(y, 0, 'f', 1));
    nav_progress_->setValue(30);

    auto send_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    send_options.feedback_callback = [this](GoalHandleNav::SharedPtr, const std::shared_ptr<const NavigateToPose::Feedback> feedback) {
        float rem = feedback->distance_remaining;
        nav_progress_->setFormat(QString("Distance remaining: %1 m").arg(rem, 0, 'f', 2));
        int p = std::max(10, std::min(95, static_cast<int>(100 - rem * 15)));
        nav_progress_->setValue(p);
    };

    send_options.goal_response_callback = [this](const GoalHandleNav::SharedPtr &goal_handle) {
        if (!goal_handle) {
            logEvent("Nav2 Goal Rejected by Planner.");
            active_goal_handle_ = nullptr;
            is_navigating_ = false;
            nav_progress_->setFormat("Goal Rejected");
            nav_progress_->setValue(0);
        } else {
            logEvent("Nav2 Goal Accepted. Smac 2D Global Path generated.");
            active_goal_handle_ = goal_handle;
            is_navigating_ = true;
        }
    };

    send_options.result_callback = [this](const GoalHandleNav::WrappedResult &result) {
        is_navigating_ = false;
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
            logEvent("Target Destination Reached Successfully!");
            nav_progress_->setFormat("Target Arrived");
            nav_progress_->setValue(100);
        } else {
            logEvent("Navigation Complete / Aborted.");
            nav_progress_->setFormat("Navigation Complete / Aborted");
            nav_progress_->setValue(0);
        }
        active_goal_handle_ = nullptr;
        radar_widget_->clearTargetGoal();
    };

    nav_client_->async_send_goal(goal, send_options);
}

void AGVMissionControlWindow::togglePatrolLoop()
{
    is_patrol_active_ = !is_patrol_active_;
    if (is_patrol_active_) {
        if (is_emergency_stopped_) {
            is_patrol_active_ = false;
            logEvent("Cannot start patrol: Emergency Stop is active.");
            return;
        }
        patrol_step_ = 0;
        patrol_dwell_ticks_ = 0;
        patrol_btn_->setText("⏹ STOP WAREHOUSE PATROL LOOP");
        patrol_btn_->setStyleSheet("background-color: #da3633; border-color: #f85149; color: #ffffff;");
        logEvent("Starting Automated Continuous Warehouse Patrol Loop...");
        dispatchToStation(patrol_step_);
    } else {
        patrol_btn_->setText("▶ START WAREHOUSE PATROL LOOP");
        patrol_btn_->setStyleSheet("background-color: #1f6feb; border-color: #388bfd; color: #ffffff;");
        logEvent("Automated Patrol Loop Stopped.");
    }
}

void AGVMissionControlWindow::pauseMission()
{
    is_navigating_ = false;
    if (nav_client_) {
        nav_client_->async_cancel_all_goals();
    }
    active_goal_handle_ = nullptr;
    radar_widget_->clearTargetGoal();
    stopRobot();
    logEvent("Current navigation goal paused/cancelled.");
}

void AGVMissionControlWindow::startAutoDocking()
{
    if (is_emergency_stopped_) {
        logEvent("Cannot dock: Emergency Stop is active!");
        return;
    }
    logEvent("Executing Automated Docking Sequence to Station 4...");
    dispatchToStation(3); // Station 4 is index 3
}

void AGVMissionControlWindow::updateVelocitySliders()
{
    max_linear_vel_ = linear_slider_->value() / 100.0;
    max_angular_vel_ = angular_slider_->value() / 100.0;
    linear_val_lbl_->setText(QString("%1 m/s").arg(max_linear_vel_, 0, 'f', 2));
    angular_val_lbl_->setText(QString("%1 rad/s").arg(max_angular_vel_, 0, 'f', 2));
}

void AGVMissionControlWindow::setTeleopCmd(double vx, double wz)
{
    if (is_emergency_stopped_) {
        stopRobot();
        return;
    }
    geometry_msgs::msg::Twist t;
    t.linear.x = vx;
    t.angular.z = wz;
    cmd_pub_->publish(t);
}

void AGVMissionControlWindow::stopRobot()
{
    geometry_msgs::msg::Twist t;
    cmd_pub_->publish(t);
    if (actuator_cmd_pub_) {
        actuator_cmd_pub_->publish(t);
    }
}

void AGVMissionControlWindow::keyPressEvent(QKeyEvent *event)
{
    if (event->isAutoRepeat()) return;
    if (is_emergency_stopped_) {
        stopRobot();
        return;
    }
    int k = event->key();
    if (k == Qt::Key_Up || k == Qt::Key_W) {
        setTeleopCmd(max_linear_vel_, 0.0);
    } else if (k == Qt::Key_Down || k == Qt::Key_S) {
        setTeleopCmd(-max_linear_vel_, 0.0);
    } else if (k == Qt::Key_Left || k == Qt::Key_A) {
        setTeleopCmd(0.0, max_angular_vel_);
    } else if (k == Qt::Key_Right || k == Qt::Key_D) {
        setTeleopCmd(0.0, -max_angular_vel_);
    } else if (k == Qt::Key_Space) {
        stopRobot();
    } else {
        QMainWindow::keyPressEvent(event);
    }
}

void AGVMissionControlWindow::keyReleaseEvent(QKeyEvent *event)
{
    if (event->isAutoRepeat()) return;
    int k = event->key();
    if (k == Qt::Key_Up || k == Qt::Key_Down || k == Qt::Key_Left || k == Qt::Key_Right ||
        k == Qt::Key_W || k == Qt::Key_A || k == Qt::Key_S || k == Qt::Key_D) {
        stopRobot();
    } else {
        QMainWindow::keyReleaseEvent(event);
    }
}

void AGVMissionControlWindow::toggleEmergencyStop()
{
    is_emergency_stopped_ = !is_emergency_stopped_;

    std_msgs::msg::Bool estop_msg;
    estop_msg.data = is_emergency_stopped_;
    if (estop_pub_) estop_pub_->publish(estop_msg);

    // Hard stop on both virtual /cmd_vel and physical /cmd_vel_actuator
    geometry_msgs::msg::Twist zero_twist;
    for (int i = 0; i < 5; ++i) {
        cmd_pub_->publish(zero_twist);
        if (actuator_cmd_pub_) actuator_cmd_pub_->publish(zero_twist);
    }

    if (is_emergency_stopped_) {
        is_navigating_ = false;
        if (nav_client_) {
            nav_client_->async_cancel_all_goals();
        }
        active_goal_handle_ = nullptr;
        radar_widget_->clearTargetGoal();
        is_patrol_active_ = false;

        patrol_btn_->setText("▶ START WAREHOUSE PATROL LOOP");
        patrol_btn_->setStyleSheet("background-color: #1f6feb; border-color: #388bfd; color: #ffffff;");
        estop_btn_->setText("✅ RESET EMERGENCY STOP");
        estop_btn_->setStyleSheet("background-color: #238636; color: #ffffff; font-size: 13px; font-weight: 900; padding: 10px 22px; border-radius: 6px; border: 2px solid #2ea043;");
        logEvent("🚨 CRITICAL: EMERGENCY STOP ENGAGED! All actuators isolated. Nav2 cancelled.");
    } else {
        estop_btn_->setText("🚨 EMERGENCY STOP");
        estop_btn_->setStyleSheet("background-color: #da3633; color: #ffffff; font-size: 13px; font-weight: 900; padding: 10px 22px; border-radius: 6px; border: 2px solid #f85149;");
        logEvent("Emergency Stop cleared. Ready for normal operation.");
    }
}

void AGVMissionControlWindow::triggerSlipFault()
{
    std_msgs::msg::Bool msg;
    msg.data = true;
    if (slip_trigger_pub_) {
        slip_trigger_pub_->publish(msg);
        logEvent("💥 FAULT INJECTED: 0.7s Simulated oil-patch wheel slip burst triggered!");
    }
}

void AGVMissionControlWindow::onRaiseLiftClicked()
{
    if (cargo_cmd_pub_) {
        std_msgs::msg::String msg;
        msg.data = "LOAD";
        cargo_cmd_pub_->publish(msg);
        logEvent("Manual Command: Actuating Electric Lift Up (Engaging Cargo Lock)...");
    }
}

void AGVMissionControlWindow::onLowerLiftClicked()
{
    if (cargo_cmd_pub_) {
        std_msgs::msg::String msg;
        msg.data = "UNLOAD";
        cargo_cmd_pub_->publish(msg);
        logEvent("Manual Command: Lowering Electric Lift (Releasing Cargo to Floor)...");
    }
}

void AGVMissionControlWindow::onConfirmLiftClicked()
{
    if (cargo_cmd_pub_) {
        std_msgs::msg::String msg;
        msg.data = "CONFIRM_LIFT";
        cargo_cmd_pub_->publish(msg);
        logEvent("Operator Authorization: CONFIRM LIFT executed. Actuating lift deck to 80 mm.");
    }
}

void AGVMissionControlWindow::onConfirmDropClicked()
{
    if (cargo_cmd_pub_) {
        std_msgs::msg::String msg;
        msg.data = "CONFIRM_DROP";
        cargo_cmd_pub_->publish(msg);
        logEvent("Operator Authorization: CONFIRM DROP executed. Lowering lift deck to 0 mm.");
    }
}

void AGVMissionControlWindow::onResetFaultClicked()
{
    if (cargo_cmd_pub_) {
        std_msgs::msg::String msg;
        msg.data = "RESET_FAULT";
        cargo_cmd_pub_->publish(msg);
        logEvent("Operator Command: Resetting Cargo Supervisor Fault State.");
    }
}

void AGVMissionControlWindow::onAutoCargoMissionClicked()
{
    if (is_emergency_stopped_) {
        logEvent("Cannot start cargo mission: Emergency Stop is active!");
        return;
    }
    if (auto_cargo_chk_ && !auto_cargo_chk_->isChecked()) {
        auto_cargo_chk_->setChecked(true);
    } else if (cargo_cmd_pub_) {
        std_msgs::msg::String msg;
        msg.data = "AUTO_ON";
        cargo_cmd_pub_->publish(msg);
    }
    auto_cargo_mission_active_ = true;
    auto_cargo_step_ = 1;
    logEvent("==========================================================================");
    logEvent("=== INITIATING AUTONOMOUS PICK-AND-PLACE MISSION (STATION 1 -> STATION 3) ===");
    logEvent("==========================================================================");
    logEvent("Step 1/4: Navigating AGV directly underneath Cargo Pod #1 at Station 1 (4.0, 6.5)...");
    dispatchToStation(0); // Station 1: Inbound Receiving (4.0, 6.5)
}

void AGVMissionControlWindow::logEvent(const QString &text)
{
    QString time_str = QDateTime::currentDateTime().toString("HH:mm:ss");
    log_text_->append(QString("[%1] %2").arg(time_str, text));
    log_text_->moveCursor(QTextCursor::End);
    auto sb = log_text_->verticalScrollBar();
    sb->setValue(sb->maximum());
}
