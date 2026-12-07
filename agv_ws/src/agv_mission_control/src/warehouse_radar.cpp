#include "agv_mission_control/warehouse_radar.hpp"
#include <QMouseEvent>
#include <QPen>
#include <QBrush>
#include <QFont>
#include <cmath>
#include <algorithm>

extern const std::vector<WarehouseStation> NATIVE_STATIONS = {
    {"Station 1: Inbound Conveyor Dock (Pick)", 3.85, 6.5, 0.0, "#00d2ff"},
    {"Station 2: Transfer Cart Staging", 5.0, 0.0, 0.0, "#ffaa00"},
    {"Station 3: Outbound Conveyor Dock (Drop)", -3.85, -6.5, 3.14159, "#00ff88"},
    {"Station 4: Charging Pad (ArUco)", -6.8, 0.0, 3.14, "#ff3366"},
    {"Home: Central Staging Hub", 0.0, 0.0, 0.0, "#aa88ff"}
};

WarehouseRadarWidget::WarehouseRadarWidget(QWidget *parent)
    : QWidget(parent)
{
    setMinimumSize(480, 480);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    setMouseTracking(true);
}

void WarehouseRadarWidget::updateRobotPose(double x, double y, double yaw)
{
    robot_x_ = x;
    robot_y_ = y;
    robot_yaw_ = yaw;

    if (trajectory_history_.empty() ||
        std::hypot(x - trajectory_history_.back().first, y - trajectory_history_.back().second) > 0.04) {
        trajectory_history_.emplace_back(x, y);
        if (trajectory_history_.size() > 350) {
            trajectory_history_.erase(trajectory_history_.begin());
        }
    }
    update();
}

void WarehouseRadarWidget::updateAgv2Pose(double x, double y, double yaw)
{
    agv2_x_ = x;
    agv2_y_ = y;
    agv2_yaw_ = yaw;
    has_agv2_ = true;
    update();
}

void WarehouseRadarWidget::updateAgv3Pose(double x, double y, double yaw)
{
    agv3_x_ = x;
    agv3_y_ = y;
    agv3_yaw_ = yaw;
    has_agv3_ = true;
    update();
}

void WarehouseRadarWidget::updateCranePose(double x, double y, double z)
{
    crane_x_ = x;
    crane_y_ = y;
    crane_z_ = z;
    has_crane_ = true;
    update();
}

void WarehouseRadarWidget::updateTrafficZones(const QString &zones)
{
    traffic_zones_ = zones;
    update();
}

void WarehouseRadarWidget::updateLidarScan(double origin_x, double origin_y, float min_range, const std::vector<LidarRaySample> &rays)
{
    laser_origin_x_ = origin_x;
    laser_origin_y_ = origin_y;
    lidar_min_range_ = min_range;
    lidar_rays_ = rays;
    update();
}

void WarehouseRadarWidget::updatePath(const std::vector<std::pair<double, double>> &path)
{
    planned_path_ = path;
    update();
}

void WarehouseRadarWidget::updateOccupancyGrid(const nav_msgs::msg::OccupancyGrid::SharedPtr &grid)
{
    if (!grid) return;
    map_origin_x_ = grid->info.origin.position.x;
    map_origin_y_ = grid->info.origin.position.y;
    map_resolution_ = grid->info.resolution;
    map_width_ = grid->info.width;
    map_height_ = grid->info.height;

    QImage img(map_width_, map_height_, QImage::Format_ARGB32);
    // ROS OccupancyGrid row 0 is bottom-left, QImage row 0 is top-left
    for (uint32_t y = 0; y < map_height_; ++y) {
        for (uint32_t x = 0; x < map_width_; ++x) {
            int8_t val = grid->data[y * map_width_ + x];
            QRgb col;
            if (val == 0) {
                // Free warehouse aisle floor
                col = qRgba(16, 22, 33, 255);
            } else if (val >= 80) {
                // Real SLAM Walls & Storage Racks: Crisp slate-blue structural fill
                col = qRgba(52, 84, 128, 255);
            } else if (val > 0) {
                // Subtle occupancy transition
                col = qRgba(34, 52, 82, 200);
            } else {
                // Exterior unknown region
                col = qRgba(10, 14, 21, 255);
            }
            img.setPixel(x, map_height_ - 1 - y, col);
        }
    }
    map_pixmap_ = QPixmap::fromImage(img);
    has_map_ = true;
    update();
}

void WarehouseRadarWidget::setTargetGoal(double x, double y, double yaw)
{
    has_target_goal_ = true;
    target_x_ = x;
    target_y_ = y;
    target_yaw_ = yaw;
    update();
}

void WarehouseRadarWidget::clearTargetGoal()
{
    has_target_goal_ = false;
    update();
}

void WarehouseRadarWidget::setCargoLoaded(bool loaded)
{
    cargo_loaded_ = loaded;
    update();
}

std::pair<double, double> WarehouseRadarWidget::worldToScreen(double wx, double wy) const
{
    double w = static_cast<double>(width());
    double h = static_cast<double>(height());
    double dim = std::min(w, h);
    double offset_x = (w - dim) / 2.0;
    double offset_y = (h - dim) / 2.0;

    double sx = offset_x + ((wx - world_min_) / (world_max_ - world_min_)) * dim;
    double sy = offset_y + ((world_max_ - wy) / (world_max_ - world_min_)) * dim;
    return {sx, sy};
}

std::pair<double, double> WarehouseRadarWidget::screenToWorld(double sx, double sy) const
{
    double w = static_cast<double>(width());
    double h = static_cast<double>(height());
    double dim = std::min(w, h);
    double offset_x = (w - dim) / 2.0;
    double offset_y = (h - dim) / 2.0;

    double wx = world_min_ + ((sx - offset_x) / dim) * (world_max_ - world_min_);
    double wy = world_max_ - ((sy - offset_y) / dim) * (world_max_ - world_min_);
    return {wx, wy};
}

void WarehouseRadarWidget::mousePressEvent(QMouseEvent *event)
{
    if (event->button() == Qt::LeftButton) {
        auto [wx, wy] = screenToWorld(event->x(), event->y());
        wx = std::max(-9.0, std::min(9.0, wx));
        wy = std::max(-9.0, std::min(9.0, wy));

        double heading = std::atan2(wy - robot_y_, wx - robot_x_);
        setTargetGoal(wx, wy, heading);
        emit goalRequested(wx, wy, heading);
    }
}

void WarehouseRadarWidget::paintEvent(QPaintEvent * /*event*/)
{
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);

    int w = width();
    int h = height();

    // 1. Dark High-Contrast Industrial Canvas Background
    painter.fillRect(0, 0, w, h, QColor(10, 14, 21));

    // 2. Real Occupancy Grid Map from Nav2 Map Server (/map)
    if (has_map_ && !map_pixmap_.isNull()) {
        auto [tlx, tly] = worldToScreen(map_origin_x_, map_origin_y_ + map_height_ * map_resolution_);
        auto [brx, bry] = worldToScreen(map_origin_x_ + map_width_ * map_resolution_, map_origin_y_);
        painter.drawPixmap(QRectF(tlx, tly, brx - tlx, bry - tly).toRect(), map_pixmap_);
    }

    // 3. Coordinate Metric Grid Lines (every 2m)
    QPen grid_pen(QColor(30, 42, 58, 170), 1, Qt::DotLine);
    painter.setPen(grid_pen);
    for (int g = -10; g <= 10; g += 2) {
        auto [x1, y1] = worldToScreen(g, -10.0);
        auto [x2, y2] = worldToScreen(g, 10.0);
        painter.drawLine(static_cast<int>(x1), static_cast<int>(y1), static_cast<int>(x2), static_cast<int>(y2));

        auto [x3, y3] = worldToScreen(-10.0, g);
        auto [x4, y4] = worldToScreen(10.0, g);
        painter.drawLine(static_cast<int>(x3), static_cast<int>(y3), static_cast<int>(x4), static_cast<int>(y4));
    }

    // 4. REAL 360-Degree /scan LiDAR Visibility Fan, Laser Beams, and Range-Colored Point Cloud
    if (!lidar_rays_.empty()) {
        auto [lox, loy] = worldToScreen(laser_origin_x_, laser_origin_y_);

        // 4a. Translucent 360-degree free-space laser scan visibility polygon
        QPolygonF scan_fan;
        scan_fan.reserve(static_cast<int>(lidar_rays_.size()) + 2);
        for (const auto &ray : lidar_rays_) {
            auto [hx, hy] = worldToScreen(ray.wx, ray.wy);
            scan_fan << QPointF(hx, hy);
        }
        painter.setPen(Qt::NoPen);
        painter.setBrush(QBrush(QColor(0, 235, 170, 24)));
        painter.drawPolygon(scan_fan);

        // 4b. Radial 2D LiDAR laser beams from laser_frame turret to real hits
        size_t ray_step = std::max<size_t>(1, lidar_rays_.size() / 96);
        for (size_t i = 0; i < lidar_rays_.size(); i += ray_step) {
            const auto &ray = lidar_rays_[i];
            auto [hx, hy] = worldToScreen(ray.wx, ray.wy);
            QColor beam_col;
            if (ray.hit && ray.range < 1.0f) {
                beam_col = QColor(255, 60, 80, 75);
            } else if (ray.hit && ray.range < 2.2f) {
                beam_col = QColor(255, 180, 0, 55);
            } else {
                beam_col = QColor(0, 235, 175, 38);
            }
            painter.setPen(QPen(beam_col, 1.0));
            painter.drawLine(QPointF(lox, loy), QPointF(hx, hy));
        }

        // 4c. Full-resolution 640-beam LiDAR obstacle surface returns
        painter.setPen(Qt::NoPen);
        for (const auto &ray : lidar_rays_) {
            if (!ray.hit) continue;
            auto [hx, hy] = worldToScreen(ray.wx, ray.wy);
            QColor hit_col;
            double pt_rad = 1.9;
            if (ray.range < 1.0f) {
                hit_col = QColor(255, 55, 85, 245);
                pt_rad = 2.4;
            } else if (ray.range < 2.2f) {
                hit_col = QColor(255, 185, 15, 235);
                pt_rad = 2.1;
            } else {
                hit_col = QColor(0, 255, 155, 230);
            }
            painter.setBrush(hit_col);
            painter.drawEllipse(QPointF(hx, hy), pt_rad, pt_rad);
        }
    }

    // 4.5. Stationary Inbound & Outbound Motorized Roller Conveyors
    auto draw_conveyor = [&](double cx, double cy, const QColor &col, const QString &tag) {
        auto [tlx, tly] = worldToScreen(cx - 1.55, cy + 0.48);
        auto [brx, bry] = worldToScreen(cx + 1.55, cy - 0.48);
        painter.setPen(QPen(col, 2));
        painter.setBrush(QBrush(QColor(col.red(), col.green(), col.blue(), 65)));
        painter.drawRoundedRect(QRectF(tlx, tly, brx - tlx, bry - tly), 3, 3);
        painter.setPen(QPen(QColor(235, 240, 248)));
        painter.setFont(QFont("Segoe UI", 7, QFont::Bold));
        painter.drawText(static_cast<int>(tlx) + 4, static_cast<int>(tly) - 4, tag);
    };
    draw_conveyor(6.20, 6.50, QColor(220, 60, 70), "INBOUND CONVEYOR");
    draw_conveyor(-6.20, -6.50, QColor(16, 185, 129), "OUTBOUND CONVEYOR");

    // 4.6. Live AS/RS High-Bay Stacker Crane on Rail (y=4.55)
    if (has_crane_) {
        auto [r1x, r1y] = worldToScreen(0.5, 4.55);
        auto [r2x, r2y] = worldToScreen(7.6, 4.55);
        painter.setPen(QPen(QColor(245, 180, 15, 130), 2, Qt::DashLine));
        painter.drawLine(QPointF(r1x, r1y), QPointF(r2x, r2y));

        auto [cx, cy] = worldToScreen(crane_x_, crane_y_);
        painter.setPen(QPen(QColor(250, 204, 21), 2));
        painter.setBrush(QBrush(QColor(202, 138, 4, 210)));
        painter.drawRoundedRect(QRectF(cx - 10, cy - 7, 20, 14), 2, 2);
        painter.setPen(QPen(QColor(254, 240, 138)));
        painter.setFont(QFont("Segoe UI", 7, QFont::Bold));
        painter.drawText(static_cast<int>(cx) - 18, static_cast<int>(cy) - 10, QString("CRANE Z=%1m").arg(crane_z_, 0, 'f', 1));
    }

    // 4.7. Directed One-Way Traffic Highway Indicators (x=+0.85 Southbound Loaded | x=-2.20 Northbound Empty)
    {
        auto [s1x, s1y] = worldToScreen(0.85, 5.5);
        auto [s2x, s2y] = worldToScreen(0.85, -5.5);
        painter.setPen(QPen(QColor(251, 146, 60, 75), 2, Qt::DashLine));
        painter.drawLine(QPointF(s1x, s1y), QPointF(s2x, s2y));

        auto [n1x, n1y] = worldToScreen(-2.20, -5.5);
        auto [n2x, n2y] = worldToScreen(-2.20, 5.5);
        painter.setPen(QPen(QColor(56, 189, 248, 75), 2, Qt::DashLine));
        painter.drawLine(QPointF(n1x, n1y), QPointF(n2x, n2y));
    }

    // 4.8. Live AGV-2 (Cyan) & AGV-3 (Purple) Autonomous Fleet Shuttles
    auto draw_shuttle = [&](double sx, double sy, double syaw, const QColor &border, const QColor &fill, const QString &lbl) {
        auto [ax, ay] = worldToScreen(sx, sy);
        painter.save();
        painter.translate(ax, ay);
        painter.rotate(-syaw * 180.0 / M_PI);
        double sc = std::min(w, h) / (world_max_ - world_min_);
        double bl = 0.80 * sc;
        double bw = 0.60 * sc;
        painter.setPen(QPen(border, 2));
        painter.setBrush(QBrush(fill));
        painter.drawRoundedRect(QRectF(-bl / 2.0, -bw / 2.0, bl, bw), 4, 4);
        painter.setPen(QPen(QColor(255, 255, 255), 2));
        painter.drawLine(QPointF(-bl / 4.0, 0), QPointF(bl / 3.0, 0));
        painter.restore();
        painter.setPen(QPen(border));
        painter.setFont(QFont("Segoe UI", 7, QFont::Bold));
        painter.drawText(static_cast<int>(ax) + 10, static_cast<int>(ay) - 8, lbl);
    };
    if (has_agv2_) {
        draw_shuttle(agv2_x_, agv2_y_, agv2_yaw_, QColor(56, 189, 248), QColor(14, 116, 144, 225), "AGV-2");
    }
    if (has_agv3_) {
        draw_shuttle(agv3_x_, agv3_y_, agv3_yaw_, QColor(192, 132, 252), QColor(107, 33, 168, 225), "AGV-3");
    }

    // 5. Predefined Warehouse Stations
    for (size_t i = 0; i < NATIVE_STATIONS.size(); ++i) {
        const auto &st = NATIVE_STATIONS[i];
        auto [sx, sy] = worldToScreen(st.x, st.y);
        QColor st_col(st.color);

        painter.setPen(QPen(st_col, 1.5, Qt::DashLine));
        painter.setBrush(QBrush(QColor(st_col.red(), st_col.green(), st_col.blue(), 38)));
        painter.drawEllipse(QPointF(sx, sy), 12, 12);

        painter.setPen(Qt::NoPen);
        painter.setBrush(QBrush(st_col));
        painter.drawEllipse(QPointF(sx, sy), 4, 4);

        painter.setPen(QPen(QColor(220, 230, 245)));
        painter.setFont(QFont("Segoe UI", 8, QFont::Bold));
        painter.drawText(static_cast<int>(sx) + 12, static_cast<int>(sy) + 4, QString("[%1] %2").arg(i + 1).arg(st.name.split(":")[0]));
    }

    // 6. Historical Robot Trajectory Trail
    if (trajectory_history_.size() > 1) {
        QPen trail_pen(QColor(56, 189, 248, 130), 2);
        painter.setPen(trail_pen);
        for (size_t i = 0; i < trajectory_history_.size() - 1; ++i) {
            auto [ax, ay] = worldToScreen(trajectory_history_[i].first, trajectory_history_[i].second);
            auto [bx, by] = worldToScreen(trajectory_history_[i + 1].first, trajectory_history_[i + 1].second);
            painter.drawLine(QPointF(ax, ay), QPointF(bx, by));
        }
    }

    // 7. Planned Smac 2D Navigation Path
    if (planned_path_.size() > 1) {
        QPen path_pen(QColor(0, 195, 255, 235), 2.8);
        painter.setPen(path_pen);
        for (size_t i = 0; i < planned_path_.size() - 1; ++i) {
            auto [ax, ay] = worldToScreen(planned_path_[i].first, planned_path_[i].second);
            auto [bx, by] = worldToScreen(planned_path_[i + 1].first, planned_path_[i + 1].second);
            painter.drawLine(QPointF(ax, ay), QPointF(bx, by));
        }
    }

    // 8. Target Goal Marker Crosshair
    if (has_target_goal_) {
        auto [gx, gy] = worldToScreen(target_x_, target_y_);
        painter.setPen(QPen(QColor(255, 200, 0), 2));
        painter.setBrush(QBrush(QColor(255, 200, 0, 70)));
        painter.drawEllipse(QPointF(gx, gy), 10, 10);
        painter.drawLine(static_cast<int>(gx - 14), static_cast<int>(gy), static_cast<int>(gx + 14), static_cast<int>(gy));
        painter.drawLine(static_cast<int>(gx), static_cast<int>(gy - 14), static_cast<int>(gx), static_cast<int>(gy + 14));
    }

    // 9. AGV Robot Body (Chassis + Physical Forward LiDAR Turret + Heading Arrow)
    auto [rx, ry] = worldToScreen(robot_x_, robot_y_);
    painter.save();
    painter.translate(rx, ry);
    painter.rotate(-robot_yaw_ * 180.0 / M_PI);

    double scale = std::min(w, h) / (world_max_ - world_min_);
    double body_l = 0.80 * scale;
    double body_w = 0.60 * scale;
    double lidar_x_px = 0.28 * scale;

    painter.setPen(QPen(QColor(255, 195, 0), 2));
    painter.setBrush(QBrush(QColor(230, 165, 0, 235)));
    painter.drawRoundedRect(QRectF(-body_l / 2.0, -body_w / 2.0, body_l, body_w), 4, 4);

    if (cargo_loaded_) {
        painter.setPen(QPen(QColor(0, 255, 200), 2));
        painter.setBrush(QBrush(QColor(0, 180, 150, 220)));
        painter.drawRoundedRect(QRectF(-body_l * 0.40, -body_w * 0.40, body_l * 0.80, body_w * 0.80), 2, 2);
    }

    QPen arrow_pen(QColor(15, 20, 25), 2.5);
    painter.setPen(arrow_pen);
    painter.drawLine(QPointF(-body_l / 4.0, 0), QPointF(body_l / 3.0, 0));

    // Physical forward-mounted 2D LiDAR sensor turret (+0.28m)
    painter.setPen(QPen(QColor(0, 240, 255), 1.8));
    painter.setBrush(QBrush(QColor(10, 110, 220)));
    painter.drawEllipse(QPointF(lidar_x_px, 0), 4.0, 4.0);

    painter.restore();

    // 10. Canvas Border & Live LiDAR Telemetry Header
    painter.setPen(QPen(QColor(48, 65, 90), 2));
    painter.setBrush(Qt::NoBrush);
    painter.drawRect(1, 1, w - 2, h - 2);

    painter.setPen(QPen(QColor(165, 185, 210)));
    painter.setFont(QFont("Segoe UI", 8, QFont::Bold));
    painter.drawText(12, 20, "LIVE 360° /scan LIDAR + SLAM MAP (CLICK TO DISPATCH)");

    if (!lidar_rays_.empty()) {
        QString lidar_stat = QString("LiDAR: %1 rays | Min: %2 m")
            .arg(lidar_rays_.size())
            .arg(static_cast<double>(lidar_min_range_), 0, 'f', 2);
        QColor stat_col = (lidar_min_range_ < 1.0f) ? QColor(255, 80, 100)
                        : (lidar_min_range_ < 2.2f) ? QColor(255, 190, 40)
                        : QColor(52, 211, 153);
        painter.setPen(QPen(stat_col));
        painter.drawText(w - 195, 20, lidar_stat);
    }
}
