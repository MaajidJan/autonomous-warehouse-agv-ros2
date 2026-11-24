#include "agv_mission_control/warehouse_radar.hpp"
#include <QMouseEvent>
#include <QPen>
#include <QBrush>
#include <QFont>
#include <cmath>
#include <algorithm>

extern const std::vector<WarehouseStation> NATIVE_STATIONS = {
    {"Station 1: Inbound Receiving (Pick Pod #1)", 4.0, 6.5, 1.57, "#00d2ff"},
    {"Station 2: Transfer Cart Staging", 5.0, 0.0, 0.0, "#ffaa00"},
    {"Station 3: Packaging & Drop Zone (Place Pod)", -4.0, -6.5, -1.57, "#00ff88"},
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

    trajectory_history_.emplace_back(x, y);
    if (trajectory_history_.size() > 300) {
        trajectory_history_.erase(trajectory_history_.begin());
    }
    update();
}

void WarehouseRadarWidget::updateLidarScan(const std::vector<std::pair<double, double>> &points)
{
    lidar_points_ = points;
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
                col = qRgba(18, 24, 38, 255);
            } else if (val == 100) {
                // Walls & Storage Racks: High-contrast cyan/sky-blue
                col = qRgba(56, 189, 248, 255);
            } else if (val > 0) {
                // Inflation safety cost zone: Deep indigo/violet
                col = qRgba(99, 102, 241, 160);
            } else {
                // Unknown perimeter
                col = qRgba(10, 14, 22, 255);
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

    // Dark High-Contrast Canvas Background
    painter.fillRect(0, 0, w, h, QColor(15, 20, 28));

    // Render Real Occupancy Grid Map from Nav2 Map Server
    if (has_map_ && !map_pixmap_.isNull()) {
        auto [tlx, tly] = worldToScreen(map_origin_x_, map_origin_y_ + map_height_ * map_resolution_);
        auto [brx, bry] = worldToScreen(map_origin_x_ + map_width_ * map_resolution_, map_origin_y_);
        painter.drawPixmap(QRectF(tlx, tly, brx - tlx, bry - tly).toRect(), map_pixmap_);
    }

    // Draw Grid Lines (every 2m)
    QPen grid_pen(QColor(35, 45, 62), 1, Qt::DotLine);
    painter.setPen(grid_pen);
    for (int g = -10; g <= 10; g += 2) {
        auto [x1, y1] = worldToScreen(g, -10.0);
        auto [x2, y2] = worldToScreen(g, 10.0);
        painter.drawLine(static_cast<int>(x1), static_cast<int>(y1), static_cast<int>(x2), static_cast<int>(y2));

        auto [x3, y3] = worldToScreen(-10.0, g);
        auto [x4, y4] = worldToScreen(10.0, g);
        painter.drawLine(static_cast<int>(x3), static_cast<int>(y3), static_cast<int>(x4), static_cast<int>(y4));
    }

    // Outer Perimeter Walls (20m x 20m)
    QPen wall_pen(QColor(80, 105, 140), 4);
    painter.setPen(wall_pen);
    painter.setBrush(Qt::NoBrush);
    auto [p1x, p1y] = worldToScreen(-10.0, 10.0);
    auto [p2x, p2y] = worldToScreen(10.0, 10.0);
    auto [p3x, p3y] = worldToScreen(10.0, -10.0);
    auto [p4x, p4y] = worldToScreen(-10.0, -10.0);
    QPolygonF wall_poly;
    wall_poly << QPointF(p1x, p1y) << QPointF(p2x, p2y) << QPointF(p3x, p3y) << QPointF(p4x, p4y);
    painter.drawPolygon(wall_poly);

    // Storage Racks
    QPen rack_pen(QColor(40, 75, 130), 2);
    QBrush rack_brush(QColor(25, 45, 80, 220));
    painter.setPen(rack_pen);
    painter.setBrush(rack_brush);

    struct Rack { double x, y, w, h; };
    std::vector<Rack> racks = {
        {-5.0, 3.5, 6.0, 1.2},
        {3.0, 3.5, 6.0, 1.2},
        {-5.0, -3.5, 6.0, 1.2},
        {3.0, -3.5, 6.0, 1.2}
    };
    for (const auto &r : racks) {
        auto [tlx, tly] = worldToScreen(r.x - r.w / 2.0, r.y + r.h / 2.0);
        auto [brx, bry] = worldToScreen(r.x + r.w / 2.0, r.y - r.h / 2.0);
        painter.drawRect(QRectF(tlx, tly, brx - tlx, bry - tly));
    }

    // Structural Column
    auto [clx, cly] = worldToScreen(-1.25, 0.25);
    auto [crx, cry] = worldToScreen(-0.75, -0.25);
    painter.setBrush(QBrush(QColor(60, 75, 95)));
    painter.drawRect(QRectF(clx, cly, crx - clx, cry - cly));

    // Predefined Warehouse Stations
    for (size_t i = 0; i < NATIVE_STATIONS.size(); ++i) {
        const auto &st = NATIVE_STATIONS[i];
        auto [sx, sy] = worldToScreen(st.x, st.y);
        QColor st_col(st.color);

        painter.setPen(QPen(st_col, 2, Qt::DashLine));
        painter.setBrush(QBrush(QColor(st_col.red(), st_col.green(), st_col.blue(), 50)));
        painter.drawEllipse(QPointF(sx, sy), 14, 14);

        painter.setPen(Qt::NoPen);
        painter.setBrush(QBrush(st_col));
        painter.drawEllipse(QPointF(sx, sy), 5, 5);

        painter.setPen(QPen(QColor(220, 230, 245)));
        painter.setFont(QFont("Segoe UI", 8, QFont::Bold));
        painter.drawText(static_cast<int>(sx) + 12, static_cast<int>(sy) + 4, QString("[%1] %2").arg(i + 1).arg(st.name.split(":")[0]));
    }

    // Cargo Pods on Warehouse Floor (Amber Pod Icons)
    auto draw_pod_icon = [&](double px, double py, const QString &label) {
        auto [cx, cy] = worldToScreen(px, py);
        painter.setPen(QPen(QColor(245, 158, 11), 2));
        painter.setBrush(QBrush(QColor(180, 83, 9, 190)));
        painter.drawRoundedRect(QRectF(cx - 11, cy - 9, 22, 18), 3, 3);
        painter.setPen(QPen(QColor(254, 243, 199)));
        painter.setFont(QFont("Segoe UI", 7, QFont::Bold));
        painter.drawText(static_cast<int>(cx) - 7, static_cast<int>(cy) + 4, label);
    };
    if (!cargo_loaded_) {
        draw_pod_icon(4.0, 6.5, "P1");
    }
    draw_pod_icon(-4.0, -6.5, "P2");

    // Historical Robot Trajectory Trail
    if (trajectory_history_.size() > 1) {
        QPen trail_pen(QColor(0, 210, 255, 120), 2);
        painter.setPen(trail_pen);
        for (size_t i = 0; i < trajectory_history_.size() - 1; ++i) {
            auto [ax, ay] = worldToScreen(trajectory_history_[i].first, trajectory_history_[i].second);
            auto [bx, by] = worldToScreen(trajectory_history_[i + 1].first, trajectory_history_[i + 1].second);
            painter.drawLine(static_cast<int>(ax), static_cast<int>(ay), static_cast<int>(bx), static_cast<int>(by));
        }
    }

    // Planned Smac 2D Navigation Path
    if (planned_path_.size() > 1) {
        QPen path_pen(QColor(255, 50, 120, 230), 3);
        painter.setPen(path_pen);
        for (size_t i = 0; i < planned_path_.size() - 1; ++i) {
            auto [ax, ay] = worldToScreen(planned_path_[i].first, planned_path_[i].second);
            auto [bx, by] = worldToScreen(planned_path_[i + 1].first, planned_path_[i + 1].second);
            painter.drawLine(static_cast<int>(ax), static_cast<int>(ay), static_cast<int>(bx), static_cast<int>(by));
        }
    }

    // Live 2D LiDAR Points (Glowing Neon Green)
    if (!lidar_points_.empty()) {
        QPen lidar_pen(QColor(0, 255, 128, 210), 2);
        painter.setPen(lidar_pen);
        for (const auto &pt : lidar_points_) {
            auto [lx, ly] = worldToScreen(pt.first, pt.second);
            painter.drawPoint(static_cast<int>(lx), static_cast<int>(ly));
        }
    }

    // Target Goal Marker Crosshair
    if (has_target_goal_) {
        auto [gx, gy] = worldToScreen(target_x_, target_y_);
        painter.setPen(QPen(QColor(255, 200, 0), 2));
        painter.setBrush(QBrush(QColor(255, 200, 0, 80)));
        painter.drawEllipse(QPointF(gx, gy), 10, 10);
        painter.drawLine(static_cast<int>(gx - 14), static_cast<int>(gy), static_cast<int>(gx + 14), static_cast<int>(gy));
        painter.drawLine(static_cast<int>(gx), static_cast<int>(gy - 14), static_cast<int>(gx), static_cast<int>(gy + 14));
    }

    // AGV Robot Body (Chassis + Laser Hub + Heading Arrow)
    auto [rx, ry] = worldToScreen(robot_x_, robot_y_);
    painter.save();
    painter.translate(rx, ry);
    painter.rotate(-robot_yaw_ * 180.0 / M_PI);

    double scale = std::min(w, h) / (world_max_ - world_min_);
    double body_l = 0.8 * scale;
    double body_w = 0.6 * scale;

    painter.setPen(QPen(QColor(255, 190, 0), 2));
    painter.setBrush(QBrush(QColor(230, 160, 0, 230)));
    painter.drawRoundedRect(QRectF(-body_l / 2.0, -body_w / 2.0, body_l, body_w), 4, 4);

    if (cargo_loaded_) {
        // Draw physical cargo pod carried on top deck
        painter.setPen(QPen(QColor(0, 255, 200), 2));
        painter.setBrush(QBrush(QColor(0, 180, 150, 220)));
        painter.drawRoundedRect(QRectF(-body_l * 0.35, -body_w * 0.35, body_l * 0.70, body_w * 0.70), 2, 2);
    }

    QPen arrow_pen(QColor(15, 20, 25), 3);
    painter.setPen(arrow_pen);
    painter.drawLine(static_cast<int>(-body_l / 4.0), 0, static_cast<int>(body_l / 2.2), 0);
    painter.drawLine(static_cast<int>(body_l / 2.2), 0, static_cast<int>(body_l / 4.0), static_cast<int>(-body_w / 4.0));
    painter.drawLine(static_cast<int>(body_l / 2.2), 0, static_cast<int>(body_l / 4.0), static_cast<int>(body_w / 4.0));

    painter.setPen(QPen(QColor(0, 210, 255), 2));
    painter.setBrush(QBrush(QColor(0, 120, 200)));
    painter.drawEllipse(QPointF(0, 0), 4, 4);

    painter.restore();

    // Canvas Border
    painter.setPen(QPen(QColor(50, 70, 95), 2));
    painter.setBrush(Qt::NoBrush);
    painter.drawRect(1, 1, w - 2, h - 2);

    painter.setPen(QPen(QColor(140, 160, 190)));
    painter.setFont(QFont("Segoe UI", 9));
    painter.drawText(12, 22, "NATIVE C++ RADAR - CLICK TO DISPATCH AGV DIRECTLY");
}
