#pragma once

#include <QWidget>
#include <QPainter>
#include <QPointF>
#include <QPixmap>
#include <QImage>
#include <vector>
#include <utility>
#include <nav_msgs/msg/occupancy_grid.hpp>

struct WarehouseStation {
    QString name;
    double x;
    double y;
    double yaw;
    QString color;
};

struct LidarRaySample {
    double wx;
    double wy;
    float range;
    bool hit;
};

extern const std::vector<WarehouseStation> NATIVE_STATIONS;

class WarehouseRadarWidget : public QWidget {
    Q_OBJECT

public:
    explicit WarehouseRadarWidget(QWidget *parent = nullptr);

    void updateRobotPose(double x, double y, double yaw);
    void updateAgv2Pose(double x, double y, double yaw);
    void updateAgv3Pose(double x, double y, double yaw);
    void updateCranePose(double x, double y, double z);
    void updateTrafficZones(const QString &zones);
    void updateLidarScan(double origin_x, double origin_y, float min_range, const std::vector<LidarRaySample> &rays);
    void updatePath(const std::vector<std::pair<double, double>> &path);
    void updateOccupancyGrid(const nav_msgs::msg::OccupancyGrid::SharedPtr &grid);
    void setTargetGoal(double x, double y, double yaw);
    void clearTargetGoal();
    void setCargoLoaded(bool loaded);

signals:
    void goalRequested(double x, double y, double yaw);

protected:
    void paintEvent(QPaintEvent *event) override;
    void mousePressEvent(QMouseEvent *event) override;

private:
    std::pair<double, double> worldToScreen(double wx, double wy) const;
    std::pair<double, double> screenToWorld(double sx, double sy) const;

    const double world_min_{-12.0};
    const double world_max_{12.0};

    double robot_x_{0.0};
    double robot_y_{0.0};
    double robot_yaw_{0.0};
    double agv2_x_{-2.2};
    double agv2_y_{-1.4};
    double agv2_yaw_{0.0};
    bool has_agv2_{false};
    double agv3_x_{-2.2};
    double agv3_y_{1.4};
    double agv3_yaw_{0.0};
    bool has_agv3_{false};
    double crane_x_{7.25};
    double crane_y_{4.85};
    double crane_z_{1.20};
    bool has_crane_{false};
    QString traffic_zones_{"INBOUND:FREE | OUTBOUND:FREE"};
    double laser_origin_x_{0.28};
    double laser_origin_y_{0.0};
    float lidar_min_range_{30.0f};
    bool cargo_loaded_{false};

    std::vector<std::pair<double, double>> trajectory_history_;
    std::vector<LidarRaySample> lidar_rays_;
    std::vector<std::pair<double, double>> planned_path_;

    bool has_map_{false};
    QPixmap map_pixmap_;
    double map_origin_x_{-12.0};
    double map_origin_y_{-12.0};
    double map_resolution_{0.05};
    uint32_t map_width_{480};
    uint32_t map_height_{480};

    bool has_target_goal_{false};
    double target_x_{0.0};
    double target_y_{0.0};
    double target_yaw_{0.0};
};
