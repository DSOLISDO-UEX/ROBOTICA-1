#ifndef SPECIFICWORKER_H
#define SPECIFICWORKER_H

#include <genericworker.h>
#include <abstract_graphic_viewer/abstract_graphic_viewer.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <optional>
#include <tuple>
#include <vector>

#include "controller.h"
#include "corner_detector.h"
#include "localization_types.h"
#include "localizer.h"
#include "personTracker.h"
#include "room_layout.h"

class SpecificWorker : public GenericWorker
{
    Q_OBJECT
public:
    SpecificWorker(const ConfigLoader &config_loader, TuplePrx tprx, bool startup_check);
    ~SpecificWorker() override;

public slots:
    void initialize();
    void compute();
    void emergency();
    void restore();
    int startup_check();

    void OnTrackerToggled(bool checked);
    void NewRoomTargetSlot(QPointF world_pt);

private:
    static constexpr int LOST_FRAMES = 10;

    bool startup_check_flag_ = false;
    bool person_tracker_enabled_ = true;

    AbstractGraphicViewer *viewer_ = nullptr;
    AbstractGraphicViewer *room_viewer_ = nullptr;
    QGraphicsItem *room_robot_item_ = nullptr;
    QGraphicsEllipseItem *room_target_item_ = nullptr;

    RoomLayout room_layout_;
    CornerDetector corner_detector_;
    Localizer localizer_;
    PersonTracker tracker_;
    Controller controller_;

    Pose2D estimated_pose_{0.f, 0.f, 0.f};
    bool is_localized_ = false;
    int lost_frames_ = 0;

    std::optional<Eigen::Vector2f> world_target_;

    double time_last_cycle_ = -1.0;
    float last_adv_cmd_ = 0.0f;
    float last_rot_cmd_ = 0.0f;

    void InitRoomStaticScene();
    void StopRobot();
    Eigen::Vector2f WorldToRobot(const Eigen::Vector2f &world_pt, const Pose2D &pose) const;

    RoboCompLidar3D::TPoints FilterCone(const RoboCompLidar3D::TPoints &points, float min_angle,
                                        float max_angle, float min_distance);

    std::optional<std::tuple<std::vector<QPointF>, float>>
    ProjectLidarToCamera(const RoboCompLidar3D::TPoints &points,
                         const Eigen::Isometry3d &cam_transform,
                         double person_angle,
                         const RoboCompCamera360RGB::TImage &image,
                         const QRect &roi,
                         double azimuth_sign,
                         double azimuth_offset);

    void DrawImage(const RoboCompCamera360RGB::TImage &raw, const QRect &roi,
                   const std::vector<QPointF> &projected_points, QLabel *target_label);
    void DrawPersonInLidar(float person_angle, float distance, QGraphicsScene *scene);
    void DrawLidar(const RoboCompLidar3D::TPoints &points, QGraphicsScene *scene);
    void DrawDwaArcs(const Controller::Output &output, QGraphicsScene *scene);
    void DrawRoomLocalization(const std::vector<LineSegment> &segments,
                              const std::vector<Corner> &detected_corners,
                              const TrackResult &track_res);
};

#endif // SPECIFICWORKER_H