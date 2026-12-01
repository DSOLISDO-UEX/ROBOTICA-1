#ifndef LOCALIZER_H
#define LOCALIZER_H

#include "localization_types.h"
#include "room_layout.h"
#include <optional>
#include <utility>
#include <vector>

// Corner-based localization against a known room. Stage 1 (track): known correspondences. The corners detected in the
// robot frame are paired once with the nominal room corners at a predicted pose, then the pose is fitted in closed form. Stage 2 (globalize): no prior pose.
//
// Frame conventions: the world frame is in mm and rad, theta = angle from the world x axis to the robot's x (right) axis, so the robot's forward direction is (-sin theta, cos theta). The robot frame is
// x right, y forward, in mm. Pose2D {x, y, theta} is the robot in the world, so a detected point maps to the world as
// p_world = R(theta) * p_robot + t, with t = (x, y). Detected corners come in the robot frame, nominal corners in the world.
class Localizer
{
public:
    Localizer(int period);

    explicit Localizer(const RoomLayout &room);

    // Refines `predicted` with the detected corners (robot frame): one association at `predicted`, one closed-form fit; rms is
    // measured on those pairs at the new pose. With no match the prediction is returned unchanged.
    TrackResult track(const std::vector<Corner> &detected_robot, const Pose2D &predicted);
    // Pose from scratch, without a prior: best corner-pair hypothesis refined with track(). nullopt with < 2 corners or no
    // hypothesis that explains at least MIN_SCORE of them.
    std::optional<Pose2D> globalize(const std::vector<Corner> &detected_robot);

    static constexpr float GATE = 800.f;                // mm, max detected-nominal distance to pair; must exceed r*dtheta for far corners (0.1 rad at 8 m ~ 800 mm)
    static constexpr int MIN_SCORE = 2;                 // minimum detected corners, and minimum matches, for a global fix

private:
    using Match = std::pair<int, int>;                  // (index in detected, index in room corners)
    struct Hypothesis { Pose2D pose; int score = 0; float rms = 0; };

    // One candidate pose per (detected, nominal) corner pair of the same type: bisectors fix theta, positions fix t.
    std::vector<Hypothesis> make_hypotheses(const std::vector<Corner> &detected_robot) const;
    // Fills score (detected corners landing within GATE of a same-type nominal corner) and rms of the hypothesis.
    void score_hypothesis(const std::vector<Corner> &detected_robot, Hypothesis &h) const;
    // True when a is a better hypothesis than b: higher score, then lower rms.
    static bool better(const Hypothesis &a, const Hypothesis &b);

    // Detected corner positions in the world frame for the pose: p_world = R(theta) * p_robot + t.
    std::vector<Eigen::Vector2f> to_world(const std::vector<Corner> &detected_robot, const Pose2D &pose) const;
    // Greedy nearest-neighbour pairing: same convexity, distance < GATE, each nominal corner used at most once.
    std::vector<Match> associate(const std::vector<Corner> &detected_robot, const std::vector<Eigen::Vector2f> &world) const;
    // Pose that best superimposes the matched world points on their nominal corners (>= 2 matches).
    Pose2D fit_rigid(const std::vector<Match> &matches, const std::vector<Eigen::Vector2f> &world, const Pose2D &pose) const;
    // Pose shifted by the residual n - d (nominal minus detected), theta untouched (1 match).
    Pose2D fit_translation(const std::vector<Match> &matches, const std::vector<Eigen::Vector2f> &world, const Pose2D &pose) const;
    // Root mean square distance (mm) between matched world points and their nominal corners.
    float rms(const std::vector<Match> &matches, const std::vector<Eigen::Vector2f> &world) const;
    static float wrap_angle(float a);                   // to (-pi, pi]

    const RoomLayout &room_;
    int m_period;                                           // ms, for the periodic track() calls
};

#endif // LOCALIZER_H
