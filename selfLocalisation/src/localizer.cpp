#include "localizer.h"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

Localizer::Localizer(const RoomLayout &room) : room_(room), m_period(0) {}

std::vector<Eigen::Vector2f> Localizer::to_world(const std::vector<Corner> &detected_robot, const Pose2D &pose) const
{
    // TODO (1): p_world = R(theta) * p_robot + t for every detected corner, in the same order (Eigen::Rotation2Df).
    std::vector<Eigen::Vector2f> world;
    world.reserve(detected_robot.size());
    const Eigen::Rotation2Df R(pose.theta);
    const Eigen::Vector2f t(pose.x, pose.y);

    for (const auto &det : detected_robot)
    {
        world.push_back(R * det.p + t);
    }
    return world;
}

std::vector<Localizer::Match> Localizer::associate(const std::vector<Corner> &detected_robot,
                                                   const std::vector<Eigen::Vector2f> &world) const
{
    // TODO (2): list every (detected, nominal) pair with equal convexity and distance < GATE. Sort by distance and take
    //           pairs greedily, closest first, using each detected and each nominal corner at most once.
    struct Candidate
    {
        float dist;
        int det_idx;
        int room_idx;
    };

    const auto &room_corners = room_.corners();
    std::vector<Candidate> candidates;

    for (int i = 0; i < static_cast<int>(detected_robot.size()); ++i)
    {
        for (int j = 0; j < static_cast<int>(room_corners.size()); ++j)
        {
            if (detected_robot[i].convex != room_corners[j].convex)
                continue;

            const float dist = (world[i] - room_corners[j].p).norm();
            if (dist < GATE)
            {
                candidates.push_back({dist, i, j});
            }
        }
    }

    std::sort(candidates.begin(), candidates.end(),
              [](const Candidate &a, const Candidate &b)
              { return a.dist < b.dist; });

    std::vector<bool> det_used(detected_robot.size(), false);
    std::vector<bool> room_used(room_corners.size(), false);
    std::vector<Match> matches;

    for (const auto &c : candidates)
    {
        if (!det_used[c.det_idx] && !room_used[c.room_idx])
        {
            det_used[c.det_idx] = true;
            room_used[c.room_idx] = true;
            matches.emplace_back(c.det_idx, c.room_idx);
        }
    }

    return matches;
}

Pose2D Localizer::fit_rigid(const std::vector<Match> &matches, const std::vector<Eigen::Vector2f> &world,
                            const Pose2D &pose) const
{
    // TODO (3): the rigid motion that best superimposes the matched world points d_i on their nominal corners n_i.
    //           Centroids cd, cn; dtheta = atan2( sum cross(d_i - cd, n_i - cn), sum dot(d_i - cd, n_i - cn) ).
    //           The correction maps a world point q to R(dtheta) (q - cd) + cn: apply it to the robot position, and
    //           add dtheta to the heading (wrap it with wrap_angle).
    const auto &room_corners = room_.corners();
    Eigen::Vector2f cd = Eigen::Vector2f::Zero();
    Eigen::Vector2f cn = Eigen::Vector2f::Zero();

    for (const auto &m : matches)
    {
        cd += world[m.first];
        cn += room_corners[m.second].p;
    }
    const float inv_n = 1.f / static_cast<float>(matches.size());
    cd *= inv_n;
    cn *= inv_n;

    float num = 0.f; // sum of 2D cross products: (d_i - cd) x (n_i - cn)
    float den = 0.f; // sum of dot products:      (d_i - cd) . (n_i - cn)

    for (const auto &m : matches)
    {
        const Eigen::Vector2f dp = world[m.first] - cd;
        const Eigen::Vector2f np = room_corners[m.second].p - cn;
        num += dp.x() * np.y() - dp.y() * np.x();
        den += dp.dot(np);
    }

    const float dtheta = std::atan2(num, den);
    const Eigen::Rotation2Df R_dtheta(dtheta);
    const Eigen::Vector2f t0(pose.x, pose.y);
    const Eigen::Vector2f t_new = R_dtheta * (t0 - cd) + cn;

    Pose2D out;
    out.x = t_new.x();
    out.y = t_new.y();
    out.theta = wrap_angle(pose.theta + dtheta);
    return out;
}

Pose2D Localizer::fit_translation(const std::vector<Match> &matches, const std::vector<Eigen::Vector2f> &world,
                                  const Pose2D &pose) const
{
    // TODO (4): with one match the rotation is unobservable. Shift the robot by n - d (nominal minus detected world
    //           point) and keep theta.
    const auto &room_corners = room_.corners();
    const Match &m = matches.front();
    const Eigen::Vector2f shift = room_corners[m.second].p - world[m.first];

    Pose2D out = pose;
    out.x += shift.x();
    out.y += shift.y();
    return out;
}

float Localizer::rms(const std::vector<Match> &matches, const std::vector<Eigen::Vector2f> &world) const
{
    // TODO (5): root mean square of |d_i - n_i| over the matches (mm).
    if (matches.empty())
        return 0.f;

    const auto &room_corners = room_.corners();
    float sq_sum = 0.f;
    for (const auto &m : matches)
    {
        sq_sum += (world[m.first] - room_corners[m.second].p).squaredNorm();
    }
    return std::sqrt(sq_sum / static_cast<float>(matches.size()));
}

// Stage 1: known correspondences. Pair the detected corners with the room corners once, at the predicted pose, and fit.
TrackResult Localizer::track(const std::vector<Corner> &detected_robot, const Pose2D &predicted)
{
    TrackResult result;
    result.pose = predicted;

    // TODO (5): to_world with the predicted pose, then associate once. No match: return the prediction unchanged.
    //           Fit with fit_translation (1 match) or fit_rigid (>= 2) and set result.pose and result.matched.
    //           result.rms: project the detected corners again with the new pose and call rms on the SAME matches
    //           (do not associate again).
    const std::vector<Eigen::Vector2f> world_pred = to_world(detected_robot, predicted);
    const std::vector<Match> matches = associate(detected_robot, world_pred);

    if (matches.empty())
    {
        return result;
    }

    if (matches.size() == 1)
    {
        result.pose = fit_translation(matches, world_pred, predicted);
    }
    else
    {
        result.pose = fit_rigid(matches, world_pred, predicted);
    }

    result.matched = static_cast<int>(matches.size());
    const std::vector<Eigen::Vector2f> world_fitted = to_world(detected_robot, result.pose);
    result.rms = rms(matches, world_fitted);

    return result;
}

std::vector<Localizer::Hypothesis> Localizer::make_hypotheses(const std::vector<Corner> &detected_robot) const
{
    // TODO (6): one hypothesis for every pair (detected corner i, nominal corner j) of the same convexity.
    //           If they are the same physical corner, the bisectors fix the heading: bisector_j = R(theta) * bisector_i.
    //           Then the positions fix the translation: p_j = R(theta) * p_i + t.
    const auto &room_corners = room_.corners();
    std::vector<Hypothesis> hyps;

    for (const auto &det : detected_robot)
    {
        const float angle_det = std::atan2(det.bisector.y(), det.bisector.x());
        for (const auto &nom : room_corners)
        {
            if (det.convex != nom.convex)
                continue;

            const float angle_nom = std::atan2(nom.bisector.y(), nom.bisector.x());
            const float theta = wrap_angle(angle_nom - angle_det);
            const Eigen::Vector2f t = nom.p - (Eigen::Rotation2Df(theta) * det.p);

            Hypothesis h;
            h.pose = Pose2D{t.x(), t.y(), theta};
            hyps.push_back(h);
        }
    }

    return hyps;
}

void Localizer::score_hypothesis(const std::vector<Corner> &detected_robot, Hypothesis &h) const
{
    // TODO (7): project the detected corners with h.pose, associate them, and set h.score (number of matches) and h.rms
    //           (0 when there are no matches).
    const std::vector<Eigen::Vector2f> world = to_world(detected_robot, h.pose);
    const std::vector<Match> matches = associate(detected_robot, world);

    h.score = static_cast<int>(matches.size());
    h.rms = rms(matches, world);
}

bool Localizer::better(const Hypothesis &a, const Hypothesis &b)
{
    // TODO (7): a is better than b with a higher score; on equal scores, with a lower rms.
    return a.score > b.score || (a.score == b.score && a.rms < b.rms);
}

// Stage 2: pose without a prior.
std::optional<Pose2D> Localizer::globalize(const std::vector<Corner> &detected_robot)
{
    // TODO (8): with fewer than MIN_SCORE corners return nullopt. Otherwise: make_hypotheses, score each one,
    //           keep the best according to better(); if its score < MIN_SCORE return nullopt; else refine its pose
    //           with track() and return the refined pose.
    if (static_cast<int>(detected_robot.size()) < MIN_SCORE)
    {
        return std::nullopt;
    }

    std::vector<Hypothesis> hyps = make_hypotheses(detected_robot);
    if (hyps.empty())
    {
        return std::nullopt;
    }

    size_t best_idx = 0;
    score_hypothesis(detected_robot, hyps[0]);

    for (size_t i = 1; i < hyps.size(); ++i)
    {
        score_hypothesis(detected_robot, hyps[i]);
        if (better(hyps[i], hyps[best_idx]))
        {
            best_idx = i;
        }
    }

    if (hyps[best_idx].score < MIN_SCORE)
    {
        return std::nullopt;
    }

    return track(detected_robot, hyps[best_idx].pose).pose;
}

// Given utility, already implemented: wraps an angle to (-pi, pi].
float Localizer::wrap_angle(float a)
{
    const float two_pi = 2.f * static_cast<float>(M_PI);
    a = std::fmod(a, two_pi);
    if (a > static_cast<float>(M_PI))
        a -= two_pi;
    if (a <= -static_cast<float>(M_PI))
        a += two_pi;
    return a;
}