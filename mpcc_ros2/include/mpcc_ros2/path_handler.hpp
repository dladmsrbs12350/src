#pragma once
#include <Eigen/Dense>
#include <vector>
#include "mpcc_ros2/types.hpp"

namespace mpcc {

// Cubic spline path parameterized by arc length theta in [0, total_length].
// C2-continuous: position, tangent, and curvature are all continuous.
class PathHandler {
public:
    PathHandler() = default;

    // Build spline from ordered waypoints.
    // Minimum 3 points required.
    void buildFromWaypoints(const std::vector<Eigen::Vector2d>& pts);

    bool isReady() const { return !segments_.empty(); }
    double totalLength() const { return total_length_; }

    // --- Query at arc-length theta ---
    Eigen::Vector2d position(double theta) const;
    Eigen::Vector2d tangent(double theta) const;   // unit tangent vector
    Eigen::Vector2d normal(double theta) const;    // unit left-normal vector
    double          heading(double theta) const;   // atan2(tangent)
    double          curvature(double theta) const;

    PathReference   reference(double theta) const;

    // Project vehicle position to nearest arc-length parameter.
    // theta_hint: previous theta estimate (warm start).
    double project(const Eigen::Vector2d& pos, double theta_hint) const;

    // Contouring and lag errors at given state.
    void computeErrors(const VehicleState& state,
                       double& e_c, double& e_l) const;

private:
    struct Segment {
        // P(t) = a + b*t + c*t^2 + d*t^3, t in [0,1]
        Eigen::Vector2d a, b, c, d;
        double s_start;  // arc length at start of this segment
        double ds;       // arc length of this segment
    };

    std::vector<Segment> segments_;
    double total_length_ = 0.0;

    // Map global arc-length theta to (segment index, local t in [0,1])
    std::pair<int, double> locate(double theta) const;

    // Build natural cubic spline from chord-length parameterized waypoints
    void buildSpline(const std::vector<Eigen::Vector2d>& pts,
                     const std::vector<double>& chord);
};

}  // namespace mpcc
