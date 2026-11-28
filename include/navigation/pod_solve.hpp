#ifndef POD_SOLVE_H
#define POD_SOLVE_H

#include <cmath>

/**
 * @brief Geometry of one tracking pod: an omni wheel that only measures travel along
 *        the direction it rolls.
 *
 * Robot frame: x forward, y left, angles CCW+ from forward.
 */
struct PodGeometry
{
    /// Rolling direction, radians CCW from forward. The pod's reading rises when the
    /// robot moves this way (a negative port flips a sensor that counts the other way).
    double angleRad;
    /// Inches the pod reads per radian of CCW spin about the tracking centre: the signed
    /// distance from the centre to the wheel's rolling line. 0 when that line passes
    /// through the centre, as on the 2026-11-28 robot. Measure it from a pure spin:
    /// pod travel / radians turned.
    double spinInPerRad;
};

/// Tracking-centre displacement over one tick, robot frame, inches; ok = false when the
/// two pods are parallel and cannot separate forward from sideways.
struct PodDisplacement
{
    double forward;
    double sideways;
    bool ok;
};

/**
 * @brief Forward and sideways motion of the tracking centre from two pods.
 *
 * Each pod reads d = cos(a) * forward + sin(a) * sideways + k * dTheta (k = spinInPerRad).
 * Take the spin part off with the IMU's dTheta and solve the 2x2 for the rest. This is
 * the straight-line (tick-sized) motion; Odometry applies the arc correction on top.
 *
 * Kept free of PROS so it can be host-tested (tests/cpp/test_pod_solve.cpp).
 */
inline PodDisplacement solvePods(double dA, double dB, double dTheta,
                                 const PodGeometry &a, const PodGeometry &b)
{
    const double ax = std::cos(a.angleRad), ay = std::sin(a.angleRad);
    const double bx = std::cos(b.angleRad), by = std::sin(b.angleRad);
    const double det = ax * by - ay * bx;
    if (std::abs(det) < 1e-6)
    {
        return {0.0, 0.0, false};
    }
    const double ra = dA - a.spinInPerRad * dTheta;
    const double rb = dB - b.spinInPerRad * dTheta;
    return {(ra * by - ay * rb) / det, (ax * rb - ra * bx) / det, true};
}

/**
 * @brief Forward motion from one pod, assuming no sideslip (the other pod is unusable).
 * ok = false when the pod rolls (nearly) sideways and cannot see forward motion.
 */
inline PodDisplacement solveOnePod(double d, double dTheta, const PodGeometry &g)
{
    const double c = std::cos(g.angleRad);
    if (std::abs(c) < 0.2)
    {
        return {0.0, 0.0, false};
    }
    return {(d - g.spinInPerRad * dTheta) / c, 0.0, true};
}

#endif // POD_SOLVE_H
