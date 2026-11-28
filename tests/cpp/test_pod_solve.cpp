// Unit test for solvePods() / solveOnePod(), the two-pod (45 degree) odometry solve that
// Odometry::update applies every tick.
//
// pod_solve.hpp is header-only and PROS-free. Run from the repo root:
//
//   g++ -std=gnu++20 -Iinclude tests/cpp/test_pod_solve.cpp -o /tmp/test_pod_solve && /tmp/test_pod_solve
//
// Each case builds what each pod would read for a known rigid-body motion of the tracking
// centre (dot product of the pod's rolling direction with its contact point's motion) and
// checks that the solve recovers the centre's motion.
#include "navigation/pod_solve.hpp"
#include <cstdio>
#include <cmath>

static int failures = 0;

static void check(bool ok, const char *what)
{
    std::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok)
        failures++;
}

static bool close(double a, double b, double tol = 1e-9) { return std::abs(a - b) < tol; }

static constexpr double DEG = M_PI / 180.0;

/// Pod at contact point (px, py) rolling at angle a: its reading for a small motion
/// (fx, sy) of the centre plus a turn dTheta. A point's velocity is v + w x r.
static double podReading(double fx, double sy, double dTheta, double a, double px, double py)
{
    const double mx = fx - dTheta * py;
    const double my = sy + dTheta * px;
    return std::cos(a) * mx + std::sin(a) * my;
}

/// spinInPerRad for a pod at (px, py) rolling at a: what it reads per radian of spin
static double spinOffset(double a, double px, double py)
{
    return podReading(0.0, 0.0, 1.0, a, px, py);
}

int main()
{
    // The 2026-11-28 robot: pods at the back corners, each rolling along the diagonal
    // through the centre (so a spin does not turn them), as in config.hpp
    const double aL = -45 * DEG, aR = 45 * DEG;
    const double pLx = -5.0, pLy = 5.0, pRx = -5.0, pRy = -5.0;
    const PodGeometry left{aL, spinOffset(aL, pLx, pLy)};
    const PodGeometry right{aR, spinOffset(aR, pRx, pRy)};

    std::printf("geometry\n");
    check(close(left.spinInPerRad, 0.0) && close(right.spinInPerRad, 0.0),
          "pods rolling through the centre have zero spin offset");

    std::printf("pure motions\n");
    {
        const auto d = solvePods(podReading(1, 0, 0, aL, pLx, pLy), podReading(1, 0, 0, aR, pRx, pRy), 0, left, right);
        check(d.ok && close(d.forward, 1.0) && close(d.sideways, 0.0), "1 in forward");
        check(podReading(1, 0, 0, aL, pLx, pLy) > 0 && podReading(1, 0, 0, aR, pRx, pRy) > 0,
              "forward raises both pods (the port-sign rule in main.cpp)");
    }
    {
        const double rl = podReading(0, 1, 0, aL, pLx, pLy), rr = podReading(0, 1, 0, aR, pRx, pRy);
        const auto d = solvePods(rl, rr, 0, left, right);
        check(d.ok && close(d.forward, 0.0) && close(d.sideways, 1.0), "1 in left");
        check(rl < 0 && rr > 0, "moving left raises the right pod and lowers the left (config.hpp step 2)");
    }
    {
        const double t = 0.3;
        const auto d = solvePods(podReading(0, 0, t, aL, pLx, pLy), podReading(0, 0, t, aR, pRx, pRy), t, left, right);
        check(d.ok && close(d.forward, 0.0) && close(d.sideways, 0.0), "pure spin: no translation");
    }

    std::printf("offset pods\n");
    {
        // Pods mounted 0.5 in off the diagonal: a spin turns them, and the offset removes it
        const double ox = -5.3, oy = 4.7;
        const PodGeometry l2{aL, spinOffset(aL, ox, oy)};
        const PodGeometry r2{aR, spinOffset(aR, ox, -oy)};
        check(!close(l2.spinInPerRad, 0.0), "off-diagonal pod reads during a spin");
        const double f = 0.8, s = -0.3, t = 0.05;
        const auto d = solvePods(podReading(f, s, t, aL, ox, oy), podReading(f, s, t, aR, ox, -oy), t, l2, r2);
        check(d.ok && close(d.forward, f) && close(d.sideways, s), "combined motion recovered with offsets");
    }

    std::printf("degenerate and fallback\n");
    {
        const auto d = solvePods(1, 1, 0, left, PodGeometry{aL, 0}); // two pods rolling the same way
        check(!d.ok, "parallel pods refuse to solve");
    }
    {
        const auto d = solveOnePod(podReading(2, 0, 0, aL, pLx, pLy), 0, left);
        check(d.ok && close(d.forward, 2.0) && close(d.sideways, 0.0), "one pod, no sideslip: forward recovered");
        check(!solveOnePod(1, 0, PodGeometry{90 * DEG, 0}).ok, "a sideways-rolling pod cannot give forward");
    }

    std::printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED", failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
