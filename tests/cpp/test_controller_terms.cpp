// Unit test for DrivetrainController::lastTerms(), the split behind each command that
// Robot::processTrajectory logs as the DRIVECTL line.
//
// drivetrain_controller.cpp's only PROS dependency is pros::millis(), stubbed below, so
// this links standalone on the host. Run from the repo root:
//
//   g++ -std=gnu++20 -Iinclude tests/cpp/test_controller_terms.cpp \
//       src/controllers/drivetrain_controller.cpp -o /tmp/test_terms && /tmp/test_terms
//
// The log analysis (tests/log_analysis/checks.py, drivectl_terms_add_up and
// drivectl_demand_matches_voltages) relies on two identities, so they are pinned here
// where they can be checked exactly, without the log's rounding:
//   demandLeft  = ffLeft  + fbLeft  - angularFF
//   demandRight = ffRight + fbRight + angularFF
// and the returned voltages are that demand after desaturation (turn kept first, then
// forward speed clamped into the headroom) and truncation to int.
#include "controllers/drivetrain_controller.hpp"
#include <algorithm>
#include <cstdio>
#include <cmath>

// PROS stub: 10 ms per call, so dt is one control tick and the I term is live.
// pros::millis() is the C API re-exported into the namespace, so it has C linkage.
static uint32_t fake_ms = 1000;
extern "C" uint32_t millis(void) { return fake_ms += 10; }

static int failures = 0;

static void check(bool ok, const char* what) {
    std::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) failures++;
}

static DrivetrainController configured() {
    return DrivetrainController(Config::KS, Config::KV, Config::KA,
                                Config::KP, Config::KI, Config::KD,
                                Config::KS_ANGULAR, Config::KV_ANGULAR, Config::KA_DECEL);
}

/// The firmware's desaturation, restated: what checks.py recomputes from the log.
static void desaturate(double left, double right, int& outLeft, int& outRight) {
    double common = 0.5 * (left + right);
    double differential = 0.5 * (right - left);
    differential = std::clamp(differential, -127.0, 127.0);
    const double headroom = 127.0 - std::abs(differential);
    common = std::clamp(common, -headroom, headroom);
    outLeft = static_cast<int>(common - differential);
    outRight = static_cast<int>(common + differential);
}

static bool termsAddUp(const DrivetrainController::Terms& t) {
    return t.demandLeft == t.ffLeft + t.fbLeft - t.angularFF &&
           t.demandRight == t.ffRight + t.fbRight + t.angularFF;
}

int main() {
    std::printf("DrivetrainController::lastTerms (KP=%.1f KI=%.1f KD=%.1f)\n",
                Config::KP, Config::KI, Config::KD);

    // 0. Before any call everything reads zero.
    {
        DrivetrainController c = configured();
        const auto& t = c.lastTerms();
        check(t.ffLeft == 0 && t.fbRight == 0 && t.demandLeft == 0 && t.angularFF == 0,
              "terms are zero before the first call");
    }

    // 1. An arc inside the rail: demand is the exact sum of the parts and the voltages
    //    are its truncation.
    {
        DrivetrainController c = configured();
        c.reset();
        auto v = c.calculateVoltages(20.0, 30.0, 18.0, 29.0, 5.0, 8.0);
        const auto& t = c.lastTerms();
        check(termsAddUp(t), "arc: demand = ff + fb -/+ angular, exactly");
        check(t.angularFF > 0.0, "arc to the left: angular term is positive (w > 0)");
        int l = 0, r = 0;
        desaturate(t.demandLeft, t.demandRight, l, r);
        check(l == v.left && r == v.right, "arc: voltages = desaturate(demand), truncated");
        check(std::abs(t.demandLeft) < 127.0 && std::abs(t.demandRight) < 127.0,
              "arc: demand fits the rail");
    }

    // 2. Over the rail: the demand is logged as asked for, the voltages fit.
    {
        DrivetrainController c = configured();
        c.reset();
        auto v = c.calculateVoltages(70.0, 70.0, 40.0, 40.0, 60.0, 60.0);
        const auto& t = c.lastTerms();
        check(termsAddUp(t), "saturated: demand = ff + fb -/+ angular, exactly");
        check(t.demandLeft > 127.0 && t.demandRight > 127.0, "saturated: demand exceeds 127");
        check(v.left == 127 && v.right == 127, "saturated: voltages pinned at 127");
        int l = 0, r = 0;
        desaturate(t.demandLeft, t.demandRight, l, r);
        check(l == v.left && r == v.right, "saturated: voltages = desaturate(demand)");
    }

    // 3. The integral share: with KD = 0, feedback minus the integral share is the P term.
    {
        DrivetrainController c = configured();
        c.reset();
        const double error = 3.0;
        for (int i = 0; i < 5; ++i)
            c.calculateVoltages(20.0, 20.0, 20.0 - error, 20.0 - error, 0.0, 0.0);
        const auto& t = c.lastTerms();
        // 5 ticks of 3 in/s error at 10 ms = 0.15 in of integral, unclamped
        check(std::abs(t.iLeft - Config::KI * 5 * error * 0.01) < 1e-9,
              "integral share = KI * accumulated error");
        if (Config::KD == 0.0)
            check(std::abs((t.fbLeft - t.iLeft) - Config::KP * error) < 1e-9,
                  "feedback - integral share = KP * error (KD = 0)");
        check(t.iLeft == t.iRight, "symmetric error: equal integral shares");
    }

    // 4. Feedback switched off the way Robot does it (actual = setpoint): no P term, and
    //    the line still adds up.
    {
        DrivetrainController c = configured();
        c.reset();
        c.calculateVoltages(25.0, 15.0, 25.0, 15.0, 0.0, 0.0);
        const auto& t = c.lastTerms();
        check(std::abs(t.fbLeft - t.iLeft) < 1e-12 && std::abs(t.fbRight - t.iRight) < 1e-12,
              "no error: feedback is only the (zero) integral share");
        check(termsAddUp(t), "no error: demand still adds up");
    }

    std::printf("%s (%d failure%s)\n", failures ? "FAILED" : "OK", failures,
                failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
