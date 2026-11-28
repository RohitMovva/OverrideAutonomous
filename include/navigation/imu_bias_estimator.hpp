#ifndef IMU_BIAS_ESTIMATOR_H
#define IMU_BIAS_ESTIMATOR_H

#include "api.h"
#include <array>
#include <cstdint>

/**
 * @brief Measures the IMU's leftover gyro bias while the robot sits still.
 *
 * The IMU learns its zero rate during the ~2 s calibration after imu.reset(). Anything
 * that turns the robot in that window (hands holding the lift down) is learned as zero,
 * and the heading then drifts at a steady rate for the whole run: 0.09-0.15 deg/s in
 * boots 0016 and 0032, 4-9 deg by the end of skills.
 *
 * A background task samples get_rotation() every 10 ms from IMU_BIAS_SETTLE_MS after
 * calibration ends and
 * keeps the most recent still stretch (up to IMU_BIAS_MAX_WINDOW_MS). Any sign of motion
 * restarts the stretch: a drive motor or tracking wheel turning, or a jump in the IMU
 * reading itself. When a run starts, takeForRun() fits a straight line to the stretch;
 * its slope is the bias, which odometry then subtracts.
 *
 * There may be no still time before a run (a timed run starts ~2 s after boot, as soon
 * as calibration ends). Then the estimate falls back, in order, to the one this boot
 * already used, else to zero, which is exactly the old behaviour. The IMUBIAS lines in
 * the log say which happened.
 *
 * Log lines:
 *   IMUBIAS still rate=<deg/s> window=<ms> n=<samples>     once a second while still
 *   IMUBIAS run rate=<deg/s> window=<ms> n=<samples> fit=<deg/s> src=<measured|previous|none> why=<text>
 * Rates are raw IMU deg/s, CW+ as PROS reports get_rotation(), before IMU_HEADING_SCALE.
 */
class ImuBiasEstimator
{
public:
    /// What takeForRun() decided
    struct Estimate
    {
        double rateDegPerSec = 0.0; ///< Bias to subtract, raw IMU deg/s (CW+)
        double fitDegPerSec = 0.0;  ///< Slope of the current still stretch, even if unused
        uint32_t windowMs = 0;      ///< Length of the still stretch at the run start
        int samples = 0;
        const char *source = "none"; ///< "measured", "previous" or "none"
        const char *why = "";
    };

    ImuBiasEstimator(pros::Imu &imu, pros::MotorGroup &left, pros::MotorGroup &right,
                     pros::Rotation &vertical, pros::Rotation &lateral);

    /// Start the sampling task. Call once, after imu.reset().
    void start();

    /// Fit the still stretch, stop sampling, log the IMUBIAS run line, and return the
    /// bias to use. Called again while frozen (a later segment of the same autonomous) it
    /// returns and logs the same estimate.
    Estimate takeForRun();

    /// Start measuring again after a run (end of autonomous, or disabled). The bias in use
    /// is kept as the "previous" fallback for the next run.
    void resume();

private:
    static constexpr int CAPACITY = 500; ///< 5 s of 10 ms samples

    void loop();
    void restartWindow(uint32_t now);
    /// Least-squares slope over the buffer, deg/s. Caller holds m_mutex.
    double fitSlope(int &samples, uint32_t &windowMs) const;

    pros::Imu &m_imu;
    pros::MotorGroup &m_left;
    pros::MotorGroup &m_right;
    pros::Rotation &m_vertical;
    pros::Rotation &m_lateral;

    pros::Mutex m_mutex;
    pros::Task *m_task = nullptr;

    // Ring buffer of the current still stretch: time (ms) and raw rotation (deg)
    std::array<uint32_t, CAPACITY> m_t{};
    std::array<double, CAPACITY> m_rot{};
    int m_head = 0;  ///< Index of the oldest sample
    int m_count = 0;

    // Motion references for the current stretch
    int32_t m_vertStart = 0;
    int32_t m_latStart = 0;
    double m_lastRot = 0.0;
    bool m_haveLast = false;

    bool m_frozen = false;
    bool m_haveUsed = false; ///< A run this boot already used a measured estimate
    Estimate m_current;      ///< The estimate in use while frozen
    double m_usedRate = 0.0; ///< Last measured rate a run used, for the fallback
    uint32_t m_lastStillLog = 0;
};

#endif // IMU_BIAS_ESTIMATOR_H
