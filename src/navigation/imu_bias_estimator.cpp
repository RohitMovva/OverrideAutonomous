#include "navigation/imu_bias_estimator.hpp"
#include "config.hpp"
#include "utilities/logger.hpp"
#include <cmath>
#include <cstdlib>

ImuBiasEstimator::ImuBiasEstimator(pros::Imu &imu, pros::MotorGroup &left, pros::MotorGroup &right,
                                   pros::Rotation &vertical, pros::Rotation &lateral)
    : m_imu(imu), m_left(left), m_right(right), m_vertical(vertical), m_lateral(lateral)
{
}

void ImuBiasEstimator::start()
{
    if (m_task)
    {
        return;
    }
    m_task = new pros::Task([this] { loop(); }, "imu_bias");
}

void ImuBiasEstimator::restartWindow(uint32_t now)
{
    m_head = 0;
    m_count = 0;
    m_haveLast = false;
    m_lastStillLog = now;
    const int32_t v = m_vertical.get_position();
    const int32_t l = m_lateral.get_position();
    m_vertStart = v;
    m_latStart = l;
}

double ImuBiasEstimator::fitSlope(int &samples, uint32_t &windowMs) const
{
    samples = m_count;
    windowMs = 0;
    if (m_count < 2)
    {
        return 0.0;
    }
    const uint32_t t0 = m_t[m_head];
    const double r0 = m_rot[m_head];
    windowMs = m_t[(m_head + m_count - 1) % CAPACITY] - t0;
    // Centred sums, relative to the first sample, to keep the doubles well conditioned
    double st = 0, sr = 0, stt = 0, str = 0;
    for (int i = 0; i < m_count; ++i)
    {
        const int k = (m_head + i) % CAPACITY;
        const double t = (m_t[k] - t0) / 1000.0;
        const double r = m_rot[k] - r0;
        st += t;
        sr += r;
        stt += t * t;
        str += t * r;
    }
    const double n = m_count;
    const double den = n * stt - st * st;
    return den > 1e-9 ? (n * str - st * sr) / den : 0.0;
}

void ImuBiasEstimator::loop()
{
    uint32_t wake = pros::millis();
    bool wasCalibrating = true;
    uint32_t calibratedAt = 0; ///< When calibration last ended
    while (true)
    {
        pros::Task::delay_until(&wake, Config::DT);
        const uint32_t now = pros::millis();

        m_mutex.take();
        if (m_frozen)
        {
            m_mutex.give();
            continue;
        }

        const bool calibrating = m_imu.is_calibrating();
        const double rot = m_imu.get_rotation();
        if (calibrating || !std::isfinite(rot))
        {
            // Not usable yet (or the IMU dropped out and is recalibrating)
            m_count = 0;
            m_haveLast = false;
            wasCalibrating = true;
            m_mutex.give();
            continue;
        }
        if (wasCalibrating)
        {
            wasCalibrating = false;
            calibratedAt = now;
        }
        if (now - calibratedAt < Config::IMU_BIAS_SETTLE_MS)
        {
            // Settling after calibration: the stretch starts once this is over
            restartWindow(now);
            m_mutex.give();
            continue;
        }

        // Motion checks. Each one restarts the stretch; the sample that showed motion is
        // not kept, so a restart begins from the next still sample.
        bool moving = false;
        for (double rpm : m_left.get_actual_velocity_all())
        {
            moving |= std::isfinite(rpm) && std::abs(rpm) > Config::IMU_BIAS_STILL_RPM;
        }
        for (double rpm : m_right.get_actual_velocity_all())
        {
            moving |= std::isfinite(rpm) && std::abs(rpm) > Config::IMU_BIAS_STILL_RPM;
        }
        const int32_t v = m_vertical.get_position();
        const int32_t l = m_lateral.get_position();
        // PROS_ERR (unplugged sensor) on either reading just disables that check
        if (v != PROS_ERR && m_vertStart != PROS_ERR &&
            std::abs(v - m_vertStart) > Config::IMU_BIAS_STILL_WHEEL_CDEG)
        {
            moving = true;
        }
        if (l != PROS_ERR && m_latStart != PROS_ERR &&
            std::abs(l - m_latStart) > Config::IMU_BIAS_STILL_WHEEL_CDEG)
        {
            moving = true;
        }
        if (m_haveLast && std::abs(rot - m_lastRot) > Config::IMU_BIAS_STILL_JUMP_DEG)
        {
            moving = true;
        }
        if (moving)
        {
            restartWindow(now);
            m_mutex.give();
            continue;
        }

        // Still: append, dropping the oldest once full (the window rolls)
        const int tail = (m_head + m_count) % CAPACITY;
        m_t[tail] = now;
        m_rot[tail] = rot;
        if (m_count < CAPACITY)
        {
            ++m_count;
        }
        else
        {
            m_head = (m_head + 1) % CAPACITY;
        }
        m_lastRot = rot;
        m_haveLast = true;

        // Boot drift logging: once a second while the stretch is long enough to fit
        int n = 0;
        uint32_t windowMs = 0;
        if (now - m_lastStillLog >= 1000 && m_count >= 2)
        {
            const double rate = fitSlope(n, windowMs);
            if (windowMs >= Config::IMU_BIAS_MIN_WINDOW_MS)
            {
                m_lastStillLog = now;
                m_mutex.give();
                Logger::getInstance()->log("IMUBIAS still rate=%.4f window=%u n=%d", rate,
                                           windowMs, n);
                continue;
            }
        }
        m_mutex.give();
    }
}

ImuBiasEstimator::Estimate ImuBiasEstimator::takeForRun()
{
    // Every run start logs the bias it got, so the log analysis knows what odometry
    // subtracted in each Run, including later segments of the same autonomous.
    const auto logRun = [](const Estimate &e) {
        Logger::getInstance()->log("IMUBIAS run rate=%.4f window=%u n=%d fit=%.4f src=%s why=%s",
                                   e.rateDegPerSec, e.windowMs, e.samples, e.fitDegPerSec,
                                   e.source, e.why);
    };
    m_mutex.take();
    if (m_frozen)
    {
        const Estimate held = m_current;
        m_mutex.give();
        logRun(held);
        return held;
    }
    m_frozen = true;

    Estimate e;
    e.fitDegPerSec = fitSlope(e.samples, e.windowMs);
    const bool longEnough = e.windowMs >= Config::IMU_BIAS_MIN_WINDOW_MS;
    const bool plausible = std::abs(e.fitDegPerSec) <= Config::IMU_BIAS_MAX_RATE;
    if (longEnough && plausible)
    {
        e.rateDegPerSec = e.fitDegPerSec;
        e.source = "measured";
        e.why = "ok";
        m_usedRate = e.rateDegPerSec;
        m_haveUsed = true;
    }
    else
    {
        e.why = !longEnough ? "short_window" : "implausible_rate";
        if (m_haveUsed)
        {
            // Same calibration as the earlier run this boot, so its bias still applies
            e.rateDegPerSec = m_usedRate;
            e.source = "previous";
        }
        else
        {
            e.rateDegPerSec = 0.0;
            e.source = "none";
        }
    }
    m_current = e;
    m_mutex.give();
    logRun(e);
    return e;
}

void ImuBiasEstimator::resume()
{
    m_mutex.take();
    if (m_frozen)
    {
        m_frozen = false;
        restartWindow(pros::millis());
    }
    m_mutex.give();
}
