#include "navigation/odometry.hpp"
#include <algorithm>

Odometry::Odometry(pros::MotorGroup &left, pros::MotorGroup &right,
                   pros::Rotation &vertical, pros::Rotation &lateral, pros::Imu &imuSensor,
                   bool enable_heading_filter,
                   bool enable_velocity_filters)
    : leftDrive(left), rightDrive(right), leftPod(vertical), rightPod(lateral), imu(imuSensor),
      leftVelocityObserver(Config::KS, Config::KV, Config::KA, Config::VELOCITY_OBSERVER_GAIN,
                           Config::VELOCITY_OBSERVER_DISTURBANCE_GAIN),
      rightVelocityObserver(Config::KS, Config::KV, Config::KA, Config::VELOCITY_OBSERVER_GAIN,
                            Config::VELOCITY_OBSERVER_DISTURBANCE_GAIN),
      headingFilter(), useHeadingFilter(enable_heading_filter), useVelocityFilters(enable_velocity_filters)
{
    reset();
}

void Odometry::reset()
{
    currentPose = Pose();
    lastUpdateTime = Units::millisecondsToSeconds(pros::millis());
    prevTime = lastUpdateTime;

    leftVelocityObserver.reset(0.0);
    rightVelocityObserver.reset(0.0);
    leftVelocity = Velocity();
    rightVelocity = Velocity();
    leftVelocityRaw = 0.0;
    rightVelocityRaw = 0.0;
    lastLeftVoltage = 0.0;
    lastRightVoltage = 0.0;
    headingFilter.reset();

    // Prevents race condition with taring sensors then reading
    seedSensorBaseline();
}

void Odometry::seedSensorBaseline()
{
    prevLeftPos = getMotorPositionsInches(leftDrive.get_position_all(),
                                          Config::LEFT_ODOM_MOTOR_MASK);
    prevRightPos = getMotorPositionsInches(rightDrive.get_position_all(),
                                           Config::RIGHT_ODOM_MOTOR_MASK);

    leftPodFallback = false;
    rightPodFallback = false;
    hasPrevLeftPod = readTrackingWheel(leftPod, Config::LEFT_POD_DIAMETER,
                                        prevLeftPodPos);
    hasPrevRightPod = readTrackingWheel(rightPod, Config::RIGHT_POD_DIAMETER,
                                       prevRightPodPos);
    leftPodChangeTime = rightPodChangeTime = Units::millisecondsToSeconds(pros::millis());
    forwardTravel = sidewaysTravel = 0.0;

    const double rotation = imu.get_rotation();
    prevImuRotation = std::isfinite(rotation) ? rotation : 0.0;

    hasPrevSensorReadings = std::isfinite(rotation);
}

void Odometry::update()
{
    double currentTime = Units::millisecondsToSeconds(pros::millis());
    double deltaTime = currentTime - lastUpdateTime;
    if (deltaTime <= 0 || deltaTime > 0.1) // Avoid too small or too large time steps
    {
        Logger::getInstance()->logWarning("Invalid deltaTime: %f, reverting to default", deltaTime);
        deltaTime = Units::millisecondsToSeconds(Config::DT);
    }

    // No valid prev sensor readings which are required to find delta in movements
    if (!hasPrevSensorReadings)
    {
        Logger::getInstance()->logWarning("No valid sensor baseline; reseeding and skipping tick");
        seedSensorBaseline();
        lastUpdateTime = currentTime;
        return;
    }

    const double imuRotation = imu.get_rotation(); // Continuous rotation
    double deltaTheta = 0.0;
    if (std::isfinite(imuRotation))
    {
        // We use CCW+ so we have to negate IMU readings. The gyro bias (ImuBiasEstimator)
        // comes off the raw delta, in the IMU's own units, before the scale correction.
        const double rawDelta = (imuRotation - prevImuRotation) - imuBiasRate * deltaTime;
        deltaTheta = Angles::degreesToRadians(-rawDelta * Config::IMU_HEADING_SCALE);
        prevImuRotation = imuRotation;
    }
    else
    {
        Logger::getInstance()->logWarning("Invalid IMU reading; holding heading this tick");
    }

    const auto rawLeftPositions = leftDrive.get_position_all();
    const auto rawRightPositions = rightDrive.get_position_all();
    std::vector<double> leftPositions =
        getMotorPositionsInches(rawLeftPositions, Config::LEFT_ODOM_MOTOR_MASK);
    std::vector<double> rightPositions =
        getMotorPositionsInches(rawRightPositions, Config::RIGHT_ODOM_MOTOR_MASK);

    double leftPodPos = 0.0;
    double rightPodPos = 0.0;
    const bool leftPodRead = readTrackingWheel(leftPod, Config::LEFT_POD_DIAMETER, leftPodPos);
    const bool rightPodRead = readTrackingWheel(rightPod, Config::RIGHT_POD_DIAMETER, rightPodPos);

    // Log the same snapshot used above, and only motors that exist. This drive
    // has two motors per side; indexing [2] was an out-of-bounds read.
    const auto logPositions = [](const char *side, const std::vector<double> &positions) {
        std::string values;
        for (double position : positions) {
            if (!values.empty()) values += ' ';
            values += std::to_string(position);
        }
        Logger::getInstance()->log("%s Positions: %s", side, values.c_str());
    };
    logPositions("Left", rawLeftPositions);
    logPositions("Right", rawRightPositions);

    // getMotorPositionsInches ignores unreadable motors. If a whole side dced (worst case), 
    // hold its previous position so the delta is zero
    if (leftPositions.empty())
    {
        Logger::getInstance()->logWarning("No readable left drive encoders; holding position");
        leftPositions = prevLeftPos;
    }
    if (rightPositions.empty())
    {
        Logger::getInstance()->logWarning("No readable right drive encoders; holding position");
        rightPositions = prevRightPos;
    }

    double currentLeftPos = getAveragePosition(leftPositions);
    double currentRightPos = getAveragePosition(rightPositions);
    Logger::getInstance()->log("Left: %f, Right: %f", currentLeftPos, currentRightPos);

    // Calculate position changes
    double deltaLeft = currentLeftPos - getAveragePosition(prevLeftPos);
    double deltaRight = currentRightPos - getAveragePosition(prevRightPos);
    Logger::getInstance()->log("DeltaLeft: %f, DeltaRight: %f", deltaLeft, deltaRight);

    // Validate readings to ignore jumps in IME readings
    const double maxPlausibleDelta = Config::FREE_WHEEL_VELOCITY * deltaTime * 1.5;
    if (!std::isfinite(deltaLeft) || !std::isfinite(deltaRight) ||
        std::abs(deltaLeft) > maxPlausibleDelta || std::abs(deltaRight) > maxPlausibleDelta)
    {
        Logger::getInstance()->logWarning(
            "Implausible encoder delta (L=%f R=%f in over %f s, max %f); dropping tick",
            deltaLeft, deltaRight, deltaTime, maxPlausibleDelta);
        deltaLeft = 0.0;
        deltaRight = 0.0;
    }

    // Pod deltas. A pod needs a reading now AND last tick, and a delta no drivetrain can
    // make (a sensor glitch) is refused. With both pods usable, forward and sideways come
    // from the two-pod solve; with one, forward comes from it assuming no sideslip; with
    // none, forward is the drive-encoder average and sideways is zero. The baseline is
    // re-taken from whatever reads now, so a pod that reconnects is used again from the
    // following tick.
    const double driveForward = (deltaLeft + deltaRight) / 2.0;
    const double deltaLeftPod = leftPodPos - prevLeftPodPos;
    const double deltaRightPod = rightPodPos - prevRightPodPos;
    // A pod's delta may hold the travel of every tick since its reading last changed
    // (see Config::TRACKING_WHEEL_MAX_STALE_TICKS), so gate it over that span.
    const auto podMaxDelta = [&](double changeTime) {
        const double span = std::clamp(currentTime - changeTime, deltaTime,
                                       Config::TRACKING_WHEEL_MAX_STALE_TICKS * deltaTime);
        return Config::FREE_WHEEL_VELOCITY * span * 1.5;
    };
    const bool leftPodOk = leftPodRead && hasPrevLeftPod &&
                           std::abs(deltaLeftPod) <= podMaxDelta(leftPodChangeTime);
    const bool rightPodOk = rightPodRead && hasPrevRightPod &&
                            std::abs(deltaRightPod) <= podMaxDelta(rightPodChangeTime);
    if (leftPodRead && deltaLeftPod != 0.0)
    {
        leftPodChangeTime = currentTime;
    }
    if (rightPodRead && deltaRightPod != 0.0)
    {
        rightPodChangeTime = currentTime;
    }
    // Warn once per outage; the PODS line below records every tick of it
    if (!leftPodOk && !leftPodFallback)
    {
        Logger::getInstance()->logWarning("Left tracking pod unusable (read=%d delta=%f)",
                                          leftPodRead, deltaLeftPod);
    }
    if (!rightPodOk && !rightPodFallback)
    {
        Logger::getInstance()->logWarning("Right tracking pod unusable (read=%d delta=%f)",
                                          rightPodRead, deltaRightPod);
    }
    leftPodFallback = !leftPodOk;
    rightPodFallback = !rightPodOk;

    static const PodGeometry leftGeometry{Angles::degreesToRadians(Config::LEFT_POD_ANGLE_DEG),
                                          Config::LEFT_POD_SPIN_OFFSET};
    static const PodGeometry rightGeometry{Angles::degreesToRadians(Config::RIGHT_POD_ANGLE_DEG),
                                           Config::RIGHT_POD_SPIN_OFFSET};
    PodDisplacement pods{0.0, 0.0, false};
    if (leftPodOk && rightPodOk)
    {
        pods = solvePods(deltaLeftPod, deltaRightPod, deltaTheta, leftGeometry, rightGeometry);
    }
    else if (leftPodOk || rightPodOk)
    {
        pods = leftPodOk ? solveOnePod(deltaLeftPod, deltaTheta, leftGeometry)
                         : solveOnePod(deltaRightPod, deltaTheta, rightGeometry);
    }
    // forwardOk: forward came from the pods; sidewaysOk: sideways did too (both pods)
    const bool forwardOk = pods.ok;
    const bool sidewaysOk = pods.ok && leftPodOk && rightPodOk;
    const double deltaForward = forwardOk ? pods.forward : driveForward;
    const double deltaSideways = sidewaysOk ? pods.sideways : 0.0;
    forwardTravel += deltaForward;
    sidewaysTravel += deltaSideways;

    // Raw pod readings and deltas (nan when unusable), then the solved motion on the
    // TRACKWHEEL line in the old robot's format: vert/dvert = tracking-centre forward
    // travel / delta, lat/dlat = leftward, vok/lok = whether each came from the pods, so
    // log_analysis's tracking-wheel metrics read the same quantities on both robots.
    // imu = this tick's raw primary IMU get_rotation(): degrees, continuous, CW+ as PROS
    // reports it, before the negation and IMU_HEADING_SCALE above; nan when the read failed.
    Logger::getInstance()->log("PODS left=%f right=%f dleft=%f dright=%f lok=%d rok=%d",
                               leftPodRead ? leftPodPos : NAN, rightPodRead ? rightPodPos : NAN,
                               leftPodOk ? deltaLeftPod : NAN, rightPodOk ? deltaRightPod : NAN,
                               leftPodOk, rightPodOk);
    Logger::getInstance()->log(
        "TRACKWHEEL vert=%f lat=%f dvert=%f dlat=%f ddrive=%f vok=%d lok=%d imu=%f",
        forwardTravel, sidewaysTravel,
        forwardOk ? deltaForward : NAN, sidewaysOk ? deltaSideways : NAN,
        driveForward, forwardOk, sidewaysOk,
        std::isfinite(imuRotation) ? imuRotation : NAN);

    // Update velocities with optional filtering.
    const double prevLeftVelocity = leftVelocity.linear;
    const double prevRightVelocity = rightVelocity.linear;

    leftVelocityRaw = deltaLeft / deltaTime;
    rightVelocityRaw = deltaRight / deltaTime;

    if (useVelocityFilters)
    {
        leftVelocity.linear = leftVelocityObserver.update(leftVelocityRaw, lastLeftVoltage, deltaTime);
        rightVelocity.linear = rightVelocityObserver.update(rightVelocityRaw, lastRightVoltage, deltaTime);
    }
    else
    {
        leftVelocity.linear = leftVelocityRaw;
        rightVelocity.linear = rightVelocityRaw;
    }

    // Acceleration = d(velocity)/dt 
    leftAccel.linear = (leftVelocity.linear - prevLeftVelocity) / deltaTime;
    rightAccel.linear = (rightVelocity.linear - prevRightVelocity) / deltaTime;

    // Arc odometry in the robot frame. The pod solve has already taken the spin out, so
    // the motion describes the tracking centre and needs no wheel-offset correction.
    const LocalDisplacement local = trackingArc(deltaForward, deltaSideways, deltaTheta, 0.0, 0.0);

    // Rotate into the field frame at the arc's mean heading
    const double midTheta = currentPose.theta + deltaTheta / 2.0;
    const double deltaX = local.x * cos(midTheta) - local.y * sin(midTheta);
    const double deltaY = local.x * sin(midTheta) + local.y * cos(midTheta);

    // Update position with optional filtering
    currentPose.x += deltaX;
    currentPose.y += deltaY;

    currentPose.theta = Angles::normalizeAngle(currentPose.theta + deltaTheta);

    prevLeftPos = leftPositions;
    prevRightPos = rightPositions;
    prevLeftPodPos = leftPodPos;
    prevRightPodPos = rightPodPos;
    hasPrevLeftPod = leftPodRead;
    hasPrevRightPod = rightPodRead;
    prevTime = lastUpdateTime;
    lastUpdateTime = currentTime;
}

// Core interface implementation
Pose Odometry::getPose() const { return currentPose; }
void Odometry::setPose(const Pose &newPose)
{
    currentPose = newPose;
}
double Odometry::getHeading() const { return currentPose.theta; }
double Odometry::getX() const { return currentPose.x; }
double Odometry::getY() const { return currentPose.y; }
Velocity Odometry::getLeftVelocity() const { return leftVelocity; }
Velocity Odometry::getRightVelocity() const { return rightVelocity; }

void Odometry::setDriveVoltages(double leftVoltage, double rightVoltage)
{
    if (std::isfinite(leftVoltage) && std::isfinite(rightVoltage))
    {
        lastLeftVoltage = leftVoltage;
        lastRightVoltage = rightVoltage;
    }
}

bool Odometry::isReliable() const
{
    // False until the IMU gives a finite rotation to take deltas from; update() skips
    // every tick until then, so the pose is frozen
    return hasPrevSensorReadings;
}

// Helper function implementations
double Odometry::ticksToInches(double ticks)
{
    return Units::ticksToDistance(ticks, Config::TICKS_PER_ROTATION, Config::WHEEL_DIAMETER, Config::GEAR_RATIO);
}

bool Odometry::readTrackingWheel(pros::Rotation &encoder, double diameter, double &inches)
{
    const int32_t centidegrees = encoder.get_position();
    if (centidegrees == PROS_ERR)
    {
        return false;
    }
    inches = Units::ticksToDistance(centidegrees, Units::Constants::V5_ROTATION_SENSOR_TICKS_PER_ROTATION,
                                    diameter, Units::Constants::GEAR_RATIO_1_1);
    return true;
}

double Odometry::getAveragePosition(const std::vector<double> &positions)
{
    double sum = 0.0;
    int count = 0;
    for (double pos : positions)
    {
        if (std::isfinite(pos))
        {
            sum += pos;
            ++count;
        }
    }
    return (count > 0) ? (sum / count) : 0.0;
}

std::vector<double> Odometry::getMotorPositionsInches(const std::vector<double> &motorPositions,
                                                      unsigned motorMask)
{
    // Ignores dced motors to not make everything NaN
    std::vector<double> positions;
    positions.reserve(motorPositions.size());
    for (std::size_t i = 0; i < motorPositions.size(); ++i)
    {
        // Skip motors left out of the mask (the 5.5W drive motors, whose encoders count
        // differently; a known-bad encoder). Filtering at the read keeps this in one
        // place: every consumer of prevLeftPos/prevRightPos then sees the same channels
        // the current reading came from.
        if (i >= 32 || !(motorMask & (1u << i)))
        {
            continue;
        }
        if (std::isfinite(motorPositions[i]))
        {
            positions.push_back(ticksToInches(motorPositions[i]));
        }
    }
    return positions;
}

// Odometry-specific methods
Velocity Odometry::getLeftAcceleration() const { return leftAccel; }
Velocity Odometry::getRightAcceleration() const { return rightAccel; }
double Odometry::getAngularVelocity() const
{
    return useHeadingFilter ? headingFilter.getAngularVelocity() : 0.0;
}
double Odometry::getHeadingUncertainty() const
{
    return useHeadingFilter ? headingFilter.getHeadingUncertainty() : 0.0;
}

std::pair<double, double> Odometry::getFilteredVelocities() const
{
    return {leftVelocity.linear, rightVelocity.linear};
}

void Odometry::setFiltersEnabled(bool heading, bool velocity)
{
    useHeadingFilter = heading;
    useVelocityFilters = velocity;
}

void Odometry::disableSensor(const std::string &sensor)
{
    if (sensor == "left")
    {
        leftVelocityObserver.reset();
    }
    else if (sensor == "right")
    {
        rightVelocityObserver.reset();
    }
    else if (sensor == "vertical" || sensor == "left_pod")
    {
        hasPrevLeftPod = readTrackingWheel(leftPod, Config::LEFT_POD_DIAMETER,
                                            prevLeftPodPos);
    }
    else if (sensor == "lateral" || sensor == "right_pod")
    {
        hasPrevRightPod = readTrackingWheel(rightPod, Config::RIGHT_POD_DIAMETER,
                                           prevRightPodPos);
    }
}

Odometry::DebugInfo Odometry::getOdometryDebugInfo()
{
    // Reports the estimates update() already produced.
    return {
        leftVelocityRaw,
        rightVelocityRaw,
        leftVelocity.linear,
        rightVelocity.linear,
        Angles::degreesToRadians(imu.get_heading() * -1),
        currentPose.theta,
        getPositionUncertainty()};
}

std::unordered_map<std::string, double> Odometry::getDebugData() const
{
    std::unordered_map<std::string, double> debug;
    debug["left_velocity"] = leftVelocity.linear;
    debug["right_velocity"] = rightVelocity.linear;
    debug["left_velocity_raw"] = leftVelocityRaw;
    debug["right_velocity_raw"] = rightVelocityRaw;
    debug["left_acceleration"] = leftAccel.linear;
    debug["right_acceleration"] = rightAccel.linear;
    debug["heading_raw"] = Angles::degreesToRadians(imu.get_heading() * -1);
    debug["heading_filtered"] = currentPose.theta;
    debug["reliable"] = isReliable() ? 1.0 : 0.0;

    if (useHeadingFilter)
    {
        debug["angular_velocity"] = getAngularVelocity();
        debug["heading_uncertainty"] = getHeadingUncertainty();
    }

    return debug;
}
