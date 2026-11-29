#include "main.h"
#include <malloc.h>  // mallinfo() — heap-usage diagnostics (temporary)
#include <array>
#include <cmath>
#include <cstdio>
#include <optional>
#include "utilities/sd_lock.hpp"
#include "utilities/build_stamp.hpp"

// LLEMU debug lines. Any task may format them; only LVGL's own task draws them.
// PROS builds LVGL with LV_OS_NONE, so lv_lock() is a no-op and llemu's lcd_print
// calls LVGL with no lock at all. Printing straight from opcontrol() raced the
// display task's redraw of the route selector page as it was hidden, and froze
// driver control on its first tick (boots 0323, 0325-0328, 0330, 0331).
static constexpr int LCD_DEBUG_LINES = 8;
static pros::Mutex lcd_debug_mutex;
static std::array<std::string, LCD_DEBUG_LINES> lcd_debug_text;
static std::array<bool, LCD_DEBUG_LINES> lcd_debug_dirty{};

/// Queue a formatted LLEMU line; drawn on LVGL's task by lcdDebugTick()
__attribute__((format(printf, 2, 3)))
static void lcdDebugPrint(int line, const char *format, ...)
{
    if (line < 0 || line >= LCD_DEBUG_LINES)
        return;
    char buffer[64];
    va_list args;
    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    lcd_debug_mutex.take();
    if (lcd_debug_text[line] != buffer)
    {
        lcd_debug_text[line] = buffer;
        lcd_debug_dirty[line] = true;
    }
    lcd_debug_mutex.give();
}

/// lv_timer callback: runs on LVGL's task, the only place llemu is safe to call
static void lcdDebugTick(lv_timer_t *)
{
    std::array<std::string, LCD_DEBUG_LINES> text;
    std::array<bool, LCD_DEBUG_LINES> dirty{};
    // Try-lock only, so a writer can never stall the display
    if (!lcd_debug_mutex.take(5))
        return;
    for (int i = 0; i < LCD_DEBUG_LINES; ++i)
    {
        if (lcd_debug_dirty[i])
            text[i] = lcd_debug_text[i];
        dirty[i] = lcd_debug_dirty[i];
        lcd_debug_dirty[i] = false;
    }
    lcd_debug_mutex.give();
    for (int i = 0; i < LCD_DEBUG_LINES; ++i)
    {
        if (dirty[i])
            pros::lcd::set_text(i, text[i]);
    }
}

/// Tare the drive encoders and wait for them to report zero/timeout
static bool tareDriveEncodersBlocking(pros::MotorGroup &left, pros::MotorGroup &right,
                                      int timeout_ms = 250)
{
    left.tare_position_all();
    right.tare_position_all();

    const auto settled = [](const std::vector<double> &positions)
    {
        for (double pos : positions)
        {
            if (std::isfinite(pos) && std::abs(pos) > 5.0)
            {
                return false;
            }
        }
        return true;
    };

    for (int waited = 0; waited < timeout_ms; waited += 10)
    {
        pros::delay(10);
        if (settled(left.get_position_all()) && settled(right.get_position_all()))
        {
            return true;
        }
    }
    return false;
}

// Robot config
//
// Smart ports (2026-11-28 rebuild). Directions marked PLACEHOLDER are guesses: a negative
// port reverses that device. ADI: A = flipper, B = claw piston. 21 is the radio.
//
//   1 right distance    2 back distance     3 lift rotation     4 (free)
//   5 left claw motor   6 tower distance    7 clamp distance    8 right claw motor
//   9 differential M1  10 left distance    11 differential M2  12 L 11W
//  13 L 5.5W           14 L 11W            15 left odom pod    16 right odom pod
//  17 R 11W            18 R 5.5W           19 R 11W            20 IMU
bool skills = false;
pros::Controller master(pros::E_CONTROLLER_MASTER);
// Order is 11W, 5.5W, 11W on both sides: Config::LEFT/RIGHT_ODOM_MOTOR_MASK and the
// DRIVEHEALTH L0..L2 / R0..R2 indices depend on it.
pros::MotorGroup left_mg({-12, -13, -14});
pros::MotorGroup right_mg({17, 18, 19});

/// The differential shared by the lift and the intake (+ roller): two 11W motors, same
/// direction = lift (12T -> 48T to the crank, as before), opposite = intake. Cartridge
/// and directions PLACEHOLDER: check them in the order Differential's header gives.
pros::Motor diff_m1(-9, pros::v5::MotorGears::red);
pros::Motor diff_m2(-11, pros::v5::MotorGears::red);
/// On the six-bar / four-bar linkage
pros::Rotation lift_rotation(-3);

/// ADI A
EnhancedDigitalOut flipper_piston(1, false);

/// Claw rollers, two 5.5W that always spin together (left 5, right 8).
pros::MotorGroup claw_rollers({5, -8});
/// Claw open/close piston, ADI B. Claw::CLOSED_STATE (PLACEHOLDER) sets which level closes.
EnhancedDigitalOut claw_piston(2, Claw::CLOSED_STATE);
/// Sees a piece in the jaws (auto-clamp)
pros::Distance claw_clamp_sensor(7);
/// Sees the tower while scoring
pros::Distance claw_tower_sensor(6);

// Wall-reset distance sensors (DistanceResetOdometry). Offsets are in inches from the
// tracking centre to the sensor face, measured relative to each sensor's beam (see
// DistanceResetOdometry::DistanceSensor):
//   ALONG  = along the beam, positive toward the wall (face outside the centre)
//   ACROSS = across the beam, positive to the beam's RIGHT when looking along it
// Gates and wall position live in config.hpp (DISTANCE_RESET_*).
// PLACEHOLDER offsets: not measured on the new robot yet. There is no front sensor: the
// back one has its own action slot (back_reset).
constexpr int BACK_DISTANCE_PORT = 2;
constexpr double BACK_DISTANCE_ALONG = 6.0;
constexpr double BACK_DISTANCE_ACROSS = 0.0;

constexpr int LEFT_DISTANCE_PORT = 10;
constexpr double LEFT_DISTANCE_ALONG = 6.0;
constexpr double LEFT_DISTANCE_ACROSS = 0.0;

constexpr int RIGHT_DISTANCE_PORT = 1;
constexpr double RIGHT_DISTANCE_ALONG = 6.0;
constexpr double RIGHT_DISTANCE_ACROSS = 0.0;

pros::Distance back_distance_sensor(BACK_DISTANCE_PORT);
pros::Distance left_distance_sensor(LEFT_DISTANCE_PORT);
pros::Distance right_distance_sensor(RIGHT_DISTANCE_PORT);

DistanceResetOdometry::DistanceSensor back_sensor(&back_distance_sensor, BACK_DISTANCE_ALONG, BACK_DISTANCE_ACROSS);
DistanceResetOdometry::DistanceSensor left_sensor(&left_distance_sensor, LEFT_DISTANCE_ALONG, LEFT_DISTANCE_ACROSS);
DistanceResetOdometry::DistanceSensor right_sensor(&right_distance_sensor, RIGHT_DISTANCE_ALONG, RIGHT_DISTANCE_ACROSS);

Differential differential(diff_m1, diff_m2);
Lift lift(differential, lift_rotation);
Claw claw(claw_rollers, claw_piston, claw_clamp_sensor, claw_tower_sensor, lift);
Intake intake(differential);
Flipper flipper(flipper_piston);
RollerMech roller_mech(differential);

Trajectory trajectory;

pros::Imu imu_sensor(20);

Logger *logger = Logger::getInstance();

// Tracking pods: two 2 in omni wheels at +-45 degrees (Config::*_POD_*). Pushing the robot
// forward must raise both readings; negate a port if one falls. Directions PLACEHOLDER.
pros::Rotation left_pod(15);
pros::Rotation right_pod(16);

/// Run odometry in driver control and show the pose on the brain screen (LEFT zeroes it),
/// for the pod checks in config.hpp. Each tick writes a few odometry lines to the log, so
/// turn it off once the pods are calibrated to keep driver logs small.
constexpr bool DRIVER_ODOMETRY = true;

/// Measures the IMU's leftover gyro bias whenever the robot sits still, for odometry to
/// subtract (IMUBIAS lines in the log). See navigation/imu_bias_estimator.hpp.
ImuBiasEstimator imu_bias(imu_sensor, left_mg, right_mg, left_pod, right_pod);

std::string program_type = "autonomous";

// Routes

std::vector<std::vector<double>> route;
// Default route when the card has no saved choice yet. The brain-screen selector
// (RouteSelector) lists /usd/routes and remembers the last pick in
// /usd/route_select.txt, so this is only a first-boot fallback.
std::string route_name = "turn_test";
RouteSelector route_selector(trajectory);
// std::vector< std::string > routes = std::vector< std::string >{"skills8.1", "skills8.2"};
std::vector<std::string> routes;
std::vector<Trajectory> trajectories;

/// Validation test T6 (disturbance recovery): a start-pose offset read from the card.
/// `/usd/start_offset.txt` holds one line, "<lateral_in> <heading_deg>". The robot is
/// placed in the jig as usual but is TOLD it starts offset from the route's first
/// sample, in that sample's frame: +lateral = told it is to the left of the path,
/// +heading = told it is rotated counter-clockwise. The controller therefore sees a
/// real tracking error at t=0 and must steer it out, and the log shows that recovery
/// against the estimated pose (the only pose the controller ever has).
/// Applies only to routes in the suite/ folder, so a file left on the card can never
/// shift a competition route. Delete the file to turn the offset off.
static const char *START_OFFSET_PATH = "/usd/start_offset.txt";
static constexpr double START_OFFSET_MAX_LATERAL_IN = 6.0;
static constexpr double START_OFFSET_MAX_HEADING_DEG = 30.0;

static std::optional<Pose> testStartOffset(const std::string &route_id, const Trajectory &traj)
{
    if (route_id.rfind("suite/", 0) != 0)
    {
        return std::nullopt;
    }
    std::string line;
    {
        SdLock lock;
        std::ifstream file(START_OFFSET_PATH);
        if (!file.is_open() || !std::getline(file, line))
        {
            return std::nullopt;
        }
    }
    double lateral_in = 0.0, heading_deg = 0.0;
    if (std::sscanf(line.c_str(), "%lf %lf", &lateral_in, &heading_deg) != 2 ||
        !std::isfinite(lateral_in) || !std::isfinite(heading_deg) ||
        std::fabs(lateral_in) > START_OFFSET_MAX_LATERAL_IN ||
        std::fabs(heading_deg) > START_OFFSET_MAX_HEADING_DEG)
    {
        logger->logError("STARTOFFSET ignored: '%s' (want \"<lateral_in> <heading_deg>\", "
                         "|lateral| <= %.0f in, |heading| <= %.0f deg)",
                         line.c_str(), START_OFFSET_MAX_LATERAL_IN, START_OFFSET_MAX_HEADING_DEG);
        return std::nullopt;
    }
    // Same sample followTrajectory() takes its initial pose from (index 0 is not a sample).
    const auto *first = std::get_if<TrajectoryPoint>(&traj.getByIndex(1));
    if (first == nullptr)
    {
        logger->logError("STARTOFFSET ignored: route has no first trajectory sample");
        return std::nullopt;
    }
    const double heading_rad = heading_deg * M_PI / 180.0;
    Pose told(first->x - std::sin(first->theta) * lateral_in,
              first->y + std::cos(first->theta) * lateral_in,
              first->theta + heading_rad);
    logger->log("STARTOFFSET route=%s lateral_in=%.2f heading_deg=%.2f planned=%f %f %f told=%f %f %f",
                route_id.c_str(), lateral_in, heading_deg, first->x, first->y, first->theta,
                told.x, told.y, told.theta);
    return told;
}

/**
 * Log a COMPSTATE line on entry to a competition mode, so a log shows why a run ended.
 *
 * PROS ends autonomous by deleting its task when field control or the competition
 * switch disables the robot (or switches to driver control), so followTrajectory()
 * never gets to log anything: a run with no "Trajectory following completed" followed by
 * "COMPSTATE disabled" was cut by the field, one followed by nothing at all lost power or
 * crashed. Format (tests/log_analysis/parser.py reads it; keep the two in step):
 *   COMPSTATE <mode> status=<bits> connected=<0/1> auton=<0/1> disabled=<0/1> field=<0/1>
 * status is pros::competition::get_status() (COMPETITION_DISABLED 1, AUTONOMOUS 2,
 * CONNECTED 4, SYSTEM 8 = field control rather than a switch); the flags decode it.
 */
static void logCompState(const char *mode)
{
    const unsigned status = pros::competition::get_status();
    logger->log("COMPSTATE %s status=%u connected=%d auton=%d disabled=%d field=%d", mode,
                status, (status & COMPETITION_CONNECTED) ? 1 : 0,
                (status & COMPETITION_AUTONOMOUS) ? 1 : 0,
                (status & COMPETITION_DISABLED) ? 1 : 0,
                (status & COMPETITION_SYSTEM) ? 1 : 0);
}

RamseteController *ramsete_controller;
DrivetrainController *drive_controller;

Robot *robot;

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize()
{
    // --- Diagnostic instrumentation (temporary) -----------------------------
    // Logs heap-in-use (mallinfo().uordblks) after each setup step so a post-run
    // SD log shows how far initialize() got and which step consumed memory (the
    // memory hypothesis). Higher usedHeap = more allocated.
    logger->log("=== INITIALIZE START (diagnostic build) === usedHeap=%d",
                mallinfo().uordblks);
    // Which binary this is: the link-time stamp, flushed with the next checkpoint
    logBuildStamp();
    // Which robot: tests/log_analysis picks the constants and geometry it judges by from it
    logger->log("ROBOT id=%s", Config::ROBOT_ID);

    pros::lcd::initialize();
    lv_timer_create(lcdDebugTick, 100, nullptr);
    logger->log("init: lcd::initialize done, usedHeap=%d", mallinfo().uordblks);
    logger->flush();  // persist each step before the next, so a crash pins the spot
    // pros::lcd::clear()


    left_mg.set_encoder_units_all(pros::E_MOTOR_ENCODER_COUNTS);
    right_mg.set_encoder_units_all(pros::E_MOTOR_ENCODER_COUNTS);

    if (!tareDriveEncodersBlocking(left_mg, right_mg))
    {
        // Not fatal -- odometry still works off deltas, and its implausible-delta guard
        // will absorb the tare if it lands later. But every absolute position is now
        // offset by an unknown amount, so say so rather than starting a match quietly.
        logger->logError("init: drive encoders did NOT tare within timeout; "
                         "odometry baseline offset is unknown");
    }
    logger->flush();

    // Rotation sensors default to a 20 ms data rate, so at the 10 ms odometry tick the
    // tracking wheels alternated between a stale zero and a two-tick jump (boot 989).
    left_pod.set_data_rate(5);
    right_pod.set_data_rate(5);

    imu_sensor.reset();
    // Starts sampling on its own once calibration ends
    imu_bias.start();
    logger->log("init: imu.reset issued, usedHeap=%d", mallinfo().uordblks);
    logger->flush();

    differential.initialize();
    lift.initialize();
    claw.initialize();

    logger->log("init: lift.initialize done, usedHeap=%d", mallinfo().uordblks);
    logger->flush();

    DistanceResetOdometry::DistanceSensors distance_sensors = {nullptr, back_sensor, left_sensor, right_sensor};

    // create() returns nullptr, rather than failing to compile, when the arguments match
    // no constructor. Pin the arguments below to DistanceResetOdometry's signature.
    static_assert(std::is_constructible_v<DistanceResetOdometry,
                                          pros::MotorGroup &, pros::MotorGroup &,
                                          pros::Rotation &, pros::Rotation &, pros::Imu &,
                                          DistanceResetOdometry::DistanceSensors &, bool, bool>,
                  "LocalizationManager::create arguments no longer match DistanceResetOdometry");
    auto localization = LocalizationManager::create(
        LocalizationType::DISTANCE_RESET_ODOMETRY,
        left_mg, right_mg, left_pod, right_pod, imu_sensor, distance_sensors,
        false, true
    );
    logger->log("init: localization created, usedHeap=%d", mallinfo().uordblks);
    logger->flush();

    ramsete_controller = new RamseteController(
        Config::RAMSETE_B, Config::RAMSETE_ZETA,
        Config::RAMSETE_SCALE_FACTOR);
    drive_controller = new DrivetrainController(
        Config::KS, Config::KV, Config::KA,
        Config::KP, Config::KI, Config::KD,
        Config::KS_ANGULAR, Config::KV_ANGULAR,
        Config::KA_DECEL);

    robot = new Robot(&left_mg, &right_mg, &imu_sensor, &master, drive_controller, ramsete_controller, std::move(localization), &intake, &lift, &claw, &roller_mech, &flipper, &differential);
    robot->setImuBiasEstimator(&imu_bias);
    logger->log("init: robot created, usedHeap=%d", mallinfo().uordblks);
    logger->flush();

    pros::delay(5);
    route_selector.initialize(route_name);
    logger->log("init: route selector up, selected '%s', usedHeap=%d",
                route_selector.selected().c_str(), mallinfo().uordblks);
    logger->flush();
    // trajectory.loadFromVector();
    // if (trajectory.empty())
    // {
    //     logger->log("Error: Route file is empty or could not be opened.");
    //     return;
    // }

    logger->log("Robot initialized");
    logger->flush();
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {
    logCompState("disabled");
    lift.stop();
    intake.set_state(0);
    // The run is over (its task was deleted): measure the bias again while the robot sits
    imu_bias.resume();
    // Back to the route picker between runs (opcontrol hides it).
    route_selector.show();
    // The autonomous task was just deleted with its last ticks still queued: put them and
    // the COMPSTATE line on the card now, in case the robot is switched off next.
    // Bounded (~500 ms) and never under an SdLock here.
    logger->flush();
}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize()
{
    logCompState("competition_initialize");
    route_selector.show();
}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
void autonomous()
{
    logCompState("autonomous");
    // The score macro's release step times out in auton instead of waiting for a driver
    claw.set_auton(true);
    logger->log("Program type: %s", program_type.c_str());

    if (program_type == "autonomous")
    {
        logger->log("Starting autonomous");

        if (trajectories.size() == 0){
            // Runs whatever the brain-screen selector has loaded; a selection made
            // during the run is picked up after it.
            if (route_selector.prepareForRun())
            {
                robot->followTrajectory(trajectory, testStartOffset(route_selector.loaded(), trajectory));
            }
            route_selector.finishRun();
        } else {
            robot->followTrajectories(trajectories);
        }
        imu_bias.resume();
    }
    left_mg.set_brake_mode_all(MOTOR_BRAKE_BRAKE);
    right_mg.set_brake_mode_all(MOTOR_BRAKE_BRAKE);
}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */
void opcontrol()
{
    logCompState("opcontrol");
    double drivetrain_slow = 0.5;
    // Uncover the LLEMU debug lines the loop below prints to.
    route_selector.hide();
    claw.set_auton(false);
    left_mg.set_brake_mode_all(MOTOR_BRAKE_COAST);
    right_mg.set_brake_mode_all(MOTOR_BRAKE_COAST);
    if (DRIVER_ODOMETRY && robot)
        robot->resetLocalization(Pose(0.0, 0.0, 0.0));
    long long count = 0;
    int intake_state = 0;
    int intake_pressed_dur = 0;
    bool intaking = false;

    uint32_t last_loop_ms = pros::millis();
    uint32_t worst_period_ms = 0;
    uint32_t worst_work_ms = 0;
    logger->log("=== OPCONTROL START (diagnostic build) === usedHeap=%d",
                mallinfo().uordblks);

    while (true)
    {
        uint32_t iter_start = pros::millis();
        uint32_t period = iter_start - last_loop_ms;
        last_loop_ms = iter_start;
        if (period > worst_period_ms)
            worst_period_ms = period;
        // Check to see if anything is blocking
        if (period > 30)
            logger->log("LOOP STALL: period=%u ms at count=%lld usedHeap=%d",
                        period, count, mallinfo().uordblks);

        if (count % 25 == 0)
        {
            logger->log("hb count=%lld usedHeap=%d worstPeriod=%u worstWork=%u",
                        count, mallinfo().uordblks,
                        worst_period_ms, worst_work_ms);
            worst_period_ms = 0;
            worst_work_ms = 0;
        }

        if (robot)
            robot->logDriveHealth("driver");

        // Update the LCD at ~4 Hz
        if (count % 25 == 0)
        {
            lcdDebugPrint(0, "count: %lld", count);
            lcdDebugPrint(1, "Lift %s %.1f deg -> %.1f", Lift::state_name(lift.state()),
                          lift.get_position(), lift.target());
            lcdDebugPrint(2, "Lift vel %.0f deg/s  %d mV", lift.get_velocity(), lift.last_mv());
            lcdDebugPrint(3, "Diff %s  intake st=%d  flipper %s",
                          Differential::owner_name(differential.owner()), intake.get_state(),
                          flipper.is_out() ? "OUT" : "in");
            lcdDebugPrint(4, "pods L %.1f R %.1f deg", left_pod.get_position() / 100.0,
                          right_pod.get_position() / 100.0);
            if (DRIVER_ODOMETRY && robot)
            {
                const Pose p = robot->getCurrentPosition();
                lcdDebugPrint(7, "pose x %.2f y %.2f th %.1f deg (LEFT zeroes)", p.x, p.y,
                              p.theta * 180.0 / M_PI);
            }
            lcdDebugPrint(5, "dist L %d B %d R %d mm", left_distance_sensor.get_distance(),
                          back_distance_sensor.get_distance(), right_distance_sensor.get_distance());
            lcdDebugPrint(6, "Claw %s %s  clamp %d  tower %d mm", Claw::state_name(claw.state()),
                          claw.is_closed() ? "CLOSED" : "OPEN", claw.clamp_mm(), claw.tower_mm());
        }
        ++count;
        if (DRIVER_ODOMETRY && robot)
        {
            if (master.get_digital_new_press(DIGITAL_LEFT))
                robot->resetLocalization(Pose(0.0, 0.0, 0.0));
            robot->updateLocalization();
        }
        left_mg.move(master.get_analog(ANALOG_LEFT_Y));
        right_mg.move(master.get_analog(ANALOG_RIGHT_Y));

        // ------------- INTAKE: R1 tap toggles intake, R1 hold outtakes -------------
        if (master.get_digital(DIGITAL_R1))
        {
            intake_pressed_dur += 10;
            if (intake_pressed_dur >= 300)
                intake_state = 2; // held long enough -> outtake
        }
        else
        {
            if (intake_pressed_dur > 0 && intake_pressed_dur < 300)
                intaking = !intaking; // it was a tap -> flip the toggle
            // On any release (tap or after a hold) settle back to the toggle state.
            if (intake_pressed_dur > 0)
                intake_state = intaking ? 1 : 0;
            intake_pressed_dur = 0;
        }
        intake.set_state(intake_state);

        // ------------- LIFT: L1 hold = up, L2 hold = down, holds on release -------------
        // Either one takes the lift back from a running score macro.
        if (master.get_digital(DIGITAL_L1))
        {
            claw.cancel();
            lift.move_up();
        }
        else if (master.get_digital(DIGITAL_L2))
        {
            claw.cancel();
            lift.move_down();
        }

        // UP: lift banding sweep (Lift::sweep; tools/lift_banding/from_logs.py reads it).
        // L1 / L2 end it.
        if (master.get_digital_new_press(DIGITAL_UP))
        {
            claw.cancel();
            lift.sweep();
        }

        // The lift has the differential (moving, holding, or a button held): the intake
        // can't run, so clear its toggle rather than have it start again underneath the
        // driver once the lift is back on the bottom
        if (lift.wants_motors() && intake_state != 0)
        {
            intaking = false;
            intake_state = 0;
            intake.set_state(0);
        }

        // ------------- CLAW: R2 toggles (overrides the auto-clamp), DOWN scores -------------
        if (master.get_digital_new_press(DIGITAL_R2))
            claw.toggle();
        if (master.get_digital_new_press(DIGITAL_DOWN))
            claw.score();

        // ------------- Y: roller half turn, B: flipper -------------
        if (master.get_digital_new_press(DIGITAL_Y))
            roller_mech.half_turn();
        if (master.get_digital_new_press(DIGITAL_B))
            flipper.fire();

        // Order matters: the claw's score macro commands the lift, the lift claims or
        // releases the differential, the intake drives it only if released, and the
        // differential finishes a roller turn and logs
        claw.update();
        lift.update();
        intake.update();
        differential.update();
        flipper.update();

        // Work time this iteration (excludes the 10 ms sleep)
        uint32_t work_ms = pros::millis() - iter_start;
        if (work_ms > worst_work_ms)
            worst_work_ms = work_ms;

        pros::delay(10);
    }
}
