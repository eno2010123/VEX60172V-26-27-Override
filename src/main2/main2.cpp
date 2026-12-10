#include "main.h"
#include "lemlib/api.hpp"
#include <atomic>
#include <cmath>

pros::Controller master(pros::E_CONTROLLER_MASTER);
pros::MotorGroup left_motors({12, -11}, pros::MotorGearset::blue);
pros::MotorGroup right_motors({-19, 20}, pros::MotorGearset::blue);
pros::MotorGroup dr4b_motors({-1, 9}, pros::MotorGearset::red);
pros::Optical color_sensor(7);
pros::Motor color_motor(8);
pros::Distance distance_sensor(3);
// The 5.5W motor has no cartridge color/gearset to configure.
pros::Motor claw_motor(10);

// The IMU needs its own smart-port slot; keep it off the optical sensor's port.
pros::Imu imu(5);
pros::adi::Encoder vertical_encoder('C', 'D', true);

lemlib::TrackingWheel vertical_tracking_wheel(&vertical_encoder, lemlib::Omniwheel::NEW_325, -2.5);

lemlib::OdomSensors sensors(
    &vertical_tracking_wheel,
    nullptr,
    nullptr,
    nullptr,
    &imu
);

lemlib::ExpoDriveCurve throttle_curve(3, 10, 1.019);
lemlib::ExpoDriveCurve steer_curve(3, 10, 1.019);

// LemLib chassis PID starting settings: distance control, then heading control.
// Tune these gains on the robot; good values depend on its drivetrain and tracking.
lemlib::ControllerSettings lateral_controller(10, 0, 3, 3, 1, 100, 3, 500, 20);
lemlib::ControllerSettings angular_controller(2, 0, 10, 3, 1, 100, 3, 500, 0);

lemlib::Drivetrain drivetrain(&left_motors, &right_motors, 10, lemlib::Omniwheel::NEW_325, 600, 2);

lemlib::Chassis chassis(
    drivetrain,
    lateral_controller,
    angular_controller,
    sensors,
    &throttle_curve,
    &steer_curve
);

constexpr int clawOpenPower = 64;
constexpr int distanceTriggeredClawPower = -127;
constexpr int clawTriggerDistanceMm = 50;
constexpr uint32_t clawOpenDurationMs = 500;
std::atomic<int> screenDistanceMm{9999};
std::atomic<bool> screenAutoClaw{false};

void drawMiniField(const lemlib::Pose& pose) {
    constexpr int fieldLeft = 20;
    constexpr int fieldTop = 25;
    constexpr int fieldRight = 210;
    constexpr int fieldBottom = 215;
    constexpr double pixelsPerInch = 190.0 / 144.0;
    constexpr double pi = 3.14159265358979323846;

    pros::screen::set_eraser(pros::Color::black);
    pros::screen::erase();

    pros::screen::set_pen(pros::Color::dark_green);
    pros::screen::fill_rect(fieldLeft, fieldTop, fieldRight, fieldBottom);
    pros::screen::set_pen(pros::Color::white);
    pros::screen::draw_rect(fieldLeft, fieldTop, fieldRight, fieldBottom);
    pros::screen::draw_line(115, fieldTop, 115, fieldBottom);
    pros::screen::draw_line(fieldLeft, 120, fieldRight, 120);
    pros::screen::draw_circle(115, 120, 14);

    int robotX = static_cast<int>(115 + pose.x * pixelsPerInch);
    int robotY = static_cast<int>(120 - pose.y * pixelsPerInch);
    if (robotX < fieldLeft + 8) robotX = fieldLeft + 8;
    if (robotX > fieldRight - 8) robotX = fieldRight - 8;
    if (robotY < fieldTop + 8) robotY = fieldTop + 8;
    if (robotY > fieldBottom - 8) robotY = fieldBottom - 8;

    pros::screen::set_pen(pros::Color::blue);
    pros::screen::fill_rect(robotX - 7, robotY - 7, robotX + 7, robotY + 7);
    double heading = pose.theta * pi / 180.0;
    pros::screen::set_pen(pros::Color::yellow);
    pros::screen::draw_line(
        robotX,
        robotY,
        static_cast<int>(robotX + std::sin(heading) * 13),
        static_cast<int>(robotY - std::cos(heading) * 13)
    );

    pros::screen::set_pen(pros::Color::white);
    pros::screen::print(pros::E_TEXT_MEDIUM, 235, 35, "MINI FIELD");
    pros::screen::print(pros::E_TEXT_SMALL, 235, 70, "X: %.1f in", pose.x);
    pros::screen::print(pros::E_TEXT_SMALL, 235, 95, "Y: %.1f in", pose.y);
    pros::screen::print(pros::E_TEXT_SMALL, 235, 120, "H: %.1f deg", pose.theta);

    int distanceMm = screenDistanceMm.load();
    if (distanceMm == PROS_ERR) {
        pros::screen::print(pros::E_TEXT_SMALL, 235, 155, "Distance: ERROR");
    } else if (distanceMm == 9999) {
        pros::screen::print(pros::E_TEXT_SMALL, 235, 155, "Distance: none");
    } else {
        pros::screen::print(pros::E_TEXT_SMALL, 235, 155, "Distance: %d mm", distanceMm);
    }
    pros::screen::print(
        pros::E_TEXT_SMALL,
        235,
        180,
        "Claw: %s",
        screenAutoClaw.load() ? "AUTO" : "WAIT"
    );
}

void initialize() {
    dr4b_motors.tare_position();
    claw_motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    left_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    right_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    color_sensor.set_led_pwm(100);

    // Needed for odometry. Robot must sit still while it runs.
    // If the IMU isn't plugged in yet, comment this line out.
    chassis.calibrate();

    // Draws a top-down field and follows the robot's odometry pose.
    pros::Task screen_task([]() {
        while (true) {
            lemlib::Pose pose = chassis.getPose();
            drawMiniField(pose);
            pros::delay(100);
        }
    });
}

void disabled() {}

void competition_initialize() {}

void autonomous() {
    constexpr int driveMaxSpeed = 64;

    // Start at the right wall with the front touching it and facing outward.
    // The tracking center is about 9 inches behind the front of the robot.
    chassis.setPose(61.2, 0, 90);
    chassis.moveToPoint(0, 0, 5000, {.forwards = false, .maxSpeed = driveMaxSpeed}, false);

    left_motors.move(0);
    right_motors.move(0);
}

void opcontrol() {
    bool clawTargetTriggered = false;
    bool autoOpeningClaw = false;
    uint32_t clawOpenStart = 0;

    while (true) {
        int proximity = color_sensor.get_proximity();
        double hue = color_sensor.get_hue();
        bool yellow_detected = proximity > 100 && hue >= 40 && hue <= 70;
        int distanceMm = distance_sensor.get();
        screenDistanceMm.store(distanceMm);

        if (distanceMm == 9999 || (distanceMm > clawTriggerDistanceMm && distanceMm != PROS_ERR)) {
            clawTargetTriggered = false;
        }
        if (!clawTargetTriggered && distanceMm > 0 && distanceMm <= clawTriggerDistanceMm) {
            clawTargetTriggered = true;
            autoOpeningClaw = true;
            clawOpenStart = pros::millis();
        }
        screenAutoClaw.store(autoOpeningClaw);

        color_motor.move(yellow_detected ? 127 : 0);

        int forward = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int turn = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        chassis.arcade(forward, turn);

        if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            dr4b_motors.move(127);
        } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
            dr4b_motors.move(-127);
        } else {
            dr4b_motors.move(0);
        }

        if (master.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
            claw_motor.move(64);
        } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_A)) {
            claw_motor.move(-64);
        } else if (autoOpeningClaw && pros::millis() - clawOpenStart < clawOpenDurationMs) {
            claw_motor.move(distanceTriggeredClawPower);
        } else {
            autoOpeningClaw = false;
            claw_motor.move(0);
        }

        dr4b_motors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
        pros::delay(20);
    }
}