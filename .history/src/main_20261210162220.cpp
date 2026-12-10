#include "main.h"
#include <cmath>
#include <cstdint>

pros::Controller master(pros::E_CONTROLLER_MASTER);

pros::MotorGroup left_motors({12, -11}, pros::MotorGearset::blue);
pros::MotorGroup right_motors({19, -20}, pros::MotorGearset::blue);
pros::MotorGroup dr4b_motors({-1, 9}, pros::MotorGearset::red);
pros::Optical color_sensor(7);

pros::Motor color_motor(8);
// The 5.5W motor has no cartridge color/gearset to configure.
pros::Motor claw_motor(10);

// Claw (manual only): positive power = open, negative = close.
constexpr int clawOpenPower = 64;

constexpr double driveWheelDiameterInches = 3.25;
// Set this to motor-shaft rotations per wheel rotation if the drive is geared.
constexpr double driveMotorRevsPerWheelRev = 1.0;
constexpr double drivePositionToleranceDegrees = 5.0;

// Blocking encoder-based straight drive; false means a command failed or timed out.
bool driveInches(double inches, std::int32_t velocityRpm = 200, std::uint32_t timeoutMs = 5000) {
    if (!std::isfinite(inches) || velocityRpm <= 0 || velocityRpm > 600 || timeoutMs == 0) {
        return false;
    }
    if (inches == 0.0) return true;

    constexpr double pi = 3.14159265358979323846;
    const double targetDegrees =
        inches * 360.0 * driveMotorRevsPerWheelRev / (pi * driveWheelDiameterInches);
    const double rightTargetDegrees = -targetDegrees;
    const double leftStart = left_motors.get_position();
    const double rightStart = right_motors.get_position();
    if (!std::isfinite(leftStart) || !std::isfinite(rightStart)) return false;

    const std::int32_t leftResult = left_motors.move_relative(targetDegrees, velocityRpm);
    const std::int32_t rightResult = right_motors.move_relative(rightTargetDegrees, velocityRpm);
    if (leftResult != 1 || rightResult != 1) {
        left_motors.move(0);
        right_motors.move(0);
        return false;
    }

    const std::uint32_t startTime = pros::millis();
    while (pros::millis() - startTime < timeoutMs) {
        const double leftPosition = left_motors.get_position();
        const double rightPosition = right_motors.get_position();
        if (!std::isfinite(leftPosition) || !std::isfinite(rightPosition)) {
            left_motors.move(0);
            right_motors.move(0);
            return false;
        }

        const double leftTravel = leftPosition - leftStart;
        const double rightTravel = rightPosition - rightStart;
        if (std::fabs(targetDegrees - leftTravel) <= drivePositionToleranceDegrees &&
            std::fabs(rightTargetDegrees - rightTravel) <= drivePositionToleranceDegrees) {
            return true;
        }
        pros::delay(10);
    }

    left_motors.move(0);
    right_motors.move(0);
    return false;
}

void initialize() {
dr4b_motors.tare_position();
dr4b_motors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
claw_motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
color_sensor.set_led_pwm(100);
}

void disabled() {
left_motors.move_velocity(0);
right_motors.move_velocity(0);
dr4b_motors.move_velocity(0);
claw_motor.move(0);
color_motor.move(0);
}

void competition_initialize() {}

void autonomous() {

driveInches(24.0, 200, 5000);

}

void opcontrol() {
while (true) {
int proximity = color_sensor.get_proximity();
double hue = color_sensor.get_hue();
bool yellow_detected = proximity > 100 && hue >= 40 && hue <= 70;

color_motor.move(yellow_detected ? 127 : 0);

int forward = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
int turn = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
int left_power = forward + turn;
int right_power = forward - turn;

if (left_power > 127) left_power = 127;
if (left_power < -127) left_power = -127;
if (right_power > 127) right_power = 127;
if (right_power < -127) right_power = -127;

left_motors.move(left_power);
right_motors.move(right_power);

if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
dr4b_motors.move(127);
} else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
dr4b_motors.move(-127);
} else {
dr4b_motors.move(0);
}

// Manual claw only (no distance sensor, so it never opens by itself).
if (master.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
claw_motor.move(clawOpenPower);
} else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_A)) {
claw_motor.move(-clawOpenPower);
} else {
claw_motor.move(0);
}

pros::delay(20);
}
}