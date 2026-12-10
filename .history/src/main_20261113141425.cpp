


#include "main.h"
#include "lemlib/api.hpp"

void on_center_button() {
    static bool pressed = false;
    pressed = !pressed;
    if (pressed) {
        pros::lcd::set_text(3, "I was pressed!");
    } else {
        pros::lcd::clear_line(3);
    }
}

pros::Controller master(pros::E_CONTROLLER_MASTER);

pros::MotorGroup left_motors({-1, 2}, pros::MotorGearset::blue);
pros::MotorGroup right_motors({10, -9}, pros::MotorGearset::blue);
pros::MotorGroup dr4b_motors({-11, 21}, pros::MotorGearset::red);
pros::Optical color_sensor(7);
pros::Motor color_motor(8);
pros::Distance distance_sensor(3);
// The 5.5W motor has no cartridge color/gearset to configure.
pros::Motor claw_motor(20);

// The IMU needs its own smart-port slot; keep it off the optical sensor's port.
pros::Imu imu(12);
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
constexpr int distanceTriggeredClawPower = -clawOpenPower;
constexpr int clawTriggerDistanceMm = 100;
constexpr uint32_t clawOpenDurationMs = 500;

void checkAutonomousClawDistance(bool& triggered) {
    if (triggered) return;

    int distanceMm = distance_sensor.get();
    if (distanceMm > 0 && distanceMm <= clawTriggerDistanceMm) {
        claw_motor.move(distanceTriggeredClawPower);
        pros::delay(clawOpenDurationMs);
        claw_motor.move(0);
        triggered = true;
    }
}

void waitForMotionAndCheckClaw(bool& triggered) {
    while (chassis.isInMotion()) {
        checkAutonomousClawDistance(triggered);
        pros::delay(20);
    }
    checkAutonomousClawDistance(triggered);
    chassis.waitUntilDone();
}

void initialize() {
    dr4b_motors.tare_position();
    claw_motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    pros::lcd::initialize();
    color_sensor.set_led_pwm(100);
    
    pros::lcd::register_btn1_cb(on_center_button);

    // Needed for odometry. Robot must sit still while it runs.
    // If the IMU isn't plugged in yet, comment this line out.
    chassis.calibrate();

    // Shows X, Y, heading on the Brain screen
    pros::Task screen_task([]() {
        while (true) {
            lemlib::Pose pose = chassis.getPose();
            pros::lcd::print(3, "X: %.1f", pose.x);
            pros::lcd::print(4, "Y: %.1f", pose.y);
            pros::lcd::print(5, "H: %.1f", pose.theta);
            pros::delay(50);
        }
    });
}

void disabled() {}

void competition_initialize() {}

void autonomous() {
    constexpr int driveMaxSpeed = 64;
    constexpr int dr4bVelocity = 50;
    bool clawOpenedByDistance = false;

    // Start position: x = 0, y = 0, facing heading 0 (forward)
    chassis.setPose(0, 0, 0);

    claw_motor.move(-clawOpenPower);
    pros::delay(300);
    dr4b_motors.move_absolute(2000, dr4bVelocity);
    chassis.moveToPoint(0, 23, 3000, {.maxSpeed = driveMaxSpeed}, true);
    waitForMotionAndCheckClaw(clawOpenedByDistance);
    dr4b_motors.move_absolute(0, dr4bVelocity);
    chassis.turnToHeading(-90, 3000, {.maxSpeed = driveMaxSpeed}, true);
    waitForMotionAndCheckClaw(clawOpenedByDistance);
    chassis.moveToPoint(23.54, 23, 3000, {.maxSpeed = driveMaxSpeed}, true);
    waitForMotionAndCheckClaw(clawOpenedByDistance);
    // Drive to the scoring position while holding the cup.
  
   pros::delay(1500);
     
    chassis.moveToPoint(0, -24, 3000, {.maxSpeed = driveMaxSpeed}, true);
    waitForMotionAndCheckClaw(clawOpenedByDistance);
    dr4b_motors.move_absolute(0, dr4bVelocity);
    // Eject the cup from the claw.
    claw_motor.move(clawOpenPower);
    pros::delay(clawOpenDurationMs);
    claw_motor.move(0);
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

        if (distanceMm == PROS_ERR) {
            pros::lcd::print(6, "Distance: ERROR");
        } else if (distanceMm == 9999) {
            pros::lcd::print(6, "Distance: none");
        } else {
            pros::lcd::print(6, "Distance: %d mm", distanceMm);
        }

        if (distanceMm == 9999 || (distanceMm > clawTriggerDistanceMm && distanceMm < PROS_ERR)) {
            clawTargetTriggered = false;
        }
        if (!clawTargetTriggered && distanceMm > 0 && distanceMm <= clawTriggerDistanceMm) {
            clawTargetTriggered = true;
            autoOpeningClaw = true;
            clawOpenStart = pros::millis();
        }
        pros::lcd::print(7, "Claw: %s", autoOpeningClaw ? "AUTO" : "WAIT");

        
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

        if (master.get_digital(pros::E_CONTROLLER_DIGITAL_A)) {
            claw_motor.move(64);
        } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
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
