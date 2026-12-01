#include "main.h"
#include "configs.h"
#include "pros/llemu.hpp"
#include "pros/rtos.hpp"
#include <cmath>
/**
 * A callback function for LLEMU's center button.
 *
 * When this callback is fired, it will toggle line 2 of the LCD text between
 * "I was pressed!" and nothing.
 */
void on_center_button() {
	static bool pressed = false;
	pressed = !pressed;
	if (pressed) {
		pros::lcd::set_text(2, "I was pressed!");
	} else {
		pros::lcd::clear_line(2);
	}
}

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
    printf("hello from the robot!\n");
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors
    // print position to brain screen
    pros::Task screen_task([&]() {
        while (true) {
            // print robot location to the brain screen
            pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
            // delay to save resources
            //printf("X: %.2f  Y: %.2f  Theta: %.2f\n", chassis.getPose().x, chassis.getPose().y, chassis.getPose().theta);
            pros::delay(100);
        }
    });
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {}

/**
 * Drives toward a pin, slowing down as the distance sensor gets closer,
 * then stops and closes the claw.
 *
 * targetHeading: heading (degrees) to hold while driving
 * targetDist:    distance (mm) at which to stop and close the claw
 * timeout:       give up after this many ms
 */
void grabPin(double targetHeading, double targetDist = 60, int timeout = 1500) {
    const double kP = 0.4;          // speed per mm of distance left
    const double kD = 1;           // damps the speed if closing in too fast
    const double maxSpeed = 20;      // speed when the pin is far away
    const double minSpeed = 10;      // lowest speed, so the robot doesn't stall
    const double headingKP = 2.0;    // keeps the robot driving straight

    double prevError = 0;
    bool first = true;
    int start = pros::millis();
    while (pros::millis() - start < timeout) {
        int d = distance_sensor.get();          // mm (9999 if nothing seen)
        if (d <= 0 || d > 600) d = 600;         // nothing seen yet: treat as far away

        double error = d - targetDist;
        if (error <= 0) break;                  // reached the pin

        double derivative = first ? 0 : error - prevError;
        prevError = error;
        first = false;

        double speed = kP * error + kD * derivative;
        if (speed > maxSpeed) speed = maxSpeed;
        if (speed < minSpeed) speed = minSpeed;

        double turn = headingKP * (targetHeading - chassis.getPose().theta);

        left_motor_group.move(speed + turn);
        right_motor_group.move(speed - turn);
        pros::delay(10);
    }
    // Stop the drive before closing the claw so the pin isn't pushed over
    left_motor_group.brake();
    right_motor_group.brake();
    claw.set_value(false); // close the claw
    pros::delay(300);      
    slide.move_absolute(360, 127); // lift the pin
                         // let the claw grip
}

/**
 * Moves the slide to target_degrees with a PID loop. Does not use the limit
 * switch or reset the encoder, so the target is measured from wherever the
 * slide was last zeroed. Blocks until settled or timed out.
 *
 * target_degrees: slide motor position (degrees) to end at
 * timeout:        give up after this many ms
 */
void moveSlide(double target_degrees, int timeout = 800) {
    const double kP = 1.5;
    const double kI = 0.002;
    const double kD = 1.0;
    const double integralRange = 50;  // only build integral when within this many degrees
    const double tolerance = 5;       // degrees counted as "there"
    const int settleTime = 100;       // ms it must stay within tolerance
    const double maxSpeed = 127;

    double integral = 0;
    double prevError = target_degrees - slide.get_position();
    int settledSince = -1;
    int start = pros::millis();
    while (pros::millis() - start < timeout) {
        double error = target_degrees - slide.get_position();

        // integral only near the target, reset when crossing it (anti-windup)
        if (std::fabs(error) < integralRange) integral += error;
        else integral = 0;
        if ((error > 0) != (prevError > 0)) integral = 0;

        double derivative = error - prevError;
        prevError = error;

        double output = kP * error + kI * integral + kD * derivative;
        if (output > maxSpeed) output = maxSpeed;
        if (output < -maxSpeed) output = -maxSpeed;
        slide.move(output);

        // exit once it has stayed within tolerance long enough
        if (std::fabs(error) < tolerance) {
            if (settledSince < 0) settledSince = pros::millis();
            else if (pros::millis() - settledSince >= settleTime) break;
        } else {
            settledSince = -1;
        }
        pros::delay(10);
    }
    slide.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    slide.brake();                   // hold position
}

/**
 * Drives the slide down until it hits the limit switch, resets the slide
 * encoder to 0 there, then uses a PID loop to move to target_degrees.
 *
 * target_degrees: slide motor position (degrees) to end at, measured from the bottom
 * timeout:        give up on the PID move after this many ms
 */
void homeSlide(double target_degrees, int timeout = 2000) {
    // ---- 1. Move down until the limit switch is pressed ----
    const int homingSpeed = -50;     // negative = down
    const int homingTimeout = 3000;  // safety: stop if the switch is never hit
    int start = pros::millis();
    while (!limit_switch.get_value() && pros::millis() - start < homingTimeout) {
        slide.move(homingSpeed);
        pros::delay(10);
    }
    slide.brake();
    pros::delay(50);                 // let the slide settle on the switch

    // ---- 2. Reset the position at the bottom ----
    slide.tare_position();

    // ---- 3. PID to the target ----
    moveSlide(target_degrees, timeout);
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
void autonomous() {
    //set position to x:0, y:0, heading:0
    
    /*toggling*/
    slide.tare_position();
    chassis.setPose(0, 0, 0);
    //slide.move_absolute(1.25*360,127);
    // moveSlide(400);
    // moveSlide(1000);
    // pros::lcd::print(4,"Motor Pos: %f", slide.get_position());
    // return;
    //set the current position of the slide to 0
    
    // claw.set_value(true);
    // chassis.moveToPoint(0, 10, 1000);
    // chassis.waitUntilDone();
    // pros::delay(200);
    // grabPin(0, 40,1500);
    // return;

    slide.move_absolute(500, 127);
    //first toggle
    chassis.turnToHeading(-40, 600);
    chassis.waitUntilDone();

    chassis.setPose(0, 0, 0);
    chassis.waitUntilDone();
    
    chassis.moveToPoint(0, 2, 200);
    chassis.waitUntilDone();
    //second toggle
    chassis.moveToPoint(0, -10, 270,{.forwards=false,.minSpeed=127});
    chassis.waitUntilDone();
    
    chassis.moveToPoint(0, 2, 300);
    chassis.moveToPoint(0, -10, 270,{.forwards=false,.minSpeed=127});
    
    /*going to red goal to score preload*/
    // No minSpeed, so the robot fully settles at the pose instead of exiting while still moving
    chassis.moveToPose(23, 14.5, 90, 1500, {.lead = 0.32,.maxSpeed=70});
    chassis.waitUntilDone();
    
    // // Square up to 90 degrees so the push below is straight
    // chassis.turnToHeading(90, 250);
    // chassis.waitUntilDone();

    // // Push straight into the goal: aim at the current y so the robot drives along
    // // its heading instead of turning toward (19, 15). Slower speed = repeatable stop.
    // chassis.moveToPoint(25, chassis.getPose().y, 200);
    // chassis.waitUntilDone();
    printf("X at goal: %f\n", chassis.getPose().x); // x
    printf("Y at goal: %f\n", chassis.getPose().y);
    chassis.setPose(17.3, 14.8,chassis.getPose().theta); // reset position to the center of the goal
    chassis.waitUntilDone();
    
    //scoring preload
    slide.move_absolute(0, 127);
    pros::delay(150);

    claw.set_value(true);
    pros::delay(100);
    
    //backing out of red goal after scoring preload
    chassis.moveToPoint(10, 15, 1500,{.forwards = false,.minSpeed=10});
    chassis.waitUntilDone();
    
    /*first ground pin*/
    // Face the pin. From (0, 15) to (17.4, 42.08) the heading is about 32.7°, not 37.8°
    chassis.turnToHeading(37, 500);
    chassis.waitUntilDone();
    moveSlide(400);
    // Drive fast to a point about 6" before the pin
    chassis.moveToPoint(19.45, 32.1,1000,{.maxSpeed=60});//20,29
    chassis.waitUntilDone();
    
    grabPin(chassis.getPose().theta, 40, 500);
    
    claw.set_value(false);
    pros::delay(150);
    
    // Drive toward the first ground pin, slowing down as the distance sensor gets closer
    //grabPin(37,50,1000);
    
    // Only lift once the pin is gripped
    slide.move_absolute(3*360,127);
    pros::lcd::print(4,"finished");
    
    
    chassis.moveToPoint(26, 34, 700);

    //scoring first ground pin
    chassis.turnToHeading(180, 600);
    chassis.waitUntilDone();

    chassis.moveToPoint(26, 22, 800);
    chassis.waitUntilDone();
    printf("X at goal 1: %f\n", chassis.getPose().x); // x
    printf("Y at goal 1: %f\n", chassis.getPose().y);

    slide.move_absolute(0, 80);
    pros::delay(300);
    claw.set_value(true);
    return;
    /*second ground pin*/
    pros::delay(100);
    //chassis.setPose(25.5,27.7,chassis.getPose().theta);
    chassis.waitUntilDone();
    

    // chassis.turnToHeading(180, 1000,{.maxSpeed=50});
    // chassis.waitUntilDone();

    //heading to second ground pin
    chassis.moveToPose(26, 36, 180, 900,{.forwards=false});
    chassis.waitUntilDone();
    
    
    chassis.turnToPoint(43.7, 22.8, 700);
    chassis.waitUntilDone();

    chassis.moveToPoint(43.7, 22.8, 1000,{.maxSpeed=60});
    chassis.waitUntilDone();
    
    
    //grabPin(133, 55, 500);
    claw.set_value(false);
    pros::delay(200);
    // Only lift once the pin is gripped
    slide.move_absolute(2.5*360, 127);

    //grabbing second ground pin
    //grabPin(120, 60, 1500);
    chassis.moveToPoint(50, 15, 1000);
    chassis.waitUntilDone();
    
    slide.move_absolute(4*360, 127);

    chassis.turnToHeading(270, 700);
    chassis.waitUntilDone();
    
    //going to goal
    chassis.moveToPoint(36, 15, 1200);
    chassis.waitUntilDone();
    
    // chassis.setPose(40, 13, chassis.getPose().theta);
    // chassis.waitUntilDone();
    printf("X at goal 2.0: %f\n", chassis.getPose().x); // x
    printf("Y at goal 2.0: %f\n", chassis.getPose().y);
    //scoring second ground pin
    slide.move_absolute(1*360, 110);
    pros::delay(400);
    claw.set_value(true);
    pros::delay(100);
    chassis.waitUntilDone();

    chassis.setPose(36, 15.4, chassis.getPose().theta);
    chassis.waitUntilDone();
    
    //return here for 15second auto!!!

    /*loader first pin*/
    //going towards loader to grab first pin
    chassis.moveToPoint(64, 15, 1700,{.forwards=false});
    chassis.waitUntilDone();
    
    
    slide.move_absolute(0, 127);
    chassis.turnToHeading(178, 800);
    chassis.waitUntilDone();
    
    //alligning with loader and grabbing first pin from loader
    chassis.moveToPoint(64, -1, 700,{.maxSpeed=90});
    chassis.waitUntilDone();

    claw.set_value(false);
    pros::delay(400);
    slide.move_absolute(0.6*360, 70);
    pros::delay(200);
    //allign with red goal to score first loader pin
    chassis.moveToPoint(64, 15, 800,{.forwards=false});
    chassis.waitUntilDone();

    slide.move_absolute(5.5*360, 127);
    pros::delay(300);

    //turn to face red goal to score first loader pin
    chassis.turnToHeading(270, 1000,{.maxSpeed=50});
    chassis.waitUntilDone();

    //scoring first loader pin
    chassis.moveToPoint(35, 15, 1400,{.maxSpeed=60});
    chassis.waitUntilDone();

    // chassis.setPose(40, 13, chassis.getPose().theta);
    // chassis.waitUntilDone();
    printf("X at goal 2.1: %f\n", chassis.getPose().x); // x
    printf("Y at goal 2.1: %f\n", chassis.getPose().y);
    slide.move_absolute(3*360, 100);
    pros::delay(500);
    claw.set_value(true);
    pros::delay(100);
    chassis.waitUntilDone();

    chassis.setPose(36, 15.4, chassis.getPose().theta);
    chassis.waitUntilDone();
    /*loader second pin*/
    //going towards loader to grab first pin
    chassis.moveToPoint(64, 15, 1700,{.forwards=false});
    chassis.waitUntilDone();
    
    
    slide.move_absolute(0, 127);
    chassis.turnToHeading(178, 800);
    chassis.waitUntilDone();
    
    //alligning with loader and grabbing second pin from loader
    chassis.moveToPoint(64, 0, 700,{.maxSpeed=90});
    chassis.waitUntilDone();

    claw.set_value(false);
    pros::delay(400);
    slide.move_absolute(0.6*360, 70);
    pros::delay(200);
    //allign with red goal to score second loader pin
    chassis.moveToPoint(64, 15, 900,{.forwards=false});
    chassis.waitUntilDone();

    slide.move_absolute(6.5*360, 127);
    pros::delay(400);

    //turn to face red goal to score second loader pin
    chassis.turnToHeading(270, 1000,{.maxSpeed=50});
    chassis.waitUntilDone();

    //scoring second loader pin
    chassis.moveToPoint(35, 15.5, 1400,{.maxSpeed=60});
    chassis.waitUntilDone();

    // chassis.setPose(40, 13, chassis.getPose().theta);
    // chassis.waitUntilDone();
    printf("X at goal 2.2: %f\n", chassis.getPose().x); // x
    printf("Y at goal 2.2: %f\n", chassis.getPose().y);
    slide.move_absolute(4.5*360, 100);
    pros::delay(400);
    claw.set_value(true);
    pros::delay(100);
    chassis.waitUntilDone();
    
    chassis.setPose(36, 15.4, chassis.getPose().theta);
    chassis.waitUntilDone();
    /*loader singular pin to score on second goal*/
    //going towards loader to grab singular pin
    chassis.moveToPose(64, 13, 270, 1500,{.forwards=false});
    chassis.waitUntilDone();
    
    
    slide.move_absolute(0, 127);
    chassis.turnToHeading(180, 1000,{.maxSpeed=50});
    chassis.waitUntilDone();

    //alligning with loader and grabbing singular pin from loader
    chassis.moveToPoint(63, -1, 700,{.maxSpeed=90});
    chassis.waitUntilDone();

    
    claw.set_value(false);
    pros::delay(400);

    //allign with red goal to score singular loader pin
    chassis.moveToPoint(63, 10, 1000,{.forwards=false});
    chassis.waitUntilDone();
    slide.move_absolute(2*360, 127);
    //face second red goal to score singular loader pin
    chassis.turnToHeading(300, 700);
    chassis.waitUntilDone();

    //go to second red goal to score singular loader pin
    chassis.moveToPose(49.4, 40,0, 1200,{.lead=0.3,.maxSpeed=80});
    chassis.waitUntilDone();
    printf("X at goal 3.0: %f\n", chassis.getPose().x); // x
    printf("Y at goal 3.0: %f\n", chassis.getPose().y);
    // chassis.turnToHeading(0, 1000);
    // chassis.waitUntilDone();

    // chassis.moveToPoint(53, 34, 500);
    // chassis.waitUntilDone();

    //scoring singular loader pin
    slide.move_absolute(0, 80);
    pros::delay(400);
    claw.set_value(true);
    pros::delay(200);
    return;

    /*third loader pin*/
    chassis.moveToPoint(64, 30, 1000,{.forwards=false});
    chassis.waitUntilDone();

    chassis.turnToHeading(180, 1000);
    chassis.waitUntilDone();
    
    chassis.moveToPoint(63, -1, 800);
    chassis.waitUntilDone();

    
    claw.set_value(false);
    pros::delay(400);

    //here
     //allign with red goal to score third loader pin
    chassis.moveToPoint(63, 10, 1000,{.forwards=false});
    chassis.waitUntilDone();
    slide.move_absolute(2*360, 127);
    //face second red goal to score third loader pin
    chassis.turnToHeading(300, 1000,{.maxSpeed=50});
    chassis.waitUntilDone();

    //go to second red goal to score third loader pin
    chassis.moveToPose(49.4, 40,0, 1200,{.lead=0.3,.maxSpeed=80});
    chassis.waitUntilDone();

    printf("X at goal 3.1: %f\n", chassis.getPose().x); // x
    printf("Y at goal 3.1: %f\n", chassis.getPose().y);
    
    slide.move_absolute(0, 80);
    claw.set_value(true);
    pros::delay(200);

     /*fourth loader pin*/
    chassis.moveToPoint(64, 30, 1000,{.forwards=false});
    chassis.waitUntilDone();

    chassis.turnToHeading(180, 1000);
    chassis.waitUntilDone();
    
    chassis.moveToPoint(62, -1, 800);
    chassis.waitUntilDone();

    
    claw.set_value(false);
    pros::delay(400);


    //allign with red goal to score fourth loader pin
    chassis.moveToPoint(63, 10, 1000,{.forwards=false});
    chassis.waitUntilDone();
    slide.move_absolute(3*360, 127);
    //face second red goal to score fourth loader pin
    chassis.turnToHeading(300, 1000,{.maxSpeed=50});
    chassis.waitUntilDone();

    //go to second red goal to score fourth loader pin
    chassis.moveToPose(49.4, 40,0, 1200,{.lead=0.3,.maxSpeed=80});
    chassis.waitUntilDone();
    
    printf("X at goal 3.2: %f\n", chassis.getPose().x); // x
    printf("Y at goal 3.2: %f\n", chassis.getPose().y);
    slide.move_absolute(1.5, 80);
    claw.set_value(true);
    pros::delay(200);
    
    /*going to toggle*/
    chassis.swingToHeading(150, DriveSide::LEFT, 1000);
    chassis.waitUntilDone();
    

    chassis.moveToPoint(34, 66, 2000,{.forwards=false});
    chassis.waitUntilDone();
     
    //toggling
    chassis.turnToHeading(270, 700);
    chassis.waitUntilDone();
    
    chassis.moveToPoint(50, chassis.getPose().y, 2000,{.forwards=false,.minSpeed=20});
    chassis.waitUntilDone();

    chassis.moveToPoint(80, chassis.getPose().y, 1000,{.forwards=false});
    chassis.waitUntilDone();

    chassis.moveToPoint(50, chassis.getPose().y, 700);
    chassis.waitUntilDone();

    chassis.moveToPoint(80, chassis.getPose().y, 1000,{.forwards=false});
    chassis.waitUntilDone();

    chassis.moveToPoint(0, chassis.getPose().y, 700,{.minSpeed=90});
    chassis.waitUntilDone();


    pros::lcd::print(3, "testt");
    return;
    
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
pros::Controller controller(pros::E_CONTROLLER_MASTER);

void opcontrol() {
    // loop forever
    bool clawState = false;
    while (true) {
        // get left y and right x positions
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        chassis.curvature(leftY, rightX);
        // move the slide
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            slide.move(127);    // Move lift up when pressed
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            slide.move(-127);   // Move lift down pressed
        } else {
            slide.move(0);      // Holds the lift position when nothing is pressed
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
            clawState = !clawState; // Flip the logical state so that claw state becomes opposite every L1 press
            claw.set_value(clawState);
        }
        pros::delay(25); // delay to prevent overloading
    }
}