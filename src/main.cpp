#include "main.h"
#include "configs.h"
#include "pros/llemu.hpp"
#include "pros/rtos.hpp"
#include <atomic>
#include <cmath>


// PROS template callback for the LCD center button (not currently registered).
//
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
 * Runs once at program start. Blocks every other competition mode until it
 * finishes, so keep it under a few seconds.
 */
void initialize() {
    printf("hello from the robot!\n");
    pros::lcd::initialize();
    chassis.calibrate(); // calibrate the IMU and tracking wheels
    claw_motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD); // keep gripping the pin
    claw_motor.tare_position(); // claw starts closed on the preload: call that 0

    // Show the robot's position on the brain screen, updated every 100 ms
    pros::Task screen_task([&]() {
        while (true) {
            pros::lcd::print(0, "X: %f", chassis.getPose().x);
            pros::lcd::print(1, "Y: %f", chassis.getPose().y);
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta);
            pros::delay(100);
        }
    });
}

// Claw motor positions (degrees from the closed position at startup). TODO tune on the robot.
const double CLAW_OPEN_DEG = 100;
const double CLAW_CLOSED_DEG = 0;
const int CLAW_SPEED = 100;      // red cartridge: max 100 rpm

// Opens (true) or closes (false) the claw. Returns immediately, like the piston did.
void setClaw(bool open) {
    claw_motor.move_absolute(open ? CLAW_OPEN_DEG : CLAW_CLOSED_DEG, CLAW_SPEED);
}

// Runs while the robot is disabled by the field or competition switch.
void disabled() {}

// Runs after initialize() and before autonomous at a competition (e.g. an auton selector).
void competition_initialize() {}

/**
 * Drives toward a pin, slowing down as the distance sensor gets closer, then
 * stops, closes the claw and starts lifting the pin.
 *
 * targetHeading: heading (degrees) to hold while driving
 * targetDist:    distance (mm) at which to stop and close the claw
 * timeout:       give up driving after this many ms
 */
void grabPin(double targetHeading, double targetDist = 60, int timeout = 1500) {
    const double kP = 0.4;           // speed per mm of distance left
    const double kD = 1;             // slows the robot if it closes in too fast
    const double maxSpeed = 35;      // speed when the pin is far away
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
    // //claw_motor.move(-127);           // close the claw
    // pros::delay(200);                // let the claw grip  // CHANGED (was: pros::delay(300);)
    // slide.move_absolute(2*360, 127); // lift the pin
}

/**
 * Finishes a drive up to a pin using the distance sensor, so the robot stops
 * targetDist mm from the pin. Call it right after a moveToPoint/moveToPose
 * aimed at the pin. Runs in the background and returns immediately.
 *
 * It watches the sensor while the LemLib motion runs. Once the pin is closer
 * than engageDist (or the motion ends with the pin in view), it cancels the
 * motion and drives with a PD loop on the distance: the D term brakes if the
 * robot is coming in fast, the P term pushes it the rest of the way if it
 * stopped short, and it backs up a little if it overshot. The heading at
 * takeover is held. Does nothing if the pin is never seen.
 *
 * It drives the motors itself, so call waitUntilAtPin() before the next chassis
 * move (chassis.waitUntilDone() returns as soon as the motion is cancelled).
 *
 * targetDist: distance (mm) from the pin to stop at
 * engageDist: distance (mm) at which to take over from the LemLib motion
 * timeout:    give up after this many ms in total
 */
static std::atomic<int> pinApproachId{0};       // id of the newest approachPin call
static std::atomic<bool> pinApproachRunning{false};

void approachPin(double targetDist = 60, double engageDist = 250, int timeout = 2000) {
    int id = ++pinApproachId;
    pinApproachRunning = true;
    pros::Task([=] {
        const double kP = 0.4;           // speed per mm of distance left
        const double kD = 1.0;           // per mm/20 ms of closing speed: brakes a fast approach
        const double maxSpeed = 20;
        const double tolerance = 10;     // mm counted as "there"
        const int settleTime = 100;      // ms it must stay within tolerance
        const int maxSeen = 600;         // readings beyond this (or 0) mean no pin in view

        int start = pros::millis();
        auto timedOut = [&] { return pros::millis() - start >= timeout; };
        auto read = [] { return (double)distance_sensor.get(); }; // mm, 9999 if nothing seen

        // 1. Let the LemLib motion drive until the pin is close or the motion ends
        double d = read();
        while (pinApproachId == id && !timedOut() && chassis.isInMotion() && !(d > 0 && d < engageDist)) {
            pros::delay(10);
            d = read();
        }
        if (pinApproachId != id) return;   // a newer approachPin took over
        if (d <= 0 || d >= maxSeen || timedOut()) {  // pin never seen: leave the motion alone
            pinApproachRunning = false;
            return;
        }
        chassis.cancelMotion();

        // 2. PD on the distance to stop exactly targetDist away
        double heading = chassis.getPose().theta;
        double prevError = d - targetDist;
        double derivative = 0;
        int settledSince = -1;
        while (pinApproachId == id && !timedOut()) {
            d = read();
            if (d <= 0 || d >= maxSeen) d = prevError + targetDist; // bad reading: reuse the last one

            double error = d - targetDist;
            // the sensor updates slower than this loop, so smooth the derivative
            derivative = 0.5 * derivative + 0.5 * (error - prevError);
            prevError = error;

            double speed = kP * error + kD * derivative;
            if (speed > maxSpeed) speed = maxSpeed;
            if (speed < -maxSpeed) speed = -maxSpeed;
            double turn = 2.0 * (heading - chassis.getPose().theta); // hold heading

            left_motor_group.move(speed + turn);
            right_motor_group.move(speed - turn);

            if (std::fabs(error) < tolerance) {
                if (settledSince < 0) settledSince = pros::millis();
                else if (pros::millis() - settledSince >= settleTime) break;
            } else {
                settledSince = -1;
            }
            pros::delay(20);
        }
        if (pinApproachId != id) return;
        left_motor_group.brake();
        right_motor_group.brake();
        pinApproachRunning = false;
    });
}

// Blocks until the latest approachPin has finished.
void waitUntilAtPin() {
    while (pinApproachRunning) pros::delay(10);
}

/**
 * Drives up to a pin using the two pin sensors (each aimed just inside one
 * edge of the pin), steering so both keep seeing it, and stops targetDist mm
 * away. Blocks until done.
 *
 * Steering: a sensor that loses the pin reads far away (or nothing), so the
 * turn error is left reading - right reading: if the left sensor loses the pin
 * the error is large and positive and the robot turns right, and vice versa.
 * Once both see the pin the readings are close and the robot drives straight.
 *
 * Driving: PD on the closer reading minus targetDist, so it slows near the pin
 * and backs up if it overshoots. It drives at half speed while only one sensor
 * sees the pin, so the turn can catch up before it gets too close.
 *
 * Returns true once both sensors see the pin and it is within tolerance of
 * targetDist. Returns false if neither sensor sees the pin (no way to know
 * which way to turn) or it times out.
 *
 * targetDist: distance (mm) from the pin to stop at
 * maxSeen:    readings beyond this (or 0) mean that sensor doesn't see the pin
 * timeout:    give up after this many ms
 */
bool centerOnPin(double targetDist = 60, double maxSeen = 600, int timeout = 2000) {
    const double kP = 0.08;          // turn power per mm of difference
    const double kI = 0.002;         // pushes through a small leftover difference
    const double kD = 0.3;           // brakes the turn as the error shrinks fast
    const double maxTurn = 30;
    const double integralRange = 50; // only integrate when close, to avoid windup
    const double driveKP = 0.4;      // speed per mm of distance left (same as approachPin)
    const double driveKD = 1.0;      // brakes a fast approach
    const double maxSpeed = 20;
    const double tolerance = 10;     // mm counted as "there"
    const int settleTime = 100;      // ms it must stay centered and within tolerance

    auto read = [&](pros::Distance& s) {
        double d = s.get();          // mm, 9999 if nothing seen
        return (d <= 0 || d >= maxSeen) ? maxSeen : d;
    };

    double prevError = 0, integral = 0, derivative = 0;
    double prevDistError = 0, distDerivative = 0;
    bool first = true;
    int settledSince = -1;
    int start = pros::millis();
    bool centered = false;
    while (pros::millis() - start < timeout) {
        double l = read(left_pin_sensor);
        double r = read(right_pin_sensor);
        bool leftSees = l < maxSeen, rightSees = r < maxSeen;
        if (!leftSees && !rightSees) break;  // pin lost entirely

        double distError = std::fmin(l, r) - targetDist; // a lost sensor reads maxSeen, so min is the one that sees
        if (leftSees && rightSees && std::fabs(distError) < tolerance) {
            if (settledSince < 0) settledSince = pros::millis();
            else if (pros::millis() - settledSince >= settleTime) { centered = true; break; }
        } else {
            settledSince = -1;
        }

        double error = l - r;        // > 0: left lost the pin, turn right
        if (std::fabs(error) < integralRange) integral += error;
        else integral = 0;
        // the sensor updates slower than this loop, so smooth the derivative
        derivative = first ? 0 : 0.5 * derivative + 0.5 * (error - prevError);
        distDerivative = first ? 0 : 0.5 * distDerivative + 0.5 * (distError - prevDistError);
        prevError = error;
        prevDistError = distError;
        first = false;

        double turn = kP * error + kI * integral + kD * derivative;
        if (turn > maxTurn) turn = maxTurn;
        if (turn < -maxTurn) turn = -maxTurn;

        double speed = driveKP * distError + driveKD * distDerivative;
        if (speed > maxSpeed) speed = maxSpeed;
        if (speed < -maxSpeed) speed = -maxSpeed;
        if (!(leftSees && rightSees)) speed *= 0.5;

        left_motor_group.move(speed + turn);
        right_motor_group.move(speed - turn);
        pros::delay(20);
    }
    left_motor_group.brake();
    right_motor_group.brake();
    return centered;
}

/**
 * Moves the slide to target_degrees with a PID loop. Does not use the limit
 * switch or reset the encoder, so the target is measured from wherever the
 * slide was last zeroed. Runs in the background and returns immediately, so
 * drivetrain movements can continue while the slide moves. A newer moveSlide
 * call takes over from any one still running.
 *
 * Don't call slide.move_absolute() while a moveSlide is still running: the two
 * will fight over the motor.
 *
 * target_degrees: slide motor position (degrees) to end at
 * timeout:        give up after this many ms
 */
static std::atomic<int> slideMoveId{0}; // id of the newest moveSlide call

void moveSlide(double target_degrees, int timeout = 800) {
    int id = ++slideMoveId;
    pros::Task([=] {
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
        while (slideMoveId == id && pros::millis() - start < timeout) {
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
        if (slideMoveId != id) return;   // a newer moveSlide took over
        slide.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
        slide.brake();                   // hold position
    });
}

/**
 * Drives the slide down until it hits the limit switch, resets the slide
 * encoder to 0 there, then starts moveSlide to target_degrees. Waits for the
 * homing, but not for the move to the target.
 *
 * target_degrees: slide motor position (degrees) to end at, measured from the bottom
 * timeout:        give up on the PID move after this many ms
 */
void homeSlide(double target_degrees, int timeout = 2000) {
    // 1. Move down until the limit switch is pressed
    const int homingSpeed = -50;     // negative = down
    const int homingTimeout = 3000;  // safety: stop if the switch is never hit
    int start = pros::millis();
    while (!limit_switch.get_value() && pros::millis() - start < homingTimeout) {
        slide.move(homingSpeed);
        pros::delay(10);
    }
    slide.brake();
    pros::delay(50);                 // let the slide settle on the switch

    // 2. Call the bottom position 0
    slide.tare_position();

    // 3. PID to the target
    moveSlide(target_degrees, timeout);
}

/**
 * Skills autonomous. Starts at (0, 0) facing 0 degrees with the slide at the
 * bottom. Positions are in inches, headings in degrees.
 */
void autonomous() {
    slide.tare_position();   // slide starts at the bottom: call that 0
    int gpSlideCons=0;
    claw_motor.set_zero_position(0);
    chassis.setPose(0, 0, 0);

    // claw_motor.move(-127);
    // chassis.moveToPoint(0,13.5,1000);
    // return;

    /* Hit the toggle twice */
    moveSlide(500);
    claw_motor.move(-127);
    // first toggle
    chassis.turnToHeading(-40, 600);
    chassis.waitUntilDone();

    chassis.setPose(0, 0, 0);
    chassis.waitUntilDone();

    chassis.moveToPoint(0, 2, 200);
    chassis.waitUntilDone();
    // second toggle
    chassis.moveToPoint(0, -10, 270,{.forwards=false,.minSpeed=127});
    chassis.waitUntilDone();

    chassis.moveToPoint(0, 2, 300);
    chassis.moveToPoint(0, -10, 270,{.forwards=false,.minSpeed=127});

    /* Score the preload on the red goal */
    // No minSpeed, so the robot fully settles at the pose instead of exiting while still moving
    chassis.moveToPose(23, 14.8, 90, 1400, {.lead = 0.32,.maxSpeed=70});//24,14.5
    chassis.waitUntilDone();

    printf("X at goal: %f\n", chassis.getPose().x);
    printf("Y at goal: %f\n", chassis.getPose().y);
    // The goal stops the robot at a known spot: reset odometry there to cancel drift
    chassis.setPose(17.3, 14.8,chassis.getPose().theta);
    chassis.waitUntilDone();

    // lower the slide and open the claw to drop the preload
    slide.move_absolute(0,127);
    pros::delay(100);

    claw_motor.move(127);
    pros::delay(100);
    
    // back out of the goal
    chassis.moveToPoint(10, 15, 900,{.forwards = false,.minSpeed=20,.earlyExitRange=2});
    chassis.waitUntilDone();
    claw_motor.move(0);
    /* First ground pin */
    // face the pin
    // CHANGED: exit the turn within 3 deg; the moveToPoint below steers onto the pin anyway
    chassis.turnToPoint(17, 29.7, 700);//37  // was: chassis.turnToHeading(30, 500);//37
    chassis.waitUntilDone();
    moveSlide(gpSlideCons);
    claw_motor.move(-127);   // runs in the background while the robot drives
    // drive to a point just short of the pin
    chassis.moveToPoint(17, 29.7,800,{.maxSpeed=60});
    chassis.waitUntilDone();
    
    grabPin(chassis.getPose().theta,50,450);
    
    //grabPin(chassis.getPose().theta,50);

    // lift higher now that the pin is gripped
    slide.move_absolute(2.75*360, 127);
    pros::lcd::print(4,"finished");


    // CHANGED: flow into the turn instead of stopping (the turn + point drive after it fix position)
    chassis.moveToPoint(27, 34, 700, {.minSpeed = 10, .earlyExitRange = 6});  // was: chassis.moveToPoint(27, 34, 700);

    // score the first ground pin
    chassis.turnToHeading(180, 600);
    chassis.waitUntilDone();

    chassis.moveToPoint(27, 22, 900,{.maxSpeed=60});
    pros::delay(500);
    slide.move_absolute(360, 100);
    chassis.waitUntilDone();
    printf("X at goal 1: %f\n", chassis.getPose().x);
    printf("Y at goal 1: %f\n", chassis.getPose().y);
    claw_motor.move(127);           // open the claw
    
    /* Second ground pin */
    pros::delay(100);
    
    // head to the second ground pin
    // CHANGED: flow the back-up into the turn instead of stopping
    chassis.moveToPoint(27, 31, 900,{.forwards=false});  // straight back: same x as now, so no swerve. was: (35, 29); before that: chassis.moveToPoint(26, 34, 900,{.forwards=false});
    chassis.waitUntilDone();
    claw_motor.move(0); 
    
    moveSlide(gpSlideCons);   // runs in the background while the robot drives
    claw_motor.move(-127); 
    // CHANGED: exit the turn within 3 deg; the moveToPoint below steers onto the pin anyway
    chassis.turnToPoint(41.1, 23.4, 700);  // was: chassis.turnToPoint(42.3, 24, 700);
    chassis.waitUntilDone();
    
    chassis.moveToPoint(41.1, 23.4, 1000,{.maxSpeed=60});//43, 23.9
    chassis.waitUntilDone();
    
    grabPin(chassis.getPose().theta,50,800);
    

    // lift only once the pin is gripped
    //slide.move_absolute(4*360, 127);
    slide.move_absolute(3.75*360, 127);  // CHANGED: lift while driving (was: moveSlide(4.5*360); after the drive below finished)
    pros::delay(100);
    // CHANGED: flow into the turn instead of stopping (the turn + goal drive after it fix position)
    chassis.moveToPoint(50, 15, 1000);  // was: chassis.moveToPoint(50, 15, 1000);
    chassis.waitUntilDone();

    chassis.turnToHeading(270, 700);
    chassis.waitUntilDone();

    // drive to the goal
    chassis.moveToPoint(33.5,15, 1000,{.maxSpeed=60});
    pros::delay(800);
    slide.move_absolute(2.5*360, 127);
    chassis.waitUntilDone();

    printf("X at goal 2.0: %f\n", chassis.getPose().x);
    printf("Y at goal 2.0: %f\n", chassis.getPose().y);
    // score the second ground pin
    
    pros::delay(200);
    claw_motor.move(127);           // open the claw
    pros::delay(100);
    

    // reset odometry against the goal
    chassis.setPose(35, 15, chassis.getPose().theta);
    chassis.waitUntilDone();

    // the 15-second auton ends here

    /* First loader pin */
    // back up to the loader
    chassis.moveToPoint(72, 15, 1200,{.forwards=false,.maxSpeed=60,.minSpeed=20});
    chassis.waitUntilDone();
    claw_motor.move(0); 
    
    chassis.setPose(chassis.getPose().x, chassis.getPose().y, 270);
    
    chassis.waitUntilDone();
    chassis.moveToPoint(64.5, 15, 500,{.forwards=false});
    chassis.waitUntilDone();

    moveSlide(gpSlideCons);
    chassis.turnToHeading(180, 700,{.minSpeed=10,.earlyExitRange=3});
    chassis.waitUntilDone();
    
    claw_motor.move(-127);   
    // line up with the loader and grab the pin
    chassis.moveToPoint(64.5, 4, 700,{.maxSpeed=80});
    chassis.waitUntilDone();
    

    // back up in line with the red goal
    chassis.moveToPoint(64.5, 16, 700,{.forwards=false}); 
    pros::delay(500);
    slide.move_absolute(5.2*360, 127);
    chassis.waitUntilDone();
    pros::delay(200);
    

    // face the red goal
    chassis.turnToHeading(270, 700,{.minSpeed=10,.earlyExitRange=3});
    chassis.waitUntilDone();
    

    // drive to the goal and score
    chassis.moveToPoint(33, 16, 1500,{.maxSpeed=50});
    pros::delay(1200);
    slide.move_absolute(4*360, 100);
    chassis.waitUntilDone();

    printf("X at goal 2.1: %f\n", chassis.getPose().x);
    printf("Y at goal 2.1: %f\n", chassis.getPose().y);
    
    pros::delay(200);
    claw_motor.move(127);           // open the claw
    

    chassis.setPose(35, 15, chassis.getPose().theta);
    chassis.waitUntilDone();


    /* Second loader pin */
    // back up to the loader
    chassis.moveToPoint(72, 15, 1200,{.forwards=false,.maxSpeed=60,.minSpeed=20});
    chassis.waitUntilDone();
    claw_motor.move(0); 
    
    chassis.setPose(chassis.getPose().x, chassis.getPose().y, 270);
    
    chassis.waitUntilDone();
    chassis.moveToPoint(64.5, 15, 500,{.forwards=false});
    chassis.waitUntilDone();

    moveSlide(gpSlideCons);
    chassis.turnToHeading(180, 700,{.minSpeed=10,.earlyExitRange=3});
    chassis.waitUntilDone();
    
    claw_motor.move(-127);   
    // line up with the loader and grab the pin
    chassis.moveToPoint(64.5, 4, 700,{.maxSpeed=80});
    chassis.waitUntilDone();
    

    // back up in line with the red goal
    chassis.moveToPoint(64.5, 15.5, 700,{.forwards=false}); 
    
    pros::delay(500);
    slide.move_absolute(6.2*360, 127);
    chassis.waitUntilDone();
    pros::delay(600);
    // face the red goal
    chassis.turnToHeading(270, 700,{.minSpeed=10,.earlyExitRange=3});
    chassis.waitUntilDone();
    

    // drive to the goal and score
    chassis.moveToPoint(33, 15.5, 1500,{.maxSpeed=50});
    pros::delay(1400);
    slide.move_absolute(4*360, 100);
    chassis.waitUntilDone();

    printf("X at goal 2.1: %f\n", chassis.getPose().x);
    printf("Y at goal 2.1: %f\n", chassis.getPose().y);
    
    pros::delay(200);
    claw_motor.move(127); 
    

    /*singular Pin*/
    chassis.setPose(35, 15, chassis.getPose().theta);
    chassis.waitUntilDone();

    // back up to the loader
    chassis.moveToPoint(72, 15, 1200,{.forwards=false,.maxSpeed=60,.minSpeed=20});
    chassis.waitUntilDone();
    claw_motor.move(0); 
    
    chassis.setPose(chassis.getPose().x, chassis.getPose().y, 270);
    
    chassis.waitUntilDone();
    chassis.moveToPoint(64.5, 15, 500,{.forwards=false});
    chassis.waitUntilDone();

    moveSlide(gpSlideCons);
    chassis.turnToHeading(180, 700,{.minSpeed=10,.earlyExitRange=3});
    chassis.waitUntilDone();
    
    claw_motor.move(-127);   
    // line up with the loader and grab the pin
    chassis.moveToPoint(64.5, 4, 1500,{.maxSpeed=30});
    chassis.waitUntilDone();
    pros::delay(500);
    slide.move_absolute(200, 127);

    // back up in line with the other red goal
    chassis.moveToPoint(51, 15, 1000,{.forwards=false}); 
    chassis.waitUntilDone();

    slide.move_absolute(500,127);

    chassis.turnToHeading(0, 700);
    chassis.waitUntilDone();

    chassis.moveToPoint(51, 35, 1000); 
    pros::delay(800);
    slide.move_absolute(0, 90);
    chassis.waitUntilDone();
    pros::delay(500);
    claw_motor.move(127);           // open the claw
    pros::delay(200);

    /*third loader pin*/
    // back up in line loader
    chassis.moveToPoint(64.5, 20, 1000,{.forwards=false,.maxSpeed=60}); 
    claw_motor.move(0); 
    chassis.waitUntilDone();
    

    chassis.turnToHeading(180, 700);
    chassis.waitUntilDone();

    chassis.moveToPoint(64.5, 3.5, 1000,{.maxSpeed=60});
    claw_motor.move(-127); 
    chassis.waitUntilDone();

    chassis.moveToPoint(64.5, 10, 500,{.maxSpeed=80});
    chassis.waitUntilDone();

    slide.move_absolute(2.75*360,127);
    // back up in line with the other red goal
    chassis.moveToPoint(51, 15, 1000,{.forwards=false}); 
    chassis.waitUntilDone();


    chassis.turnToHeading(0, 700);
    chassis.waitUntilDone();

    chassis.moveToPoint(51, 35, 1000); 
    pros::delay(800);
    slide.move_absolute(0, 90);
    chassis.waitUntilDone();
    pros::delay(200);

    claw_motor.move(127);           // open the claw
    pros::delay(200);

    /*fourth loader pin*/
    // back up in line loader
    chassis.moveToPoint(64.5, 20, 1000,{.forwards=false,.maxSpeed=60}); 
    claw_motor.move(0); 
    chassis.waitUntilDone();
    

    chassis.turnToHeading(180, 700);
    chassis.waitUntilDone();

    chassis.moveToPoint(64.5, 3.5, 1000,{.maxSpeed=60});
    claw_motor.move(-127); 
    chassis.waitUntilDone();

    chassis.moveToPoint(64.5, 10, 500,{.maxSpeed=80});
    chassis.waitUntilDone();

    slide.move_absolute(3.75*360,127);
    // back up in line with the other red goal
    chassis.moveToPoint(51, 15, 1000,{.forwards=false}); 
    chassis.waitUntilDone();

    

    chassis.turnToHeading(0, 700);
    chassis.waitUntilDone();

    chassis.moveToPoint(51, 35, 1000); 
    pros::delay(700);
    slide.move_absolute(0, 90);
    chassis.waitUntilDone();
    pros::delay(800);
    claw_motor.move(127);           // open the claw
    pros::delay(200);

    

    /* Drive to the toggle */
    chassis.swingToHeading(150, DriveSide::LEFT, 1000);
    chassis.waitUntilDone();

    chassis.moveToPoint(34, 56, 1000,{.forwards=false,.minSpeed=20,.earlyExitRange=6});
    chassis.waitUntilDone();

    // hit the toggle back and forth
    chassis.turnToHeading(270, 600);
    chassis.waitUntilDone();

    chassis.moveToPoint(62, chassis.getPose().y, 500,{.forwards=false,.minSpeed=20});
    chassis.waitUntilDone();

    chassis.moveToPoint(80, chassis.getPose().y, 500,{.forwards=false});
    chassis.waitUntilDone();

    chassis.moveToPoint(62, chassis.getPose().y, 500);
    chassis.waitUntilDone();

    chassis.moveToPoint(80, chassis.getPose().y, 500,{.forwards=false});
    chassis.waitUntilDone();

    chassis.moveToPoint(0, chassis.getPose().y, 700,{.minSpeed=90});
    chassis.waitUntilDone();
    return;
    //ENDD



    chassis.setPose(36, 15.4, chassis.getPose().theta);
    chassis.waitUntilDone();

    /*  loader pin for the second goal */
    // back up to the loader
    chassis.moveToPose(64, 13, 270, 1500,{.forwards=false});
    chassis.waitUntilDone();


    slide.move_absolute(0, 127);
    chassis.turnToHeading(180, 1000,{.maxSpeed=50});
    chassis.waitUntilDone();

    // line up with the loader and grab the pin
    chassis.moveToPoint(63, -1, 700,{.maxSpeed=90});
    chassis.waitUntilDone();


    setClaw(false);
    pros::delay(400);

    // back away from the loader
    chassis.moveToPoint(63, 10, 1000,{.forwards=false});
    chassis.waitUntilDone();
    slide.move_absolute(2*360, 127);
    // turn toward the second red goal
    chassis.turnToHeading(300, 700);
    chassis.waitUntilDone();

    // drive to the second red goal
    chassis.moveToPose(49.4, 40,0, 1200,{.lead=0.3,.maxSpeed=80});
    chassis.waitUntilDone();
    printf("X at goal 3.0: %f\n", chassis.getPose().x);
    printf("Y at goal 3.0: %f\n", chassis.getPose().y);

    // score the pin
    slide.move_absolute(0, 80);
    pros::delay(400);
    setClaw(true);
    pros::delay(200);
    return;

    /* Third loader pin */
    chassis.moveToPoint(64, 30, 1000,{.forwards=false});
    chassis.waitUntilDone();

    chassis.turnToHeading(180, 1000);
    chassis.waitUntilDone();

    chassis.moveToPoint(63, -1, 800);
    chassis.waitUntilDone();


    setClaw(false);
    pros::delay(400);

    // back away from the loader
    chassis.moveToPoint(63, 10, 1000,{.forwards=false});
    chassis.waitUntilDone();
    slide.move_absolute(2*360, 127);
    // turn toward the second red goal
    chassis.turnToHeading(300, 1000,{.maxSpeed=50});
    chassis.waitUntilDone();

    // drive to the second red goal
    chassis.moveToPose(49.4, 40,0, 1200,{.lead=0.3,.maxSpeed=80});
    chassis.waitUntilDone();

    printf("X at goal 3.1: %f\n", chassis.getPose().x);
    printf("Y at goal 3.1: %f\n", chassis.getPose().y);

    slide.move_absolute(0, 80);
    setClaw(true);
    pros::delay(200);

    /* Fourth loader pin */
    chassis.moveToPoint(64, 30, 1000,{.forwards=false});
    chassis.waitUntilDone();

    chassis.turnToHeading(180, 1000);
    chassis.waitUntilDone();

    chassis.moveToPoint(62, -1, 800);
    chassis.waitUntilDone();


    setClaw(false);
    pros::delay(400);


    // back away from the loader
    chassis.moveToPoint(63, 10, 1000,{.forwards=false});
    chassis.waitUntilDone();
    slide.move_absolute(3*360, 127);
    // turn toward the second red goal
    chassis.turnToHeading(300, 1000,{.maxSpeed=50});
    chassis.waitUntilDone();

    // drive to the second red goal
    chassis.moveToPose(49.4, 40,0, 1200,{.lead=0.3,.maxSpeed=80});
    chassis.waitUntilDone();

    printf("X at goal 3.2: %f\n", chassis.getPose().x);
    printf("Y at goal 3.2: %f\n", chassis.getPose().y);
    slide.move_absolute(1.5, 80);
    setClaw(true);
    pros::delay(200);

    /* Drive to the toggle */
    chassis.swingToHeading(150, DriveSide::LEFT, 800);
    chassis.waitUntilDone();


    chassis.moveToPoint(34, 60, 1000,{.forwards=false});
    chassis.waitUntilDone();

    // hit the toggle back and forth
    chassis.turnToHeading(270, 700);
    chassis.waitUntilDone();

    chassis.moveToPoint(63, chassis.getPose().y, 8000,{.forwards=false,.minSpeed=10});
    chassis.waitUntilDone();

    chassis.moveToPoint(80, chassis.getPose().y, 400,{.forwards=false});
    chassis.waitUntilDone();

    chassis.moveToPoint(63, chassis.getPose().y, 500);
    chassis.waitUntilDone();

    chassis.moveToPoint(80, chassis.getPose().y, 400,{.forwards=false});
    chassis.waitUntilDone();

    chassis.moveToPoint(0, chassis.getPose().y, 700,{.minSpeed=90});
    chassis.waitUntilDone();


    pros::lcd::print(3, "testt");
    return;

}

pros::Controller controller(pros::E_CONTROLLER_MASTER);

/**
 * Driver control. Left stick Y drives, right stick X turns, R1/R2 raise and
 * lower the slide, L1 opens and closes the claw.
 */
void opcontrol() {
    bool clawState = false;
    while (true) {
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        chassis.curvature(leftY, rightX);

        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            slide.move(127);    // up
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            slide.move(-127);   // down
        } else {
            slide.move(0);      // stop (holds only if the brake mode is HOLD)
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
            clawState = !clawState; // each press flips the claw
            setClaw(clawState);
        }
        pros::delay(25);
    }
}
