#include "main.h"
#include "pros/motors.hpp"
#include "configs.h"

// Motors (negative port = reversed)
pros::MotorGroup left_motor_group({-10, -8, -9}, pros::MotorGearset::blue);
pros::MotorGroup right_motor_group({1, 2, 3}, pros::MotorGearset::blue);
pros::MotorGroup slide({4, -6}, pros::v5::MotorGears::green);
pros::Motor claw_motor(-12, pros::v5::MotorGears::red); // claw: see setClaw() in main.cpp

// drivetrain settings
lemlib::Drivetrain drivetrain(&left_motor_group,
                              &right_motor_group,
                              10, // track width, in inches
                              lemlib::Omniwheel::NEW_325, // new 3.25" omnis
                              450, // drivetrain rpm
                              2 // horizontal drift (to be tuned)
);

// ADI ports
pros::adi::DigitalIn limit_switch('H');    // pressed when the slide is at the bottom

// Smart ports
pros::Imu imu(7);
pros::Distance distance_sensor(13);        // faces forward, finds pins
// pros::Distance left_pin_sensor(5);         // TODO set port: aimed at the pin's left edge
// pros::Distance right_pin_sensor(12);       // TODO set port: aimed at the pin's right edge
pros::Rotation horizontal_encoder(-15);
pros::Rotation vertical_encoder(11);

// tracking wheels: last value is the offset from the tracking center, in inches
lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_encoder, lemlib::Omniwheel::NEW_2, -3); // was -3.5
lemlib::TrackingWheel vertical_tracking_wheel(&vertical_encoder, lemlib::Omniwheel::NEW_2, 0);      // was -0.25

// odometry sensors (nullptr = not fitted)
lemlib::OdomSensors sensors(&vertical_tracking_wheel, // vertical tracking wheel 1
                            nullptr,                  // vertical tracking wheel 2
                            &horizontal_tracking_wheel, // horizontal tracking wheel 1
                            nullptr,                  // horizontal tracking wheel 2
                            &imu
);

// lateral PID controller
lemlib::ControllerSettings lateral_controller(10, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              45, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              2, // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              20 // maximum acceleration (slew)
);

// angular PID controller
lemlib::ControllerSettings angular_controller(3, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              27, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in degrees
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in degrees
                                              500, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

lemlib::Chassis chassis(drivetrain, lateral_controller, angular_controller, sensors);
