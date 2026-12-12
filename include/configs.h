#ifndef _PROS_CONFIGS_H_
#define _PROS_CONFIGS_H_
#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "pros/distance.hpp"
//drivetrain
extern pros::MotorGroup left_motor_group;
extern pros::MotorGroup right_motor_group;
extern pros::MotorGroup slide;
extern pros::Motor claw_motor;
extern pros::adi::DigitalIn limit_switch;
extern pros::Distance distance_sensor;
extern pros::Distance left_pin_sensor;
extern pros::Distance right_pin_sensor;
extern lemlib::Chassis chassis;
 // for testing the claw motor
//other motors

#endif // _PROS_CONFIGS_H_