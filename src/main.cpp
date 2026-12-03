#include "RclTracking.hpp"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/pose.hpp"
#include "pros/misc.h"
#include <csignal>
#include <cstdio>
#include "main.h"
#include "pros/llemu.hpp"
#include "pros/motors.h"
#include "pros/rtos.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"
#include "func_add.hpp"

using namespace pros;
using namespace lemlib;

RclTracking RclMain(&chassis);

void initialize() {
	lcd::initialize();

	// rotation reset
	lift_rotation.set_position(0);
	lift.set_brake_mode(E_MOTOR_BRAKE_HOLD);

	//chassis initilize
	chassis.calibrate();
	chassis.setPose(-60.9, 0, 270, false);
	RclMain.setRclPose(Pose(-60.9, 0, 270));
	chassis.setBrakeMode(E_MOTOR_BRAKE_HOLD);
	RclMain.startTracking();

	Task macro_toggle_task(macro_toggleIntake);

	Task([&] {
		while (true) {
			lcd::print(0, "X: %.1f | Y: %.1f | Theta: %.1f",
					   RclMain.getRclPose().x, RclMain.getRclPose().y, fmod(RclMain.getRclPose().theta, 360.0));
			lcd::print(1, "Lift Position: %d", lift_rotation.get_position());
			delay(100);
    	}
    });
}

void disabled() {}

void competition_initialize() {}

void autonomous() {
	Task auto_lift_task(lift_auto); // start macro tasks
	liftTarget = 25500;
	toggleRed = true; // set toggle to red
	claw.move(127);
	delay(750); // wait for toggle to turn red

	// preload -> goal #1
	chassis.moveToPoint(-50, 0, 500, {.forwards = false, .maxSpeed = 80});
	chassis.turnToPoint(-47.3, -20, 370, {.forwards = false, .maxSpeed = 70});
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	chassis.moveToPoint(-47.3, -19, 1000, {.forwards = false, .maxSpeed = 60});
	chassis.waitUntilDone();
	RclMain.setRclPose(Pose(-47, -16.8));
	RclMain.updateBotPose(&left_rcl);
	liftTarget = -5000;
	delay(300);
	claw.move(-127);
	delay(350);
	chassis.cancelMotion();
	chassis.moveToPoint(-47, 0, 700, {.maxSpeed = 80});
	chassis.waitUntilDone();
	RclMain.updateBotPose(&left_rcl);

	// stack #1 -> goal #1
	chassis.turnToPoint(-26.5, -22.5, 250, {.forwards = false});
	claw.move(127);
	chassis.moveToPoint(-26.5, -22.5, 600, {.forwards = false, .maxSpeed = 70});
	chassis.moveToPoint(-26.5, -22.5, 1400, {.forwards = false, .maxSpeed = 30});
	RclMain.updateBotPose(&left_rcl);
	chassis.waitUntilDone();
	RclMain.updateBotPose(&front_rcl);
	RclMain.updateBotPose(&left_rcl);
	delay(150);
	liftTarget = 38000;
	chassis.moveToPoint(-22, -26.8, 600, {.forwards = false});
	chassis.turnToHeading(90, 600, {.maxSpeed = 60});
	chassis.moveToPose(-47, -26.8, 90, 1000, {.forwards = false});
	chassis.waitUntilDone();
	liftTarget = 19000;
	delay(200);
	RclMain.setRclPose(Pose(-39.5, -23.5));
	RclMain.updateBotPose(&right_rcl);
	claw.move(-127);
	delay(100);

	// stack #2 -> goal #1
	chassis.moveToPoint(-23.5, -23.5, 900, {.maxSpeed = 80});
	chassis.turnToPoint(-44.5, -44.5, 350, {.forwards = false});
	liftTarget = -5000;
	chassis.moveToPoint(-44.5, -44.5, 620, {.forwards = false, .maxSpeed = 70});
	claw.move(127);
	chassis.moveToPoint(-44.5, -44.5, 800, {.forwards = false, .maxSpeed = 30});
	chassis.waitUntilDone();
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&right_rcl);
	delay(150);
	liftTarget = 65000;
	chassis.moveToPoint(-49, -47.5, 700, {.forwards = false});
	chassis.turnToHeading(180, 800, {.maxSpeed = 60});
	chassis.moveToPoint(-50, -25, 1200, {.forwards = false, .maxSpeed = 50});
	chassis.waitUntilDone();
	delay(200);
	liftTarget = 45000;
	delay(200);
	claw.move(-127);
	RclMain.setRclPose(Pose(-47, -31));
	RclMain.updateBotPose(&right_rcl);
	RclMain.updateBotPose(&front_rcl);

	// matchload pin -> goal #2
	chassis.moveToPoint(-47, -55, 1500, {.maxSpeed = 70});
	delay(100);
	liftTarget = -5000;
	chassis.turnToHeading(90, 500, {.maxSpeed = 90});
	claw.move(127);
	chassis.moveToPose(-68, -58.3, 270, 1000, {.forwards = false, .maxSpeed = 40});
	chassis.waitUntilDone();
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	delay(200);
	chassis.setPose(-58.74, -58.83, 90);
	RclMain.setRclPose(Pose(-58.74, -58.83, 90));
	chassis.moveToPoint(-47, -47, 1200, {.maxSpeed = 70});
	delay(400);
	liftTarget = 26000;
	chassis.turnToHeading(268, 600, {.maxSpeed = 60});
	chassis.moveToPoint(-28, -47, 1300, {.forwards = false, .maxSpeed = 50});
	chassis.waitUntilDone();
	chassis.setPose(-31, -47, 270);
	RclMain.setRclPose(Pose(-31, -47, 270));
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	liftTarget = -5000;
	delay(500);
	claw.move(-127);
	delay(200);

	// matchload stack #1 -> goal #2
	chassis.moveToPoint(-47, -57.5, 1400, {.maxSpeed = 90});
	delay(100);
	liftTarget = -5000;
	chassis.turnToHeading(90, 600, {.maxSpeed = 90});
	claw.move(127);
	chassis.moveToPose(-68, -58.3, 270, 300, {.forwards = false, .maxSpeed = 70});
	chassis.moveToPose(-68, -58.3, 270, 800, {.forwards = false, .maxSpeed = 40});
	chassis.waitUntilDone();
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	delay(200);
	chassis.setPose(-58.74, -58.83, 90);
	RclMain.setRclPose(Pose(-58.74, -58.83, 90));
	chassis.moveToPoint(-47, -47.3, 1200, {.maxSpeed = 70});
	delay(400);
	liftTarget = 38000;
	chassis.turnToHeading(270, 700, {.maxSpeed = 60});
	chassis.moveToPoint(-27, -47.5, 1300, {.forwards = false, .maxSpeed = 50});
	chassis.waitUntilDone();
	chassis.setPose(-31, -47, 270);
	RclMain.setRclPose(Pose(-31, -47, 270));
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	liftTarget = 21000;
	delay(500);
	claw.move(-127);

	// matchload stack #2 -> goal #2
	chassis.moveToPoint(-47, -57.5, 1500, {.maxSpeed = 90});
	delay(100);
	liftTarget = -5000;
	chassis.turnToHeading(90, 800, {.maxSpeed = 70});
	claw.move(127);
	chassis.moveToPose(-68, -58.3, 270, 300, {.forwards = false, .maxSpeed = 70});
	chassis.moveToPose(-68, -58.3, 270, 800, {.forwards = false, .maxSpeed = 40});
	chassis.waitUntilDone();
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	delay(200);
	chassis.setPose(-58.74, -58.83, 90);
	RclMain.setRclPose(Pose(-58.74, -58.83, 90));
	chassis.moveToPoint(-47, -47, 1200, {.maxSpeed = 70});
	delay(400);
	liftTarget = 45000;
	chassis.turnToHeading(270, 700, {.maxSpeed = 60});
	chassis.moveToPoint(-27, -47.2, 1300, {.forwards = false, .maxSpeed = 50});
	liftTarget = 65000;
	chassis.waitUntilDone();
	chassis.setPose(-31, -47, 270);
	RclMain.setRclPose(Pose(-31, -47, 270));
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	liftTarget = 42000;
	delay(500);
	claw.move(-127);

	// matchload stack #3 -> goal #2
	chassis.moveToPoint(-47, -57.5, 1500, {.maxSpeed = 90});
	delay(100);
	liftTarget = -5000;
	chassis.turnToHeading(90, 800, {.maxSpeed = 70});
	claw.move(127);
	chassis.moveToPose(-68, -58.3, 270, 300, {.forwards = false, .maxSpeed = 70});
	chassis.moveToPose(-68, -58.3, 270, 800, {.forwards = false, .maxSpeed = 40});
	chassis.waitUntilDone();
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	delay(200);
	chassis.setPose(-58.74, -58.83, 90);
	RclMain.setRclPose(Pose(-58.74, -58.83, 90));
	chassis.moveToPoint(-47, -47, 1200, {.maxSpeed = 70});
	delay(400);
	liftTarget = 45000;
	chassis.turnToHeading(270, 700, {.maxSpeed = 60});
	delay(600);
	liftTarget = 86000;
	delay(100);
	chassis.moveToPoint(-27, -47.2, 1300, {.forwards = false, .maxSpeed = 50});
	chassis.waitUntilDone();
	chassis.setPose(-31, -47, 270);
	RclMain.setRclPose(Pose(-31, -47, 270));
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	liftTarget = 70000;
	delay(500);
	claw.move(-127);

	// matchload stack #4 -> goal #2
	chassis.moveToPoint(-47, -57.5, 1500, {.maxSpeed = 90});
	delay(100);
	liftTarget = -5000;
	chassis.turnToHeading(90, 800, {.maxSpeed = 70});
	claw.move(127);
	chassis.moveToPose(-68, -58.3, 270, 300, {.forwards = false, .maxSpeed = 70});
	chassis.moveToPose(-68, -58.3, 270, 800, {.forwards = false, .maxSpeed = 40});
	chassis.waitUntilDone();
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	delay(200);
	chassis.setPose(-58.74, -58.83, 90);
	RclMain.setRclPose(Pose(-58.74, -58.83, 90));
	chassis.moveToPoint(-47, -47, 1200, {.maxSpeed = 70});
	delay(400);
	liftTarget = 45000;
	chassis.turnToHeading(270, 700, {.maxSpeed = 60});
	delay(600);
	liftTarget = 110000;
	delay(100);
	chassis.moveToPoint(-27, -47.2, 1300, {.forwards = false, .maxSpeed = 50});
	chassis.waitUntilDone();
	chassis.setPose(-31, -47, 270);
	RclMain.setRclPose(Pose(-31, -47, 270));
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	liftTarget = 85000;
	delay(700);
	claw.move(-127);

	// // matchload stack #1 -> goal #1
	// chassis.moveToPoint(-47, -57.5, 1500, {.maxSpeed = 90});
	// delay(100);
	// liftTarget = -5000;
	// chassis.turnToHeading(90, 400, {.maxSpeed = 90});
	// claw.move(127);
	// chassis.moveToPose(-68, -58.3, 90, 1200, {.forwards = false, .maxSpeed = 40});
	// chassis.waitUntilDone();
	// delay(200);
	// chassis.setPose(-58.74, -58.83, 90);
	// RclMain.setRclPose(Pose(-58.74, -58.83, 90));
	// chassis.moveToPoint(-46, -47, 1200, {.maxSpeed = 70});
	// delay(400);
	// liftTarget = 88000;
	// chassis.turnToHeading(180, 600, {.maxSpeed = 60});
	// chassis.moveToPoint(-46, -29, 1300, {.forwards = false, .maxSpeed = 50});
	// chassis.waitUntilDone();
	// chassis.setPose(-47, -31, 180);
	// RclMain.setRclPose(Pose(-47, -31, 180));
	// RclMain.updateBotPose(&left_rcl);
	// liftTarget = 70000;
	// delay(200);
	// claw.move(-127);

	// // matchload stack #2 -> goal #1
	// chassis.moveToPoint(-47, -57.5, 1500, {.maxSpeed = 90});
	// delay(100);
	// liftTarget = -5000;
	// chassis.turnToHeading(90, 800, {.maxSpeed = 70});
	// claw.move(127);
	// chassis.moveToPose(-68, -58.3, 90, 1200, {.forwards = false, .maxSpeed = 40});
	// chassis.waitUntilDone();
	// delay(200);
	// chassis.setPose(-58.74, -58.83, 90);
	// RclMain.setRclPose(Pose(-58.74, -58.83, 90));
	// chassis.moveToPoint(-46, -47, 1200, {.maxSpeed = 70});
	// delay(400);
	// liftTarget = 110000;
	// chassis.turnToHeading(180, 700, {.maxSpeed = 60});
	// chassis.moveToPoint(-46, -29, 1300, {.forwards = false, .maxSpeed = 50});
	// chassis.waitUntilDone();
	// chassis.setPose(-47, -31, 180);
	// RclMain.setRclPose(Pose(-47, -31, 180));
	// RclMain.updateBotPose(&left_rcl);
	// liftTarget = 90000;
	// delay(200);
	// claw.move(-127);

	// // toggle and midfield
	// chassis.moveToPoint(-47, -35, 500);
	// delay(100);
	// liftTarget = -2000;
	// delay(1500);
	// chassis.turnToHeading(90, 400);
	// chassis.moveToPoint(-4, -32, 800);
	// chassis.turnToHeading(180, 500);
	// chassis.moveToPoint(-4, -62, 1500, {.maxSpeed = 70});
	// chassis.waitUntilDone();
	// delay(1000);
	// chassis.moveToPoint(4, -10, 1000, {.forwards = false});
}

void opcontrol() {
	Task macro_lift_task(macro_lift);
	manual = false;

	while (true) {
		// get left y and right x positions
        int leftY = master.get_analog(E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = master.get_analog(E_CONTROLLER_ANALOG_RIGHT_X);

        // move the robot
        chassis.arcade(leftY, rightX, false, 0.5);

		// flipper control
		if (lift_rotation.get_position() < 20000 || level == 0) { /*if lift is lower than a certain height/level
																	then set to retracted position*/
			flipperState = false;
		} else {
			if (master.get_digital_new_press(E_CONTROLLER_DIGITAL_A)) { // else can be changed freely
				flipperState = !flipperState;
			}
		}
		flipper.set_value(flipperState);

		// claw control
		if (master.get_digital(E_CONTROLLER_DIGITAL_R1)) {
			claw.move(-127);
		} else {
			claw.move(127);
		}

		// manual toggle
		if (master.get_digital_new_press(E_CONTROLLER_DIGITAL_B)) {
			manual = !manual;
		}

		// lift level control
		if (manual) {
			if (master.get_digital(E_CONTROLLER_DIGITAL_Y)) {
				lift.move(127);
			} else if (master.get_digital(E_CONTROLLER_DIGITAL_RIGHT)) {
				lift.move(-80);
			} else {
				lift.move(0);
				lift.brake();
			}
		} else {
			if (master.get_digital_new_press(E_CONTROLLER_DIGITAL_Y)) {
				if (level < 4) {
					level++;
				}
			} else if (master.get_digital_new_press(E_CONTROLLER_DIGITAL_RIGHT)) {
				if (level > 0) {
					level--;
				}
			}
		}

		delay(20);
	}
}