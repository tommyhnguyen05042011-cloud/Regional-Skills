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
			delay(200);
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
	delay(650); // wait for toggle to turn red

	// preload -> goal #1
	chassis.moveToPoint(-51, 0, 500, {.forwards = false, .maxSpeed = 90});
	chassis.turnToPoint(-47.5, -20, 700, {.forwards = false, .maxSpeed = 80});
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	chassis.moveToPoint(-47.5, -19, 1000, {.forwards = false, .maxSpeed = 60});
	chassis.waitUntilDone();
	RclMain.setRclPose(Pose(-47, -16.8));
	RclMain.updateBotPose(&left_rcl);
	liftTarget = -5000;
	delay(350);
	claw.move(-127);
	delay(200);
	chassis.moveToPoint(-47, 0, 800, {.maxSpeed = 70});
	chassis.waitUntilDone();
	RclMain.updateBotPose(&left_rcl);

	// stack #1 -> goal #1
	chassis.turnToPoint(-26, -22.5, 250, {.forwards = false});
	claw.move(127);
	chassis.moveToPoint(-26, -22.5, 600, {.forwards = false, .maxSpeed = 70});
	chassis.moveToPoint(-26, -22.5, 1400, {.forwards = false, .maxSpeed = 30});
	RclMain.updateBotPose(&left_rcl);
	chassis.waitUntilDone();
	RclMain.updateBotPose(&front_rcl);
	RclMain.updateBotPose(&left_rcl);
	delay(150);
	liftTarget = 38000;
	chassis.moveToPoint(-22, -27, 600, {.forwards = false});
	chassis.turnToHeading(90, 700, {.maxSpeed = 60});
	chassis.moveToPose(-45.5, -27, 90, 1000, {.forwards = false});
	chassis.waitUntilDone();
	liftTarget = 19000;
	delay(300);
	RclMain.setRclPose(Pose(-39.5, -23.5));
	RclMain.updateBotPose(&right_rcl);
	claw.move(-127);

	// stack #2 -> goal #1
	chassis.moveToPoint(-23.5, -23.5, 900, {.maxSpeed = 80});
	chassis.turnToPoint(-45, -44.5, 350, {.forwards = false});
	liftTarget = -5000;
	chassis.moveToPoint(-45, -44.5, 550, {.forwards = false, .maxSpeed = 70});
	claw.move(127);
	chassis.moveToPoint(-45, -44.5, 850, {.forwards = false, .maxSpeed = 30});
	chassis.waitUntilDone();
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&right_rcl);
	delay(150);
	liftTarget = 60000;
	delay(150);
	chassis.moveToPoint(-49, -47.5, 700, {.forwards = false});
	chassis.turnToHeading(180, 800, {.maxSpeed = 60});
	chassis.moveToPoint(-50, -25, 1200, {.forwards = false, .maxSpeed = 50});
	chassis.waitUntilDone();
	delay(200);
	liftTarget = 45000;
	delay(250);
	claw.move(-127);
	RclMain.setRclPose(Pose(-47, -31));
	RclMain.updateBotPose(&right_rcl);
	RclMain.updateBotPose(&front_rcl);

	// matchload pin -> goal #2
	chassis.moveToPoint(-47, -53.5, 1300, {.maxSpeed = 90});
	delay(250);
	liftTarget = -5000;
	chassis.turnToHeading(90, 500, {.maxSpeed = 90});
	claw.move(127);
	chassis.moveToPoint(-60, -58.5, 1000, {.forwards = false, .maxSpeed = 50});
	chassis.waitUntilDone();
	delay(200);
	chassis.setPose(-58.74, -58.83, 90);
	RclMain.setRclPose(Pose(-58.74, -58.83, 90));
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	chassis.moveToPoint(-47, -48.5, 1200, {.maxSpeed = 50});
	delay(400);
	liftTarget = 24000;
	chassis.turnToHeading(270, 700, {.maxSpeed = 60});
	chassis.moveToPoint(-28, -49.2, 1300, {.forwards = false, .maxSpeed = 50});
	chassis.waitUntilDone();
	RclMain.setRclPose(Pose(-31, -47));
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	liftTarget = -5000;
	delay(500);
	claw.move(-127);
	delay(200);

	// matchload stack #1 -> goal #2
	chassis.moveToPoint(-47, -53, 1100, {.maxSpeed = 90});
	delay(100);
	liftTarget = -5000;
	chassis.turnToHeading(90, 700);
	claw.move(127);
	chassis.moveToPoint(-70, -55, 1300, {.forwards = false, .maxSpeed = 60});
	chassis.waitUntilDone();
	chassis.setPose(-58.74, -58.83, 90);
	RclMain.setRclPose(Pose(-58.74, -58.83, 90));
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	chassis.moveToPoint(-47, -49.2, 1200, {.maxSpeed = 70});
	delay(400);
	liftTarget = 38000;
	chassis.turnToHeading(270, 700, {.maxSpeed = 70});
	chassis.moveToPoint(-28, -48.5, 1300, {.forwards = false, .maxSpeed = 50});
	chassis.waitUntilDone();
	RclMain.setRclPose(Pose(-31, -47));
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	liftTarget = 21000;
	delay(500);
	claw.move(-127);
	delay(200);

	// matchload stack #2 -> goal #2
	chassis.moveToPoint(-47, -56, 1100, {.maxSpeed = 90});
	delay(100);
	liftTarget = -5000;
	chassis.turnToHeading(90, 700);
	claw.move(127);
	chassis.moveToPose(-68, -57.3, 90, 1000, {.forwards = false, .maxSpeed = 50});
	chassis.waitUntilDone();
	chassis.setPose(-58.74, -58.83, 90);
	RclMain.setRclPose(Pose(-58.74, -58.83, 90));
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	chassis.moveToPoint(-47, -48.5, 1100, {.maxSpeed = 70});
	delay(400);
	liftTarget = 55000;
	chassis.turnToHeading(270, 700, {.maxSpeed = 70});
	delay(200);
	liftTarget = 60000;
	chassis.moveToPoint(-28, -47.7, 1300, {.forwards = false, .maxSpeed = 50});
	chassis.waitUntilDone();
	RclMain.setRclPose(Pose(-31, -47));
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	liftTarget = 45000;
	delay(500);
	claw.move(-127);
	delay(200);

	// matchload stack #3 -> goal #2
	chassis.moveToPoint(-47, -56.5, 1200, {.maxSpeed = 90});
	delay(100);
	liftTarget = -5000;
	chassis.turnToHeading(90, 600, {.maxSpeed = 90});
	claw.move(127);
	chassis.moveToPose(-68, -57.3, 90, 1000, {.forwards = false, .maxSpeed = 50});
	chassis.waitUntilDone();
	chassis.setPose(-58.74, -58.83, 90);
	RclMain.setRclPose(Pose(-58.74, -58.83, 90));
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	chassis.moveToPoint(-47, -47, 1100, {.maxSpeed = 70});
	delay(400);
	liftTarget = 55000;
	chassis.turnToHeading(270, 800, {.maxSpeed = 70});
	delay(200);
	liftTarget = 83000;
	chassis.moveToPoint(-28, -47.3, 1300, {.forwards = false, .maxSpeed = 50});
	chassis.waitUntilDone();
	RclMain.setRclPose(Pose(-31, -47));
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	liftTarget = 70000;
	delay(500);
	claw.move(-127);
	delay(200);

	// matchload stack #4 -> goal #2
	chassis.moveToPoint(-47, -56.5, 1200, {.maxSpeed = 90});
	delay(100);
	liftTarget = -5000;
	chassis.turnToHeading(90, 600, {.maxSpeed = 90});
	claw.move(127);
	chassis.moveToPose(-68, -57.3, 90, 1000, {.forwards = false, .maxSpeed = 50});
	chassis.waitUntilDone();
	chassis.setPose(-58.74, -58.83, 90);
	RclMain.setRclPose(Pose(-58.74, -58.83, 90));
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	chassis.moveToPoint(-47, -47, 1100, {.maxSpeed = 70});
	delay(400);
	liftTarget = 55000;
	chassis.turnToHeading(270, 600, {.maxSpeed = 70});
	liftTarget = 107000;
	chassis.moveToPoint(-28, -47.3, 1600, {.forwards = false, .maxSpeed = 40});
	chassis.waitUntilDone();
	RclMain.setRclPose(Pose(-31, -47));
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	liftTarget = 80000;
	delay(500);
	claw.move(-127);
	delay(200);

	// matchload stack #1 -> goal #1
	chassis.moveToPoint(-47, -56.5, 1200, {.maxSpeed = 90});
	delay(100);
	liftTarget = -5000;
	chassis.turnToHeading(90, 600, {.maxSpeed = 90});
	claw.move(127);
	chassis.moveToPose(-68, -57.3, 90, 1000, {.forwards = false, .maxSpeed = 50});
	chassis.waitUntilDone();
	chassis.setPose(-58.74, -58.83, 90);
	RclMain.setRclPose(Pose(-58.74, -58.83, 90));
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	chassis.moveToPoint(-46, -47, 1200, {.maxSpeed = 70});
	delay(400);
	liftTarget = 55000;
	chassis.turnToHeading(180, 600, {.maxSpeed = 70});
	liftTarget = 83000;
	chassis.moveToPoint(-46, -28, 1300, {.forwards = false, .maxSpeed = 50});
	chassis.waitUntilDone();
	RclMain.setRclPose(Pose(-47, -31));
	RclMain.updateBotPose(&right_rcl);
	RclMain.updateBotPose(&front_rcl);
	delay(500);
	liftTarget = 68000;
	delay(500);
	claw.move(-127);
	delay(200);

	// matchload stack #2 -> goal #1
	chassis.moveToPoint(-47, -54.5, 1200, {.maxSpeed = 60});
	delay(100);
	liftTarget = -5000;
	chassis.turnToHeading(90, 600, {.maxSpeed = 90});
	claw.move(127);
	chassis.moveToPose(-68, -58, 90, 1000, {.forwards = false, .maxSpeed = 50});
	chassis.waitUntilDone();
	chassis.setPose(-58.74, -58.83, 90);
	RclMain.setRclPose(Pose(-58.74, -58.83, 90));
	RclMain.updateBotPose(&left_rcl);
	RclMain.updateBotPose(&front_rcl);
	chassis.moveToPoint(-47, -47, 1100, {.maxSpeed = 70});
	delay(400);
	liftTarget = 55000;
	chassis.turnToHeading(180, 700, {.maxSpeed = 70});
	liftTarget = 109000;
	chassis.moveToPoint(-47, -27.5, 1300, {.forwards = false, .maxSpeed = 40});
	chassis.waitUntilDone();
	RclMain.setRclPose(Pose(-47, -31));
	RclMain.updateBotPose(&right_rcl);
	RclMain.updateBotPose(&front_rcl);
	delay(500);
	liftTarget = 80000;
	delay(500);
	claw.move(-127);
	delay(200);

	// // toggle and midfield
	// chassis.moveToPoint(-47, -37, 2000);
	// delay(600);
	// liftTarget = -5000;
	// chassis.waitUntilDone();
	// chassis.turnToPoint(-4, -33, 700);
	// claw.move(0);
	// chassis.moveToPoint(-4, -33, 800);
	// chassis.turnToHeading(180, 400);
	// chassis.moveToPoint(-4, -70, 1200, {.maxSpeed = 70});
	// chassis.waitUntilDone();
	// delay(1000);
	// chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
	// chassis.moveToPoint(-4, -15, 10000, {.forwards = false, .maxSpeed = 90});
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