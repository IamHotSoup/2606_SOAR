#include "main.h"
#include "fmt/core.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/pid.hpp"
#include "pros/misc.h"
#include "pros/motor_group.hpp"
#include "pros/motors.h"
#include "pros/rtos.hpp"
#include <algorithm>
#include <cmath>
#include <atomic>
/**
 * A callback function for LLEMU's center button.
 *
 * When this callback is fired, it will toggle line 2 of the LCD text between
 * "I was pressed!" and nothing.
 */
 double gear_ratio = 36.0/60.0;
//motor group definition
pros::Controller master(pros::E_CONTROLLER_MASTER);
pros::MotorGroup right_mg({-13, 14},pros::MotorGearset::blue);    // Creates a motor group with forwards ports 1 & 3 and reversed port 2
pros::MotorGroup left_mg({15,- 16},pros::MotorGearset::blue);  // Creates a motor group with forwards port 5 and reversed ports 4 & 6
pros::MotorGroup double_reverse_bar({19,-18}, pros::MotorGearset::green); // Creates a motor with port 7 and reversed
//pros::MotorGroup intake({-13}, pros::MotorGearset::blue); // Creates a motor with port 8 and reversed
//pros::Motor claw(16, pros::MotorGearset::green); // Creates a motor with port 9 and reversed
//pros::Motor counter_roller(-3, pros::MotorGearset::green); // Creates a motor with port 9 and reversed
//pros::Motor claw_intake(-6, pros::MotorGearset::green); // Creates a motor with port 9 and reversed
//pros::Motor lift_motor(15,pros::MotorGearset::green); // Creates a motor with port 9 and reversed


pros::adi::Pneumatics piston('E', false);

//pros::Rotation claw_rotation_sensor(5); // Creates a rotation sensor on port 12

lemlib::Drivetrain drivetrain(&left_mg, // left motor group
                              &right_mg, // right motor group
                              14, // 14 inch track width
                              lemlib::Omniwheel::NEW_275, // using new 4" omnis
                              600*gear_ratio, // drivetrain rpm is 600
                              2 // horizontal drift is 2 (for now)
);

pros::Imu imu_1(9);
pros::Imu imu_2(8);

pros::Rotation odom_tracking(-10);

lemlib::TrackingWheel left_tracking(
    &left_mg,
    lemlib::Omniwheel::NEW_275,
    -7,
    600*gear_ratio
);



lemlib::TrackingWheel right_tracking(
    &right_mg,
    lemlib::Omniwheel::NEW_275,
    7,
    600*gear_ratio
);

lemlib::TrackingWheel vertical_tracking_wheel(
	&odom_tracking, // horizontal tracking wheel 1, set to null
	lemlib::Omniwheel::NEW_2,
	1.0,
	1.0
);

lemlib::OdomSensors sensors(&vertical_tracking_wheel, // using odom wheel for this
                            nullptr, // vertical tracking wheel 2, set to nullptr as we are using IMEs
                            nullptr,
                            nullptr,
                            &imu_2 // inertial sensor
);

lemlib::ControllerSettings lateral_controller(
    8.5, 
	1.0, 
	5.5, 
	3.0, //anti windup
	.7, //small error range, in inches 
	100, //small error range timeout, in ms
	3.0, //large error range, in inches
	500, //large error range timeout, in ms
	5.0  //maximum allecleration (slew)
);

lemlib::ControllerSettings angular_controller(
    3.0,
	0.0, 
	12.5, 
	3.0, //anti windup
	3.0, //small error range, in inches 
	100, //small error range timeout, in ms
	7.0, //large error range, in inches
	700, //large error range timeout, in ms
	5  //maximum allecleration (slew)
);

lemlib::Chassis chassis(drivetrain, // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors // odometry sensors
);

lemlib::PID claw_pid(
		55.0, // kP
        10.0, // kI
        3.0, // kD
        5, // integral anti windup range
        false);


std::atomic<double> controller_input{0.0};
std::atomic<double> claw_target{0.0};
std::atomic<bool> claw_pid_enabled{false};
std::atomic<bool> claw_new_target{false};
std::atomic<bool> user_control_enabled{false};
std::atomic<bool> auton_done{false};


void claw_task_move(void* param) {
	claw_pid.reset();
	while (true) {
		
		if (claw_new_target.load() == true) {
    		claw_pid.reset();
    		claw_new_target.store(false);
		}
		
		if (claw_pid_enabled.load() == true) {
			//double claw_position = claw_rotation_sensor.get_position()/100.0;

			
			double target = claw_target.load();
			double error = target; //- claw_position;
			double output = -claw_pid.update(error);
			output = std::clamp(output, -12000.0, 12000.0);
			//claw.move_voltage(output); 
	
	 		if (std::abs(error) < 3.0) {
            	claw_pid_enabled.store(false);
				//claw.brake();
				}
			

			
		}
		else {
			claw_pid.reset();
			double claw_input = controller_input.load();
			if (claw_input != 0) {
				//claw.move_voltage(claw_input);
			}
			else {
				//	claw.brake();
			}
		}
	pros::delay(20);
	}
	
	}

void waitForLift(double target, int timeout = 1500) {
    int start = pros::millis();
    while (std::abs(double_reverse_bar.get_position(0) - target) > 40 &&
           pros::millis() - start < timeout) {
        pros::delay(10);
    }
}

void initial_pin(){
	piston.set_value(true);
	pros::delay(500);
	
	chassis.moveToPoint(0,18.0, 4000);
	double_reverse_bar.move_absolute(350, 80);
	chassis.turnToHeading(-90, 2000);
	chassis.waitUntilDone();
	chassis.moveToPoint(-17.0, 18.0, 4000, {.maxSpeed = 60, .minSpeed = 20});
	
	//chassis.moveToPoint(-17.8, 18.0, 4000, {.maxSpeed = 60, .minSpeed = 20});

	//chassis.moveToPose(-17.8,18.0,-90.0,4000, { .minSpeed = 50});
	//double_reverse_bar.move_absolute(350, 80);
	
	
	waitForLift(350);

	

	chassis.waitUntilDone();
	pros::delay(300);


	double_reverse_bar.move_absolute(0, 80);
	waitForLift(0);
	
	piston.set_value(false);
	pros::delay(200);
}

void first_stack(){
	chassis.moveToPoint(12.5, 18.0, 2000, {.forwards = false});
	chassis.waitUntilDone();
	

	chassis.turnToHeading(-180.0, 2000);
	chassis.waitUntilDone();

	chassis.moveToPoint(12.5,4.7, 4000);
	chassis.waitUntilDone();
	

	piston.set_value(true);
	double_reverse_bar.move_absolute(550, 80);
	//grabbed pin from matchloader
	


	chassis.moveToPoint(12.5, 18.0, 2000, {.forwards = false});
	chassis.waitUntilDone();
	

	chassis.turnToHeading(-90.0, 4000);
	chassis.waitUntilDone();
	
	double_reverse_bar.move_absolute(650, 70);

	chassis.moveToPoint(-16.5,18.0,4000);
	
	
	

	

	chassis.waitUntilDone();

	double_reverse_bar.move_absolute(400, 60);
	waitForLift(400);
	
	piston.set_value(false);
	pros::delay(200);
	//scores second pin
}

void two_stack(){
	chassis.moveToPoint(12.5, 18.0, 2000, {.forwards = false, .maxSpeed = 50});
	double_reverse_bar.move_absolute(0, 80);
	chassis.waitUntilDone();

	chassis.turnToHeading(-180.0, 2000);
	chassis.waitUntilDone();

	//code to get more pins onto goal

	chassis.moveToPoint(12.5,4.7, 4000);
	chassis.waitUntilDone();
	

	piston.set_value(true);
	double_reverse_bar.move_absolute(550, 80);
	//grabbed pin from matchloader
	


	chassis.moveToPoint(12.5, 18.0, 2000, {.forwards = false});
	chassis.waitUntilDone();
	

	chassis.turnToHeading(-90.0, 4000);
	chassis.waitUntilDone();
	pros::delay(500);
	double_reverse_bar.move_absolute(950, 70);

	chassis.moveToPoint(-16.5,18.0,4000, {.maxSpeed = 40, .minSpeed = 20});
	
	
	

	

	chassis.waitUntilDone();
	pros::delay(500);


	double_reverse_bar.move_absolute(700, 60);
	waitForLift(400);
	
	piston.set_value(false);
	pros::delay(200);
}



//this is the path needed to transfer the pins from right goal to the middle goal
void transfer_fn(){
	double_reverse_bar.move_absolute(376.0, 80);
	waitForLift(376.0);
	pros::delay(500);
	piston.set_value(true);
	pros::delay(500);

	double_reverse_bar.move_absolute(929.0, 20);
	waitForLift(929.0);




	chassis.moveToPoint(-6.0,18.0, 4000, {.forwards =false,.maxSpeed=30});
	chassis.waitUntilDone();

	pros::delay(500);

	chassis.moveToPose(-43.7, 62.2, -48.4, 4000);
	double_reverse_bar.move_absolute(929.0, 80);

	chassis.waitUntilDone();

	double_reverse_bar.move_absolute(587.0, 80);
	waitForLift(587.0);
	piston.set_value(false);
	pros::delay(500);
	chassis.moveToPoint(-43.7, 52.2, 4000, {.forwards =false,.maxSpeed=30});
	//double_reverse_bar.move_absolute(500, 30);
	//chassis.waitUntilDone();
	//double_reverse_bar.move_absolute(376.0, 30);
	//waitForLift(376.0);
	//pros::delay(100);
	//piston.set_value(false);
	//pros::delay(500);
	//chassis.movetoPose(0,0,0,4000);

}
double transfer_height = 376.0;

void skills_autonRoutine(){
	
	auton_done = false;

	initial_pin();
	first_stack();
	//two_stack();
	//transfer_fn();

	auton_done = true;
}

void skills_sautonRoutine(){
	auton_done = false;

	piston.set_value(true);
	pros::delay(500);
	
	chassis.moveToPoint(0,18.0, 4000);
	double_reverse_bar.move_absolute(350, 80);
	chassis.turnToHeading(-90, 2000);
	chassis.waitUntilDone();
	chassis.moveToPoint(-17.0, 18.0, 4000, {.maxSpeed = 60, .minSpeed = 20});
	
	//chassis.moveToPoint(-17.8, 18.0, 4000, {.maxSpeed = 60, .minSpeed = 20});

	//chassis.moveToPose(-17.8,18.0,-90.0,4000, { .minSpeed = 50});
	//double_reverse_bar.move_absolute(350, 80);
	
	
	waitForLift(350);

	

	chassis.waitUntilDone();
	pros::delay(300);


	double_reverse_bar.move_absolute(0, 80);
	waitForLift(0);
	
	piston.set_value(false);
	pros::delay(200);
	//scores first pin


	chassis.moveToPoint(12.5, 18.0, 2000, {.forwards = false});
	chassis.waitUntilDone();
	

	chassis.turnToHeading(-180.0, 2000);
	chassis.waitUntilDone();

	chassis.moveToPoint(12.5,4.7, 4000);
	chassis.waitUntilDone();
	

	piston.set_value(true);
	double_reverse_bar.move_absolute(550, 80);
	//grabbed pin from matchloader
	


	chassis.moveToPoint(12.5, 18.0, 2000, {.forwards = false});
	chassis.waitUntilDone();
	

	chassis.turnToHeading(-90.0, 4000);
	chassis.waitUntilDone();
	
	double_reverse_bar.move_absolute(650, 70);

	chassis.moveToPoint(-16.5,18.0,4000);
	
	
	

	

	chassis.waitUntilDone();

	double_reverse_bar.move_absolute(400, 60);
	waitForLift(400);
	
	piston.set_value(false);
	pros::delay(200);
	//scores second pin

	chassis.moveToPoint(12.5, 18.0, 2000, {.forwards = false, .maxSpeed = 50});
	double_reverse_bar.move_absolute(0, 80);
	chassis.waitUntilDone();

	chassis.turnToHeading(-180.0, 2000);
	chassis.waitUntilDone();

	//code to get more pins onto goal

	chassis.moveToPoint(12.5,4.7, 4000);
	chassis.waitUntilDone();
	

	piston.set_value(true);
	double_reverse_bar.move_absolute(550, 80);
	//grabbed pin from matchloader
	


	chassis.moveToPoint(12.5, 18.0, 2000, {.forwards = false});
	chassis.waitUntilDone();
	

	chassis.turnToHeading(-90.0, 4000);
	chassis.waitUntilDone();
	pros::delay(500);
	double_reverse_bar.move_absolute(950, 70);

	chassis.moveToPoint(-16.5,18.0,4000, {.maxSpeed = 40, .minSpeed = 20});
	
	
	

	

	chassis.waitUntilDone();
	pros::delay(500);


	double_reverse_bar.move_absolute(700, 60);
	waitForLift(400);
	
	piston.set_value(false);
	pros::delay(200);

	transfer_fn();

	auton_done = true;
}

void new_autoRoutine(){
	//match auton routine to score double pin
	auton_done = false;

	piston.set_value(true);
	pros::delay(500);
	
	chassis.moveToPoint(0,18.0, 4000);
	double_reverse_bar.move_absolute(350, 80);
	chassis.turnToHeading(-90, 2000);
	chassis.waitUntilDone();
	chassis.moveToPoint(-17.8, 18.0, 4000, {.maxSpeed = 60, .minSpeed = 20});
	
	//chassis.moveToPoint(-17.8, 18.0, 4000, {.maxSpeed = 60, .minSpeed = 20});

	//chassis.moveToPose(-17.8,18.0,-90.0,4000, { .minSpeed = 50});
	//double_reverse_bar.move_absolute(350, 80);
	
	
	waitForLift(350);

	

	chassis.waitUntilDone();
	pros::delay(300);


	double_reverse_bar.move_absolute(0, 80);
	waitForLift(0);
	
	piston.set_value(false);
	pros::delay(200);
	//scores first pin


	chassis.moveToPoint(12.5, 18.0, 2000, {.forwards = false});
	chassis.waitUntilDone();
	

	chassis.turnToHeading(-180.0, 2000);
	chassis.waitUntilDone();

	chassis.moveToPoint(12.5,4.7, 4000);
	chassis.waitUntilDone();
	

	piston.set_value(true);
	double_reverse_bar.move_absolute(550, 80);
	//grabbed pin from matchloader
	


	chassis.moveToPoint(12.5, 18.0, 2000, {.forwards = false});
	chassis.waitUntilDone();
	

	chassis.turnToHeading(-90.0, 4000);
	chassis.waitUntilDone();
	
	double_reverse_bar.move_absolute(650, 70);

	chassis.moveToPoint(-16.5,18.0,4000);
	
	
	

	

	chassis.waitUntilDone();

	double_reverse_bar.move_absolute(400, 60);
	waitForLift(400);
	
	piston.set_value(false);
	pros::delay(200);
	//scores second pin

	chassis.moveToPose(12.5, 18.0, -90.0, 2000, {.forwards = false});
	chassis.waitUntilDone();

	chassis.turnToHeading(-180.0, 2000);
	chassis.waitUntilDone();
	//moves to infront of matchloader so driver control begins in good position

	auton_done = true;
}

void autonRoutine () {
	//match auton to score 1 pin; for sure works and is tested
	auton_done = false;
	piston.set_value(true);
	pros::delay(500);
	
	chassis.moveToPose(0,26.5,0,4000);
	double_reverse_bar.move_absolute(350, 80);
	
	waitForLift(350);

	

	chassis.waitUntilDone();

	double_reverse_bar.move_absolute(10, 80);
	waitForLift(0);
	
	piston.set_value(false);
	pros::delay(200);

	//double_reverse_bar.move_absolute(350, 80);
	//waitForLift(350);

	chassis.moveToPose(0, 16.5, 0, 2000, {.forwards = false});
	pros::delay(200);
	chassis.turnToHeading(-22.0, 2000);
	pros::delay(200);

	//lemlib::Pose p = chassis.getPose();
	//chassis.moveToPose(13.0, 1.4, -111.3, 8000, {.forwards = false});

	chassis.moveToPose(13.0, 1.4, -22.0, 8000, {.forwards = false});
	//chassis.moveToPose(7.5, -2.0, -22, 3000, {.forwards = false});


	chassis.waitUntilDone();
	chassis.turnToHeading(-111.3, 2000);
	chassis.waitUntilDone();

	


	//double heading = -22.0 * M_PI / 180.0;   // degrees to radians
	//double dist = 20.0;

	// forward direction is (sin h, cos h), so going backwards subtracts it
	//double targetX = p.x - dist * std::sin(heading);
	//double targetY = p.y - dist * std::cos(heading);

	//chassis.moveToPose(targetX, targetY, heading, 3000, {.forwards = false});
	//chassis.waitUntilDone();
	
	auton_done = true;
}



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
	//intake.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
	//claw.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	double_reverse_bar.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD,0);
	double_reverse_bar.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD,1);
	pros::lcd::initialize();
	
	imu_1.reset();
	//imu_2.reset();

	pros::lcd::register_btn1_cb(on_center_button);
	
    chassis.calibrate();
	//pros::Task claw_task(claw_move_pid, nullptr);*/
	double_reverse_bar.tare_position();
	
	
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

void skills_autonomous() {
    chassis.setPose(0, 0, 0);   // routine assumes it starts here, so place the robot first

    pros::Task lift_display([]() {
        while (true) {
            lemlib::Pose pose = chassis.getPose();
            pros::lcd::print(0, "X: %.1f Y: %.1f", pose.x, pose.y);
            pros::lcd::print(1, "Heading: %.1f", pose.theta);
            pros::lcd::print(2, "Lift Position: %.1f", double_reverse_bar.get_position(0));
            pros::delay(20);
        }
    });

    auton_done = false;
    pros::Task skills_task(skills_autonRoutine);

    int start = pros::millis();
    while (!auton_done &&
           pros::millis() - start < 60000 &&
           !master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {   // DOWN aborts
        pros::delay(10);
    }

    if (!auton_done) {          // timed out or aborted
        skills_task.remove();
        chassis.cancelAllMotions();
    }

    left_mg.brake();
    right_mg.brake();
    double_reverse_bar.brake();
    lift_display.remove();
}


void autonomous() {
	
	    pros::Task lift_display([]() {
        while (true) {
            lemlib::Pose pose = chassis.getPose();

		pros::lcd::print(0, "X: %.1f Y: %.1f", pose.x, pose.y);
		pros::lcd::print(1, "Heading: %.1f", pose.theta);
		pros::lcd::print(2, "Lift Position: %.1f", double_reverse_bar.get_position(0));
		pros::delay(20);
        }
    });
		
		auton_done = false;
		pros::Task auton_task(new_autoRoutine);
		//pros::Task auton_task(autonRoutine);
		
		int start = pros::millis();
    	while (auton_task.get_state() != pros::E_TASK_STATE_DELETED &&
           pros::millis() - start < 15000) {
        pros::delay(10);
   		 }

		 if (!auton_done) {
			auton_task.remove();
			chassis.cancelAllMotions();
		 }

    // hard stop, whether it finished or timed out
    	
   		chassis.cancelAllMotions();
    	left_mg.brake();
    	right_mg.brake();
    	double_reverse_bar.brake();
    	
	//piston.set_value(true);
	//pros::delay(500);
	
	//chassis.moveToPose(0,26.5,0,4000);
	//double_reverse_bar.move_absolute(350, 80);
	
	//waitForLift(350);

	//pros::delay(500);

	//double_reverse_bar.move_absolute(10, 80);
	//waitForLift(0);
	
	//piston.set_value(false);
	//pros::delay(400);
	
	//chassis.moveToPose(0, 16.5, 0, 2000, {.forwards = false});
	//pros::delay(200);
	//chassis.turnToHeading(-22.0, 2000);
	//pros::delay(200);
	
	//chassis.moveToPose(13.0, 1.4, -111.3, 8000, {.forwards = false});





}
double lift_max = 2100.0;

int a(){
	chassis.moveToPose(0,-17.2,0,100000);
	pros::delay(500);
	chassis.turnToHeading(34.9,100000);
	pros::delay(500);
	chassis.moveToPose(-2.2,-22.9,34.9,100000);
	return 0;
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
 double target_claw_up = 579.40;
 double target_claw_down = 211.64;

double slew(double target, double prev, double step) {
    double delta = target - prev;
    if (delta > step) return prev + step;
    if (delta < -step) return prev - step;
    return target;
}




 void opcontrol() {
	double prev_left = 0.0;
	double prev_right = 0.0;
	double prev_dir = 0.0;
	const double slew_step = 15.0; 
	//pros::Task claw_task_pid(claw_task_move);
	while (true) {
		
		double lift_position = (double_reverse_bar.get_position(0));
		
		double voltage_ramping = (-(3.81 * lift_position) + 12000.0) /(12000.0 / 127.0);

		lemlib::Pose pose = chassis.getPose();

		pros::lcd::print(0, "X: %.1f Y: %.1f", pose.x, pose.y);
		pros::lcd::print(1, "Heading: %.1f", pose.theta);
		pros::lcd::print(2, "Lift Position: %.1f", lift_position);
		
		double dir = master.get_analog(ANALOG_LEFT_Y);    // Gets amount forward/backward from left joystick
		double turn = master.get_analog(ANALOG_LEFT_X); 
			
		if (master.get_analog(ANALOG_RIGHT_Y) > 0) {
			double_reverse_bar.move_voltage(master.get_analog(ANALOG_RIGHT_Y) * (12000.0 / 127.0));
			claw_target.store(target_claw_up);
		claw_new_target.store(true);
		claw_pid_enabled.store(true);
		}
		else if (master.get_analog(ANALOG_RIGHT_Y) < 0) {
			double_reverse_bar.move_voltage(master.get_analog(ANALOG_RIGHT_Y) * (12000.0 / 127.0));
			//
		}
		else {
			double_reverse_bar.brake();
		}

		dir = slew(dir, prev_dir, slew_step);

		double left_input  = std::clamp(dir + turn, -voltage_ramping, voltage_ramping);
		double right_input = std::clamp(dir - turn, -voltage_ramping, voltage_ramping);

		//left_input  = slew(left_input,  prev_left,  slew_step);
		//right_input = slew(right_input, prev_right, slew_step);

		//prev_left  = left_input;
		//prev_right = right_input;

		prev_dir = dir;

		left_mg.move(left_input);
		right_mg.move(right_input);                 // Sets right motor voltage
        
		if (master.get_digital(DIGITAL_L1) == 1) {
			//intake.move_voltage(12000.0);
			//claw_intake.move_voltage(12000.0);
			piston.set_value(true);
		}
		else if (master.get_digital(DIGITAL_L2) == 1) {
			//intake.move_voltage(-12000.0);
			//claw_intake.move_voltage(-12000.0);
			piston.set_value(false);
		}
		else {
			//intake.brake();
			//claw_intake.brake();
		}

		if (master.get_digital_new_press(DIGITAL_R1)) {
			claw_target.store(target_claw_up);
			claw_new_target.store(true);
			claw_pid_enabled.store(true);
		}
		else if (master.get_digital_new_press(DIGITAL_R2)) {
			claw_target.store(target_claw_down);
			claw_new_target.store(true);
			claw_pid_enabled.store(true);
		}

// Y / X: manual control (hold to move)
		if (master.get_digital(DIGITAL_X)) {
			claw_pid_enabled.store(false);       // cancels any preset move
			controller_input.store(-12000.0);
		}
		else if (master.get_digital(DIGITAL_B)) {
			claw_pid_enabled.store(false);
			controller_input.store(12000.0);
		}
		else {
			controller_input.store(0.0);         // belongs to X/Y, not R1/R2
		}
		
		if (master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
			left_mg.brake();
    		right_mg.brake();
    		double_reverse_bar.brake();
			break;
		}

		if (master.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT) &&
    master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
    skills_autonomous();
    prev_dir = 0.0;   // reset the slew state after the routine
}

		pros::delay(20);                               // Run for 20 ms then update
	}
}

