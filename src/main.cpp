#include "main.h"
#include <cmath> // Required for std::fabs and M_PI
#include <string>

// --- Variables ---
float wheel_diameter = 1.25;
float default_ki = 1;
std::string target_color = "None";
bool sorting_active = false;
bool intake_runnning=false;
float intake_speed=0;



// --- Motors ---
pros::Motor LeftDrive1(1);
pros::Motor LeftDrive2(2);
pros::Motor LeftDrive3(3);
pros::MotorGroup left_drive({1, 2, 3});

pros::Motor RightDrive1(-4); 
pros::Motor RightDrive2(-5);
pros::Motor RightDrive3(-6);
pros::MotorGroup right_drive({-4, -5, -6});

pros::IMU InertialSensor(7);
pros::Rotation Odometer(9);
pros::Optical OpticalSensor(10);

pros::Motor SortingMotor(11);
pros::Motor intakeMotor(12);

pros::ADIDigitalOut Descore('A');
pros::ADIDigitalOut OutGate('B');


pros::Controller master(pros::E_CONTROLLER_MASTER);
// --- Structure and Helper Funcs ---
struct PIDvalues {
    float kp;
    float ki;
    float kd;
};

void runningIntakeTask() {//consider adding string&
	
	OpticalSensor.set_led_pwm(100);
	while(intake_runnning){
		intakeMotor.move(intake_speed);
		while(sorting_active && target_color != "None") {
			pros::delay(400); // Allow time for LED to stabilize
			double hue = OpticalSensor.get_hue();
			// VEX Hue Ranges:
			// Red: 0-20 or 340-360
			// Blue: 200-250
			//IF RED DESIRED
			if(target_color == "red") {
				if ( hue <= 20 || hue >= 340) {
					SortingMotor.move_velocity(100);
					pros::delay(500); 
					SortingMotor.move_velocity(0);
				}
				else if (hue >= 200 && hue <= 250) {
					SortingMotor.move_velocity(-100);
					pros::delay(500); 
					SortingMotor.move_velocity(0);
				}
			}
			else if(target_color == "blue") {
				if (hue >= 200 && hue <= 250) {
					SortingMotor.move_velocity(100);
					pros::delay(500); 
					SortingMotor.move_velocity(0);
				}
				else if (hue <= 20 || hue >= 340) {
					SortingMotor.move_velocity(-100);
					pros::delay(500); 
					SortingMotor.move_velocity(0);
				}
			}
			else{
				pros::lcd::set_text(2, "Color not recognized");
			}
		}
		while(!sorting_active) {
			pros::lcd::set_text(2, "Sorting Stopped");
		}
		OpticalSensor.set_led_pwm(0); // Turn off LED to save power
	}


}

// --- MoveStraight Function ---
void MoveStraight(int target_distance, int max_velocity, int target_heading, PIDvalues driveK, PIDvalues steerK) {
    Odometer.reset_position();
    
    // Variables
    float drive_error = target_distance; 
    float last_error = 0; 
    float total_error = 0;
    
    float total_steer_error = 0; 
    float last_steer_error = 0;

    // Safety: Exit if the robot is stuck for more than 3 seconds
    int start_time = pros::millis();

    // Loop condition: 0.5 inches is a realistic physical tolerance for VEX
    while (std::fabs(drive_error) > 0.5) {
        if (pros::millis() - start_time > 5000) break; 

        // 1. Calculate distance (Rotation sensor uses 36000 units per revolution)
        float distance_inches = (Odometer.get_position() / 36000.0) * (M_PI * wheel_diameter);

        // 2. Drive PID Logic
        drive_error = target_distance - distance_inches;
        
        if (std::fabs(drive_error) < 6) {
            total_error += drive_error;
        } else {
            total_error = 0;
        }
        
        float derivative = drive_error - last_error;
        last_error = drive_error;

        float drive_power = (drive_error * driveK.kp) + (total_error * driveK.ki) + (derivative * driveK.kd);

        // Clamp velocity
        if (drive_power > max_velocity) drive_power = max_velocity;
        if (drive_power < -max_velocity)drive_power= -max_velocity;
        
        // 3. Steering PID Logic
        float steer_error = target_heading - InertialSensor.get_heading();
        
        // Normalize error (Shortest Path Logic)
        while (steer_error > 180)  steer_error -= 360;
        while (steer_error < -180) steer_error += 360;

        if (std::fabs(steer_error) < 5) {
            total_steer_error += steer_error;
        } else {
            total_steer_error = 0;
        }

        float steer_derivative = steer_error - last_steer_error;
        last_steer_error = steer_error;

        float steer_power = (steer_error * steerK.kp) + (total_steer_error * steerK.ki) + (steer_derivative * steerK.kd);

        // 4. Apply to Motors
        left_drive.move(drive_power - steer_power);
        right_drive.move(drive_power + steer_power);

        pros::delay(20); // Standard 20ms refresh for V5 motors
    }

    // Stop motors firmly
    left_drive.move_velocity(0);
    right_drive.move_velocity(0);
}

void TurnToHeading(int target_heading, int max_velocity, PIDvalues turnK) {
	//Variables
	float steer_error = target_heading - InertialSensor.get_heading();
	float last_steer_error = 0;
	float total_steer_error = 0;
	//Loop condition:
	int start_time = pros::millis();

    while (std::fabs(steer_error) > 0.5) {
        if (pros::millis() - start_time > 3000) break; 
		steer_error = target_heading - InertialSensor.get_heading();
		//Normalize error (Shortest Path Logic)
		while (steer_error > 180)  steer_error -= 360;
		while (steer_error < -180) steer_error += 360;

		if (std::fabs(steer_error) < 10) {
			total_steer_error += steer_error;
		} else {
			total_steer_error = 0;
		}
		float steer_derivative = steer_error - last_steer_error;
		last_steer_error = steer_error;


        // 2. Drive PID Logic
		float steer_power = (steer_error * turnK.kp) + (total_steer_error * turnK.ki) + (steer_derivative * turnK.kd);
		
		// Clamp velocity
		if (steer_power > max_velocity) steer_power = max_velocity;
		if (steer_power < -max_velocity)steer_power= -max_velocity;

		// 3. Apply to Motors
		left_drive.move(-steer_power);
		right_drive.move(steer_power);

		pros::delay(20); // Standard 20ms refresh for V5 motors
	}

	// Stop motors firmly
	left_drive.move_velocity(0);
	right_drive.move_velocity(0);


}

// --- Initialization ---
void initialize() {
    pros::lcd::initialize();
    
    // Set brake modes to HOLD so the robot stops exactly where the PID ends
    left_drive.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    right_drive.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    InertialSensor.reset();
    while (InertialSensor.is_calibrating()) {
        pros::delay(10);
    }
    pros::lcd::set_text(1, "Inertial Calibrated");
}

// --- Autonomous ---
void autonomous() {
	InertialSensor.reset();
    while (InertialSensor.is_calibrating()) {
        pros::delay(10);
    }
    pros::lcd::set_text(1, "Inertial Calibrated");
    // Note: Use float literals (e.g. 0.001f) for efficiency
	pros::lcd::clear_line(2);
	pros::lcd::set_text(2, "Autonomous Running");
	pros::lcd::set_text(3, "Starting Match Load");
	MoveStraight(32, 150, 0, {3.0f, 0.01f, 1.0f}, {2.1f, 0.05f, 0.2f}); // Move forward 32 inches
	TurnToHeading(-90, 90, {1.5f, 0.05f, 0.5f}); // Turn to 90 degrees
	
	
}

void opcontrol() {
	// Manual control code here
	pros::lcd::clear_line(2);
	pros::lcd::set_text(2, "Opcontrol Running");
	intake_runnning = false;
	sorting_active = false;
	pros::Task sortTask(runningIntakeTask);
	pros::lcd::set_text(3, "Descore OFF");
	pros::lcd::set_text(4, "OutGate CLOSED");
	pros::lcd::set_text(5, "Intake OFF");
	pros::lcd::set_text(6, "Sorting OFF");
	while (true) {

		// Tank drive control
		int left_power = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
		int right_power = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);
		//make it so R1 being pressed turns descore high, annd L1 turns it low
		if(master.get_digital(pros::E_CONTROLLER_DIGITAL_R1)){
			Descore.set_value(true);
			pros::lcd::set_text(3, "Descore ON");
		}
		else if(master.get_digital(pros::E_CONTROLLER_DIGITAL_R2)){
			Descore.set_value(false);
			pros::lcd::set_text(3, "Descore OFF");
		}
		// Outgate control
		if(master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)){
			OutGate.set_value(true);
			pros::lcd::set_text(4, "OutGate OPEN");
		}
		else if(master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)){
			OutGate.set_value(false);
			pros::lcd::set_text(4, "OutGate CLOSED");
		}	
		//inake control
		if(master.get_digital(pros::E_CONTROLLER_DIGITAL_X)){
			intake_speed=100;
			intake_runnning=true;
			sorting_active=false;
			pros::lcd::set_text(5, "Intake ON");
			pros::lcd::set_text(6, "Sorting OFF");

		}
		else if(master.get_digital(pros::E_CONTROLLER_DIGITAL_Y)){
			intake_speed=100;
			intake_runnning=true;
			sorting_active=true;
			pros::lcd::set_text(5, "Intake ON");
			pros::lcd::set_text(6, "Sorting ON");
		}		
		else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_B)){
			intake_runnning=false;
			sorting_active=false;
			pros::lcd::set_text(5, "Intake OFF");
			pros::lcd::set_text(6, "Sorting OFF");
		}

		
		left_drive.move(left_power*2);
		right_drive.move(right_power*2);
		
		pros::delay(20); // Standard 20ms refresh
	}
}	

