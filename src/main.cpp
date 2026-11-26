#include "main.h"
ASSET(path_txt); // means path
// --- Motors ---
// Standard PROS motor groups. (Negative ports reverse the motor)
MotorGroup leftMotors({1, 9});
MotorGroup rightMotors({-2, -10});

MotorGroup intakeMotors({8,-3});
Motor intakeLiftMotor(-5);
Motor trayLiftMotor(7);


// --- Drivetrain Configuration ---
Drivetrain drivetrain(&leftMotors, // left motor group
                      &rightMotors, // right motor group
                      12.0, // track width (12 inches)
                      Omniwheel::NEW_4, // using new 4" omnis
                      200, // drivetrain rpm
                      2); // horizontal drift (2 is standard for normal drive) 


// --- Odometry Sensors ---
Imu imu(17); // port 17 
OdomSensors sensors(nullptr, // vertical tracking wheel 1
                    nullptr, // vertical tracking wheel 2
                    nullptr, // horizontal tracking wheel 1
                    nullptr, // horizontal tracking wheel 2
                    &imu); // inertial sensor

// --- PID Controllers ---
// Placeholder values - you will need to tune these!
// ControllerSettings(kP,kI,kD, windup, smallError, smallErrorTime, largeError, largeErrorTime, slew);
/* ControllerSettings lateral_controller(7, 0, 5, 3, 1, 100, 3, 500, 20);
ControllerSettings angular_controller(6, 0, 9, 3, 1, 100, 3, 500, 10); */
ControllerSettings lateral_controller(
    10,
    0,
    3,
    3,
    1,
    100,
    3,
    500,
    20
);

ControllerSettings angular_controller(
    2,
    0,
    10,
    3,
    1,
    100,
    3,
    500,
    0
);

// --- Initialize Chassis ---
Chassis chassis(drivetrain, lateral_controller, angular_controller, sensors);

AIVision ai_vision(3); // port 16



Distance distance_sensor(14);


/**
 * A callback function for LLEMU's center button.
 */
void on_center_button() {
    static bool pressed = false;
    pressed = !pressed;
    if (pressed) {
        lcd::set_text(2, "I was pressed!");
    } else {
        lcd::clear_line(2);
    }
}

/**
 * Runs initialization code.
 */
void initialize() {
    lcd::initialize();
    lcd::set_text(1, "Hello BH Student!");
    lcd::register_btn1_cb(on_center_button);

    //encoder limits
    intakeLiftMotor.tare_position(); //set current position to 0
    trayLiftMotor.tare_position(); //set current position to 0

    //set brakes

    intakeLiftMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    trayLiftMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);


    // Calibrate the chassis (calibrates the IMU and starts odometry)
    chassis.calibrate(); 

    ai_vision.enable_detection_types(pros::AivisionModeType::tags);

    
}



void disabled() {}

void competition_initialize() {}

void autonomous() {
    
    
}



/* void follow_path(){
    chassis.setPose(0,0,0);  // changws
    chassis.follow(path_txt, 9, 30000);      //changel
    chassis.waitUntilDone();
} 
    */

/**
 * Runs the operator control code.
 */
void opcontrol() {
    // Thanks to PROS_USE_SIMPLE_NAMES, we can just say CONTROLLER_MASTER
    Controller master(CONTROLLER_MASTER);
    //speed limits
    const int INTAKE_SPEED = 130;
    const int ARM_UP_SPEED = 100;
    const int ARM_DOWN_SPEED = 70;
    const int TRAY_OUT_SPEED = 50;
    const int TRAY_IN_SPEED = 70;



    //Encoder limits (hard stops)
    const double LIFT_MAX_POS = 3000.0; //in degrees
    const double TRAY_MAX_POS = 1750.0; 

   const double kP = 0.5;
   const int CENTER_FOV_X = 160; 

   

    while (true) { //loop

        pros::lcd::print(1, "Dist: %d mm | Size: %d",
            distance_sensor.get(), 
            distance_sensor.get_object_size()
        );
        pros::lcd::print(2, "Speed: %.2f m/s",
            distance_sensor.get_object_velocity()
        );
        
        auto objects = ai_vision.get_all_objects();
        bool found_tag = false;
        double target_x = 0;
        double obj_id = -1;
        

        if (objects.size()==0) {
            pros::lcd::set_text(1,"(No) Apriltags detected");
        } else {
            for (auto &obj : objects) {
                double x0 = obj.object.tag.x0; // Bottom-left
                
                double x1 = obj.object.tag.x1; // Bottom-right
                
                target_x = (x0 + x1)/2.0;

                pros::lcd::print(1, "ID:%d CenterX:%.1f",
                    obj.id,
                    target_x
                );
                found_tag = true;
                obj_id = obj.id;
                break;

            }
            
        }
        double error = CENTER_FOV_X - target_x;
        if (master.get_digital(DIGITAL_LEFT) && found_tag) {
            
            int turn_speed = 0;

            //center the tag with 15 pixels
            if (std::abs(error)>15){
                turn_speed = error * kP;
            } else {

                if (obj_id == 2) {   
                    chassis.turnToHeading(90, 2000); // turn right 90 degrees
                    pros::lcd::set_text(2, "Right");   
                             /** turn a specific direction,   **/                      
                        
                } else if (obj_id == 7) {
                    pros::lcd::set_text(2, "Left");
                    chassis.turnToHeading(-90, 2000); // turn left 90 degrees
                } else if (obj_id == 3) {
                    pros::lcd::set_text(2, "Tag 3 centered");
                } else {
                    pros::lcd::set_text(2, "Unknown tag centered");
                }
            }
            
            chassis.arcade(0, turn_speed);

        }
        else{
            int throttle = master.get_analog(ANALOG_LEFT_Y);
            int turn = master.get_analog(ANALOG_RIGHT_X);
            chassis.arcade(throttle, turn);
        }

       /* int throtle = master.get_analog(ANALOG_LEFT_Y);
        int turn = master.get_analog(ANALOG_RIGHT_X);


        chassis.curvature(throtle, turn);

        
        // --- Metric Movement Test (~30cm) ---
        if (master.get_digital_new_press(DIGITAL_X)) {
         /*  chassis.setPose(0, 0, 0);
            chassis.moveToPoint(0, 11.81, 2000);
            chassis.waitUntilDone(); */ 
           /*  follow_path();
            // chassis.moveToPoint(0, 24, 2000);
            // chassis.turnToHeading(90, 2000);
        }

       /* //Intake control
        if (master.get_digital(DIGITAL_R2)) { 
            intakeMotors.move(INTAKE_SPEED);
        } else if (master.get_digital(DIGITAL_L2)) {
            intakeMotors.move(-INTAKE_SPEED);
        } else {
            intakeMotors.brake();
        }

       /* //Get Motor Positions 
        double currentLiftPos = intakeLiftMotor.get_position();
        double currentTrayPos = trayLiftMotor.get_position();

       /* //Lift Arm
        if (master.get_digital(DIGITAL_R1) && currentLiftPos < LIFT_MAX_POS) { //arm up
            intakeLiftMotor.move(ARM_UP_SPEED);
        } else if (master.get_digital(DIGITAL_L1) && currentLiftPos > 0) { //arm down
            intakeLiftMotor.move(-ARM_DOWN_SPEED);
        } else {
            intakeLiftMotor.brake();
        }

       /* //Tray motor
        if (master.get_digital(DIGITAL_UP) && currentTrayPos < TRAY_MAX_POS) { 
            trayLiftMotor.move(TRAY_OUT_SPEED);
        } else if (master.get_digital(DIGITAL_DOWN) && currentTrayPos > 0) { 
            trayLiftMotor.move(-TRAY_IN_SPEED);
        } else {
            trayLiftMotor.brake();
        }
        */ 
        
        pros::delay (100);
    }
        
    
}
