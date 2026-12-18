
#include <algorithm>
#include <cmath>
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
ControllerSettings angular_controller(6, 0, 9, 3, 1, 100, 3, 500, 10);  */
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
 **/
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
 * Runs initialization code. **/
 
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
 * Runs the operator control code. **/
 
void opcontrol() {
    // Thanks to PROS_USE_SIMPLE_NAMES, we can just say CONTROLLER_MASTER
    const double TURN_WIDTH_THRESHOLD =70;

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
   const int CENTER_TOLERANCE = 15; //pixels

   int last_acted_id=-1; 


   

    while (true) { //loop //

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
        int obj_id = -1; //(og c)
        double tag_width = 0;

        if (objects.size()==0) {
            pros::lcd::set_text(1,"(No) Apriltags detected")
            ;
            chassis.arcade(35, 0);
        } else {
            for (auto &obj : objects) {
                double x0 = obj.object.tag.x0;
                double y0 = obj.object.tag.y0;

                double x1 = obj.object.tag.x1;
                double y1 = obj.object.tag.y1;

                double x2 = obj.object.tag.x2;
                double y2 = obj.object.tag.y2;

                double x3 = obj.object.tag.x3;
                double y3 = obj.object.tag.y3;

                // Find the left, right, top, and bottom edges
                double minX = std::min({x0, x1, x2, x3});
                double maxX = std::max({x0, x1, x2, x3});

                double minY = std::min({y0, y1, y2, y3});
                double maxY = std::max({y0, y1, y2, y3});

                // Calculate tag size
                tag_width = maxX - minX;
                double tag_height = maxY - minY;

                // Calculate center of tag
                target_x = (x0 + x1 + x2 + x3) / 4.0;

                obj_id = obj.id;
                found_tag = true;

                pros::lcd::print(1, "ID:%d Width:%.1f Height:%.1f",
                    obj_id, tag_width, tag_height);

                break;
            }
            
        }
        double error = CENTER_FOV_X - target_x;
        //master.get_digital(DIGITAL_LEFT) && 
        if (found_tag) {
           

            // STEP 1: Center the AprilTag
            if (std::abs(error) > CENTER_TOLERANCE) {

                int turn_speed = error * kP;
                chassis.arcade(0, -turn_speed);

            }

            // STEP 2: Check if the tag is close enough
            else if (tag_width < TURN_WIDTH_THRESHOLD) {

                // Tag is still far away: move forward
                chassis.arcade(35, 0);

            }

            // STEP 3: Tag is close: stop and turn
            else {

                chassis.arcade(0, 0);

                if (obj_id == 9) {

                    pros::lcd::set_text(2, "Right");
                    chassis.turnToHeading(90, 2000, {.maxSpeed=60});

                }

                if (obj_id == 14) {

                    pros::lcd::set_text(2, "Left");
                    chassis.turnToHeading(-90, 2000, {.maxSpeed=60});

                }
                else {

                    pros::lcd::set_text(2, "Unknown tag");
                    chassis.arcade(50, 0);
                }
            }
        }
        pros::delay (100);
    }
        
}