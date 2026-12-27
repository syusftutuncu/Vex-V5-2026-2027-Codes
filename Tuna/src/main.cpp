#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep

// controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);

// motor groups
pros::MotorGroup leftMotors({3, 4}, pros::MotorGearset::blue); // left motor group - ports 
pros::MotorGroup rightMotors({-1, -2}, pros::MotorGearset::blue); // right motor group - ports

//Motors
pros::Motor Claw(16, pros::MotorGearset::green); // flywheel motor - port 17
pros::Motor ClawYukariAsagi(20, pros::MotorGearset::green); // arm motor - port 16
pros::Motor Intake(-8, pros::MotorGearset::green); // intake motor - port 7
pros::Motor Lift1(-11, pros::MotorGearset::green);
pros::Motor Lift2(15, pros::MotorGearset::green);


// Inertial Sensor on port 21
pros::Imu imu(6);

// tracking wheels
// horizontal tracking wheel encoder. Rotation sensor, port 20, not reversed
// pros::Rotation horizontalEnc(20);
// vertical tracking wheel encoder. Rotation sensor, port 11, reversed
pros::Rotation verticalEnc(5);
// horizontal tracking wheel. 2.75" diameter, 5.75" offset, back of the robot (negative)
//lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_275, -5.75);
// vertical tracking wheel. 2.75" diameter, 2.5" offset, left of the robot (negative)
lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_2, -2.5);

// drivetrain settings
lemlib::Drivetrain drivetrain(&leftMotors, // left motor group
                              &rightMotors, // right motor group
                              13.5, // 13.5 inch track width
                              lemlib::Omniwheel::NEW_275, // using new 2.75" omnis
                              450, // drivetrain rpm is 450
                              8 // horizontal drift is 8. If we had just omni wheels, it would have been 2
);

// lateral motion controller
lemlib::ControllerSettings linearController(7, // proportional gain (kP)
                                            0, // integral gain (kI)
                                            40, // derivative gain (kD)
                                            0, // anti windup
                                            0, // small error range, in inches
                                            0, // small error range timeout, in milliseconds
                                            0, // large error range, in inches
                                            0, // large error range timeout, in milliseconds
                                            0 // maximum acceleration (slew)
);

// angular motion controller
lemlib::ControllerSettings angularController(8, // proportional gain (kP)
                                             0, // integral gain (kI)
                                             63, // derivative gain (kD)
                                             0, // anti windup
                                             0, // small error range, in degrees
                                             0, // small error range timeout, in milliseconds
                                             0, // large error range, in degrees
                                             0, // large error range timeout, in milliseconds
                                             0 // maximum acceleration (slew)
);

// sensors for odometry
lemlib::OdomSensors sensors(&vertical, // vertical tracking wheel
                            nullptr, // vertical tracking wheel 2, set to nullptr as we don't have a second one
                            nullptr, // horizontal tracking wheel
                            nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu // inertial sensor
);

// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttleCurve(3, // joystick deadband out of 127
                                     10, // minimum output where drivetrain will move out of 127
                                     1.019 // expo curve gain
);

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steerCurve(3, // joystick deadband out of 127
                                  10, // minimum output where drivetrain will move out of 127
                                  1.019 // expo curve gain
);

// create the chassis
lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);

//Some Functions
void LiftHareket(int Goal) {
    Lift1.move_absolute(Goal, 100);
    Lift2.move_absolute(Goal, 100);
}

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors

    // the default rate is 50. however, if you need to change the rate, you
    // can do the following.
    // lemlib::bufferedStdout().setRate(...);
    // If you use bluetooth or a wired connection, you will want to have a rate of 10ms

    // for more information on how the formatting for the loggers
    // works, refer to the fmtlib docs

    // thread to for brain screen and position logging
    pros::Task screenTask([&]() {
        while (true) {
            // print robot location to the brain screen
            pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
            // log position telemetry
            lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());
            // delay to save resources
            pros::delay(50);
        }
    });
}

/**
 * Runs while the robot is disabled
 */
void disabled() {}

/**
 * runs after initialize if the robot is connected to field control
 */
void competition_initialize() {}


void autonomous() {
    chassis.setPose(0, 0, 0);
    ClawYukariAsagi.set_zero_position(0);
    Lift1.set_zero_position(0);
    Lift2.set_zero_position(0);

    ClawYukariAsagi.move_absolute(-825, 100);
    chassis.moveToPose(-22.7, -16.3, 90, 1900, lemlib::MoveToPoseParams{.forwards = false});
    pros::delay(1900);
    Claw.move(127);
    pros::delay(500);
    Claw.move(0);
    ClawYukariAsagi.move_absolute(-1200, 100);
    pros::delay(200);
    chassis.moveToPoint(-5, -15.5, 600, lemlib::MoveToPointParams{.forwards = true}); 
    chassis.turnToHeading(0,700);
    Lift1.move_absolute(500,200);
    Lift2.move_absolute(500,200);
    pros::delay(200);
    Lift1.move_absolute(0,200);
    Lift2.move_absolute(0,200);
    
    chassis.moveToPose(-5, 15, 0, 1500);
    /*chassis.moveToPoint(0, 15, 700);
    pros::delay(300);*/
    chassis.moveToPoint(-5, -10, 300, lemlib::MoveToPointParams{.forwards = false, .minSpeed = 90});
    pros::delay(300);
    chassis.moveToPoint(-5, 15, 700);
    pros::delay(300);
    //chassis.moveToPoint(0, -3, 500, lemlib::MoveToPointParams{.forwards = false});

    chassis.moveToPose(-26, -34.8, 58.5, 1700, lemlib::MoveToPoseParams{.forwards = false}); 
    pros::delay(1700);
    Claw.move(-127);
    ClawYukariAsagi.move_absolute(-250, 100);
    pros::delay(900);
    Claw.move(0);
    ClawYukariAsagi.move_absolute(-790, 100);
    Lift1.move_absolute(1650, 200);
    Lift2.move_absolute(1650, 200);
    chassis.moveToPose(-35, -15.5, 175, 2500, lemlib::MoveToPoseParams{.forwards= false});
    pros::delay(2500);
    Lift1.move_absolute(1100, 200);
    Lift2.move_absolute(1100, 200);
    pros::delay(500);
    Claw.move(127);
    Lift1.move_absolute(2000, 200);
    Lift2.move_absolute(2000, 200);
    pros::delay(800);
    ClawYukariAsagi.move_absolute(-1200, 200);
    Lift1.move_absolute(0, 200);
    Lift2.move_absolute(0, 200);
    Claw.move(0);
    chassis.moveToPoint(-34, -33, 900);
    chassis.moveToPose(-53, -19, 140, 2500, lemlib::MoveToPoseParams{.forwards= false});
    pros::delay(2500);
    Claw.move(-127);
    ClawYukariAsagi.move_absolute(-250, 100);
    pros::delay(900);
    Claw.move(0);
    ClawYukariAsagi.move_absolute(-820, 100);
    Lift1.move_absolute(3000, 200);
    Lift2.move_absolute(3000, 200);
    chassis.moveToPose(-39, -8.5, 280, 1800, lemlib::MoveToPoseParams{.forwards= false});
    pros::delay(1800);
    Lift1.move_absolute(1500, 200);
    Lift2.move_absolute(1500, 200);
    pros::delay(800);
    Claw.move(127);
    Lift1.move_absolute(3000, 200);
    Lift2.move_absolute(3000, 200);
    pros::delay(800);
    Claw.move(0);
    chassis.moveToPoint(-52, -6, 1000);
    chassis.moveToPose(3, -100, -50, 10000000);



    /*chassis.moveToPoint(-63, -7, 900);
    chassis.moveToPose(-66, 10, 360, 1500);
    pros::delay(800);
    Intake.move(127);
    Claw.move(127);
    pros::delay(3500);
    Intake.move(0);
    Claw.move(0);
    chassis.moveToPoint(-66, 10, 800, lemlib::MoveToPointParams{.forwards = false});
    chassis.moveToPose(-37, -7, 280, 1700, lemlib::MoveToPoseParams{.forwards = false});
    Lift1.move_absolute(4000, 200);
    Lift2.move_absolute(4000, 200);
    pros::delay(1900);
    Claw.move(127);
    pros::delay(600);
    Claw.move(0);*/


}

/**
 * Runs in driver control
 */
void opcontrol() {
    int ClawYukariAsagiFlag = 0;

    // motor brake mode should hold the arm in place once it reaches target
    ClawYukariAsagi.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    //Lift.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    Lift1.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    Lift2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    // controller
    // loop to continuously update motors
    while (true) {
        // get joystick positions
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

        // move the chassis with curvature drive
        chassis.arcade(leftY, rightX);

        //Lift control
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
            Lift1.move_velocity(127);
            Lift2.move_velocity(127);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            Lift1.move_velocity(-127);
            Lift2.move_velocity(-127);
        } else {
            Lift1.brake();
            Lift2.brake();
        }


        // L1/L2 run the intake together; LEFT runs the two loader motors oppositely
        const bool intakeForward = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
        const bool intakeReverse = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2);

        
        if (intakeForward) {
            Intake.move(127);
            Claw.move(-127);
        } else if (intakeReverse) {
            Intake.move(-127);
            Claw.move(127);
        } else {
            Intake.move(0);
            Claw.move(0);
        }

        // Claw 90 derece kontrol
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
            if (ClawYukariAsagiFlag == 0) {
                ClawYukariAsagi.move_absolute(-818, 100);
                ClawYukariAsagiFlag = 1;
            } else if (ClawYukariAsagiFlag == 1) {
                ClawYukariAsagi.move_absolute(-1500, 100);
                ClawYukariAsagiFlag = 2;
            }
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
            if (ClawYukariAsagiFlag == 1) {
                // Zaten -818 konumundaysa direkt kapat (0)
                ClawYukariAsagi.move_absolute(0, 100);
                ClawYukariAsagiFlag = 0;
            } else if (ClawYukariAsagiFlag == 2) {
                // -818 degilse (-1500 ise) once -818 konumuna getir
                ClawYukariAsagi.move_absolute(-818, 100);
                ClawYukariAsagiFlag = 1;
            }
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
            // Sadece kapatma
            ClawYukariAsagi.move_absolute(0, 100);
            ClawYukariAsagiFlag = 0;
        }

        // delay to save resources
        pros::delay(20);
    }
}