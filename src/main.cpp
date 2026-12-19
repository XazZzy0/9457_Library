/*
 TEAM NAME:


 TEAM NUMBER:
  

 TEAM MEMBERS:
  1. 
  2.
  3
*/

#include "9457Lib.h"

using namespace vex;

// === Object specification ===
// Need these by Default for VEXcode to work properly, do not delete these objects
competition Competition; 
controller Controller(primary);
brain Brain;

//(ratio 6_1 = 600 rpm/blue cart, ratio 18_1 = 200 rpm/green cart, ratio 36_1 = 100 rpm/red cart)
motor testmotor = motor(PORT18, ratio18_1, false); // example extra motor
motor LF = motor(PORT16, ratio6_1, true); // front left motor 
motor LM = motor(PORT6, ratio6_1, true);  // middle left motor
motor LR = motor(PORT5, ratio6_1, false); // rear left motor
motor RF = motor(PORT14, ratio6_1, false); // front right motor
motor RM = motor(PORT4, ratio6_1, false);  // middle right motor
motor RR = motor(PORT3, ratio6_1, true);  // rear right motor
motor_group leftMotors = motor_group( LF, LM, LR ); // motor group for left side of chassis
motor_group rightMotors = motor_group( RF, RM, RR ); // motor group for right side of chassis

rotation testRot = rotation(PORT19, true); // example extra rotation sensor
rotation vDead = rotation(PORT20, false); // example vertical deadwheel rotation sensor (delete if not neccseary)
rotation hDead = rotation(PORT21, false); // example vertical deadwheel rotation sensor (delete if not neccseary)
inertial IMU = inertial(PORT2); // IMU sensor for heading and rotation (delete if not neccseary)

// === Global Library specification ===
// This is how you declare these library classes, the "&" keys are references to your objects.
chassis DB(&leftMotors, &rightMotors, &IMU, systemHz);    // Creating a chassis class 
  // options:
     //1. chassis DB(&leftMotors, &rightMotors, systemHz) -> Basic no deadwheel odometry
     //2. chassis DB(&leftMotors, &rightMotors, &IMU, systemHz) -> Basic no deadwheel odometry with IMU
botOdom Robot(&vDead, 0, &hDead, 0, &IMU, systemHz);      // Creating a odom class with 2 Offset Deadwheels and an IMU
  // options:
     //1. chassis DB(&leftMotors, &rightMotors, systemHz) -> Basic no deadwheel odometry
     //2. chassis DB(&leftMotors, &rightMotors, &IMU, systemHz) -> Basic no deadwheel odometry with IMU
controlMotor PIDMotor(&testmotor, systemHz);              // Creating a controlMotor class

// === Global storage variables ===
TEAMCOLOR setColor = emptyColor;                    // Set your Color (RED, BLUE)
AUTONSET setAuton = emptyAuton;                     // Set your Auton (LEFT, RIGHT, SKILLS)

/*
███████╗██╗   ██╗███╗   ██╗ ██████╗████████╗██╗ ██████╗ ███╗   ██╗███████╗
██╔════╝██║   ██║████╗  ██║██╔════╝╚══██╔══╝██║██╔═══██╗████╗  ██║██╔════╝
█████╗  ██║   ██║██╔██╗ ██║██║        ██║   ██║██║   ██║██╔██╗ ██║███████╗
██╔══╝  ██║   ██║██║╚██╗██║██║        ██║   ██║██║   ██║██║╚██╗██║╚════██║
██║     ╚██████╔╝██║ ╚████║╚██████╗   ██║   ██║╚██████╔╝██║ ╚████║███████║
╚═╝      ╚═════╝ ╚═╝  ╚═══╝ ╚═════╝   ╚═╝   ╚═╝ ╚═════╝ ╚═╝  ╚═══╝╚══════╝
*/

// This is a smaller custom function for an update callback

void odomUpdate ( void ){
  odomTrackCall(&Robot, &vDead, &hDead, &IMU, false);
}

void aSyncGroup ( void ){
  
}

/*
██████╗  ██████╗ ██████╗  ██████╗ ████████╗     ██████╗ ██████╗ ███╗   ██╗████████╗██████╗  ██████╗ ██╗
██╔══██╗██╔═══██╗██╔══██╗██╔═══██╗╚══██╔══╝    ██╔════╝██╔═══██╗████╗  ██║╚══██╔══╝██╔══██╗██╔═══██╗██║
██████╔╝██║   ██║██████╔╝██║   ██║   ██║       ██║     ██║   ██║██╔██╗ ██║   ██║   ██████╔╝██║   ██║██║
██╔══██╗██║   ██║██╔══██╗██║   ██║   ██║       ██║     ██║   ██║██║╚██╗██║   ██║   ██╔══██╗██║   ██║██║
██║  ██║╚██████╔╝██████╔╝╚██████╔╝   ██║       ╚██████╗╚██████╔╝██║ ╚████║   ██║   ██║  ██║╚██████╔╝███████╗
╚═╝  ╚═╝ ╚═════╝ ╚═════╝  ╚═════╝    ╚═╝        ╚═════╝ ╚═════╝ ╚═╝  ╚═══╝   ╚═╝   ╚═╝  ╚═╝ ╚═════╝ ╚══════╝

*/

// Pre-autonomous intial setups
void pre_auton ( void ){
  Robot.setVerticalDiameter(3.25);    // Set your vertical Diameter of the deadwheel
  Robot.setHorizontalDiameter(3.25);  // Set your vertical Diameter of the deadwheel
  Robot.setBotSize(16, 18);           // Set your robot size
  
  Robot.initializeSystem();           // initalize your odometry system -> FEEDBACK
  DB.initialize();                    // initalize your chassis system -> PLANT
}

void userControl( void ) {
  while( true ) {
    // do nothing
  }
}

void autoControl( void ) {
  switch ( setAuton )
  {
  case RIGHT:
    if( setColor == RED ){
      /* RED LEFT code */
    }
    else if ( setColor == BLUE ) {
      /* BLUE LEFT code */
    }  
    else { return; }
    break;
  
  case LEFT:
    if( setColor == RED ){
      /* RED LEFT code */
    }
    else if ( setColor == BLUE ) {
      /* BLUE LEFT code */
    }  
    else { return; }
    break;

  case SKILLS:
    /* SKILLS code */
    break;

  default:
    /* Do nothing */
    break;
  }
}

int main() {
  pre_auton();

  PIDMotor.setBrake();
  PIDMotor.setPID(0.55, 0.0, 0.0);
  PIDMotor.pidRotate(180, 30, 0);

  Competition.drivercontrol( userControl );
  Competition.autonomous( autoControl );
  
  //thread Odometry = thread( odomUpdate );     // creating an odometry thread for multi-threading.
  //thread aSyncGroup = thread( aSyncGroup );     // creating an asynchronous thread for lift PID's.

  while(true) {
    task::sleep(100); // prevent main from exiting with an infinite loop -> For task scheduling
  }
}
