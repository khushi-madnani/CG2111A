#include <AFMotor.h>

// Direction values
typedef enum dir
{
  STOP,
  GO,
  BACK,
  CCW,
  CW
} dir;

// Motor control
#define FRONT_LEFT   4 // M4 on the driver shield
#define FRONT_RIGHT  3 // M1 on the driver shield
#define BACK_LEFT    1 // M3 on the driver shield
#define BACK_RIGHT   2 // M2 on the driver shield

AF_DCMotor motorFL(FRONT_LEFT);
AF_DCMotor motorFR(FRONT_RIGHT);
AF_DCMotor motorBL(BACK_LEFT);
AF_DCMotor motorBR(BACK_RIGHT);

void move(int speed, int direction)
{
  motorFL.setSpeed(speed);
  motorFR.setSpeed(speed);
  motorBL.setSpeed(speed);
  motorBR.setSpeed(speed);

  switch(direction)
  {
    case BACK:
      // We know BR works with FORWARD. 
      // Since the others are "opposite," they need BACKWARD to go the same way.
      motorFL.run(BACKWARD); 
      motorFR.run(BACKWARD); 
      motorBL.run(BACKWARD);
      motorBR.run(FORWARD); 
      break;

    case GO:
      // BR works with BACKWARD.
      // Others need FORWARD to match it.
      motorFL.run(FORWARD);
      motorFR.run(FORWARD); 
      motorBL.run(FORWARD);
      motorBR.run(BACKWARD); 
      break;

    case CCW:
      // To turn Left (Counter-Clockwise):
      // Left side (FL, BL) moves BACK
      // Right side (FR, BR) moves FORWARD
      motorFL.run(FORWARD);  // Logical BACK for these motors
      motorBL.run(FORWARD);  // Logical BACK for these motors
      motorFR.run(BACKWARD); // Logical FORWARD for this motor
      motorBR.run(FORWARD);  // Logical FORWARD for this motor
      break;

    case CW:
      // To turn Right (Clockwise):
      // Left side (FL, BL) moves FORWARD
      // Right side (FR, BR) moves BACK
      motorFL.run(BACKWARD); // Logical FORWARD
      motorBL.run(BACKWARD); // Logical FORWARD
      motorFR.run(FORWARD);  // Logical BACK
      motorBR.run(BACKWARD); // Logical BACK
      break;

    case STOP:
    default:
      motorFL.run(RELEASE);
      motorFR.run(RELEASE);
      motorBL.run(RELEASE);
      motorBR.run(RELEASE); 
  }
}

void forward(int speed)
{
  move(speed, GO);
}

void backward(int speed)
{
  move(speed, BACK);
}

void ccw(int speed)
{
  move(speed, CCW);
}

void cw(int speed)
{
  move(speed, CW);
}

void stop()
{
  move(0, STOP);
}