#include <Wire.h>
#include <Zumo32U4.h>

// ━━━ All the parts of the zumo ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
//Zumo32U4ButtonA buttonA;
//Zumo32U4ButtonB buttonB;
//Zumo32U4ButtonC buttonC;
Zumo32U4Buzzer buzzer;      // to give auditory feedback.
Zumo32U4Encoders encoders;  // used to keep track of how far the motors have turned.
Zumo32U4IMU imu;            // used in keeping track of how far the robot has turned.
//Zumo32U4IRPulses irPulses;
//Zumo32U4LCD lcd;
//Zumo32U4LineSensors lineSensors;
Zumo32U4Motors motors;  // used to make the robot move.
Zumo32U4OLED oled;      // used to give visual feedback.
//Zumo32U4ProximitySensors proximitySensors;
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

// ━━━ Variables related to the gyro ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
const uint8_t turnSensitivity = 20;  // a rough way of making sure random noice doesnt add up.
uint32_t turnAngle = 0;              // the raw value that keeps track of how far the robot has turned.
int16_t gyroTurnRate;                // to check how fast the robot is turning each time it needs to update.
int16_t gyroOffset;                  // keeps track of the offset there inherently is in the system.
uint16_t gyroLastUpdate = 0;         // keeps track of how long ago the last update was.
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

// ━━━ Physical messurements of the robot ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
const float wheelbase = 9.8;                                                 // centimeters between wheels.
const float wheelDiameter = 3.5;                                             // diameter of wheels in centimeters.
const float wheelCircumference = PI * wheelDiameter;                         // circumference of the wheels in meters.
const uint8_t gearRatio = 75;                                                // how many times the motor has to turn for the wheel to turn once.
const uint8_t encoderCPR = 12;                                               // how many times the encoders click per motor revolution.
const uint16_t ticksPerWheelRevolution = gearRatio * encoderCPR;             // should explain itself.
const float distancePerTick = wheelCircumference / ticksPerWheelRevolution;  // how far the robot should be going for each encoder tick.
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

// ━━━ Odometry variables ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
float posX = 0;             // keeps track of where the robot thinks it is on a 2D plane. (the floor)
float posY = 0;             // keeps track of where the robot thinks it is on a 2D plane. (the floor)
float distanceToTarget;     // used to keep track of how far the goal is away form the robot.
float degreesOff;           // used to keep of how far the robot needs to turn before it is facing the goal.
uint8_t encoderLastUpdate;  // keeps track of when the last time the odometry was updated.
uint8_t odometyDT;          // time since last odometry update.
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

// ━━━ Distance sensing variables ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
const uint8_t trigPin = 20;  // pin used for sending a signal on the distance sensor.
const uint8_t echoPin = 18;  // pin used for recieving a signal on the distance sensor.
const uint16_t range = 600;  // minimum allowed distance before obsticaleAvoidance() triggers.
uint16_t sonicLastUpdate;
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

// ━━ PID class ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
struct PID {
  float kp, ki, kd;
  float integral;
  float prevError;
  float windupLimit;

  // class constructor, can take an input when making the class and apply them to the variables.
  PID(float _kp, float _ki, float _kd)
    : kp(_kp), ki(_ki), kd(_kd), integral(0.0f), prevError(0.0f), windupLimit(200.0f) {
  }

  //
  float compute(float setpoint, float measured, uint32_t dtMs) {
    float error = setpoint - measured;
    if (abs(integral + error) > windupLimit && ki != 0) {
    } else
      integral += error * (dtMs / 1000.0f);

    float derivative = (error - prevError) / (dtMs / 1000.0f);
    prevError = error;

    return kp * error + ki * integral + kd * derivative;
  }

  void reset() {
    integral = 0.0f;
    prevError = 0.0f;
  }
};

// ━━━ Tuning of each PID ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
PID headingPID(0.6, 0.2, 0.01);
PID speedPID(0.8, 0.4, 0.005);
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

// ━━━ Goal Handler ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
struct goalHandler {
  bool goToRecharge;
  int currentGoal;
  float X;
  float Y;

  goalHandler(int _currentGoal)
    : goToRecharge(false), currentGoal(_currentGoal), X(0), Y(0) {
    updateGoal();
  }

  void nextGoal() {
    if (goToRecharge == true) {
      goToRecharge = false;
    }
    currentGoal++;
    updateGoal();
  }

  void updateGoal() {
    if (goToRecharge == true) {
      recharge();
    } else {
      int row = (currentGoal - 1) / 2;
      int position = (currentGoal - 1) % 2;
      X = (row % 2 == 0) ? position * 100 : (1 - position) * 100;
      Y = row * 15;
    }
  }

  void recharge() {
    goToRecharge = true;
    X = 0;
    Y = 0;
  }
};

goalHandler goal(1);
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

// ━━━ Setup functions ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
void setup() {
  Serial.begin(9600);
  oled.setLayout21x8();
  encoders.init();
  turnSensorSetup();
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  delay(500);
  buzzer.playFrequency(100, 250, 12);
  encoderLastUpdate = millis();
}
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

// ━━━ Helper functions ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
float encoderTicksToCm(int counts) {
  return counts * distancePerTick;
}

int cmToEncoderTicks(float cm) {
  return int(cm / distancePerTick);
}

float wrapAngle(float angle) {
  while (angle > 180) angle -= 360;
  while (angle < -180) angle += 360;
  return angle;
}

float angleInDegrees() {
  return float((((int32_t)turnAngle >> 16) * 36000) >> 16) / 100;
}

float angleToRadians(float angle) {
  return angle * 0.0175;
}
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

// ━━━ Gyroscope ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
void turnSensorSetup() {
  Wire.begin();
  imu.init();
  imu.enableDefault();
  imu.configureForTurnSensing();

  oled.clear();
  oled.print(F("Gyro cal"));

  ledYellow(1);

  delay(500);

  int32_t total = 0;
  while (!imu.gyroDataReady()) {}
  for (uint16_t i = 0; i < 4096; i++) {
    imu.readGyro();
    oled.gotoXY(0, 1);
    oled.print(i);

    total += imu.g.z;
  }
  ledYellow(0);
  gyroOffset = total / 4096;

  oled.clear();
  turnSensorReset();
}

void turnSensorUpdate() {
  imu.readGyro();
  gyroTurnRate = imu.g.z - gyroOffset;

  if (abs(gyroTurnRate) < turnSensitivity) {
    gyroTurnRate = 0;
  }

  uint16_t m = micros();
  uint16_t dt = m - gyroLastUpdate;
  gyroLastUpdate = m;

  int32_t d = (int32_t)gyroTurnRate * dt;

  turnAngle += (int64_t)d * 14680064 / 17578125;
}

void turnSensorReset() {
  gyroLastUpdate = micros();
  turnAngle = 0;
}
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

// ━━━ Movement related functions ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
int odometryUpdate() {
  // calculates time since last update.
  uint16_t m = millis();
  odometyDT = m - encoderLastUpdate;
  encoderLastUpdate = m;

  // gets how far the robot has driven.
  float distance = (encoders.getCountsAndResetLeft() + encoders.getCountsAndResetRight()) / 2;

  // calculates where the robot should be on a 2D plane.
  posX += cos(angleToRadians(angleInDegrees())) * encoderTicksToCm(distance);
  posY += sin(angleToRadians(angleInDegrees())) * encoderTicksToCm(distance);

  // calculates the errors, those being how far it is away from the goal and which direction it is.
  float dx = goal.X - posX;
  float dy = goal.Y - posY;
  distanceToTarget = sqrt(dx * dx + dy * dy);
  float degreesToTarget = atan2(dy, dx) * 180 / PI;
  degreesOff = wrapAngle(degreesToTarget - angleInDegrees());
}

void goalChecker() {
  if (distanceToTarget < 2.5f) {
    if ((goal.currentGoal) % 12 == 0 && goal.goToRecharge == true){
      motors.setSpeeds(0, 0);
      while(true){

      }
    }
    if ((goal.currentGoal) % 6 == 0 && goal.goToRecharge == false) {
      goal.recharge();

    } else if ((goal.currentGoal) % 6 == 0 && goal.goToRecharge == true) {
      oled.print("Offloading");
      motors.setSpeeds(0, 0);
      delay(4000);
      oled.clear();

      goal.currentGoal--;
      goal.nextGoal();
      goal.currentGoal++;

    } else {
      goal.nextGoal();
    }


    speedPID.reset();
    headingPID.reset();

  }
}

void speedController(float speedMult, float turnMult) {
  float speedCorr = speedPID.compute(distanceToTarget, 0, odometyDT);
  float turnRate = headingPID.compute(degreesOff, 0, odometyDT);

  if (0 < speedCorr && speedCorr < 40) speedCorr = 40;

  int leftPWM = int(speedCorr * speedMult - turnRate * turnMult);
  int rightPWM = int(speedCorr * speedMult + turnRate * turnMult);

  motors.setSpeeds(leftPWM, rightPWM);
}

void obsticaleAvoidance(float afterX, float afterY) {
  speedPID.reset();
  headingPID.reset();
  setGoal(60, 12);
  odometryUpdate();
  while (distanceToTarget > 2.0f) {
    turnSensorUpdate();
    odometryUpdate();
    speedController(2, 3);
    if (withinRange() == true) {
      obsticaleAvoidance(goal.X, goal.Y);
    }
  }
  motors.setSpeeds(0, 0);
  speedPID.reset();
  headingPID.reset();
  setGoal(-60, 12);
  delay(200);
  odometryUpdate();
  while (distanceToTarget > 2.0f) {
    turnSensorUpdate();
    odometryUpdate();
    speedController(2, 3);
    if (withinRange() == true) {
      obsticaleAvoidance(goal.X, goal.Y);
    }
  }
  motors.setSpeeds(0, 0);
  speedPID.reset();
  headingPID.reset();
  delay(200);
  goal.X = afterX;
  goal.Y = afterY;
}
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

// ━━━ Distance sensing ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
bool withinRange() {
  uint16_t m = millis();
  if (m - sonicLastUpdate <= 300) return false;
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  long distance = pulseIn(echoPin, HIGH, 30000);

  if (distance == 0) {
    return false;
  } else if (distance <= range) {
    sonicLastUpdate = m;
    return true;
  } else return false;
}

void setGoal(float angle, float distance) {
  goal.X = posX + cos(angleToRadians(angleInDegrees()) + angleToRadians(angle)) * distance;
  goal.Y = posY + sin(angleToRadians(angleInDegrees()) + angleToRadians(angle)) * distance;
}

// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
void loop() {
  turnSensorUpdate();  //Blackbox. dont look, dont change, dont question.
  odometryUpdate();
  goalChecker();
  speedController(2, 3);
  if (withinRange() == true) {
    obsticaleAvoidance(goal.X, goal.Y);
  }
  delay(4);
}
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
