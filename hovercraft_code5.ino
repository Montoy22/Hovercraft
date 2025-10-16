#define F_CPU 16000000UL  // Define the clock speed of Atmega 328 as 16 MHz
#include <avr/io.h>
#include <util/delay.h>
#include <Servo.h>
uint8_t duty = 0;

// ================================================================
// === IMU Setup Code (from MPU6050_6Axis_MotionApps20 library) ===
// ================================================================
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
// #if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
//     #include "Wire.h"
// #endif
#include "Wire.h"



#define INTERRUPT_PIN 2  // use pin 2 on Arduino Uno & most boards
#define LED_PIN 13 // (Arduino is 13, Teensy is 11, Teensy++ is 6)
bool blinkState = false;

// MPU control/status vars
bool dmpReady = false;  // set true if DMP init was successful
uint8_t mpuIntStatus;   // holds actual interrupt status byte from MPU
uint8_t devStatus;      // return status after each device operation (0 = success, !0 = error)
uint16_t packetSize;    // expected DMP packet size (default is 42 bytes)
uint16_t fifoCount;     // count of all bytes currently in FIFO
uint8_t fifoBuffer[64]; // FIFO storage buffer

// orientation/motion vars
Quaternion q;           // [w, x, y, z]         quaternion container
VectorInt16 aa;         // [x, y, z]            accel sensor measurements
VectorInt16 aaReal;     // [x, y, z]            gravity-free accel sensor measurements
VectorInt16 aaWorld;    // [x, y, z]            world-frame accel sensor measurements
VectorFloat gravity;    // [x, y, z]            gravity vector
float euler[3];         // [psi, theta, phi]    Euler angle container
float ypr[3];           // [yaw, pitch, roll]   yaw/pitch/roll container and gravity vector

// packet structure for InvenSense teapot demo
uint8_t teapotPacket[14] = { '$', 0x02, 0,0, 0,0, 0,0, 0,0, 0x00, 0x00, '\r', '\n' };


// INTERRUPT DETECTION ROUTINE         
volatile bool mpuInterrupt = false;     // indicates whether MPU interrupt pin has gone high
void dmpDataReady() {
    mpuInterrupt = true;
}

// ================================================================
// ===               GLOBAL VARIABLES.                          ===
// ================================================================
#define LIFT_FAN 7 // P2 --> pin #7
#define THRUST_FAN 5 // P1 --> pin #5
#define SERVO 9 //first pin, yellow facing inside

//US SENSOR -> P6
#define TRIG 11 //PB3 = 17
#define ECHO 2//PD2 = 12


MPU6050 mpu;
Servo servo;

int direction; // the direction the servo should be facing during the forward motion
int pos = 0;    // variable to store the servo position
long timer = 0;
int sensorDistance;
float duration;
int imu_yaw;
int wallLim =12;
int state; //state 1 -> moving forward / state 2 -> finding angle

// ================================================================
// ===                      INITIAL SETUP                       ===
// ================================================================

//IMU setup code 
void setup_imu() {
    // join I2C bus (I2Cdev library doesn't do this automatically)
    #if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
        Wire.begin();
        Wire.setClock(400000); // 400kHz I2C clock. Comment this line if having compilation difficulties
    #elif I2CDEV_IMPLEMENTATION == I2CDEV_BUILTIN_FASTWIRE
        Fastwire::setup(400, true);
    #endif
    Serial.begin(9600);

    // initialize serial communication
    while (!Serial); // wait for Leonardo enumeration, others continue immediately

    // initialize device
    Serial.println(F("Initializing I2C devices..."));
    mpu.initialize();
    pinMode(INTERRUPT_PIN, INPUT);

    // verify connection
    Serial.println(F("Testing device connections..."));
    Serial.println(mpu.testConnection() ? F("MPU6050 connection successful") : F("MPU6050 connection failed"));

    // Attempt to initialize DMP with retries for up to 10 seconds
    Serial.println(F("Initializing DMP..."));
    unsigned long startTime = millis();
    bool success = false;
    while (millis() - startTime < 10000 && !success) {
        devStatus = mpu.dmpInitialize();

        if (devStatus == 0) {
            success = true;
        } else {
            Serial.print(F("DMP Initialization failed (code "));
            Serial.print(devStatus);
            Serial.println(F("). Retrying..."));
            delay(500); // Wait 500 ms before retrying
        }
    }

    if (success) {
        // Calibration Time: generate offsets and calibrate our MPU6050
        mpu.CalibrateAccel(6);
        mpu.CalibrateGyro(6);
        mpu.PrintActiveOffsets();

        // turn on the DMP, now that it's ready
        Serial.println(F("Enabling DMP..."));
        mpu.setDMPEnabled(true);

        // enable Arduino interrupt detection
        Serial.print(F("Enabling interrupt detection (Arduino external interrupt "));
        Serial.print(digitalPinToInterrupt(INTERRUPT_PIN));
        Serial.println(F(")..."));
        attachInterrupt(digitalPinToInterrupt(INTERRUPT_PIN), dmpDataReady, RISING);
        mpuIntStatus = mpu.getIntStatus();

        // set our DMP Ready flag so the main loop() function knows it's okay to use it
        Serial.println(F("DMP ready! Waiting for first interrupt..."));
        dmpReady = true;

        // get expected DMP packet size for later comparison
        packetSize = mpu.dmpGetFIFOPacketSize();
    } else {
        // Final failure message after 10 seconds of retries
        Serial.println(F("DMP Initialization failed after multiple attempts."));
    }

    // configure LED for output
    pinMode(LED_PIN, OUTPUT);
}




void setup() {
  Serial.begin(9600);

  //setup Servo
  servo.attach(SERVO);

  //setup IMU
  setup_imu();
  imu_yaw = getYaw();
  direction = imu_yaw;
  // 

  //setup US Sensor
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  //setup Fans
  pinMode(LIFT_FAN, OUTPUT); //p17-> pd7 
  pinMode(THRUST_FAN, OUTPUT); //p17-> pd7

  state = 1;

}

// ================================================================
// ===                     LOGIC BEGINS                         ===
// ================================================================


int getDistance(){ //function that reads the distance from the sensor
  int distance;
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);

  duration = pulseIn(ECHO, HIGH);
  distance = (duration*.0343)/2;

  return distance;
}

int getYaw(){ // function that reads imu's yaw angle
    // if programming failed, don't try to do anything
    if (!dmpReady) return;
    // read a packet from FIFO
    if (mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) { // Get the Latest packet 

      // display Euler angles in degrees
      mpu.dmpGetQuaternion(&q, fifoBuffer);
      mpu.dmpGetGravity(&gravity, &q);
      mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

      imu_yaw = (ypr[0] * 180/M_PI);
      Serial.println(imu_yaw);
      
      return imu_yaw;
    }
}


int findTurnAngle(){
  imu_yaw = getYaw();
  int longestPath =0;
  int longestPos;
  int angle;
  for(pos=0;pos<180;pos+=90){
    servo.write(pos);
    sensorDistance= getDistance();
    delay(1000);
  if(sensorDistance>longestPath){
    longestPath = sensorDistance;
    longestPos= pos;
  }
  }
angle = imu_yaw+(longestPos-90);
servo.write(longestPos);
delay(3000);
return angle;
}



int calibrateServo(int targetYaw, int currentYaw){ //function to calibrate the servo in the right direction
    int servoPos;

    if(currentYaw < (targetYaw - 90)){
      servoPos = 180; //if hovercraft has rotated too far towards the left, make servo point right
    }
    else if(currentYaw > (targetYaw + 90)){
      servoPos = 0; //if hovercraft has rotated too far towards the right, make servo point left
    }
    else{
      //if in correctable range
      int error = targetYaw - currentYaw; //how many degrees off of the targetYaw the hovercraft is
      
      servoPos = map((targetYaw + error), targetYaw-90, targetYaw+90, 0, 180);  //map the error to the servoPos

      
    }
    return servoPos;
  }



void controlFan(int dutycycle1, int dutycycle2) {
  // turn fans off
  analogWrite(THRUST_FAN, dutycycle1); //pd7

  analogWrite(LIFT_FAN, dutycycle2); //pd7
}



bool moveForward(int targetYaw){ //takes direction as a parameter
    delay(1000);


  unsigned long startTime = millis();
  while(millis() - startTime < 10000){ //move forward for a set time unless an obstacle is found
    
    controlFan(140,255); //turn the fans on


    //position servo
    int currentYaw = getYaw();
    // Serial.print(currentYaw);
    servo.write(calibrateServo(targetYaw, currentYaw));
    // servo.write(targetYaw);


    int distance = getDistance();
    Serial.println(distance);
    Serial.print("Moving Forward, Distance: "); Serial.println(distance);  //print the US Sensor reading
        Serial.println(direction);


    if(distance < wallLim){ //check for obstacles
      controlFan(0,0); //stop thrust fan when an obstacle is too close
      return false; //return false indicating an obstacle was found
      }
    }
    //turn thrustoff
  controlFan(0,0);
  return true;

}

 
int findTurn2() {//find the angle at which to turn

  int frontDistance, leftDistance, rightDistance, angle, newYaw;
  bool rightTurn;  //point servo towards the left and get the distance
  servo.write(0);
  delay(1000);
  leftDistance = getDistance();
  Serial.print("Left distance: ");
  Serial.println(leftDistance);

      //point servo towards the left and get the distance
  servo.write(90);
  delay(1000);
  frontDistance = getDistance();
  Serial.print("Left distance: ");
  Serial.println(leftDistance);

  //point the servo towards the right and get the distance
  servo.write(180);
  delay(1000);
  rightDistance = getDistance();
  Serial.print("Right distance: ");
  Serial.println(rightDistance);


  if((leftDistance > rightDistance) && (leftDistance > frontDistance)){
    angle = 0;
    Serial.println("TURN LEFT");
    servo.write(angle);
    newYaw = getYaw() - 90;
  }
  else if((rightDistance > leftDistance) && (rightDistance > frontDistance)){
        angle = 180;
    Serial.println("TURN RIGHT");
    servo.write(angle);
    newYaw = getYaw() + 90;

  }
  else{
    angle = 90;
    servo.write(angle);
    Serial.println("TURNING FRONT");
    newYaw = getYaw();

  }

  return newYaw;
}



void loop() {

  switch(state){
    case 1: //just move forward
    {
      if(!moveForward(direction)){
        Serial.println("....OBSTACLE FOUND.....");
        state = 2;
      }
    break;
    }

    case 2: //making a turn
    {
      direction = findTurn2();
      Serial.print("New Direction: ");
      Serial.println(direction);
      state = 1;
      break;
    }
  }
}
