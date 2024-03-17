#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Adafruit_MMA8451.h>
#include <Adafruit_Sensor.h>

//SETUP RECIVER---------------------------
#define CH1 3
#define CH2 5
#define CH3 6
#define CH4 9
#define CH5 10

// Read the number of a given channel and convert to the range provided.
// If the channel is off, return the default value
int readChannel(int channelInput, int minLimit, int maxLimit, int defaultValue){
  int ch = pulseIn(channelInput, HIGH, 30000);
  if (ch < 100) return defaultValue;
  return map(ch, 1000, 2000, minLimit, maxLimit);
}
// Red the channel and return a boolean value
bool redSwitch(byte channelInput, bool defaultValue){
  int intDefaultValue = (defaultValue)? 100: 0;
  int ch = readChannel(channelInput, 0, 100, intDefaultValue);
  return (ch > 50);
}
int ch1Value, ch2Value, ch3Value, ch4Value;
bool ch5Value;

//SETUP SERVO DRIVER -----------------------
// called this way, the servo driver uses the default address 0x40
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();
#define SERVOMIN  150
#define SERVOMAX  600
#define USMIN  600
#define USMAX  2400
#define SERVO_FREQ 50
uint8_t servonum = 0;

//Setup Leg lengths ------------------------
float thighLength = 6;    //Length from center of hip rotation to center of knee rotation
float shinLength = 6;     //Length from center of knee rotation to end of leg
float shoulderOffset = 0; //Distance between centers of rotation of the two hip joints
float shoulderWidth = 0;  //Distance between the center of rotations of sideways hip pivot joints

//Setup servo constraints ------------------
int serv0Min = 5;
int serv0Max = 180;
int serv1Min = 0;
int serv1Max = 150;
int serv2Min = 0;
int serv2Max = 180;

void setup() {
  Serial.begin(9600);
  Serial.println("Leg test platform");

  //servo driver setup ---------------------
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(SERVO_FREQ);  // Analog servos run at ~50 Hz updates

  pwm.setPWM(0, 0, map(55, serv0Min, serv0Max, SERVOMIN, SERVOMAX));
  pwm.setPWM(1, 0, map(55, serv1Min, serv1Max, SERVOMIN, SERVOMAX));

  //RECEIVER SETUP -------------------------
  pinMode(CH1, INPUT);
  pinMode(CH2, INPUT);
  pinMode(CH3, INPUT);
  pinMode(CH4, INPUT);
  pinMode(CH5, INPUT);
}

void loop() {
  //Receiver input
  ch1Value = readChannel(CH1, -100, 100, 0);
  ch2Value = readChannel(CH2, -100, 100, 0);
  ch3Value = readChannel(CH3, -100, 100, 0);
  ch4Value = readChannel(CH4, -100, 100, 0);
  ch5Value = redSwitch(CH5, false);

  float z = (ch2Value + 100) / 21.5 - .65; if(z < 0.01){z = 0.01;}  //vertical input 0 to 8.5ish
  float y = (ch1Value) / -28.57;                              //horizontal input -3.5 to 3.5 ish
  float x = (ch4Value) / 33.33;                               //side-side input -3 to 3 ish
  Serial.print("x: ");Serial.print(x); Serial.print("  y: "); Serial.print(y); Serial.print("  z: "); Serial.print(z);

  //KINEMATICS -----------------------------
  int serv_0_angle, serv_1_angle, serv_2_angle;
  float kneeAngle, hipAngle, length;

  //X kinematics ---------
  if(z>=1){hipAngle = atan(x/z) * 57.2958;}
  else{hipAngle=0;}
  length = sqrt((sq(z) + sq(x)) + 1);
  serv_2_angle = hipAngle + 90;

  //Y kinematics ---------
  length = length + (length - sqrt(sq(z) + sq(y)));
  int hipOffset = atan(y / z) * 57.2958;
  
  //Z kinematics ---------
  if(z >= 3.5){
    kneeAngle = acos((sq(thighLength) + sq(shinLength) - sq(length)) / (2 * thighLength * shinLength)) * 57.2958;
    serv_0_angle = (kneeAngle) * 2.17 - 70; //2.17 is the ratio of how far the servo goes to how far the lower leg moves
    serv_1_angle = ((180 - kneeAngle) / 2) - 9 + hipOffset; //-9 is to correct the default to 90 degrees
  }
  else{ //stupid spaghetti solution for what to do for z values less than 3.5ish, beyond the max point of the knee joint
    float offset2 = 0;
    if((y * (5 - sq(z) * 3))>0){offset2 = (y * (5 - sq(z) * 3));}
    serv_1_angle = 119 + z * -15 - offset2;
    serv_0_angle = 14 + y * 24;
  }

  //Actually make the servos move ----------
  if(serv_0_angle < serv0Min){serv_0_angle = serv0Min;}
  else if(serv_0_angle > serv0Max){serv_0_angle = serv0Max;}
  if(serv_1_angle < serv1Min){serv_1_angle = serv1Min;}
  else if(serv_1_angle > serv1Max){serv_1_angle = serv1Max;}
  if(serv_2_angle < serv2Min){serv_2_angle = serv2Min;}
  else if(serv_2_angle > serv2Max){serv_2_angle = serv2Max;}
  pwm.setPWM(0, 0, map(serv_0_angle, serv0Min, serv0Max, SERVOMIN, SERVOMAX)); Serial.print("   ∠0: "); Serial.print(serv_0_angle);
  pwm.setPWM(1, 0, map(serv_1_angle, serv1Min, serv1Max, SERVOMIN, SERVOMAX)); Serial.print("   ∠1: "); Serial.print(serv_1_angle);
  pwm.setPWM(2, 0, map(serv_2_angle, serv2Min, serv2Max, SERVOMIN, SERVOMAX)); Serial.print("   ∠2: "); Serial.print(serv_2_angle);
  Serial.println();
  delay(10);
}
