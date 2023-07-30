#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Adafruit_MMA8451.h>
#include <Adafruit_Sensor.h>

//the accelerometer uses adress 0x1D
Adafruit_MMA8451 mma = Adafruit_MMA8451();

// called this way, the servo driver uses the default address 0x40
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();
#define SERVOMIN  150 // This is the 'minimum' pulse length count (out of 4096)
#define SERVOMAX  600 // This is the 'maximum' pulse length count (out of 4096)
#define USMIN  600 // This is the rounded 'minimum' microsecond length based on the minimum pulse of 150
#define USMAX  2400 // This is the rounded 'maximum' microsecond length based on the maximum pulse of 600
#define SERVO_FREQ 50 // Analog servos run at ~50 Hz updates

uint8_t servonum = 0;

void setup() {
  Serial.begin(9600);
  Serial.println("Leg test platform");

  //Accelerometer setup
  if (! mma.begin()) {
    Serial.println("Couldnt start");
    while (1);
  }
  Serial.println("MMA8451 found!");

  mma.setRange(MMA8451_RANGE_2_G);

  Serial.print("Range = "); Serial.print(2 << mma.getRange());  
  Serial.println("G");

  //servo driver setup
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(SERVO_FREQ);  // Analog servos run at ~50 Hz updates

  pwm.setPWM(0, 0, map(0, 0, 180, SERVOMIN, SERVOMAX));
  pwm.setPWM(1, 0, map(180, 0, 180, SERVOMIN, SERVOMAX));
  pwm.setPWM(2, 0, map(0, 0, 180, SERVOMIN, SERVOMAX));

  delay(500);
}

float a_last = 0;
float b_last = 0;
long int t_last = 0;

void loop(){
  long int t_now = millis();
  Serial.print((1/float(t_now - t_last)) * 1000); Serial.print("   ");
  t_last = t_now;

  // ---- setup ----
  sensors_event_t event; 
  mma.getEvent(&event);

  // ---- get sensor data + smoothing ----
  float a_now = (event.acceleration.y / 3) + 3;
  float b_now = event.acceleration.x / 3;
  float a = (a_now + a_last)/2;
  float b = (b_now + b_last)/2;
  a_last = a_now;
  b_last = b_now;
  
  // ---- Forward Back IK ----
  float length = sqrt(square(a) + square(b));
  float offset = atan(b / a) * 57.2958;

  //vertical IK
  int serv_0_angle = ((acos((24.5 - square(length)) / 24.5)) * 57.2958) - offset;
  int serv_1_angle = (155 - serv_0_angle) - (offset * 2);

  // ---- do stuff ----
  pwm.setPWM(0, 0, map(serv_0_angle, 10, 180, SERVOMIN, SERVOMAX)); 
  pwm.setPWM(1, 0, map(serv_1_angle, 0, 180, SERVOMIN, SERVOMAX));
  
  // ---- print ----
  Serial.print("vertical: "); Serial.print(a); Serial.print("   ");
  Serial.print("horizontal: ");Serial.print(b); Serial.print("   ");
  Serial.print("offset: "); Serial.print(offset);
  Serial.print("   ∠0: "); Serial.print(serv_0_angle);
  Serial.print("   ∠1: "); Serial.print(serv_1_angle);
  Serial.println();

}
