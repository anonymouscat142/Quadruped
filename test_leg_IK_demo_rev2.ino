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
  /*
  float a = 0;
  float b = 0;
  int i=3;
  float i2 = 0;
  while(i<38){
    if(i < 12){
      a = i2/4;
      b=0;
      i2 = i2 + .1;
    }
    if(i > 12 && i < 24){
      a = i/4;
      b=0;
      i2 = i2 - .1;
    }
    if(i > 24 && i < 31){
      a = 5;
      b=i2-3.2;
      i2 = i2 + .1;
    }
    if(i > 31 && i < 38){
      a = 5;
      b=i2-3.2;
      i2 = i2 - .1;
    }

    float length = sqrt(square(a) + square(b));
    float offset = atan(b / a) * 57.2958;
    int serv_0_angle = ((acos((24.5 - square(length)) / 24.5)) * 57.2958) - offset;
    int serv_1_angle = (155 - serv_0_angle) - (offset * 2);

    // ---- do stuff ----
    pwm.setPWM(0, 0, map(serv_0_angle, 10, 180, SERVOMIN, SERVOMAX)); 
    pwm.setPWM(1, 0, map(serv_1_angle, 0, 180, SERVOMIN, SERVOMAX));

    Serial.print("vertical: "); Serial.print(a); Serial.print("   ");
    Serial.print("horizontal: ");Serial.print(b); Serial.print("   ");
    Serial.print("   ∠0: "); Serial.print(serv_0_angle);
    Serial.print("   ∠1: "); Serial.print(serv_1_angle);
    Serial.println();

    delay(200);
    i++;
  }


  while(i<5){
    pwm.setPWM(1, 0, map(180, 0, 180, SERVOMIN, SERVOMAX));
    delay(10);
    pwm.setPWM(0, 0, map(40, 0, 180, SERVOMIN, SERVOMAX));
    delay(50);
    pwm.setPWM(1, 0, map(30, 0, 180, SERVOMIN, SERVOMAX));
    delay(140);
    pwm.setPWM(0, 0, map(70, 0, 180, SERVOMIN, SERVOMAX));
    delay(100);
    int i2 = 70;
    int i3 = 0;
    for (uint16_t pulselen = map(30, 0, 180, SERVOMIN, SERVOMAX); pulselen < SERVOMAX; pulselen++) {
      pwm.setPWM(1, 0, pulselen);
      pwm.setPWM(0, 0, map(i2, 0, 180, SERVOMIN, SERVOMAX));
      if(i2>58 && i3 == 7){
        i2--;
        i3 = 0;
      }
      if(i3 == 8){
        i3 = 20;
      }
      if(i3>35){
        i2++;
        i3 = 7;
      }
      i3++;
      delay(1);
    } 
    i++;
  }
  pwm.setPWM(1, 0, map(180, 0, 180, SERVOMIN, SERVOMAX));
  pwm.setPWM(0, 0, map(70, 0, 180, SERVOMIN, SERVOMAX));
  */
}

/*
int IK(int x, int y, int z){
  /*smoothing?
  arr[rev] = event.acceleration.y
  int sum = 0, count = 0;
  // To calculate sum and number
  // of elements in range l to r
  for (int i = l; i <= r; i++) {
      sum += arr[i];
      count++;
  }
  a = floor(sum / count);
  if(rev > 20){
    rev = 0;
  }
  else{
    rev++;
  }


  //horizontal IK


  //virtical IK
  int serv_0_angle = (acos((24.5 - square(x)) / 24.5)) * 57.2958;
  int serv_1_angle = (180 - serv_0_angle);
  Serial.print(" proj: "); Serial.print(serv_0_angle);
  Serial.print(" proj: "); Serial.print(serv_1_angle);
}
*/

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

  /* ---- smoothing? ----
  //array setup
  int rev = 0;
  int arr[10] = {};
  if(rev > 10){
    rev = 0;
  }
  else{
    rev++;
  }
  //mean
  int sum = 0;
  int count = 0;
  for (int i = l; i <= r; i++) {
      sum += arr[i];
      count++;
  }
  a = floor(sum / count);
  Serial.print("   a: "); Serial.print(a); Serial.print("   ");
  

  // ---- Forward Back IK ----
  float length = sqrt(square(a) + square(b));
  float offset = ceil((atan(b / a) * 57.2958) * 10) / 10;
  */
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
