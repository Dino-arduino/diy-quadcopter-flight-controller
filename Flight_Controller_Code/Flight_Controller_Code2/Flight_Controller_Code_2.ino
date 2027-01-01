#include <Wire.h>
#include <PulsePosition.h>
IntervalTimer blinkTimer;
volatile bool ledState = false;
PulsePositionInput receiverInput(RISING);
float storedChannelValues[] = {0,0,0,0,0,0};
int channelNumber;
float throttle;
float joy1, joy2, joy4;
float desiredRateRoll;
float desiredRatePitch;
float desiredRateYaw;
float actualRateRoll;
float actualRatePitch;
float actualRateYaw;
int16_t rateX;
int16_t rateY;
int16_t rateZ;
int16_t accelX;
int16_t accelY;
int16_t accelZ;
float calibrationX;
float calibrationY;
float calibrationZ;
float iTermRateRoll, iTermRatePitch, iTermRateYaw;
float prevErrorRateRoll, prevErrorRatePitch, prevErrorRateYaw;
const int motor1Pin = 1;
const int motor2Pin = 2;
const int motor3Pin = 3;
const int motor4Pin = 4;
const unsigned long loopTimeUs = 4000;
const float dt = 0.004;
float kPRateRoll = 0.6, kPRatePitch = 0.6;
float kIRateRoll = 3.5, kIRatePitch = 3.5;
float kDRateRoll = 0.03, kDRatePitch = 0.03;
float kPRateYaw = 2.0;
float kIRateYaw = 12.0;
float kDRateYaw = 0;
unsigned long loopTimer;
float anglePitch;
float accelNoise = 3.0f;
float kalmanAngleRoll;
float kalmanAnglePitch;
float rollUncertainty = 4.0f;
float pitchUncertainty = 4.0f;
float desiredAngleRoll;
float desiredAnglePitch;
float errorKalmanAngleRoll;
float errorKalmanAnglePitch;
float kpAngle = 2.0f;
float angleRoll;
int i;
int j;
float angleRollSum;
float anglePitchSum;
float rateXOffset;
float rateYOffset;
float rateZOffset;
float gyroNoise = 4.0f;
unsigned long signalTimestamp;
bool signalLost = true;

void receiver(){
  channelNumber = receiverInput.available();
  if (channelNumber > 0){
    for (int i = 1; i <= channelNumber && i <= 5; i++){
      storedChannelValues[i] = receiverInput.read(i);
    }
    if (channelNumber >= 5){
      signalLost = false;
      signalTimestamp = millis();
    }
  }
}

void IMU(){
  Wire.beginTransmission(0X68);
  Wire.write(0X43);
  Wire.endTransmission();
  Wire.requestFrom(0X68, 6);
  rateX = Wire.read() << 8 | Wire.read();        
  rateY = Wire.read() << 8 | Wire.read();
  rateZ = Wire.read() << 8 | Wire.read();
  Wire.beginTransmission(0x68);
  Wire.write(0X3B);
  Wire.endTransmission();
  Wire.requestFrom(0X68, 6);
  accelX = Wire.read() << 8 | Wire.read();
  accelY = Wire.read() << 8 | Wire.read();
  accelZ = Wire.read() << 8 | Wire.read();
}

float pid(float kP, float kI, float kD, float error, float &iTerm, float &prevError, float dt){
  float pTerm = kP * error;
  iTerm = iTerm + (kI * error * dt);
  iTerm = constrain(iTerm, -400.0f, 400.0f);
  float dTerm = kD * (error - prevError)/dt;
  prevError = error;
  return constrain(pTerm + iTerm + dTerm, -400.0f, 400.0f);
}

 float Kalman(float &state, float &uncertainty, float accelAngle, float gyroRate){
  state += dt * gyroRate;
  uncertainty += dt * dt * gyroNoise * gyroNoise;
  float gain = uncertainty/(uncertainty + (accelNoise * accelNoise));
  state += gain * (accelAngle - state);
  uncertainty = (1.0f - gain) * uncertainty;
  return state;
}

 void gyroCalibration(){
  float sumX = 0, sumY = 0, sumZ = 0;
  for(j = 0; j < 2000; j ++){
    IMU();
    sumX += rateX;
    sumY += rateY;
    sumZ += rateZ;
    delay(1);
    }
  rateXOffset = sumX/2000.0f;
  rateYOffset = sumY/2000.0f;
  rateZOffset = sumZ/2000.0f;
}
void blink(){
  ledState = !ledState;
  digitalWrite(5, ledState);
}

void setup(){
  Serial.begin(96500);
  pinMode(13, OUTPUT);
  pinMode(5, OUTPUT);
  pinMode(6, OUTPUT);
  pinMode(7, OUTPUT);
  pinMode(motor1Pin, OUTPUT);
  pinMode(motor2Pin, OUTPUT);
  pinMode(motor3Pin, OUTPUT);
  pinMode(motor4Pin, OUTPUT);
  analogWriteFrequency(motor1Pin, 250);
  analogWriteFrequency(motor2Pin, 250);
  analogWriteFrequency(motor3Pin, 250);
  analogWriteFrequency(motor4Pin, 250);
  analogWriteResolution(12);
  delay(500);
  digitalWrite(13, HIGH);
  blinkTimer.begin(blink, 50000);
  Wire.begin();
  Wire.setClock(400000);                          
  delay(250);
  Wire.beginTransmission(0X68);
  Wire.write(0X6B);
  Wire.write(0X00);
  Wire.endTransmission();
  delay(100);
  Wire.beginTransmission(0X68);
  Wire.write(0X1A);
  Wire.write(0X05);
  Wire.endTransmission();
  Wire.beginTransmission(0x68);
  Wire.write(0x1C);                                 
  Wire.write(0x10);                            
  Wire.endTransmission();
  Wire.beginTransmission(0X68);
  Wire.write(0X1B);
  Wire.write(0X08);
  Wire.endTransmission();
  gyroCalibration();
  digitalWrite(13, LOW);
  blinkTimer.end();
  digitalWrite(5, HIGH);
  receiverInput.begin(14);
  Serial.begin(9600);
  while (storedChannelValues[3] < 1020 || storedChannelValues[3] > 1050) {
    receiver();
    delay(4);
    }
  loopTimer = micros();
}

void loop(){
  IMU();
  actualRateRoll = ((rateX/65.5f) - calibrationX) - rateXOffset/65.5f;                     
  actualRatePitch = ((rateY/65.5f) - calibrationY) - rateYOffset/65.5f;
  actualRateYaw = ((rateZ/65.5f) - calibrationZ)- rateZOffset/65.5f;
  float aX = accelX / 4096.0f;                                            
  float aY = accelY / 4096.0f;
  float aZ = accelZ / 4096.0f;
  aX += 0.015;
  aY -= 0.02;
  aZ -= 0.075;
  angleRoll = atan(aY/(sqrt((aX* aX) + (aZ * aZ)))) *RAD_TO_DEG;
  anglePitch = atan(- aX/(sqrt((aY * aY) + (aZ * aZ)))) *RAD_TO_DEG;
  Kalman(kalmanAngleRoll, rollUncertainty, angleRoll, actualRateRoll);
  Kalman(kalmanAnglePitch, pitchUncertainty, anglePitch, actualRatePitch);
  receiver();
  throttle = storedChannelValues[3];
  joy1 = storedChannelValues[1];
  joy2 = storedChannelValues[2];
  joy4 = storedChannelValues[4];
  desiredAngleRoll = (joy1 - 1500.0f) * 0.06f;
  desiredAnglePitch = (joy2 - 1500.0f) * 0.06f;
  desiredRateYaw = (joy4 - 1500)/6.7;
  errorKalmanAngleRoll = (desiredAngleRoll - kalmanAngleRoll);
  errorKalmanAnglePitch = (desiredAnglePitch - kalmanAnglePitch);
  float desiredRateRoll = constrain(kpAngle * errorKalmanAngleRoll, -400.0f, 400.0f);
  float desiredRatePitch = constrain(kpAngle * errorKalmanAnglePitch, -400.0f, 400.0f);
  float errorRateRoll = desiredRateRoll - actualRateRoll;              
  float errorRatePitch = desiredRatePitch - actualRatePitch;
  float errorRateYaw = desiredRateYaw - actualRateYaw;
  float rollInput = pid(kPRateRoll, kIRateRoll, kDRateRoll, errorRateRoll, iTermRateRoll, prevErrorRateRoll, dt);
  float pitchInput = pid(kPRatePitch, kIRatePitch, kDRatePitch, errorRatePitch, iTermRatePitch, prevErrorRatePitch, dt);
  float yawInput = pid(kPRateYaw, kIRateYaw, kDRateYaw, errorRateYaw, iTermRateYaw, prevErrorRateYaw, dt);
  throttle = constrain(throttle, 1000.0f, 1800.0f);
  float motor1Input = throttle - rollInput - pitchInput + yawInput;
  float motor2Input = throttle - rollInput + pitchInput - yawInput;
  float motor3Input = throttle + rollInput + pitchInput + yawInput;
  float motor4Input = throttle + rollInput - pitchInput - yawInput;
  motor1Input = constrain(motor1Input, 1180.0f, 2000.0f);
  motor2Input = constrain(motor2Input, 1180.0f, 2000.0f);
  motor3Input = constrain(motor3Input, 1180.0f, 2000.0f);
  motor4Input = constrain(motor4Input, 1180.0f, 2000.0f);
  if (throttle < 1050){
    motor1Input = motor2Input = motor3Input = motor4Input = 1000;
    iTermRateRoll = iTermRatePitch = iTermRateYaw = 0;
    prevErrorRateRoll = prevErrorRatePitch = prevErrorRateYaw = 0;
  }
  if (signalLost != false || millis() - signalTimestamp > 100){
    motor1Input = 1000;
    motor2Input = 1000;
    motor3Input = 1000;
    motor4Input = 1000;
    iTermRateRoll = iTermRatePitch = iTermRateYaw = 0;
    prevErrorRateRoll = prevErrorRatePitch = prevErrorRateYaw = 0;
  }
  analogWrite(motor1Pin, ((motor1Input/4000) * 4096)); 
  analogWrite(motor2Pin, ((motor2Input/4000) * 4096)); 
  analogWrite(motor3Pin, ((motor3Input/4000) * 4096)); 
  analogWrite(motor4Pin, ((motor4Input/4000) * 4096));
int ch = storedChannelValues[5];   
if (ch < 1250) {                                    
  digitalWrite(6, LOW);
  digitalWrite(7, LOW);
  digitalWrite(5, HIGH);
}
else if (ch < 1750) {                                
  digitalWrite(5, LOW);
  digitalWrite(7, LOW);
  digitalWrite(6, HIGH);
}
else {                       
  digitalWrite(5, LOW);
  digitalWrite(6, LOW);
  digitalWrite(7, HIGH);
} 
  while (micros() - loopTimer < loopTimeUs);
  loopTimer = micros();
}
