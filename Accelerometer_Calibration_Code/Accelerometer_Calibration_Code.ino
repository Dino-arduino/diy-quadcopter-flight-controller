#include <Wire.h>
float aXSum;
float aYSum;
float aZSum;
int16_t accelX;
int16_t accelY;
int16_t accelZ;

void angleCalibration(){
  aXSum = 0;
  aYSum = 0;
  aZSum = 0;
  for (int i = 0; i < 500; i++){
    IMU();
    float aX = accelX / 4096.0f;    
    float aY = accelY / 4096.0f;
    float aZ = accelZ / 4096.0f;
    aXSum += aX;
    aYSum += aY;
    aZSum += aZ;
    delay(2);
  }
}

void IMU(){
  Wire.beginTransmission(0x68);
  Wire.write(0X3B);
  Wire.endTransmission();

  Wire.requestFrom(0X68, 6);
  accelX = Wire.read() << 8 | Wire.read();
  accelY = Wire.read() << 8 | Wire.read();
  accelZ = Wire.read() << 8 | Wire.read();
}

void setup() {
  pinMode(13, OUTPUT);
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
  delay(5000);
  digitalWrite(13, HIGH);
  angleCalibration();
  digitalWrite(13, LOW);
  Serial.begin(9600);
}

void loop() {
  Serial.print("accelXOffset: ");
  Serial.print(0.0f - aXSum/500.0f, 4);
  Serial.print("  accelYOffset: ");
  Serial.print(0.0f - aYSum/500.0f, 4);
  Serial.print("  accelZOffset: ");
  Serial.println(1.0f - aZSum/500.0f, 4);
  delay(50);
}
