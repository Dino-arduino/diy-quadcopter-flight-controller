#include <PulsePosition.h>
PulsePositionInput receiverInput;
float channelValues[] = {0,0,0,0,0};
float storedChannelValue;

void receiver(){
  if (receiverInput.available() > 0){
    for (int i = 1; i <= 4; i ++){
      channelValues[i] = receiverInput.read(i);
    }
    storedChannelValue = channelValues[3];     
  }
}

void setup() {
  pinMode(13, OUTPUT);
  receiverInput.begin(14);
  pinMode(1, OUTPUT);
  pinMode(2, OUTPUT);
  pinMode(3, OUTPUT);
  pinMode(4, OUTPUT);
  analogWriteFrequency(1, 250);
  analogWriteFrequency(2, 250);
  analogWriteFrequency(3, 250);
  analogWriteFrequency(4, 250);
  analogWriteResolution(12);
  while (storedChannelValue < 1900){
    receiver();
  }
  delay(1000);                  
}

void loop() {
  receiver();
  analogWrite(1, 1.024 * storedChannelValue);
  analogWrite(2, 1.024 * storedChannelValue);
  analogWrite(3, 1.024 * storedChannelValue);
  analogWrite(4, 1.024 * storedChannelValue);
  float storedChannelValueOld = storedChannelValue;
  while (storedChannelValueOld - storedChannelValue < 900){
    receiver();
  }
  delay(1000);                   
  receiver();
  for (int j = 0; j <= 1; j ++){
    analogWrite(1, 1.024 * storedChannelValue);
    analogWrite(2, 1.024 * storedChannelValue);
    analogWrite(3, 1.024 * storedChannelValue);
    analogWrite(4, 1.024 * storedChannelValue);
    delay(500);
    digitalWrite(13, HIGH);           
  }
}
