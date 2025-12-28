float xValue;
float yValue;
int placeholder;
String data_new;
volatile long counter1 = 0;
volatile long counter2 = 0;
int aLastState1;
int aLastState2;

//variables to check if value has been reached
bool isFinished1 = 0;
bool isFinished2 = 0;

// Pins for reading encoders of motor 1 and 2
const int encoderPinA1 = 3;
const int encoderPinB1 = 13;
const int encoderPinA2 = 2;
const int encoderPinB2 = 11;

// Pins for setting the direction of motor 1 and 2
const int motorPin1m1 = 7;
const int motorPin2m1 = 8;
const int motorPin1m2 = 12;
const int motorPin2m2 = 5;

// Pins for setting the speed of rotation (Enable pin) of motors 1 and 2
const int enablePin1 = 9;
const int enablePin2 = 6;
long currentPosition1 = 0;
long currentPosition2 = 0;
float demandPosition1 = 0;
float demandPosition2 = 0;
unsigned long previousTime = 0;

void setup() {
  Serial.begin(115200);

  // Task 1: Initialize the pins using pinMode and attachInterrupt functions
  pinMode(motorPin1m1, OUTPUT);
  pinMode(motorPin2m1, OUTPUT);
  pinMode(motorPin1m2, OUTPUT);
  pinMode(motorPin2m2, OUTPUT);
  pinMode(enablePin1, OUTPUT);
  pinMode(enablePin2, OUTPUT);
  // Setup pin modes for the encoder pins
  pinMode(encoderPinA1, INPUT_PULLUP);
  pinMode(encoderPinB1, INPUT_PULLUP);
  pinMode(encoderPinA2, INPUT_PULLUP);
  pinMode(encoderPinB2, INPUT_PULLUP);
  delay(3000);
  aLastState1 = digitalRead(encoderPinA1);
  aLastState2 = digitalRead(encoderPinA2);
  previousTime = micros();
  attachInterrupt(digitalPinToInterrupt(encoderPinA1), updateEncoder1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encoderPinA2), updateEncoder2, CHANGE);
  bool placeholder = 0;
  //PID(108.14, 80.5);
}

void loop() {
  if (Serial.available() > 0) {
    String data = Serial.readStringUntil('\n');
    //Serial.print("You sent me: ");
     data.trim();
    int commaIndex = data.indexOf(',');
    if (commaIndex > 0) {

  // Split string into theta1 and theta2
      String t1_str = data.substring(0, commaIndex);
      String t2_str = data.substring(commaIndex + 1);
      demandPosition1 = t1_str.toFloat();    //theta 1
      demandPosition2 = t2_str.toFloat();    //theta 2

      //Serial.println(String(demandPosition1) + "," + String(demandPosition2));
      placeholder = 1;
    }
  }
 
  if (placeholder ==1 && !(isFinished1 == 1 && isFinished2 == 1)){
    PID(demandPosition1,demandPosition2);
    placeholder = 0;
  }
}

//PID control function
void PID(double demPos1, double demPos2){
  const float PPR = 3;
  const float GR = 115;
  const float CPR = 12;
  float currentPositionInDegrees1 = 0;
  float currentPositionInDegrees2 = 0;

  // Time parameters
  unsigned long currentTime;
  unsigned long deltaT;

  // PID gains
  float Kp1 = 0.1, Kd1 = 0, Ki1 = 0;
  float Kp2 = 0.1, Kd2 = 0, Ki2 = 0;

  // Error values
  float errorPositionPrev1 = 0, errorPositionSum1 = 0, errorPosition1 = 0, errorPositionD1 = 0;
  float errorPositionPrev2 = 0, errorPositionSum2 = 0, errorPosition2 = 0, errorPositionD2 = 0;
  float controllerOutput1 = 0, controllerOutput2 = 0;
  isFinished1 = 0;
  isFinished2 = 0;

  do{
    currentPositionInDegrees1 = currentPosition1*2;
    if (currentPositionInDegrees1 < -360 || currentPositionInDegrees1 > 360){
      counter1 = 0;
    }
    
    currentPositionInDegrees2 = (currentPosition2*360)/(GR*CPR);
    if (currentPositionInDegrees2 < -360 || currentPositionInDegrees2 > 360){
      counter2 = 0;
    }
    // Task 3: Compute elapsed time (deltaT) and control the frequency of printing​
    deltaT = micros() - previousTime;
    if (deltaT > 1000) {
      Serial.println(String(currentPositionInDegrees1) + "," + String(currentPositionInDegrees2));
      //calculate errors
      errorPositionPrev1 = errorPosition1;
      errorPosition1 = demPos1 - currentPositionInDegrees1;
      errorPositionD1 = (errorPosition1 - errorPositionPrev1)/(deltaT);
      errorPositionSum1 += errorPosition1;
      errorPositionPrev2 = errorPosition2;
      errorPosition2 = demPos2 - currentPositionInDegrees2;
      errorPositionD2 = (errorPosition2 - errorPositionPrev2)/(deltaT);
      errorPositionSum2 += errorPosition2;
      // Task 5: Compute the PID output
      controllerOutput1 = errorPosition1*Kp1 + errorPositionD1*Kd1 + errorPositionSum1 * Ki1; //sets the speed of the motor 1 (big motor)
      controllerOutput2 = errorPosition2*Kp2 + errorPositionD2*Kd2 + errorPositionSum2 * Ki2; //sets the speed of the motor 2 (small motor)
      //Serial.println(controllerOutput2);
      // Task 6: Send voltage to motors
      if(controllerOutput1 > 255){
        controllerOutput1 = 255;
      }else if(controllerOutput1 < -255){
        controllerOutput1 = -255;
      }else if(abs(controllerOutput1 < 70)){ //motor 1 does not respond to a signal below 65 and gets angry below 70
        if(abs(errorPosition1) < 1){
          controllerOutput1 = 0;
          isFinished1 = 1;
        }else if(controllerOutput1 > 0){
          controllerOutput1 = 70;
        }else {
          controllerOutput1 = -70;
        }
      }
      if(controllerOutput2 > 255){
        controllerOutput2 = 255;
      }else if(controllerOutput2 < -255){
        controllerOutput2 = -255;
      }else if(abs(controllerOutput2 < 60)){
        if(abs(errorPosition2) < 0.5){
          controllerOutput2 = 0;
          isFinished2 =1;
        }else if(controllerOutput2 > 0){
          controllerOutput2 = 60;
        }else {
          controllerOutput2 = -60;
        }
      }
      //Serial.println(controllerOutput2);
      if (controllerOutput1 >=0){
        digitalWrite(motorPin1m1, HIGH);
        digitalWrite(motorPin2m1, LOW);
        analogWrite(enablePin1, round(controllerOutput1));
      } else{
        digitalWrite(motorPin1m1, LOW);
        digitalWrite(motorPin2m1, HIGH);
        analogWrite(enablePin1, round(-controllerOutput1));
      }

      if (controllerOutput2 >=0){
        digitalWrite(motorPin1m2, HIGH);
        digitalWrite(motorPin2m2, LOW);
        analogWrite(enablePin2, round(controllerOutput2));
      } else{
        digitalWrite(motorPin1m2, LOW);
        digitalWrite(motorPin2m2, HIGH);
        analogWrite(enablePin2, round(-controllerOutput2));
      }
    }
  }
  while(!(isFinished1 == 1 && isFinished2 ==1));
  isFinished1 = 0;
  isFinished2 = 0;
  analogWrite(enablePin1, 0);
  analogWrite(enablePin2, 0);
  Serial.println("finished"); //this will tell the python that this point has been reached, it should then ask for a new value, or load the next one if it is in an array
}

// Interrupt functions for tracking the encoder positions
void updateEncoder1() {
  int aState = digitalRead(encoderPinA1);  // Read current state of channel A
  int bState = digitalRead(encoderPinB1);  // Read current state of channel B
  // If the state of channel A has changed
    // Check the direction of rotation by comparing A and B
    if (aState == bState) {
      //Serial.println("Clockwise");
      counter1++;  // Clockwise rotation
    } else {
      //Serial.println("Anticlockwise");
      counter1--;  // Counterclockwise rotation
    }

    // Update position for motor 1 based on encoder count
  currentPosition1 = counter1; 
  // Update the last known state of channel A
  aLastState1 = aState;
  //Serial.println(currentPosition1);
}

void updateEncoder2() {
  int aState = digitalRead(encoderPinA2);  // Read current state of channel A
  int bState = digitalRead(encoderPinB2);  // Read current state of channel B
  // If the state of channel A has changed
    // Check the direction of rotation by comparing A and B
    if (aState != bState) {
      counter2++;  // Clockwise rotation
    } else {
      counter2--;  // Counterclockwise rotation
    }

    // Update position for motor 2 based on encoder count
  currentPosition2 = counter2; 
  // Update the last known state of channel A
  aLastState2 = aState;
}

//Parse angle
void parseAngles(String data){
  data.trim();
  int commaIndex = data.indexOf(',');
  if (commaIndex > 0) {

// Split string into theta1 and theta2
    String t1_str = data.substring(0, commaIndex);
    String t2_str = data.substring(commaIndex + 1);
    demandPosition1 = t1_str.toFloat();    //theta 1
    demandPosition2 = t2_str.toFloat();    //theta 2

    //Serial.println(String(demandPosition1) + "," + String(demandPosition2));
    placeholder = 1;
  }

}