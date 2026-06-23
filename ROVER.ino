#include <NewPing.h>
#include <DHT.h>
#include <AFMotor.h>
#include "IR_Detection.h"
#include <SoftwareSerial.h>

// -------- Pins --------
#define DHTTYPE DHT11
#define TRIG A0
#define ECHO A1
#define MAX_DISTANCE 200
#define DHTPIN A2
#define IR_1 A3
#define IR_2 A4

// -------- Sensors --------
DHT dht(DHTPIN, DHT11);
NewPing sonar(TRIG, ECHO, MAX_DISTANCE);
IR_Detection ir(IR_1, IR_2);

// -------- ESP32 Communication --------
SoftwareSerial espSerial(9, 10); // RX, TX

// -------- Motors --------
AF_DCMotor motor1(1);
AF_DCMotor motor2(2);

// -------- State --------
bool overheating = false;
bool autoMode = true;
char command = 'S';


// Function prototypes
void forward(int distance);
void backward(int distance);
void left(int distance);
void right(int distance);
void stopMotors();
void avoidObstacle(int distance);
bool safetyCheckManual(int distance);

void setup() {
  Serial.begin(9600);
  espSerial.begin(9600);

  dht.begin();

  motor1.setSpeed(200);
  motor2.setSpeed(200);

  stopMotors();
}

void loop() {

  float temperature = dht.readTemperature();
  float humidity = dht.readHumidity();

  if (isnan(temperature) || isnan(humidity)) {
    Serial.println("DHT11 read failed!");
    delay(2000);
    return;
  }

  int distance = sonar.ping_cm();

  bool leftBlack = ir.leftDetectsBlack();
  bool rightBlack = ir.rightDetectsBlack();

  // Overheat protection
  if (temperature > 40) {
    overheating = true;
    stopMotors();
  }

  if (overheating && temperature < 35) {
    overheating = false;
  }

  // Send telemetry to ESP32
  espSerial.print("T:");
  espSerial.print(temperature);

  espSerial.print(",H:");
  espSerial.print(humidity);

  espSerial.print(",D:");
  espSerial.print(distance);

  espSerial.print(",E:");
  espSerial.print(leftBlack || rightBlack);

  espSerial.print(",O:");
  espSerial.println(overheating);

  // Debug output
  Serial.print("Temp: ");
  Serial.print(temperature);
  Serial.print(" C  ");

  Serial.print("Hum: ");
  Serial.print(humidity);
  Serial.print(" %  ");

  Serial.print("Dist: ");
  Serial.print(distance);
  Serial.println(" cm");
  Serial.print("[UNO] Telemetry | Temp: ");
  Serial.print(temperature);
  Serial.print("C, Hum: ");
  Serial.print(humidity);
  Serial.print("%, Dist: ");
  Serial.print(distance);
  Serial.print("cm, IR Left: ");
  Serial.print(leftBlack);
  Serial.print(", IR Right: ");
  Serial.print(rightBlack);
  Serial.print(", Overheat: ");
  Serial.print(overheating);
  Serial.print(" | Last Cmd: ");
  Serial.println(command);

  if (!overheating && autoMode)
  {
      avoidObstacle(distance);
  }

  while (espSerial.available()) {
    command = espSerial.read();
    Serial.print("[UNO] Received: ");
    Serial.println(command);

    switch(command) {
      case 'A':
        autoMode = true;
        Serial.println("[UNO] Auto mode ON");
        break;

      case 'M':
        autoMode = false;
        stopMotors();
        Serial.println("[UNO] Manual mode ON");
        break;

      case 'F':
        if(!autoMode) {
          motor1.run(FORWARD);
          motor2.run(FORWARD);
          Serial.println("[UNO] Motors -> FORWARD");
        }
        break;

      case 'B':
        if(!autoMode) {
          motor1.run(BACKWARD);
          motor2.run(BACKWARD);
          Serial.println("[UNO] Motors -> BACKWARD");
        }
        break;

      case 'L':
        if(!autoMode) {
          motor1.run(BACKWARD);
          motor2.run(FORWARD);
          Serial.println("[UNO] Motors -> LEFT");
        }
        break;

      case 'R':
        if(!autoMode) {
          motor1.run(FORWARD);
          motor2.run(BACKWARD);
          Serial.println("[UNO] Motors -> RIGHT");
        }
        break;

      case 'S':
        stopMotors();
        Serial.println("[UNO] Motors -> STOPPED");
        break;

      case 'X':

      stopMotors();

      autoMode = false;

      Serial.println("[UNO] TARGET FOUND");

      break;
    }
  }

  delay(200);
}

// -------- Movement Functions --------

void forward(int distance) {
  if(!autoMode)
  {
      safetyCheckManual(distance);
      stopMotors();
      return;
  }
  if (distance > 20 || distance == 0) {
    motor1.run(FORWARD);
    motor2.run(FORWARD);
  } else {
    stopMotors();
  }
}


void backward(int distance) {
  if(!autoMode)
  {
      safetyCheckManual(distance);
      stopMotors();
      return;
  }
  motor1.run(BACKWARD);
  motor2.run(BACKWARD);
  delay(300);
}

void left(int distance) {
  if(!autoMode)
  {
      safetyCheckManual(distance);
      stopMotors();
      return;
  }
  motor1.run(BACKWARD);
  motor2.run(FORWARD);
  delay(300);
}

void right(int distance) {
  if(!autoMode)
  {
      safetyCheckManual(distance);
      stopMotors();
      return;
  }
  motor1.run(FORWARD);
  motor2.run(BACKWARD);
  delay(300);
}

void stopMotors() {
  
  motor1.run(RELEASE);
  motor2.run(RELEASE);
}

void avoidObstacle(int distance) {
  if(!autoMode)
  {
      safetyCheckManual(distance);
      stopMotors();
      return;
  }

  bool leftBlack = ir.leftDetectsBlack();
  bool rightBlack = ir.rightDetectsBlack();

  if (leftBlack || rightBlack) {

    Serial.println("EDGE DETECTED!");

    stopMotors();
    delay(100);

    backward(distance);
    delay(500);

    right(distance);
    delay(500);

    stopMotors();
    return;
  }

  if (distance > 0 && distance < 20) {

    stopMotors();
    delay(100);

    backward(distance);

    if (distance < 10) {
      right(distance);
    } else {
      left(distance);
    }

    forward(distance);
  }
  else {
    forward(distance);
  }
}


bool safetyCheckManual(int distance)
{
    bool leftBlack = ir.leftDetectsBlack();
    bool rightBlack = ir.rightDetectsBlack();

    if(leftBlack || rightBlack)
    {
        stopMotors();

        motor1.run(BACKWARD);
        motor2.run(BACKWARD);

        delay(300);

        stopMotors();

        return true;
    }

    if(distance > 0 && distance < 20)
    {
        stopMotors();

        motor1.run(BACKWARD);
        motor2.run(BACKWARD);

        delay(300);

        stopMotors();

        return true;
    }
    return false;
}