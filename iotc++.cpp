// =====================================================
// ESP8266 NodeMCU 360 Degree Ultrasonic Radar System
// This program rotates an ultrasonic sensor in 360 degrees,
// measures object distance, classifies the zone, activates
// local alerts, and sends the data to Node-RED cloud endpoint.
// =====================================================

#include <ESP8266WiFi.h>
#include <ESP8266HTTPClient.h>

// ---------------- Wi-Fi Configuration ----------------
// SSID and password are used to connect ESP8266 to the local Wi-Fi network.
const char* ssid = "sampurna@vianet";
const char* password = "sampurna535471";

// Node-RED endpoint hosted on EC2.
// ESP8266 sends sensor data to this URL using HTTP POST.
const char* serverName = "http://32.197.211.122:1880/radar-data";

// ---------------- Ultrasonic Sensor Pins ----------------
// TRIG sends the ultrasonic pulse.
// ECHO receives the reflected pulse from the object.
#define TRIG_PIN D2
#define ECHO_PIN D1

// ---------------- Output Devices ----------------
// LEDs and buzzer are used to show the alert level locally.
#define GREEN_LED D5
#define YELLOW_LED D6
#define RED_ALARM_PIN D7  // This pin is shared by Red LED and Buzzer.

// ---------------- Stepper Motor Pins ----------------
// These pins control the ULN2003 stepper motor driver.
#define IN1 D3
#define IN2 D4
#define IN3 D8
#define IN4 D0

// ---------------- Motor and Angle Variables ----------------
int stepDelay = 2;        // Small delay for stable motor movement.
int currentStep = 0;      // Stores the current step sequence position.
int currentAngle = 0;     // Stores the current scanning angle.
int direction = 1;        // 1 means clockwise, -1 means anti-clockwise.

const int stepsPerRevolution = 4096;
const int stepsFor6Degrees = 68; // Approximate steps needed for 6-degree rotation.

// Step sequence for driving the 28BYJ-48 stepper motor.
int steps[8][4] = {
  {1, 0, 0, 0}, {1, 1, 0, 0}, {0, 1, 0, 0}, {0, 1, 1, 0},
  {0, 0, 1, 0}, {0, 0, 1, 1}, {0, 0, 0, 1}, {1, 0, 0, 1}
};

// ---------------- Offline Handling ----------------
// These variables help reduce delay if Node-RED is temporarily offline.
unsigned long lastHttpAttempt = 0;
bool nodeRedOnline = true;

void setup() {
  Serial.begin(115200);

  // Set sensor, LED, buzzer, and motor pins as input or output.
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(GREEN_LED, OUTPUT);
  pinMode(YELLOW_LED, OUTPUT);
  pinMode(RED_ALARM_PIN, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // Keep ultrasonic trigger low at the start and stop the motor.
  digitalWrite(TRIG_PIN, LOW);
  stopMotor();

  // Connect the ESP8266 to Wi-Fi.
  WiFi.begin(ssid, password);
  Serial.print("Connecting WiFi");

  int wifiAttempts = 0;
  while (WiFi.status() != WL_CONNECTED && wifiAttempts < 20) {
    delay(500);
    Serial.print(".");
    wifiAttempts++;
  }

  // Display Wi-Fi connection status in Serial Monitor.
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi Connected!");
  } else {
    Serial.println("\nWiFi Failed! Starting in Offline Mode.");
  }

  // Move the motor to the starting position.
  goToZeroPosition();
}

void loop() {
  // 1. Rotate the ultrasonic sensor by 6 degrees.
  if (direction == 1) {
    rotateForward(stepsFor6Degrees);
  } else {
    rotateBackward(stepsFor6Degrees);
  }

  // 2. Update the current angle.
  // When the angle reaches 360 degrees, the direction is reversed.
  currentAngle += (6 * direction);

  if (currentAngle >= 360) {
    direction = -1; // Change to anti-clockwise direction.
  } else if (currentAngle <= 0) {
    direction = 1;  // Change to clockwise direction.
  }

  // 3. Read distance from ultrasonic sensor.
  float distance = getDistance();

  // 4. Classify the detected distance into a zone.
  String zone = getZone(distance);

  // 5. Activate the correct LED or buzzer based on the zone.
  checkZone(distance);

  // 6. Print values in Serial Monitor for testing and debugging.
  Serial.print("Angle: ");
  Serial.print(currentAngle);
  Serial.print(" | Dist: ");
  Serial.print(distance);
  Serial.print(" | Zone: ");
  Serial.println(zone);

  // 7. Send angle, distance, and zone data to Node-RED cloud endpoint.
  sendToNodeRed(currentAngle, distance, zone);

  delay(50); // Short delay for stable operation.
}

// =====================================================
// Function: Send data to Node-RED
// This function sends sensor data to the Node-RED endpoint
// using HTTP POST in JSON format.
// =====================================================
void sendToNodeRed(int angle, float distance, String zone) {
  // Do not send data if Wi-Fi is not connected.
  if (WiFi.status() != WL_CONNECTED) return;

  // If Node-RED was offline, wait before trying again.
  if (!nodeRedOnline && (millis() - lastHttpAttempt < 2000)) return;

  lastHttpAttempt = millis();

  HTTPClient http;
  WiFiClient client;

  // Start HTTP connection to Node-RED endpoint.
  http.begin(client, serverName);
  http.setTimeout(500);
  http.addHeader("Content-Type", "application/json");

  // Create JSON data to send to Node-RED.
  String json = "{\"angle\":" + String(angle) +
                ",\"distance\":" + String(distance) +
                ",\"zone\":\"" + zone + "\"}";

  // Send data using HTTP POST method.
  int httpResponseCode = http.POST(json);

  // Check whether the data was sent successfully.
  if (httpResponseCode > 0) {
    nodeRedOnline = true;
  } else {
    nodeRedOnline = false;
    Serial.println("Node-RED offline. Lag prevention active.");
  }

  http.end();
}

// =====================================================
// Function: Zone Classification
// This function classifies the distance into safe,
// warning, danger, or no_data zone.
// =====================================================
String getZone(float distance) {
  if (distance == -1) return "no_data";
  if (distance > 30) return "safe";
  if (distance > 15) return "warning";
  return "danger";
}

// =====================================================
// Function: Local Alert Output
// This function turns on the correct LED or buzzer
// according to the measured distance.
// =====================================================
void checkZone(float distance) {
  if (distance == -1) {
    digitalWrite(GREEN_LED, LOW);
    digitalWrite(YELLOW_LED, LOW);
    digitalWrite(RED_ALARM_PIN, LOW);
  } else if (distance > 30) {
    digitalWrite(GREEN_LED, HIGH);
    digitalWrite(YELLOW_LED, LOW);
    digitalWrite(RED_ALARM_PIN, LOW);
  } else if (distance > 15) {
    digitalWrite(GREEN_LED, LOW);
    digitalWrite(YELLOW_LED, HIGH);
    digitalWrite(RED_ALARM_PIN, LOW);
  } else {
    digitalWrite(GREEN_LED, LOW);
    digitalWrite(YELLOW_LED, LOW);
    digitalWrite(RED_ALARM_PIN, HIGH);
  }
}

// =====================================================
// Function: Distance Measurement
// This function measures object distance using HC-SR04.
// The distance is calculated using echo time.
// =====================================================
float getDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(5);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 30000);

  // If no echo is received, return -1 as no data.
  if (duration == 0) return -1;

  // Distance calculation in centimetres.
  return duration * 0.0343 / 2.0;
}

// =====================================================
// Function: Rotate Motor Forward
// This moves the stepper motor in clockwise direction.
// =====================================================
void rotateForward(int stepsCount) {
  for (int i = 0; i < stepsCount; i++) {
    stepMotor(currentStep);
    currentStep++;

    if (currentStep >= 8) currentStep = 0;

    delay(stepDelay);
  }
}

// =====================================================
// Function: Rotate Motor Backward
// This moves the stepper motor in anti-clockwise direction.
// =====================================================
void rotateBackward(int stepsCount) {
  for (int i = 0; i < stepsCount; i++) {
    stepMotor(currentStep);
    currentStep--;

    if (currentStep < 0) currentStep = 7;

    delay(stepDelay);
  }
}

// =====================================================
// Function: Step Motor
// This function sends the step sequence to the motor driver.
// =====================================================
void stepMotor(int stepIndex) {
  digitalWrite(IN1, steps[stepIndex][0]);
  digitalWrite(IN2, steps[stepIndex][1]);
  digitalWrite(IN3, steps[stepIndex][2]);
  digitalWrite(IN4, steps[stepIndex][3]);
}

// =====================================================
// Function: Go to Zero Position
// This moves the motor to the starting position before scanning.
// =====================================================
void goToZeroPosition() {
  rotateBackward(stepsPerRevolution / 2);
  stopMotor();

  currentStep = 0;
  currentAngle = 0;
}

// =====================================================
// Function: Stop Motor
// This turns off all stepper motor control pins.
// =====================================================
void stopMotor() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}