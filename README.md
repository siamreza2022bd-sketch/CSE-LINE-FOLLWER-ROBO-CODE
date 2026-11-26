# CSE-LINE-FOLLWER-ROBO-CODE



/*
 * SiamReza2312076 IUB
 * Line Following Robot with Obstacle Detection
 * Board: Arduino Nano
 * Motor Driver: L298N
 * Sensors: 5-Channel IR Sensor + HC-SR04
 */

// --- Motor Driver Connections ---
#define ENA 10
#define IN1 8
#define IN2 7
#define IN3 11
#define IN4 12
#define ENB 5

// --- Ultrasonic Sensor Connections ---
#define TRIG_PIN 2
#define ECHO_PIN 3

#define LINE_LOST 420

// --- IR Sensor Configuration (Left to Right) ---
const int irPins[5] = {A0, A1, A2, A3, A4};
int s[5] = {0, 0, 0, 0, 0};

// --- Robot Speed and PD Settings ---
int baseSpeed = 160;
int centerSpeed = 150;
int searchSpeed = 180;

float kp = 1.0;
float kd = 1.0;

const int obstacleDistance = 15;

// --- Previous Movement Data ---
int lastError = 0;
int lastSensor = 0;

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
}

void loop() {
  int distance = getDistance();

  if (distance > 0 && distance < obstacleDistance) {
    avoidObstacle();
  }
  else {
    lineFollow();
  }
}

// ===== ULTRASONIC SENSOR FUNCTION =====
int getDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 3000);

  if (duration == 0) {
    return 0;
  }

  int distance = duration * 0.034 / 2;
  return distance;
}

// ===== ROBOT STOP FUNCTION =====
void pauseRobot(int ms) {
  wheel(0, 0);
  delay(ms);
}

// ===== OBSTACLE AVOIDANCE FUNCTION =====
void avoidObstacle() {

  // Step 1: Stop the robot
  pauseRobot(200);

  // Step 2: Turn right
  wheel(110, -110);
  delay(600);
  pauseRobot(200);

  // Step 3: Move forward
  wheel(100, 100);
  delay(1000);
  pauseRobot(200);

  // Step 4: Turn left
  wheel(-110, 110);
  delay(600);
  pauseRobot(200);

  // Step 5: Pass the obstacle
  wheel(110, 110);
  delay(500);
  pauseRobot(200);

  // Step 6: Return towards the original path
  wheel(-110, 110);
  delay(600);
  pauseRobot(200);

  // Step 7: Search for the line
  unsigned long startTime = millis();

  while (readSensor() == LINE_LOST &&
         millis() - startTime < 3000) {
    wheel(100, 100);
  }

  lastError = 0;
}

// ===== MOTOR MOVEMENT CONTROL =====
void wheel(int leftSpeed, int rightSpeed) {

  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  // Left motor direction
  if (leftSpeed > 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  }
  else if (leftSpeed < 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  }
  else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
  }

  // Right motor direction
  if (rightSpeed > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  }
  else if (rightSpeed < 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  }
  else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
  }

  // Apply motor speed
  analogWrite(ENB, abs(leftSpeed));
  analogWrite(ENA, abs(rightSpeed));
}

// ===== IR SENSOR READING FUNCTION =====
int readSensor() {

  int sum = 0;
  int weighted = 0;

  for (int i = 0; i < 5; i++) {

    s[i] = 1 - digitalRead(irPins[i]);

    sum += s[i];
    weighted += s[i] * (i + 1) * 10;
  }

  // Store the last detected line direction
  if (s[0] == 1) {
    lastSensor = 1;
  }
  else if (s[4] == 1) {
    lastSensor = 2;
  }

  if (sum == 0) {
    return LINE_LOST;
  }

  return (weighted / sum) - 30;
}

// ===== RIGHT TURN FUNCTION =====
void turnRight() {

  wheel(100, -100);
  delay(500);
}

// ===== PD LINE FOLLOWING FUNCTION =====
void lineFollow() {

  int error = readSensor();

  // Condition 1: Line is not detected
  if (error == LINE_LOST) {

    if (lastSensor == 1) {
      wheel(-searchSpeed, searchSpeed);
    }
    else if (lastSensor == 2) {
      wheel(searchSpeed, -searchSpeed);
    }

    return;
  }

  // Condition 2: T-junction detection
  if (s[0] == 1 && s[1] == 1 &&
      s[2] == 1 && s[3] == 1 &&
      s[4] == 1) {

    turnRight();
    return;
  }

  // Condition 3: Normal PD line following
  int correction = (kp * error) +
                   (kd * (error - lastError));

  int speed = baseSpeed;

  if (abs(error) < 10) {
    speed = centerSpeed;
  }

  wheel(speed + correction, speed - correction);

  if (error != lastError) {
    delay(5);
  }

  lastError = error;
}
