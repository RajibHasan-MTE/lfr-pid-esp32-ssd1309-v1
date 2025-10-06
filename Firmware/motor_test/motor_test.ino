// TB6612FNG pins
const int PIN_PWMA = 4;     // right motor PWM  
const int PIN_AIN1 = 16;     // right motor IN1
const int PIN_AIN2 = 2;    // right motor IN2

const int PIN_PWMB = 18;    // left motor PWM
const int PIN_BIN1 = 19;    // left motor IN1
const int PIN_BIN2 = 5;     // left motor IN2



// Motor speed (0-255)
const int MOTOR_SPEED = 50;

void setup() {
  // Initialize motor control pins as outputs
  pinMode(PIN_PWMA, OUTPUT);
  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_PWMB, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT);
  pinMode(PIN_BIN2, OUTPUT);
  
  // Initialize serial communication
  Serial.begin(115200);
  Serial.println("Motor Control Ready");
}

void loop() {
  // Test sequence
  Serial.println("Moving FORWARD");
  turnLeft();
  delay(2000);
  /*
  Serial.println("Moving BACKWARD");
  moveBackward();
  delay(2000);
  
  Serial.println("Turning LEFT");
  turnLeft();
  delay(2000);
  
  Serial.println("Turning RIGHT");
  turnRight();
  delay(2000);
  
  Serial.println("STOPPING");
  stopMotors();
  delay(2000);
  */
  
}

// Move forward - both motors forward
void moveForward() {
  // Right motor forward
  digitalWrite(PIN_AIN1, HIGH);
  digitalWrite(PIN_AIN2, LOW);
  analogWrite(PIN_PWMA, MOTOR_SPEED);
  
  // Left motor forward
  digitalWrite(PIN_BIN1, HIGH);
  digitalWrite(PIN_BIN2, LOW);
  analogWrite(PIN_PWMB, MOTOR_SPEED);
}

// Move backward - both motors backward
void moveBackward() {
  // Right motor backward
  digitalWrite(PIN_AIN1, LOW);
  digitalWrite(PIN_AIN2, HIGH);
  analogWrite(PIN_PWMA, MOTOR_SPEED);
  
  // Left motor backward
  digitalWrite(PIN_BIN1, LOW);
  digitalWrite(PIN_BIN2, HIGH);
  analogWrite(PIN_PWMB, MOTOR_SPEED);
}

// Turn left - right motor forward, left motor backward
void turnLeft() {
  // Right motor forward
  digitalWrite(PIN_AIN1, HIGH);
  digitalWrite(PIN_AIN2, LOW);
  analogWrite(PIN_PWMA, MOTOR_SPEED);
  
  // Left motor backward
  digitalWrite(PIN_BIN1, LOW);
  digitalWrite(PIN_BIN2, HIGH);
  analogWrite(PIN_PWMB, MOTOR_SPEED);
}

// Turn right - left motor forward, right motor backward
void turnRight() {
  // Right motor backward
  digitalWrite(PIN_AIN1, LOW);
  digitalWrite(PIN_AIN2, HIGH);
  analogWrite(PIN_PWMA, MOTOR_SPEED);
  
  // Left motor forward
  digitalWrite(PIN_BIN1, HIGH);
  digitalWrite(PIN_BIN2, LOW);
  analogWrite(PIN_PWMB, MOTOR_SPEED);
}

// Stop both motors
void stopMotors() {
  // Right motor stop
  digitalWrite(PIN_AIN1, LOW);
  digitalWrite(PIN_AIN2, LOW);
  analogWrite(PIN_PWMA, 0);
  
  // Left motor stop
  digitalWrite(PIN_BIN1, LOW);
  digitalWrite(PIN_BIN2, LOW);
  analogWrite(PIN_PWMB, 0);
}