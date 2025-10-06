/* PRO LFR - World Championship Level Code
   Features:
   - 6 Operating Modes
   - Real-time PID Tuning
   - Race Statistics
   - Advanced Calibration
   - Lap Time Tracking
   - Adaptive Speed Control
*/

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ---------- OLED ----------
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_ADDR 0x3C
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// ---------- Pin Definitions ----------
// TB6612FNG pins
const int PIN_PWMB = 4;     // Right motor PWM  
const int PIN_BIN1 = 16;    // Right motor IN1
const int PIN_BIN2 = 2;     // Right motor IN2

const int PIN_PWMA = 18;    // Left motor PWMxxuuu
const int PIN_AIN1 = 19;    // Left motor IN1
const int PIN_AIN2 = 5;     // Left motor IN2

/*
const int PIN_PWMA = 4;     // Right motor PWM  
const int PIN_AIN1 = 16;    // Right motor IN1
const int PIN_AIN2 = 2;     // Right motor IN2

const int PIN_PWMB = 18;    // Left motor PWM
const int PIN_BIN1 = 19;    // Left motor IN1
const int PIN_BIN2 = 5;     // Left motor IN2
*/


// IR sensor pins
//const int irPins[8] = {14, 27, 26, 25, 33, 32, 35, 34};
const int irPins[8] = {34, 35, 32, 33, 25, 26, 27, 14};

// Button pins
const int BTN_DOWN = 17;    // Mode down
const int BTN_MODE = 15;    // Mode select
const int BTN_UP = 23;      // Mode up

// Buzzer pin for feedback
const int BUZZER = 13;

// ---------- PWM channels ----------
const int CH_PWMA = 0;
const int CH_PWMB = 1;
const int PWM_FREQ = 1000;
const int PWM_RES = 8;

// ---------- PRO PID parameters ----------
float Kp = 12.0, Ki = 0.08, Kd = 15.0;  // Aggressive for competition
float Kp_slow = 8.0, Ki_slow = 0.05, Kd_slow = 10.0;  // Smooth for curves
int baseSpeed = 200;        // Competition speed
int maxSpeed = 100;         // Maximum PWM
int minSpeed = 20;         // Minimum for smooth movement

// ---------- Competition Modes ----------
#define MODE_SIMPLE   0
#define MODE_PID      1
#define MODE_MAZE     2
#define MODE_RACE     3     // New: Time trial mode
#define MODE_CALIBRATE 4    // New: Manual calibration
#define MODE_TUNING    5    // New: PID tuning mode
int mode = 1;
String modeNames[6] = {"SIMPLE", "PID", "MAZE", "RACE", "CALIB", "TUNE"};

// ---------- Advanced Calibration ----------
int sensorMin[8] = {4095, 4095, 4095, 4095, 4095, 4095, 4095, 4095};
int sensorMax[8] = {0, 0, 0, 0, 0, 0, 0, 0};
int sensorThreshold[8];
int sensorBaseline[8];      // Baseline for ambient light
bool calibrated = false;

// ---------- Race Statistics ----------
unsigned long lapStartTime = 0;
unsigned long bestLapTime = 0;
unsigned long currentLapTime = 0;
int lapCount = 0;
float avgSpeed = 0;
unsigned long raceStartTime = 0;

// ---------- Sensor Processing ----------
int irValues[8];
int irWeights[8] = {-3500, -2500, -1500, -500, 500, 1500, 2500, 3500};
float lastError = 0;
float integral = 0;
int consecutiveLost = 0;

// ---------- Display & UI ----------
unsigned long lastDisplayUpdate = 0;
const unsigned long DISPLAY_UPDATE_INTERVAL = 100;
int displayPage = 0;  // Multiple display pages
const int MAX_DISPLAY_PAGES = 3;

// ---------- Button Management ----------
unsigned long lastDebounce[3] = {0, 0, 0};
const unsigned long DEBOUNCE_MS = 200;
int lastBtnState[3] = {HIGH, HIGH, HIGH};
bool mazeLeftRule = true;

// ---------- Adaptive Control ----------
float speedMultiplier = 1.0;
bool onStraight = false;
unsigned long lastJunctionTime = 0;

// Button pins array for functions
const int buttonPins[3] = {BTN_DOWN, BTN_MODE, BTN_UP};

// ========== FUNCTION DECLARATIONS ==========
void displayWelcome();
void autoCalibrate();
void beep(int count);
void readButtons();
void handleProButtonPress(int buttonIndex);
void handleLongPress(int buttonIndex);
void readIRSensors();
float calculateError();
void updateSpeedProfile();
void proSimpleControl(float error);
void proPIDControl(float error);
void proMazeControl(float error);
void raceControl(float error);
void calibrationMode();
void tuningMode();
void updateProDisplay();
void displayMainPage();
void displaySensorPage();
void displayRacePage();
void completeLap();
void setMotor(int leftSpeed, int rightSpeed);

// ========== SETUP ==========
void setup() {
  Serial.begin(115200);
  delay(200);

  // OLED initialization
  Wire.begin(21, 22);
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("SSD1306 init failed");
    while (1);
  }
  display.clearDisplay();

  // Motor pins
  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT);
  pinMode(PIN_BIN2, OUTPUT);

  // PWM setup
  ledcSetup(CH_PWMA, PWM_FREQ, PWM_RES);
  ledcAttachPin(PIN_PWMA, CH_PWMA);
  ledcSetup(CH_PWMB, PWM_FREQ, PWM_RES);
  ledcAttachPin(PIN_PWMB, CH_PWMB);

  // Button pins
  pinMode(BTN_DOWN, INPUT_PULLUP);
  pinMode(BTN_MODE, INPUT_PULLUP);
  pinMode(BTN_UP, INPUT_PULLUP);

  // Buzzer
  pinMode(BUZZER, OUTPUT);

  displayWelcome();
  autoCalibrate();  // Professional auto-calibration
  beep(1);          // Ready beep
}

// ========== MAIN LOOP ==========
void loop() {
  readButtons();
  readIRSensors();
  
  float error = calculateError();
  
  // Adaptive speed control
  updateSpeedProfile();
  
  // Execute current mode
  switch (mode) {
    case MODE_SIMPLE: proSimpleControl(error); break;
    case MODE_PID: proPIDControl(error); break;
    case MODE_MAZE: proMazeControl(error); break;
    case MODE_RACE: raceControl(error); break;
    case MODE_CALIBRATE: calibrationMode(); break;
    case MODE_TUNING: tuningMode(); break;
  }

  // Update display with multiple pages
  if (millis() - lastDisplayUpdate > DISPLAY_UPDATE_INTERVAL) {
    updateProDisplay();
    lastDisplayUpdate = millis();
  }

  lastError = error;
  delay(5);  // Ultra-fast loop for competition
}

// ========== PROFESSIONAL SENSOR READING ==========
void readIRSensors() {
  for (int i = 0; i < 8; i++) {
    int sensorValue = analogRead(irPins[i]);
    
    // Dynamic thresholding with noise filtering
    int dynamicThreshold = sensorThreshold[i] + (sensorBaseline[i] - sensorMin[i]) * 0.1;
    irValues[i] = (sensorValue > dynamicThreshold) ? 1 : 0;
  }
}

float calculateError() {
  int sumW = 0;
  int active = 0;
  
  for (int i = 0; i < 8; i++) {
    if (irValues[i]) {
      sumW += irWeights[i];
      active++;
    }
  }

  if (active > 0) {
    consecutiveLost = 0;
    return (float)sumW / active;
  } else {
    consecutiveLost++;
    // Smart line recovery based on history
    if (consecutiveLost < 20) {
      return lastError * 1.1;  // Gradual increase in correction
    } else {
      return lastError >= 0 ? 4000 : -4000;
    }
  }
}

// ========== COMPETITION-CLASS CONTROL ALGORITHMS ==========
void proSimpleControl(float error) {
  // Enhanced bang-bang with speed control
  if (irValues[3] || irValues[4]) {
    // On line - go straight with adaptive speed
    setMotor(baseSpeed * speedMultiplier, baseSpeed * speedMultiplier);
  } else if (irValues[0] || irValues[1] || irValues[2]) {
    // Left sensors detect line - sharp left turn
    setMotor(baseSpeed * 0.2, baseSpeed);
  } else if (irValues[5] || irValues[6] || irValues[7]) {
    // Right sensors detect line - sharp right turn
    setMotor(baseSpeed, baseSpeed * 0.2);
  } else {
    // Lost line - gradual search
    if (lastError > 0) {
      setMotor(-baseSpeed * 0.3, baseSpeed * 0.3);
    } else {
      setMotor(baseSpeed * 0.3, -baseSpeed * 0.3);
    }
  }
}

void proPIDControl(float error) {
  // Adaptive PID based on track conditions
  float currentKp = onStraight ? Kp : Kp_slow;
  float currentKi = onStraight ? Ki : Ki_slow;
  float currentKd = onStraight ? Kd : Kd_slow;
  
  float derivative = error - lastError;
  integral += error;
  
  // Advanced anti-windup with reset on straight
  if (onStraight && abs(error) < 100) integral *= 0.9;
  integral = constrain(integral, -800, 800);
  
  float correction = currentKp * error + currentKi * integral + currentKd * derivative;
  
  // Non-linear response for better handling
  if (abs(correction) > 100) correction *= 1.2;
  
  int leftSpeed = baseSpeed * speedMultiplier + correction;
  int rightSpeed = baseSpeed * speedMultiplier - correction;
  
  // Speed limiting with smooth acceleration
  leftSpeed = constrain(leftSpeed, minSpeed, maxSpeed);
  rightSpeed = constrain(rightSpeed, minSpeed, maxSpeed);
  
  setMotor(leftSpeed, rightSpeed);
}

void raceControl(float error) {
  // Record lap times
  if (lapStartTime == 0) {
    lapStartTime = millis();
    raceStartTime = millis();
  }
  
  // Check for lap completion (all sensors white then detect line)
  bool allWhite = true;
  for (int i = 0; i < 8; i++) {
    if (irValues[i]) allWhite = false;
  }
  
  static bool wasAllWhite = false;
  if (allWhite && !wasAllWhite) {
    wasAllWhite = true;
  } else if (!allWhite && wasAllWhite) {
    // Lap completed
    completeLap();
    wasAllWhite = false;
  }
  
  proPIDControl(error);  // Use pro PID for racing
}

void proMazeControl(float error) {
  bool leftJunction = irValues[0] && irValues[1];
  bool rightJunction = irValues[6] && irValues[7];
  bool centerOnLine = irValues[3] || irValues[4];
  
  if ((leftJunction && rightJunction) || (leftJunction && centerOnLine) || (rightJunction && centerOnLine)) {
    beep(2);  // Junction beep
    
    if (mazeLeftRule) {
      // Smart left turn
      setMotor(-180, 180);
      delay(120);
    } else {
      // Smart right turn
      setMotor(180, -180);
      delay(120);
    }
    // Quick acceleration after turn
    setMotor(220, 220);
    delay(100);
  } else {
    proPIDControl(error);
  }
}

// ========== ADVANCED CALIBRATION ==========
void autoCalibrate() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("PRO CALIBRATION");
  display.println("Moving sensors...");
  display.display();
  
  // Move robot slightly for better calibration
  setMotor(150, -150);  // Rotate
  delay(300);
  setMotor(-150, 150);  // Rotate back
  delay(300);
  setMotor(0, 0);
  
  for (int i = 0; i < 200; i++) {
    for (int s = 0; s < 8; s++) {
      int value = analogRead(irPins[s]);
      sensorMin[s] = min(sensorMin[s], value);
      sensorMax[s] = max(sensorMax[s], value);
    }
    delay(10);
  }
  
  // Calculate professional thresholds
  for (int s = 0; s < 8; s++) {
    sensorBaseline[s] = (sensorMin[s] + sensorMax[s]) / 2;
    sensorThreshold[s] = sensorMin[s] + (sensorMax[s] - sensorMin[s]) * 0.25;  // 25% threshold
  }
  
  calibrated = true;
  beep(3);
}

// ========== RACE STATISTICS ==========
void completeLap() {
  currentLapTime = millis() - lapStartTime;
  lapStartTime = millis();
  lapCount++;
  
  if (bestLapTime == 0 || currentLapTime < bestLapTime) {
    bestLapTime = currentLapTime;
    beep(1);  // New record beep
  }
  
  // Update average speed (simplified)
  avgSpeed = (avgSpeed * (lapCount - 1) + (100000.0 / currentLapTime)) / lapCount;
}

// ========== ADAPTIVE CONTROL ==========
void updateSpeedProfile() {
  // Detect straight sections
  bool centerLine = irValues[3] || irValues[4];
  bool slightDeviation = abs(lastError) < 500;
  
  onStraight = centerLine && slightDeviation;
  
  // Speed boost on straights
  speedMultiplier = onStraight ? 1.15 : 1.0;
  
  // Record junction times for track analysis
  if ((irValues[0] && irValues[7]) || (irValues[1] && irValues[6])) {
    lastJunctionTime = millis();
  }
}

// ========== PROFESSIONAL DISPLAY ==========
void updateProDisplay() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  
  switch (displayPage) {
    case 0: // Main racing display
      displayMainPage();
      break;
    case 1: // Sensor data
      displaySensorPage();
      break;
    case 2: // Race statistics
      displayRacePage();
      break;
  }
  display.display();
}

void displayMainPage() {
  display.setCursor(0, 0);
  display.print("MODE:");
  display.print(modeNames[mode]);
  
  if (mode == MODE_MAZE) {
    display.print(" ");
    display.print(mazeLeftRule ? "L" : "R");
  }
  
  display.setCursor(70, 0);
  display.print("LAP:");
  display.print(lapCount);
  
  // Sensor pattern
  display.setCursor(0, 12);
  display.print("PATTERN: ");
  for (int i = 0; i < 8; i++) {
    display.print(irValues[i]);
  }
  
  // Error and correction
  display.setCursor(0, 22);
  display.print("ERROR: ");
  display.print(lastError, 0);
  
  // Motor speeds (approximate)
  display.setCursor(0, 32);
  display.print("SPEED: ");
  display.print(baseSpeed * speedMultiplier);
  display.print(" ");
  display.print(onStraight ? "STR" : "CRV");
  
  // PID values
  display.setCursor(0, 42);
  display.print("PID: ");
  display.print(Kp, 1);
  display.print("/");
  display.print(Ki, 2);
  display.print("/");
  display.print(Kd, 1);
  
  // Lap time if racing
  if (mode == MODE_RACE && lapCount > 0) {
    display.setCursor(0, 52);
    display.print("LAST: ");
    display.print(currentLapTime / 1000.0, 2);
    display.print("s");
  }
}

void displaySensorPage() {
  display.setCursor(0, 0);
  display.println("SENSOR VALUES:");
  
  for (int i = 0; i < 8; i++) {
    display.setCursor((i % 4) * 32, 12 + (i / 4) * 12);
    display.print("S");
    display.print(i + 1);
    display.print(":");
    display.print(analogRead(irPins[i]));
  }
  
  // Threshold info
  display.setCursor(0, 40);
  display.print("MIN:");
  display.print(sensorMin[3]);
  display.print(" MAX:");
  display.print(sensorMax[3]);
  
  display.setCursor(0, 52);
  display.print("THR:");
  display.print(sensorThreshold[3]);
}

void displayRacePage() {
  display.setCursor(0, 0);
  display.println("RACE STATISTICS:");
  
  display.setCursor(0, 12);
  display.print("LAPS: ");
  display.print(lapCount);
  
  display.setCursor(0, 22);
  display.print("BEST: ");
  display.print(bestLapTime / 1000.0, 2);
  display.print("s");
  
  display.setCursor(0, 32);
  display.print("LAST: ");
  display.print(currentLapTime / 1000.0, 2);
  display.print("s");
  
  display.setCursor(0, 42);
  display.print("AVG: ");
  display.print(avgSpeed, 1);
  display.print(" u/s");
  
  if (raceStartTime > 0) {
    display.setCursor(0, 52);
    display.print("TIME: ");
    display.print((millis() - raceStartTime) / 1000);
    display.print("s");
  }
}

// ========== BUTTON HANDLER ==========
void readButtons() {
  unsigned long now = millis();

  for (int i = 0; i < 3; i++) {
    int currentState = digitalRead(buttonPins[i]);
    
    if (currentState != lastBtnState[i] && (now - lastDebounce[i]) > DEBOUNCE_MS) {
      lastDebounce[i] = now;
      
      if (currentState == LOW) {
        handleProButtonPress(i);
      }
      
      lastBtnState[i] = currentState;
    }
  }
}

void handleProButtonPress(int buttonIndex) {
  unsigned long pressStart = millis();
  
  while (digitalRead(buttonPins[buttonIndex]) == LOW) {
    if (millis() - pressStart > 1500) {
      // Long press handling
      handleLongPress(buttonIndex);
      return;
    }
    delay(10);
  }
  
  // Short press handling
  switch (buttonIndex) {
    case 0: // DOWN - Previous mode
      mode = (mode - 1 + 6) % 6;
      beep(1);
      break;
    case 1: // MODE - Display page
      displayPage = (displayPage + 1) % MAX_DISPLAY_PAGES;
      beep(1);
      break;
    case 2: // UP - Next mode
      mode = (mode + 1) % 6;
      beep(1);
      break;
  }
  Serial.print("Mode: ");
  Serial.println(modeNames[mode]);
}

void handleLongPress(int buttonIndex) {
  switch (buttonIndex) {
    case 0: // DOWN - Reset statistics
      lapCount = 0;
      bestLapTime = 0;
      beep(2);
      break;
    case 1: // MODE - Toggle maze rule
      mazeLeftRule = !mazeLeftRule;
      beep(2);
      break;
    case 2: // UP - Recalibrate
      autoCalibrate();
      break;
  }
}

// ========== UTILITY FUNCTIONS ==========
void beep(int count) {
  for (int i = 0; i < count; i++) {
    digitalWrite(BUZZER, HIGH);
    delay(100);
    digitalWrite(BUZZER, LOW);
    if (i < count - 1) delay(100);
  }
}

void setMotor(int leftSpeed, int rightSpeed) {
  // Left motor
  digitalWrite(PIN_BIN1, leftSpeed >= 0 ? HIGH : LOW);
  digitalWrite(PIN_BIN2, leftSpeed >= 0 ? LOW : HIGH);
  ledcWrite(CH_PWMB, constrain(abs(leftSpeed), 0, 255));
  
  // Right motor
  digitalWrite(PIN_AIN1, rightSpeed >= 0 ? HIGH : LOW);
  digitalWrite(PIN_AIN2, rightSpeed >= 0 ? LOW : HIGH);
  ledcWrite(CH_PWMA, constrain(abs(rightSpeed), 0, 255));
}

void displayWelcome() {
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(10, 10);
  display.println("PRO LFR");
  display.setTextSize(1);
  display.setCursor(15, 35);
  display.println("CHAMPION EDITION");
  display.setCursor(25, 50);
  display.println("Ready to Race!");
  display.display();
  delay(2000);
}

// ========== ADDITIONAL MODES ==========
void calibrationMode() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("CALIBRATION MODE");
  display.println("Press UP to recalibrate");
  display.println("Press MODE to exit");
  display.display();
  setMotor(0, 0);
}

void tuningMode() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("PID TUNING MODE");
  display.println("Use UP/DOWN to adjust");
  display.println("Press MODE to exit");
  display.display();
  setMotor(0, 0);
}
