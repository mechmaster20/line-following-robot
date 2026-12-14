/*
  =============================================================================
  07_FINAL_MAZE_SOLVER_FULL_DEBUGGED.ino - Fully Working Line Maze Solver
  =============================================================================
  Platform : ESP32 (Arduino IDE / ESP32 Core 3.x)
  Project  : Meshmerize Line Follower & Maze Solver
  =============================================================================
*/

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_bt.h>

// -----------------------------------------------------------------------------
// Hardware Pin Mapping
// -----------------------------------------------------------------------------
#define SENSOR_COUNT 8

// ESP32 ADC Pins: S1 (Far Left) = 32 -> S8 (Far Right) = 13
const uint8_t sensorPins[SENSOR_COUNT] = {32, 35, 34, 36, 39, 14, 33, 13};

#define QTR_IR_PIN   4   
#define BUTTON_PIN   22  
#define BLUE_LED_PIN 2   
#define RED_LED_PIN  19  
#define BATTERY_PIN  15  

const float BATTERY_DIVIDER_RATIO = 6.0f;
const float TARGET_BATTERY_VOLTS  = 11.9f; 
float measuredBatteryVolts        = 0.0f;
float batteryScaleFactor          = 1.0f;

// TA6586 Motor Pins
const int rightMotorPin1 = 27; 
const int rightMotorPin2 = 26; 
const int leftMotorPin1  = 25; 
const int leftMotorPin2  = 18; 

// PWM Configuration
const int PWMFreq       = 1000;
const int PWMResolution = 12;   // 0 - 4095
const int MAX_PWM_SPEED = 4095;

// Tunable Movement Parameters
int baseSpeed                 = 1200; 
int straightBoostSpeed        = 1750; 
int finalBaseSpeed            = 1450; 
int finalStraightBoostSpeed   = 2200; 
int TURN_SPEED                = 1050; 
int UTURN_SPEED               = 1050; 
int INCH_SPEED                = 850;  

unsigned long PEEK_TIME_1_MS  = 200;  
unsigned long PEEK_TIME_2_MS  = 280;  
int BRAKE_MS                  = 30;   
int CALIB_TURN_SPEED          = 900;  

const uint16_t SETPOINT       = 3500; 

// PD Gains
float Kp                      = 0.550f;
float Kd                      = 0.016f;
const float TURN_REDUCTION_FACTOR = 0.25f;
const int MIN_BASE_SPEED          = 450;

Preferences preferences;

uint16_t rawSensorValues[SENSOR_COUNT];
uint16_t calibratedMin[SENSOR_COUNT];
uint16_t calibratedMax[SENSOR_COUNT];
uint16_t sensorThreshold[SENSOR_COUNT]; 

int lastError = 0;
bool isCalibrated = false;

enum RobotState {
  STATE_IDLE,       
  STATE_DRY_RUN,    
  STATE_FINISHED,   
  STATE_FINAL_RUN   
};

RobotState currentState = STATE_IDLE;

// Topological Graph System
enum Heading { DIR_NORTH = 0, DIR_EAST = 1, DIR_SOUTH = 2, DIR_WEST = 3 };

#define NUM_DIRS 4
#define MAX_GRAPH_NODES 48
#define MAX_PATH_LENGTH 128

struct GraphNode {
  int id;
  long x; 
  long y;
  int neighbors[NUM_DIRS];          
  uint16_t edgeTimeMs[NUM_DIRS];    
  bool exitAvailable[NUM_DIRS];     
  bool exitExplored[NUM_DIRS];      
  bool isGoal;
};

GraphNode mazeGraph[MAX_GRAPH_NODES];
int totalNodes         = 0;
int startNodeId        = 0;
int goalNodeId         = -1;
int lastVisitedNodeId  = -1;
int lastExitDir        = -1;

Heading currentHeading = DIR_NORTH;
long currentX          = 0; 
long currentY          = 0;
unsigned long segmentStartTime = 0;
const long LOOP_CLOSURE_TOLERANCE_MS = 800; 

char solvedPath[MAX_PATH_LENGTH];
int solvedPathLength       = 0;
int finalRunIndex          = 0;
bool hasSavedPath          = false;
unsigned long dijkstraTotalTimeMs = 0;

unsigned long buttonPressStart = 0;
bool isButtonHolding = false;
bool lastButtonState = HIGH;
const unsigned long ABORT_HOLD_MS = 2500;  
const unsigned long RESET_HOLD_MS = 5000;  

unsigned long runStartTime = 0;

// Function Prototypes
void setupPWM();
void stopMotors();
void checkBatteryAtStartup();
void waitForButtonPress(int ledPin, int blinkIntervalMs);
void setMotorSpeeds(int leftSpeed, int rightSpeed);
void applyActiveElectronicBrake();
void readSensorsRaw();
void runPDStep(int activeBaseSpeed, int activeStraightBoost);
uint16_t readLinePosition();
inline bool isWhite(int i);
inline bool areMiddleWhite();
inline bool areAllWhite();
inline bool isWhiteEndBox();
bool isLeftWing();
bool isRightWing();
bool isDeadEnd();
bool isNodeDetected(const char* &detectedType);
bool verifyStationaryEndpoint();

void executeAutoCalibration();
void executePeek();
void executeEndBoxPeek();
void executeLeftTurn();
void executeRightTurn();
void executeUTurn();
void turnAction(char action);

inline int oppositeDir(int dir);
inline char getTurnAction(int fromHeading, int toHeading);
const char* dirName(int dir);
int findOrCreateNode(long candX, long candY, bool isGoalNode);
bool runDijkstraShortestPath();

void startDryRun();
void startFinalRun();
void savePathToNVS();
bool loadPathFromNVS();
void clearNVSSavedPath();

void handleDryRunNode();
void handleDryRunDeadEnd();
void handleFinalRunNode();
void checkButtonState();
void handleSerialCommands();

// -----------------------------------------------------------------------------
// Direct Hardware Sensing Engine (0 - 4095 ADC)
// -----------------------------------------------------------------------------
void readSensorsRaw() {
  for (int i = 0; i < SENSOR_COUNT; i++) {
    rawSensorValues[i] = analogRead(sensorPins[i]);
  }
}

inline bool isWhite(int i) {
  return (rawSensorValues[i] < sensorThreshold[i]);
}

inline bool areMiddleWhite() {
  return isWhite(2) || isWhite(3) || isWhite(4) || isWhite(5);
}

inline bool areAllWhite() {
  for (int i = 0; i < SENSOR_COUNT; i++) {
    if (!isWhite(i)) return false;
  }
  return true;
}

inline bool isWhiteEndBox() {
  int count = 0;
  for (int i = 0; i < SENSOR_COUNT; i++) {
    if (isWhite(i)) count++;
  }
  return (count >= 5);
}

inline bool isLeftWing() {
  return (isWhite(0) && isWhite(1));
}

inline bool isRightWing() {
  return (isWhite(6) && isWhite(7));
}

bool isDeadEnd() {
  int darkCount = 0;
  for (int i = 0; i < SENSOR_COUNT; i++) {
    if (rawSensorValues[i] >= sensorThreshold[i]) darkCount++;
  }
  return (darkCount >= 6);
}

bool isNodeDetected(const char* &detectedType) {
  bool leftWing  = isLeftWing();   
  bool rightWing = isRightWing();  
  bool mid       = areMiddleWhite();

  if (!mid || (!leftWing && !rightWing)) {
    return false;
  }

  if (leftWing && rightWing) {
    detectedType = "CANDIDATE T-JUNCTION / CROSS / END";
    return true;
  }
  if (leftWing && !rightWing) {
    detectedType = "LEFT-T / LEFT TURN";
    return true;
  }
  if (rightWing && !leftWing) {
    detectedType = "RIGHT-T / RIGHT TURN";
    return true;
  }

  return false;
}

uint16_t readLinePosition() {
  uint32_t avg = 0;
  uint32_t sum = 0;
  bool lineDetected = false;

  for (int i = 0; i < SENSOR_COUNT; i++) {
    int value = 0;
    if (rawSensorValues[i] < sensorThreshold[i]) {
      uint16_t span = sensorThreshold[i] - calibratedMin[i];
      if (span > 50) {
        value = ((sensorThreshold[i] - rawSensorValues[i]) * 1000) / span;
      } else {
        value = 1000;
      }
      if (value > 1000) value = 1000;
      if (value < 0) value = 0;
      lineDetected = true;
    }

    avg += (uint32_t)value * (i * 1000);
    sum += value;
  }

  if (!lineDetected || sum == 0) return (lastError < 0) ? 0 : 7000;
  return (uint16_t)(avg / sum);
}

void runPDStep(int activeBaseSpeed, int activeStraightBoost) {
  uint16_t position = readLinePosition();
  int error = (int)position - (int)SETPOINT;
  float P_term = Kp * error;
  float D_term = Kd * (error - lastError);
  int correction = (int)(P_term + D_term);
  lastError = error;

  int currentSpeed = (abs(error) < 350) ? activeStraightBoost : (activeBaseSpeed - (int)(abs(error) * TURN_REDUCTION_FACTOR));
  if (currentSpeed < MIN_BASE_SPEED) currentSpeed = MIN_BASE_SPEED;

  setMotorSpeeds(currentSpeed + correction, currentSpeed - correction);
}

// -----------------------------------------------------------------------------
// Flash Memory Storage & Robust Erasure Routine
// -----------------------------------------------------------------------------
void savePathToNVS() {
  preferences.begin("maze", false);
  preferences.putBool("valid", true);
  preferences.putInt("length", solvedPathLength);
  preferences.putString("path", String(solvedPath));
  preferences.putULong("time", dijkstraTotalTimeMs);
  preferences.end();
  hasSavedPath = true;
  Serial.println("\n>>> DIJKSTRA SHORTEST PATH SAVED TO NVS FLASH <<<");
}

bool loadPathFromNVS() {
  preferences.begin("maze", true);
  bool valid = preferences.getBool("valid", false);

  if (valid) {
    solvedPathLength = preferences.getInt("length", 0);
    String saved = preferences.getString("path", "");
    dijkstraTotalTimeMs = preferences.getULong("time", 0);
    for (int i = 0; i < solvedPathLength && i < MAX_PATH_LENGTH; i++) {
      solvedPath[i] = saved.charAt(i);
    }
    solvedPath[solvedPathLength] = '\0';
    preferences.end();
    hasSavedPath = true;
    return true;
  }

  preferences.end();
  hasSavedPath = false;
  return false;
}

void clearNVSSavedPath() {
  // Wipe namespace
  preferences.begin("maze", false);
  preferences.clear();
  preferences.end();

  // Force-delete explicit keys (Fixes ESP32 core NVS cache bug)
  preferences.begin("maze", false);
  preferences.remove("valid");
  preferences.remove("length");
  preferences.remove("path");
  preferences.remove("time");
  preferences.end();

  hasSavedPath = false;
  solvedPathLength = 0;
  finalRunIndex = 0;
  totalNodes = 0;
  dijkstraTotalTimeMs = 0;
  solvedPath[0] = '\0';
  currentState = STATE_IDLE;

  Serial.println("\n>>> NVS FLASH PATH CLEARED! Robot reset to IDLE. <<<");

  for (int i = 0; i < 6; i++) {
    digitalWrite(RED_LED_PIN, HIGH);
    digitalWrite(BLUE_LED_PIN, LOW);
    delay(80);
    digitalWrite(RED_LED_PIN, LOW);
    digitalWrite(BLUE_LED_PIN, HIGH);
    delay(80);
  }
  digitalWrite(BLUE_LED_PIN, HIGH);
}

// -----------------------------------------------------------------------------
// Auto-Sweep Calibration Engine
// -----------------------------------------------------------------------------
void executeAutoCalibration() {
  Serial.println("\n==================================================");
  Serial.println("  AUTO-SWEEP CALIBRATION STARTING IN 1 SECOND     ");
  Serial.println("==================================================");
  delay(1000);

  for (int i = 0; i < SENSOR_COUNT; i++) {
    calibratedMin[i] = 4095;
    calibratedMax[i] = 0;
  }

  // Pass 1: Turn Left (~300ms)
  setMotorSpeeds(-CALIB_TURN_SPEED, CALIB_TURN_SPEED);
  unsigned long start = millis();
  while (millis() - start < 300) {
    readSensorsRaw();
    for (int i = 0; i < SENSOR_COUNT; i++) {
      if (rawSensorValues[i] < calibratedMin[i]) calibratedMin[i] = rawSensorValues[i];
      if (rawSensorValues[i] > calibratedMax[i]) calibratedMax[i] = rawSensorValues[i];
    }
    digitalWrite(BLUE_LED_PIN, (millis() / 50) % 2 == 0 ? HIGH : LOW);
    delay(2);
  }

  // Pass 2: Turn Right across line (~600ms)
  setMotorSpeeds(CALIB_TURN_SPEED, -CALIB_TURN_SPEED);
  start = millis();
  while (millis() - start < 600) {
    readSensorsRaw();
    for (int i = 0; i < SENSOR_COUNT; i++) {
      if (rawSensorValues[i] < calibratedMin[i]) calibratedMin[i] = rawSensorValues[i];
      if (rawSensorValues[i] > calibratedMax[i]) calibratedMax[i] = rawSensorValues[i];
    }
    digitalWrite(BLUE_LED_PIN, (millis() / 50) % 2 == 0 ? HIGH : LOW);
    delay(2);
  }

  // Pass 3: Return to Center (~300ms)
  setMotorSpeeds(-CALIB_TURN_SPEED, CALIB_TURN_SPEED);
  start = millis();
  while (millis() - start < 300) {
    readSensorsRaw();
    for (int i = 0; i < SENSOR_COUNT; i++) {
      if (rawSensorValues[i] < calibratedMin[i]) calibratedMin[i] = rawSensorValues[i];
      if (rawSensorValues[i] > calibratedMax[i]) calibratedMax[i] = rawSensorValues[i];
    }
    delay(2);
  }

  stopMotors();
  digitalWrite(BLUE_LED_PIN, HIGH);

  Serial.println("\nSensor | GPIO | Calib MIN (White) | Calib MAX (Black) | Threshold");
  Serial.println("-------+------+-------------------+-------------------+----------");
  for (int i = 0; i < SENSOR_COUNT; i++) {
    sensorThreshold[i] = (calibratedMin[i] + calibratedMax[i]) / 2;
    Serial.printf("  S%d   |  %2d  |       %4d        |       %4d        |   %4d\n",
                  i + 1, sensorPins[i], calibratedMin[i], calibratedMax[i], sensorThreshold[i]);
  }
  Serial.println("------------------------------------------------------------------");

  isCalibrated = true;
}

// -----------------------------------------------------------------------------
// Movement & Execution Helpers
// -----------------------------------------------------------------------------
void setupPWM() {
  ledcAttach(rightMotorPin1, PWMFreq, PWMResolution);
  ledcAttach(rightMotorPin2, PWMFreq, PWMResolution);
  ledcAttach(leftMotorPin1, PWMFreq, PWMResolution);
  ledcAttach(leftMotorPin2, PWMFreq, PWMResolution);
}

void stopMotors() {
  ledcWrite(rightMotorPin1, 0);
  ledcWrite(rightMotorPin2, 0);
  ledcWrite(leftMotorPin1, 0);
  ledcWrite(leftMotorPin2, 0);
}

void setMotorSpeeds(int leftSpeed, int rightSpeed) {
  if (leftSpeed > MAX_PWM_SPEED) leftSpeed = MAX_PWM_SPEED;
  if (leftSpeed < -MAX_PWM_SPEED) leftSpeed = -MAX_PWM_SPEED;
  if (rightSpeed > MAX_PWM_SPEED) rightSpeed = MAX_PWM_SPEED;
  if (rightSpeed < -MAX_PWM_SPEED) rightSpeed = -MAX_PWM_SPEED;

  if (leftSpeed >= 0) {
    ledcWrite(leftMotorPin1, leftSpeed);
    ledcWrite(leftMotorPin2, 0);
  } else {
    ledcWrite(leftMotorPin1, 0);
    ledcWrite(leftMotorPin2, -leftSpeed);
  }

  if (rightSpeed >= 0) {
    ledcWrite(rightMotorPin1, rightSpeed);
    ledcWrite(rightMotorPin2, 0);
  } else {
    ledcWrite(rightMotorPin1, 0);
    ledcWrite(rightMotorPin2, -rightSpeed);
  }
}

void checkBatteryAtStartup() {
  analogReadResolution(12);
  pinMode(BATTERY_PIN, INPUT);

  uint32_t mvSum = 0;
  for (int i = 0; i < 60; i++) {
    mvSum += analogReadMilliVolts(BATTERY_PIN);
    delay(2);
  }

  float pinVolts = (float)mvSum / 60.0f / 1000.0f;
  measuredBatteryVolts = pinVolts * BATTERY_DIVIDER_RATIO;

  if (measuredBatteryVolts < 7.0f) {
    batteryScaleFactor = 1.0f;
    return;
  }

  batteryScaleFactor = TARGET_BATTERY_VOLTS / measuredBatteryVolts;
  if (batteryScaleFactor < 0.80f) batteryScaleFactor = 0.80f;
  if (batteryScaleFactor > 1.25f) batteryScaleFactor = 1.25f;

  baseSpeed               = (int)(baseSpeed * batteryScaleFactor);
  straightBoostSpeed      = (int)(straightBoostSpeed * batteryScaleFactor);
  finalBaseSpeed          = (int)(finalBaseSpeed * batteryScaleFactor);
  finalStraightBoostSpeed = (int)(finalStraightBoostSpeed * batteryScaleFactor);
  TURN_SPEED              = (int)(TURN_SPEED * batteryScaleFactor);
  UTURN_SPEED             = (int)(UTURN_SPEED * batteryScaleFactor);
  INCH_SPEED              = (int)(INCH_SPEED * batteryScaleFactor);
  CALIB_TURN_SPEED        = (int)(CALIB_TURN_SPEED * batteryScaleFactor);
}

void waitForButtonPress(int ledPin, int blinkIntervalMs) {
  while (digitalRead(BUTTON_PIN) == HIGH) {
    if (ledPin >= 0) {
      digitalWrite(ledPin, (millis() / blinkIntervalMs) % 2 == 0 ? HIGH : LOW);
    }
    delay(10);
  }
  if (ledPin >= 0) digitalWrite(ledPin, LOW);
  delay(50);
  while (digitalRead(BUTTON_PIN) == LOW) { delay(10); }
  delay(200);
}

void applyActiveElectronicBrake() {
  setMotorSpeeds(-1500, -1500); 
  delay(BRAKE_MS);
  stopMotors();
  delay(15);
}

void executeEndBoxPeek() {
  setMotorSpeeds(INCH_SPEED, INCH_SPEED);
  delay(200); 
  stopMotors();
  delay(30);
}

bool verifyStationaryEndpoint() {
  stopMotors();
  delay(100);
  int whiteHits = 0;
  for (int s = 0; s < 5; s++) {
    readSensorsRaw();
    if (isWhiteEndBox()) whiteHits++;
    delay(10);
  }
  return (whiteHits >= 4);
}

void executePeek() {
  setMotorSpeeds(INCH_SPEED, INCH_SPEED);
  delay(PEEK_TIME_1_MS);

  readSensorsRaw();
  bool lineAhead = areMiddleWhite();
  unsigned long time2 = PEEK_TIME_2_MS;

  if (lineAhead) {
    unsigned long startStage2 = millis();
    while (millis() - startStage2 < time2) {
      readSensorsRaw();
      runPDStep(INCH_SPEED, INCH_SPEED);
      delay(1);
    }
  } else {
    time2 = (PEEK_TIME_2_MS >= 100) ? (PEEK_TIME_2_MS - 100) : 0;
    setMotorSpeeds(INCH_SPEED, INCH_SPEED);
    delay(time2);
  }

  stopMotors();
  delay(30);
  readSensorsRaw();
  lastError = 0;
}

void executeLeftTurn() {
  setMotorSpeeds(-TURN_SPEED, TURN_SPEED);

  unsigned long t0 = millis();
  bool rightWasWhite = isWhite(7);

  while (millis() - t0 < 600) {
    readSensorsRaw();
    if (isWhite(7)) rightWasWhite = true;
    if (!isWhite(7) && !isWhite(0)) {
      if (rightWasWhite || (millis() - t0 > 60)) break;
    }
    delay(1);
  }

  unsigned long timeout = millis();
  while (millis() - timeout < 1200) { 
    readSensorsRaw();
    if (isWhite(0) || isWhite(1)) break;
    delay(1);
  }

  timeout = millis();
  while (millis() - timeout < 800) {
    readSensorsRaw();
    if (isWhite(3) || isWhite(4)) break;
    delay(1);
  }

  stopMotors();
  delay(30);
  lastError = 0;
}

void executeRightTurn() {
  setMotorSpeeds(TURN_SPEED, -TURN_SPEED);

  unsigned long t0 = millis();
  bool leftWasWhite = isWhite(0);

  while (millis() - t0 < 600) {
    readSensorsRaw();
    if (isWhite(0)) leftWasWhite = true;
    if (!isWhite(0) && !isWhite(7)) {
      if (leftWasWhite || (millis() - t0 > 60)) break;
    }
    delay(1);
  }

  unsigned long timeout = millis();
  while (millis() - timeout < 1200) {
    readSensorsRaw();
    if (isWhite(7) || isWhite(6)) break;
    delay(1);
  }

  timeout = millis();
  while (millis() - timeout < 800) {
    readSensorsRaw();
    if (isWhite(3) || isWhite(4)) break;
    delay(1);
  }

  stopMotors();
  delay(30);
  lastError = 0;
}

void executeUTurn() {
  setMotorSpeeds(-UTURN_SPEED, UTURN_SPEED);

  unsigned long t0 = millis();
  bool wasWhite = isWhite(7) || areMiddleWhite();

  while (millis() - t0 < 600) {
    readSensorsRaw();
    if (isWhite(7) || areMiddleWhite()) wasWhite = true;
    if (!isWhite(7) && !isWhite(0) && !areMiddleWhite()) {
      if (wasWhite || (millis() - t0 > 80)) break;
    }
    delay(1);
  }

  unsigned long timeout = millis();
  while (millis() - timeout < 1500) {
    readSensorsRaw();
    if (isWhite(0) || isWhite(1) || isWhite(2) || isWhite(3)) break;
    delay(1);
  }

  timeout = millis();
  while (millis() - timeout < 800) {
    readSensorsRaw();
    if (isWhite(3) || isWhite(4)) {
      setMotorSpeeds(800, -800);
      delay(BRAKE_MS);
      break;
    }
    delay(1);
  }

  stopMotors();
  delay(30);
  lastError = 0;
}

void turnAction(char action) {
  switch (action) {
    case 'L': executeLeftTurn(); break;
    case 'R': executeRightTurn(); break;
    case 'B': executeUTurn(); break;
    case 'S': break;
  }
}

inline int oppositeDir(int dir) { return (dir + 2) % 4; }

inline char getTurnAction(int fromHeading, int toHeading) {
  int diff = (toHeading - fromHeading + 4) % 4;
  if (diff == 0) return 'S';
  if (diff == 1) return 'R';
  if (diff == 2) return 'B';
  return 'L'; 
}

const char* dirName(int dir) {
  switch (dir) {
    case DIR_NORTH: return "NORTH";
    case DIR_EAST:  return "EAST";
    case DIR_SOUTH: return "SOUTH";
    case DIR_WEST:  return "WEST";
    default:        return "UNKNOWN";
  }
}

int findOrCreateNode(long candX, long candY, bool isGoalNode) {
  for (int i = 0; i < totalNodes; i++) {
    long dx = abs(mazeGraph[i].x - candX);
    long dy = abs(mazeGraph[i].y - candY);
    if (dx + dy <= LOOP_CLOSURE_TOLERANCE_MS) {
      if (isGoalNode) mazeGraph[i].isGoal = true;
      return i;
    }
  }

  if (totalNodes >= MAX_GRAPH_NODES) return totalNodes - 1;

  int newId = totalNodes++;
  mazeGraph[newId].id = newId;
  mazeGraph[newId].x = candX;
  mazeGraph[newId].y = candY;
  mazeGraph[newId].isGoal = isGoalNode;

  for (int d = 0; d < NUM_DIRS; d++) {
    mazeGraph[newId].neighbors[d] = -1;
    mazeGraph[newId].edgeTimeMs[d] = 0;
    mazeGraph[newId].exitAvailable[d] = false;
    mazeGraph[newId].exitExplored[d] = false;
  }

  return newId;
}

bool runDijkstraShortestPath() {
  if (goalNodeId < 0 || goalNodeId >= totalNodes) return false;

  uint32_t dist[MAX_GRAPH_NODES];
  int parentNode[MAX_GRAPH_NODES];
  int parentExitDir[MAX_GRAPH_NODES];
  bool visited[MAX_GRAPH_NODES];

  for (int i = 0; i < totalNodes; i++) {
    dist[i] = 0xFFFFFFFF;
    parentNode[i] = -1;
    parentExitDir[i] = -1;
    visited[i] = false;
  }

  dist[startNodeId] = 0;

  for (int count = 0; count < totalNodes; count++) {
    uint32_t minDist = 0xFFFFFFFF;
    int u = -1;

    for (int i = 0; i < totalNodes; i++) {
      if (!visited[i] && dist[i] < minDist) {
        minDist = dist[i];
        u = i;
      }
    }

    if (u == -1 || u == goalNodeId) break;
    visited[u] = true;

    for (int d = 0; d < NUM_DIRS; d++) {
      int v = mazeGraph[u].neighbors[d];
      if (v >= 0 && !visited[v]) {
        uint32_t weight = mazeGraph[u].edgeTimeMs[d];
        if (dist[u] + weight < dist[v]) {
          dist[v] = dist[u] + weight;
          parentNode[v] = u;
          parentExitDir[v] = d;
        }
      }
    }
  }

  if (dist[goalNodeId] == 0xFFFFFFFF) return false;

  dijkstraTotalTimeMs = dist[goalNodeId];

  int pathDirs[MAX_GRAPH_NODES];
  int hopCount = 0;

  int curr = goalNodeId;
  while (curr != startNodeId && curr >= 0) {
    pathDirs[hopCount] = parentExitDir[curr];
    curr = parentNode[curr];
    hopCount++;
    if (hopCount >= MAX_GRAPH_NODES) break;
  }

  solvedPathLength = 0;
  if (hopCount > 1) {
    int activeHeading = pathDirs[hopCount - 1];

    for (int step = hopCount - 2; step >= 0; step--) {
      int nextDir = pathDirs[step];
      char turn = getTurnAction(activeHeading, nextDir);
      solvedPath[solvedPathLength++] = turn;
      activeHeading = nextDir;
    }
  }
  solvedPath[solvedPathLength] = '\0';

  return true;
}

void startDryRun() {
  totalNodes = 0;
  startNodeId = 0;
  goalNodeId = -1;
  currentHeading = DIR_NORTH;
  currentX = 0;
  currentY = 0;

  findOrCreateNode(0, 0, false);
  lastVisitedNodeId = 0;
  lastExitDir = DIR_NORTH;

  currentState = STATE_DRY_RUN;
  lastError = 0;
  runStartTime = millis();
  segmentStartTime = millis();

  digitalWrite(BLUE_LED_PIN, LOW);
  digitalWrite(RED_LED_PIN, LOW);
}

void startFinalRun() {
  currentState = STATE_FINAL_RUN;
  finalRunIndex = 0;
  lastError = 0;
  runStartTime = millis();
  digitalWrite(BLUE_LED_PIN, LOW);
  digitalWrite(RED_LED_PIN, LOW);
}

void handleDryRunNode() {
  unsigned long nodeArrivalTime = millis();
  unsigned long segmentDuration = (segmentStartTime > 0) ? (nodeArrivalTime - segmentStartTime) : 200;
  if (segmentDuration < 250) return; 

  bool preLeft  = isLeftWing();
  bool preRight = isRightWing();
  bool isCandidateT = (preLeft && preRight);

  executePeek();

  readSensorsRaw();
  int postWhiteCount = 0;
  for (int i = 0; i < SENSOR_COUNT; i++) {
    if (isWhite(i)) postWhiteCount++;
  }
  bool postStraight = areMiddleWhite();

  bool isGoal = false;
  if (isCandidateT && postWhiteCount >= 5) {
    executeEndBoxPeek();
    if (verifyStationaryEndpoint()) {
      isGoal = true;
    }
  }

  if (currentHeading == DIR_NORTH) currentY += segmentDuration;
  else if (currentHeading == DIR_EAST)  currentX += segmentDuration;
  else if (currentHeading == DIR_SOUTH) currentY -= segmentDuration;
  else if (currentHeading == DIR_WEST)  currentX -= segmentDuration;

  int thisNodeId = findOrCreateNode(currentX, currentY, isGoal);
  currentX = mazeGraph[thisNodeId].x;
  currentY = mazeGraph[thisNodeId].y;

  if (lastVisitedNodeId >= 0 && lastExitDir >= 0) {
    int entryDir = oppositeDir(lastExitDir);

    mazeGraph[lastVisitedNodeId].neighbors[lastExitDir] = thisNodeId;
    mazeGraph[lastVisitedNodeId].edgeTimeMs[lastExitDir] = segmentDuration;
    mazeGraph[lastVisitedNodeId].exitExplored[lastExitDir] = true;

    mazeGraph[thisNodeId].neighbors[entryDir] = lastVisitedNodeId;
    mazeGraph[thisNodeId].edgeTimeMs[entryDir] = segmentDuration;
    mazeGraph[thisNodeId].exitExplored[entryDir] = true;
  }

  if (isGoal) {
    goalNodeId = thisNodeId;
    stopMotors();
    digitalWrite(RED_LED_PIN, HIGH);
    digitalWrite(BLUE_LED_PIN, HIGH);

    if (runDijkstraShortestPath()) {
      savePathToNVS();
    }

    currentState = STATE_FINISHED;
    return;
  }

  bool hasStraight = postStraight;
  bool hasLeft     = preLeft;
  bool hasRight    = preRight;

  if (isCandidateT) {
    hasLeft     = true;
    hasRight    = true;
  }

  int straightDir = currentHeading;
  int leftDir     = (currentHeading + 3) % 4;
  int rightDir    = (currentHeading + 1) % 4;
  int backDir     = (currentHeading + 2) % 4;

  mazeGraph[thisNodeId].exitAvailable[straightDir] = hasStraight;
  mazeGraph[thisNodeId].exitAvailable[leftDir]     = hasLeft;
  mazeGraph[thisNodeId].exitAvailable[rightDir]    = hasRight;
  mazeGraph[thisNodeId].exitAvailable[backDir]     = true;

  int chosenDir = -1;
  if (hasLeft && !mazeGraph[thisNodeId].exitExplored[leftDir]) {
    chosenDir = leftDir;
  } else if (hasStraight && !mazeGraph[thisNodeId].exitExplored[straightDir]) {
    chosenDir = straightDir;
  } else if (hasRight && !mazeGraph[thisNodeId].exitExplored[rightDir]) {
    chosenDir = rightDir;
  } else {
    if (hasLeft) chosenDir = leftDir;
    else if (hasStraight) chosenDir = straightDir;
    else if (hasRight) chosenDir = rightDir;
    else chosenDir = backDir;
  }

  char turnChosen = getTurnAction(currentHeading, chosenDir);

  lastVisitedNodeId = thisNodeId;
  lastExitDir = chosenDir;
  currentHeading = (Heading)chosenDir;

  turnAction(turnChosen);
  segmentStartTime = millis();
}

void handleDryRunDeadEnd() {
  unsigned long now = millis();
  unsigned long segmentDuration = (segmentStartTime > 0) ? (now - segmentStartTime) : 200;
  if (segmentDuration < 100) segmentDuration = 100;

  executePeek();

  if (currentHeading == DIR_NORTH) currentY += segmentDuration;
  else if (currentHeading == DIR_EAST)  currentX += segmentDuration;
  else if (currentHeading == DIR_SOUTH) currentY -= segmentDuration;
  else if (currentHeading == DIR_WEST)  currentX -= segmentDuration;

  int deadEndNodeId = findOrCreateNode(currentX, currentY, false);
  currentX = mazeGraph[deadEndNodeId].x;
  currentY = mazeGraph[deadEndNodeId].y;

  if (lastVisitedNodeId >= 0 && lastExitDir >= 0) {
    int entryDir = oppositeDir(lastExitDir);

    mazeGraph[lastVisitedNodeId].neighbors[lastExitDir] = deadEndNodeId;
    mazeGraph[lastVisitedNodeId].edgeTimeMs[lastExitDir] = segmentDuration;
    mazeGraph[lastVisitedNodeId].exitExplored[lastExitDir] = true;

    mazeGraph[deadEndNodeId].neighbors[entryDir] = lastVisitedNodeId;
    mazeGraph[deadEndNodeId].edgeTimeMs[entryDir] = segmentDuration;
    mazeGraph[deadEndNodeId].exitExplored[entryDir] = true;
  }

  executeUTurn();

  currentHeading = (Heading)oppositeDir(currentHeading);
  lastVisitedNodeId = deadEndNodeId;
  lastExitDir = currentHeading;

  segmentStartTime = millis();
}

void handleFinalRunNode() {
  bool preLeft  = isLeftWing();
  bool preRight = isRightWing();
  bool isCandidateT = (preLeft && preRight);

  executePeek();

  readSensorsRaw();
  int postWhiteCount = 0;
  for (int i = 0; i < SENSOR_COUNT; i++) {
    if (isWhite(i)) postWhiteCount++;
  }

  if (isCandidateT && postWhiteCount >= 5) {
    executeEndBoxPeek();
    if (verifyStationaryEndpoint()) {
      stopMotors();
      digitalWrite(RED_LED_PIN, HIGH);
      digitalWrite(BLUE_LED_PIN, HIGH);
      currentState = STATE_FINISHED;
      finalRunIndex = 0;
      return;
    }
  }

  if (finalRunIndex < solvedPathLength) {
    char nextTurn = solvedPath[finalRunIndex++];
    turnAction(nextTurn);
    return;
  }
}

// -----------------------------------------------------------------------------
// Pushbutton & Serial Command Engine
// -----------------------------------------------------------------------------
void checkButtonState() {
  bool currentButtonState = digitalRead(BUTTON_PIN);

  if (lastButtonState == HIGH && currentButtonState == LOW) {
    delay(20); 
    if (digitalRead(BUTTON_PIN) == LOW) {
      buttonPressStart = millis();
      isButtonHolding = true;
    }
  }

  if (isButtonHolding && currentButtonState == LOW) {
    unsigned long holdDuration = millis() - buttonPressStart;

    if (holdDuration > 1000) {
      digitalWrite(BLUE_LED_PIN, (millis() / 50) % 2 == 0 ? HIGH : LOW);
    }

    if (holdDuration >= ABORT_HOLD_MS && holdDuration < RESET_HOLD_MS) {
      if (currentState == STATE_DRY_RUN || currentState == STATE_FINAL_RUN) {
        stopMotors();
        currentState = STATE_IDLE;
        digitalWrite(BLUE_LED_PIN, HIGH);
        digitalWrite(RED_LED_PIN, LOW);
      }
    }

    if (holdDuration >= RESET_HOLD_MS) {
      clearNVSSavedPath();
      isButtonHolding = false;
    }
  }

  if (lastButtonState == LOW && currentButtonState == HIGH) {
    if (isButtonHolding) {
      unsigned long totalHold = millis() - buttonPressStart;
      if (totalHold < ABORT_HOLD_MS) {
        if (currentState == STATE_IDLE) {
          if (!isCalibrated) {
            executeAutoCalibration();
          }

          if (hasSavedPath) {
            startFinalRun();
          } else {
            startDryRun();
          }
        }
        else if (currentState == STATE_FINISHED) {
          startFinalRun();
        }
      }
      isButtonHolding = false;
    }
  }

  lastButtonState = currentButtonState;
}

void handleSerialCommands() {
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    if (cmd == 'd' || cmd == 'D') {
      if (!isCalibrated) executeAutoCalibration();
      startDryRun();
    } else if (cmd == 'f' || cmd == 'F') {
      if (hasSavedPath) startFinalRun();
    } else if (cmd == 'c' || cmd == 'C') {
      executeAutoCalibration();
    } else if (cmd == 'x' || cmd == 'X') {
      clearNVSSavedPath();
    } else if (cmd == 's' || cmd == 'S') {
      currentState = STATE_IDLE;
      stopMotors();
    }
  }
}

// -----------------------------------------------------------------------------
// Setup & Loop
// -----------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(500);

  WiFi.mode(WIFI_OFF);
  btStop();

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(BLUE_LED_PIN, OUTPUT);
  pinMode(RED_LED_PIN, OUTPUT);

  pinMode(QTR_IR_PIN, OUTPUT);
  digitalWrite(QTR_IR_PIN, LOW);
  delay(1000);
  digitalWrite(QTR_IR_PIN, HIGH);
  delay(10);

  digitalWrite(BLUE_LED_PIN, HIGH);
  digitalWrite(RED_LED_PIN, LOW);

  pinMode(rightMotorPin1, OUTPUT);
  pinMode(rightMotorPin2, OUTPUT);
  pinMode(leftMotorPin1, OUTPUT);
  pinMode(leftMotorPin2, OUTPUT);

  setupPWM();
  stopMotors();

  analogReadResolution(12);

  isCalibrated = false;
  for (int i = 0; i < SENSOR_COUNT; i++) {
    calibratedMin[i] = 400;
    calibratedMax[i] = 3000;
    sensorThreshold[i] = 2000;
  }

  if (loadPathFromNVS()) {
    currentState = STATE_FINISHED;
  } else {
    currentState = STATE_IDLE;
  }

  // Diagnostics check on startup (Press button to skip)
  Serial.println("\n==================================================");
  Serial.println("  ESP32 LIVE SENSOR READINGS (Press button to exit)");
  Serial.println("==================================================");
  
  unsigned long diagStart = millis();
  while (digitalRead(BUTTON_PIN) == HIGH && millis() - diagStart < 3000) {
    readSensorsRaw();
    Serial.print("Raw ADCs: ");
    for (int i = 0; i < SENSOR_COUNT; i++) {
      Serial.printf("S%d:%4d ", i + 1, rawSensorValues[i]);
    }
    Serial.println();
    digitalWrite(BLUE_LED_PIN, (millis() / 200) % 2 == 0 ? HIGH : LOW);
    delay(100);
  }

  checkBatteryAtStartup();
  executeAutoCalibration();
}

void loop() {
  checkButtonState();
  handleSerialCommands();

  if (currentState == STATE_DRY_RUN) {
    readSensorsRaw();

    if (isDeadEnd()) {
      applyActiveElectronicBrake();
      handleDryRunDeadEnd();
      return;
    }

    const char* detectedType = nullptr;
    if (isNodeDetected(detectedType)) {
      applyActiveElectronicBrake();
      handleDryRunNode();
      return;
    } else {
      runPDStep(baseSpeed, straightBoostSpeed);
    }
  }
  else if (currentState == STATE_FINAL_RUN) {
    readSensorsRaw();

    const char* detectedType = nullptr;
    if (isNodeDetected(detectedType)) {
      applyActiveElectronicBrake();
      handleFinalRunNode();
      return;
    } else {
      runPDStep(finalBaseSpeed, finalStraightBoostSpeed);
    }
  }
  else if (currentState == STATE_FINISHED) {
    stopMotors();
    digitalWrite(BLUE_LED_PIN, (millis() / 200) % 2 == 0 ? HIGH : LOW);
  } else {
    stopMotors();
  }
}