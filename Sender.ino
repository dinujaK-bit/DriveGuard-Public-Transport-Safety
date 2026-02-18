#include <RH_ASK.h>
#include <SPI.h>
#include <Wire.h>
#include <MPU6050_light.h>
#include <math.h>

static const int RF_TX_PIN = 6;  
RH_ASK rfTransmitter(2000, -1, RF_TX_PIN, -1, false); 

static const int SDA_PIN = 8;
static const int SCL_PIN = 9;
MPU6050 mpuSensor(Wire);

float PITCH_THRESHOLD_DEG = 12.0; 
float ROLL_THRESHOLD_DEG  = 12.0;

unsigned long ALERT_DURATION_MS = 1200;
unsigned long ALERT_COOLDOWN_MS = 500;

unsigned long PITCH_AVERAGE_TIME_MS = 20000;
unsigned long ROLL_AVERAGE_TIME_MS  = 2000;

float GYRO_SENSITIVITY = 250.0;

unsigned long WARMUP_TIME_MS = 6000;
float WARMUP_SMOOTHING = 0.12;

unsigned long MIN_SEND_INTERVAL_MS = 200;

float SLEEP_PITCH_TOLERANCE = 2.0;
float SLEEP_ROLL_TOLERANCE  = 2.0;
float SLEEP_MOTION_MAX      = 0.05;
unsigned long SLEEP_TRIGGER_TIME_MS = 10000;

float WAKE_PITCH_RESET = 4.0;
float WAKE_ROLL_RESET  = 4.0;
float WAKE_MOTION_RESET = 0.10;

static const unsigned long FORCED_UPDATE_INTERVAL_MS = 12000;
static const unsigned long KEEPALIVE_INTERVAL_MS     = 300;

float movementBaseLevel = 0.0;
bool isMotionInitialized = false;
unsigned long systemStartTime = 0;

unsigned long sleepStartTime = 0;

bool isPitchAverageInit = false;
float pitchAverage = 0.0;
unsigned long lastPitchUpdateMs = 0;

bool isRollAverageInit = false;
float rollAverage = 0.0;
unsigned long lastRollUpdateMs = 0;

unsigned long alertEndTime = 0;
unsigned long lastTriggerTime = 0;

int lastSentTiltState = 0;
int lastSentSleepState  = 0;

int pendingTiltState = 0;
int pendingSleepState  = 0;
bool isUpdatePending = false;

unsigned long lockoutEndTime = 0;
unsigned long lastPacketSentTime = 0;
unsigned long lastKeepaliveTime = 0;

float calculateMagnitude3D(float x, float y, float z) { 
  return sqrt(x*x + y*y + z*z); 
}

float updateEMA(float currentAverage, float newValue, unsigned long dtMs, unsigned long timeConstantMs) {
  if (timeConstantMs == 0) return newValue;
  float dt = (float)dtMs;
  float alpha = dt / (dt + (float)timeConstantMs);
  return (1.0f - alpha) * currentAverage + alpha * newValue;
}

void sendRadioPacket(unsigned long now, float pitchDev, float rollDev, float movement, int isTilt, int isSleep) {
  char payload[24];
 
  snprintf(payload, sizeof(payload), "T:%d,V:%d", lastSentTiltState, lastSentSleepState);

  rfTransmitter.send((uint8_t*)payload, strlen(payload));
  rfTransmitter.waitPacketSent();

  Serial.print("Sent: "); Serial.print(payload);
  Serial.print(" | PitchDev="); Serial.print(pitchDev, 1);
  Serial.print(" RollDev="); Serial.print(rollDev, 1);
  Serial.print(" | MoveLevel="); Serial.print(movement, 4);

  Serial.print(" | TiltActive="); Serial.print(isTilt);
  Serial.print(" SleepActive="); Serial.print(isSleep);

  Serial.print(" | Lockout=");
  if (now < lockoutEndTime) Serial.print((long)(lockoutEndTime - now));
  else Serial.print(0);
  Serial.println("ms");
}

void setup() {
  Serial.begin(115200);
  delay(300);

  if (!rfTransmitter.init()) {
    Serial.println("Radio Transmitter Init Failed!");
    while (1) delay(100);
  }
  Serial.println("315MHz Transmitter Ready.");

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setTimeOut(100);

  byte status = mpuSensor.begin();
  if (status != 0) {
    Serial.print("MPU6050 Error! Status=");
    Serial.println(status);
    while (1) delay(100);
  }

  delay(1000);
  Serial.println("Calibrating Sensor... DO NOT MOVE.");
  mpuSensor.calcOffsets(true, true);
  Serial.println("Calibration Done.");

  systemStartTime = millis();

  unsigned long now = millis();
  lastTriggerTime = now - ALERT_COOLDOWN_MS;

  lastSentTiltState = 0;
  lastSentSleepState  = 0;

  pendingTiltState = 0;
  pendingSleepState  = 0;
  isUpdatePending = false;

  lockoutEndTime = 0;
  lastPacketSentTime = 0;
  lastKeepaliveTime = 0;
}

void loop() {
  mpuSensor.update();
  unsigned long now = millis();

  float currentRoll = mpuSensor.getAngleX();
  float currentPitch = mpuSensor.getAngleY();

  if (!isPitchAverageInit) {
    pitchAverage = currentPitch;
    isPitchAverageInit = true;
    lastPitchUpdateMs = now;
  } else {
    unsigned long dt = now - lastPitchUpdateMs;
    lastPitchUpdateMs = now;
    pitchAverage = updateEMA(pitchAverage, currentPitch, dt, PITCH_AVERAGE_TIME_MS);
  }

  if (!isRollAverageInit) {
    rollAverage = currentRoll;
    isRollAverageInit = true;
    lastRollUpdateMs = now;
  } else {
    unsigned long dt = now - lastRollUpdateMs;
    lastRollUpdateMs = now;
    rollAverage = updateEMA(rollAverage, currentRoll, dt, ROLL_AVERAGE_TIME_MS);
  }

  float pitchDeviation = currentPitch - pitchAverage;
  float rollDeviation  = currentRoll - rollAverage;

  bool isTiltThresholdExceeded = (fabs(pitchDeviation) > PITCH_THRESHOLD_DEG) || 
                                 (fabs(rollDeviation) > ROLL_THRESHOLD_DEG);

  if (isTiltThresholdExceeded && (now - lastTriggerTime) >= ALERT_COOLDOWN_MS) {
    lastTriggerTime = now;
    alertEndTime = now + ALERT_DURATION_MS;
  }

  int isTiltActive = (now < alertEndTime) ? 1 : 0;

  float ax = mpuSensor.getAccX();
  float ay = mpuSensor.getAccY();
  float az = mpuSensor.getAccZ();
  float accelMagnitude = calculateMagnitude3D(ax, ay, az);
  float accelVariance = fabs(accelMagnitude - 1.0);

  float gx = mpuSensor.getGyroX();
  float gy = mpuSensor.getGyroY();
  float gz = mpuSensor.getGyroZ();
  float gyroMagnitude = calculateMagnitude3D(gx, gy, gz);

  float movementIntensity = accelVariance + (gyroMagnitude / GYRO_SENSITIVITY);

  if (!isMotionInitialized) {
    movementBaseLevel = movementIntensity;
    isMotionInitialized = true;
  } else {
    bool isWarmingUp = (now - systemStartTime) < WARMUP_TIME_MS;
    if (isWarmingUp) {
      movementBaseLevel = (1.0 - WARMUP_SMOOTHING) * movementBaseLevel + WARMUP_SMOOTHING * movementIntensity;
    }
  }

  bool isStill =
    (fabs(pitchDeviation) <= SLEEP_PITCH_TOLERANCE) &&
    (fabs(rollDeviation)  <= SLEEP_ROLL_TOLERANCE)  &&
    (movementIntensity    <= SLEEP_MOTION_MAX);

  bool isActive =
    (fabs(pitchDeviation) > WAKE_PITCH_RESET) ||
    (fabs(rollDeviation)  > WAKE_ROLL_RESET)  ||
    (movementIntensity    > WAKE_MOTION_RESET);

  if (isStill) {
    if (sleepStartTime == 0) sleepStartTime = now;
  } else if (isActive) {
    sleepStartTime = 0;
  }

  int isSleepActive = (sleepStartTime != 0 && (now - sleepStartTime >= SLEEP_TRIGGER_TIME_MS)) ? 1 : 0;

  if (isTiltActive != lastSentTiltState || isSleepActive != lastSentSleepState) {
    pendingTiltState = isTiltActive;
    pendingSleepState = isSleepActive;
    isUpdatePending = true;
  }

  bool canSendPacket = (now - lastPacketSentTime >= MIN_SEND_INTERVAL_MS);

  if (canSendPacket && isUpdatePending && now >= lockoutEndTime) {
    lastSentTiltState = pendingTiltState;
    lastSentSleepState  = pendingSleepState;
    isUpdatePending = false;

    lastPacketSentTime = now;
    lastKeepaliveTime = now;

    sendRadioPacket(now, pitchDeviation, rollDeviation, movementIntensity, isTiltActive, isSleepActive);

    lockoutEndTime = now + FORCED_UPDATE_INTERVAL_MS;
  }
 
  else if (canSendPacket && (now - lastKeepaliveTime >= KEEPALIVE_INTERVAL_MS)) {
    lastPacketSentTime = now;
    lastKeepaliveTime = now;

    sendRadioPacket(now, pitchDeviation, rollDeviation, movementIntensity, isTiltActive, isSleepActive);
  }

  delay(5);
}