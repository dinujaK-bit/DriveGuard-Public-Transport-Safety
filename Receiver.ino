#include <RH_ASK.h>
#include <SPI.h>
#include <WiFi.h>

const char* WIFI_SSID = "WD65";
const char* WIFI_PASS = "12345678";

static const int RF_RX_PIN = 7;
RH_ASK rfReceiver(2000, RF_RX_PIN, -1, -1, false);

static const int ALERT_LED_PIN       = 2;
static const int VIBRATION_MOTOR_PIN = 4;
static const int ALARM_BUZZER_PIN    = 5;

const bool LED_ACTIVE_LOW    = false;
const bool MOTOR_ACTIVE_LOW  = false;
const bool BUZZER_ACTIVE_LOW = true; 

const unsigned long AUTO_DISARM_DELAY_MS = 7000;
const unsigned long BUZZER_MAX_ON_MS     = 10000;
const unsigned long BUZZER_COOLDOWN_MS   = 5000;
const unsigned long LED_TIMEOUT_MS       = 5000;

const int GRIP_SENSOR_PIN = 3;
const int GRIP_THRESHOLD  = 2500;
int lastGripState = -1;
unsigned long lastGripSampleTime = 0;
const unsigned long GRIP_SAMPLE_INTERVAL = 50;

bool isSystemArmed = false;

int latestTiltState  = 0;
int latestSleepState = 0;

unsigned long idleTimerStart = 0;
bool isIdleTimerRunning = false;

unsigned long ledStartTime = 0;
bool isLedActive = false;

enum BuzzerState { BUZZER_IDLE, BUZZER_RINGING, BUZZER_COOLING_DOWN };
BuzzerState currentBuzzerState = BUZZER_IDLE;
unsigned long buzzerStateChangeTime = 0;

void writeOutput(int pin, bool turnOn, bool isActiveLow) {
  int level = turnOn ? HIGH : LOW;
  if (isActiveLow) level = (level == HIGH) ? LOW : HIGH;
  digitalWrite(pin, level);
}

void setVisualAlerts(bool turnOn) {
  writeOutput(ALERT_LED_PIN,       turnOn, LED_ACTIVE_LOW);
  writeOutput(VIBRATION_MOTOR_PIN, turnOn, MOTOR_ACTIVE_LOW);
}

void setBuzzer(bool turnOn) {
  writeOutput(ALARM_BUZZER_PIN, turnOn, BUZZER_ACTIVE_LOW);
}

int parseDataField(const String &msg, char key) {
  String k1 = String(key) + ":";
  String k2 = String(key) + "=";
  int idx = msg.indexOf(k1);
  int keyLen = 2;
  if (idx < 0) { idx = msg.indexOf(k2); keyLen = 2; }
  if (idx < 0) return -1;
  
  int start = idx + keyLen;
  int end = start;
  while (end < (int)msg.length()) {
    char c = msg[end];
    if (c == ',' || c == ' ' || c == '|' || c == ';') break;
    end++;
  }
  
  String val = msg.substring(start, end);
  val.trim();
  if (val.length() == 0) return -1;
  return val.toInt();
}

void checkGripSensor() {
  if (millis() - lastGripSampleTime < GRIP_SAMPLE_INTERVAL) return;
  lastGripSampleTime = millis();
  
  int rawValue = analogRead(GRIP_SENSOR_PIN);
  int isGripped = (rawValue < GRIP_THRESHOLD) ? 1 : 0;
  
  if (isGripped != lastGripState) {
    Serial.print("Grip Status Changed: ");
    Serial.println(isGripped);
    lastGripState = isGripped;
  }
}

void triggerBuzzerSequence() {
  if (currentBuzzerState != BUZZER_RINGING) {
    currentBuzzerState = BUZZER_RINGING;
    buzzerStateChangeTime = millis();
    setBuzzer(true);
    Serial.println("ALARM: BUZZER ON");
  }
}

void startBuzzerCooldown() {
  if (currentBuzzerState != BUZZER_COOLING_DOWN) {
    currentBuzzerState = BUZZER_COOLING_DOWN;
    buzzerStateChangeTime = millis();
    setBuzzer(false);
    Serial.println("ALARM: BUZZER COOLDOWN");
  }
}

void stopBuzzer() {
  if (currentBuzzerState != BUZZER_IDLE) {
    currentBuzzerState = BUZZER_IDLE;
    buzzerStateChangeTime = 0;
    setBuzzer(false);
    Serial.println("ALARM: BUZZER OFF");
  }
}

void armSystem() {
  if (!isSystemArmed) { 
    isSystemArmed = true; 
    Serial.println("SYSTEM STATE: ARMED (Driver is holding wheel)"); 
  }
  isIdleTimerRunning = false; 
  idleTimerStart = 0;
}

void disarmSystem() {
  if (isSystemArmed) { 
    isSystemArmed = false; 
    Serial.println("SYSTEM STATE: DISARMED (Wheel released)"); 
  }
  setVisualAlerts(false); 
  stopBuzzer();
  latestTiltState = 0; 
  latestSleepState = 0; 
  isIdleTimerRunning = false; 
  idleTimerStart = 0;
}

void setup() {
  Serial.begin(115200);
  delay(500); 

  pinMode(ALERT_LED_PIN, OUTPUT);
  pinMode(VIBRATION_MOTOR_PIN, OUTPUT);
  pinMode(ALARM_BUZZER_PIN, OUTPUT);
  
  setVisualAlerts(false);
  setBuzzer(false);

  analogReadResolution(12);

  Serial.println();
  Serial.print("Connecting to WiFi: ");
  Serial.println(WIFI_SSID);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  int tryCount = 0;
  while (WiFi.status() != WL_CONNECTED && tryCount < 20) {
    delay(500);
    Serial.print(".");
    tryCount++;
  }

  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("WiFi Connected!");
    Serial.print("IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("WiFi Failed! Continuing offline...");
  }

  if (!rfReceiver.init()) {
    Serial.println("Radio Receiver (RX) Init Failed!");
    while (1) { delay(1000); }
  }

  Serial.println("System Ready. Waiting for signals...");
}

void loop() {
  unsigned long now = millis();

  checkGripSensor();
  bool isGrippingWheel = (lastGripState == 1);
  
  if (isGrippingWheel) {
    armSystem();
  }

  uint8_t buf[RH_ASK_MAX_MESSAGE_LEN];
  uint8_t buflen = sizeof(buf);

  if (rfReceiver.recv(buf, &buflen)) {
    buf[buflen] = '\0';
    String message = String((char*)buf);
    message.trim();

    int tiltVal = parseDataField(message, 'T');
    int sleepVal = parseDataField(message, 'V');
    
    if (tiltVal != -1) latestTiltState = tiltVal;
    if (sleepVal != -1) latestSleepState = sleepVal;

    if (tiltVal == 1 || sleepVal == 1) {
      if (currentBuzzerState == BUZZER_IDLE) triggerBuzzerSequence();
    }

    Serial.print("Received Radio: "); Serial.println(message);
  }

  if (!isSystemArmed) {
    setVisualAlerts(false); 
    stopBuzzer(); 
    return;
  }

  bool isAlertActive = (latestTiltState == 1) || (latestSleepState == 1);
  
  if (isAlertActive) {
   
    writeOutput(VIBRATION_MOTOR_PIN, true, MOTOR_ACTIVE_LOW);
    
    if (!isLedActive) { 
        isLedActive = true; 
        ledStartTime = now; 
    }
    
    if (now - ledStartTime >= LED_TIMEOUT_MS) {
        writeOutput(ALERT_LED_PIN, false, LED_ACTIVE_LOW);
    } else {
        writeOutput(ALERT_LED_PIN, true, LED_ACTIVE_LOW);
    }
  } else {
    isLedActive = false; 
    setVisualAlerts(false);
  }

  if (isAlertActive) {
    unsigned long elapsed = now - buzzerStateChangeTime;
    switch (currentBuzzerState) {
      case BUZZER_IDLE:         triggerBuzzerSequence(); break;
      case BUZZER_RINGING:      if (elapsed >= BUZZER_MAX_ON_MS) startBuzzerCooldown(); break;
      case BUZZER_COOLING_DOWN: if (elapsed >= BUZZER_COOLDOWN_MS) triggerBuzzerSequence(); break;
    }
  } else {
    stopBuzzer();
  }

  bool isIdleCondition = (!isGrippingWheel) && (latestTiltState == 0) && (latestSleepState == 0);
  
  if (isIdleCondition) {
    if (!isIdleTimerRunning) { 
        isIdleTimerRunning = true; 
        idleTimerStart = now; 
    }
    else if (now - idleTimerStart >= AUTO_DISARM_DELAY_MS) { 
        disarmSystem(); 
        return; 
    }
  } else {
    isIdleTimerRunning = false; 
    idleTimerStart = 0;
  }
}