#include <Arduino.h>
#include <Wire.h>

// ==========================================
// PIN ASSIGNMENTS
// ==========================================

#define GREEN_LED PA5
#define RED_LED PA6
#define YELLOW_LED PA7
#define BLUE_LED D10

#define BUZZER PA8

#define BTN_SEIZURE PA9
#define BTN_MOTIONFAIL PA10
#define BTN_HEARTFAIL PB6
#define BTN_ACK PB7

#define HEART_SENSOR PA0

#define OLED1 0x3C
#define OLED2 0x3D
#define MPU6050 0x68

// ==========================================
// SYSTEM SETTINGS
// ==========================================

#define SAMPLE_PERIOD 20
#define SENSOR_TIMEOUT 250
#define DETECT_SAMPLES 25
#define RECOVERY_SAMPLES 50
#define MOTION_THRESHOLD 26000UL

// ==========================================
// SYSTEM VARIABLES
// ==========================================

bool seizure = false;
bool motionFault = false;
bool heartFault = false;
bool acknowledged = false;

int bpm = 75;

int16_t accelX = 0;
int16_t accelY = 0;
int16_t accelZ = 0;

uint8_t abnormalSamples = 0;
uint8_t normalSamples = 0;

uint32_t lastSample = 0;
uint32_t lastValidSample = 0;
uint32_t sampleInterval = 0;

uint32_t lastDisplay = 0;
uint32_t lastLog = 0;
uint32_t lastBeat = 0;
uint32_t lastRetry = 0;
uint32_t lastHeartRead = 0;

uint8_t displayPage = 0;

// Sensor diagnostics

uint32_t successfulReads = 0;
uint32_t failedReads = 0;

// Alarm timing

uint32_t detectionTime = 0;
uint32_t alarmResponse = 0;

bool alarmPending = false;
bool alarmActive = false;

// Buzzer timing

uint32_t lastBuzzerToggle = 0;
bool buzzerState = false;

// ==========================================
// LIGHTWEIGHT OLED FONT
// ==========================================

const uint8_t font[36][5] = {

  {0x3E,0x51,0x49,0x45,0x3E},
  {0x00,0x42,0x7F,0x40,0x00},
  {0x42,0x61,0x51,0x49,0x46},
  {0x21,0x41,0x45,0x4B,0x31},
  {0x18,0x14,0x12,0x7F,0x10},
  {0x27,0x45,0x45,0x45,0x39},
  {0x3C,0x4A,0x49,0x49,0x30},
  {0x01,0x71,0x09,0x05,0x03},
  {0x36,0x49,0x49,0x49,0x36},
  {0x06,0x49,0x49,0x29,0x1E},

  {0x7E,0x11,0x11,0x11,0x7E},
  {0x7F,0x49,0x49,0x49,0x36},
  {0x3E,0x41,0x41,0x41,0x22},
  {0x7F,0x41,0x41,0x22,0x1C},
  {0x7F,0x49,0x49,0x49,0x41},
  {0x7F,0x09,0x09,0x09,0x01},
  {0x3E,0x41,0x49,0x49,0x7A},
  {0x7F,0x08,0x08,0x08,0x7F},
  {0x00,0x41,0x7F,0x41,0x00},
  {0x20,0x40,0x41,0x3F,0x01},
  {0x7F,0x08,0x14,0x22,0x41},
  {0x7F,0x40,0x40,0x40,0x40},
  {0x7F,0x02,0x0C,0x02,0x7F},
  {0x7F,0x04,0x08,0x10,0x7F},
  {0x3E,0x41,0x41,0x41,0x3E},
  {0x7F,0x09,0x09,0x09,0x06},
  {0x3E,0x41,0x51,0x21,0x5E},
  {0x7F,0x09,0x19,0x29,0x46},
  {0x46,0x49,0x49,0x49,0x31},
  {0x01,0x01,0x7F,0x01,0x01},
  {0x3F,0x40,0x40,0x40,0x3F},
  {0x1F,0x20,0x40,0x20,0x1F},
  {0x3F,0x40,0x38,0x40,0x3F},
  {0x63,0x14,0x08,0x14,0x63},
  {0x07,0x08,0x70,0x08,0x07},
  {0x61,0x51,0x49,0x45,0x43}
};

// ==========================================
// OLED DRIVER
// ==========================================

void oledLine(uint8_t address,
              uint8_t page,
              const char *text) {

  Wire.beginTransmission(address);

  Wire.write(0x00);
  Wire.write(0xB0 | page);
  Wire.write(0x00);
  Wire.write(0x10);

  Wire.endTransmission();

  for (uint8_t block = 0; block < 4; block++) {

    Wire.beginTransmission(address);
    Wire.write(0x40);

    for (uint8_t character = 0;
         character < 5;
         character++) {

      char c = *text ? *text++ : ' ';

      int8_t index = -1;

      if (c >= '0' && c <= '9')
        index = c - '0';

      else if (c >= 'A' && c <= 'Z')
        index = c - 'A' + 10;

      for (uint8_t i = 0; i < 5; i++) {

        Wire.write(
          index >= 0 ? font[index][i] : 0
        );
      }

      Wire.write(0);
    }

    Wire.endTransmission();
  }
}

// ==========================================
// OLED INITIALIZATION
// ==========================================

void oledInit(uint8_t address) {

  const uint8_t commands[] = {

    0xAE,
    0xD5,0x80,
    0xA8,0x3F,
    0xD3,0x00,
    0x40,
    0x8D,0x14,
    0x20,0x02,
    0xA1,
    0xC8,
    0xDA,0x12,
    0x81,0x7F,
    0xD9,0xF1,
    0xDB,0x40,
    0xA4,
    0xA6,
    0xAF
  };

  Wire.beginTransmission(address);
  Wire.write(0x00);
  Wire.write(commands, sizeof(commands));
  Wire.endTransmission();

  for (uint8_t page = 0; page < 8; page++)
    oledLine(address, page, "");
}

// ==========================================
// BPM FORMATTING
// ==========================================

void bpmText(int value, char *buffer) {

  buffer[0] = value >= 100
              ? '0' + value / 100
              : ' ';

  buffer[1] = '0' + (value / 10) % 10;
  buffer[2] = '0' + value % 10;

  buffer[3] = ' ';
  buffer[4] = 'B';
  buffer[5] = 'P';
  buffer[6] = 'M';
  buffer[7] = 0;
}

// ==========================================
// MPU6050 INITIALIZATION
// ==========================================

bool initMPU() {

  Wire.beginTransmission(MPU6050);
  Wire.write(0x6B);
  Wire.write(0x00);

  if (Wire.endTransmission(true) != 0)
    return false;

  delay(5);

  // Configure accelerometer to +/- 2 g.

  Wire.beginTransmission(MPU6050);
  Wire.write(0x1C);
  Wire.write(0x00);

  return Wire.endTransmission(true) == 0;
}

// ==========================================
// MPU6050 DATA CONVERSION
// ==========================================

int16_t readWord() {

  uint8_t highByte = Wire.read();
  uint8_t lowByte = Wire.read();

  return (int16_t)(
    (highByte << 8) | lowByte
  );
}

// ==========================================
// MPU6050 SENSOR READING
// ==========================================

bool readAccelerometer() {

  Wire.beginTransmission(MPU6050);
  Wire.write(0x3B);

  if (Wire.endTransmission(true) != 0) {

    failedReads++;
    return false;
  }

  Wire.requestFrom(
    (uint8_t)MPU6050,
    (uint8_t)6
  );

  if (Wire.available() < 6) {

    while (Wire.available())
      Wire.read();

    failedReads++;
    return false;
  }

  accelX = readWord();
  accelY = readWord();
  accelZ = readWord();

  successfulReads++;

  return true;
}

// ==========================================
// MOVEMENT DETECTION
// ==========================================

void detectMovement() {

  uint32_t magnitude =

    (uint32_t)((int32_t)accelX * accelX) +
    (uint32_t)((int32_t)accelY * accelY) +
    (uint32_t)((int32_t)accelZ * accelZ);

  bool abnormal =

    magnitude >
    MOTION_THRESHOLD * MOTION_THRESHOLD;

  if (abnormal) {

    normalSamples = 0;

    if (abnormalSamples < DETECT_SAMPLES)
      abnormalSamples++;

    if (abnormalSamples >= DETECT_SAMPLES
        && !seizure) {

      seizure = true;
      acknowledged = false;

      detectionTime = millis();
      alarmPending = true;
    }

  } else {

    abnormalSamples = 0;

    if (normalSamples < RECOVERY_SAMPLES)
      normalSamples++;

    if (normalSamples >= RECOVERY_SAMPLES) {

      seizure = false;
      acknowledged = false;
      alarmPending = false;
    }
  }
}

// ==========================================
// ACCELEROMETER MONITORING
// ==========================================

void updateMotion(uint32_t now) {

  if (now - lastSample < SAMPLE_PERIOD)
    return;

  lastSample = now;

  bool simulatedFailure =
    !digitalRead(BTN_MOTIONFAIL);

  bool valid = false;

  if (!simulatedFailure)
    valid = readAccelerometer();

  if (valid) {

    uint32_t readingTime = millis();

    sampleInterval =
      readingTime - lastValidSample;

    lastValidSample = readingTime;

    motionFault = false;

    // Inject simulated abnormal movement.

    if (!digitalRead(BTN_SEIZURE)) {

      bool direction = (now / 100) % 2;

      accelX = direction ? 22000 : -22000;
      accelY = direction ? -18000 : 18000;
      accelZ = 20000;
    }

    detectMovement();

  } else {

    abnormalSamples = 0;
    normalSamples = 0;

    if (millis() - lastValidSample
        >= SENSOR_TIMEOUT) {

      motionFault = true;
    }

    // Attempt sensor recovery.

    if (!simulatedFailure &&
        now - lastRetry >= 500) {

      lastRetry = now;

      initMPU();
    }
  }
}

// ==========================================
// HEART MONITOR
// ==========================================

void updateHeart(uint32_t now) {

  static bool pulseActive = false;
  static uint32_t pulseStart = 0;

  heartFault = !digitalRead(BTN_HEARTFAIL);

  if (heartFault) {

    bpm = 0;
    pulseActive = false;

    digitalWrite(BLUE_LED, LOW);

    return;
  }

  // Read potentiometer every 50 ms.

  if (now - lastHeartRead >= 50 || bpm == 0) {

    lastHeartRead = now;

    uint16_t raw = analogRead(HEART_SENSOR);

    if (raw > 1023)
      raw = 1023;

    bpm = 40 + ((uint32_t)raw * 160 / 1023);
  }

  uint32_t beatInterval = 60000UL / bpm;

  // End heartbeat pulse.

  if (pulseActive &&
      now - pulseStart >= 100) {

    pulseActive = false;

    digitalWrite(BLUE_LED, LOW);
  }

  // Begin heartbeat pulse.

  else if (!pulseActive &&
           now - lastBeat >= beatInterval) {

    lastBeat = now;
    pulseStart = now;
    pulseActive = true;

    digitalWrite(BLUE_LED, HIGH);
  }
}

// ==========================================
// ALARM MANAGEMENT
// ==========================================

void updateAlarm() {

  if (!digitalRead(BTN_ACK) && seizure)
    acknowledged = true;

  digitalWrite(
    GREEN_LED,
    !seizure && !motionFault && !heartFault
  );

  digitalWrite(RED_LED, seizure);

  digitalWrite(
    YELLOW_LED,
    motionFault || heartFault
  );

  alarmActive = seizure && !acknowledged;
}

// ==========================================
// LIGHTWEIGHT BUZZER
// ==========================================

void updateBuzzer() {

  if (!alarmActive) {

    if (buzzerState) {

      buzzerState = false;
      digitalWrite(BUZZER, LOW);
    }

    return;
  }

  uint32_t now = micros();

  if (now - lastBuzzerToggle >= 500) {

    lastBuzzerToggle = now;

    buzzerState = !buzzerState;

    digitalWrite(BUZZER, buzzerState);

    // Measure first buzzer activation.

    if (alarmPending && buzzerState) {

      alarmResponse =
        millis() - detectionTime;

      alarmPending = false;
    }
  }
}

// ==========================================
// OLED DISPLAY UPDATES
// ==========================================

void updateDisplays(uint32_t now) {

  if (now - lastDisplay < 100)
    return;

  lastDisplay = now;

  char buffer[8];

  switch (displayPage) {

    case 0:

      oledLine(
        OLED1, 2,

        motionFault ? "SENSOR ERROR" :
        seizure ? "SEIZURE ALERT" :
        "NORMAL"
      );

      break;

    case 1:

      oledLine(
        OLED1, 4,

        !seizure ? "ALARM OFF" :
        acknowledged ? "ALARM MUTED" :
        "ALARM ACTIVE"
      );

      break;

    case 2:

      oledLine(
        OLED1, 6,

        motionFault ? "CHECK SENSOR" :
        "MOTION ACTIVE"
      );

      break;

    case 3:

      bpmText(bpm, buffer);

      oledLine(
        OLED2, 2,

        heartFault ? "BPM UNKNOWN" :
        buffer
      );

      break;

    case 4:

      oledLine(
        OLED2, 4,

        heartFault ? "SENSOR ERROR" :
        bpm > 120 ? "HIGH RATE" :
        bpm < 60 ? "LOW RATE" :
        "NORMAL"
      );

      break;
  }

  if (++displayPage >= 5)
    displayPage = 0;
}

// ==========================================
// COMPACT SERIAL LOGGING
// ==========================================

void updateLogging(uint32_t now) {

  if (now - lastLog < 1000)
    return;

  lastLog = now;

  Serial.print("BPM=");
  Serial.print(bpm);

  Serial.print(" MS=");
  Serial.print(sampleInterval);

  Serial.print(" S=");
  Serial.print(seizure);

  Serial.print(" MF=");
  Serial.print(motionFault);

  Serial.print(" HF=");
  Serial.print(heartFault);

  Serial.print(" ACK=");
  Serial.print(acknowledged);

  Serial.print(" A=");
  Serial.print(alarmActive);

  Serial.print(" RT=");
  Serial.print(alarmResponse);

  Serial.print(" OK=");
  Serial.print(successfulReads);

  Serial.print(" FAIL=");
  Serial.println(failedReads);
}

// ==========================================
// SETUP
// ==========================================

void setup() {

  Serial.begin(115200);

  pinMode(GREEN_LED, OUTPUT);
  pinMode(RED_LED, OUTPUT);
  pinMode(YELLOW_LED, OUTPUT);
  pinMode(BLUE_LED, OUTPUT);
  pinMode(BUZZER, OUTPUT);

  pinMode(BTN_SEIZURE, INPUT_PULLUP);
  pinMode(BTN_MOTIONFAIL, INPUT_PULLUP);
  pinMode(BTN_HEARTFAIL, INPUT_PULLUP);
  pinMode(BTN_ACK, INPUT_PULLUP);

  digitalWrite(GREEN_LED, LOW);
  digitalWrite(RED_LED, LOW);
  digitalWrite(YELLOW_LED, LOW);
  digitalWrite(BLUE_LED, LOW);
  digitalWrite(BUZZER, LOW);

  analogReadResolution(10);

  Wire.setSDA(PB9);
  Wire.setSCL(PB8);
  Wire.begin();

  Wire.setClock(100000);

  motionFault = !initMPU();

  oledInit(OLED1);
  oledInit(OLED2);

  // Seizure monitor.

  oledLine(OLED1, 0, "SEIZURE MONITOR");
  oledLine(OLED1, 2, "STARTING");
  oledLine(OLED1, 4, "ALARM OFF");

  // Heart monitor.

  oledLine(OLED2, 0, "HEART MONITOR");
  oledLine(OLED2, 2, "75 BPM");
  oledLine(OLED2, 4, "NORMAL");
  oledLine(OLED2, 6, "SIMULATED BPM");

  lastValidSample = millis();
  lastSample = millis();
  lastBeat = millis();

  Serial.println("READY");
}

// ==========================================
// MAIN LOOP
// ==========================================

void loop() {

  updateMotion(millis());

  updateHeart(millis());

  updateAlarm();

  updateBuzzer();

  updateDisplays(millis());

  updateBuzzer();

  updateLogging(millis());

  updateBuzzer();

  // Service buzzer during a bounded delay.

  for (uint8_t i = 0; i < 4; i++) {

    delayMicroseconds(500);

    updateBuzzer();
  }
}
