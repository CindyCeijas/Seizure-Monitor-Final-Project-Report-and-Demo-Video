#include <STM32FreeRTOS.h>
#include <Arduino.h>
#include <Wire.h>
#include <task.h>
#include <queue.h>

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
#define BTN_ACK PB7

#define MPU6050 0x68

// ==========================================
// SYSTEM SETTINGS
// ==========================================

#define SAMPLE_PERIOD 20
#define SENSOR_TIMEOUT 250
#define MOTION_THRESHOLD 676000000UL

#define DETECT_SAMPLES 25
#define RECOVERY_SAMPLES 50

// ==========================================
// SENSOR DATA STRUCTURE
// ==========================================

struct MotionData {

  int16_t x;
  int16_t y;
  int16_t z;

  bool valid;
};

// ==========================================
// FREERTOS HANDLES
// ==========================================

QueueHandle_t sensorQueue;
TaskHandle_t alarmHandle;

// ==========================================
// SHARED SYSTEM VARIABLES
// ==========================================

volatile bool seizure = false;
volatile bool motionFault = false;
volatile bool acknowledged = false;

volatile TickType_t lastValidSample = 0;
volatile TickType_t sampleInterval = 0;

volatile TickType_t detectionTime = 0;
volatile TickType_t alarmResponse = 0;

volatile uint32_t successfulReads = 0;
volatile uint32_t failedReads = 0;

// ==========================================
// MPU6050 INITIALIZATION
// ==========================================

bool initMPU() {

  Wire.beginTransmission(MPU6050);

  Wire.write(0x6B);
  Wire.write(0x00);

  if (Wire.endTransmission(true) != 0)
    return false;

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

bool readMotion(MotionData &data) {

  Wire.beginTransmission(MPU6050);

  Wire.write(0x3B);

  // Use the STOP condition that worked
  // in the functional prototype.

  if (Wire.endTransmission(true) != 0)
    return false;

  Wire.requestFrom(
    (uint8_t)MPU6050,
    (uint8_t)6
  );

  if (Wire.available() < 6) {

    while (Wire.available())
      Wire.read();

    return false;
  }

  data.x = readWord();
  data.y = readWord();
  data.z = readWord();

  return true;
}

// ==========================================
// TASK 1: SENSOR ACQUISITION
// PRIORITY 3
// ==========================================

void SensorTask(void *parameter) {

  TickType_t wakeTime = xTaskGetTickCount();
  TickType_t lastRetry = wakeTime;

  MotionData data = {};

  for (;;) {

    bool enabled =
      digitalRead(BTN_MOTIONFAIL);

    data.valid = enabled && readMotion(data);

    TickType_t now = xTaskGetTickCount();

    if (data.valid) {

      sampleInterval = now - lastValidSample;

      lastValidSample = now;

      successfulReads++;

      // Simulate abnormal movement.

      if (!digitalRead(BTN_SEIZURE)) {

        data.x = 22000;
        data.y = -18000;
        data.z = 20000;
      }

    } else if (enabled) {

      failedReads++;

      // Attempt sensor recovery every 500 ms.

      if (now - lastRetry >= pdMS_TO_TICKS(500)) {

        lastRetry = now;

        initMPU();
      }
    }

    // Transfer readings to Detection Task.

    xQueueOverwrite(sensorQueue, &data);

    // Maintain a 20 ms sampling period.

    vTaskDelayUntil(
      &wakeTime,
      pdMS_TO_TICKS(SAMPLE_PERIOD)
    );
  }
}

// ==========================================
// TASK 2: MOVEMENT DETECTION
// PRIORITY 3
// ==========================================

void DetectionTask(void *parameter) {

  MotionData data;

  uint8_t abnormalSamples = 0;
  uint8_t normalSamples = 0;

  for (;;) {

    // Wait for sensor data.

    if (
      xQueueReceive(
        sensorQueue,
        &data,
        pdMS_TO_TICKS(100)
      ) != pdTRUE || !data.valid
    ) {

      abnormalSamples = 0;
      normalSamples = 0;

      continue;
    }

    // Calculate squared acceleration magnitude.

    uint32_t magnitude =

      (uint32_t)((int32_t)data.x * data.x) +
      (uint32_t)((int32_t)data.y * data.y) +
      (uint32_t)((int32_t)data.z * data.z);

    if (magnitude > MOTION_THRESHOLD) {

      normalSamples = 0;

      if (abnormalSamples < DETECT_SAMPLES)
        abnormalSamples++;

      // Detect sustained abnormal movement.

      if (
        abnormalSamples >= DETECT_SAMPLES &&
        !seizure
      ) {

        taskENTER_CRITICAL();

        acknowledged = false;

        detectionTime = xTaskGetTickCount();

        seizure = true;

        taskEXIT_CRITICAL();

        // Notify the highest-priority task.

        xTaskNotifyGive(alarmHandle);
      }

    } else {

      abnormalSamples = 0;

      if (normalSamples < RECOVERY_SAMPLES)
        normalSamples++;

      // Recover after sustained normal movement.

      if (
        normalSamples >= RECOVERY_SAMPLES &&
        seizure
      ) {

        taskENTER_CRITICAL();

        seizure = false;
        acknowledged = false;

        taskEXIT_CRITICAL();

        xTaskNotifyGive(alarmHandle);
      }
    }
  }
}

// ==========================================
// TASK 3: ALARM MANAGEMENT
// PRIORITY 4 - HIGHEST
// ==========================================

void AlarmTask(void *parameter) {

  bool previousSeizure = false;

  for (;;) {

    // Wait for an alarm notification or
    // periodically check system status.

    ulTaskNotifyTake(
      pdTRUE,
      pdMS_TO_TICKS(10)
    );

    bool active = seizure;

    // Visual seizure alarm.

    digitalWrite(RED_LED, active);

    // Measure visual alarm response time.

    if (active && !previousSeizure) {

      alarmResponse =
        xTaskGetTickCount() - detectionTime;
    }

    // Caregiver acknowledgement.

    if (active && !digitalRead(BTN_ACK)) {

      acknowledged = true;
    }

    // Normal operation indicator.

    digitalWrite(
      GREEN_LED,
      !active && !motionFault
    );

    // Motion sensor fault indicator.

    digitalWrite(
      YELLOW_LED,
      motionFault
    );

    previousSeizure = active;
  }
}

// ==========================================
// TASK 4: SYSTEM MONITORING
// PRIORITY 2
// ==========================================

void MonitoringTask(void *parameter) {

  for (;;) {

    TickType_t now = xTaskGetTickCount();

    // Detect missing sensor data.

    bool newFault =

      now - lastValidSample >=
      pdMS_TO_TICKS(SENSOR_TIMEOUT);

    if (newFault != motionFault) {

      motionFault = newFault;

      // Inform Alarm Task of fault changes.

      xTaskNotifyGive(alarmHandle);
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ==========================================
// TASK 5: SERIAL LOGGING
// PRIORITY 1 - LOWEST
// ==========================================

void LoggingTask(void *parameter) {

  // Printed from inside a running task.

  Serial.println("RTOS RUN");

  for (;;) {

    vTaskDelay(pdMS_TO_TICKS(1000));

    Serial.print("N=");
    Serial.print(successfulReads);

    Serial.print(" E=");
    Serial.print(failedReads);

    Serial.print(" T=");
    Serial.print(
      (uint32_t)sampleInterval *
      portTICK_PERIOD_MS
    );

    Serial.print(" S=");
    Serial.print(seizure);

    Serial.print(" F=");
    Serial.print(motionFault);

    Serial.print(" A=");
    Serial.print(acknowledged);

    Serial.print(" R=");
    Serial.println(
      (uint32_t)alarmResponse *
      portTICK_PERIOD_MS
    );
  }
}

// ==========================================
// ERROR HANDLING
// ==========================================

void startupError() {

  Serial.println("ERROR");

  digitalWrite(YELLOW_LED, HIGH);

  for (;;) {}
}

// ==========================================
// SYSTEM SETUP
// ==========================================

void setup() {

  Serial.begin(115200);

  Serial.println("BOOT");

  // Configure output pins.

  pinMode(GREEN_LED, OUTPUT);
  pinMode(RED_LED, OUTPUT);
  pinMode(YELLOW_LED, OUTPUT);
  pinMode(BLUE_LED, OUTPUT);
  pinMode(BUZZER, OUTPUT);

  digitalWrite(GREEN_LED, LOW);
  digitalWrite(RED_LED, LOW);
  digitalWrite(YELLOW_LED, LOW);
  digitalWrite(BLUE_LED, LOW);
  digitalWrite(BUZZER, LOW);

  // Configure input pins.

  pinMode(BTN_SEIZURE, INPUT_PULLUP);
  pinMode(BTN_MOTIONFAIL, INPUT_PULLUP);
  pinMode(BTN_ACK, INPUT_PULLUP);

  // Initialize I2C communication.

  Wire.setSDA(PB9);
  Wire.setSCL(PB8);

  Wire.begin();

  Wire.setClock(100000);

  // Initialize motion sensor.

  motionFault = !initMPU();

  Serial.println("MPU READY");

  // Create the sensor data queue.

  sensorQueue = xQueueCreate(
    1,
    sizeof(MotionData)
  );

  if (!sensorQueue)
    startupError();

  // Create Alarm Task.

  if (xTaskCreate(
        AlarmTask,
        "A",
        128,
        NULL,
        4,
        &alarmHandle
      ) != pdPASS)
    startupError();

  // Create Sensor Task.

  if (xTaskCreate(
        SensorTask,
        "S",
        256,
        NULL,
        3,
        NULL
      ) != pdPASS)
    startupError();

  // Create Detection Task.

  if (xTaskCreate(
        DetectionTask,
        "D",
        128,
        NULL,
        3,
        NULL
      ) != pdPASS)
    startupError();

  // Create Monitoring Task.

  if (xTaskCreate(
        MonitoringTask,
        "M",
        128,
        NULL,
        2,
        NULL
      ) != pdPASS)
    startupError();

  // Create Logging Task.

  if (xTaskCreate(
        LoggingTask,
        "L",
        192,
        NULL,
        1,
        NULL
      ) != pdPASS)
    startupError();

  Serial.println("RTOS START");

  // Start the FreeRTOS scheduler.

  vTaskStartScheduler();

  // Only reached if scheduler fails.

  startupError();
}

// ==========================================
// MAIN LOOP
// ==========================================

void loop() {

  // All operations are managed by FreeRTOS.
}
