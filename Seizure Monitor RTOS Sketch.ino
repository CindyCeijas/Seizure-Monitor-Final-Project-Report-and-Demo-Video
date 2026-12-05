#include <STM32FreeRTOS.h>
#include <Arduino.h>
#include <Wire.h>
#include <task.h>
#include <queue.h>

// =========================================
// PIN ASSIGNMENTS
// =========================================

#define GREEN_LED PA5
#define RED_LED PA6
#define YELLOW_LED PA7
#define BLUE_LED D10

#define BUZZER PA8

#define SEIZURE_BUTTON PA9
#define MOTION_FAIL PA10
#define HEART_FAIL PB6
#define ACK_BUTTON PB7

#define HEART_SENSOR PA0

#define MPU 0x68
#define OLED1 0x3C
#define OLED2 0x3D

// =========================================
// SYSTEM VARIABLES
// =========================================

volatile bool seizure = false;
volatile bool motionFault = false;
volatile bool heartFault = false;
volatile bool muted = false;

volatile uint16_t bpm = 75;

volatile uint32_t lastSample = 0;
volatile uint32_t sampleInterval = 0;
volatile uint32_t detectionTime = 0;
volatile uint32_t alarmTime = 0;

volatile bool updateDisplay = true;

QueueHandle_t sensorQueue;
TaskHandle_t alarmHandle;

struct MotionData {
  int16_t x;
  int16_t y;
  int16_t z;
};

// =========================================
// LIGHTWEIGHT UART
// =========================================

void uartInit() {

  RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
  RCC->APBENR1 |= RCC_APBENR1_USART2EN;

  GPIOA->MODER &= ~(3UL << 4);
  GPIOA->MODER |=  (2UL << 4);

  GPIOA->AFR[0] &= ~(15UL << 8);
  GPIOA->AFR[0] |=  (1UL << 8);

  USART2->CR1 = 0;
  USART2->BRR = SystemCoreClock / 115200;
  USART2->CR1 = USART_CR1_TE | USART_CR1_UE;
}

void uartChar(char c) {

  while (!(USART2->ISR & USART_ISR_TXE_TXFNF)) {
    taskYIELD();
  }

  USART2->TDR = c;
}

void uartText(const char *text) {

  while (*text)
    uartChar(*text++);
}

void uartNumber(uint32_t value) {

  char digits[10];
  uint8_t n = 0;

  do {
    digits[n++] = '0' + value % 10;
    value /= 10;
  } while (value && n < 10);

  while (n)
    uartChar(digits[--n]);
}

// =========================================
// LIGHTWEIGHT ADC
// =========================================

void adcInit() {

  RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
  RCC->APBENR2 |= RCC_APBENR2_ADCEN;

  GPIOA->MODER |= 3UL;

  ADC1->CR = ADC_CR_ADVREGEN;

  delay(2);

  ADC1->CR |= ADC_CR_ADCAL;

  while (ADC1->CR & ADC_CR_ADCAL) {}

  ADC1->CFGR1 = 0;

  ADC1->CHSELR = 1;

  ADC1->ISR = ADC_ISR_ADRDY;

  ADC1->CR |= ADC_CR_ADEN;

  while (!(ADC1->ISR & ADC_ISR_ADRDY)) {}
}

uint16_t readHeartADC() {

  ADC1->CR |= ADC_CR_ADSTART;

  uint32_t timeout = 10000;

  while (!(ADC1->ISR & ADC_ISR_EOC)) {

    if (--timeout == 0)
      return 4095;
  }

  return ADC1->DR & 0xFFF;
}

// =========================================
// SMALL OLED FONT
// =========================================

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

// =========================================
// OLED DRIVER
// =========================================

void oledLine(uint8_t addr,
              uint8_t page,
              const char *text) {

  Wire.beginTransmission(addr);

  Wire.write(0);
  Wire.write(0xB0 | page);
  Wire.write(0x00);
  Wire.write(0x10);

  Wire.endTransmission();

  for (uint8_t block = 0; block < 4; block++) {

    Wire.beginTransmission(addr);
    Wire.write(0x40);

    for (uint8_t j = 0; j < 5; j++) {

      char c = *text ? *text++ : ' ';

      int8_t index = -1;

      if (c >= '0' && c <= '9')
        index = c - '0';

      if (c >= 'A' && c <= 'Z')
        index = c - 'A' + 10;

      for (uint8_t i = 0; i < 5; i++)
        Wire.write(index < 0 ? 0 : font[index][i]);

      Wire.write(0);
    }

    Wire.endTransmission();
  }
}

void oledInit(uint8_t addr) {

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
    0xA4,
    0xA6,
    0xAF
  };

  Wire.beginTransmission(addr);
  Wire.write(0);
  Wire.write(commands, sizeof(commands));
  Wire.endTransmission();

  for (uint8_t i = 0; i < 8; i++)
    oledLine(addr, i, "");
}

void bpmText(char *text) {

  uint16_t value = bpm;

  text[0] = '0' + value / 100;
  text[1] = '0' + (value / 10) % 10;
  text[2] = '0' + value % 10;
  text[3] = ' ';
  text[4] = 'B';
  text[5] = 'P';
  text[6] = 'M';
  text[7] = 0;
}

// =========================================
// MPU6050 DRIVER
// =========================================

bool initMPU() {

  Wire.beginTransmission(MPU);
  Wire.write(0x6B);
  Wire.write(0);

  return Wire.endTransmission() == 0;
}

int16_t readWord() {

  uint8_t high = Wire.read();
  uint8_t low = Wire.read();

  return (int16_t)((high << 8) | low);
}

bool readMotion(MotionData &data) {

  Wire.beginTransmission(MPU);
  Wire.write(0x3B);

  if (Wire.endTransmission(false))
    return false;

  if (Wire.requestFrom((uint8_t)MPU,
                       (uint8_t)6) != 6)
    return false;

  data.x = readWord();
  data.y = readWord();
  data.z = readWord();

  return true;
}

// =========================================
// DISPLAY UPDATE
// =========================================

// Update only one line at a time.
// The Sensor Task owns the I2C bus.

void refreshDisplay(uint8_t line) {

  char text[8];

  switch (line) {

    case 0:
      oledLine(OLED1, 0, "SEIZURE MONITOR");
      break;

    case 1:
      oledLine(OLED1, 2,
        motionFault ? "SENSOR ERROR" :
        seizure ? "SEIZURE ALERT" :
        "NORMAL");
      break;

    case 2:
      oledLine(OLED1, 4,
        !seizure ? "ALARM OFF" :
        muted ? "ALARM MUTED" :
        "ALARM ACTIVE");
      break;

    case 3:
      oledLine(OLED2, 0, "HEART MONITOR");
      break;

    case 4:

      bpmText(text);

      oledLine(OLED2, 2,
        heartFault ? "BPM UNKNOWN" : text);

      break;

    case 5:

      oledLine(OLED2, 4,
        heartFault ? "SENSOR ERROR" :
        bpm > 120 ? "HIGH RATE" :
        bpm < 60 ? "LOW RATE" :
        "NORMAL");

      break;

    case 6:
      oledLine(OLED2, 6, "SIMULATED BPM");
      break;
  }
}

// =========================================
// TASK 1: SENSOR
// PRIORITY 3
// =========================================

void SensorTask(void *p) {

  TickType_t wake = xTaskGetTickCount();

  MotionData data;

  uint8_t displayLine = 0;
  uint8_t displayCounter = 0;

  while (true) {

    if (digitalRead(MOTION_FAIL)) {

      if (readMotion(data)) {

        if (!digitalRead(SEIZURE_BUTTON)) {

          data.x = 20000;
          data.y = 16000;
          data.z = 22000;
        }

        uint32_t now = millis();

        sampleInterval = now - lastSample;
        lastSample = now;

        xQueueOverwrite(sensorQueue, &data);

      } else {

        initMPU();
      }
    }

    // Simulated heart-rate input

    heartFault = !digitalRead(HEART_FAIL);

    if (heartFault) {

      bpm = 0;

    } else {

      uint16_t raw = readHeartADC();

      bpm = 40 + ((uint32_t)raw * 160 / 4095);
    }

    // Refresh one OLED line every 40 ms.

    if (++displayCounter >= 2) {

      displayCounter = 0;

      refreshDisplay(displayLine);

      if (++displayLine >= 7)
        displayLine = 0;
    }

    vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));
  }
}

// =========================================
// TASK 2: DETECTION
// PRIORITY 3
// =========================================

void DetectionTask(void *p) {

  MotionData data;

  uint8_t abnormal = 0;
  uint8_t normal = 0;

  while (true) {

    if (xQueueReceive(sensorQueue, &data,
        pdMS_TO_TICKS(100)) == pdTRUE) {

      uint32_t magnitude =

        (uint32_t)((int32_t)data.x * data.x) +
        (uint32_t)((int32_t)data.y * data.y) +
        (uint32_t)((int32_t)data.z * data.z);

      if (magnitude > 676000000UL) {

        normal = 0;

        if (abnormal < 25)
          abnormal++;

        if (abnormal == 25 && !seizure) {

          seizure = true;
          muted = false;

          detectionTime = millis();

          xTaskNotifyGive(alarmHandle);
        }

      } else {

        abnormal = 0;

        if (normal < 50)
          normal++;

        if (normal == 50) {

          seizure = false;
          muted = false;
        }
      }

    } else {

      abnormal = 0;
      normal = 0;
    }
  }
}

// =========================================
// TASK 3: ALARM
// PRIORITY 4
// =========================================

void AlarmTask(void *p) {

  bool previous = false;

  while (true) {

    ulTaskNotifyTake(
      pdTRUE, pdMS_TO_TICKS(20));

    if (!digitalRead(ACK_BUTTON) && seizure)
      muted = true;

    bool fault = motionFault || heartFault;

    digitalWrite(GREEN_LED, !seizure && !fault);
    digitalWrite(RED_LED, seizure);
    digitalWrite(YELLOW_LED, fault);

    if (seizure && !previous)
      alarmTime = millis() - detectionTime;

    previous = seizure;
  }
}

// =========================================
// TASK 4: MONITORING
// PRIORITY 2
// =========================================

void MonitorTask(void *p) {

  uint32_t lastBeat = 0;

  while (true) {

    uint32_t now = millis();

    motionFault = now - lastSample > 250;

    uint16_t currentBPM = bpm;

    if (heartFault || currentBPM == 0) {

      digitalWrite(BLUE_LED, LOW);

    } else {

      uint32_t interval = 60000UL / currentBPM;

      if (now - lastBeat >= interval)
        lastBeat = now;

      digitalWrite(
        BLUE_LED, now - lastBeat < 100);
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// =========================================
// TASK 5: LOGGING
// PRIORITY 1
// =========================================

void LoggingTask(void *p) {

  while (true) {

    uartText("BPM=");
    uartNumber(bpm);

    uartText(" SAMPLE=");
    uartNumber(sampleInterval);

    uartText(" ALARM_MS=");
    uartNumber(alarmTime);

    uartText(" SEIZURE=");
    uartNumber(seizure);

    uartText(" MOTION_FAULT=");
    uartNumber(motionFault);

    uartText(" HEART_FAULT=");
    uartNumber(heartFault);

    uartText("\r\n");

    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

// =========================================
// BUZZER
// =========================================

extern "C" void vApplicationIdleHook(void) {

  static uint32_t lastToggle = 0;
  static bool state = false;

  if (seizure && !muted) {

    uint32_t now = micros();

    if (now - lastToggle >= 500) {

      lastToggle = now;
      state = !state;

      GPIOA->BSRR = state ?
        (1UL << 8) :
        (1UL << 24);
    }

  } else {

    state = false;

    GPIOA->BSRR = 1UL << 24;
  }
}

// =========================================
// SETUP
// =========================================

void setup() {

  uartInit();

  pinMode(GREEN_LED, OUTPUT);
  pinMode(RED_LED, OUTPUT);
  pinMode(YELLOW_LED, OUTPUT);
  pinMode(BLUE_LED, OUTPUT);
  pinMode(BUZZER, OUTPUT);

  pinMode(SEIZURE_BUTTON, INPUT_PULLUP);
  pinMode(MOTION_FAIL, INPUT_PULLUP);
  pinMode(HEART_FAIL, INPUT_PULLUP);
  pinMode(ACK_BUTTON, INPUT_PULLUP);

  adcInit();

  Wire.setSDA(PB9);
  Wire.setSCL(PB8);
  Wire.begin();

  Wire.setClock(400000);

  initMPU();

  oledInit(OLED1);
  oledInit(OLED2);

  oledLine(OLED1, 0, "STARTING");
  oledLine(OLED2, 0, "STARTING");

  sensorQueue = xQueueCreate(
    1, sizeof(MotionData));

  if (!sensorQueue) {

    uartText("QUEUE ERROR\r\n");

    digitalWrite(YELLOW_LED, HIGH);

    while (true) {}
  }

  lastSample = millis();

  bool ok = true;

  ok &= xTaskCreate(
    AlarmTask,
    "Alarm",
    128,
    NULL,
    4,
    &alarmHandle) == pdPASS;

  ok &= xTaskCreate(
    SensorTask,
    "Sensor",
    256,
    NULL,
    3,
    NULL) == pdPASS;

  ok &= xTaskCreate(
    DetectionTask,
    "Detect",
    128,
    NULL,
    3,
    NULL) == pdPASS;

  ok &= xTaskCreate(
    MonitorTask,
    "Monitor",
    128,
    NULL,
    2,
    NULL) == pdPASS;

  ok &= xTaskCreate(
    LoggingTask,
    "Log",
    128,
    NULL,
    1,
    NULL) == pdPASS;

  if (!ok) {

    uartText("TASK MEMORY ERROR\r\n");

    digitalWrite(YELLOW_LED, HIGH);

    while (true) {}
  }

  uartText("SYSTEM READY\r\n");

  vTaskStartScheduler();

  uartText("SCHEDULER ERROR\r\n");

  digitalWrite(YELLOW_LED, HIGH);

  while (true) {}
}

void loop() {}
