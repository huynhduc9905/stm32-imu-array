#include <Arduino.h>
#include "ICM42670P.h"

#define PIN_CS1 PB12
#define PIN_CS2 PB11
#define PIN_CS3 PB10
#define PIN_CS4 PB15
#define PIN_CS5 PB13
#define PIN_CS6 PB14
#define PIN_CS7 PC8
#define PIN_CS8 PC9
#define PIN_CS9 PC7

ICM42670 IMU1(SPI, PIN_CS1);
ICM42670 IMU2(SPI, PIN_CS2);
ICM42670 IMU3(SPI, PIN_CS3);
ICM42670 IMU4(SPI, PIN_CS4);
ICM42670 IMU5(SPI, PIN_CS5);
ICM42670 IMU6(SPI, PIN_CS6);
ICM42670 IMU7(SPI, PIN_CS7);
ICM42670 IMU8(SPI, PIN_CS8);
ICM42670 IMU9(SPI, PIN_CS9);

static ICM42670* imus[9] = { &IMU1,&IMU2,&IMU3,&IMU4,&IMU5,&IMU6,&IMU7,&IMU8,&IMU9 };
static const uint8_t cs_pins[9] = { PIN_CS1,PIN_CS2,PIN_CS3,PIN_CS4,PIN_CS5,PIN_CS6,PIN_CS7,PIN_CS8,PIN_CS9 };

static int active_dev = 0;

static void cs_all_high_init() {
  for (int i = 0; i < 9; i++) {
    pinMode(cs_pins[i], OUTPUT);
    digitalWrite(cs_pins[i], HIGH);
  }
}

static void serial_help() {
  Serial.println();
  Serial.println("=== IMU selector ===");
  Serial.println("Type 0..8 then Enter to select device");
  Serial.println("Output: dev,ax,ay,az,gx,gy,gz,temp");
  Serial.println("====================");
  Serial.println();
}

static void handle_serial_input() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c >= '0' && c <= '8') {
      active_dev = c - '0';
      Serial.print(">> active_dev = ");
      Serial.println(active_dev);
    } else if (c == 'h' || c == 'H') {
      serial_help();
    } else {
      // ignore \r \n space, etc.
    }
  }
}

static bool init_all_imus() {
  int ok = 0;

  for (int i = 0; i < 9; i++) {
    delay(10);

    int st = imus[i]->begin();
    Serial.print("IMU"); Serial.print(i);
    Serial.print(" begin="); Serial.println(st);

    if (st == 0) {
      // chọn ODR tùy bạn, 100/200/400
      imus[i]->startAccel(800, 16);
      imus[i]->startGyro(800, 2000);
      ok++;
    } else {
      Serial.print("!! IMU"); Serial.print(i);
      Serial.println(" init FAILED");
    }
  }

  Serial.print("Init OK = "); Serial.print(ok); Serial.println("/9");
  return (ok > 0);
}
#pragma pack(push, 1)
typedef struct {
  uint16_t sof;        // 0x5AA5
  uint16_t frame_id;
  uint32_t read9_us;   // time to read 9 IMU (debug)
  int16_t  raw[9][6];  // ax ay az gx gy gz
  uint16_t crc;        // optional, set 0
} imu9_bin_frame_t;
#pragma pack(pop)

static const uint32_t FS_HZ = 450;
static const uint32_t PERIOD_US = 1000000UL / FS_HZ; // 2500us

static inline void pulse_pa7(void) {
  digitalWrite(PA7, HIGH);
  delayMicroseconds(2);
  digitalWrite(PA7, LOW);
}

void setup() {
  Serial.begin(921600);
  delay(300);

  pinMode(PC4, OUTPUT);
  digitalWrite(PC4, 1);

  // PA7 sync pulse
  pinMode(PA7, OUTPUT);
  digitalWrite(PA7, LOW);

  cs_all_high_init();
  serial_help();

  if (!init_all_imus()) {
    Serial.println("No IMU initialized. Check wiring/CS/SPI mode.");
    while (1) delay(1000);
  }

  Serial.println("Binary IMU9 @ 400Hz");
}


void loop() {
  handle_serial_input();

  static uint16_t frame_id = 0;
  static uint32_t next_due = 0;

  uint32_t now = micros();
  if (next_due == 0) {
    next_due = now + PERIOD_US;
  }

  // Nếu còn xa deadline → thoát sớm
  int32_t remain = (int32_t)(next_due - now);
  if (remain > 200) {
    return;
  }

  // Bám đúng mốc (busy-wait rất ngắn, <200us)
  while ((int32_t)(micros() - next_due) < 0) {}

  // Nếu bị trễ quá 1 chu kỳ → relock
  now = micros();
  if ((int32_t)(now - next_due) > (int32_t)PERIOD_US) {
    next_due = now + PERIOD_US;
  } else {
    next_due += PERIOD_US;
  }

  // ===== Tick chính xác =====
  pulse_pa7();   // marker / fsync / scope trigger

  imu9_bin_frame_t fr;
  fr.sof = 0x5AA5;
  fr.frame_id = frame_id++;
  fr.crc = 0;

  uint32_t t0 = micros();

  inv_imu_sensor_event_t e;
  for (int i = 0; i < 9; i++) {
    int rc = imus[i]->getDataFromRegisters(e);
    if (rc != 0) {
      for (int k = 0; k < 6; k++) fr.raw[i][k] = 0;
      continue;
    }
    fr.raw[i][0] = (int16_t)e.accel[0];
    fr.raw[i][1] = (int16_t)e.accel[1];
    fr.raw[i][2] = (int16_t)e.accel[2];
    fr.raw[i][3] = (int16_t)e.gyro[0];
    fr.raw[i][4] = (int16_t)e.gyro[1];
    fr.raw[i][5] = (int16_t)e.gyro[2];
  }

  fr.read9_us = micros() - t0;

  Serial.write((uint8_t*)&fr, sizeof(fr));
}
