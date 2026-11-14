#include <Arduino.h>
#include "config.h"
#include "motor.h"

// ============================================================
//  DRIVE ONLY  ---  src/motor.cpp
//
//  File ini HANYA mengendalikan roda (drive motor):
//    - baca command UART dari Teensy
//    - ubah speed -> PWM, atur arah motor (cw/ccw)
//    - watchdog stop kalau link putus
//
//  TIDAK ada di file ini: steering, homing/reed switch, encoder roda.
//
//  Protokol UART (dari Teensy, sama persis dengan versi sebelumnya):
//    0xAA | float angle | float speed | uint8 checksum(XOR dari payload)
// ============================================================

// ---------------- konfigurasi ----------------
#define DRIVE_CMD_TIMEOUT   500    // ms, auto-stop kalau tidak ada command
#define CMD_HEADER          0xAA
#define DRIVE_SPEED_LIMIT   255.0f // batas atas/bawah speed & PWM
#define DRIVE_RAMP_PER_MS   0.35f  // perubahan PWM maks per ms (biar halus)
#define DRIVE_PWM_MIN_MOVE  0.0f   // PWM minimum agar roda bergerak (isi >0 kalau perlu)

// UART ke Teensy: Serial1 core, di-remap ke PB7 (RX) / PB6 (TX)
#define TEENSY_SERIAL Serial1

// ---------------- paket command ----------------
struct __attribute__((packed)) DriveCmd
{
  float angle;  // diabaikan di modul drive
  float speed;  // target speed roda (-255..255 dari Teensy)
};

// ---------------- state internal ----------------
static uint8_t rxBuffer[sizeof(DriveCmd) + 1];
static uint8_t rxIndex = 0;
static bool waitingHeader = true;

static float targetSpeedCmd = 0.0f;  // speed mentah dari Teensy
static float currentPwmVal = 0.0f;   // PWM yang sedang aktif
static float measuredSpeed = 0.0f;   // kecepatan terukur (0 = open loop)
static unsigned long lastCmdTime = 0;    // waktu command valid terakhir
static bool commandReceived = false;     // sudah pernah dapat command?

// ============================================================
//  Helper: atur motor drive (2 pin arah, tanpa enable terpisah)
// ============================================================
static void setDriveMotor(float pwmVal)
{
  currentPwmVal = pwmVal;

  if (pwmVal > 0)
  {
    analogWrite(MOTOR2_IN_A, (int)constrain(pwmVal, 0.0f, DRIVE_SPEED_LIMIT));
    analogWrite(MOTOR2_IN_B, 0);
  }
  else if (pwmVal < 0)
  {
    analogWrite(MOTOR2_IN_A, 0);
    analogWrite(MOTOR2_IN_B, (int)constrain(-pwmVal, 0.0f, DRIVE_SPEED_LIMIT));
  }
  else
  {
    analogWrite(MOTOR2_IN_A, 0);
    analogWrite(MOTOR2_IN_B, 0);
  }
}

// ============================================================
//  Baca paket command dari Teensy (header + payload + checksum)
// ============================================================
static void readSerialCommand()
{
  while (TEENSY_SERIAL.available())
  {
    uint8_t b = TEENSY_SERIAL.read();

    if (waitingHeader)
    {
      if (b == CMD_HEADER)
      {
        waitingHeader = false;
        rxIndex = 0;
      }
      continue;
    }

    rxBuffer[rxIndex++] = b;

    if (rxIndex == sizeof(DriveCmd) + 1)
    {
      uint8_t checksum = 0;
      for (size_t i = 0; i < sizeof(DriveCmd); i++) checksum ^= rxBuffer[i];

      if (checksum == rxBuffer[sizeof(DriveCmd)])
      {
        DriveCmd cmd;
        memcpy(&cmd, rxBuffer, sizeof(DriveCmd));
        targetSpeedCmd = constrain(cmd.speed, -DRIVE_SPEED_LIMIT, DRIVE_SPEED_LIMIT);
        lastCmdTime = millis();
        commandReceived = true;
      }
      // checksum salah -> paket dibuang, tunggu header berikutnya

      waitingHeader = true;
      rxIndex = 0;
    }
  }
}

// ============================================================
//  Public API
// ============================================================

void driveInit()
{
  // setRx/setTx harus dipanggil SEBELUM begin()
  TEENSY_SERIAL.setRx(PB7);
  TEENSY_SERIAL.setTx(PB6);
  TEENSY_SERIAL.begin(115200);

  pinMode(MOTOR2_IN_A, OUTPUT);
  pinMode(MOTOR2_IN_B, OUTPUT);

  analogWrite(MOTOR2_IN_A, 0);
  analogWrite(MOTOR2_IN_B, 0);

  driveReset();
}

void driveReset()
{
  targetSpeedCmd = 0.0f;
  measuredSpeed = 0.0f;
  commandReceived = false;
  lastCmdTime = 0;
  rxIndex = 0;
  waitingHeader = true;
  setDriveMotor(0.0f);
}

void driveStop()
{
  targetSpeedCmd = 0.0f;
  setDriveMotor(0.0f);
}

void driveLoop()
{
  readSerialCommand();

  // ---- watchdog: link putus / belum pernah dapat command -> stop total
  if (!commandReceived || (millis() - lastCmdTime) > DRIVE_CMD_TIMEOUT)
  {
    driveStop();
    return;
  }

  // ---- target PWM dari speed (open loop) ----
  float targetPwm = targetSpeedCmd;

  // ---- ramp: batasi lonjakan PWM supaya roda tidak "snap" ----
  float maxStep = DRIVE_RAMP_PER_MS * 10.0f;  // ~10 ms worth of step
  float diff = targetPwm - currentPwmVal;
  if (diff > maxStep) diff = maxStep;
  else if (diff < -maxStep) diff = -maxStep;

  float nextPwm = currentPwmVal + diff;

  // deadband motor: butuh minimal sedikit daya untuk bergerak
  if (fabsf(nextPwm) > 0.0f && fabsf(nextPwm) < DRIVE_PWM_MIN_MOVE)
  {
    nextPwm = 0.0f;
  }

  setDriveMotor(nextPwm);

  // ---- debug ----
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 100)
  {
    lastPrint = millis();
    Serial.print("DRIVE cmd: ");
    Serial.print(targetSpeedCmd, 1);
    Serial.print(" | PWM: ");
    Serial.print(currentPwmVal, 1);
    Serial.print(" | vel: ");
    Serial.println(measuredSpeed, 2);
  }
}

float driveTargetSpeed()
{
  return targetSpeedCmd;
}

float driveCurrentPwm()
{
  return currentPwmVal;
}

float driveCurrentSpeed()
{
  return measuredSpeed;
}

bool driveHasCommand()
{
  return commandReceived && (millis() - lastCmdTime) <= DRIVE_CMD_TIMEOUT;
}
