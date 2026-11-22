// as5600.h - driver AS5600 (HW-993) untuk homing steering.
// Hanya aktif kalau HAS_AS5600 1 di config/config.h.
//
// Sensor ini absolut: sudut poros langsung terbaca saat boot, tanpa
// menggerakkan roda. Dipakai untuk menginisialisasi counter kuadratur
// pos[0] di slave/src/main.cpp. PID steering tetap kuadratur.
#pragma once
#include <Arduino.h>
#include "config.h"

#if HAS_AS5600
#include <Wire.h>

#define AS5600_ADDR    0x36
#define AS5600_REG_RAW 0x0C   // RAW ANGLE, 2 byte, 12-bit di 4 bit atas

// I2C kedua: pin dari config.h (TBD). Konstruktor TwoWire(sda, scl).
TwoWire as5600Wire(AS5600_SDA, AS5600_SCL);

inline void as5600Begin()
{
  as5600Wire.begin();
  as5600Wire.setClock(400000);
}

// Mengembalikan hitungan mentah 0..4095, atau -1 kalau I2C gagal.
inline int as5600RawCount()
{
  as5600Wire.beginTransmission(AS5600_ADDR);
  as5600Wire.write(AS5600_REG_RAW);
  if (as5600Wire.endTransmission(false) != 0) return -1;
  if (as5600Wire.requestFrom((uint8_t)AS5600_ADDR, (uint8_t)2) != 2) return -1;
  uint8_t hi = as5600Wire.read();
  uint8_t lo = as5600Wire.read();
  return ((hi & 0x0F) << 8) | lo;
}

// Hitungan mentah -> sudut poros kuadratur, derajat, -180..180.
// STEER_ZERO_DEG = sudut sensor saat roda lurus (hasil kalibrasi).
// AS5600_SIGN dan AS5600_TO_QUAD dijelaskan di config.h.
inline float as5600SteerDeg(int raw)
{
  float deg = raw * 360.0f / 4096.0f - STEER_ZERO_DEG;
  deg = fmodf(deg, 360.0f);
  if (deg > 180.0f) deg -= 360.0f;
  if (deg < -180.0f) deg += 360.0f;
  return deg * AS5600_SIGN * AS5600_TO_QUAD;
}

#endif  // HAS_AS5600
