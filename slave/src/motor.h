#pragma once

#include <Arduino.h>

// ============================================================
//  Modul DRIVE (roda) ---only--
//  Motor drive memakai 2 pin arah: MOTOR2_IN_A (cw) & MOTOR2_IN_B (ccw)
//  Perintah masuk lewat UART dari Teensy:
//      0xAA | float angle | float speed | uint8 checksum(XOR payload)
//  Field "angle" diabaikan di modul ini (steering ditangani terpisah).
// ============================================================

void driveInit();            // inisialisasi pin motor drive & UART
void driveLoop();            // baca command -> jalankan motor drive
void driveStop();            // paksa berhenti (pwm 0)
void driveReset();           // reset state internal (timeout, filter, ramp)

float driveTargetSpeed();    // speed command terakhir dari Teensy
float driveCurrentPwm();     // PWM yang sedang diberikan ke motor
float driveCurrentSpeed();   // kecepatan terukur (0 kalau encoder dipakai)
bool driveHasCommand();      // true kalau masih ada command yang valid
