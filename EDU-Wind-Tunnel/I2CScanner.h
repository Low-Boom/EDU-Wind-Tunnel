/*
 * I2CScanner.h
 *
 * I2C scanner: scans Wire and remembers which devices were found on it.
 *
 * Copyright (c) 2025 Low-Boom
 * Licensed under MIT License
 */

#ifndef I2C_SCANNER_H
#define I2C_SCANNER_H

#include <Arduino.h>
#include <Wire.h>

/**
 * Scan the I2C bus and report found devices
 *
 * The ESP32-P4 firmware uses Wire only. The sketch starts Wire with the pins
 * from PlatformConfig.h before calling this function.
 *
 * Early abort keeps scans of empty buses short:
 * - 25 ms timeout per I2C transaction
 * - The scan stops after 10 consecutive timeouts (no pull-ups)
 *
 * For each address 1-126, performs beginTransmission() and checks
 * endTransmission() == 0 to detect device presence.
 *
 * Builds a registry of found devices and their bus location that can be
 * queried using getDeviceBus().
 *
 * Safe to call even if Wire.begin() already called with custom pins.
 *
 * @param out Where the results are printed (the sketch passes SerialOut)
 */
void scanI2CBus(Print &out);

/**
 * Find which I2C bus a device with the given address is on
 *
 * Searches the device registry built by scanI2CBus() to find
 * which bus the device was detected on.
 *
 * @param address I2C address to search for (e.g., 0x28, 0x77)
 * @param busName Pointer to store the bus name (normally "Wire")
 * @return Pointer to the TwoWire bus object, or nullptr if not found
 */
TwoWire* getDeviceBus(uint8_t address, const char** busName = nullptr);

/**
 * Probe one address directly on Wire. For devices the scan does not cover,
 * e.g. the LWLP5000 at the general-call address 0x00.
 *
 * @param address I2C address to probe
 * @param busName Pointer to store the bus name ("Wire")
 * @return Pointer to Wire if the address ACKs, or nullptr
 */
TwoWire* probeDeviceBus(uint8_t address, const char** busName = nullptr);

#endif // I2C_SCANNER_H
