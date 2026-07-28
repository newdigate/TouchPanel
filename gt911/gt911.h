/* gt911.h - Goodix GT911 capacitive touch controller (i.MX RT1176)
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * The GT911 is the touch controller on the RK055HDMIPI4MA0 panel, on LPI2C5
 * (Wire2) with its reset and interrupt lines on GPIO_AD_01 (core digital pin
 * D9) and GPIO_AD_00 (core digital pin D6).
 *
 * Fact source: NXP's driver for this exact part, mcuxsdk
 * components/touch/gt911/fsl_gt911.c, "Copyright 2019-2020,2024 NXP", 3-clause
 * BSD.  Addresses, register numbers, reset timings and the config checksum
 * rule are transcribed as facts with attribution; the code is ours.
 *
 * ---------------------------------------------------------------------------
 * THREE THINGS THAT WILL BITE A CALLER WHO SKIMS THIS
 * ---------------------------------------------------------------------------
 *
 * 1. THE I2C ADDRESS IS LATCHED FROM THE INT PIN when reset is released: low
 *    gives 0x5D, high gives 0x14.  INT is therefore an OUTPUT during reset and
 *    an INPUT for ever afterwards.  begin() owns both directions.  Do not
 *    pinMode() that pin yourself, and do not attachInterrupt() to it until
 *    begin() has returned -- see address().
 *
 * 2. THE CONFIGURATION SPACE IS NEVER WRITTEN.  NXP's driver rewrites all 186
 *    bytes whenever the stored contact count or interrupt trigger mode differ
 *    from what the caller asked for, and its own comment warns that a wrong
 *    write breaks the part.  This driver reads, verifies the checksum, and
 *    adapts: configuredPoints() reports what the part actually supports, and a
 *    caller that needs more than that gets a clear answer instead of a
 *    rewritten controller.
 *
 * 3. THE RESOLUTION IS WHATEVER THE PART SAYS IT IS.  It is not guaranteed to
 *    equal the panel's 720x1280.  Scale by resolutionX()/resolutionY(); never
 *    assert them.
 *
 * DIAGNOSTICS ARE NOT OPTIONAL.  begin() returning false always sets
 * lastError(), and lastDeviceId()/lastI2cStatus() say what was actually seen.
 * The RK055 panel bring-up recorded that hx8394Init() having only a bool
 * return was what made its ordering bug expensive; the same deficiency cost
 * the RPi bring-up two sessions.  Do not add a code path that fails silently.
 */
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "TouchPanel.h"
#if defined(__IMXRT1176__)

class GT911 {
public:
  enum class Error : uint8_t {
    None = 0,
    NoAck,           // the part never ACKed at the latched address
    BadId,           // it ACKed, but 0x8140 did not read "911\0"
    ConfigRead,      // the 186-byte config read did not complete
    ConfigChecksum,  // it completed, but the blob's checksum is wrong
    StatusRead,      // a poll of 0x814E failed
    PointRead,       // the contact array read failed
    StatusClear,     // the MANDATORY write of 0 to 0x814E failed
  };

  // `rstPin` and `intPin` are core digital pin numbers (D9 and D6 on this
  // board).  The wire is not begun here -- the caller owns Wire2's begin() and
  // setClock(), because it also owns the WM8962 codec on the same bus.
  GT911(TwoWire &wire, uint8_t rstPin, uint8_t intPin)
      : _wire(wire), _rst(rstPin), _int(intPin) {}

  // Reset the part, latch address mode 0 (0x5D), verify the product ID, and
  // read + verify the configuration blob.  False on any failure, with
  // lastError() set.  Takes ~80 ms: the reset timings are the part's, not ours.
  bool begin();

  // Poll for contacts.  Returns how many were written into `points` (0 if
  // there is no new data or none are touching), never more than `maxPoints`.
  // Points come back sorted by track id, so a caller comparing successive
  // polls sees a stable order.
  //
  // ALWAYS clears the status register afterwards -- that write is mandatory on
  // this part, and skipping it makes the same contact appear for ever.
  uint8_t read(TouchPoint *points, uint8_t maxPoints);

  uint16_t resolutionX() const { return _resX; }
  uint16_t resolutionY() const { return _resY; }
  uint8_t  configuredPoints() const { return _cfgPoints; }
  uint8_t  address() const { return _addr; }        // 0 until begin() succeeds

  Error    lastError() const { return _err; }
  uint32_t lastDeviceId() const { return _devId; }  // the raw 4 bytes at 0x8140
  // The last Wire status: an endTransmission() code, or a synthesised 2
  // (NACK) when a chunked read came up short -- with a repeated START,
  // endTransmission() can return 0 before the part has had the chance to NACK,
  // so the short read is the only place the NACK is visible.  See readRegs().
  uint8_t  lastI2cStatus() const { return _i2cStatus; }
  static const char *errorName(Error e);

private:
  // Both chunk to Wire's 32-byte buffer: the config blob is 186 bytes and five
  // contacts are 40, so a single requestFrom() would silently truncate.
  bool readRegs(uint16_t reg, uint8_t *buf, uint16_t len);
  bool writeReg(uint16_t reg, uint8_t value);

  TwoWire &_wire;
  uint8_t  _rst;
  uint8_t  _int;
  uint8_t  _addr = 0;
  uint8_t  _cfgPoints = 0;
  uint8_t  _i2cStatus = 0;
  uint16_t _resX = 0;
  uint16_t _resY = 0;
  uint32_t _devId = 0;
  Error    _err = Error::None;
};

#else
#error "gt911 targets the i.MX RT1176 (__IMXRT1176__)"
#endif
