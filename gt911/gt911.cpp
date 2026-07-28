/* gt911.cpp - Goodix GT911 capacitive touch controller (i.MX RT1176)
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * See gt911.h for the fact source and the three things that bite.
 */
#include "gt911.h"
#if defined(__IMXRT1176__)

// --- Register map ----------------------------------------------------------
// Transcribed from mcuxsdk components/touch/gt911/fsl_gt911.c (BSD-3-Clause,
// NXP).  Sub-addresses are 16-bit and BIG-endian on the wire.
static constexpr uint8_t  ADDR_MODE0    = 0x5D;   // INT low  at reset release
static constexpr uint16_t REG_CONFIG    = 0x8047; // config base = config version
static constexpr uint16_t REG_ID        = 0x8140; // 4 bytes, "911\0"
static constexpr uint16_t REG_STATUS    = 0x814E; // bit7 ready, bits3:0 count
static constexpr uint16_t REG_POINT0    = 0x814F;

static constexpr uint16_t CONFIG_SIZE   = 186;    // 0x8047..0x8100 inclusive
static constexpr uint8_t  POINT_STRIDE  = 8;      // id,xL,xH,yL,yH,szL,szH,rsvd
static constexpr uint8_t  MAX_POINTS    = 10;
static constexpr uint32_t DEVICE_ID     = 0x00313139u;   // '9','1','1',0

static constexpr uint8_t  STATUS_READY  = 0x80;
static constexpr uint8_t  STATUS_COUNT  = 0x0F;

// Offsets INTO the 186-byte blob (all relative to REG_CONFIG).
static constexpr uint16_t CFG_OFF_XL    = 0x8048 - REG_CONFIG;
static constexpr uint16_t CFG_OFF_XH    = 0x8049 - REG_CONFIG;
static constexpr uint16_t CFG_OFF_YL    = 0x804A - REG_CONFIG;
static constexpr uint16_t CFG_OFF_YH    = 0x804B - REG_CONFIG;
static constexpr uint16_t CFG_OFF_NPTS  = 0x804C - REG_CONFIG;

// Wire's BUFFER_LENGTH.  Not #included from Wire.h on purpose: this is the
// chunk size we are willing to ask for, and it must stay <= whatever Wire can
// actually buffer.
static constexpr uint8_t  I2C_CHUNK     = 32;

// Wire's own endTransmission() code for "address NACKed".  Synthesised in
// readRegs() for a short read -- see the comment there.
static constexpr uint8_t  I2C_NACK      = 2;

const char *GT911::errorName(Error e) {
  switch (e) {
    case Error::None:           return "NONE";
    case Error::NoAck:          return "NOACK";
    case Error::BadId:          return "BADID";
    case Error::ConfigRead:     return "CFGREAD";
    case Error::ConfigChecksum: return "CFGSUM";
    case Error::StatusRead:     return "STATREAD";
    case Error::PointRead:      return "PTREAD";
    case Error::StatusClear:    return "STATCLR";
  }
  return "?";
}

// A 16-bit-subaddress read, chunked to I2C_CHUNK.  Each chunk restates the
// sub-address rather than relying on the part's auto-increment across
// transactions -- the part does auto-increment, but restating costs two bytes
// and removes a way for a dropped chunk to corrupt everything after it.
bool GT911::readRegs(uint16_t reg, uint8_t *buf, uint16_t len) {
  while (len) {
    const uint8_t chunk = (len > I2C_CHUNK) ? I2C_CHUNK : (uint8_t)len;

    _wire.beginTransmission(_addr);
    _wire.write((uint8_t)(reg >> 8));
    _wire.write((uint8_t)(reg & 0xFF));
    // sendStop = 0: a repeated START, so no other master can take the bus
    // between the sub-address and the data.
    _i2cStatus = _wire.endTransmission((uint8_t)0);
    if (_i2cStatus != 0) return false;

    // A short read is how an address NACK actually reaches us with this idiom.
    // endTransmission(sendStop = 0) returns as soon as its transmit FIFO
    // drains -- WireIMXRT.cpp's "are we done yet?" test short-circuits on
    // !sendStop -- so it can, and here does, return 0 before the part has had
    // the chance to NACK.  Record the NACK rather than leaving lastI2cStatus()
    // reporting the previous success: a diagnostic reading "I2C=0" next to
    // TOUCH_ERR=NOACK is worse than no diagnostic at all.
    if (_wire.requestFrom(_addr, chunk) != chunk) {
      _i2cStatus = I2C_NACK;
      return false;
    }
    for (uint8_t i = 0; i < chunk; i++) buf[i] = (uint8_t)_wire.read();

    buf += chunk;
    reg = (uint16_t)(reg + chunk);
    len = (uint16_t)(len - chunk);
  }
  return true;
}

bool GT911::writeReg(uint16_t reg, uint8_t value) {
  _wire.beginTransmission(_addr);
  _wire.write((uint8_t)(reg >> 8));
  _wire.write((uint8_t)(reg & 0xFF));
  _wire.write(value);
  _i2cStatus = _wire.endTransmission();
  return _i2cStatus == 0;
}

bool GT911::begin() {
  _err = Error::None;
  _addr = 0;
  _devId = 0;

  // --- The reset sequence, and the address latch ---------------------------
  // The part samples INT when reset is RELEASED and takes 0x5D if it is low.
  // The delays are the vendor's; the two that look redundant for mode 0 (INT
  // is already low at steps 3 and 5) are kept because they are part of the
  // timing the part is specified against, not decoration.
  pinMode(_int, OUTPUT);  digitalWrite(_int, LOW);
  pinMode(_rst, OUTPUT);  digitalWrite(_rst, LOW);
  delay(20);              // >= 10 ms with reset asserted
  delay(1);               // >= 100 us
  digitalWrite(_rst, HIGH);   // <-- the level on INT is latched HERE
  delay(5);
  digitalWrite(_int, LOW);
  delay(50);
  pinMode(_int, INPUT);       // INT is the part's output from now on

  _addr = ADDR_MODE0;

  uint8_t id[4];
  if (!readRegs(REG_ID, id, 4)) { _err = Error::NoAck; return false; }
  _devId = (uint32_t)id[0] | ((uint32_t)id[1] << 8) |
           ((uint32_t)id[2] << 16) | ((uint32_t)id[3] << 24);
  if (_devId != DEVICE_ID) { _err = Error::BadId; return false; }

  return true;
}

uint8_t GT911::read(TouchPoint *points, uint8_t maxPoints) {
  (void)points; (void)maxPoints;
  return 0;   // Task 5
}

#endif
