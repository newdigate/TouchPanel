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

// The largest read we are willing to ask Wire for in one go.
static constexpr uint8_t  I2C_CHUNK     = 32;

// BUFFER_LENGTH is 32 on this part (WireIMXRT1176.h) -- NOT the 136 in
// WireIMXRT.h, which is guarded to __IMXRT1052__/__IMXRT1062__ and is never
// compiled here.  I2C_CHUNK therefore sits exactly AT the limit with no
// headroom, which is why this is a static_assert and not a comment:
// requestFrom() silently CLAMPS a longer request and returns short, and
// readRegs() would then report that as a synthesised NACK -- a buffer-size bug
// wearing the costume of a dead part.
static_assert(I2C_CHUNK <= BUFFER_LENGTH,
              "I2C_CHUNK exceeds Wire's buffer; requestFrom() would clamp and "
              "the short read would be misreported as a NACK");

// Wire's endTransmission() code for "address NACKed".  Synthesised in
// readRegs() for a short read -- see the comment there.
static constexpr uint8_t  I2C_NACK      = 2;

const char *GT911::errorName(Error e) {
  switch (e) {
    case Error::None:           return "NONE";
    case Error::NoAck:          return "NOACK";
    case Error::BusError:       return "BUSERR";
    case Error::BadId:          return "BADID";
    case Error::ConfigRead:     return "CFGREAD";
    case Error::ConfigChecksum: return "CFGSUM";
    case Error::StatusRead:     return "STATREAD";
    case Error::PointRead:      return "PTREAD";
    case Error::StatusClear:    return "STATCLR";
  }
  return "?";
}

// Which transport error matches the status Wire reported?
//
// lpi2c1176_wait_flag() (Wire/lpi2c1176.c) produces exactly four non-zero
// codes: 2 = address NACK, 3 = data NACK, 4 = arbitration loss / FIFO error,
// 5 = timeout.  Only the first means "nothing is at that address"; collapsing
// the other three into NOACK sends a bring-up hunting for a missing part when
// the real fault is a wedged bus.
GT911::Error GT911::statusError() const {
  return (_i2cStatus == I2C_NACK) ? Error::NoAck : Error::BusError;
}

// Did the transport demonstrably carry a transaction?  An ALLOWLIST: a case
// returns true only where reaching that error PROVES bytes moved on the bus.
// A newly added enumerator therefore defaults to "the bus is not known to be
// good", which is the safe direction -- the opposite of a denylist, which
// silently absolves every error added after it was written.
//
// There is deliberately no `default:` label, so -Wswitch turns adding an
// enumerator without classifying it into a BUILD failure rather than a wrong
// answer at runtime.
bool GT911::busOk() const {
  switch (_err) {
    case Error::None:            // the whole of begin() succeeded
    case Error::BadId:           // something ACKed and returned four bytes
    case Error::ConfigChecksum:  // 186 bytes arrived; only the content is wrong
      return true;
    case Error::NoAck:
    case Error::BusError:
    case Error::ConfigRead:
    case Error::StatusRead:
    case Error::PointRead:
    case Error::StatusClear:
      return false;
  }
  return false;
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
    // lpi2c1176_master_write() judges ACK/NACK only inside its STOP/completion
    // block, and skips that block entirely when send_stop == 0 -- so the
    // endTransmission() above returns 0 without ever sampling NDF and CANNOT
    // report a NACK, whatever the part did.  Record it here rather than leaving
    // lastI2cStatus() reporting the previous success: a diagnostic reading
    // "I2C=0" beside TOUCH_ERR=NOACK is worse than no diagnostic at all.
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

bool GT911::writeReg(uint16_t reg, uint8_t value, Error onFail) {
  _wire.beginTransmission(_addr);
  _wire.write((uint8_t)(reg >> 8));
  _wire.write((uint8_t)(reg & 0xFF));
  _wire.write(value);
  _i2cStatus = _wire.endTransmission();
  if (_i2cStatus != 0) {
    // Recorded HERE rather than left to the caller: read() reports a count and
    // has no other channel, so a caller that forgot would fail silently.
    _err = onFail;
    return false;
  }
  return true;
}

bool GT911::begin() {
  // Everything derived from a previous part goes, not just the error: a
  // successful begin() followed by a failing one must not leave the old part's
  // resolution and contact count standing beside an error saying it is gone.
  _err = Error::None;
  _addr = 0;
  _devId = 0;
  _i2cStatus = 0;
  _resX = 0;
  _resY = 0;
  _cfgPoints = 0;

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

  // _addr is cleared again on both failure paths below.  address() promises
  // the address the part ANSWERED at, never one the driver merely intended to
  // use -- a live-looking address after a failed bring-up sends the reader
  // looking in exactly the wrong place.
  uint8_t id[4];
  if (!readRegs(REG_ID, id, 4)) { _err = statusError(); _addr = 0; return false; }
  _devId = (uint32_t)id[0] | ((uint32_t)id[1] << 8) |
           ((uint32_t)id[2] << 16) | ((uint32_t)id[3] << 24);
  if (_devId != DEVICE_ID) { _err = Error::BadId; _addr = 0; return false; }

  return true;
}

uint8_t GT911::read(TouchPoint *points, uint8_t maxPoints) {
  (void)points; (void)maxPoints;
  return 0;   // Task 5
}

#endif
