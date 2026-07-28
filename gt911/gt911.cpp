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
// Transcribed from mcuxsdk components/touch/gt911/fsl_gt911.{c,h} (BSD-3-Clause,
// NXP).  On this machine that is:
//
//     ~/Development/mcuxsdk-ws/mcuxsdk/components/touch/gt911/fsl_gt911.c
//     ~/Development/mcuxsdk-ws/mcuxsdk/components/touch/gt911/fsl_gt911.h
//
// The path is recorded because a review already burned time concluding the
// source "is not present anywhere under /".  Sub-addresses are 16-bit and
// BIG-endian on the wire.
//
// Facts re-verified against those files:
//   GT911_CONFIG_ADDR 0x8047, GT911_CONFIG_SIZE 186;
//   GT911_GetFirmwareCheckSum() = (~sum + 1) over the first CONFIG_SIZE-2 bytes;
//   GT911_VerifyFirmware() = "config version byte != 0 AND that checksum equals
//   byte CONFIG_SIZE-2";
//   byte CONFIG_SIZE-1 is written 1 to "Mark the firmware as valid";
//   the contact-count field is masked & 0x0F;
//   GT911_MAX_TOUCHES (10U) -- see MAX_POINTS below.
static constexpr uint8_t  ADDR_MODE0    = 0x5D;   // INT low  at reset release
static constexpr uint16_t REG_CONFIG    = 0x8047; // config base = config version
static constexpr uint16_t REG_ID        = 0x8140; // 4 bytes, "911\0"
static constexpr uint16_t REG_STATUS    = 0x814E; // bit7 ready, bits3:0 count
static constexpr uint16_t REG_POINT0    = 0x814F;

static constexpr uint16_t CONFIG_SIZE   = 186;    // 0x8047..0x8100 inclusive
static constexpr uint8_t  POINT_STRIDE  = 8;      // id,xL,xH,yL,yH,szL,szH,rsvd

// 10, NOT 5, and this has been queried once already: the GT911 is marketed as a
// 5-point part, but NXP's own header defines GT911_MAX_TOUCHES (10U) and sizes
// gt911_handle_t::pointReg[] by it, so ten point slots is what the register
// file is specified to hold.  How many of them are LIVE is a separate question,
// answered per part by the config blob's contact-count byte -- which is exactly
// why configuredPoints() is validated against this constant below rather than
// assumed equal to it.  Do not "fix" this to 5.
static constexpr uint8_t  MAX_POINTS    = 10;

// read()'s insertion sort walks its inner index DOWN THROUGH -1 as the
// terminating condition, so that index is signed.  int8_t is ample at ten
// contacts and silently wrong above 127 -- a failure that would look like
// corrupted touch data, not like an overflow.  Pinned rather than commented,
// because this tree pins that class of assumption with static_assert elsewhere
// (see I2C_CHUNK vs BUFFER_LENGTH below).
static_assert(MAX_POINTS <= 127,
              "read()'s insertion-sort index is int8_t; widen it before raising "
              "MAX_POINTS above 127");
static constexpr uint32_t DEVICE_ID     = 0x00313139u;   // '9','1','1',0

static constexpr uint8_t  STATUS_READY  = 0x80;
static constexpr uint8_t  STATUS_COUNT  = 0x0F;

// Offsets INTO the 186-byte blob (all relative to REG_CONFIG).
static constexpr uint16_t CFG_OFF_XL    = 0x8048 - REG_CONFIG;
static constexpr uint16_t CFG_OFF_XH    = 0x8049 - REG_CONFIG;
static constexpr uint16_t CFG_OFF_YL    = 0x804A - REG_CONFIG;
static constexpr uint16_t CFG_OFF_YH    = 0x804B - REG_CONFIG;
static constexpr uint16_t CFG_OFF_NPTS  = 0x804C - REG_CONFIG;
// "Module switch 1" -- bits 1:0 select the INT trigger mode (0 rising edge,
// 1 falling edge, 2 low level, 3 high level).  READ AND REPORTED, never acted
// on and never written: this driver's read path is polled, and bite 2 in the
// header forbids writing the configuration space at all.  It is exposed
// because a caller that DOES attach an interrupt to the INT pin needs to know
// what the part was programmed to do with that pin, and a wrong assumption
// there is silent -- the line simply never behaves as expected.
static constexpr uint16_t CFG_OFF_SW1   = 0x804D - REG_CONFIG;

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

// This tree builds -Os -g -Wall with no -Werror ANYWHERE, so both of the
// diagnostics below would otherwise be warnings scrolling past a green build
// and a green gate.  These pragmas -- not a build flag -- are what make the two
// rules real, and they travel with the library instead of depending on each
// consumer's flags.  Verified for both: with the pragma the compiler exits 1;
// without it, exit 0.
//
//   -Wswitch          adding an Error enumerator without classifying it in
//                     errorName() and busOk() is a BUILD failure.
//   -Wunused-result   calling readRegs()/writeReg() -- both [[nodiscard]] --
//                     as a bare statement is a BUILD failure.  They report
//                     failure only through the return value, so a dropped
//                     result is a fault recorded and then ignored.  See the
//                     header for why read()'s status clear is where that slip
//                     would actually have happened.
//
// THE REGION RUNS TO THE END OF THE FILE, and that placement is load-bearing
// rather than tidy: it used to be popped just below busOk(), which left every
// switch and every transfer call in begin() and read() -- i.e. all of them --
// outside the region and back to mere warnings.  Do not move the pop up.
#pragma GCC diagnostic push
#pragma GCC diagnostic error "-Wswitch"
#pragma GCC diagnostic error "-Wunused-result"

const char *GT911::errorName(Error e) {
  switch (e) {
    case Error::None:           return "NONE";
    case Error::NoAck:          return "NOACK";
    case Error::BusError:       return "BUSERR";
    case Error::BadId:          return "BADID";
    case Error::ConfigRead:     return "CFGREAD";
    case Error::ConfigVersion:  return "CFGVER";
    case Error::ConfigChecksum: return "CFGSUM";
    case Error::ConfigRes:      return "CFGRES";
    case Error::ConfigPoints:   return "CFGPTS";
    case Error::StatusRead:     return "STATREAD";
    case Error::PointRead:      return "PTREAD";
    case Error::StatusClear:    return "STATCLR";
  }
  return "?";
}

// Inside the -Wswitch region for the same reason errorName() is: adding a Poll
// state without giving it a transcript token is a build failure, not a run that
// silently prints "?".
const char *GT911::pollName(Poll p) {
  switch (p) {
    case Poll::Idle:     return "IDLE";
    case Poll::Contacts: return "CONTACTS";
    case Poll::Released: return "RELEASED";
    case Poll::Failed:   return "FAILED";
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
//
// A ZERO status means the transfer completed and there is no transport fault to
// name.  No call site can reach that today -- fail() runs only after a non-zero
// status or a synthesised NACK -- but this is a general-purpose helper now, and
// answering BusError there would print a fault code beside "I2C=0", which is
// the very contradiction the synthesised-NACK fix removed.
GT911::Error GT911::statusError() const {
  if (_i2cStatus == 0) return Error::None;
  return (_i2cStatus == I2C_NACK) ? Error::NoAck : Error::BusError;
}

// Is the transport in the clear?  An ALLOWLIST, and the rule is narrower than
// "did bytes move": reaching ConfigRead also proves bytes moved -- the ID read
// succeeded moments earlier in the same begin() -- yet it must answer false.
//
// THE RULE, and the one to apply when classifying a new enumerator: true when
// the failure being reported is NOT ITSELF a transfer that failed to complete,
// so the bus did its job and the fault lies in what came back.  False for every
// error whose immediate cause is a transfer that did not complete.
//
// Defaulting to false is the safe direction -- the opposite of a denylist,
// which silently absolves every error added after it was written.
//
// There is deliberately no `default:` label, so the -Wswitch pragma above turns
// adding an enumerator without classifying it into a build failure rather than
// a wrong answer at runtime.
bool GT911::busOk() const {
  // Nothing has been attempted, so nothing about the bus is known -- which is
  // not the same as "fine".  Without this, a caller that forgot begin() would
  // be told the bus was healthy on the strength of _err's initial None.
  if (!_begun) return false;
  switch (_err) {
    case Error::None:            // the whole of begin() succeeded
    case Error::BadId:           // something ACKed and returned four bytes
    // All four config-content faults: 186 bytes arrived intact, so the bus did
    // its job and the fault is in what the part had stored.
    case Error::ConfigVersion:
    case Error::ConfigChecksum:
    case Error::ConfigRes:
    case Error::ConfigPoints:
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

// The single place a transfer failure is recorded.  Both helpers funnel through
// it, so "the helper records the reason" holds without exception and a caller
// cannot invent a failure path that leaves lastError() stale.
bool GT911::fail(Error onFail) {
  Error e = (onFail == Error::None) ? statusError() : onFail;
  // statusError() answers None only when the status says the transfer
  // completed, which is not a state fail() is reachable from.  Belt and braces:
  // returning false with lastError() == None would be precisely the silent
  // failure this contract exists to prevent, so never leave it there.
  if (e == Error::None) e = Error::BusError;
  _err = e;
  return false;
}

// A 16-bit-subaddress read, chunked to I2C_CHUNK.  Each chunk restates the
// sub-address rather than relying on the part's auto-increment across
// transactions -- the part does auto-increment, but restating costs two bytes
// and removes a way for a dropped chunk to corrupt everything after it.
bool GT911::readRegs(uint16_t reg, uint8_t *buf, uint16_t len, Error onFail) {
  while (len) {
    const uint8_t chunk = (len > I2C_CHUNK) ? I2C_CHUNK : (uint8_t)len;

    _wire.beginTransmission(_addr);
    _wire.write((uint8_t)(reg >> 8));
    _wire.write((uint8_t)(reg & 0xFF));
    // sendStop = 0: a repeated START, so no other master can take the bus
    // between the sub-address and the data.
    _i2cStatus = _wire.endTransmission((uint8_t)0);
    if (_i2cStatus != 0) return fail(onFail);

    // A short read is how an address NACK actually reaches us with this idiom.
    // lpi2c1176_master_write() judges ACK/NACK only inside its STOP/completion
    // block, and skips that block entirely when send_stop == 0 -- so the
    // endTransmission() above returns 0 without ever sampling NDF and CANNOT
    // report a NACK, whatever the part did.  Record it here rather than leaving
    // lastI2cStatus() reporting the previous success: a diagnostic reading
    // "I2C=0" beside TOUCH_ERR=NOACK is worse than no diagnostic at all.
    if (_wire.requestFrom(_addr, chunk) != chunk) {
      _i2cStatus = I2C_NACK;
      return fail(onFail);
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
  if (_i2cStatus != 0) return fail(onFail);
  return true;
}

bool GT911::begin() {
  _begun = true;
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
  _cfgSwitch1 = 0;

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
  //
  // Error::None because this probe has no operation-level reason of its own:
  // its entire question is whether anything answered, so the transport's
  // verdict IS the answer.  Every other caller passes a real reason -- see
  // "THE IDIOM FOR TASKS 4 AND 5" in the header.
  uint8_t id[4];
  if (!readRegs(REG_ID, id, 4, Error::None)) { _addr = 0; return false; }
  _devId = (uint32_t)id[0] | ((uint32_t)id[1] << 8) |
           ((uint32_t)id[2] << 16) | ((uint32_t)id[3] << 24);
  // A direct _err assignment, and the only correct kind: no transfer failed
  // here, so there is nothing for fail() to name -- the bytes arrived and were
  // simply wrong.  See "THE IDIOM" in the header before copying this.
  if (_devId != DEVICE_ID) { _err = Error::BadId; _addr = 0; return false; }

  // --- The configuration blob: read, verify, adapt.  NEVER written. --------
  // NXP's driver rewrites all 186 bytes when the stored contact count or
  // interrupt trigger mode differ from what the caller asked for, and its own
  // comment warns a wrong write breaks the part.  We do not: the stored count
  // only CAPS how many contacts the part reports, so adapting costs nothing,
  // while a bad write on a panel we cannot replace costs everything.
  //
  // This is also the first read in the driver longer than one chunk -- 186
  // bytes is five full 32-byte chunks plus 26 -- and the checksum below is the
  // only thing that can catch a chunk that was dropped, short-read, or fetched
  // from the wrong sub-address.  Two limits, both real:
  //
  //   - It cannot catch two chunks TRANSPOSED, and nothing built on this
  //     checksum can: a sum is order-independent, so exchanging two
  //     equal-length blocks within bytes 0..183 leaves it identical.
  //   - How much of the rest it catches depends on the BLOB.  Zero bytes
  //     contribute nothing to a sum, so a dropped chunk of zeros is invisible.
  //     The QEMU model fills its unspecified bytes with a position-dependent
  //     pattern precisely so that hole does not exist there; a real part's blob
  //     is whatever it is.
  uint8_t cfg[CONFIG_SIZE];
  if (!readRegs(REG_CONFIG, cfg, CONFIG_SIZE, Error::ConfigRead)) {
    _addr = 0;
    return false;
  }

  // The four content checks below assign _err DIRECTLY, for the same reason
  // BadId does: fail() is THE SINGLE PLACE A TRANSFER FAILURE IS RECORDED, and
  // no transfer failed here -- the 186 bytes arrived intact and are simply not
  // a usable configuration.  Note what this reason is NOT: fail(Error::X) with
  // a named X would produce a bit-identical result, because fail() consults the
  // transport only when onFail is Error::None.  The justification is the
  // invariant, not a behavioural difference -- keeping fail() exclusively about
  // transfers is what lets a reader trust lastI2cStatus() beside it.  See "THE
  // IDIOM" in the header.
  //
  // NXP checks the version byte and the checksum together in one
  // GT911_VerifyFirmware(); they are split here so the transcript token names
  // which of the two actually fired.

  // Byte 0 is the config version.  NXP requires it non-zero
  // (GT911_VerifyFirmware); a zero there is a part whose config was never
  // programmed.  It is also the ONLY thing standing between an all-zero blob
  // and a valid checksum -- 0 sums to 0, and (~0 + 1) is 0, so an all-zero
  // read passes the checksum test perfectly.  Do not merge this back in.
  if (cfg[0] == 0) {
    _err = Error::ConfigVersion;
    _addr = 0;
    return false;
  }

  // Checksum = two's complement of the sum of the first 184 bytes, stored at
  // byte 184.  Byte 185 is the "fresh" flag, which we read and ignore: it says
  // the part considers the blob valid, and the checksum is the stronger claim.
  uint8_t sum = 0;
  for (uint16_t i = 0; i < CONFIG_SIZE - 2; i++) sum = (uint8_t)(sum + cfg[i]);
  if ((uint8_t)(~sum + 1u) != cfg[CONFIG_SIZE - 2]) {
    _err = Error::ConfigChecksum;
    _addr = 0;
    return false;
  }

  // Into locals, and committed to the members only once EVERY one of them is
  // known good -- the contact count included, which is the one that used to go
  // straight into its member.  A begin() that fails here must leave
  // resolutionX()/resolutionY()/configuredPoints() at the zero the top of this
  // function set them to; assigning as we go would leave a half-adopted
  // configuration behind a false return, which is the exact "previous part's
  // numbers survive a failed re-begin()" bug the clearing block exists to
  // prevent.
  const uint16_t resX = (uint16_t)cfg[CFG_OFF_XL] | ((uint16_t)cfg[CFG_OFF_XH] << 8);
  const uint16_t resY = (uint16_t)cfg[CFG_OFF_YL] | ((uint16_t)cfg[CFG_OFF_YH] << 8);
  const uint8_t  npts = (uint8_t)(cfg[CFG_OFF_NPTS] & 0x0F);

  // A zero resolution would make every scaled coordinate a divide-by-zero.
  // Treat it as a corrupt blob rather than defending against it at every call
  // site.
  if (resX == 0 || resY == 0) {
    _err = Error::ConfigRes;
    _addr = 0;
    return false;
  }

  // The contact count gets the same treatment as the resolution, and for two
  // concrete reasons rather than symmetry:
  //
  //   0 -- a part configured to report no contacts is a touchscreen that will
  //        never report a touch.  Returning true there is precisely the
  //        silently-failing code path this driver's header forbids: the caller
  //        polls for ever and nothing is wrong anywhere.
  //   >MAX_POINTS -- the field is 4 bits, so the blob can say up to 15, while
  //        the register file holds MAX_POINTS (10) slots of POINT_STRIDE.  A
  //        caller sizing a buffer by MAX_POINTS and reading configuredPoints()
  //        contacts would overrun it by up to 40 bytes.  Rejecting here means
  //        read() can size by the constant and trust the count, instead of
  //        every call site re-deriving the clamp.
  if (npts == 0 || npts > MAX_POINTS) {
    _err = Error::ConfigPoints;
    _addr = 0;
    return false;
  }

  _resX = resX;
  _resY = resY;
  _cfgPoints = npts;
  // Committed with the rest, and deliberately NOT validated: every value this
  // byte can hold is a legal trigger mode, so there is nothing to reject.  It
  // is reported, not judged.
  _cfgSwitch1 = cfg[CFG_OFF_SW1];

  return true;
}

// Poll for contacts.
//
// Unlike begin(), this runs thousands of times, and that changes what
// lastError() has to mean: it reports THIS poll, not the worst thing that ever
// happened.  A poll that completes therefore clears _err back to None, so a
// single glitch does not leave busOk() reporting a dead bus for the rest of the
// program.  A caller that wants "did a fault EVER occur" latches it itself --
// see bite 4 in the header.  _err is the ONLY latched state cleared here; the
// configuration members belong to begin() and are none of this function's
// business.
//
// THE ORDER OF THE STEPS BELOW IS THE WHOLE DESIGN, and it was arrived at by
// having three separate bugs in the version that got it wrong:
//
//   read status -> read contacts -> ACKNOWLEDGE -> decode -> classify
//
// Decoding after the acknowledgement is what lets `points` be written only on
// the one result that promises it was written.  Classifying last, from the
// count the PART reported, is what stops a poll the caller gave no capacity to
// from looking like a release.  And having no "we saw a buffer" flag set early
// is what stops a fault path from inheriting the freshness of a poll that never
// finished.  Do not reorder these for tidiness.
GT911::Poll GT911::read(TouchPoint *points, uint8_t maxPoints, uint8_t *count) {
  // Zeroed up front so every early return below reports "nothing delivered"
  // without each one having to remember to say so.
  if (count != nullptr) *count = 0;

  // _addr is non-zero only after a begin() that SUCCEEDED -- every failure path
  // in begin() sets it back to 0, and it starts there.  So this single test
  // covers read() called before begin(), and read() called after a begin() that
  // failed at any layer.
  //
  // Without it, this function would emit the whole sequence below at address 0,
  // which on I2C is the GENERAL CALL address: a broadcast every device on the
  // bus is required to consider, on a bus shared with the WM8962 audio codec.
  //
  // _err is deliberately NOT touched.  lastError() still names why begin()
  // failed, which is strictly more useful than anything this path could say by
  // overwriting it -- so Failed with lastError() == None is the signature of
  // begin() never having been called at all.
  if (_addr == 0) return Poll::Failed;

  uint8_t stat;
  if (!readRegs(REG_STATUS, &stat, 1, Error::StatusRead)) return Poll::Failed;

  // Bit 7 clear: the part has not published a new coordinate buffer since we
  // last acknowledged one.  Nothing to read -- and NOTHING TO CLEAR EITHER.
  // The clear acknowledges a specific buffer; writing 0 over a register that
  // already reads 0 acknowledges nothing, and doing it on every idle poll would
  // put a pointless write on a shared bus thousands of times a second.
  if (!(stat & STATUS_READY)) {
    _err = Error::None;
    return Poll::Idle;
  }

  uint8_t n = (uint8_t)(stat & STATUS_COUNT);
  // The field is 4 bits, so the PART can say up to 15 while the register file
  // holds MAX_POINTS (10) slots.  begin() already rejects a config claiming
  // more than MAX_POINTS, but that is a different register: this clamp is
  // against the live status byte, which no earlier validation has seen.
  if (n > MAX_POINTS) n = MAX_POINTS;

  // How many contacts we can actually hand back.  A null `points` is treated as
  // zero capacity rather than trusted, so a caller polling purely to keep the
  // part advancing can pass (nullptr, 0) and still get the acknowledgement.
  //
  // Note this is NOT what decides Idle/Contacts/Released -- see the very end.
  // Conflating "how many you asked for" with "how many the part is reporting"
  // is what made (nullptr, 0) look like a release on every poll with a finger
  // down, in the version this replaces.
  const uint8_t want = (points == nullptr) ? 0
                                           : ((n < maxPoints) ? n : maxPoints);

  // Sized by the COMPILE-TIME constant, never by _cfgPoints.  _cfgPoints is
  // validated into 1..MAX_POINTS so either would be safe today, but that safety
  // is a property of a check somewhere else, and this array's length must be a
  // property of the code: a byte the PART reported must never be able to decide
  // how much stack we occupy.  80 bytes, once, is a cheap price for that being
  // unarguable.  `want <= n <= MAX_POINTS` bounds the request.
  uint8_t raw[MAX_POINTS * POINT_STRIDE];

  // Only `want` contacts are fetched, not `n`: the registers are contiguous
  // from REG_POINT0, so a caller with a smaller buffer simply reads less of the
  // bus.  The consequence -- honest rather than hidden -- is that truncation
  // keeps the part's FIRST maxPoints contacts and then sorts those, so it is
  // not the maxPoints lowest track ids.  Size the buffer by ten (see
  // configuredPoints()) and truncation never happens.
  bool pointsOk = true;
  if (want > 0) {
    pointsOk = readRegs(REG_POINT0, raw, (uint16_t)want * POINT_STRIDE,
                        Error::PointRead);
    // Deliberately NOT an early return.  Falling through to the acknowledgement
    // is the whole point: leaving the ready bit set wedges the part on this one
    // buffer for ever, which is a worse and much more confusing failure than
    // the transfer error we already have in hand.
  }

  // MANDATORY, and on EVERY path that saw the ready bit -- including the one
  // where the contact read just failed.  The part republishes only after the
  // host acknowledges the buffer by writing 0 here; skip it and every later
  // poll returns this same contact for ever.  The QEMU model refuses to advance
  // its scripted path while the ready bit is set, precisely so that a driver
  // which drops this goes red instead of looking plausible.
  if (!writeReg(REG_STATUS, 0, Error::StatusClear)) return Poll::Failed;

  // The clear succeeded, so a standing PointRead is still the reason and must
  // not be erased by the success below.  Precedence when both failed is already
  // right: writeReg() overwrote PointRead with StatusClear, and that is the
  // correct order of importance -- a failed contact read costs one buffer, a
  // failed acknowledgement wedges the part and every poll after it.
  if (!pointsOk) return Poll::Failed;

  // Only now, with the part acknowledged and every transfer known good, is the
  // caller's array touched.  Everything above this line can fail without the
  // caller's buffer being disturbed, which is what makes "points is written
  // only on Contacts" a promise rather than a hope.
  for (uint8_t i = 0; i < want; i++) {
    const uint8_t *p = &raw[i * POINT_STRIDE];
    points[i].id = p[0];
    points[i].x  = (uint16_t)p[1] | ((uint16_t)p[2] << 8);
    points[i].y  = (uint16_t)p[3] | ((uint16_t)p[4] << 8);
    // p[5..6] are the contact size and p[7] is reserved; TouchPoint does not
    // carry them, so they are read and dropped.
  }

  // Sort by track id.  The part does not promise a stable slot order between
  // polls -- a track may migrate between slots as contacts come and go -- and a
  // caller comparing successive reads (a drag, a two-finger gesture) would
  // otherwise see its fingers swap places for no reason.  Insertion sort
  // because `want` is at most 10 and in practice 1 or 2, so anything cleverer
  // costs more code than it saves cycles.  The index is signed and static_assert
  // above pins MAX_POINTS against its range.
  for (uint8_t i = 1; i < want; i++) {
    const TouchPoint key = points[i];
    int8_t j = (int8_t)(i - 1);
    while (j >= 0 && points[j].id > key.id) {
      points[j + 1] = points[j];
      j--;
    }
    points[j + 1] = key;
  }

  if (count != nullptr) *count = want;
  _err = Error::None;

  // Classified from `n`, THE COUNT THE PART REPORTED -- never from `want`.
  // Released must mean "the part says nobody is touching", and a caller that
  // passed no capacity, or less capacity than there are fingers, has not
  // thereby lifted anyone's finger.
  return (n == 0) ? Poll::Released : Poll::Contacts;
}

#pragma GCC diagnostic pop

#endif
