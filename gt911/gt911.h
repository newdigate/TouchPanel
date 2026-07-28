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
 * WHAT IS IMPLEMENTED HERE, AND WHAT IS NOT YET
 * ---------------------------------------------------------------------------
 *
 * Implemented: the reset pulse, the INT-level address latch, the product-ID
 * check, and the read and verification of the 186-byte configuration blob --
 * everything begin() needs to establish that a GT911 is on the bus and to learn
 * the resolution and contact count it was programmed with.  After a begin()
 * that returned true, resolutionX(), resolutionY() and configuredPoints() are
 * the part's own numbers, validated: both resolutions are non-zero, so they are
 * safe to divide by, and the contact count is in 1..10.  After a begin() that
 * returned false they are 0.
 *
 * Also implemented: read(), polled multi-touch with the mandatory status clear.
 *
 * NOT IMPLEMENTED, and not planned: interrupt-driven acquisition.  read() is a
 * poll.  See HW-TO-CONFIRM item 2 before attaching an interrupt to the INT pin.
 *
 * ---------------------------------------------------------------------------
 * FOUR THINGS THAT WILL BITE A CALLER WHO SKIMS THIS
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
 *    write breaks the part.  This driver reads and verifies that blob and
 *    adapts to what it finds, rather than rewriting the controller -- and it
 *    never writes it, today or later.
 *
 * 3. THE RESOLUTION IS WHATEVER THE PART SAYS IT IS.  It is not guaranteed to
 *    equal the panel's 720x1280.  Scale by resolutionX()/resolutionY(); never
 *    assert them.  Likewise configuredPoints() CAPS how many contacts the part
 *    will ever report -- adapt to it, do not demand a particular value, and do
 *    not rewrite the blob to change it (see 2).
 *
 * 4. lastError() AND busOk() DESCRIBE THE MOST RECENT OPERATION, NOT A LATCHED
 *    HISTORY.  read() is called in a loop for the life of the program, so a
 *    sticky error would be useless: one failed poll during a bus glitch would
 *    leave busOk() reporting a dead bus for ever afterwards.  A read() that
 *    completes therefore clears lastError() back to None.  If you need to know
 *    that a fault EVER happened, latch it yourself at the call site -- the
 *    driver deliberately does not, because it cannot know which faults you
 *    consider fatal.  begin() is the same: it clears everything up front.
 *
 * ---------------------------------------------------------------------------
 * QEMU vs HW -- what a green touch gate does and does NOT prove
 * ---------------------------------------------------------------------------
 *
 * The QEMU model (qemu2/hw/i2c/imxrt_gt911.c) has no I2C address at all until
 * it sees a genuine reset pulse, requires RSTB low for >= 10 ms, NACKs
 * everything until ~50 ms after release, and latches 0x5D only if INT was
 * actively driven low.  A green gate therefore proves the reset sequence is
 * well-formed and correctly timed, that the address latch went the way we
 * intended, and that the 16-bit big-endian sub-address encoding is right.
 *
 * It proves NOTHING about:
 *
 *   - ORIENTATION.  The model's scripted touch path is expressed in PERCENTAGES
 *     of the model's own resolution, and firmware placing on-screen targets uses
 *     the same percentages of the display.  Model and firmware therefore SHARE
 *     an assumption about which corner is (0,0) and which way each axis runs.
 *     No QEMU run can falsify that shared assumption -- a coordinate test built
 *     on it is self-consistent and still wrong on glass.  Only a finger on real
 *     hardware settles the coordinate-to-display mapping.
 *   - THE INT LINE AS AN INPUT.  imxrt_gpio only forwards pins the guest drives,
 *     so once begin() hands INT back as an input the model stops hearing it and
 *     re-arms its own idea of the level to HIGH.  Edge-interrupt behaviour on
 *     that pin is therefore untested here.
 *   - THE INT PULSE WIDTH.  The real part pulses for microseconds; the model
 *     holds the line for a whole millisecond because its script timer counts in
 *     milliseconds.  Firmware that POLLS the pin will catch it far more
 *     reliably in QEMU than it ever would on silicon.
 *   - THE PART'S IDENTITY.  The model returns a constant at 0x8140.
 *   - THE CONFIGURATION'S CONTENT.  The model synthesises a blob with a valid
 *     checksum, 720x1280 and five contacts.  A green gate proves the chunked
 *     186-byte read and the checksum rule, but the RESOLUTION AND CONTACT COUNT
 *     IT PRINTS ARE THE MODEL'S OWN INVENTION.  Only silicon says what this
 *     panel was programmed with.
 *
 *     How much the checksum proves depends on the BLOB, not on the code: a
 *     dropped chunk is invisible to a sum if the bytes it should have carried
 *     were zeros.  The model deliberately fills its unspecified bytes with a
 *     position-dependent pattern so every chunk moves the sum (qemu2
 *     hw/i2c/imxrt_gt911.c, imxrt_gt911_build_config()) -- that is what makes
 *     the QEMU gate a real chunking test.  A real part's blob carries whatever
 *     it carries, so on silicon the same check is strong but not guaranteed.
 *
 *     And one fault class is beyond it everywhere, QEMU and silicon alike: two
 *     whole chunks TRANSPOSED.  The checksum is a sum, addition commutes, so
 *     swapping two equal-length blocks inside the summed range cannot change
 *     it.  Do not add a "verified" comment that claims otherwise.
 *
 * HW-TO-CONFIRM, ranked:
 *   1. the address latch on real glass -- that CTP_INT is genuinely low at the
 *      RSTB rising edge.  J25 pin 15 and the SIM circuit both load GPIO_AD_00,
 *      and either could win the level.  Everything below depends on this.
 *   2. THE INT PIN'S IDLE LEVEL.  begin() finishes with pinMode(_int, INPUT) --
 *      a plain input, no pull.  The QEMU model assumes a board pull-up holds the
 *      line high between pulses, and nobody has confirmed one exists on the
 *      RevC3 CTP_INT net.  If it floats, an edge interrupt on this pin will
 *      chatter.  Scope it before attaching an interrupt; INPUT_PULLUP is the
 *      fix if there is no external pull-up.
 *   3. the coordinate-to-display mapping (orientation), per the QEMU caveat.
 *   4. the 21 ms / 55 ms reset timings, which are the vendor's and are only
 *      lower bounds here.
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
    // --- transport failures.  These two are decided by the status Wire
    // actually reported, not guessed: an address NACK is "nothing is there",
    // while a data NACK / arbitration loss / FIFO error / timeout is "the bus
    // itself misbehaved".  Reporting NOACK for a timeout is a lie that costs a
    // bring-up session.
    NoAck,           // nothing ACKed at the latched address (Wire status 2)
    BusError,        // the transfer failed some other way (Wire status 3/4/5)
    // --- protocol failures.  The bus worked; the answer was wrong.
    BadId,           // it ACKed, but 0x8140 did not read "911\0"
    // --- the config blob arrived, but is not a usable configuration.  FOUR
    // enumerators, not one, because the token in a transcript is what survives
    // a lost session: "CFGSUM" sent a reader hunting a corrupt read when the
    // actual finding was a part that reports zero contacts.  BadId is the
    // precedent -- a separate protocol enumerator costs one switch line.
    ConfigRead,      // the 186-byte config read did not complete
    ConfigVersion,   // byte 0 is 0: a blob that was never programmed
    ConfigChecksum,  // byte 184 does not match (~sum + 1) over bytes 0..183
    ConfigRes,       // the blob verified, but a resolution axis is 0
    ConfigPoints,    // the blob verified, but the contact count is 0 or > 10
    StatusRead,      // a poll of 0x814E failed                      (Task 5)
    PointRead,       // the contact array read failed                (Task 5)
    StatusClear,     // the MANDATORY write of 0 to 0x814E failed    (Task 5)
  };

  // `rstPin` and `intPin` are core digital pin numbers (D9 and D6 on this
  // board).  The wire is not begun here -- the caller owns Wire2's begin() and
  // setClock(), because it also owns the WM8962 codec on the same bus.
  GT911(TwoWire &wire, uint8_t rstPin, uint8_t intPin)
      : _wire(wire), _rst(rstPin), _int(intPin) {}

  // Reset the part, latch address mode 0 (0x5D), verify the product ID, then
  // read and verify the 186-byte configuration blob.  False on any failure,
  // with lastError() set.  Takes ~80 ms: the reset timings are the part's, not
  // ours.  Uses ~186 bytes of the caller's stack for the blob.
  //
  // Safe to re-run: every value derived from a previous part is cleared up
  // front and nothing is committed to a member until it has been validated, so
  // a failed begin() never leaves the last part's resolution standing.
  bool begin();

  // Poll for contacts.  Returns how many were written into `points`, never
  // more than `maxPoints`.  Points come back sorted by track id, so a caller
  // comparing successive polls sees a stable order -- the part does not promise
  // one, and unsorted contacts make a two-finger gesture look like the fingers
  // swapped places between polls.
  //
  // ALWAYS clears the status register when it saw a fresh buffer -- that write
  // is mandatory on this part, and skipping it makes the same contact appear
  // for ever.  It happens even when the contact read that preceded it FAILED:
  // leaving the part wedged on one buffer is worse than the fault already in
  // hand.
  //
  // DOES NOTHING, and touches no bus at all, unless begin() SUCCEEDED.  See
  // address(): before a successful begin() the driver has no address, and a
  // transfer to address 0 is an I2C general call -- broadcast traffic on a bus
  // this driver shares with the WM8962 codec.  That path returns 0 and leaves
  // lastError() exactly as begin() left it, because "the bring-up failed with
  // CFGSUM" is a far more useful thing to read than anything read() could say
  // about having declined to run.
  //
  // Returns 0 for TWO different situations, which lastPollFresh() tells apart.
  // Do not treat a 0 return alone as a release.
  uint8_t read(TouchPoint *points, uint8_t maxPoints);

  // Did the poll that read() last performed find a published coordinate buffer
  // waiting?
  //
  // This is the difference between "the part has published nothing since we
  // last acknowledged it" (false) and "it published, and nobody is touching"
  // (true, with read() returning 0) -- which is to say, between silence and a
  // RELEASE.  A caller detecting touch-up must test this, not the count: the
  // instant after a tap is a genuine buffer carrying zero contacts, and a
  // caller watching only the count cannot see it arrive.
  //
  // False after a read() that did no bus traffic at all (no successful
  // begin()), and after one whose status read failed -- in both cases nothing
  // was learned, which is not the same as "nothing new".
  //
  // READ THE PRECISE WORDING: "a buffer waiting", not "a buffer that is NEW".
  // The two coincide only because read() acknowledges every buffer it sees, so
  // in normal operation a waiting buffer is necessarily one published since the
  // last poll.  They come apart exactly when the acknowledgement did not happen
  // -- if the status clear FAILED (lastError() == StatusClear), the next poll
  // finds the same buffer still waiting and reports fresh again.
  //
  // The practical consequence, learned from a gate assertion that was vacuous
  // until a negative test caught it: OBSERVING THIS TRUE TWICE PROVES NOTHING
  // ABOUT PROGRESS.  A part nobody is acknowledging reports it true on every
  // poll for ever.  To show the part actually moved on, compare the CONTENT of
  // successive fresh polls -- a differing contact count or coordinate.
  bool lastPollFresh() const { return _fresh; }

  // The part's own numbers, from the configuration blob, after a begin() that
  // returned true; 0 after one that did not.  On the success path all three are
  // VALIDATED, not merely copied: the resolutions are non-zero, so a caller may
  // divide by them without a guard, and configuredPoints() is in 1..10 -- never
  // 0 (a part that reports nothing for ever) and never above the ten slots the
  // register file holds, so a caller may size a buffer by ten and read
  // configuredPoints() contacts into it safely.  Each rejection has its own
  // Error, so the transcript names which one fired.
  uint16_t resolutionX() const { return _resX; }
  uint16_t resolutionY() const { return _resY; }
  uint8_t  configuredPoints() const { return _cfgPoints; }

  // The address the part answered at, or 0 if begin() has not SUCCEEDED --
  // including after a begin() that failed partway through.  This never reports
  // an address the driver merely intended to use.
  uint8_t  address() const { return _addr; }

  // Is the I2C transport in the clear -- i.e. is the reported failure
  // something OTHER than a transfer that did not complete?  A strictly
  // different question from begin()'s bool: a part that ACKs and returns the
  // wrong ID gives busOk() == true with begin() == false.
  //
  // FALSE until begin() has been attempted: before that nothing has been tried
  // and nothing about the bus is known, which is not the same as "fine".
  //
  // AS CURRENT AS lastError() IS, and no more -- see bite 4.  A poll that fails
  // makes this false; the next poll that succeeds makes it true again.  That is
  // the intended behaviour for a method called in a loop, and it means this is
  // a live reading of the bus, not a verdict on the session.
  //
  // Callers must NOT re-derive this by testing lastError() themselves -- that
  // spreads the library's private taxonomy across every example and rots the
  // moment an enumerator is added.  See the allowlist in the .cpp.
  bool busOk() const;

  Error    lastError() const { return _err; }
  uint32_t lastDeviceId() const { return _devId; }  // the raw 4 bytes at 0x8140

  // The last Wire status: an endTransmission() code, or a synthesised 2 (NACK)
  // when a chunked read came up short -- with a repeated START,
  // endTransmission() cannot judge the ACK at all, so a short read is the only
  // place the NACK becomes visible.  See readRegs().
  uint8_t  lastI2cStatus() const { return _i2cStatus; }
  static const char *errorName(Error e);

private:
  // -------------------------------------------------------------------------
  // THE IDIOM FOR TASKS 4 AND 5 -- COPY THIS, NOT SOMETHING ELSE
  // -------------------------------------------------------------------------
  // Both transfer helpers take `onFail` and BOTH record it themselves, through
  // fail().  A caller therefore never assigns _err for a transfer, and cannot
  // produce a false return with a stale reason behind it:
  //
  //     if (!readRegs(REG_CONFIG, cfg, CONFIG_SIZE, Error::ConfigRead)) return false;
  //     if (!writeReg(REG_STATUS, 0, Error::StatusClear)) return 0;
  //
  // `onFail` is the OPERATION-level reason -- what the caller was trying to do,
  // which is the useful thing to read in a transcript.  This is how
  // Error::ConfigRead, StatusRead and PointRead get emitted at all; passing a
  // transport-flavoured error here instead would leave those enumerators
  // documented but dead.
  //
  // Pass Error::None ONLY where the transfer IS the entire operation and has no
  // reason of its own -- begin()'s ID probe, whose only question is whether
  // anything answered.  fail() then records the transport's own verdict
  // (NoAck vs BusError).  Either way lastI2cStatus() still holds the raw Wire
  // code, so the transport detail is never lost.
  //
  // Assigning _err directly is correct only for a NON-transfer failure, where
  // there is no transfer to name: begin()'s BadId check and its four
  // config-content checks (ConfigVersion, ConfigChecksum, ConfigRes,
  // ConfigPoints) are the examples.  All five are answers that arrived intact
  // and were wrong.
  //
  // BE PRECISE ABOUT WHY, because the tempting reason is false: fail() consults
  // the transport ONLY when onFail is Error::None, so fail(Error::ConfigRes)
  // would set exactly what the direct assignment sets.  The rule is not about
  // behaviour, it is about keeping ONE invariant true -- fail() is the single
  // place a TRANSFER failure is recorded.  A reader who finds _err set by
  // fail() knows a transfer failed and lastI2cStatus() is worth reading; blur
  // that and the status code beside the error stops meaning anything.
  // -------------------------------------------------------------------------

  // Chunks to Wire's buffer: the config blob is 186 bytes and five contacts are
  // 40, so a single requestFrom() would silently truncate.
  //
  // [[nodiscard]] ON BOTH, and it is not decoration.  These helpers report
  // failure ONLY through the return value -- they record the reason in _err and
  // carry on -- so a call written as a bare STATEMENT compiles, notes a fault
  // nobody will act on, and lets execution continue as though the transfer
  // worked.  The status clear in read() is the specific trap: it is documented
  // as mandatory, and an author writing "always do this" naturally writes
  //
  //     writeReg(REG_STATUS, 0, Error::StatusClear);       // WRONG, and silent
  //
  // rather than testing it, after which read() returns a contact count with a
  // wedged part behind it.  The .cpp raises -Wunused-result to an ERROR for the
  // whole file (this tree builds without -Werror), so that line does not
  // compile.  Verified against arm-none-eabi-g++ 10: exit 1 with the pragma,
  // exit 0 without it.
  [[nodiscard]] bool readRegs(uint16_t reg, uint8_t *buf, uint16_t len, Error onFail);
  [[nodiscard]] bool writeReg(uint16_t reg, uint8_t value, Error onFail);

  // The single place a transfer failure is recorded.  Always returns false, so
  // a caller reads `return fail(...)`.
  bool fail(Error onFail);

  // The transport error matching whatever _i2cStatus currently holds, or
  // Error::None if it holds a success code.
  Error statusError() const;

  TwoWire &_wire;
  uint8_t  _rst;
  uint8_t  _int;
  bool     _begun = false;   // begin() has been ATTEMPTED (not necessarily won)
  bool     _fresh = false;   // the last read() saw a NEW coordinate buffer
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
