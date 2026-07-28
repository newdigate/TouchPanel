/* TouchPanel.h - shared vocabulary for touch-controller drivers (i.MX RT1176)
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * This header is DELIBERATELY tiny, and there is DELIBERATELY no abstract base
 * class here.  With exactly one controller implemented, a base class would be
 * generalising from a single example -- the seam that actually matters is the
 * library boundary and this shared point type.  When a second controller lands
 * (the RPi panel's FT5406 is the natural one), extract the base then, from two
 * real implementations rather than one imagined one.
 */
#pragma once
#include <Arduino.h>

// One contact.  `id` is the controller's own track ID: it stays constant for
// the life of a contact, from touch-down to release, which is what makes
// multi-touch tracking possible at all.  It is NOT an index into any array --
// two simultaneous contacts may report ids 0 and 3.
struct TouchPoint {
  uint8_t  id;
  uint16_t x;
  uint16_t y;
};
