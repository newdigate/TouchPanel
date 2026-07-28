# TouchPanel

Capacitive touch-controller drivers for the NXP i.MX RT1176 (MIMXRT1170-EVKB),
in the Arduino/Teensyduino style used by the rest of the `newdigate` RT1176
tree.

## Layout

    TouchPanel.h    shared vocabulary (struct TouchPoint)
    gt911/          Goodix GT911 -- the controller on the RK055HDMIPI4MA0 panel

There is no abstract base class. See the comment in `TouchPanel.h` for why.

## Import

    import_evkb_library(TouchPanel gt911)

The subdirectory names which controller you want on the include path. Unlike
`MipiDisplay`, this is a convenience and not a constraint: the RT1176 has
exactly one MIPI-DSI host so only one panel can ever be live, but touch
controllers are I2C devices and several could coexist.

## GT911 on the MIMXRT1170-EVKB

| Signal | J48 | SoC pad | Core digital pin |
|---|---|---|---|
| I2C  | 26 / 27 | `GPIO_LPSR_05` / `GPIO_LPSR_04` (LPI2C5 = `Wire2`) | D15 / D14 |
| RST  | 28 | `GPIO_AD_01` (GPIO3 bit 0, ALT5) | **D9** |
| INT  | 29 | `GPIO_AD_00` (GPIO2 bit 31, ALT5) | **D6** |

Two things about this that bite:

- **The I2C address is latched from the INT pin level when reset is released.**
  INT is an output during reset and an input afterwards. `GT911::begin()` owns
  both directions; do not configure that pin yourself.
- **INT and RST are Arduino D6 and D9.** Anything else using those pins fights
  the touch controller, and because of the address latch it can do so silently.

## Dependencies

`Wire` (for `TwoWire`). Nothing else.
