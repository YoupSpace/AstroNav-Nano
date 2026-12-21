#pragma once

#include <stdint.h>

#include "flash_identity.h"

// The board revision, recognised from the flash chip. Both chips report the same
// JEDEC ID (EF 40 16), so the SFDP data the chip carries from the factory decides:
//   Nano v1.1: W25Q32JV, SFDP 1.05, basic parameter table of 16 DWORDs, one WS2812C-2020 LED.
//   Nano v1.3: W25Q32RV, SFDP 1.10, basic parameter table of 23 DWORDs, two SK6805-EC15 LEDs.
// Nano v1.2 (prototypes, never sold) has the same chip and works the same as v1.3; v1.3 only
// adds hardware protection (reverse pyro, no USB 5 V into the LiPo). The flash chip cannot
// tell them apart, so a W25Q32RV board is v1.3 unless its OTP identity already says 1.2.
struct BoardHardware {
  bool known;
  uint8_t major;
  uint8_t minor;
  uint8_t statusLedCount;
  // Multiplies LED_BRIGHTNESS_PCT so every revision looks equally bright with all its LEDs
  // on. Nano v1.1 (one LED) is the reference.
  float ledBrightnessScale;
  const char *flashChip;
  // Nano v1.2/v1.3 have a free solder pad on GPIO 19, for example for an optional passive piezo buzzer.
  bool hasBuzzerPad;
  // An earlier minor revision with the same flash chip and the same functions (0 = none).
  // Reported instead of `minor` only when the board's OTP identity holds it.
  uint8_t sameChipEarlierMinor;
};

// Status LEDs driven when the revision is unknown. Data for a LED that is not fitted is
// harmless: it leaves the last LED in the chain and goes nowhere.
static constexpr uint8_t kUnknownBoardStatusLedCount = 2;
static constexpr float kUnknownBoardLedBrightnessScale = 1.0f;

BoardHardware detectBoardHardware(const FlashIdentity &flash);
void detectBoardHardwareAtStartup();
const BoardHardware &getBoardHardware();
// Called with the revision of a valid OTP identity. A board whose OTP holds the earlier
// revision with the same flash chip (a v1.2 prototype) reports that revision from then on.
void adoptOtpBoardRevision(uint8_t major, uint8_t minor);
