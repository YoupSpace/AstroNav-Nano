#pragma once

#include <stdint.h>

#include "flash_identity.h"

// The board revision, recognised from the flash chip. Both revisions report the same
// JEDEC ID (EF 40 16), so the SFDP data the chip carries from the factory decides:
//   Nano v1.1: W25Q32JV, SFDP 1.05, basic parameter table of 16 DWORDs, one status LED.
//   Nano v1.2: W25Q32RV, SFDP 1.10, basic parameter table of 23 DWORDs, two status LEDs.
struct BoardHardware {
  bool known;
  uint8_t major;
  uint8_t minor;
  uint8_t statusLedCount;
  const char *flashChip;
};

// Status LEDs driven when the revision is unknown. Data for a LED that is not fitted is
// harmless: it leaves the last LED in the chain and goes nowhere.
static constexpr uint8_t kUnknownBoardStatusLedCount = 2;

BoardHardware detectBoardHardware(const FlashIdentity &flash);
void detectBoardHardwareAtStartup();
const BoardHardware &getBoardHardware();
