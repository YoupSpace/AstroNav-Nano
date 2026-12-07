#pragma once

#include <stddef.h>
#include <stdint.h>

// What the external QSPI flash chip reports about itself. Read once at startup, before
// the USB drive and the flight logic run, because flash commands stop execute-in-place.
struct FlashIdentity {
  bool read_ok;
  uint8_t jedec[3];          // 9Fh: manufacturer, memory type, capacity
  uint8_t legacy_id[2];      // 90h: manufacturer, device
  uint8_t status[3];         // 05h, 35h, 15h: status registers 1, 2 and 3
  uint8_t unique_id[8];      // 4Bh
  uint8_t sfdp_header[16];   // 5Ah at address 0
  uint8_t sfdp_basic[36];    // 5Ah: first 9 DWORDs of the JEDEC basic parameter table
  uint32_t sfdp_basic_address;
};

void readFlashIdentityAtStartup();
const FlashIdentity &getFlashIdentity();
void printFlashIdentity();
