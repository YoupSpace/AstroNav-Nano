#include "board_hardware.h"

namespace {

struct KnownBoard {
  uint8_t sfdpMinorRevision;
  uint8_t basicTableDwords;
  BoardHardware hardware;
};

// Measured on real boards with DUMP_FLASH_ID. Add a row for every new revision; a board
// that matches no row is "unknown" and its OTP identity is never written.
//
// LED brightness scale, from the datasheets at 5 mA per colour: one SK6805-EC15 gives about
// 58% of the light of one WS2812C-2020 (green 180 vs 320 mcd, red 75 vs 130, blue 37.5 vs 60),
// so two of them give about 1.15 times as much: 1 / 1.15 = 0.87.
const KnownBoard kKnownBoards[] = {
  {0x05, 0x10, {true, 1, 1, 1, 1.0f, "W25Q32JV", false, 0}},
  {0x0A, 0x17, {true, 1, 3, 2, 0.87f, "W25Q32RV", true, 2}},
};

BoardHardware detectedHardware = {false, 0, 0, kUnknownBoardStatusLedCount, kUnknownBoardLedBrightnessScale, "unknown", false, 0};

}

BoardHardware detectBoardHardware(const FlashIdentity &flash) {
  BoardHardware unknown = {false, 0, 0, kUnknownBoardStatusLedCount, kUnknownBoardLedBrightnessScale, "unknown", false, 0};
  const uint8_t *header = flash.sfdp_header;
  bool winbond32Mbit = flash.read_ok && flash.jedec[0] == 0xEF && flash.jedec[1] == 0x40 && flash.jedec[2] == 0x16;
  bool sfdpValid = header[0] == 'S' && header[1] == 'F' && header[2] == 'D' && header[3] == 'P';
  // First parameter header: ID 00h (JEDEC basic table), major revision 1.
  bool basicTableFirst = header[8] == 0x00 && header[10] == 0x01;
  if (!winbond32Mbit || !sfdpValid || !basicTableFirst) {
    return unknown;
  }
  for (const KnownBoard &board : kKnownBoards) {
    if (header[4] == board.sfdpMinorRevision && header[11] == board.basicTableDwords) {
      return board.hardware;
    }
  }
  return unknown;
}

void detectBoardHardwareAtStartup() {
  detectedHardware = detectBoardHardware(getFlashIdentity());
}

const BoardHardware &getBoardHardware() {
  return detectedHardware;
}

void adoptOtpBoardRevision(uint8_t major, uint8_t minor) {
  if (detectedHardware.known && detectedHardware.sameChipEarlierMinor != 0 &&
      major == detectedHardware.major && minor == detectedHardware.sameChipEarlierMinor) {
    detectedHardware.minor = minor;
    detectedHardware.sameChipEarlierMinor = 0;
  }
}
