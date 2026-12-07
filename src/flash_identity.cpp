#include "flash_identity.h"

#include <Arduino.h>
#include <string.h>

#include <hardware/flash.h>

namespace {

FlashIdentity flashIdentity = {};

// Each call stops execute-in-place for a moment; interrupts are off so no flash-resident
// interrupt handler can run meanwhile. Only core 0 is used by this firmware.
void flashCommand(const uint8_t *tx, uint8_t *rx, size_t count) {
  uint32_t savedInterrupts = save_and_disable_interrupts();
  flash_do_cmd(tx, rx, count);
  restore_interrupts(savedInterrupts);
}

void readSimple(uint8_t opcode, size_t addressBytes, uint8_t *out, size_t outLength) {
  uint8_t tx[16] = {0};
  uint8_t rx[16] = {0};
  size_t headerLength = 1 + addressBytes;
  size_t count = headerLength + outLength;
  if (count > sizeof(tx)) {
    return;
  }
  tx[0] = opcode;
  flashCommand(tx, rx, count);
  memcpy(out, rx + headerLength, outLength);
}

void readSfdp(uint32_t address, uint8_t *out, size_t outLength) {
  // 5Ah, 3 address bytes, 1 dummy byte, then data.
  uint8_t tx[5 + 40] = {0};
  uint8_t rx[5 + 40] = {0};
  if (outLength > 40) {
    return;
  }
  tx[0] = 0x5A;
  tx[1] = static_cast<uint8_t>(address >> 16);
  tx[2] = static_cast<uint8_t>(address >> 8);
  tx[3] = static_cast<uint8_t>(address);
  flashCommand(tx, rx, 5 + outLength);
  memcpy(out, rx + 5, outLength);
}

void printHex(const char *label, const uint8_t *bytes, size_t length) {
  Serial.printf("[FLASH] %s=", label);
  for (size_t i = 0; i < length; i++) {
    Serial.printf("%02X", static_cast<unsigned int>(bytes[i]));
    if (i + 1 < length) {
      Serial.print(' ');
    }
  }
  Serial.println();
}

}

void readFlashIdentityAtStartup() {
  memset(&flashIdentity, 0, sizeof(flashIdentity));
  readSimple(0x9F, 0, flashIdentity.jedec, sizeof(flashIdentity.jedec));
  readSimple(0x90, 3, flashIdentity.legacy_id, sizeof(flashIdentity.legacy_id));
  readSimple(0x05, 0, &flashIdentity.status[0], 1);
  readSimple(0x35, 0, &flashIdentity.status[1], 1);
  readSimple(0x15, 0, &flashIdentity.status[2], 1);
  {
    uint32_t savedInterrupts = save_and_disable_interrupts();
    flash_get_unique_id(flashIdentity.unique_id);
    restore_interrupts(savedInterrupts);
  }
  readSfdp(0, flashIdentity.sfdp_header, sizeof(flashIdentity.sfdp_header));

  // "SFDP" signature, then the first parameter header (bytes 8..15) points to the
  // JEDEC basic table: 24-bit pointer in bytes 12..14.
  const uint8_t *header = flashIdentity.sfdp_header;
  if (header[0] == 'S' && header[1] == 'F' && header[2] == 'D' && header[3] == 'P') {
    flashIdentity.sfdp_basic_address = static_cast<uint32_t>(header[12]) |
                                       (static_cast<uint32_t>(header[13]) << 8) |
                                       (static_cast<uint32_t>(header[14]) << 16);
    readSfdp(flashIdentity.sfdp_basic_address, flashIdentity.sfdp_basic, sizeof(flashIdentity.sfdp_basic));
  }

  bool allZero = true;
  bool allOnes = true;
  for (uint8_t value : flashIdentity.jedec) {
    allZero = allZero && value == 0x00;
    allOnes = allOnes && value == 0xFF;
  }
  flashIdentity.read_ok = !allZero && !allOnes;
}

const FlashIdentity &getFlashIdentity() {
  return flashIdentity;
}

void printFlashIdentity() {
  Serial.printf("[FLASH] read_ok=%s\n", flashIdentity.read_ok ? "YES" : "NO");
  printHex("jedec_id", flashIdentity.jedec, sizeof(flashIdentity.jedec));
  printHex("legacy_id", flashIdentity.legacy_id, sizeof(flashIdentity.legacy_id));
  printHex("status_1_2_3", flashIdentity.status, sizeof(flashIdentity.status));
  printHex("unique_id", flashIdentity.unique_id, sizeof(flashIdentity.unique_id));
  printHex("sfdp_header", flashIdentity.sfdp_header, sizeof(flashIdentity.sfdp_header));
  Serial.printf("[FLASH] sfdp_basic_address=0x%06lX\n", static_cast<unsigned long>(flashIdentity.sfdp_basic_address));
  printHex("sfdp_basic", flashIdentity.sfdp_basic, sizeof(flashIdentity.sfdp_basic));
}
