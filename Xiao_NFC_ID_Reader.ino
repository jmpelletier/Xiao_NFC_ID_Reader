// NFC Multi-Tag Scanner
// Hardware: Seeed Xiao RP2040 OR Xiao RP2350 + Elechouse PN532 Module V3 (I2C)
//
// Wiring (identical for both boards):
//   GND -> GND
//   VCC -> 3V3
//   SDA -> D4
//   SCL -> D5
//
// IMPORTANT — RP2040 vs RP2350 I2C bus difference:
//   On the Xiao RP2040, the D4/D5 pads are wired to i2c0, which the
//   arduino-pico core exposes as the default `Wire`.
//   On the Xiao RP2350, Seeed routed the peripherals differently: the
//   D4/D5 castellations are wired to i2c1 (GPIO 6/7), which the core
//   exposes as `Wire1`. (i2c0/`Wire` is broken out to landing pads on
//   the BACK of the board on GPIO 16/17.) This means the RP2350 is NOT
//   source-compatible with the RP2040 for I2C using the same pads.
//
//   To keep one sketch working on both boards, we select the correct bus
//   at compile time below via NFC_WIRE.
//
// Detects up to 2 ISO14443A tags per scan using InListPassiveTarget with
// MaxTg=2. The PN532 internally handles anti-collision: it finds the first
// tag, HALTs it, then continues anti-collision to find the second.
//
// The PN532 has a known firmware quirk where MaxTg=2 causes alternating
// read failures. The workaround (confirmed on NXP community forums) is to
// call InRelease(0) before each scan to reset the internal target list and
// briefly cycle the RF field, ensuring clean anti-collision every time.
//
// Each discovered tag is printed once, then suppressed for a cooldown period.
//
// --- Serial Protocol ---
//
// Outgoing (Xiao -> Host), newline-terminated:
//   TAG_FOUND,<millis>,<UID>
//   NO_TAG,<millis>
//   OK,<param>,<value>
//   ERR,<message>
//
// Incoming (Host -> Xiao), newline-terminated:
//   SET,COOLDOWN_MS,<value>
//   SET,SCAN_TIMEOUT_MS,<value>
//   SET,EMPTY_SCANS_REQUIRED,<value>

// --- Board-specific I2C bus selection ---------------------------------------
//
// The arduino-pico core defines ARDUINO_ARCH_RP2040 for BOTH the RP2040 and
// the RP2350, so that macro alone can't distinguish them. It does, however,
// define a per-board macro we can key off of. The Xiao RP2350 board sets
// ARDUINO_SEEED_XIAO_RP2350.
//
// If your board defines a different macro (some core versions differ), you
// can force the bus manually by defining NFC_FORCE_WIRE1 before this block,
// or just edit the #define below.
#if defined(ARDUINO_SEEED_XIAO_RP2350) || defined(NFC_FORCE_WIRE1)
  #define NFC_WIRE Wire1
  #define NFC_WIRE_NAME "Wire1 (i2c1, D4/D5 on RP2350)"
#else
  #define NFC_WIRE Wire
  #define NFC_WIRE_NAME "Wire (i2c0, D4/D5 on RP2040)"
#endif
// ---------------------------------------------------------------------------

#define NFC_INTERFACE_I2C
#include <Wire.h>
#include <PN532_I2C.h>
#include <PN532_I2C.cpp>  // Workaround for linker errors (see Seeed examples)
#include <PN532.h>

// Construct the PN532 I2C transport on the board-appropriate bus.
PN532_I2C pn532i2c(NFC_WIRE);
PN532 nfc(pn532i2c);

// --- Configuration (defaults, adjustable at runtime via serial) ---
#define MAX_RECENT_TAGS  8          // Max tags tracked in cooldown list
#define MAX_RETRIES      2          // PN532 passive activation retries per target
#define UID_MAX_LEN      10         // ISO14443A UIDs can be 4, 7, or 10 bytes
#define MAX_SCAN_TARGETS 2          // PN532 hardware max for InListPassiveTarget
#define SERIAL_BUF_SIZE  64         // Max incoming serial command length

unsigned long cooldownMs       = 2000;  // Don't re-announce a tag within this window
unsigned int  scanTimeoutMs    = 150;   // How long to wait for tags per scan
uint8_t       emptyScansReq    = 4;     // Consecutive empty scans before declaring field clear

// --- Structures ---
struct RecentTag {
  uint8_t uid[UID_MAX_LEN];
  uint8_t uidLength;
  unsigned long lastSeenMs;
  bool occupied;
};

struct ScannedTag {
  uint8_t uid[UID_MAX_LEN];
  uint8_t uidLength;
};

RecentTag recentTags[MAX_RECENT_TAGS];

// --- Field presence tracking ---
bool tagsPresent = false;
uint8_t consecutiveEmptyScans = 0;

// --- Serial input buffer ---
char serialBuf[SERIAL_BUF_SIZE];
uint8_t serialBufPos = 0;

// --- Helper functions ---

// Writes UID as colon-separated hex string to Serial
void printUID(const uint8_t *uid, uint8_t uidLength) {
  for (uint8_t i = 0; i < uidLength; i++) {
    if (uid[i] < 0x10) Serial.print("0");
    Serial.print(uid[i], HEX);
    if (i < uidLength - 1) Serial.print(":");
  }
}

int findRecentTag(const uint8_t *uid, uint8_t uidLength) {
  for (int i = 0; i < MAX_RECENT_TAGS; i++) {
    if (!recentTags[i].occupied) continue;
    if (recentTags[i].uidLength != uidLength) continue;
    if (memcmp(recentTags[i].uid, uid, uidLength) == 0) return i;
  }
  return -1;
}

bool recordTag(const uint8_t *uid, uint8_t uidLength) {
  unsigned long now = millis();

  int idx = findRecentTag(uid, uidLength);
  if (idx >= 0) {
    if (now - recentTags[idx].lastSeenMs < cooldownMs) {
      return false;
    }
    recentTags[idx].lastSeenMs = now;
    return true;
  }

  int freeSlot = -1;
  int oldestSlot = 0;
  unsigned long oldestTime = ULONG_MAX;

  for (int i = 0; i < MAX_RECENT_TAGS; i++) {
    if (!recentTags[i].occupied) {
      freeSlot = i;
      break;
    }
    if (recentTags[i].lastSeenMs < oldestTime) {
      oldestTime = recentTags[i].lastSeenMs;
      oldestSlot = i;
    }
  }

  int slot = (freeSlot >= 0) ? freeSlot : oldestSlot;
  memcpy(recentTags[slot].uid, uid, uidLength);
  recentTags[slot].uidLength = uidLength;
  recentTags[slot].lastSeenMs = now;
  recentTags[slot].occupied = true;

  return true;
}

// --- Serial command processing ---

void processSerialCommand(const char *line) {
  // Expected format: SET,<PARAM>,<VALUE>
  // We parse manually to avoid String objects (heap fragmentation on embedded)

  // Check prefix
  if (strncmp(line, "SET,", 4) != 0) {
    Serial.println("ERR,unknown command");
    return;
  }

  const char *paramStart = line + 4;
  const char *comma = strchr(paramStart, ',');
  if (!comma) {
    Serial.println("ERR,missing value");
    return;
  }

  // Extract param name length and value
  size_t paramLen = comma - paramStart;
  const char *valueStr = comma + 1;
  unsigned long value = strtoul(valueStr, NULL, 10);

  if (paramLen == 11 && strncmp(paramStart, "COOLDOWN_MS", 11) == 0) {
    cooldownMs = value;
    Serial.print("OK,COOLDOWN_MS,");
    Serial.println(cooldownMs);
  }
  else if (paramLen == 15 && strncmp(paramStart, "SCAN_TIMEOUT_MS", 15) == 0) {
    if (value < 50) value = 50;      // Floor: too low and scans never succeed
    if (value > 5000) value = 5000;  // Ceiling: avoid blocking the loop
    scanTimeoutMs = (unsigned int)value;
    Serial.print("OK,SCAN_TIMEOUT_MS,");
    Serial.println(scanTimeoutMs);
  }
  else if (paramLen == 20 && strncmp(paramStart, "EMPTY_SCANS_REQUIRED", 20) == 0) {
    if (value < 1) value = 1;
    if (value > 255) value = 255;
    emptyScansReq = (uint8_t)value;
    Serial.print("OK,EMPTY_SCANS_REQUIRED,");
    Serial.println(emptyScansReq);
  }
  else {
    Serial.println("ERR,unknown param");
  }
}

// Read incoming serial data, process complete lines.
// Non-blocking: returns immediately if no full line is available.
void readSerialCommands() {
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\n' || c == '\r') {
      if (serialBufPos > 0) {
        serialBuf[serialBufPos] = '\0';
        processSerialCommand(serialBuf);
        serialBufPos = 0;
      }
      continue;
    }

    if (serialBufPos < SERIAL_BUF_SIZE - 1) {
      serialBuf[serialBufPos++] = c;
    } else {
      // Buffer overflow — discard and reset
      serialBufPos = 0;
      Serial.println("ERR,command too long");
    }
  }
}

// --- Multi-tag scan ---

uint8_t scanPassiveTargets(ScannedTag outTags[], uint8_t maxTags) {
  uint8_t cmd[3];
  cmd[0] = PN532_COMMAND_INLISTPASSIVETARGET;
  cmd[1] = MAX_SCAN_TARGETS;
  cmd[2] = PN532_MIFARE_ISO14443A;

  if (pn532i2c.writeCommand(cmd, 3)) {
    return 0;
  }

  uint8_t buf[64];
  int16_t len = pn532i2c.readResponse(buf, sizeof(buf), scanTimeoutMs);
  if (len < 0) {
    return 0;
  }

  uint8_t numTargets = buf[0];
  if (numTargets == 0 || numTargets > MAX_SCAN_TARGETS) {
    return 0;
  }

  if (numTargets > maxTags) {
    numTargets = maxTags;
  }

  uint8_t offset = 1;
  uint8_t parsed = 0;

  for (uint8_t t = 0; t < numTargets; t++) {
    if (offset + 5 > (uint8_t)len) break;

    // TgNb(1) + SENS_RES(2) + SEL_RES(1) + NfcIdLen(1)
    uint8_t nfcIdLen = buf[offset + 4];
    offset += 5;

    if (nfcIdLen == 0 || nfcIdLen > UID_MAX_LEN) break;
    if (offset + nfcIdLen > (uint8_t)len) break;

    memcpy(outTags[parsed].uid, &buf[offset], nfcIdLen);
    outTags[parsed].uidLength = nfcIdLen;
    parsed++;

    offset += nfcIdLen;
  }

  return parsed;
}

// --- Setup ---

void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);

  // Give the PN532 enough time to boot
  delay(100);

  // Explicitly initialize the correct I2C bus for this board.
  // NFC_WIRE resolves to Wire on RP2040, Wire1 on RP2350 (see top of file).
  NFC_WIRE.begin();
  NFC_WIRE.setClock(100000);

  // Report which bus we're using — handy when moving between boards.
  Serial.print("OK,I2C_BUS,");
  Serial.println(NFC_WIRE_NAME);

  nfc.begin();

  uint32_t versiondata = nfc.getFirmwareVersion();
  if (!versiondata) {
    Serial.println("ERR,PN532 not found");
    while (1) delay(1000);
  }

  nfc.SAMConfig();
  nfc.setPassiveActivationRetries(MAX_RETRIES);

  for (int i = 0; i < MAX_RECENT_TAGS; i++) {
    recentTags[i].occupied = false;
  }
}

// --- Main loop ---

void loop() {
  // Process any incoming serial commands (non-blocking)
  readSerialCommands();

  // Release all targets before scanning (workaround for MaxTg=2 bug)
  nfc.inRelease(0);

  ScannedTag found[MAX_SCAN_TARGETS];
  uint8_t count = scanPassiveTargets(found, MAX_SCAN_TARGETS);

  if (count > 0) {
    consecutiveEmptyScans = 0;

    if (!tagsPresent) {
      tagsPresent = true;
    }

    for (uint8_t i = 0; i < count; i++) {
      if (found[i].uidLength > UID_MAX_LEN) {
        found[i].uidLength = UID_MAX_LEN;
      }

      if (recordTag(found[i].uid, found[i].uidLength)) {
        Serial.print("TAG_FOUND,");
        Serial.print(millis());
        Serial.print(",");
        printUID(found[i].uid, found[i].uidLength);
        Serial.println();
      }
    }
  } else {
    if (tagsPresent) {
      consecutiveEmptyScans++;
      if (consecutiveEmptyScans >= emptyScansReq) {
        Serial.print("NO_TAG,");
        Serial.println(millis());
        tagsPresent = false;
        consecutiveEmptyScans = 0;
      }
    }
  }
}
