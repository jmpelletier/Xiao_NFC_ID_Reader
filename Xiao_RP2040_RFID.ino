// NFC Multi-Tag Scanner
// Hardware: Seeed Xiao RP2040 + Elechouse PN532 Module V3 (I2C)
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

#define NFC_INTERFACE_I2C
#include <Wire.h>
#include <PN532_I2C.h>
#include <PN532_I2C.cpp>  // Workaround for linker errors (see Seeed examples)
#include <PN532.h>

PN532_I2C pn532i2c(Wire);
PN532 nfc(pn532i2c);

// --- Configuration ---
#define MAX_RECENT_TAGS  8          // Max tags tracked in cooldown list
#define COOLDOWN_MS      2000       // Don't re-announce a tag within this window
#define SCAN_TIMEOUT_MS  150        // How long to wait for tags per scan
#define MAX_RETRIES      2          // PN532 passive activation retries per target
#define UID_MAX_LEN      10         // ISO14443A UIDs can be 4, 7, or 10 bytes
#define MAX_SCAN_TARGETS 2          // PN532 hardware max for InListPassiveTarget
#define EMPTY_SCANS_REQUIRED 4     // Consecutive empty scans before declaring field clear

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
bool tagsPresent = false;            // Whether we believe tags are in the field
uint8_t consecutiveEmptyScans = 0;   // How many scans in a row found nothing

// --- Helper functions ---

// Prints elapsed time since boot as HH:MM:SS.mmm
void printTimestamp() {
  unsigned long ms = millis();
  unsigned long totalSeconds = ms / 1000;
  unsigned long h = totalSeconds / 3600;
  unsigned long m = (totalSeconds % 3600) / 60;
  unsigned long s = totalSeconds % 60;
  unsigned long remainder = ms % 1000;

  if (h < 10) Serial.print("0");
  Serial.print(h);
  Serial.print(":");
  if (m < 10) Serial.print("0");
  Serial.print(m);
  Serial.print(":");
  if (s < 10) Serial.print("0");
  Serial.print(s);
  Serial.print(".");
  if (remainder < 100) Serial.print("0");
  if (remainder < 10) Serial.print("0");
  Serial.print(remainder);
}

void printUID(const uint8_t *uid, uint8_t uidLength) {
  for (uint8_t i = 0; i < uidLength; i++) {
    if (uid[i] < 0x10) Serial.print("0");
    Serial.print(uid[i], HEX);
    if (i < uidLength - 1) Serial.print(":");
  }
}

// Returns the index of this UID in recentTags, or -1 if not found.
int findRecentTag(const uint8_t *uid, uint8_t uidLength) {
  for (int i = 0; i < MAX_RECENT_TAGS; i++) {
    if (!recentTags[i].occupied) continue;
    if (recentTags[i].uidLength != uidLength) continue;
    if (memcmp(recentTags[i].uid, uid, uidLength) == 0) return i;
  }
  return -1;
}

// Record a tag as recently seen. Returns true if this is a new announcement
// (not seen, or cooldown expired), false if suppressed.
bool recordTag(const uint8_t *uid, uint8_t uidLength) {
  unsigned long now = millis();

  int idx = findRecentTag(uid, uidLength);
  if (idx >= 0) {
    if (now - recentTags[idx].lastSeenMs < COOLDOWN_MS) {
      return false;  // Still in cooldown
    }
    recentTags[idx].lastSeenMs = now;
    return true;  // Cooldown expired, re-announce
  }

  // Tag not in list — find a free slot or evict the oldest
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

// --- Multi-tag scan ---
// Sends InListPassiveTarget with MaxTg=2 directly via the I2C interface,
// since the library's readPassiveTargetID hardcodes MaxTg=1.
//
// Response format for ISO14443A (per PN532 User Manual §7.3.5):
//   byte 0:       Number of targets found (0, 1, or 2)
//   For each target:
//     byte:       Target number (1 or 2)
//     2 bytes:    SENS_RES (ATQA)
//     1 byte:     SEL_RES (SAK)
//     1 byte:     NFCID length
//     N bytes:    NFCID (UID)
//
// Returns the number of tags found (0-2). Results stored in outTags[].
uint8_t scanPassiveTargets(ScannedTag outTags[], uint8_t maxTags) {
  uint8_t cmd[3];
  cmd[0] = PN532_COMMAND_INLISTPASSIVETARGET;
  cmd[1] = MAX_SCAN_TARGETS;      // MaxTg = 2
  cmd[2] = PN532_MIFARE_ISO14443A; // 106 kbps Type A

  if (pn532i2c.writeCommand(cmd, 3)) {
    return 0;  // Command failed
  }

  uint8_t buf[64];
  int16_t len = pn532i2c.readResponse(buf, sizeof(buf), SCAN_TIMEOUT_MS);
  if (len < 0) {
    return 0;  // Timeout or error
  }

  uint8_t numTargets = buf[0];
  if (numTargets == 0 || numTargets > MAX_SCAN_TARGETS) {
    return 0;
  }

  // Limit to what caller can accept
  if (numTargets > maxTags) {
    numTargets = maxTags;
  }

  // Parse each target from the response
  uint8_t offset = 1;  // Skip the target count byte
  uint8_t parsed = 0;

  for (uint8_t t = 0; t < numTargets; t++) {
    // Need at least: TgNb(1) + SENS_RES(2) + SEL_RES(1) + NfcIdLen(1) = 5 bytes
    if (offset + 5 > (uint8_t)len) break;

    uint8_t tgNb = buf[offset];       // Target number (not used, just skip)
    (void)tgNb;
    // uint16_t sensRes = (buf[offset+1] << 8) | buf[offset+2];  // ATQA (not needed)
    // uint8_t selRes = buf[offset+3];                            // SAK (not needed)
    uint8_t nfcIdLen = buf[offset + 4];

    offset += 5;

    // Validate UID length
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

  nfc.begin();

  uint32_t versiondata = nfc.getFirmwareVersion();
  if (!versiondata) {
    Serial.println("PN532 not found. Check wiring!");
    while (1) delay(1000);
  }

  Serial.print("PN532 firmware: ");
  Serial.print((versiondata >> 16) & 0xFF, DEC);
  Serial.print(".");
  Serial.println((versiondata >> 8) & 0xFF, DEC);

  nfc.SAMConfig();

  // Limit retries so scans return quickly when no/few tags are present.
  nfc.setPassiveActivationRetries(MAX_RETRIES);

  for (int i = 0; i < MAX_RECENT_TAGS; i++) {
    recentTags[i].occupied = false;
  }

  Serial.println("Scanning for NFC tags...");
}

// --- Main loop ---

void loop() {
  // Release all targets before scanning. This is the workaround for the
  // PN532 firmware bug where MaxTg=2 causes alternating read failures.
  // InRelease resets the internal target list and briefly cycles the RF
  // field, ensuring all tags are in a clean state for anti-collision.
  nfc.inRelease(0);

  ScannedTag found[MAX_SCAN_TARGETS];
  uint8_t count = scanPassiveTargets(found, MAX_SCAN_TARGETS);

  if (count > 0) {
    // Reset empty-scan counter whenever we see anything
    consecutiveEmptyScans = 0;

    if (!tagsPresent) {
      tagsPresent = true;
      // No message here — the individual tag detections below cover it
    }

    for (uint8_t i = 0; i < count; i++) {
      if (found[i].uidLength > UID_MAX_LEN) {
        found[i].uidLength = UID_MAX_LEN;
      }

      bool shouldAnnounce = recordTag(found[i].uid, found[i].uidLength);
      if (shouldAnnounce) {
        Serial.print("[");
        printTimestamp();
        Serial.print("] Tag detected: ");
        printUID(found[i].uid, found[i].uidLength);
        Serial.println();
      }
    }
  } else {
    // No tags found this scan
    if (tagsPresent) {
      consecutiveEmptyScans++;
      if (consecutiveEmptyScans >= EMPTY_SCANS_REQUIRED) {
        Serial.print("[");
        printTimestamp();
        Serial.println("] All tags removed.");
        tagsPresent = false;
        consecutiveEmptyScans = 0;
      }
    }
  }
}
