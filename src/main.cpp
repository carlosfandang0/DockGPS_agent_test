#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Preferences.h>
#include <TFT_eSPI.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

// ============================================================================
// Configuration & Pinout
// ============================================================================

// Display override: -1 = auto-detect via ILI9341 0xD3 ID, 0 = force off, 1 = force on
#ifndef DISPLAY_OVERRIDE
#define DISPLAY_OVERRIDE -1
#endif

static constexpr uint8_t PIN_UM980_A_TX = 17;  // ESP32 TX -> UM980 Port A RX (UART2)
static constexpr uint8_t PIN_UM980_A_RX = 16;  // UM980 Port A TX -> ESP32 RX (UART2)
static constexpr uint8_t PIN_UM980_B_TX = 25;  // ESP32 TX -> UM980 Port B RX (UART1)
static constexpr uint8_t PIN_UM980_B_RX = 26;  // UM980 Port B TX -> ESP32 RX (UART1)

static constexpr uint8_t PIN_BNO_SDA = 32;     // I2C SDA
static constexpr uint8_t PIN_BNO_SCL = 33;     // I2C SCL

static constexpr uint8_t PIN_BOOT_BTN = 0;     // Active LOW, internal pull-up

static constexpr uint32_t CONSOLE_BAUD = 115200;
static constexpr uint32_t UM980_BAUD   = 115200;
static constexpr size_t   UM980_RX_BUF = 4096;

static constexpr uint8_t  ESPNOW_CHANNEL     = 1;
static constexpr uint8_t  ESPNOW_MAGIC       = 0xD6;
static constexpr size_t   ESPNOW_MAX_PAYLOAD = 240;
static constexpr size_t   ESPNOW_MAX_PACKET  = ESPNOW_MAX_PAYLOAD + 2;
static constexpr uint32_t ESPNOW_FLUSH_MS    = 8;
static constexpr uint32_t ESPNOW_TX_TIMEOUT_MS = 250;

static const uint8_t BASE_MAC[6]  = {0x0C, 0xDC, 0x7E, 0xD0, 0x00, 0x01};
static const uint8_t ROVER_MAC[6] = {0x0C, 0xDC, 0x7E, 0xD0, 0x00, 0x02};

static constexpr uint32_t ROLE_BOOT_WINDOW_MS  = 3000;
static constexpr uint32_t COMPASS_RESET_HOLD_MS = 3000;
static constexpr uint32_t RTCM_TIMEOUT_MS      = 5000;
static constexpr uint32_t DISPLAY_INTERVAL_MS  = 500;
static constexpr uint32_t STATUS_INTERVAL_MS   = 1000;
static constexpr uint32_t COMPASS_INTERVAL_MS  = 50;

static constexpr double SPEED_DIST_THRESHOLD_MPS = 0.2;
static constexpr double METERS_PER_NM  = 1852.0;
static constexpr double METERS_PER_MI  = 1609.344;
static constexpr double MPS_TO_MPH     = 2.2369362920544;

// WGS84 ellipsoid constants
static constexpr double WGS84_A  = 6378137.0;
static constexpr double WGS84_F  = 1.0 / 298.257223563;
static constexpr double WGS84_E2 = WGS84_F * (2.0 - WGS84_F);

// NVS keys
static constexpr const char* NVS_NAMESPACE   = "rtk";
static constexpr const char* NVS_KEY_IS_BASE = "is_base";
static constexpr const char* NVS_KEY_CAL_OK  = "bno_cal_ok";
static constexpr const char* NVS_KEY_CAL_DAT = "bno_cal";

// ============================================================================
// State Types & Globals
// ============================================================================

struct GnssFix {
    bool     valid       = false;
    char     posType[24] = "NONE";
    double   latDeg      = 0.0;
    double   lonDeg      = 0.0;
    double   heightMsl   = 0.0;
    double   undulation  = 0.0;
    float    latStd      = 0.0f;
    float    lonStd      = 0.0f;
    int      satsTracked = 0;
    double   speedMps    = 0.0;
    double   distMeters  = 0.0;
    uint32_t lastFixMs   = 0;

    bool     hasPrevPos  = false;
    double   prevLatDeg  = 0.0;
    double   prevLonDeg  = 0.0;
    uint32_t prevPosMs   = 0;
};

struct RelativePos {
    bool   valid    = false;
    double east     = 0.0;
    double north    = 0.0;
    double up       = 0.0;
    double distance = 0.0;
    double bearing  = 0.0;
};

struct BaseEcef {
    bool   valid = false;
    double x     = 0.0;
    double y     = 0.0;
    double z     = 0.0;
    double latRad = 0.0;
    double lonRad = 0.0;
};

struct CompassState {
    bool    present      = false;
    uint8_t address      = 0;
    bool    calSaved     = false;
    bool    headingValid = false;
    bool    awaitRecal   = false;
    uint8_t sysCal       = 0;
    uint8_t gyroCal      = 0;
    uint8_t accelCal     = 0;
    uint8_t magCal       = 0;
    float   headingDeg   = 0.0f;
    float   rollDeg      = 0.0f;
    float   pitchDeg     = 0.0f;
};

struct EspNowRxSlot {
    uint16_t len;
    uint8_t  data[ESPNOW_MAX_PACKET];
};

static Preferences prefs;
static TFT_eSPI    tft = TFT_eSPI();
static bool        displayPresent = false;
static bool        isBase = false;

static GnssFix      gnss;
static RelativePos  relPos;
static BaseEcef     baseEcef;
static CompassState compass;

// Placement-new storage for BNO055 (avoids heap allocation)
static uint8_t bnoStorage[sizeof(Adafruit_BNO055)] __attribute__((aligned(alignof(Adafruit_BNO055))));
static Adafruit_BNO055* bno = nullptr;

// GNSS line buffer (no dynamic strings)
static constexpr size_t GNSS_LINE_MAX = 1200;
static char   gnssLine[GNSS_LINE_MAX];
static size_t gnssLineLen = 0;
static bool   gnssLineOverflow = false;

// Base ESP-NOW TX ring buffer & state
static constexpr size_t TX_BUF_SIZE = 2048;
static uint8_t  txBuf[TX_BUF_SIZE];
static size_t   txHead = 0;
static size_t   txTail = 0;
static uint8_t  txSeq  = 0;
static uint32_t txLastRxByteMs  = 0;
static uint32_t txStartMs       = 0;
static volatile bool     txInFlight   = false;
static volatile uint32_t txSendFail   = 0;
static uint32_t          txPacketsSent = 0;

// Rover ESP-NOW RX lock-free single-producer/single-consumer ring queue
static constexpr size_t RX_QUEUE_SLOTS = 16;
static EspNowRxSlot      rxQueue[RX_QUEUE_SLOTS];
static volatile uint8_t  rxQueueHead = 0;
static volatile uint8_t  rxQueueTail = 0;
static volatile uint32_t rxQueueDrop = 0;

static uint32_t rxPackets    = 0;
static uint32_t rxBytes      = 0;
static uint32_t rxLost       = 0;
static bool     rxSeqInit    = false;
static uint8_t  rxExpectedSeq = 0;
static uint32_t lastRtcmRxMs = 0;

// RTCM3 streaming parser state
static constexpr size_t RTCM_FRAME_MAX = 1030;  // 3 + 1023 + 3
static uint8_t  rtcmBuf[RTCM_FRAME_MAX];
static size_t   rtcmLen = 0;
static size_t   rtcmExpectedLen = 0;
static uint32_t rtcmFramesOk  = 0;
static uint32_t rtcmFramesBad = 0;

// Timers & BOOT hold tracking
static uint32_t lastDisplayMs = 0;
static uint32_t lastStatusMs  = 0;
static uint32_t lastCompassMs = 0;
static bool     bootHoldActive  = false;
static bool     bootHoldHandled = false;
static uint32_t bootHoldStartMs = 0;

// ============================================================================
// Role Storage & Boot Selection
// ============================================================================

static const char* roleLabel() {
    return isBase ? "BASE" : "ROVER";
}

static bool loadRoleFromNvs() {
    return prefs.getBool(NVS_KEY_IS_BASE, false);  // default: rover
}

static void saveRoleToNvs(bool base) {
    prefs.putBool(NVS_KEY_IS_BASE, base);
}

static void showBootRole() {
    Serial.printf("Role: %s (press BOOT within 3s to toggle)\n", roleLabel());
    if (displayPresent) {
        tft.fillScreen(TFT_BLACK);
        tft.setTextDatum(TL_DATUM);
        tft.setTextFont(1);
        tft.setTextSize(2);
        tft.setTextColor(TFT_WHITE, TFT_BLACK);
        tft.setCursor(10, 20);
        tft.printf("Role: %-6s", roleLabel());
        tft.setCursor(10, 50);
        tft.print("BOOT in 3s to toggle");
    }
}

static void handleBootRoleWindow() {
    showBootRole();
    const uint32_t start = millis();
    bool toggled = false;

    while ((millis() - start) < ROLE_BOOT_WINDOW_MS) {
        if (digitalRead(PIN_BOOT_BTN) == LOW) {
            delay(30);
            if (digitalRead(PIN_BOOT_BTN) == LOW) {
                isBase = !isBase;
                saveRoleToNvs(isBase);
                toggled = true;
                Serial.printf("Role toggled -> %s (saved to NVS)\n", roleLabel());
                if (displayPresent) {
                    tft.setTextColor(TFT_GREEN, TFT_BLACK);
                    tft.setCursor(10, 20);
                    tft.printf("Role: %-6s", roleLabel());
                    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
                    tft.setCursor(10, 50);
                    tft.print("Saved. Release BOOT ");
                }
                while (digitalRead(PIN_BOOT_BTN) == LOW) {
                    delay(10);
                }
                break;
            }
        }
        delay(10);
    }

    if (displayPresent && toggled) {
        delay(300);
    }
    if (displayPresent) {
        tft.fillScreen(TFT_BLACK);
    }
}

// ============================================================================
// Geodesy Helpers (WGS84)
// ============================================================================

static void geodeticToEcef(double latRad, double lonRad, double h,
                           double& x, double& y, double& z) {
    const double sinLat = sin(latRad);
    const double cosLat = cos(latRad);
    const double sinLon = sin(lonRad);
    const double cosLon = cos(lonRad);
    const double n = WGS84_A / sqrt(1.0 - WGS84_E2 * sinLat * sinLat);
    x = (n + h) * cosLat * cosLon;
    y = (n + h) * cosLat * sinLon;
    z = (n * (1.0 - WGS84_E2) + h) * sinLat;
}

static void ecefToGeodetic(double x, double y, double z,
                           double& latRad, double& lonRad) {
    lonRad = atan2(y, x);
    const double p = hypot(x, y);
    latRad = atan2(z, p * (1.0 - WGS84_E2));
    for (int i = 0; i < 5; ++i) {
        const double sinLat = sin(latRad);
        const double n = WGS84_A / sqrt(1.0 - WGS84_E2 * sinLat * sinLat);
        latRad = atan2(z + WGS84_E2 * n * sinLat, p);
    }
}

static double horizDistMeters(double lat1Deg, double lon1Deg,
                              double lat2Deg, double lon2Deg) {
    const double degToRad = PI / 180.0;
    const double lat1 = lat1Deg * degToRad;
    const double lat2 = lat2Deg * degToRad;
    const double dLat = (lat2Deg - lat1Deg) * degToRad;
    const double dLon = (lon2Deg - lon1Deg) * degToRad;
    const double a = sin(dLat * 0.5) * sin(dLat * 0.5) +
                     cos(lat1) * cos(lat2) * sin(dLon * 0.5) * sin(dLon * 0.5);
    const double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));
    return 6371000.0 * c;
}

static void updateRelativePosition(uint32_t nowMs) {
    const bool rtcmFresh = (lastRtcmRxMs != 0) && ((nowMs - lastRtcmRxMs) <= RTCM_TIMEOUT_MS);
    if (!baseEcef.valid || !gnss.valid || !rtcmFresh) {
        relPos.valid = false;
        return;
    }

    const double degToRad = PI / 180.0;
    const double roverLatRad = gnss.latDeg * degToRad;
    const double roverLonRad = gnss.lonDeg * degToRad;
    // Brief specifies ellipsoid height = reported height + geoid undulation
    const double roverEllipH = gnss.heightMsl + gnss.undulation;

    double rx = 0.0, ry = 0.0, rz = 0.0;
    geodeticToEcef(roverLatRad, roverLonRad, roverEllipH, rx, ry, rz);

    const double dx = rx - baseEcef.x;
    const double dy = ry - baseEcef.y;
    const double dz = rz - baseEcef.z;

    const double sinLat = sin(baseEcef.latRad);
    const double cosLat = cos(baseEcef.latRad);
    const double sinLon = sin(baseEcef.lonRad);
    const double cosLon = cos(baseEcef.lonRad);

    relPos.east     = -sinLon * dx + cosLon * dy;
    relPos.north    = -sinLat * cosLon * dx - sinLat * sinLon * dy + cosLat * dz;
    relPos.up       =  cosLat * cosLon * dx + cosLat * sinLon * dy + sinLat * dz;
    relPos.distance = hypot(relPos.east, relPos.north);

    // True bearing from the rover towards the base (vector = -east, -north)
    double brg = atan2(-relPos.east, -relPos.north) * (180.0 / PI);
    if (brg < 0.0) {
        brg += 360.0;
    }
    relPos.bearing = brg;
    relPos.valid   = true;
}

// ============================================================================
// Unicore #BESTNAVA Parser & CRC32
// ============================================================================

static uint32_t unicoreCrc32(const char* data, size_t len) {
    uint32_t crc = 0;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint8_t>(data[i]);
        for (int j = 0; j < 8; ++j) {
            if (crc & 1U) {
                crc = (crc >> 1) ^ 0xEDB88320UL;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

static bool isRtkType(const char* posType) {
    return (strncmp(posType, "NARROW_", 7) == 0) ||
           (strncmp(posType, "WIDE_", 5) == 0) ||
           (strncmp(posType, "L1_", 3) == 0) ||
           (strncmp(posType, "RTK_", 4) == 0);
}

static void parseBestNavaLine(char* line, size_t len, uint32_t nowMs) {
    if (len < 12 || line[0] != '#') {
        return;
    }

    char* star = strrchr(line, '*');
    if (!star || static_cast<size_t>(line + len - (star + 1)) < 8) {
        return;
    }

    // Verify Unicore CRC32 over bytes strictly between '#' and '*'
    char* endHex = nullptr;
    const uint32_t expectedCrc = static_cast<uint32_t>(strtoul(star + 1, &endHex, 16));
    if (endHex != star + 9) {
        return;
    }
    const size_t payloadLen = static_cast<size_t>(star - (line + 1));
    if (unicoreCrc32(line + 1, payloadLen) != expectedCrc) {
        return;
    }

    *star = '\0';
    if (strncmp(line, "#BESTNAVA,", 10) != 0) {
        return;
    }

    char* body = strchr(line, ';');
    if (!body) {
        return;
    }
    body++;  // skip ';'

    // Tokenize body fields in place (up to 20 comma-separated fields)
    char* fields[20];
    int fieldCount = 0;
    char* p = body;
    while (fieldCount < 20) {
        fields[fieldCount++] = p;
        char* comma = strchr(p, ',');
        if (!comma) {
            break;
        }
        *comma = '\0';
        p = comma + 1;
    }

    if (fieldCount < 14) {
        return;
    }

    const char* solStatus = fields[0];
    const char* posType   = fields[1];

    if (strcmp(solStatus, "SOL_COMPUTED") != 0 || strcmp(posType, "NONE") == 0) {
        gnss.valid = false;
        strncpy(gnss.posType, posType, sizeof(gnss.posType) - 1);
        gnss.posType[sizeof(gnss.posType) - 1] = '\0';
        return;
    }

    const double latDeg      = strtod(fields[2], nullptr);
    const double lonDeg      = strtod(fields[3], nullptr);
    const double heightMsl   = strtod(fields[4], nullptr);
    const double undulation  = strtod(fields[5], nullptr);
    const float  latStd      = strtof(fields[7], nullptr);
    const float  lonStd      = strtof(fields[8], nullptr);
    const int    satsTracked = atoi(fields[13]);

    // Standard BESTNAVA has no horizontal speed field; derive from position deltas
    double speedMps = 0.0;
    if (gnss.hasPrevPos) {
        const uint32_t dtMs = nowMs - gnss.prevPosMs;
        if (dtMs >= 200 && dtMs <= 5000) {
            const double d = horizDistMeters(gnss.prevLatDeg, gnss.prevLonDeg, latDeg, lonDeg);
            const double dt = dtMs * 0.001;
            speedMps = d / dt;
            if (speedMps >= SPEED_DIST_THRESHOLD_MPS && speedMps < 100.0) {
                gnss.distMeters += d;
            }
        }
    }

    gnss.prevLatDeg  = latDeg;
    gnss.prevLonDeg  = lonDeg;
    gnss.prevPosMs   = nowMs;
    gnss.hasPrevPos  = true;

    gnss.valid       = true;
    strncpy(gnss.posType, posType, sizeof(gnss.posType) - 1);
    gnss.posType[sizeof(gnss.posType) - 1] = '\0';
    gnss.latDeg      = latDeg;
    gnss.lonDeg      = lonDeg;
    gnss.heightMsl   = heightMsl;
    gnss.undulation  = undulation;
    gnss.latStd      = latStd;
    gnss.lonStd      = lonStd;
    gnss.satsTracked = satsTracked;
    gnss.speedMps    = speedMps;
    gnss.lastFixMs   = nowMs;
}

static void pollUm980PortA(uint32_t nowMs) {
    while (Serial2.available() > 0) {
        const char c = static_cast<char>(Serial2.read());
        if (c == '\r') {
            continue;
        }
        if (c == '\n') {
            if (!gnssLineOverflow && gnssLineLen > 0) {
                gnssLine[gnssLineLen] = '\0';
                parseBestNavaLine(gnssLine, gnssLineLen, nowMs);
            }
            gnssLineLen = 0;
            gnssLineOverflow = false;
            continue;
        }
        if (c == '#') {
            // Resync cleanly at start of a new Unicore sentence
            gnssLineLen = 0;
            gnssLineOverflow = false;
        }
        if (!gnssLineOverflow) {
            if (gnssLineLen < GNSS_LINE_MAX - 1) {
                gnssLine[gnssLineLen++] = c;
            } else {
                gnssLineOverflow = true;
            }
        }
    }
}

// ============================================================================
// UM980 Configuration
// ============================================================================

static void sendUm980Cmd(HardwareSerial& port, const char* cmd) {
    port.print(cmd);
    port.print("\r\n");
    delay(60);
}

static void drainSerial(HardwareSerial& port) {
    while (port.available() > 0) {
        port.read();
    }
}

static void configureUm980() {
    Serial.println("Configuring UM980...");

    // Common commands on Port A
    sendUm980Cmd(Serial2, "VERSION");
    sendUm980Cmd(Serial2, "config signalgroup 2");
    sendUm980Cmd(Serial2, "CONFIG SBAS ENABLE AUTO");

    if (isBase) {
        sendUm980Cmd(Serial2, "mode base time 60");
        // RTCM output logs go on Port B
        sendUm980Cmd(Serial1, "RTCM1005 1");
        sendUm980Cmd(Serial1, "RTCM1074 1");
        sendUm980Cmd(Serial1, "RTCM1084 1");
        sendUm980Cmd(Serial1, "RTCM1094 1");
        sendUm980Cmd(Serial1, "RTCM1124 1");
        sendUm980Cmd(Serial1, "RTCM1033 10");
    } else {
        sendUm980Cmd(Serial2, "mode rover");
    }

    // Start 1 Hz position log after ~3 s
    delay(3000);
    sendUm980Cmd(Serial2, "bestnava 1");

    // Discard any command acknowledgements left on Port B
    delay(100);
    drainSerial(Serial1);

    Serial.println("UM980 configuration sent.");
}

// ============================================================================
// RTCM3 CRC-24Q Parser & 1005/1006 Base Position Extractor
// ============================================================================

static uint32_t rtcmCrc24q(const uint8_t* data, size_t len) {
    uint32_t crc = 0;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]) << 16;
        for (int b = 0; b < 8; ++b) {
            crc <<= 1;
            if (crc & 0x1000000UL) {
                crc ^= 0x1864CFBUL;
            }
        }
    }
    return crc & 0xFFFFFFUL;
}

static uint64_t getBitsUnsigned(const uint8_t* buf, size_t bitOffset, size_t bitCount) {
    uint64_t val = 0;
    for (size_t i = 0; i < bitCount; ++i) {
        const size_t pos = bitOffset + i;
        val = (val << 1) | ((buf[pos >> 3] >> (7 - (pos & 7))) & 1U);
    }
    return val;
}

static int64_t getBitsSigned(const uint8_t* buf, size_t bitOffset, size_t bitCount) {
    uint64_t val = getBitsUnsigned(buf, bitOffset, bitCount);
    const uint64_t signBit = 1ULL << (bitCount - 1);
    if (val & signBit) {
        val |= ~((1ULL << bitCount) - 1);
    }
    return static_cast<int64_t>(val);
}

static void parseRtcmFrame(const uint8_t* frame, size_t payloadLen) {
    const uint8_t* payload = frame + 3;
    if (payloadLen < 2) {
        return;
    }
    const uint16_t msgType = static_cast<uint16_t>(getBitsUnsigned(payload, 0, 12));
    if ((msgType == 1005 && payloadLen >= 19) || (msgType == 1006 && payloadLen >= 21)) {
        // 38-bit signed ARP ECEF coordinates in 0.1 mm units
        const int64_t xRaw = getBitsSigned(payload, 34, 38);
        const int64_t yRaw = getBitsSigned(payload, 74, 38);
        const int64_t zRaw = getBitsSigned(payload, 114, 38);

        baseEcef.x = static_cast<double>(xRaw) * 0.0001;
        baseEcef.y = static_cast<double>(yRaw) * 0.0001;
        baseEcef.z = static_cast<double>(zRaw) * 0.0001;
        ecefToGeodetic(baseEcef.x, baseEcef.y, baseEcef.z, baseEcef.latRad, baseEcef.lonRad);
        baseEcef.valid = true;
    }
}

static void feedRtcmByte(uint8_t byte) {
    if (rtcmLen == 0) {
        if (byte == 0xD3) {
            rtcmBuf[rtcmLen++] = byte;
            rtcmExpectedLen = 0;
        }
        return;
    }

    rtcmBuf[rtcmLen++] = byte;

    if (rtcmLen == 3) {
        if ((rtcmBuf[1] & 0xFC) != 0) {
            // Reserved bits must be zero; resync
            rtcmLen = 0;
            rtcmExpectedLen = 0;
            if (byte == 0xD3) {
                rtcmBuf[rtcmLen++] = byte;
            }
            return;
        }
        const size_t payloadLen = ((static_cast<size_t>(rtcmBuf[1] & 0x03)) << 8) | rtcmBuf[2];
        rtcmExpectedLen = 3 + payloadLen + 3;
        if (rtcmExpectedLen > RTCM_FRAME_MAX) {
            rtcmLen = 0;
            rtcmExpectedLen = 0;
        }
        return;
    }

    if (rtcmExpectedLen > 0 && rtcmLen == rtcmExpectedLen) {
        const size_t bodyLen = rtcmExpectedLen - 3;
        const uint32_t calcCrc = rtcmCrc24q(rtcmBuf, bodyLen);
        const uint32_t frameCrc = (static_cast<uint32_t>(rtcmBuf[bodyLen]) << 16) |
                                  (static_cast<uint32_t>(rtcmBuf[bodyLen + 1]) << 8) |
                                  static_cast<uint32_t>(rtcmBuf[bodyLen + 2]);
        if (calcCrc == frameCrc) {
            rtcmFramesOk++;
            parseRtcmFrame(rtcmBuf, bodyLen - 3);
        } else {
            rtcmFramesBad++;
        }
        rtcmLen = 0;
        rtcmExpectedLen = 0;
    }
}

// ============================================================================
// ESP-NOW RTCM Link
// ============================================================================

static void onEspNowSend(const uint8_t* /*macAddr*/, esp_now_send_status_t status) {
    if (status != ESP_NOW_SEND_SUCCESS) {
        txSendFail = txSendFail + 1;
    }
    txInFlight = false;
}

static void onEspNowRecv(const uint8_t* macAddr, const uint8_t* data, int len) {
    if (isBase || !macAddr || !data) {
        return;
    }
    if (memcmp(macAddr, BASE_MAC, 6) != 0) {
        return;
    }
    if (len < 3 || len > static_cast<int>(ESPNOW_MAX_PACKET)) {
        return;
    }
    if (data[0] != ESPNOW_MAGIC) {
        return;
    }

    const uint8_t head = rxQueueHead;
    const uint8_t next = static_cast<uint8_t>((head + 1) % RX_QUEUE_SLOTS);
    if (next == rxQueueTail) {
        rxQueueDrop = rxQueueDrop + 1;
        return;
    }

    rxQueue[head].len = static_cast<uint16_t>(len);
    memcpy(rxQueue[head].data, data, static_cast<size_t>(len));
    rxQueueHead = next;
}

static void initEspNow() {
    WiFi.mode(WIFI_STA);
    WiFi.disconnect(false, true);

    const uint8_t* selfMac = isBase ? BASE_MAC : ROVER_MAC;
    esp_err_t err = esp_wifi_set_mac(WIFI_IF_STA, selfMac);
    if (err != ESP_OK) {
        Serial.printf("esp_wifi_set_mac failed: %d\n", static_cast<int>(err));
    }

    err = esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_LR);
    if (err != ESP_OK) {
        Serial.printf("esp_wifi_set_protocol(LR) failed: %d\n", static_cast<int>(err));
    }

    err = esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
    if (err != ESP_OK) {
        Serial.printf("esp_wifi_set_channel failed: %d\n", static_cast<int>(err));
    }

    err = esp_now_init();
    if (err != ESP_OK) {
        Serial.printf("esp_now_init failed: %d\n", static_cast<int>(err));
        return;
    }

    if (isBase) {
        esp_now_register_send_cb(onEspNowSend);
        esp_now_peer_info_t peer{};
        memcpy(peer.peer_addr, ROVER_MAC, 6);
        peer.channel = ESPNOW_CHANNEL;
        peer.encrypt = false;
        peer.ifidx   = WIFI_IF_STA;
        err = esp_now_add_peer(&peer);
        if (err != ESP_OK) {
            Serial.printf("esp_now_add_peer failed: %d\n", static_cast<int>(err));
        }
    } else {
        esp_now_register_recv_cb(onEspNowRecv);
    }

    Serial.printf("ESP-NOW ready: %s ch=%u LR MAC=%02X:%02X:%02X:%02X:%02X:%02X\n",
                  roleLabel(), ESPNOW_CHANNEL,
                  selfMac[0], selfMac[1], selfMac[2], selfMac[3], selfMac[4], selfMac[5]);
}

static size_t txBuffered() {
    if (txHead >= txTail) {
        return txHead - txTail;
    }
    return TX_BUF_SIZE - txTail + txHead;
}

static void pollBaseRtcmTx(uint32_t nowMs) {
    while (Serial1.available() > 0) {
        const int b = Serial1.read();
        if (b < 0) {
            break;
        }
        const size_t next = (txHead + 1) % TX_BUF_SIZE;
        if (next != txTail) {
            txBuf[txHead] = static_cast<uint8_t>(b);
            txHead = next;
        }
        txLastRxByteMs = nowMs;
    }

    // Safety release if send callback never fires
    if (txInFlight && (nowMs - txStartMs) > ESPNOW_TX_TIMEOUT_MS) {
        txInFlight = false;
        txSendFail = txSendFail + 1;
    }

    if (txInFlight) {
        return;
    }

    const size_t avail = txBuffered();
    if (avail == 0) {
        return;
    }

    const bool full = (avail >= ESPNOW_MAX_PAYLOAD);
    const bool idle = ((nowMs - txLastRxByteMs) >= ESPNOW_FLUSH_MS);
    if (!full && !idle) {
        return;
    }

    const size_t chunk = (avail > ESPNOW_MAX_PAYLOAD) ? ESPNOW_MAX_PAYLOAD : avail;
    static uint8_t pkt[ESPNOW_MAX_PACKET];
    pkt[0] = ESPNOW_MAGIC;
    pkt[1] = txSeq++;
    for (size_t i = 0; i < chunk; ++i) {
        pkt[2 + i] = txBuf[txTail];
        txTail = (txTail + 1) % TX_BUF_SIZE;
    }

    txInFlight = true;
    txStartMs  = nowMs;
    const esp_err_t err = esp_now_send(ROVER_MAC, pkt, chunk + 2);
    if (err == ESP_OK) {
        txPacketsSent++;
    } else {
        txInFlight = false;
        txSendFail = txSendFail + 1;
    }
}

static void pollRoverRtcmRx(uint32_t nowMs) {
    // Discard any unexpected bytes arriving from UM980 Port B on the rover
    drainSerial(Serial1);

    while (rxQueueTail != rxQueueHead) {
        const uint8_t tail = rxQueueTail;
        const uint16_t len = rxQueue[tail].len;
        const uint8_t* pkt = rxQueue[tail].data;

        const uint8_t seq = pkt[1];
        if (!rxSeqInit) {
            rxSeqInit = true;
            rxExpectedSeq = static_cast<uint8_t>(seq + 1);
        } else {
            const uint8_t gap = static_cast<uint8_t>(seq - rxExpectedSeq);
            if (gap > 0 && gap < 200) {
                rxLost += gap;
            }
            if (gap < 200) {
                rxExpectedSeq = static_cast<uint8_t>(seq + 1);
            }
        }

        const uint8_t* rtcmData = pkt + 2;
        const size_t   rtcmSize = static_cast<size_t>(len - 2);

        rxPackets++;
        rxBytes += static_cast<uint32_t>(rtcmSize);
        lastRtcmRxMs = nowMs;

        // Forward raw RTCM bytes straight to UM980 Port B, and validate CRC-24Q in parallel
        Serial1.write(rtcmData, rtcmSize);
        for (size_t i = 0; i < rtcmSize; ++i) {
            feedRtcmByte(rtcmData[i]);
        }

        rxQueueTail = static_cast<uint8_t>((tail + 1) % RX_QUEUE_SLOTS);
    }
}

// ============================================================================
// Compass (BNO055 on I2C GPIO 32/33)
// ============================================================================

static void recoverI2cBus() {
    pinMode(PIN_BNO_SDA, INPUT_PULLUP);
    pinMode(PIN_BNO_SCL, OUTPUT_OPEN_DRAIN);
    digitalWrite(PIN_BNO_SCL, HIGH);
    delayMicroseconds(10);

    // Clock SCL 9 times to release any stuck slave holding SDA low
    for (int i = 0; i < 9; ++i) {
        digitalWrite(PIN_BNO_SCL, LOW);
        delayMicroseconds(10);
        digitalWrite(PIN_BNO_SCL, HIGH);
        delayMicroseconds(10);
    }

    // Generate STOP condition (SDA low -> high while SCL is high)
    pinMode(PIN_BNO_SDA, OUTPUT_OPEN_DRAIN);
    digitalWrite(PIN_BNO_SDA, LOW);
    delayMicroseconds(10);
    digitalWrite(PIN_BNO_SCL, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_BNO_SDA, HIGH);
    delayMicroseconds(10);
}

static bool probeI2cAddr(uint8_t addr) {
    Wire.beginTransmission(addr);
    return (Wire.endTransmission() == 0);
}

static bool loadCompassOffsets(adafruit_bno055_offsets_t& offsets) {
    if (!prefs.getBool(NVS_KEY_CAL_OK, false)) {
        return false;
    }
    const size_t n = prefs.getBytes(NVS_KEY_CAL_DAT, &offsets, sizeof(offsets));
    return (n == sizeof(offsets));
}

static void saveCompassOffsets(const adafruit_bno055_offsets_t& offsets) {
    prefs.putBytes(NVS_KEY_CAL_DAT, &offsets, sizeof(offsets));
    prefs.putBool(NVS_KEY_CAL_OK, true);
}

static void eraseCompassOffsets() {
    prefs.putBool(NVS_KEY_CAL_OK, false);
    prefs.remove(NVS_KEY_CAL_DAT);
}

static void startBnoWithOffsets(const adafruit_bno055_offsets_t* offsets) {
    if (!bno) {
        return;
    }
    bno->begin(OPERATION_MODE_NDOF);
    delay(25);
    if (offsets) {
        // Load stored offsets FIRST, then enable external crystal (required by brief)
        bno->setSensorOffsets(*offsets);
        delay(20);
    }
    bno->setExtCrystalUse(true);
    delay(20);
}

static void initCompass() {
    recoverI2cBus();
    Wire.begin(PIN_BNO_SDA, PIN_BNO_SCL);
    Wire.setTimeOut(50);

    uint8_t addr = 0;
    if (probeI2cAddr(0x28)) {
        addr = 0x28;
    } else if (probeI2cAddr(0x29)) {
        addr = 0x29;
    }

    if (addr == 0) {
        compass.present = false;
        Serial.println("Compass: BNO055 not found on 0x28/0x29");
        return;
    }

    compass.address = addr;
    bno = new (bnoStorage) Adafruit_BNO055(55, addr, &Wire);
    if (!bno->begin(OPERATION_MODE_NDOF)) {
        compass.present = false;
        Serial.printf("Compass: BNO055 at 0x%02X failed to init\n", addr);
        return;
    }

    compass.present = true;
    adafruit_bno055_offsets_t offsets{};
    if (loadCompassOffsets(offsets)) {
        // Load stored offsets FIRST, then enable external crystal (required by brief)
        bno->setSensorOffsets(offsets);
        delay(20);
        bno->setExtCrystalUse(true);
        delay(20);
        compass.calSaved     = true;
        compass.headingValid = true;
        compass.awaitRecal   = false;
        Serial.printf("Compass: BNO055 at 0x%02X ready with stored offsets\n", addr);
    } else {
        bno->setExtCrystalUse(true);
        delay(20);
        compass.calSaved     = false;
        compass.headingValid = false;
        compass.awaitRecal   = false;
        Serial.printf("Compass: BNO055 at 0x%02X awaiting calibration\n", addr);
    }
}

static void pollCompass(uint32_t nowMs) {
    if (!compass.present || !bno) {
        return;
    }
    if ((nowMs - lastCompassMs) < COMPASS_INTERVAL_MS) {
        return;
    }
    lastCompassMs = nowMs;

    uint8_t sys = 0, gyro = 0, accel = 0, mag = 0;
    bno->getCalibration(&sys, &gyro, &accel, &mag);
    compass.sysCal   = sys;
    compass.gyroCal  = gyro;
    compass.accelCal = accel;
    compass.magCal   = mag;

    const bool fullyCal = (sys == 3 && gyro == 3 && accel == 3 && mag == 3);

    if (!compass.calSaved) {
        if (fullyCal) {
            adafruit_bno055_offsets_t offsets{};
            if (bno->getSensorOffsets(offsets)) {
                saveCompassOffsets(offsets);
                startBnoWithOffsets(&offsets);
                compass.calSaved     = true;
                compass.awaitRecal   = true;
                compass.headingValid = false;
                Serial.println("Compass: offsets saved, re-initialised; awaiting recalibration");
            }
        }
    } else if (compass.awaitRecal) {
        if (fullyCal) {
            compass.awaitRecal   = false;
            compass.headingValid = true;
            Serial.println("Compass: recalibration passed, heading active");
        }
    }

    if (compass.headingValid) {
        const imu::Vector<3> euler = bno->getVector(Adafruit_BNO055::VECTOR_EULER);
        compass.headingDeg = static_cast<float>(euler.x());
        compass.rollDeg    = static_cast<float>(euler.y());
        compass.pitchDeg   = static_cast<float>(euler.z());
    }
}

static void pollBootHoldForCompassReset(uint32_t nowMs) {
    if (digitalRead(PIN_BOOT_BTN) == LOW) {
        if (!bootHoldActive) {
            bootHoldActive  = true;
            bootHoldHandled = false;
            bootHoldStartMs = nowMs;
        } else if (!bootHoldHandled && (nowMs - bootHoldStartMs) >= COMPASS_RESET_HOLD_MS) {
            bootHoldHandled = true;
            if (compass.present && bno) {
                eraseCompassOffsets();
                startBnoWithOffsets(nullptr);
                compass.calSaved     = false;
                compass.headingValid = false;
                compass.awaitRecal   = false;
                Serial.println("Compass: offsets erased by BOOT hold, recalibrating");
            }
        }
    } else {
        bootHoldActive  = false;
        bootHoldHandled = false;
    }
}

// ============================================================================
// Optional ILI9341 Display
// ============================================================================

static bool detectDisplay() {
#if DISPLAY_OVERRIDE == 0
    Serial.println("Display: forced OFF by DISPLAY_OVERRIDE");
    return false;
#elif DISPLAY_OVERRIDE == 1
    tft.init();
    tft.setRotation(1);
    tft.fillScreen(TFT_BLACK);
    Serial.println("Display: forced ON by DISPLAY_OVERRIDE");
    return true;
#else
    tft.init();
    uint8_t idBytes[4] = {0, 0, 0, 0};
    for (uint8_t i = 0; i < 4; ++i) {
        idBytes[i] = tft.readcommand8(0xD3, i);
    }

    Serial.printf("Display 0xD3 raw ID: %02X %02X %02X %02X\n",
                  idBytes[0], idBytes[1], idBytes[2], idBytes[3]);

    bool found = false;
    for (int i = 0; i < 3; ++i) {
        if (idBytes[i] == 0x93 && idBytes[i + 1] == 0x41) {
            found = true;
            break;
        }
    }
    if (found) {
        tft.setRotation(1);  // Landscape 320x240
        tft.fillScreen(TFT_BLACK);
        Serial.println("Display: ILI9341 detected");
    } else {
        Serial.println("Display: not detected, running headless");
    }
    return found;
#endif
}

static void drawRowText(int y, const char* text, uint16_t color, int widthChars = 25) {
    char padded[32];
    if (widthChars > 31) {
        widthChars = 31;
    }
    size_t len = strlen(text);
    if (len > static_cast<size_t>(widthChars)) {
        len = static_cast<size_t>(widthChars);
    }
    memcpy(padded, text, len);
    for (size_t i = len; i < static_cast<size_t>(widthChars); ++i) {
        padded[i] = ' ';
    }
    padded[widthChars] = '\0';

    tft.setTextFont(1);
    tft.setTextSize(2);
    tft.setTextColor(color, TFT_BLACK);
    tft.setCursor(10, y);
    tft.print(padded);
}

static void drawLargeValue(int y, const char* text, uint16_t color) {
    tft.setTextFont(4);
    tft.setTextSize(1);
    tft.setTextPadding(300);
    tft.setTextColor(color, TFT_BLACK);
    tft.drawString(text, 10, y);
    tft.setTextPadding(0);
}

static void updateDisplay(uint32_t nowMs) {
    if (!displayPresent) {
        return;
    }

    char buf[40];

    // Rows 1-2: Latitude and longitude (8 decimals)
    if (gnss.valid) {
        snprintf(buf, sizeof(buf), "Lat:%12.8f", gnss.latDeg);
        drawRowText(8, buf, TFT_WHITE);
        snprintf(buf, sizeof(buf), "Lon:%12.8f", gnss.lonDeg);
        drawRowText(28, buf, TFT_WHITE);
    } else {
        drawRowText(8,  "Lat: --", TFT_DARKGREY);
        drawRowText(28, "Lon: --", TFT_DARKGREY);
    }

    // Row 3: Role and position type (green when an RTK type)
    snprintf(buf, sizeof(buf), "%s %s", roleLabel(), gnss.posType);
    const uint16_t posColor = isRtkType(gnss.posType) ? TFT_GREEN : TFT_YELLOW;
    drawRowText(48, buf, posColor);

    // Row 4: Satellites and lat/lon standard deviations
    snprintf(buf, sizeof(buf), "S:%d SD:%.2f,%.2fm", gnss.satsTracked, gnss.latStd, gnss.lonStd);
    drawRowText(68, buf, TFT_WHITE);

    // Row 5: Compass heading/pitch/roll, calibration status, or "no compass"
    if (!compass.present) {
        drawRowText(88, "no compass", TFT_DARKGREY);
    } else if (!compass.headingValid) {
        snprintf(buf, sizeof(buf), "Cal S:%u G:%u A:%u M:%u",
                 compass.sysCal, compass.gyroCal, compass.accelCal, compass.magCal);
        drawRowText(88, buf, TFT_YELLOW);
    } else {
        snprintf(buf, sizeof(buf), "H:%.0f P:%+.1f R:%+.1f",
                 compass.headingDeg, compass.pitchDeg, compass.rollDeg);
        drawRowText(88, buf, TFT_CYAN);
    }

    if (!isBase) {
        // Rover rows
        if (lastRtcmRxMs == 0) {
            drawRowText(114, "No RTCM from base", TFT_RED);
        } else {
            const float ageSec = (nowMs - lastRtcmRxMs) * 0.001f;
            snprintf(buf, sizeof(buf), "RTCM:%.1fs L:%lu",
                     ageSec, static_cast<unsigned long>(rxLost));
            drawRowText(114, buf, (ageSec > 5.0f) ? TFT_RED : TFT_WHITE);
        }

        if (relPos.valid) {
            snprintf(buf, sizeof(buf), "E:%+.3fm N:%+.3fm", relPos.east, relPos.north);
            drawRowText(134, buf, TFT_WHITE);
            snprintf(buf, sizeof(buf), "U:%+.2fm B:%.1f", relPos.up, relPos.bearing);
            drawRowText(154, buf, TFT_WHITE);

            if (relPos.distance < 10.0) {
                snprintf(buf, sizeof(buf), "%.3f m", relPos.distance);
            } else {
                snprintf(buf, sizeof(buf), "%.2f m", relPos.distance);
            }
            const uint16_t distColor = (strcmp(gnss.posType, "NARROW_INT") == 0) ? TFT_GREEN : TFT_ORANGE;
            drawLargeValue(184, buf, distColor);
        } else {
            drawRowText(134, "E:-- N:--", TFT_DARKGREY);
            drawRowText(154, "U:-- B:--", TFT_DARKGREY);
            drawLargeValue(184, "-- m", TFT_ORANGE);
        }
    } else {
        // Base rows
        snprintf(buf, sizeof(buf), "TX:%lu F:%lu",
                 static_cast<unsigned long>(txPacketsSent),
                 static_cast<unsigned long>(txSendFail));
        drawRowText(114, buf, TFT_WHITE);

        snprintf(buf, sizeof(buf), "Spd:%.2fm/s", gnss.speedMps);
        drawRowText(134, buf, TFT_WHITE);

        snprintf(buf, sizeof(buf), "%.2fnm %.2fmi",
                 gnss.distMeters / METERS_PER_NM,
                 gnss.distMeters / METERS_PER_MI);
        drawRowText(154, buf, TFT_WHITE);

        snprintf(buf, sizeof(buf), "%.1f mph", gnss.speedMps * MPS_TO_MPH);
        drawLargeValue(184, buf, TFT_WHITE);
    }
}

// ============================================================================
// Headless Status Line (1 Hz)
// ============================================================================

static void printStatusLine() {
    if (isBase) {
        Serial.printf("%s | %s | S:%d | TX:%lu fail:%lu\n",
                      roleLabel(), gnss.posType, gnss.satsTracked,
                      static_cast<unsigned long>(txPacketsSent),
                      static_cast<unsigned long>(txSendFail));
    } else {
        if (relPos.valid) {
            Serial.printf("%s | %s | S:%d | RX:%lu %luB lost:%lu RTCM ok:%lu bad:%lu | E:%.3f N:%.3f U:%.3f D:%.3f B:%.1f\n",
                          roleLabel(), gnss.posType, gnss.satsTracked,
                          static_cast<unsigned long>(rxPackets),
                          static_cast<unsigned long>(rxBytes),
                          static_cast<unsigned long>(rxLost),
                          static_cast<unsigned long>(rtcmFramesOk),
                          static_cast<unsigned long>(rtcmFramesBad),
                          relPos.east, relPos.north, relPos.up,
                          relPos.distance, relPos.bearing);
        } else {
            Serial.printf("%s | %s | S:%d | RX:%lu %luB lost:%lu RTCM ok:%lu bad:%lu | E:-- N:-- U:-- D:-- B:--\n",
                          roleLabel(), gnss.posType, gnss.satsTracked,
                          static_cast<unsigned long>(rxPackets),
                          static_cast<unsigned long>(rxBytes),
                          static_cast<unsigned long>(rxLost),
                          static_cast<unsigned long>(rtcmFramesOk),
                          static_cast<unsigned long>(rtcmFramesBad));
        }
    }
}

// ============================================================================
// Arduino Setup & Loop
// ============================================================================

void setup() {
    Serial.begin(CONSOLE_BAUD);
    delay(200);
    Serial.println("\n=== RTK Base/Rover Boot ===");

    pinMode(PIN_BOOT_BTN, INPUT_PULLUP);
    prefs.begin(NVS_NAMESPACE, false);
    isBase = loadRoleFromNvs();

    displayPresent = detectDisplay();
    handleBootRoleWindow();

    // Enlarge UART RX buffers BEFORE begin() (per brief section 4.4a)
    Serial2.setRxBufferSize(UM980_RX_BUF);
    Serial2.begin(UM980_BAUD, SERIAL_8N1, PIN_UM980_A_RX, PIN_UM980_A_TX);

    Serial1.setRxBufferSize(UM980_RX_BUF);
    Serial1.begin(UM980_BAUD, SERIAL_8N1, PIN_UM980_B_RX, PIN_UM980_B_TX);

    configureUm980();
    initEspNow();
    initCompass();

    const uint32_t now = millis();
    lastDisplayMs = now;
    lastStatusMs  = now;
    lastCompassMs = now;
}

void loop() {
    const uint32_t now = millis();

    pollUm980PortA(now);

    if (isBase) {
        pollBaseRtcmTx(now);
    } else {
        pollRoverRtcmRx(now);
        updateRelativePosition(now);
    }

    pollBootHoldForCompassReset(now);
    pollCompass(now);

    if ((now - lastDisplayMs) >= DISPLAY_INTERVAL_MS) {
        lastDisplayMs = now;
        updateDisplay(now);
    }

    if ((now - lastStatusMs) >= STATUS_INTERVAL_MS) {
        lastStatusMs = now;
        printStatusLine();
    }
}
