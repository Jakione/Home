#include "serial_portal.h"
#include "config.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

SerialPortal::SerialPortal(Navigation& nav)
    : _nav(nav) {}

void SerialPortal::start() {
    _saved     = false;
    _active    = true;
    _connected = false;
    _startMs   = millis();
    _rxLen     = 0;

    Serial.println("[USB] Setup portal started (115200 baud).");
}

bool SerialPortal::update() {
    if (!_active) return false;

    processSerial();

    if (_saved || (millis() - _startMs) >= PORTAL_TIMEOUT_MS) {
        stop();
        return false;
    }

    return true;
}

void SerialPortal::stop() {
    if (!_active) return;
    _active    = false;
    _connected = false;
    _rxLen     = 0;
    Serial.println("[USB] Setup portal stopped.");
}

bool SerialPortal::pollIncoming() {
    if (_active || !Serial.available()) return false;

    while (Serial.available() > 0) {
        char c = static_cast<char>(Serial.read());
        if (c == '\r') continue;

        if (c == '\n') {
            _rxBuf[_rxLen] = '\0';
            size_t len = _rxLen;
            _rxLen = 0;
            if (len > 0 &&
                (strcmp(_rxBuf, "PING") == 0 ||
                 strcmp(_rxBuf, "GET") == 0 ||
                 strncmp(_rxBuf, "SET ", 4) == 0 ||
                 strcmp(_rxBuf, "EXIT") == 0)) {
                start();
                handleCommand(_rxBuf);
                if (_saved) {
                    stop();
                    return false;
                }
                return _active;
            }
#ifdef SIMULATION
            if (len > 0) {
                char* comma = strchr(_rxBuf, ',');
                if (comma != nullptr) {
                    char* end1 = nullptr;
                    char* end2 = nullptr;
                    double lat = strtod(_rxBuf, &end1);
                    double lon = strtod(comma + 1, &end2);
                    if (end1 != _rxBuf && end2 != (comma + 1) &&
                        isfinite(lat) && isfinite(lon) &&
                        lat >= -90.0 && lat <= 90.0 &&
                        lon >= -180.0 && lon <= 180.0) {
                        _nav.setSimulatedPosition(lat, lon);
                    } else {
                        Serial.println("[SIM] Invalid GPS format. Use: lat,lon (e.g. 44.647,10.925)");
                    }
                }
            }
#endif
        } else if (_rxLen < (RX_BUF_SIZE - 1)) {
            _rxBuf[_rxLen++] = c;
        } else {
            // Buffer overflow: discard current line
            _rxLen = 0;
        }
    }

    return false;
}

uint16_t SerialPortal::getRemainingSeconds() const {
    if (!_active) return 0;
    uint32_t elapsed = millis() - _startMs;
    if (elapsed >= PORTAL_TIMEOUT_MS) return 0;
    return static_cast<uint16_t>((PORTAL_TIMEOUT_MS - elapsed) / 1000UL);
}

bool SerialPortal::isConnected() const {
    return _connected;
}

void SerialPortal::processSerial() {
    while (Serial.available() > 0) {
        char c = static_cast<char>(Serial.read());
        if (c == '\r') continue;

        if (c == '\n') {
            _rxBuf[_rxLen] = '\0';
            if (_rxLen > 0) {
                handleCommand(_rxBuf);
            }
            _rxLen = 0;
            if (_saved || !_active) return;
        } else if (_rxLen < (RX_BUF_SIZE - 1)) {
            _rxBuf[_rxLen++] = c;
        } else {
            _rxLen = 0;
            Serial.println("ERR Line too long");
        }
    }
}

void SerialPortal::handleCommand(const char* line) {
    if (strcmp(line, "PING") == 0) {
        _connected = true;
        _startMs   = millis();
        Serial.println("PONG");
        return;
    }

    if (strcmp(line, "GET") == 0) {
        _connected = true;
        _startMs   = millis();
        sendCurrentData();
        return;
    }

    if (strncmp(line, "SET ", 4) == 0) {
        _connected = true;
        const char* p = line + 4;
        char* end1 = nullptr;
        char* end2 = nullptr;
        char* end3 = nullptr;

        double lat = strtod(p, &end1);
        if (end1 == p || !isfinite(lat) || lat < -90.0 || lat > 90.0) {
            Serial.println("ERR Invalid latitude");
            return;
        }

        double lon = strtod(end1, &end2);
        if (end2 == end1 || !isfinite(lon) || lon < -180.0 || lon > 180.0) {
            Serial.println("ERR Invalid longitude");
            return;
        }

        float decl = 0.0f;
        const char* namePtr = end2;
        double parsedDecl = strtod(end2, &end3);
        if (end3 != end2) {
            if (!isfinite(parsedDecl) || parsedDecl < -180.0 || parsedDecl > 180.0) {
                Serial.println("ERR Invalid declination");
                return;
            }
            decl = static_cast<float>(parsedDecl);
            namePtr = end3;
        }

        // Optional target name after declination: trim leading/trailing spaces
        while (*namePtr == ' ' || *namePtr == '\t') {
            ++namePtr;
        }
        char cleanName[TARGET_NAME_MAX_LEN] = {};
        size_t nameLen = 0;
        while (namePtr[nameLen] != '\0' && nameLen < (TARGET_NAME_MAX_LEN - 1)) {
            char ch = namePtr[nameLen];
            cleanName[nameLen] = (ch >= 32 && ch <= 126) ? ch : ' ';
            ++nameLen;
        }
        while (nameLen > 0 && cleanName[nameLen - 1] == ' ') {
            --nameLen;
        }
        cleanName[nameLen] = '\0';

        _nav.saveTarget(lat, lon, decl, nameLen > 0 ? cleanName : nullptr);
        Serial.println("OK");
        Serial.flush();
        _saved = true;
        return;
    }

    if (strcmp(line, "EXIT") == 0) {
        Serial.println("BYE");
        Serial.flush();
        _saved = true;
        return;
    }

    Serial.println("ERR Unknown command");
}

void SerialPortal::sendCurrentData() const {
    const NavData& d = _nav.getData();
    Serial.print("DATA {\"lat\":");
    Serial.print(d.targetLat, 6);
    Serial.print(",\"lon\":");
    Serial.print(d.targetLon, 6);
    Serial.print(",\"decl\":");
    Serial.print(d.declination, 2);
    Serial.print(",\"name\":\"");
    for (size_t i = 0; d.targetName[i] != '\0'; ++i) {
        char c = d.targetName[i];
        if (c == '"' || c == '\\') {
            Serial.print('\\');
        }
        Serial.print(c);
    }
    Serial.println("\"}");
    Serial.flush();
}
