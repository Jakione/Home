#include "navigation.h"
#include "config.h"
#include <Preferences.h>
#include <math.h>
#include <string.h>

namespace {
    constexpr double EARTH_RADIUS_M = 6371000.0;
    constexpr double DEG_TO_RAD_D   = M_PI / 180.0;
    constexpr double RAD_TO_DEG_D   = 180.0 / M_PI;
}

void Navigation::begin() {
#ifdef SIMULATION
    pinMode(PIN_SIM_COMPASS_ADC, INPUT);
    loadSettings();

    // Start calibrated with a default GPS fix so Wokwi is immediately interactive
    _data.isCalibrated = true;
    _data.hasGpsFix    = true;
    _data.satellites   = 8;
    _data.currentLat   = SIM_DEFAULT_CUR_LAT;
    _data.currentLon   = SIM_DEFAULT_CUR_LON;

    if (_data.targetLat == 0.0 && _data.targetLon == 0.0) {
        _data.targetLat = SIM_DEFAULT_TARGET_LAT;
        _data.targetLon = SIM_DEFAULT_TARGET_LON;
        strncpy(_data.targetName, SIM_DEFAULT_TARGET_NAME, TARGET_NAME_MAX_LEN - 1);
        _data.targetName[TARGET_NAME_MAX_LEN - 1] = '\0';
    }
#else
    // Initialize GPS UART on D6 (TX) and D7 (RX)
    Serial1.begin(GPS_BAUD_RATE, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);

    // Initialize QMC5883L Magnetometer (Wire must already be initialized)
    _compass.init();
    _compass.setSmoothing(5, true);

    loadSettings();
#endif
}

void Navigation::loadSettings() {
    Preferences prefs;
    prefs.begin(NVS_NAMESPACE, true);

    _data.targetLat   = prefs.getDouble(KEY_TARGET_LAT, 0.0);
    _data.targetLon   = prefs.getDouble(KEY_TARGET_LON, 0.0);
    _data.declination = prefs.getFloat(KEY_DECLINATION, 0.0f);

    String savedName = prefs.getString(KEY_TARGET_NAME, "HOME");
    if (savedName.length() == 0) {
        savedName = "HOME";
    }
    strncpy(_data.targetName, savedName.c_str(), TARGET_NAME_MAX_LEN - 1);
    _data.targetName[TARGET_NAME_MAX_LEN - 1] = '\0';

    _calOffsetX       = prefs.getFloat(KEY_CAL_X_OFF, 0.0f);
    _calOffsetY       = prefs.getFloat(KEY_CAL_Y_OFF, 0.0f);
    _data.isCalibrated = prefs.getBool(KEY_CAL_VALID, false);

    prefs.end();
}

void Navigation::saveTarget(double lat, double lon, float declination, const char* name) {
    _data.targetLat   = lat;
    _data.targetLon   = lon;
    _data.declination = declination;

    if (name != nullptr && name[0] != '\0') {
        strncpy(_data.targetName, name, TARGET_NAME_MAX_LEN - 1);
        _data.targetName[TARGET_NAME_MAX_LEN - 1] = '\0';
    }

    Preferences prefs;
    prefs.begin(NVS_NAMESPACE, false);
    prefs.putDouble(KEY_TARGET_LAT, lat);
    prefs.putDouble(KEY_TARGET_LON, lon);
    prefs.putFloat(KEY_DECLINATION, declination);
    prefs.putString(KEY_TARGET_NAME, _data.targetName);
    prefs.end();
}

void Navigation::update() {
#ifndef SIMULATION
    // Drain available NMEA bytes without blocking
    while (Serial1.available() > 0) {
        _gps.encode(Serial1.read());
    }

    if (_gps.location.isValid()) {
        _data.hasGpsFix  = true;
        _data.currentLat = _gps.location.lat();
        _data.currentLon = _gps.location.lng();
    } else {
        _data.hasGpsFix = false;
    }

    _data.satellites = _gps.satellites.isValid() ? _gps.satellites.value() : 0;
#endif

    readCompass();
    computeNavigation();
}

void Navigation::readCompass() {
#ifdef SIMULATION
    int raw = analogRead(PIN_SIM_COMPASS_ADC);
    float headingDeg = (static_cast<float>(raw) * 360.0f) / 4095.0f;
    _data.headingDeg = normalizeAngle360(headingDeg + _data.declination);
#else
    _compass.read();
    float x = static_cast<float>(_compass.getX()) - _calOffsetX;
    float y = static_cast<float>(_compass.getY()) - _calOffsetY;

    // Calculate magnetic heading in degrees [0, 360)
    float headingRad = atan2f(y, x);
    float headingDeg = headingRad * static_cast<float>(RAD_TO_DEG_D);

    // Apply magnetic declination to get True North heading
    _data.headingDeg = normalizeAngle360(headingDeg + _data.declination);
#endif
}

#ifdef SIMULATION
void Navigation::setSimulatedPosition(double lat, double lon) {
    _data.hasGpsFix  = true;
    _data.satellites = 8;
    _data.currentLat = lat;
    _data.currentLon = lon;
    computeNavigation();

    Serial.print("[SIM] GPS position -> ");
    Serial.print(lat, 6);
    Serial.print(", ");
    Serial.print(lon, 6);
    Serial.print(" | Dist: ");
    Serial.print(_data.distanceM, 1);
    Serial.print("m | Bearing: ");
    Serial.print(_data.bearingDeg, 1);
    Serial.println(" deg");
}
#endif

void Navigation::computeNavigation() {
    if (!_data.hasGpsFix) {
        _data.bearingDeg    = 0.0f;
        _data.distanceM     = 0.0;
        _data.arrowAngleDeg = normalizeAngle360(0.0f - _data.headingDeg);
        return;
    }

    _data.distanceM  = haversineDistance(_data.currentLat, _data.currentLon,
                                         _data.targetLat, _data.targetLon);
    _data.bearingDeg = static_cast<float>(calculateBearing(_data.currentLat, _data.currentLon,
                                                           _data.targetLat, _data.targetLon));
    _data.arrowAngleDeg = normalizeAngle360(_data.bearingDeg - _data.headingDeg);
}

void Navigation::startCalibration() {
    _calActive  = true;
    _calStartMs = millis();
    _minX = 32767;  _maxX = -32768;
    _minY = 32767;  _maxY = -32768;
}

bool Navigation::updateCalibration() {
    if (!_calActive) return false;

#ifndef SIMULATION
    _compass.read();
    int16_t x = _compass.getX();
    int16_t y = _compass.getY();

    if (x < _minX) _minX = x;
    if (x > _maxX) _maxX = x;
    if (y < _minY) _minY = y;
    if (y > _maxY) _maxY = y;
#endif

    if ((millis() - _calStartMs) >= CALIBRATION_TIME_MS) {
        _calActive = false;
        _calOffsetX = (_minX + _maxX) / 2.0f;
        _calOffsetY = (_minY + _maxY) / 2.0f;
        _data.isCalibrated = true;

        Preferences prefs;
        prefs.begin(NVS_NAMESPACE, false);
        prefs.putFloat(KEY_CAL_X_OFF, _calOffsetX);
        prefs.putFloat(KEY_CAL_Y_OFF, _calOffsetY);
        prefs.putBool(KEY_CAL_VALID, true);
        prefs.end();

        return false;
    }

    return true;
}

uint8_t Navigation::getCalibrationProgress() const {
    if (!_calActive) return 100;
    uint32_t elapsed = millis() - _calStartMs;
    if (elapsed >= CALIBRATION_TIME_MS) return 100;
    return static_cast<uint8_t>((elapsed * 100UL) / CALIBRATION_TIME_MS);
}

float Navigation::normalizeAngle360(float angle) {
    while (angle < 0.0f)   angle += 360.0f;
    while (angle >= 360.0f) angle -= 360.0f;
    return angle;
}

double Navigation::haversineDistance(double lat1, double lon1, double lat2, double lon2) {
    double dLat = (lat2 - lat1) * DEG_TO_RAD_D;
    double dLon = (lon2 - lon1) * DEG_TO_RAD_D;

    double a = sin(dLat / 2.0) * sin(dLat / 2.0) +
               cos(lat1 * DEG_TO_RAD_D) * cos(lat2 * DEG_TO_RAD_D) *
               sin(dLon / 2.0) * sin(dLon / 2.0);
    double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));
    return EARTH_RADIUS_M * c;
}

double Navigation::calculateBearing(double lat1, double lon1, double lat2, double lon2) {
    double lat1Rad = lat1 * DEG_TO_RAD_D;
    double lat2Rad = lat2 * DEG_TO_RAD_D;
    double dLonRad = (lon2 - lon1) * DEG_TO_RAD_D;

    double y = sin(dLonRad) * cos(lat2Rad);
    double x = cos(lat1Rad) * sin(lat2Rad) -
               sin(lat1Rad) * cos(lat2Rad) * cos(dLonRad);

    double bearingRad = atan2(y, x);
    return normalizeAngle360(static_cast<float>(bearingRad * RAD_TO_DEG_D));
}
