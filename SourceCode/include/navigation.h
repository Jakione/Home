#pragma once

#include <Arduino.h>
#include <TinyGPSPlus.h>
#include <QMC5883LCompass.h>
#include "config.h"

struct NavData {
    bool     hasGpsFix     = false;
    uint32_t satellites    = 0;
    double   currentLat    = 0.0;
    double   currentLon    = 0.0;

    double   targetLat     = 0.0;
    double   targetLon     = 0.0;
    float    declination   = 0.0f;
    char     targetName[TARGET_NAME_MAX_LEN] = "HOME";

    float    headingDeg    = 0.0f;  // True north heading [0, 360)
    float    bearingDeg    = 0.0f;  // Bearing to target [0, 360)
    float    arrowAngleDeg = 0.0f;  // Relative angle: bearing - heading
    double   distanceM     = 0.0;   // Distance to target in meters

    bool     isCalibrated  = false;
};

class Navigation {
public:
    void begin();
    void update();  // Non-blocking: reads GPS UART & magnetometer

    // Target & Declination NVS persistence
    void loadSettings();
    void saveTarget(double lat, double lon, float declination, const char* name = nullptr);

    // 2D Hard-iron Magnetometer Calibration (non-blocking)
    void startCalibration();
    bool updateCalibration();  // Returns true while calibration is in progress
    uint8_t getCalibrationProgress() const;

    const NavData& getData() const { return _data; }

#ifdef SIMULATION
    void setSimulatedPosition(double lat, double lon);
#endif

private:
    TinyGPSPlus    _gps;
    QMC5883LCompass _compass;
    NavData        _data;

    // Hard-iron calibration offsets
    float    _calOffsetX   = 0.0f;
    float    _calOffsetY   = 0.0f;

    // Calibration state
    bool     _calActive    = false;
    uint32_t _calStartMs   = 0;
    int16_t  _minX = 32767, _maxX = -32768;
    int16_t  _minY = 32767, _maxY = -32768;

    void readCompass();
    void computeNavigation();
    static float normalizeAngle360(float angle);
    static double haversineDistance(double lat1, double lon1, double lat2, double lon2);
    static double calculateBearing(double lat1, double lon1, double lat2, double lon2);
};
