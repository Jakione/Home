#pragma once

#include <Arduino.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "navigation.h"

class DisplayUI {
public:
    DisplayUI();

    bool begin();
    void renderWelcomeScreen();
    void renderNavigation(const NavData& nav, uint8_t batteryPct);
    void renderPortalScreen(bool connected, uint16_t remainingSec);
    void renderCalibrationScreen(uint8_t progressPct);
    void renderSleepScreen();
    void turnOff();

private:
    Adafruit_SSD1306 _display;

    void drawSatelliteIcon(int16_t x, int16_t y);
    void drawBatteryIcon(int16_t x, int16_t y, uint8_t pct);
    void drawRetroArrow(int16_t cx, int16_t cy, float angleDeg);
    void drawDistanceInfo(const NavData& nav);
};
