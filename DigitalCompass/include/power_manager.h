#pragma once

#include <Arduino.h>

enum class ButtonEvent {
    NONE,
    SHORT_PRESS,
    DOUBLE_CLICK,
    LONG_PRESS
};

class PowerManager {
public:
    void begin();

    // High-side PNP switch control (+3.3V_UP rail for GPS & OLED)
    void setUpperRailPower(bool enable);
    bool isUpperRailOn() const { return _upperRailOn; }

    // Non-blocking button polling (call every loop iteration)
    ButtonEvent pollButton();

    // Inactivity timer management
    void resetActivityTimer();
    bool isInactivityTimeoutReached() const;

    // Battery monitoring (1:1 voltage divider on D2)
    float getBatteryVoltage() const;
    uint8_t getBatteryPercentage() const;

    // Enter Deep Sleep with D1 (active LOW) as wake-up source
    void enterDeepSleep();

private:
    bool     _upperRailOn     = false;
    uint32_t _lastActivityMs  = 0;

    // Button debounce, double-click & long-press tracking
    bool     _lastRawState       = HIGH;
    bool     _stableState        = HIGH;
    uint32_t _lastDebounceMs     = 0;
    uint32_t _pressStartMs       = 0;
    uint32_t _lastReleaseMs      = 0;
    bool     _longPressFired     = false;
    bool     _pendingSingleClick = false;
};
