#include "power_manager.h"
#include "config.h"
#include <esp_idf_version.h>
#include <esp_sleep.h>
#include <driver/gpio.h>

void PowerManager::begin() {
    pinMode(PIN_PWR_UP_RAIL, OUTPUT);
    setUpperRailPower(true);

    pinMode(PIN_BUTTON, INPUT_PULLUP);
    pinMode(PIN_BATTERY_ADC, INPUT);
    analogReadResolution(12);

    _lastActivityMs = millis();
}

void PowerManager::setUpperRailPower(bool enable) {
    _upperRailOn = enable;
    // Active LOW PNP transistor (BC327): LOW = ON, HIGH = OFF
    digitalWrite(PIN_PWR_UP_RAIL, enable ? LOW : HIGH);
}

ButtonEvent PowerManager::pollButton() {
    bool rawState = digitalRead(PIN_BUTTON);
    uint32_t now = millis();

    if (rawState != _lastRawState) {
        _lastDebounceMs = now;
        _lastRawState = rawState;
    }

    if ((now - _lastDebounceMs) >= DEBOUNCE_MS) {
        if (rawState != _stableState) {
            _stableState = rawState;
            if (_stableState == LOW) {
                // Button pressed
                _pressStartMs = now;
                _longPressFired = false;
                resetActivityTimer();
            } else {
                // Button released
                resetActivityTimer();
                if (!_longPressFired) {
                    if (_pendingSingleClick && (now - _lastReleaseMs) <= DOUBLE_CLICK_MS) {
                        _pendingSingleClick = false;
                        return ButtonEvent::DOUBLE_CLICK;
                    }
                    _pendingSingleClick = true;
                    _lastReleaseMs = now;
                }
            }
        } else if (_stableState == LOW && !_longPressFired) {
            if ((now - _pressStartMs) >= LONG_PRESS_MS) {
                _longPressFired = true;
                _pendingSingleClick = false;
                resetActivityTimer();
                return ButtonEvent::LONG_PRESS;
            }
        }
    }

    if (_pendingSingleClick && _stableState == HIGH && (now - _lastReleaseMs) > DOUBLE_CLICK_MS) {
        _pendingSingleClick = false;
        return ButtonEvent::SHORT_PRESS;
    }

    return ButtonEvent::NONE;
}

void PowerManager::resetActivityTimer() {
    _lastActivityMs = millis();
}

bool PowerManager::isInactivityTimeoutReached() const {
    return (millis() - _lastActivityMs) >= INACTIVITY_TIMEOUT_MS;
}

float PowerManager::getBatteryVoltage() const {
    // Average 4 samples to reduce ADC noise
    uint32_t mvSum = 0;
    for (int i = 0; i < 4; ++i) {
        mvSum += analogReadMilliVolts(PIN_BATTERY_ADC);
    }
    float pinVoltage = (mvSum / 4.0f) / 1000.0f;
    return pinVoltage * BATTERY_DIVIDER_RATIO;
}

uint8_t PowerManager::getBatteryPercentage() const {
    float v = getBatteryVoltage();
    if (v <= BATTERY_MIN_V) return 0;
    if (v >= BATTERY_MAX_V) return 100;
    return static_cast<uint8_t>(((v - BATTERY_MIN_V) / (BATTERY_MAX_V - BATTERY_MIN_V)) * 100.0f);
}

void PowerManager::enterDeepSleep() {
    // Power down GPS and OLED rail before sleeping
    setUpperRailPower(false);

    // Wait briefly for button release if currently held so we don't immediately wake
    while (digitalRead(PIN_BUTTON) == LOW) {
        delay(10);
    }

#ifdef SIMULATION
    // Wokwi's ESP32-C3 emulator does not reliably halt on GPIO deep-sleep wakeup;
    // emulate true deep sleep by holding D3 HIGH (rail OFF) until BTN is pressed,
    // then restarting just like a real hardware wakeup.
    Serial.println("[PWR] Entering Deep Sleep (press BTN to wake)...");
    Serial.flush();
    while (digitalRead(PIN_BUTTON) == HIGH) {
        delay(20);
    }
    while (digitalRead(PIN_BUTTON) == LOW) {
        delay(20);
    }
    Serial.println("[PWR] Waking up from Deep Sleep...");
    Serial.flush();
    ESP.restart();
#else
    // Configure D1 (GPIO3 on XIAO ESP32-C3) as Deep Sleep wake-up source (active LOW)
    gpio_num_t wakePin = static_cast<gpio_num_t>(digitalPinToGPIONumber(PIN_BUTTON));
    gpio_pulldown_dis(wakePin);
    gpio_pullup_en(wakePin);
    uint64_t wakeupPinMask = 1ULL << wakePin;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
    esp_sleep_enable_gpio_wakeup_on_hp_periph_powerdown(wakeupPinMask, ESP_GPIO_WAKEUP_GPIO_LOW);
#else
    esp_deep_sleep_enable_gpio_wakeup(wakeupPinMask, ESP_GPIO_WAKEUP_GPIO_LOW);
#endif

    Serial.println("[PWR] Entering Deep Sleep...");
    Serial.flush();
    esp_deep_sleep_start();
#endif
}
