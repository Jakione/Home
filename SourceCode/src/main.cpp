#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "power_manager.h"
#include "navigation.h"
#include "display_ui.h"
#include "serial_portal.h"

enum class AppState {
    NAVIGATE,
    CALIBRATE,
    USB_PORTAL
};

static PowerManager powerMgr;
static Navigation   nav;
static DisplayUI    ui;
static SerialPortal portal(nav);

static AppState     currentState     = AppState::NAVIGATE;
static uint32_t     lastUiRefreshMs  = 0;
static uint32_t     gpsSearchStartMs = 0;
static bool         wasSearchingGps  = false;

void setup() {
    Serial.begin(USB_SERIAL_BAUD);

    // 1. Power up +3.3V_UP rail (GPS & OLED) via D3 (Active LOW)
    powerMgr.begin();

    // Small stabilization delay for OLED & QMC5883L power-on
    delay(50);

    // 2. Initialize I2C bus (D4 = SDA, D5 = SCL)
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);

    // 3. Initialize Display & Navigation (start GPS warming up during splash)
    if (!ui.begin()) {
        Serial.println("[UI] SSD1306 initialization failed!");
    }
    nav.begin();

    // Show "HOME" ASCII welcome splash screen on every boot/wakeup
    ui.renderWelcomeScreen();
    delay(SPLASH_DURATION_MS);

#ifdef SIMULATION
    Serial.println("=== DIGITAL COMPASS SIMULATION ===");
    Serial.println("Type 'lat,lon' (e.g. 44.647,10.925) to move simulated GPS.");
    Serial.println("Type 'GET' or 'SET lat lon decl Name' to inspect/update target.");
#endif

    // 4. Run 2D magnetometer calibration automatically on first boot
    if (!nav.getData().isCalibrated) {
        Serial.println("[NAV] No calibration found. Starting 2D calibration...");
        nav.startCalibration();
        currentState = AppState::CALIBRATE;
    }

    powerMgr.resetActivityTimer();
}

void loop() {
    uint32_t now = millis();
    ButtonEvent btn = powerMgr.pollButton();

    switch (currentState) {
        case AppState::NAVIGATE: {
            nav.update();

            if (btn == ButtonEvent::DOUBLE_CLICK) {
                ui.renderSleepScreen();
                delay(200);
                ui.turnOff();
                powerMgr.enterDeepSleep();
                break;
            }

            if (btn == ButtonEvent::LONG_PRESS) {
                portal.start();
                currentState = AppState::USB_PORTAL;
                break;
            }

            if (portal.pollIncoming()) {
                currentState = AppState::USB_PORTAL;
                break;
            }

            if (!nav.getData().hasGpsFix) {
                if (!wasSearchingGps) {
                    wasSearchingGps  = true;
                    gpsSearchStartMs = now;
                }
                if (btn != ButtonEvent::NONE) {
                    gpsSearchStartMs = now;
                }
                // Hold off the 30s navigation sleep timer while acquiring GPS fix
                powerMgr.resetActivityTimer();

                // Safety timeout (3 min) in case the device is indoors with no GPS signal
                if ((now - gpsSearchStartMs) >= GPS_FIX_MAX_WAIT_MS) {
                    ui.renderSleepScreen();
                    delay(200);
                    ui.turnOff();
                    powerMgr.enterDeepSleep();
                }
            } else {
                wasSearchingGps = false;
                if (powerMgr.isInactivityTimeoutReached()) {
                    ui.renderSleepScreen();
                    delay(200);
                    ui.turnOff();
                    powerMgr.enterDeepSleep();
                }
            }

            if ((now - lastUiRefreshMs) >= UI_REFRESH_INTERVAL_MS) {
                lastUiRefreshMs = now;
                ui.renderNavigation(nav.getData(), powerMgr.getBatteryPercentage());
            }
            break;
        }

        case AppState::CALIBRATE: {
            bool stillCalibrating = nav.updateCalibration();
            powerMgr.resetActivityTimer();

            if ((now - lastUiRefreshMs) >= UI_REFRESH_INTERVAL_MS) {
                lastUiRefreshMs = now;
                ui.renderCalibrationScreen(nav.getCalibrationProgress());
            }

            if (!stillCalibrating) {
                Serial.println("[NAV] Calibration complete.");
                currentState = AppState::NAVIGATE;
            }
            break;
        }

        case AppState::USB_PORTAL: {
            powerMgr.resetActivityTimer();

            if (btn == ButtonEvent::SHORT_PRESS) {
                portal.stop();
                currentState = AppState::NAVIGATE;
                break;
            }

            bool portalActive = portal.update();
            if (!portalActive) {
                currentState = AppState::NAVIGATE;
                break;
            }

            if ((now - lastUiRefreshMs) >= UI_REFRESH_INTERVAL_MS) {
                lastUiRefreshMs = now;
                ui.renderPortalScreen(portal.isConnected(),
                                      portal.getRemainingSeconds());
            }
            break;
        }
    }
}
