#pragma once

#include <Arduino.h>

// ============================================================================
// Hardware Pinout - Seeed Studio XIAO ESP32-C3
// ============================================================================
constexpr uint8_t PIN_BUTTON       = D1;  // Tactile push button to GND (INPUT_PULLUP + Deep Sleep wakeup)
constexpr uint8_t PIN_BATTERY_ADC  = D2;  // 1:1 voltage divider (4.7k / 4.7k) on LiPo Batt+
constexpr uint8_t PIN_PWR_UP_RAIL  = D3;  // PNP BC327 base (Active LOW = ON, HIGH = OFF)

constexpr uint8_t PIN_I2C_SDA      = D4;  // I2C Data (QMC5883L + SSD1306)
constexpr uint8_t PIN_I2C_SCL      = D5;  // I2C Clock

constexpr uint8_t PIN_GPS_TX       = D6;  // MCU TX -> GPS RX (Beitian BE-180)
constexpr uint8_t PIN_GPS_RX       = D7;  // MCU RX -> GPS TX (Beitian BE-180)

#ifdef SIMULATION
constexpr uint8_t PIN_SIM_COMPASS_ADC     = D0;        // Potentiometer (0-4095 -> 0-360 deg)
constexpr double  SIM_DEFAULT_CUR_LAT     = 44.647128; // Modena (start GPS position)
constexpr double  SIM_DEFAULT_CUR_LON     = 10.925227;
constexpr double  SIM_DEFAULT_TARGET_LAT  = 45.464211; // Milano (default target if NVS empty)
constexpr double  SIM_DEFAULT_TARGET_LON  = 9.189982;
constexpr const char* SIM_DEFAULT_TARGET_NAME = "MILANO";
#endif

// ============================================================================
// Peripheral Configuration
// ============================================================================
constexpr uint32_t GPS_BAUD_RATE   = 9600;
constexpr uint8_t  OLED_I2C_ADDR   = 0x3C;
constexpr uint8_t  OLED_WIDTH      = 128;
constexpr uint8_t  OLED_HEIGHT     = 64;

// ============================================================================
// Battery Monitoring Constants
// ============================================================================
constexpr float BATTERY_DIVIDER_RATIO = 2.0f;   // 1:1 voltage divider
constexpr float BATTERY_MIN_V         = 3.00f;  // 0%
constexpr float BATTERY_MAX_V         = 4.20f;  // 100%

// ============================================================================
// Timing & Power Management (milliseconds)
// ============================================================================
constexpr uint32_t DEBOUNCE_MS            = 35;
constexpr uint32_t DOUBLE_CLICK_MS        = 400;    // Max gap between two clicks -> Deep Sleep
constexpr uint32_t LONG_PRESS_MS          = 3000;   // 3s -> USB Config Portal
constexpr uint32_t SPLASH_DURATION_MS     = 2000;   // 2s -> Welcome "HOME" ASCII splash
constexpr uint32_t INACTIVITY_TIMEOUT_MS  = 30000;  // 30s -> Deep Sleep (with GPS fix)
constexpr uint32_t GPS_FIX_MAX_WAIT_MS    = 180000; // 3m -> Safety Deep Sleep without GPS fix
constexpr uint32_t PORTAL_TIMEOUT_MS      = 120000; // 120s -> Exit USB Portal
constexpr uint32_t CALIBRATION_TIME_MS    = 15000;  // 15s -> 2D Magnetometer Calibration
constexpr uint32_t UI_REFRESH_INTERVAL_MS = 100;    // 10 Hz OLED refresh
constexpr uint32_t GPS_BLINK_INTERVAL_MS  = 500;    // 1 Hz blink while searching for GPS fix

// ============================================================================
// USB Serial Configuration
// ============================================================================
constexpr uint32_t USB_SERIAL_BAUD = 115200;

// ============================================================================
// NVS (Preferences) Namespace & Keys
// ============================================================================
constexpr const char* NVS_NAMESPACE   = "compass";
constexpr const char* KEY_TARGET_LAT  = "t_lat";
constexpr const char* KEY_TARGET_LON  = "t_lon";
constexpr const char* KEY_TARGET_NAME = "t_name";
constexpr const char* KEY_DECLINATION = "decl";
constexpr const char* KEY_CAL_X_OFF   = "cal_x";
constexpr const char* KEY_CAL_Y_OFF   = "cal_y";
constexpr const char* KEY_CAL_VALID   = "cal_ok";

constexpr size_t TARGET_NAME_MAX_LEN  = 16;
