#include "display_ui.h"
#include "config.h"
#include <Wire.h>
#include <Fonts/TomThumb.h>
#include <math.h>

DisplayUI::DisplayUI()
    : _display(OLED_WIDTH, OLED_HEIGHT, &Wire, -1) {}

bool DisplayUI::begin() {
    if (!_display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDR)) {
        return false;
    }
    _display.clearDisplay();
    _display.setTextColor(SSD1306_WHITE);
    _display.cp437(true);
    _display.display();
    return true;
}

void DisplayUI::renderWelcomeScreen() {
    _display.clearDisplay();
    _display.setTextSize(1);
    _display.setTextWrap(false);

    static const char* const HOME_ASCII[4] = {
        R"(  /\  /\___  _ __ ___   ___ )",
        R"( / /_/ / _ \| '_ ` _ \ / _ \)",
        R"(/ __  / (_) | | | | | |  __/)",
        R"(\/ /_/ \___/|_| |_| |_|\___|)"
    };

    // TomThumb is 3x5 px (proportional), so we place each char on a fixed 4px grid
    // to keep the 28-column ASCII art (112x26 px) centered horizontally & vertically.
    _display.setFont(&TomThumb);
    constexpr int16_t CELL_W  = 4;
    constexpr int16_t ROW_H   = 7;
    constexpr int16_t START_X = (OLED_WIDTH - 28 * CELL_W) / 2;  // 8 px margin
    constexpr int16_t START_Y = 24;                              // 19 px top/bottom margin

    for (uint8_t row = 0; row < 4; ++row) {
        const char* line = HOME_ASCII[row];
        int16_t y = START_Y + row * ROW_H;
        for (uint8_t col = 0; line[col] != '\0'; ++col) {
            char c = line[col];
            if (c == ' ') continue;
            int16_t xOffset = (c == '|' || c == '\'') ? 1 : 0;
            _display.setCursor(START_X + col * CELL_W + xOffset, y);
            _display.write(c);
        }
    }

    // Restore default 6x8 font for all other screens
    _display.setFont(nullptr);
    _display.setTextWrap(true);
    _display.display();
}

void DisplayUI::renderNavigation(const NavData& nav, uint8_t batteryPct) {
    _display.clearDisplay();

    // Satellite icon (top-right, left of battery): blinks while searching, solid when fixed
    bool showSatellite = nav.hasGpsFix || (((millis() / GPS_BLINK_INTERVAL_MS) % 2) == 0);
    if (showSatellite) {
        drawSatelliteIcon(94, 2);
    }

    // Battery icon (top-right)
    drawBatteryIcon(106, 2, batteryPct);

    // Enlarged compass ring & rotating arrow using full height on the left half
    drawRetroArrow(31, 32, nav.arrowAngleDeg);

    // Target name, distance & heading angle on the right half
    drawDistanceInfo(nav);

    _display.display();
}

void DisplayUI::drawSatelliteIcon(int16_t x, int16_t y) {
    // 7x7 minimal stylized satellite (solar panels, body, signal dot)
    static const uint8_t SATELLITE_BMP[] PROGMEM = {
        0x60,  // .##....
        0xC0,  // ##.....
        0x38,  // ..###..
        0x38,  // ..###..
        0x38,  // ..###..
        0x86,  // #....##
        0x4C   // .#..##.
    };
    _display.drawBitmap(x, y, SATELLITE_BMP, 7, 7, SSD1306_WHITE);
}

void DisplayUI::drawBatteryIcon(int16_t x, int16_t y, uint8_t pct) {
    // 18x8 battery body + 2x4 positive terminal
    _display.drawRect(x, y, 18, 8, SSD1306_WHITE);
    _display.fillRect(x + 18, y + 2, 2, 4, SSD1306_WHITE);

    uint8_t fillWidth = static_cast<uint8_t>((pct * 14) / 100);
    if (fillWidth > 0) {
        _display.fillRect(x + 2, y + 2, fillWidth, 4, SSD1306_WHITE);
    }
}

void DisplayUI::drawRetroArrow(int16_t cx, int16_t cy, float angleDeg) {
    // Enlarged dotted outer compass ring (56 px diameter)
    constexpr int16_t RING_R = 28;
    for (int a = 0; a < 360; a += 30) {
        float rad = a * (M_PI / 180.0f);
        int16_t px = cx + static_cast<int16_t>(roundf(sinf(rad) * RING_R));
        int16_t py = cy - static_cast<int16_t>(roundf(cosf(rad) * RING_R));
        _display.drawPixel(px, py, SSD1306_WHITE);
    }

    // Convert angle (0 deg = UP, clockwise) to radians
    float rad = angleDeg * (M_PI / 180.0f);
    float sinA = sinf(rad);
    float cosA = cosf(rad);

    // Arrow vertices relative to center (pointing UP at 0 deg)
    // Tip, Left Wing, Notch, Right Wing
    auto rotX = [&](float x, float y) -> int16_t {
        return cx + static_cast<int16_t>(roundf(x * cosA - y * sinA));
    };
    auto rotY = [&](float x, float y) -> int16_t {
        return cy + static_cast<int16_t>(roundf(x * sinA + y * cosA));
    };

    int16_t tipX   = rotX(0, -23);
    int16_t tipY   = rotY(0, -23);
    int16_t leftX  = rotX(-13, 15);
    int16_t leftY  = rotY(-13, 15);
    int16_t notchX = rotX(0, 7);
    int16_t notchY = rotY(0, 7);
    int16_t rightX = rotX(13, 15);
    int16_t rightY = rotY(13, 15);

    // Draw filled retro arrow using two triangles
    _display.fillTriangle(tipX, tipY, leftX, leftY, notchX, notchY, SSD1306_WHITE);
    _display.fillTriangle(tipX, tipY, rightX, rightY, notchX, notchY, SSD1306_WHITE);
}

void DisplayUI::drawDistanceInfo(const NavData& nav) {
    // Target name (single line, up to 10 visible chars on right half)
    _display.setTextWrap(false);
    _display.setTextSize(1);
    _display.setCursor(64, 16);
    for (uint8_t i = 0; i < 10 && nav.targetName[i] != '\0'; ++i) {
        _display.write(nav.targetName[i]);
    }
    _display.setTextWrap(true);

    // Distance value (same large style, no "DIST:" label)
    _display.setCursor(64, 30);
    _display.setTextSize(2);
    if (!nav.hasGpsFix) {
        _display.print("---");
    } else if (nav.distanceM >= 1000.0) {
        double km = nav.distanceM / 1000.0;
        if (km >= 100.0) {
            _display.print(static_cast<int>(km));
            _display.setTextSize(1);
            _display.print("km");
        } else {
            _display.print(km, 1);
            _display.setTextSize(1);
            _display.print("km");
        }
    } else {
        _display.print(static_cast<int>(nav.distanceM));
        _display.setTextSize(1);
        _display.print("m");
    }

    // Heading angle readout (no "HDG:" label)
    _display.setTextSize(1);
    _display.setCursor(64, 52);
    _display.print(static_cast<int>(roundf(nav.headingDeg)));
    _display.write(248);  // CP437 degree symbol
}

void DisplayUI::renderPortalScreen(bool connected, uint16_t remainingSec) {
    _display.clearDisplay();
    _display.setTextSize(1);

    _display.setCursor(0, 0);
    _display.println("==== USB SETUP ====");
    _display.drawFastHLine(0, 10, OLED_WIDTH, SSD1306_WHITE);

    (void)connected;
    _display.setCursor(0, 16);
    _display.println("Connected via USB");

    _display.setCursor(0, 28);
    _display.println("to change your home");

    _display.setCursor(0, 44);
    _display.print("Timeout: ");
    _display.print(remainingSec);
    _display.println("s");

    _display.setCursor(0, 56);
    _display.print("Press btn to cancel");
    _display.display();
}

void DisplayUI::renderCalibrationScreen(uint8_t progressPct) {
    _display.clearDisplay();
    _display.setTextSize(1);

    _display.setCursor(0, 4);
    _display.println("COMPASS CALIBRATION");
    _display.drawFastHLine(0, 14, OLED_WIDTH, SSD1306_WHITE);

    _display.setCursor(0, 22);
    _display.println("Rotate keychain in");
    _display.setCursor(0, 32);
    _display.println("figure-8 / circles");

    // Progress bar
    _display.drawRect(4, 48, 120, 10, SSD1306_WHITE);
    uint8_t barW = static_cast<uint8_t>((progressPct * 116) / 100);
    if (barW > 0) {
        _display.fillRect(6, 50, barW, 6, SSD1306_WHITE);
    }

    _display.display();
}

void DisplayUI::renderSleepScreen() {
    _display.clearDisplay();
    _display.setTextSize(1);
    _display.setCursor(28, 28);
    _display.print("SLEEPING...");
    _display.display();
}

void DisplayUI::turnOff() {
    _display.clearDisplay();
    _display.display();
    _display.ssd1306_command(SSD1306_DISPLAYOFF);
}
