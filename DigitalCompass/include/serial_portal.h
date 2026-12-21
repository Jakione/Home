#pragma once

#include <Arduino.h>
#include "navigation.h"

class SerialPortal {
public:
    explicit SerialPortal(Navigation& nav);

    void start();
    bool update();  // Returns true while portal is active; false when saved or timed out
    void stop();

    // Non-blocking check usable from NAVIGATE state: returns true if a setup
    // command arrived over USB Serial (and processes it while activating portal).
    bool pollIncoming();

    uint16_t getRemainingSeconds() const;
    bool isConnected() const;

private:
    static constexpr size_t RX_BUF_SIZE = 128;

    Navigation& _nav;
    bool        _active    = false;
    bool        _saved     = false;
    bool        _connected = false;
    uint32_t    _startMs   = 0;

    char        _rxBuf[RX_BUF_SIZE] = {};
    size_t      _rxLen              = 0;

    void processSerial();
    void handleCommand(const char* line);
    void sendCurrentData() const;
};
