#pragma once

#include <string>

// the settings of the UART desk (uart.* of eu07.ini). apart from uart_input, so that the settings of the game don't bring in the
// serial port library and the commands
struct uart_config {
    bool enable = false;
    std::string port;
    int baud;
    float updatetime;
    float stallwait { 5.f }; // seconds to the next try to send to a device which took nothing; not in the settings

    float mainbrakemin = 0.0f;
    float mainbrakemax = 65535.0f;
    float localbrakemin = 0.0f;
    float localbrakemax = 65535.0f;
    float tankmax = 10.0f;
    float tankuart = 65535.0f;
    float pipemax = 10.0f;
    float pipeuart = 65535.0f;
    float brakemax = 10.0f;
    float brakeuart = 65535.0f;
    float pantographmax = 10.0f;
    float pantographuart = 65535.0f;
    float hvmax = 100000.0f;
    float hvuart = 65535.0f;
    float currentmax = 10000.0f;
    float currentuart = 65535.0f;
    float lvmax = 150.0f;
    float lvuart = 65535.0f;
	float tachoscale = 1.0f;
	float dynamicbrakemin = 0.0f;
	float dynamicbrakemax = 255.0f;

    bool mainenable = true;
    bool scndenable = true;
    bool trainenable = true;
    bool localenable = true;
    bool radiovolumeenable = false;
    bool radiochannelenable = false;
	bool dynamicenable = false;

    bool debug = false;

	bool mainpercentage = false;
};
