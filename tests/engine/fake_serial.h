#pragma once

#ifdef WITH_UART

#include <libserialport.h>

#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <vector>

namespace test {

// the serial ports of the machine, and what comes and goes through the one opened. a call named in failing fails; the bytes sent, the
// ports opened and closed go to the journal of the test
struct Serial
{
	std::vector<std::string> ports{"COM1", "COM3"};
	std::deque<std::uint8_t> incoming;
	std::vector<std::string> failing;
	int outgoing{0}; // the bytes still waiting to be sent
	bool deaf{false}; // the device takes nothing of what is sent to it
	std::optional<int> readsLeft; // the reads which succeed before the next ones fail
};
Serial &serial();

} // namespace test

#endif
