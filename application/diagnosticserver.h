/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

// a line of a tool connected to the diagnostic channel, and how to send its reply back; or, with closed, the end of its
// connection. connection tells the tools apart
struct DiagnosticRequest
{
	std::string line;
	std::function<void(std::string const &)> answer;
	bool closed{false};
	std::uint64_t connection{0};
};

// what a line of the channel holds down and the line that lets it go, keyed by what is held: "press <key>",
// "button <b> press" and "command <name> <p1> <p2> press" hold, their releases let go
struct DiagnosticHold
{
	std::string what;
	std::string release;
	bool pressed;
};

std::optional<DiagnosticHold> DiagnosticHoldOf(std::string_view line);

// the lines of text sent to a port of this machine (127.0.0.1 only), read on a thread of their own and handed out to the main
// thread, which replies to each with a line. Throws when the port can't be opened.
class DiagnosticServer
{
  public:
	explicit DiagnosticServer(std::uint16_t port);
	~DiagnosticServer();
	DiagnosticServer(DiagnosticServer const &) = delete;
	DiagnosticServer &operator=(DiagnosticServer const &) = delete;
	// the port it listens on, the one picked by the system when it was given 0
	std::uint16_t Port() const;
	// the lines received since the last call, in their order, and the ends of the connections among them
	std::vector<DiagnosticRequest> Take();

  private:
	struct State;
	std::unique_ptr<State> impl;
};
