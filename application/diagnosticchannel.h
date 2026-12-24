/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/diagnosticserver.h"
#include "application/scriptedinput.h"
#include "input/command.h"

#include <cstdint>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <string_view>

// the diagnostic channel of the simulator. Tools on this machine (tools/mcp) look at it through it (state, screenshot) and drive
// its input with the commands of the self-test scripts (mouse, button, tap, ...) and the commands of the simulation by their
// names, beside the input of the player. Opened only in a build with WITH_EDITOR_SELFTESTS, on the port EU07_DIAGNOSTICS_PORT names
class DiagnosticChannel
{
  public:
	void Open();
	// answers the lines received since the last frame and hands their input to the simulator; on the main thread
	void Pump();

  private:
	std::string reply(std::string_view line, std::uint64_t connection);
	std::string answerTo(std::string_view line);
	std::string command(std::istringstream &words) const;
	void releaseHeld(std::uint64_t connection);

	std::unique_ptr<DiagnosticServer> server;
	// what each tool holds down (a key, a button, a command), by its connection: what is held, and the line that lets it go
	std::map<std::uint64_t, std::map<std::string, std::string>> held;
	scripted_input input{false};
	[[no_unique_address]] command_relay relay;
};
