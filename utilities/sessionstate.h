/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <atomic>
#include <cstdint>
// where a run is, on every system: the phase the crash reports carry, and the start marker the starter reads.
//
// the marker, crashdumps/session.json (eu07.session/1), is written when the start begins and removed when the first frame
// with the scenery loaded is on the screen, or when the run ends as it should before that (a load cancelled, the window
// closed). one left behind by a run that is gone is a start that crashed, or was killed: the starter offers the safe mode
// for it (StarterNG). it is rewritten at each phase, so it says how far the start got

#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>

#include "utilities/crashdump_format.h"

namespace crashdump
{

constexpr std::string_view sessionSchema{"eu07.session/1"};

struct SessionInfo
{
	// the folder the marker goes to, the one of the crash reports
	std::filesystem::path folder;
	std::string sessionId;
	std::string shortId;
	std::string gitSha;
	std::string renderer;
	std::string launcher;
	// started by the starter in its safe mode (EU07_SAFE_MODE)
	bool safeMode{false};
	// 0: this process
	std::uint32_t processId{0};
};

// writes the marker of the start; from then on each phase rewrites it
void BeginSession(SessionInfo const &Info);
// the report ids drawn anew, after an error report: the marker left by a crash that follows names the report of the
// crash, not that of the error
void RenewSessionIds(std::string_view SessionId, std::string_view ShortId);
// removes the marker: the start went well, or the run ended as it should
void EndSession();
// the marker of the run, empty without one
std::filesystem::path SessionMarkerPath();
// the JSON of the marker
std::string SessionJson(SessionInfo const &Info, Phase Current);

// where the run is: the start, the graphics, the loading of the scenery, the first frame, driving, the editor, the end
void SetPhase(Phase Value);
// the first frame with the scenery loaded was drawn: the start went well, the marker goes
void MarkFirstFrame();
Phase CurrentPhase();
// the cell of the phase, which eu07_wer.dll reads from outside of the process as one byte
std::atomic<std::uint8_t> const *PhaseCell();
// seconds since the first frame with the scenery loaded, negative before it
double SecondsSinceFirstFrame();

} // namespace crashdump
