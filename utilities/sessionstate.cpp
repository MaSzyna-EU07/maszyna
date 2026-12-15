/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "utilities/sessionstate.h"

#include <array>
#include <atomic>
#include <chrono>
#include <fstream>
#include <mutex>
#include <random>
#include <system_error>

#ifdef _WIN32
#include <process.h>
#else
#include <unistd.h>
#endif

namespace crashdump
{

namespace
{

struct SessionState
{
	// the cell eu07_wer.dll reads from outside: one byte, always lock free
	std::atomic<std::uint8_t> phase{static_cast<std::uint8_t>(Phase::startup)};
	std::atomic<std::int64_t> firstFrameNs{0};
	std::mutex mutex;
	SessionInfo info;
	bool active{false};
};

SessionState &State()
{
	static SessionState state;
	return state;
}

static_assert(std::atomic<std::uint8_t>::is_always_lock_free && (sizeof(std::atomic<std::uint8_t>) == 1), "eu07_wer.dll reads the phase as a byte");

std::uint32_t ThisProcess()
{
#ifdef _WIN32
	return static_cast<std::uint32_t>(::_getpid());
#else
	return static_cast<std::uint32_t>(::getpid());
#endif
}

std::int64_t NowNs()
{
	return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// written beside and then renamed over, so a starter reading it never sees half of one
void WriteMarker(SessionInfo const &Info, Phase const Current)
{
	auto const target{Info.folder / "session.json"};
	auto const temporary{Info.folder / "session.json.tmp"};
	std::error_code error;
	std::filesystem::create_directories(Info.folder, error);
	{
		std::ofstream file{temporary, std::ios::binary | std::ios::trunc};
		if (false == file.is_open())
			return;
		file << SessionJson(Info, Current);
	}
	std::filesystem::rename(temporary, target, error);
	if (error)
		std::filesystem::remove(temporary, error);
}

void SetPhaseLocked(SessionState &State, Phase const Value)
{
	State.phase.store(static_cast<std::uint8_t>(Value));
	if (State.active)
		WriteMarker(State.info, Value);
}

} // namespace

std::string SessionJson(SessionInfo const &Info, Phase const Current)
{
	std::array<char, 2048> buffer{};
	JsonWriter json{buffer};
	json.BeginObject();
	json.Field("schema", sessionSchema);
	json.Field("session_id", Info.sessionId);
	json.Field("short_id", Info.shortId);
	json.FieldInteger("pid", Info.processId);
	auto const started{std::chrono::duration_cast<std::chrono::seconds>(std::chrono::system_clock::now().time_since_epoch()).count()};
	json.FieldInteger("written_unix", started);
	json.Field("git_sha", Info.gitSha);
	json.Field("phase", PhaseName(Current));
	json.Field("renderer", Info.renderer);
	json.Field("launcher", Info.launcher);
	json.FieldBool("safe_mode", Info.safeMode);
	json.EndObject();
	return std::string{json.Text()};
}

void BeginSession(SessionInfo const &Info)
{
	auto &state{State()};
	std::scoped_lock lock(state.mutex);
	state.info = Info;
	if (state.info.processId == 0)
		state.info.processId = ThisProcess();
	// without the crash reporting (Linux) the run has no report id: one of its own, to tell the runs apart
	if (state.info.sessionId.empty())
	{
		std::random_device random;
		ReportId bytes{};
		for (auto &byte : bytes)
			byte = static_cast<std::byte>(random());
		auto const id{MakeReportId(bytes)};
		state.info.sessionId = FormatUuid(id);
		state.info.shortId = FormatShortId(id);
	}
	state.active = true;
	WriteMarker(state.info, static_cast<Phase>(state.phase.load()));
}

void RenewSessionIds(std::string_view const SessionId, std::string_view const ShortId)
{
	auto &state{State()};
	std::scoped_lock lock(state.mutex);
	if (false == state.active)
		return;
	state.info.sessionId = SessionId;
	state.info.shortId = ShortId;
	WriteMarker(state.info, static_cast<Phase>(state.phase.load()));
}

void EndSession()
{
	auto &state{State()};
	std::scoped_lock lock(state.mutex);
	if (false == state.active)
		return;
	state.active = false;
	std::error_code error;
	std::filesystem::remove(state.info.folder / "session.json", error);
}

std::filesystem::path SessionMarkerPath()
{
	auto &state{State()};
	std::scoped_lock lock(state.mutex);
	return state.active ? state.info.folder / "session.json" : std::filesystem::path{};
}

Phase CurrentPhase()
{
	return static_cast<Phase>(State().phase.load());
}

std::atomic<std::uint8_t> const *PhaseCell()
{
	return &State().phase;
}

double SecondsSinceFirstFrame()
{
	auto const first{State().firstFrameNs.load()};
	if (first == 0)
		return -1.0;
	return static_cast<double>(NowNs() - first) / 1e9;
}

void SetPhase(Phase const Value)
{
	using enum Phase;
	auto &state{State()};
	// back in the simulation after the editor, its first frame long drawn
	auto const phase{(Value == firstFrame) && (state.firstFrameNs.load() != 0) ? running : Value};
	std::scoped_lock lock(state.mutex);
	SetPhaseLocked(state, phase);
	// the run ends as it should: no start to recover from
	if ((phase == exit) && state.active)
	{
		state.active = false;
		std::error_code error;
		std::filesystem::remove(state.info.folder / "session.json", error);
	}
}

void MarkFirstFrame()
{
	auto &state{State()};
	if (std::int64_t expected{0}; false == state.firstFrameNs.compare_exchange_strong(expected, NowNs()))
		return;
	{
		auto awaited{static_cast<std::uint8_t>(Phase::firstFrame)};
		state.phase.compare_exchange_strong(awaited, static_cast<std::uint8_t>(Phase::running));
	}
	// the start went well
	EndSession();
}

} // namespace crashdump
