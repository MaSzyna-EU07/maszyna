/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "utilities/Logs.h"
#include "utilities/logfiles.h"
#include "utilities/logqueue.h"
#include "utilities/crashsignals.h"

#include <format>

#include "utilities/Globals.h"
#include "utilities/winheaders.h"
#include "utilities/utilities.h"
#include "application/uilayer.h"
#include "utilities/crashdump.h"
#include <deque>

std::ofstream output; // standardowy "log.txt", można go wyłączyć
std::ofstream errors; // lista błędów "errors.txt", zawsze działa
std::ofstream comms; // lista komunikatow "comms.txt", można go wyłączyć


std::string filename_date() {
    ::SYSTEMTIME st;

#ifdef __unix__
    timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    std::tm const tm = local_tm(ts.tv_sec);
    std::tm const *tms = &tm;
    st.wYear = static_cast<uint16_t>(tms->tm_year);
    st.wMonth = static_cast<uint16_t>(tms->tm_mon);
    st.wDayOfWeek = static_cast<uint16_t>(tms->tm_wday);
    st.wDay = static_cast<uint16_t>(tms->tm_mday);
    st.wHour = static_cast<uint16_t>(tms->tm_hour);
    st.wMinute = static_cast<uint16_t>(tms->tm_min);
    st.wSecond = static_cast<uint16_t>(tms->tm_sec);
    st.wMilliseconds = static_cast<uint16_t>(ts.tv_nsec / 1000000);
#elif _WIN32
    ::GetLocalTime( &st );
#endif

    return std::format(
	    "{}{:02}{:02}_{:02}{:02}{:03}",
        st.wYear,
        st.wMonth,
        st.wDay,
        st.wHour,
	    st.wMinute,
	    st.wMilliseconds);
}

std::string filename_scenery() {

    auto extension = Global.SceneryFile.rfind( '.' );
    if( extension != std::string::npos ) {
        return Global.SceneryFile.substr( 0, extension );
    }
    else {
        return Global.SceneryFile;
    }
}

namespace
{
// what every thread logs, until the log service writes it out
log_queue &logged_lines()
{
	static log_queue lines;
	return lines;
}
// the last lines of the log, for the log panel of the user interface: the log service adds them, the ui thread reads them
struct scrollback_lines
{
	std::mutex mutex;
	std::deque<std::string> lines;
};
scrollback_lines &scrollback()
{
	static scrollback_lines kept;
	return kept;
}
// set once the settings are read: the files are named by them (multiplelogs, the scenery)
std::atomic<bool> &log_files_open()
{
	static std::atomic<bool> open{false};
	return open;
}

void add_to_scrollback(std::string const &Line)
{
	auto &kept{scrollback()};
	std::scoped_lock lock(kept.mutex);
	kept.lines.emplace_back(Line);
	if (kept.lines.size() > 200)
		kept.lines.pop_front();
}

void write_log_lines(std::deque<std::pair<std::string, bool>> const &Lines)
{
	for (auto const &[msg, isError] : Lines)
	{
		// log to file
		if (Global.iWriteLogEnabled & 1)
		{
			if (!output.is_open())
			{
				std::string const filename { log_file_name(log_file::log, Global.MultipleLogs, filename_scenery(), filename_date()) };
				output.open(filename, std::ios::trunc);
				crashdump_set_log_file(crashdump_log_file::log, filename);
				// the stack of a crash on Linux goes to the end of this file
				crash_signals::set_log_path(filename);
			}
			output << msg << "\n";
		}

		// log to scrollback imgui
		add_to_scrollback(msg);

		// log to console; not in test mode, where the standard output carries the result of the test only
		if ((Global.iWriteLogEnabled & 2) && false == Global.test.enabled)
		{
			if (isError)
				printf("\033[1;37;41m%s\033[0m\n", msg.c_str());
			else
				printf("\033[32m%s\033[0m\n", msg.c_str());
		}
	}

	// the lines of the pass written out together, rather than one by one: at most the 50 ms of a pass after they're logged
	// (and a crash report takes the last lines from crashdump_note_log() anyway)
	if (output.is_open())
		output.flush();
}

void write_error_lines(std::deque<std::string> const &Lines)
{
	if (Lines.empty() || !(Global.iWriteLogEnabled & 1))
		return;

	if (!errors.is_open())
	{
		std::string const filename { log_file_name(log_file::errors, Global.MultipleLogs, filename_scenery(), filename_date()) };
		errors.open(filename, std::ios::trunc);
		crashdump_set_log_file(crashdump_log_file::errors, filename);
		errors << "EU07.EXE " + Global.asVersion << "\n";
	}

	for (auto const &msg : Lines)
		errors << msg << "\n";
	errors.flush();
}
} // namespace

void StopLogService()
{
	// wakes the log service, which writes what is left at once rather than after its pause
	logged_lines().stop();
}

void OpenLogFiles()
{
	log_files_open() = true;
}

std::vector<std::string> log_scrollback_lines()
{
	auto &kept{scrollback()};
	std::scoped_lock lock(kept.mutex);
	return {kept.lines.begin(), kept.lines.end()};
}

void LogService()
{
	constexpr std::chrono::milliseconds pass_pause{50};
	// one more pass after the stop, so what came just before it gets written too
	for (bool last{false}; false == last;)
	{
		last = logged_lines().stopped();
		// what is logged before the settings are read waits for them, or it would open (and empty) the shared log.txt
		// of a run that writes its own files in logs/. a start that stops before that writes it anyway
		if (false == log_files_open() && false == last)
		{
			logged_lines().wait_for(pass_pause);
			continue;
		}
		// the lines are taken all at once and written with the queue free: no thread that logs waits for the files
		auto const lines{logged_lines().take()};
		write_log_lines(lines.log);
		write_error_lines(lines.errors);

		if (!last)
			logged_lines().wait_for(pass_pause);
	}
}


namespace
{
// set on a thread which reads again what was logged once already (SetLogMuted())
thread_local bool logMuted{false};
} // namespace

void SetLogMuted(bool const Muted)
{
	logMuted = Muted;
}

bool ShouldSkipLog(std::string_view str, logtype type)
{
	return logMuted || str.empty() ||
		   TestFlag(Global.DisabledLogTypes, static_cast<unsigned int>(type));
}

std::string FormatLogMessage(std::string_view str)
{
	const auto now = std::chrono::steady_clock::now();
	const auto elapsed = now - Global.startTimestamp;
	const double seconds = std::chrono::duration<double>(elapsed).count();

	return std::format("[ {:8.3f} ]\t\t{}", seconds, str);
}

namespace
{
// where this thread records what it logs, when it does (RecordLogs())
std::vector<RecordedLog> *&recorded_lines()
{
	thread_local std::vector<RecordedLog> *lines{nullptr};
	return lines;
}
} // namespace

void WriteLog(std::string_view str, logtype type, bool isError)
{
	if (ShouldSkipLog(str, type))
		return;
	if (auto *const recorded{recorded_lines()}; recorded != nullptr)
	{
		recorded->emplace_back(std::string{str}, type, false, isError);
		return;
	}

	// noted for a crash report at once, rather than by the log service, which may not get to it before a crash
	logged_lines().push_log(FormatLogMessage(str), isError, crashdump_note_log);
}

void ErrorLog(std::string_view str, logtype type)
{
	if (ShouldSkipLog(str, type))
		return;
	if (auto *const recorded{recorded_lines()}; recorded != nullptr)
	{
		recorded->emplace_back(std::string{str}, type, true, false);
		return;
	}

	logged_lines().push_error(FormatLogMessage(str));
}

void RecordLogs(std::vector<RecordedLog> *Lines)
{
	recorded_lines() = Lines;
}

void LogRecorded(std::span<RecordedLog const> Lines)
{
	for (auto const &line : Lines)
	{
		if (line.error)
			ErrorLog(std::string_view{line.text}, line.type);
		else
			WriteLog(std::string_view{line.text}, line.type, line.shownAsError);
	}
}

void WriteLog(const char* str, logtype type, bool isError)
{
	if (str == nullptr || *str == '\0')
		return;

	WriteLog(std::string_view{str}, type, isError);
}

void ErrorLog(const char* str, logtype type)
{
	if (str == nullptr || *str == '\0')
		return;

	ErrorLog(std::string_view{str}, type);
}


void Error(const std::string &asMessage, bool /*box*/)
{
    ErrorLog(asMessage);
}

void Error(const char *&asMessage, bool /*box*/)
{
    ErrorLog(asMessage);
    WriteLog(asMessage);
}

void ErrorLog(const std::string &str, logtype const Type )
{
    ErrorLog( str.c_str(), Type );
    WriteLog( str.c_str(), Type, true );
}

void WriteLog(const std::string &str, logtype const Type )
{ // Ra: wersja z AnsiString jest zamienna z Error()
    WriteLog( str.c_str(), Type );
};

void CommLog(const char *str)
{ // Ra: warunkowa rejestracja komunikatów
    WriteLog(str);
    // the separate comms.txt log (debuglog flag 4) is no longer written
};

void CommLog(const std::string &str)
{ // Ra: wersja z AnsiString jest zamienna z Error()
    WriteLog(str);
};

//---------------------------------------------------------------------------
