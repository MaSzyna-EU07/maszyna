/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the lines a thread records rather than logs (RecordLogs()), and logs again on another thread (LogRecorded()), apart from the log
// itself (Logs.cpp) so that the unit tests link them

#include "stdafx.h"
#include "utilities/Logs.h"

#include <utility>

// the log's own (Logs.cpp; stubs in the unit tests), not in Logs.h: there an ErrorLog() of a std::string_view makes ErrorLog( "...",
// Type ) ambiguous
void WriteLog(std::string_view str, logtype type, bool isError);
void ErrorLog(std::string_view str, logtype type);

namespace
{
// where this thread records what it logs, when it does (RecordLogs())
std::vector<RecordedLog> *&recorded_lines()
{
	thread_local std::vector<RecordedLog> *lines{nullptr};
	return lines;
}
} // namespace

bool RecordedLine(std::string_view const Text, logtype const Type, bool const Error, bool const ShownAsError)
{
	auto *const recorded{recorded_lines()};
	if (recorded == nullptr)
		return false;
	recorded->emplace_back(std::string{Text}, Type, Error, ShownAsError);
	return true;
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

bool RecordedWriteLog(std::string_view const Text, logtype const Type, bool const ShownAsError)
{
	return RecordedLine(Text, Type, false, ShownAsError);
}

bool RecordedErrorLog(std::string_view const Text, logtype const Type)
{
	return RecordedLine(Text, Type, true, false);
}

std::vector<RecordedLog> *RecordLogs(std::vector<RecordedLog> *Lines)
{
	return std::exchange(recorded_lines(), Lines);
}
