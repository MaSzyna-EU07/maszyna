/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <span>
#include <string>
#include <string_view>
#include <vector>

enum class logtype : unsigned int {

    generic = 1 << 0,
    file = 1 << 1,
    model = 1 << 2,
    texture = 1 << 3,
    lua = 1 << 4,
    material = 1 << 5,
    shader = 1 << 6,
    net = 1 << 7,
    sound = 1 << 8,
    traction = 1 << 9,
    powergrid = 1 << 10,
};
// writes the log until StopLogService(), and all of it that came before
void LogService();
void StopLogService();
// the settings are read: the log files can be named and written from now on; until then the log service keeps what
// is logged
void OpenLogFiles();
void WriteLog( const char *str, logtype const Type = logtype::generic, bool isError = false );
void Error( const std::string &asMessage, bool box = false );
void Error( const char* &asMessage, bool box = false );
void ErrorLog( const std::string &str, logtype const Type = logtype::generic );
void WriteLog( const std::string &str, logtype const Type = logtype::generic );
void CommLog( const char *str );
void CommLog( const std::string &str );
// nothing the calling thread logs is written while it's set: for a thread which reads again what was read, and logged, once
void SetLogMuted( bool Muted );
// whether it is, for the calling thread
bool LogMuted();

// the last lines of the log, for the log panel; a copy, as the log service adds to them meanwhile
std::vector<std::string> log_scrollback_lines();

// a line logged by a thread which records what it logs (RecordLogs()), for another thread to log in its place
struct RecordedLog {
    std::string text;
    logtype type;
    bool error; // logged by ErrorLog(), into the file of the errors too
    bool shownAsError; // logged by WriteLog() as an error
};
// what this thread logs goes into Lines rather than into the log while they're set; nullptr logs again. gives the lines set before
std::vector<RecordedLog> *RecordLogs( std::vector<RecordedLog> *Lines );
// records what this thread logs into Lines while it lives (RecordLogs()), then goes back to what the thread did before
class LogRecording {
public:
    explicit LogRecording( std::vector<RecordedLog> *Lines ) : m_previous { RecordLogs( Lines ) } {}
    ~LogRecording() { RecordLogs( m_previous ); }
    LogRecording( LogRecording const & ) = delete;
    LogRecording &operator=( LogRecording const & ) = delete;

private:
    std::vector<RecordedLog> *m_previous;
};
// logs the lines another thread recorded, as that thread would have logged them
void LogRecorded( std::span<RecordedLog const> Lines );
// the line goes into the lines this thread records, if it records (RecordLogs()); false when it doesn't, for the log
bool RecordedLine( std::string_view Text, logtype Type, bool Error, bool ShownAsError );
// a line of WriteLog(), as an error (ShownAsError) or not, and one of ErrorLog(), into the lines this thread records: the kinds
// LogRecorded() logs them again as. false when the thread doesn't record, for the log
bool RecordedWriteLog( std::string_view Text, logtype Type, bool ShownAsError );
bool RecordedErrorLog( std::string_view Text, logtype Type );
