#include "stdafx.h"
#include "doctest.h"

// the lines a thread records rather than logs (utilities/LogRecording.cpp): a worker thread which parses a model or reads a
// texture or a sound ahead of the load records what it logs, and the thread which loads the scenery logs it where it takes
// the result (LogRecorded(), with the log itself), so that the log reads the same whatever order the workers ran in

#include "utilities/Logs.h"

#include <algorithm>
#include <string>
#include <thread>
#include <vector>

// the lines logged while the tests capture them (engine_stubs.cpp)
void unit_tests_log_capture(bool Enabled);
std::vector<std::string> unit_tests_logged_lines();
std::string unit_tests_logged_kinds();

TEST_CASE("log recording: a thread records what it logs while it records, and only that thread")
{
	std::vector<RecordedLog> lines;
	CHECK_FALSE(RecordedLine("before", logtype::model, false, false));
	RecordLogs(&lines);
	CHECK(RecordedLine("parsed", logtype::model, false, false));
	CHECK(RecordedLine("bad model", logtype::model, true, false));
	CHECK(RecordedLine("shown as an error", logtype::texture, false, true));
	// another thread logs as ever
	bool elsewhere{true};
	std::jthread{[&elsewhere]() { elsewhere = RecordedLine("elsewhere", logtype::generic, false, false); }}.join();
	CHECK_FALSE(elsewhere);
	RecordLogs(nullptr);
	CHECK_FALSE(RecordedLine("after", logtype::model, false, false));

	REQUIRE(lines.size() == 3);
	CHECK(lines[0].text == "parsed");
	CHECK(lines[0].type == logtype::model);
	CHECK_FALSE(lines[0].error);
	CHECK(lines[1].text == "bad model");
	CHECK(lines[1].error);
	CHECK_FALSE(lines[1].shownAsError);
	CHECK(lines[2].type == logtype::texture);
	CHECK(lines[2].shownAsError);
}

TEST_CASE("log recording: each worker records into its own lines")
{
	std::vector<RecordedLog> first;
	std::vector<RecordedLog> second;
	auto const worker = [](std::vector<RecordedLog> *Lines, char const *Text) {
		RecordLogs(Lines);
		for (int line = 0; line < 100; ++line)
			RecordedLine(Text, logtype::model, false, false);
		RecordLogs(nullptr);
	};
	{
		std::jthread one{worker, &first, "one"};
		std::jthread two{worker, &second, "two"};
	}
	REQUIRE(first.size() == 100);
	REQUIRE(second.size() == 100);
	CHECK(std::ranges::all_of(first, [](RecordedLog const &Line) { return Line.text == "one"; }));
	CHECK(std::ranges::all_of(second, [](RecordedLog const &Line) { return Line.text == "two"; }));
}

TEST_CASE("log recording: a recording inside another records into its own lines, then into the outer ones again")
{
	std::vector<RecordedLog> outer;
	std::vector<RecordedLog> inner;
	{
		log_recording const recording{&outer};
		RecordedLine("outer before", logtype::model, false, false);
		{
			log_recording const nested{&inner};
			RecordedLine("inner", logtype::texture, false, false);
		}
		RecordedLine("outer after", logtype::model, false, false);
	}
	CHECK_FALSE(RecordedLine("after", logtype::model, false, false));

	REQUIRE(outer.size() == 2);
	CHECK(outer[0].text == "outer before");
	CHECK(outer[1].text == "outer after");
	REQUIRE(inner.size() == 1);
	CHECK(inner[0].text == "inner");
}

TEST_CASE("log recording: the lines a worker recorded are logged by the thread which takes them, in the order recorded")
{
	std::vector<RecordedLog> lines;
	std::jthread{[&lines]() {
		log_recording const recording{&lines};
		RecordedLine("parsed", logtype::model, false, false);
		RecordedLine("bad model", logtype::model, true, false);
		RecordedLine("shown as an error", logtype::texture, false, true);
	}}.join();

	unit_tests_log_capture(true);
	LogRecorded(lines);
	auto const logged{unit_tests_logged_lines()};
	auto const kinds{unit_tests_logged_kinds()};
	unit_tests_log_capture(false);
	CHECK(logged == std::vector<std::string>{"parsed", "bad model", "shown as an error"});
	// a line of ErrorLog() by ErrorLog() again, one of WriteLog() as an error by WriteLog() as an error
	CHECK(kinds == "-E!");
}

TEST_CASE("log recording: WriteLog() and ErrorLog() record their lines as the kinds LogRecorded() logs them again as")
{
	std::vector<RecordedLog> lines;
	CHECK_FALSE(RecordedWriteLog("not recording", logtype::model, false));
	CHECK_FALSE(RecordedErrorLog("not recording", logtype::model));
	{
		log_recording const recording{&lines};
		CHECK(RecordedWriteLog("written", logtype::model, false));
		CHECK(RecordedWriteLog("written as an error", logtype::texture, true));
		CHECK(RecordedErrorLog("an error", logtype::sound));
	}
	REQUIRE(lines.size() == 3);
	CHECK_FALSE(lines[0].error);
	CHECK_FALSE(lines[0].shownAsError);
	CHECK_FALSE(lines[1].error);
	CHECK(lines[1].shownAsError);
	CHECK(lines[1].type == logtype::texture);
	CHECK(lines[2].error);
	CHECK_FALSE(lines[2].shownAsError);
	CHECK(lines[2].type == logtype::sound);
}
