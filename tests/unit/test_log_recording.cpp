#include "stdafx.h"
#include "doctest.h"

// the lines a thread records rather than logs (utilities/LogRecording.cpp): a worker thread which parses a model or reads a
// texture or a sound ahead of the load records what it logs, and the thread which loads the scenery logs it where it takes
// the result (LogRecorded(), with the log itself), so that the log reads the same whatever order the workers ran in

#include "utilities/Logs.h"

#include <algorithm>
#include <thread>
#include <vector>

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
