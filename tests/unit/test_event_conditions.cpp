#include "stdafx.h"
#include "doctest.h"

#include "utilities/comparison.h"
#include "utilities/parser.h"
#include "world/Event.h"

#include <algorithm>
#include <cctype>
#include <sstream>
#include <string>
#include <vector>

// the lines logged while capture is on, kept by the engine stubs (engine_stubs.cpp)
void unit_tests_log_capture(bool Enabled);
std::vector<std::string> unit_tests_logged_lines();

// the condition block of the multiple and updatevalues events (world/eventconditions.cpp): the scenery editor writes
// the conditions of the events back with export_as_text(), and what it writes has to read back as the same conditions

namespace {

// the conditions are a part of the event, open to its kinds only
struct event_kind : basic_event {
	using basic_event::event_conditions;
};
using conditions = event_kind::event_conditions;

// the log capture is on while the object lives, so a failed REQUIRE doesn't leave it on for the cases after it
class log_capture {
public:
	log_capture() { unit_tests_log_capture(true); }
	~log_capture() { unit_tests_log_capture(false); }
	log_capture(log_capture const &) = delete;
	log_capture &operator=(log_capture const &) = delete;
};

// the conditions of an event text, read the way the events read them: the parser stands on the word 'condition'
conditions read(std::string const &Text) {
	cParser parser(Text, cParser::buffer_TEXT);
	parser.getTokens();
	REQUIRE(parser.peek() == "condition");
	conditions result;
	result.deserialize(parser, "test");
	// the reading stops at the next keyword of the event and leaves it for the event
	CHECK(parser.peek() == "endevent");
	return result;
}

std::string write(conditions const &Conditions) {
	std::ostringstream output;
	Conditions.export_as_text(output);
	return output.str();
}

// the conditions written and read again
conditions write_and_read(conditions const &Conditions) {
	return read(write(Conditions) + "endevent");
}

void check_same(conditions const &Read, conditions const &Expected) {
	CHECK(Read.flags == Expected.flags);
	CHECK(Read.probability == Expected.probability);
	CHECK(Read.memcompare_pass == Expected.memcompare_pass);
	CHECK(Read.memcompare_text == Expected.memcompare_text);
	CHECK(Read.memcompare_text_operator == Expected.memcompare_text_operator);
	CHECK(Read.memcompare_value1 == Expected.memcompare_value1);
	CHECK(Read.memcompare_value1_operator == Expected.memcompare_value1_operator);
	CHECK(Read.memcompare_value2 == Expected.memcompare_value2);
	CHECK(Read.memcompare_value2_operator == Expected.memcompare_value2_operator);
}

comparison_operator const operators[]{comparison_operator::equal, comparison_operator::not_equal, comparison_operator::lt,
                                      comparison_operator::gt, comparison_operator::lt_eq, comparison_operator::gt_eq};
comparison_pass const passes[]{comparison_pass::all, comparison_pass::any, comparison_pass::none};

// memcompareex with the pass and the operator, and the compared values the bits of Used say, reads back the same
void checkMemcompareex(comparison_pass const Pass, comparison_operator const Op, unsigned int const Used) {
	std::string text{"condition memcompareex " + to_string(Pass)};
	text += (Used & 1) ? " " + to_string(Op) + " Zajety_tor" : std::string{" *"};
	text += (Used & 2) ? " " + to_string(Op) + " -3.25" : std::string{" *"};
	text += (Used & 4) ? " " + to_string(Op) + " 1250" : std::string{" *"};
	text += " endevent";
	CAPTURE(text);
	auto const conditions{read(text)};
	CHECK(conditions.flags == Used);
	if (Used == 0) {
		// nothing compared is no condition, and no condition is written
		CHECK(write(conditions).empty());
		return;
	}
	check_same(write_and_read(conditions), conditions);
}

} // namespace

TEST_CASE("event conditions: each comparison operator and pass is written as the word that reads back as it") {
	for (auto const op : operators) {
		CAPTURE(to_string(op));
		CHECK(comparison_operator_from_string(to_string(op)) == op);
	}
	CHECK(to_string(comparison_operator::gt_eq) == ">=");
	for (auto const pass : passes) {
		CAPTURE(to_string(pass));
		CHECK(comparison_pass_from_string(to_string(pass)) == pass);
	}
}

TEST_CASE("event conditions: memcompareex is written as the pass, then the operator before each compared value") {
	auto const conditions{read("condition memcompareex any != Blokada >= 1 < 2.5 endevent")};
	CHECK(conditions.memcompare_pass == comparison_pass::any);
	CHECK(conditions.memcompare_text == "Blokada");
	CHECK(conditions.memcompare_text_operator == comparison_operator::not_equal);
	CHECK(conditions.memcompare_value1_operator == comparison_operator::gt_eq);
	CHECK(conditions.memcompare_value2_operator == comparison_operator::lt);
	CHECK(write(conditions) == "condition memcompareex any != Blokada >= 1.000000 < 2.500000 ");
	check_same(write_and_read(conditions), conditions);
}

TEST_CASE("event conditions: memcompareex reads back the same for every pass, operator and left out value") {
	for (auto const pass : passes) {
		for (auto const op : operators) {
			for (unsigned int used{0}; used < 8; ++used) {
				checkMemcompareex(pass, op, used);
			}
		}
	}
}

TEST_CASE("event conditions: the old memcompare is written as memcompareex all with == and reads back the same") {
	auto const conditions{read("condition memcompare Wolny * 3 endevent")};
	CHECK(write(conditions) == "condition memcompareex all == Wolny * == 3.000000 ");
	check_same(write_and_read(conditions), conditions);

	auto const all{read("condition memcompare Wolny 1 0 endevent")};
	check_same(write_and_read(all), all);
}

TEST_CASE("event conditions: the track and probability conditions read back along with the comparison") {
	auto const conditions{read("condition trackoccupied trackfree probability 0.25 memcompareex none <= 3 * > -1.5 endevent")};
	CHECK(conditions.flags == (basic_event::flags::track_busy | basic_event::flags::track_free | basic_event::flags::probability |
	                           basic_event::flags::text | basic_event::flags::value2));
	check_same(write_and_read(conditions), conditions);

	auto const probability{read("condition probability 0.5 endevent")};
	CHECK(write(probability) == "condition probability 0.5 ");
	check_same(write_and_read(probability), probability);
}

TEST_CASE("event conditions: an event without conditions writes none") {
	CHECK(write(conditions{}).empty());
}

TEST_CASE("event conditions: a word the reader doesn't know is logged with the event and skipped") {
	log_capture const capture;
	// a name after trackfree: the track test takes the targets of the event, the name is skipped
	auto const result{read("condition trackfree SomeTrack endevent")};
	auto lines{unit_tests_logged_lines()};

	CHECK(result.flags == basic_event::flags::track_free);
	REQUIRE(lines.size() == 1);
	// the parser may give the word in lower case
	auto &line{lines.front()};
	std::ranges::transform(line, line.begin(), [](unsigned char const Char) { return static_cast<char>(std::tolower(Char)); });
	CHECK(line.find("\"test\"") != std::string::npos);
	CHECK(line.find("\"sometrack\"") != std::string::npos);
	CHECK(line.find("unknown word") != std::string::npos);
}

TEST_CASE("event conditions: the known words log nothing") {
	log_capture const capture;
	auto const result{read("condition trackoccupied probability 0.5 memcompareex any == 1 * * endevent")};
	auto const lines{unit_tests_logged_lines()};

	CHECK(result.flags == (basic_event::flags::track_busy | basic_event::flags::probability | basic_event::flags::text));
	CHECK(lines.empty());
}
