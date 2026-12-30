#include "stdafx.h"
#include "doctest.h"
#include "golden_text.h"
#include "logcapture.h"
#include "scenery_stubs.h"

#include "utilities/Globals.h"
#include "utilities/parser.h"
#include "world/EvLaunch.h"
#include "world/MemCell.h"

#include <format>
#include <sstream>
#include <string>
#include <vector>

// TEventLauncher::Load(): the definitions of event launchers as the sceneries give them, each of the ways the key, the events, the
// condition and the time are read. what a launcher took from its definition goes into a text whole: its members, the ones only its
// export and the comparison with its memory cell show, the lines logged and the words of the scenery it left for the next reader

namespace {

struct offset_guard {
	explicit offset_guard(float const Offset) { Global.ScenarioTimeOffset = Offset; }
	~offset_guard() { Global.ScenarioTimeOffset = before; }
	offset_guard(offset_guard const &) = delete;
	offset_guard &operator=(offset_guard const &) = delete;
	float before{Global.ScenarioTimeOffset};
};

// the text with the bytes which aren't letters, as an export has them for the keys of the radio messages, in their codes
std::string printable(std::string const &Text) {
	std::string result;
	for (auto const character : Text) {
		auto const code{static_cast<unsigned char>(character)};
		result += code == '\n' || (code >= 0x20 && code < 0x7f) ? std::string{character} : std::format("<{:02x}>", code);
	}
	return result;
}

std::string described(TEventLauncher &Launcher, std::string const &Definition) {
	test::log_capture const log;
	cParser parser{Definition};
	std::ostringstream text;
	text.precision(17);
	text << "definition " << Definition << "\nloaded " << Launcher.Load(&parser) << " left";
	for (auto token{parser.getToken<std::string>()}; false == token.empty(); token = parser.getToken<std::string>()) {
		text << " [" << token << "]";
	}
	text << "\nradius " << Launcher.range_squared() << " key " << Launcher.key() << " events [" << Launcher.first_event_name() << "] [" << Launcher.second_event_name() << "] cell ["
	     << Launcher.condition().cell << "] mask " << Launcher.condition().mask << " train " << Launcher.is_train_triggered() << " global " << Launcher.IsGlobal() << " radio " << Launcher.IsRadioActivated() << "\n";
	// the text and the values of the condition, as the memory cell is asked about them
	TMemCell cell{scene::node_data{}};
	Launcher.memory_cell( &cell );
	test::memcellQuestions().clear();
	text << "condition " << Launcher.check_conditions();
	for (auto const &question : test::memcellQuestions()) {
		text << " [" << question.text << "] " << question.value1 << ' ' << question.value2 << ' ' << question.mask;
	}
	Launcher.memory_cell( nullptr );
	text << "\nexport ";
	Launcher.export_as_text(text);
	for (auto const &line : log.lines()) {
		text << "log " << line << "\n";
	}
	return printable(text.str());
}

// a launcher made of a definition, with the lines logged, among them the hour it goes off at
struct loaded_launcher {
	TEventLauncher launcher{scene::node_data{}};
	std::vector<std::string> log;
	std::vector<std::string> left; // the words after the definition

	explicit loaded_launcher(cParser &Parser) {
		test::log_capture const logged;
		launcher.Load(&Parser);
		for (auto token{Parser.getToken<std::string>()}; false == token.empty(); token = Parser.getToken<std::string>()) {
			left.push_back(token);
		}
		log = logged.lines();
	}
	std::string exported() const {
		std::ostringstream text;
		text.precision(17);
		launcher.export_as_text(text);
		return text.str();
	}
	std::string condition() {
		TMemCell cell{scene::node_data{}};
		launcher.memory_cell( &cell );
		test::memcellQuestions().clear();
		launcher.check_conditions();
		launcher.memory_cell( nullptr );
		std::string text;
		for (auto const &question : test::memcellQuestions()) {
			text += std::format("[{}] {} {} {}", question.text, question.value1, question.value2, question.mask);
		}
		return text;
	}
};

void check_read_back(std::string const &Definition) {
	CAPTURE(Definition);
	cParser definition{Definition};
	loaded_launcher first{definition};
	auto const text{first.exported()};
	CAPTURE(printable(text));
	cParser exported{text};
	exported.getTokens(8); // node, its range and name, the kind and the location, which the scenery reads itself
	loaded_launcher second{exported};
	CHECK(second.launcher.range_squared() == doctest::Approx(first.launcher.range_squared()));
	CHECK(second.launcher.key() == first.launcher.key());
	CHECK(second.launcher.first_event_name() == first.launcher.first_event_name());
	CHECK(second.launcher.second_event_name() == first.launcher.second_event_name());
	CHECK(second.launcher.condition().cell == first.launcher.condition().cell);
	CHECK(second.launcher.condition().mask == first.launcher.condition().mask);
	CHECK(second.launcher.is_train_triggered() == first.launcher.is_train_triggered());
	CHECK(second.launcher.IsGlobal() == first.launcher.IsGlobal());
	CHECK(second.launcher.IsRadioActivated() == first.launcher.IsRadioActivated());
	CHECK(second.condition() == first.condition());
	CHECK(second.log == first.log);
	CHECK(second.exported() == text);
	// "traintriggered" closes a definition for Load(), which leaves the "end" after it
	CHECK(second.left == (first.launcher.is_train_triggered() ? std::vector<std::string>{"end"} : std::vector<std::string>{}));
}

std::string described(std::string const &Definition) {
	TEventLauncher launcher{scene::node_data{.range_max = 0.0}};
	return described(launcher, Definition) + "\n";
}

} // namespace

TEST_CASE("event launcher: the key, the radius and the events of a definition") {
	std::string text;
	for (std::string const key : {"none", "a", "z", "Q", "5", "[", "{", "radio_call1", "radio_call3", "65", "90", "91", "97", "113", "122", "123", "200", "-3", "word"}) {
		text += described("50 " + key + " -5 first second end");
	}
	for (std::string const radius : {"-1", "0", "0.5", "300.25"}) {
		text += described(radius + " none -5 first second end");
	}
	text += described("50 none -5 first end next words");
	text += described("50 none -5 first second end next words");
	text += described("50 none -5 first none end next words");
	text += described("50 none -5 first traintriggered next words");
	text += described("50 none -5 first second traintriggered next words");
	text += described("50 none -5 first");
	test::check_golden_text("event_launcher/events", text);
}

TEST_CASE("event launcher: an exported launcher reads back as it was") {
	std::vector<std::string> keys{"none", "radio_call1", "radio_call3"};
	for (auto code{-5}; code <= 'z'; ++code) {
		keys.push_back(std::format("{:02}", code));
	}
	for (auto letter{'a'}; letter <= 'z'; ++letter) {
		keys.emplace_back(1, letter);
	}
	for (auto digit{'0'}; digit <= '9'; ++digit) {
		keys.emplace_back(1, digit);
	}
	for (auto const &key : keys) {
		check_read_back("50 " + key + " -5 first second end");
	}
	for (float const offset : {0.f, 1.5f, -13.25f}) {
		offset_guard const guard{offset};
		CAPTURE(offset);
		for (auto hour{0}; hour < 24; ++hour) {
			for (auto const minute : {0, 5, 9, 10, 30, 59}) {
				check_read_back(std::format("-1 none {}{:02} first second end", hour, minute));
			}
		}
		for (std::string const time : {"0", "0.5", "-0.5", "-5", "-10000", "1275", "2400", "10000"}) {
			check_read_back("-1 a " + time + " first end");
		}
	}
	check_read_back("50 q 905 first condition cell text 1.5 -2.25 end");
	check_read_back("50 65 -5 first second condition cell * * 3 traintriggered");
	check_read_back("50 radio_call3 1205 first traintriggered");
}

TEST_CASE("event launcher: exported to a stream as it comes, a place far from the origin keeps its centimetres") {
	TEventLauncher launcher{scene::node_data{}};
	launcher.location({123456.789, 210.25, -98765.432});
	std::ostringstream text;
	launcher.export_as_text(text);
	CHECK(text.str().find(" 123456.789 210.25 -98765.432 ") != std::string::npos);
	// what is written after it has the digits it had
	CHECK(text.precision() == std::ostringstream{}.precision());
}

TEST_CASE("event launcher: the condition of a definition") {
	std::string text;
	for (std::string const start : {"50 none -5 first ", "50 none -5 first second "}) {
		text += described(start + "condition cell * * * end next words");
		text += described(start + "condition cell text 1.5 -2.25 end next words");
		text += described(start + "condition cell text * 3 end next words");
		text += described(start + "condition cell * 4 * end next words");
		text += described(start + "condition cell * * 5 traintriggered next words");
		text += described(start + "condition cell text word 0 traintriggered end next words");
	}
	// definitions cut short: a word which isn't there leaves the one before it
	for (std::string const cut : {"condition", "condition cell", "condition cell text", "condition cell text 1.5", "condition cell text 1.5 -2.25", "condition cell *", "condition cell * 4", "condition traintriggered"}) {
		text += described("50 none -5 first second " + cut);
	}
	// a launcher given another definition: what the second one leaves alone stays
	TEventLauncher launcher{scene::node_data{.range_max = 0.0}};
	text += described(launcher, "50 a -5 first second condition cell text 1.5 -2.25 traintriggered");
	text += described(launcher, "-1 none 0 third end");
	text += described(launcher, "20 none 1215 fourth condition other * * * end");
	test::check_golden_text("event_launcher/condition", text);
}

TEST_CASE("event launcher: the interval and the hour of a definition") {
	std::string text;
	for (float const offset : {0.f, 1.5f, -13.25f, 0.005f}) { // the last one less than half a minute, which is no shift
		offset_guard const guard{offset};
		text += "offset " + test::number(offset) + "\n";
		for (std::string const time : {"-5", "-0.5", "0", "5", "0.5", "905", "1230", "2359", "2400", "10000"}) {
			text += described("-1 none " + time + " first end");
			text += described("-1 none " + time + " first second end");
		}
	}
	test::check_golden_text("event_launcher/time", text);
}
