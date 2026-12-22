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
	text << "\nradius " << Launcher.dRadius << " key " << Launcher.key() << " events [" << Launcher.asEvent1Name << "] [" << Launcher.asEvent2Name << "] cell ["
	     << Launcher.asMemCellName << "] mask " << Launcher.iCheckMask << " train " << Launcher.train_triggered << " global " << Launcher.IsGlobal() << " radio " << Launcher.IsRadioActivated() << "\n";
	// the text and the values of the condition, as the memory cell is asked about them
	TMemCell cell{scene::node_data{}};
	Launcher.MemCell = &cell;
	test::memcellQuestions().clear();
	text << "condition " << Launcher.check_conditions();
	for (auto const &question : test::memcellQuestions()) {
		text << " [" << question.text << "] " << question.value1 << ' ' << question.value2 << ' ' << question.mask;
	}
	Launcher.MemCell = nullptr;
	text << "\nexport ";
	Launcher.export_as_text(text);
	for (auto const &line : log.lines()) {
		text << "log " << line << "\n";
	}
	return printable(text.str());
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
	for (float const offset : {0.f, 1.5f, -13.25f, 0.01f}) {
		offset_guard const guard{offset};
		text += "offset " + test::number(offset) + "\n";
		for (std::string const time : {"-5", "-0.5", "0", "5", "0.5", "905", "1230", "2359", "2400", "10000"}) {
			text += described("-1 none " + time + " first end");
			text += described("-1 none " + time + " first second end");
		}
	}
	test::check_golden_text("event_launcher/time", text);
}
