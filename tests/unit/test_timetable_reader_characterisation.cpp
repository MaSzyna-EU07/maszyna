#include "stdafx.h"
#include "doctest.h"
#include "logcapture.h"

#include "world/timetablereader.h"

#include <algorithm>
#include <cstdint>
#include <format>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

// what Mtable::read_timetable() (world/timetablereader.cpp) makes of a timetable, written down in full: the error it
// returns, every field of what it read, the lines it logs and where it leaves the stream. the texts below go through
// every branch of the reader, and the sweeps at the end through the ways a file can be cut short or damaged, so that a
// change to the reader which reads any file another way shows here

namespace {

// a timetable with all the reader knows: the rows of the header, a station with and without each of its columns, the
// line speed given and changed in each of the three rows of a station, a station ware of more than one word
std::string const fullTimetable{
    " ___________________________________________________________________\n"
    "[ Rodzaj i numer pociagu                         | Os1234           ]\n"
    "[ Kategoria                                      | Os               ]\n"
    "[ Nazwa                                          | Halny            ]\n"
    "[ Flagi AI                                       | kierownik=nie, proba_hamulca=nie ]\n"
    "[________________________________________________|__________________]\n"
    "[                                                | G\xF3rna            ]\n"
    "[ Relacja pociagu                                | Dolna            ]\n"
    "[________________________________________________|__________________]\n"
    "[ Wymagany % ciezaru hamujacego                  |  60%             ]\n"
    "[________________________________________________|__________________]\n"
    "[ Seria i obciazenie lokomotywy                  |  EN57  120.5     ]\n"
    "[________________________________________________|__________________]\n"
    "[ 1.13  | 60  | G\xF3rna                            1    |    |        ]\n"
    "[       |     | R2 H                             1  12.47  |        ]\n"
    "[       |     |----------------------------------1---------|--------]\n"
    "[ 5.06  |_____| Srodkowa                         1  12.54  | 7      ]\n"
    "[       | 40  | po,R1,R2                         1  55     | 1      ]\n"
    "[       |     |----------------------------------1---------|--------]\n"
    "[       |     | Mijanka                          1    |    |        ]\n"
    "[  x    |     | pt,R11,Rx,stopien=tak            1  12.58.5  |      ]\n"
    "[       | 50  |----------------------------------1---------|--------]\n"
    "[ 7.5   |     | \xA3\xB9ka_W\xB9ska                       2  3      | 4.5    ]\n"
    "[       |_____|                                  2  13.00  |        ]\n"
    "[  x    | 70  |----------------------------------2---------|-------- ]\n"
    "[ 9.16  |     | Dolna                            2  13.01  | 6      ]\n"
    "[       |     | R3,@                             2    |    |        ]\n"
    "[_______|_____|__________________________________2_________|________]\n"};

std::string replaced(std::string text, std::string_view const from, std::string_view const to) {
	auto const at{text.find(from)};
	REQUIRE(at != std::string::npos);
	text.replace(at, from.size(), to);
	return text;
}

// the bytes outside of the printable ascii as \xNN, so the expected texts stay ascii
std::string printable(std::string_view const text) {
	std::string result;
	for (auto const character : text) {
		if (auto const byte{static_cast<unsigned char>(character)}; byte < 0x20 || byte > 0x7e) {
			result += std::format("\\x{:02X}", byte);
		}
		else {
			result += character;
		}
	}
	return result;
}

std::string flagsText(timetable::service_flags const &flags) {
	auto const one{[](timetable::tristate const flag) {
		if (flag == timetable::tristate::unset) {
			return '-';
		}
		return flag == timetable::tristate::yes ? 'y' : 'n';
	}};
	return {one(flags.central_doors), one(flags.doorstep), one(flags.conductor), one(flags.brake_test)};
}

std::string entryText(Mtable::TMTableEntry const &row) {
	return std::format("{}|{}|{}|{}|{}|{}|{}|{}|{}|{}|{}|{}|{}|{}", row.km, row.vmax, printable(row.StationName), printable(row.StationLabel),
	                   printable(row.StationWare), row.TrackNo, row.Ah, row.Am, row.Dh, row.Dm, row.tm, row.is_maintenance, row.radio_channel,
	                   flagsText(row.flags));
}

// reads the text and writes down all that came of it. the entries of the table which the reader left as they are made
// aren't listed, but for the first one
std::string readAndDump(std::string const &text) {
	std::istringstream input{text};
	Mtable::timetable_data data;
	data.TrainName = "file";
	test::log_capture const capture;
	std::string result;
	try {
		result = std::format("error {}\n", Mtable::read_timetable(input, data));
	} catch (std::logic_error const &) {
		result = "threw\n";
	}
	result += std::format("{}|{}|{}|{}|{}|{}|{}|{}|{}|{}|{}|{}\n", printable(data.TrainName), printable(data.TrainCategory), printable(data.TrainLabel),
	                      printable(data.Relation1), printable(data.Relation2), printable(data.RelationLabel1), printable(data.RelationLabel2), data.BrakeRatio,
	                      printable(data.LocSeries), data.LocLoad, flagsText(data.Flags), data.StationCount);
	auto const untouched{entryText(Mtable::TMTableEntry{})};
	for (auto i{0}; i <= Mtable::MaxTTableSize; ++i) {
		if (auto const entry{entryText(data.TimeTable[i])}; i == 0 || entry != untouched) {
			result += std::format("{}: {}\n", i, entry);
		}
	}
	for (auto const &line : capture.lines()) {
		result += std::format("log: {}\n", printable(line));
	}
	auto const eof{input.eof()};
	auto const fail{input.fail()};
	input.clear();
	result += std::format("stream: eof {} fail {} at {}\n", eof, fail, static_cast<long long>(input.tellg()));
	return result;
}

// where the words of the text are (begin, end): what the reader takes one at a time
std::vector<std::pair<std::size_t, std::size_t>> words(std::string_view const text) {
	std::vector<std::pair<std::size_t, std::size_t>> result;
	auto const *const whitespace{" \t\r\n"};
	auto begin{text.find_first_not_of(whitespace)};
	while (begin != std::string_view::npos) {
		auto const end{std::min(text.find_first_of(whitespace, begin), text.size())};
		result.emplace_back(begin, end);
		begin = text.find_first_not_of(whitespace, end);
	}
	return result;
}

// FNV-1a over the text: the sweeps make more than can be written down here
std::uint64_t digest(std::string_view const text) {
	auto hash{std::uint64_t{14695981039346656037ULL}};
	for (auto const character : text) {
		hash ^= static_cast<unsigned char>(character);
		hash *= std::uint64_t{1099511628211ULL};
	}
	return hash;
}

} // namespace

TEST_CASE("timetable reader characterisation: a timetable with all the reader knows") {
	std::string const expected{R"(error 0
Os1234|Os|Halny|Gorna|Dolna|G\xF3rna|Dolna|60|EN57|120.5|--nn|5
0: 0|60|nowhere|nowhere||1|-1|-1|-1|-1|0|false|-1|--nn
1: 1.13|60|Gorna|G\xF3rna|R2H|1|-1|-1|12|47|0|false|2|--nn
2: 5.06|60|Srodkowa|Srodkowa|po,R1,R2|1|12|54|12|55|1|false|1|--nn
3: 0|50|Mijanka|Mijanka|pt,R11,Rx|1|-1|-1|12|58.5|0|true|-1|-ynn
4: 7.5|50|Laka_Waska|\xA3\xB9ka_W\xB9ska||2|-1|3|13|0|4.5|false|-1|-ynn
5: 9.16|70|Dolna|Dolna|R3,@|2|13|1|13|1|6|false|3|-ynn
stream: eof false fail false at 1975
)"};
	CHECK(readAndDump(fullTimetable) == expected);
}

TEST_CASE("timetable reader characterisation: the start of the file") {
	SUBCASE("an empty first line: nothing is read") {
		std::string const expected{R"(error 0
file|||||||0||0|----|0
0: 0|-1|nowhere|nowhere||1|-1|-1|-1|-1|0|false|-1|----
stream: eof false fail false at 1
)"};
		CHECK(readAndDump("\n" + fullTimetable) == expected);
	}
	SUBCASE("a first line which isn't the top of the box") {
		std::string const expected{R"(error 0
___________________________________________________________________|Os|Halny|Gorna|Dolna|G\xF3rna|Dolna|60|EN57|120.5|--nn|5
0: 0|60|nowhere|nowhere||1|-1|-1|-1|-1|0|false|-1|--nn
1: 1.13|60|Gorna|G\xF3rna|R2H|1|-1|-1|12|47|0|false|2|--nn
2: 5.06|60|Srodkowa|Srodkowa|po,R1,R2|1|12|54|12|55|1|false|1|--nn
3: 0|50|Mijanka|Mijanka|pt,R11,Rx|1|-1|-1|12|58.5|0|true|-1|-ynn
4: 7.5|50|Laka_Waska|\xA3\xB9ka_W\xB9ska||2|-1|3|13|0|4.5|false|-1|-ynn
5: 9.16|70|Dolna|Dolna|R3,@|2|13|1|13|1|6|false|3|-ynn
stream: eof false fail false at 1986
)"};
		CHECK(readAndDump("// rozklad\n" + fullTimetable) == expected);
	}
	SUBCASE("no bracket after the top of the box") {
		std::string const expected{R"(error 0
Os1234|Os|Halny|Gorna|Dolna|G\xF3rna|Dolna|60|EN57|120.5|--nn|5
0: 0|60|nowhere|nowhere||1|-1|-1|-1|-1|0|false|-1|--nn
1: 1.13|60|Gorna|G\xF3rna|R2H|1|-1|-1|12|47|0|false|2|--nn
2: 5.06|60|Srodkowa|Srodkowa|po,R1,R2|1|12|54|12|55|1|false|1|--nn
3: 0|50|Mijanka|Mijanka|pt,R11,Rx|1|-1|-1|12|58.5|0|true|-1|-ynn
4: 7.5|50|Laka_Waska|\xA3\xB9ka_W\xB9ska||2|-1|3|13|0|4.5|false|-1|-ynn
5: 9.16|70|Dolna|Dolna|R3,@|2|13|1|13|1|6|false|3|-ynn
stream: eof false fail false at 1929
)"};
		CHECK(readAndDump(replaced(fullTimetable, "[ Rodzaj i numer pociagu                         |", "Os77")) == expected);
	}
	SUBCASE("another label of the first row") {
		std::string const expected{R"(error 0
Rodzaj|Os|Halny|Gorna|Dolna|G\xF3rna|Dolna|60|EN57|120.5|--nn|5
0: 0|60|nowhere|nowhere||1|-1|-1|-1|-1|0|false|-1|--nn
1: 1.13|60|Gorna|G\xF3rna|R2H|1|-1|-1|12|47|0|false|2|--nn
2: 5.06|60|Srodkowa|Srodkowa|po,R1,R2|1|12|54|12|55|1|false|1|--nn
3: 0|50|Mijanka|Mijanka|pt,R11,Rx|1|-1|-1|12|58.5|0|true|-1|-ynn
4: 7.5|50|Laka_Waska|\xA3\xB9ka_W\xB9ska||2|-1|3|13|0|4.5|false|-1|-ynn
5: 9.16|70|Dolna|Dolna|R3,@|2|13|1|13|1|6|false|3|-ynn
stream: eof false fail false at 1940
)"};
		CHECK(readAndDump(replaced(fullTimetable, "Rodzaj i numer pociagu                         |", "Os78 Rodzaj |")) == expected);
	}
	SUBCASE("an empty file") {
		std::string const expected{R"(error 0
file|||||||0||0|----|0
0: 0|-1|nowhere|nowhere||1|-1|-1|-1|-1|0|false|-1|----
stream: eof true fail true at 0
)"};
		CHECK(readAndDump("") == expected);
	}
}

TEST_CASE("timetable reader characterisation: the rows of the header") {
	SUBCASE("no category, name and flags") {
		auto text{replaced(fullTimetable, "[ Kategoria                                      | Os               ]\n", "")};
		text = replaced(text, "[ Nazwa                                          | Halny            ]\n", "");
		text = replaced(text, "[ Flagi AI                                       | kierownik=nie, proba_hamulca=nie ]\n", "");
		std::string const expected{R"(error 0
Os1234|||Gorna|Dolna|G\xF3rna|Dolna|60|EN57|120.5|----|5
0: 0|60|nowhere|nowhere||1|-1|-1|-1|-1|0|false|-1|----
1: 1.13|60|Gorna|G\xF3rna|R2H|1|-1|-1|12|47|0|false|2|----
2: 5.06|60|Srodkowa|Srodkowa|po,R1,R2|1|12|54|12|55|1|false|1|----
3: 0|50|Mijanka|Mijanka|pt,R11,Rx|1|-1|-1|12|58.5|0|true|-1|-y--
4: 7.5|50|Laka_Waska|\xA3\xB9ka_W\xB9ska||2|-1|3|13|0|4.5|false|-1|-y--
5: 9.16|70|Dolna|Dolna|R3,@|2|13|1|13|1|6|false|3|-y--
stream: eof false fail false at 1749
)"};
		CHECK(readAndDump(text) == expected);
	}
	SUBCASE("flags the reader doesn't know and ones without a value it knows") {
		std::string const expected{R"(error 0
Os1234|Os|Halny|Gorna|Dolna|G\xF3rna|Dolna|60|EN57|120.5|y---|5
0: 0|60|nowhere|nowhere||1|-1|-1|-1|-1|0|false|-1|y---
1: 1.13|60|Gorna|G\xF3rna|R2H|1|-1|-1|12|47|0|false|2|y---
2: 5.06|60|Srodkowa|Srodkowa|po,R1,R2|1|12|54|12|55|1|false|1|y---
3: 0|50|Mijanka|Mijanka|pt,R11,Rx|1|-1|-1|12|58.5|0|true|-1|yy--
4: 7.5|50|Laka_Waska|\xA3\xB9ka_W\xB9ska||2|-1|3|13|0|4.5|false|-1|yy--
5: 9.16|70|Dolna|Dolna|R3,@|2|13|1|13|1|6|false|3|yy--
log: Bad timetable: unknown flag "ogrzewanie=tak" in row "Flagi" of Os1234
log: Bad timetable: unknown value of stopien in "stopien=moze", expected tak or nie
stream: eof false fail false at 1988
)"};
		CHECK(readAndDump(replaced(fullTimetable, "kierownik=nie, proba_hamulca=nie ]", "ogrzewanie=tak,,stopien=moze,drzwi_centralne=1]")) == expected);
	}
	SUBCASE("the row of the flags without its closing bracket, another row after it") {
		std::string const expected{R"(error 0
Os1234|Os|Drugi|Gorna|Dolna|G\xF3rna|Dolna|60|EN57|120.5|--n-|5
0: 0|60|nowhere|nowhere||1|-1|-1|-1|-1|0|false|-1|--n-
1: 1.13|60|Gorna|G\xF3rna|R2H|1|-1|-1|12|47|0|false|2|--n-
2: 5.06|60|Srodkowa|Srodkowa|po,R1,R2|1|12|54|12|55|1|false|1|--n-
3: 0|50|Mijanka|Mijanka|pt,R11,Rx|1|-1|-1|12|58.5|0|true|-1|-yn-
4: 7.5|50|Laka_Waska|\xA3\xB9ka_W\xB9ska||2|-1|3|13|0|4.5|false|-1|-yn-
5: 9.16|70|Dolna|Dolna|R3,@|2|13|1|13|1|6|false|3|-yn-
log: Bad timetable: row "Flagi" of Os1234 without the closing bracket
stream: eof false fail false at 1972
)"};
		CHECK(readAndDump(replaced(fullTimetable, "kierownik=nie, proba_hamulca=nie ]", "kierownik=nie\n[ Nazwa | Drugi ]")) == expected);
	}
	SUBCASE("the row of the flags without its closing bracket, the last of the box") {
		std::string const expected{R"(error 0
Os1234|Os|Halny|Gorna|Dolna|G\xF3rna|Dolna|60|EN57|120.5|-n--|5
0: 0|60|nowhere|nowhere||1|-1|-1|-1|-1|0|false|-1|-n--
1: 1.13|60|Gorna|G\xF3rna|R2H|1|-1|-1|12|47|0|false|2|-n--
2: 5.06|60|Srodkowa|Srodkowa|po,R1,R2|1|12|54|12|55|1|false|1|-n--
3: 0|50|Mijanka|Mijanka|pt,R11,Rx|1|-1|-1|12|58.5|0|true|-1|-y--
4: 7.5|50|Laka_Waska|\xA3\xB9ka_W\xB9ska||2|-1|3|13|0|4.5|false|-1|-y--
5: 9.16|70|Dolna|Dolna|R3,@|2|13|1|13|1|6|false|3|-y--
log: Bad timetable: row "Flagi" of Os1234 without the closing bracket
stream: eof false fail false at 1952
)"};
		CHECK(readAndDump(replaced(fullTimetable, "kierownik=nie, proba_hamulca=nie ]", "stopien=nie")) == expected);
	}
	SUBCASE("no first station of the relation") {
		auto const text{replaced(fullTimetable, "| G\xF3rna            ]", "|")};
		std::string const expected{R"(error -5
Os1234|Os|Halny|||||0||0|--nn|0
0: 0|-1|nowhere|nowhere||1|-1|-1|-1|-1|0|false|-1|--nn
stream: eof true fail true at 486
)"};
		CHECK(readAndDump(text.substr(0, text.find("[ Relacja"))) == expected);
	}
	SUBCASE("the braking mass without the percent sign, the load of the locomotive which isn't a number") {
		std::string const expected{R"(error -9
Os1234|Os|Halny|Gorna|Dolna|G\xF3rna|Dolna|75.5|EN57|0|--nn|0
0: 0|-1|nowhere|nowhere||1|-1|-1|-1|-1|0|false|-1|--nn
stream: eof false fail true at 844
)"};
		CHECK(readAndDump(replaced(replaced(fullTimetable, "60%", "75.5"), "120.5", "brak")) == expected);
	}
}

TEST_CASE("timetable reader characterisation: the radio channels of the stations") {
	// R alone and a negative channel aren't channels, nor is one over 10; of two channels the one not in use so far
	auto text{replaced(fullTimetable, "R2 H    ", "R,R-3,RT")};
	text = replaced(text, "po,R1,R2", "R-3,R4  ");
	text = replaced(text, "pt,R11,Rx,stopien=tak", "R4,R5,R10,R11        ");
	std::string const expected{R"(error 0
Os1234|Os|Halny|Gorna|Dolna|G\xF3rna|Dolna|60|EN57|120.5|--nn|5
0: 0|60|nowhere|nowhere||1|-1|-1|-1|-1|0|false|-1|--nn
1: 1.13|60|Gorna|G\xF3rna|R,R-3,RT|1|-1|-1|12|47|0|false|-1|--nn
2: 5.06|60|Srodkowa|Srodkowa|R-3,R4|1|12|54|12|55|1|false|4|--nn
3: 0|50|Mijanka|Mijanka|R4,R5,R10,R11|1|-1|-1|12|58.5|0|false|10|--nn
4: 7.5|50|Laka_Waska|\xA3\xB9ka_W\xB9ska||2|-1|3|13|0|4.5|false|-1|--nn
5: 9.16|70|Dolna|Dolna|R3,@|2|13|1|13|1|6|false|3|--nn
stream: eof false fail false at 1975
)"};
	CHECK(readAndDump(text) == expected);
}

TEST_CASE("timetable reader characterisation: a station row which doesn't start with a bracket") {
	auto const text{replaced(fullTimetable, "[ 9.16  |     | Dolna ", "  9.16  |     | Dolna ")};
	std::string const expected{R"(error 0
Os1234|Os|Halny|Gorna|Dolna|G\xF3rna|Dolna|60|EN57|120.5|--nn|5
0: 0|60|nowhere|nowhere||1|-1|-1|-1|-1|0|false|-1|--nn
1: 1.13|60|Gorna|G\xF3rna|R2H|1|-1|-1|12|47|0|false|2|--nn
2: 5.06|60|Srodkowa|Srodkowa|po,R1,R2|1|12|54|12|55|1|false|1|--nn
3: 0|50|Mijanka|Mijanka|pt,R11,Rx|1|-1|-1|12|58.5|0|true|-1|-ynn
4: 7.5|50|Laka_Waska|\xA3\xB9ka_W\xB9ska||2|-1|3|13|0|4.5|false|-1|-ynn
5: 0|70|R3,@|R3,@||0|-1|-1|13|0|0|false|-1|-ynn
stream: eof true fail true at 1976
)"};
	CHECK(readAndDump(text) == expected);
	std::string const expectedCut{R"(error -4
Os1234|Os|Halny|Gorna|Dolna|G\xF3rna|Dolna|60|EN57|120.5|--nn|5
0: 0|60|nowhere|nowhere||1|-1|-1|-1|-1|0|false|-1|--nn
1: 1.13|60|Gorna|G\xF3rna|R2H|1|-1|-1|12|47|0|false|2|--nn
2: 5.06|60|Srodkowa|Srodkowa|po,R1,R2|1|12|54|12|55|1|false|1|--nn
3: 0|50|Mijanka|Mijanka|pt,R11,Rx|1|-1|-1|12|58.5|0|true|-1|-ynn
4: 7.5|50|Laka_Waska|\xA3\xB9ka_W\xB9ska||2|-1|3|13|0|4.5|false|-1|-ynn
5: 0|-1|nowhere|nowhere||0|-1|0|13|0|0|false|-1|-ynn
stream: eof true fail true at 1766
)"};
	CHECK(readAndDump(text.substr(0, text.find("  9.16"))) == expectedCut);
}

TEST_CASE("timetable reader characterisation: more stations than the table holds") {
	auto const begin{fullTimetable.find("[ 5.06")};
	auto const end{fullTimetable.find("[ 9.16")};
	std::string stations;
	for (auto i{0}; i < Mtable::MaxTTableSize / 3; ++i) {
		stations += fullTimetable.substr(begin, end - begin);
	}
	auto const header{fullTimetable.substr(0, fullTimetable.find("[ 1.13"))};
	SUBCASE("as many as the table holds") {
		auto const dump{readAndDump(header + stations + fullTimetable.substr(end))};
		CHECK(dump.substr(0, dump.find('\n')) == "error 0");
		CHECK(digest(dump) == 7628966715972977678ULL);
	}
	SUBCASE("one more") {
		auto const dump{readAndDump(fullTimetable.substr(0, begin) + stations + fullTimetable.substr(end))};
		CHECK(dump.substr(0, dump.find('\n')) == "error -10");
		CHECK(digest(dump) == 15571384187094406144ULL);
	}
	SUBCASE("a full table without the bottom line") {
		// the file ends where the bottom line should be: cut short, not too long
		auto const dump{readAndDump(fullTimetable.substr(0, begin) + stations)};
		CHECK(dump.substr(0, dump.find('\n')) == "error -9");
		CHECK(digest(dump) == 226497511280018844ULL);
	}
}

// the file cut after each of its words, with each of its words left out, and with each of its words twice: the reader
// runs into the end of the file, or into a word it doesn't expect, at every place it reads one
TEST_CASE("timetable reader characterisation: a timetable cut short or damaged at every word") {
	auto const spans{words(fullTimetable)};
	REQUIRE(spans.size() == 163);
	std::string cut;
	std::string without;
	std::string twice;
	for (auto const &[begin, end] : spans) {
		cut += readAndDump(fullTimetable.substr(0, end));
		without += readAndDump(fullTimetable.substr(0, begin) + fullTimetable.substr(end));
		twice += readAndDump(fullTimetable.substr(0, end) + " " + fullTimetable.substr(begin));
	}
	CHECK(digest(cut) == 8219030312839835044ULL);
	CHECK(digest(without) == 1422515862070641745ULL);
	CHECK(digest(twice) == 1220784204730305963ULL);
}

namespace {

// what read_timetable() returns and what it read, for the tests of single fields below
struct read_result {
	int error{0};
	bool threw{false};
	Mtable::timetable_data data;
};

read_result readTimetable(std::string const &text) {
	std::istringstream input{text};
	read_result result;
	result.data.TrainName = "file";
	test::log_capture const capture;
	try {
		result.error = Mtable::read_timetable(input, result.data);
	} catch (std::logic_error const &) {
		result.threw = true;
	}
	return result;
}

} // namespace

TEST_CASE("timetable reader: a station is a maintenance stop when its station ware has pt") {
	// the station ware of Mijanka is "pt,R11,Rx,stopien=tak"; the reader used to look for pt in the number of the tracks
	auto const result{readTimetable(fullTimetable)};
	REQUIRE(result.error == 0);
	CHECK(result.data.TimeTable[3].is_maintenance);
	for (auto const i : {1, 2, 4, 5}) {
		CAPTURE(i);
		CHECK_FALSE(result.data.TimeTable[i].is_maintenance);
	}
	// pt given among other words of the ware, not as the first entry
	auto const other{readTimetable(replaced(fullTimetable, "po,R1,R2", "po,R1 pt"))};
	REQUIRE(other.error == 0);
	CHECK(other.data.TimeTable[2].is_maintenance);
}

TEST_CASE("timetable reader: the radio channel of a station ware") {
	auto const channel{[](std::string_view const ware) {
		// the ware of Srodkowa, the second station; the first one gives R2
		auto const result{readTimetable(replaced(fullTimetable, "po,R1,R2", ware))};
		CHECK_FALSE(result.threw);
		CHECK(result.error == 0);
		return result.data.TimeTable[2].radio_channel;
	}};
	SUBCASE("an empty entry is skipped") {
		CHECK(channel("po,,R4") == 4);
		CHECK(channel(",R4") == 4);
		CHECK(channel("R4,") == 4);
	}
	SUBCASE("an entry with a sign and no number, or a number out of range, is no channel and no exception") {
		CHECK(channel("R-") == -1);
		CHECK(channel("R-,R4") == 4);
		CHECK(channel("R99999999999") == -1);
		CHECK(channel("R99999999999,R4") == 4);
	}
	SUBCASE("R without a number, R0 and a negative number are no channel") {
		CHECK(channel("R") == -1);
		CHECK(channel("R0") == -1);
		CHECK(channel("R-3") == -1);
		CHECK(channel("R-3,R4") == 4);
		// a channel that isn't one doesn't count as the one in use: of R2 and R4 the one not in use is taken
		CHECK(channel("R-3,R2,R4") == 4);
		CHECK(channel("R2,R-3") == 2);
	}
	SUBCASE("the channels 1 to 10, the words after the number aside, as before") {
		CHECK(channel("R1") == 1);
		CHECK(channel("R10") == 10);
		CHECK(channel("R11") == -1);
		CHECK(channel("R307") == -1);
		CHECK(channel("R3H") == 3);
		CHECK(channel("RT,Rd1,R5") == 5);
	}
}
