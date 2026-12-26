#include "stdafx.h"
#include "doctest.h"

#include "utilities/parser.h"
#include "world/MemCellReading.h"

#include <string>

// ReadMemCellWords() (world/MemCellReading.cpp): the words of a memory cell after the header of its node, as the scenery has them

namespace {

MemCellWords words_of(cParser &Parser) { return ReadMemCellWords(Parser); }

} // namespace

TEST_CASE("memory cell: its place, text, values and track") {
	cParser parser{"10.5 -2 300.25 SetVelocity 40 -1.5 Track_1 endmemcell next"};
	auto const words{words_of(parser)};
	CHECK(words.center.x == doctest::Approx(10.5));
	CHECK(words.center.y == doctest::Approx(-2.0));
	CHECK(words.center.z == doctest::Approx(300.25));
	// the text keeps the case of its letters, as the commands to the drivers are told by it; the name of the track doesn't
	CHECK(words.text == "SetVelocity");
	CHECK(words.value1 == doctest::Approx(40.0));
	CHECK(words.value2 == doctest::Approx(-1.5));
	CHECK(words.track == "track_1");
	CHECK(words.ended);
	// the words after the cell are left to the next reader
	CHECK(parser.getToken<std::string>() == "next");
}

TEST_CASE("memory cell: with no track named") {
	cParser parser{"0 0 0 * 0 0 none endmemcell"};
	auto const words{words_of(parser)};
	CHECK(words.text == "*");
	CHECK(words.track == "none");
	CHECK(words.ended);
}

TEST_CASE("memory cell: a word too many or too few before its end is told") {
	cParser more{"0 0 0 text 1 2 track another endmemcell"};
	CHECK_FALSE(words_of(more).ended);
	// the end of the cell is left there
	CHECK(more.getToken<std::string>() == "endmemcell");

	cParser cut{"0 0 0 text 1 2 track"};
	auto const words{words_of(cut)};
	CHECK(words.track == "track");
	CHECK_FALSE(words.ended);
}
