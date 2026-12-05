#include "stdafx.h"
#include "doctest.h"

#include "world/whoismode.h"

// the question a whois event asks the vehicle, told by its parameter (world/whoismode.h): the parameter divided by 8,
// the three lowest bits (the parts of the memory cell written) not counting

namespace {

using whois::question;

// every value of the three lowest bits, which pick the parts of the cell and leave the question as it is
constexpr int cell_parts{8};

} // namespace

TEST_CASE("whois: the parameter divided by 8 is the question, +0 to +48") {
	auto const questions = {question::train, question::destination, question::load, question::vehicle_type, question::vehicle_name, question::next_station, question::station_after_next};
	int offset{0};
	for (auto const expected : questions) {
		CAPTURE(offset);
		CHECK(static_cast<int>(expected) * 8 == offset);
		for (int parts{0}; parts < cell_parts; ++parts) {
			CAPTURE(parts);
			CHECK(whois::question_of(offset + parts) == expected);
		}
		offset += 8;
	}
}

TEST_CASE("whois: the bits have the values of the parameter") {
	CHECK(whois::alternative == 8);
	CHECK(whois::load == 16);
	CHECK(whois::name == 32);
	CHECK(whois::question_bits == 56);
}

TEST_CASE("whois: +56 is free, it asks what +40 asks") {
	// no question of its own: the sceneries using +56 now get the next station, as +40 gives it
	for (int parts{0}; parts < cell_parts; ++parts) {
		CAPTURE(parts);
		CHECK(whois::question_of(56 + parts) == question::next_station);
		CHECK(whois::question_of(56 + parts) == whois::question_of(40 + parts));
	}
}

TEST_CASE("whois: the bits above +56 aren't read") {
	CHECK(whois::question_of(64) == question::train);
	CHECK(whois::question_of(64 + 48 + 7) == question::station_after_next);
	CHECK(whois::question_of(128 + 8) == question::destination);
}

TEST_CASE("whois: the default parameter, the three parts of the cell, asks for the train") {
	// what the event writes without a parameter: text, value 1 and value 2
	CHECK(whois::question_of(1 | 2 | 4) == question::train);
}

// a constant expression as well
static_assert(whois::question_of(48) == question::station_after_next);
static_assert(whois::question_of(56) == question::next_station);
