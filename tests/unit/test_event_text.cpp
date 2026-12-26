#include "stdafx.h"
#include "doctest.h"

#include "utilities/parser.h"
#include "world/eventtext.h"

#include <limits>
#include <sstream>
#include <string>

// the parts of the text of an event the editor writes (world/eventtext.h) read back as the event had them

namespace {

double const none{std::numeric_limits<double>::quiet_NaN()};

std::string delays(double const Random, double const Departure) {
	std::ostringstream output;
	event_text::write_delays(output, Random, Departure);
	return output.str();
}

// a switch event written and read as switch_event::deserialize_() reads it: up to three numbers before the keyword
struct switch_parameters {
	int state{0};
	float rate{-1.f};
	float move{-1.f};
	bool operator==(switch_parameters const &) const = default;
};

switch_parameters written_and_read(switch_parameters const &Parameters) {
	std::ostringstream output;
	event_text::write_switch(output, Parameters.state, Parameters.rate, Parameters.move);
	cParser parser(output.str() + "endevent", cParser::buffer_TEXT);
	switch_parameters result;
	parser.getTokens();
	parser >> result.state;
	parser.getTokens();
	if (parser.peek() != "endevent") {
		parser >> result.rate;
		parser.getTokens();
	}
	if (parser.peek() != "endevent") {
		parser >> result.move;
		parser.getTokens();
	}
	CHECK(parser.peek() == "endevent");
	return result;
}

} // namespace

TEST_CASE("an event without delays writes none, so it doesn't wait for the departure once it is read back") {
	CHECK(delays(0.0, none).empty());
}

TEST_CASE("each delay of an event is written only if the event has it") {
	CHECK(delays(5.0, none) == "randomdelay 5 ");
	CHECK(delays(0.0, -30.0) == "departuredelay -30 ");
	// at the departure itself
	CHECK(delays(0.0, 0.0) == "departuredelay 0 ");
	CHECK(delays(2.5, 10.0) == "randomdelay 2.5 departuredelay 10 ");
}

TEST_CASE("the targets of an event are one word, with a space after it") {
	auto const targets{[](std::vector<std::string> const &Names) {
		std::ostringstream output;
		event_text::write_targets(output, Names);
		return output.str();
	}};
	// the parameters come right after it: the first event of a "multiple" without a target went out as a part of the "none"
	CHECK(targets({}) == "none ");
	CHECK(targets({"cell"}) == "cell ");
	CHECK(targets({"track1", "track2", "track3"}) == "track1|track2|track3 ");
}

TEST_CASE("a switch event keeps the rate and the extra move of the blades it gives") {
	for (auto const &parameters : {switch_parameters{0}, switch_parameters{1}, switch_parameters{1, 0.5f}, switch_parameters{0, 0.05f, 0.2f},
	                               switch_parameters{1, -1.f, 0.2f}, switch_parameters{0, 0.f, 0.f}}) {
		CAPTURE(parameters.state);
		CAPTURE(parameters.rate);
		CAPTURE(parameters.move);
		CHECK(written_and_read(parameters) == parameters);
	}
}
