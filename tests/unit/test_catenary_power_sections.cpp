#include "stdafx.h"
#include "doctest.h"

#include <cstddef>
#include <format>
#include <string>
#include <vector>

#include "world/catenary_power.h"

// the sections of the line (mapping::section): what is joined along it, up to the busbars, each with the feeder its current comes in by.
// Two feeders of a substation are joined by its busbar, and the tracks by that of a cabin, but they are sections of their own

namespace {

// three spans apart, each a chain: 0 and 1 the two sides of the substation "S", 2 a line with no feeder
struct line {
	std::vector<catenary_power::span_input> spans;
	std::vector<catenary_power::source_input> sources;
	std::vector<catenary_power::link_input> links;
};

catenary_power::source_input station(std::string const &Name, bool const Cabin, int const First, int const Second) {
	catenary_power::source_input input;
	input.parameters.name = Name;
	input.section = Cabin;
	for (auto const *outlet : {"10", "30"}) {
		catenary_power::breaker item;
		item.name = Name + "." + outlet;
		input.outlets.push_back(item);
		input.partners.emplace_back();
	}
	input.feeds.push_back({First, 0, 0, 0});
	input.feeds.push_back({Second, 0, 0, 1});
	return input;
}

line sides() {
	line result;
	for (int chain = 0; chain < 3; ++chain) {
		catenary_power::span_input span;
		span.power = "S";
		span.chain = chain;
		span.ends[0] = {100.0 * chain, 6.0, 0.0};
		span.ends[1] = {100.0 * chain + 60.0, 6.0, 0.0};
		result.spans.push_back(span);
	}
	result.sources.push_back(station("S", false, 0, 1));
	return result;
}

catenary_power::link_input joined(int const A, int const B, int const State) {
	catenary_power::link_input link;
	link.name = "od";
	link.a = A;
	link.a_end = 1;
	link.b = B;
	link.b_end = 0;
	link.state = State;
	return link;
}

catenary_power::mapping built(line const &Line) {
	catenary_power::mapping result;
	catenary_power::build(Line.spans, Line.sources, result, {}, Line.links);
	return result;
}

// the feeder of the section of a span, "substation.outlet"; "-": none
std::string feeder(catenary_power::mapping const &Map, std::size_t const Span) {
	if (Map.branch[Span] < 0) {
		return "-";
	}
	auto const node{Map.network.branches()[static_cast<std::size_t>(Map.branch[Span])].a};
	auto const section{Map.section[static_cast<std::size_t>(node)]};
	if (section < 0) {
		return "-";
	}
	auto const &feed{Map.feeds[static_cast<std::size_t>(section)]};
	return std::format("{}.{}", feed.source, feed.outlet);
}

} // namespace

TEST_CASE("catenary power: the feeders of one substation feed sections of their own") {
	auto line{sides()};
	SUBCASE("with the disconnector between them open") {
		line.links.push_back(joined(0, 1, 1));
		auto const map{built(line)};
		CHECK(feeder(map, 0) == "S.0");
		CHECK(feeder(map, 1) == "S.1");
		CHECK(feeder(map, 2) == "-");
	}
	SUBCASE("closed it makes one section of them") {
		line.links.push_back(joined(0, 1, 0));
		auto const map{built(line)};
		CHECK(feeder(map, 0) == "S.0");
		CHECK(feeder(map, 1) == "S.0");
	}
	SUBCASE("a line joined to one of them is of that one") {
		line.links.push_back(joined(1, 2, 0));
		auto const map{built(line)};
		CHECK(feeder(map, 0) == "S.0");
		CHECK(feeder(map, 2) == "S.1");
	}
}

TEST_CASE("catenary power: behind the busbar of a section cabin there is another section") {
	auto line{sides()};
	line.sources.push_back(station("A", true, 1, 2));
	auto const map{built(line)};
	// the span 1 has a feeder of the substation and one of the cabin: the substation goes before the cabin whatever their names are
	CHECK(feeder(map, 1) == "S.1");
	CHECK(feeder(map, 2) == "A.1");
}
