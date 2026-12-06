#include "stdafx.h"
#include "doctest.h"

#include <cmath>
#include <format>
#include <stdexcept>
#include <string>
#include <vector>

#include "world/catenary_solver.h"

// what solve_span makes of a span of the catenary (world/catenary_solver.cpp): the hangers with their lengths, the
// messenger wire, the Y ropes at both ends with their halves for the neighbouring spans, the sag, and the data it refuses.
// All of it is compared as text, so that the function can be restructured without changing what it computes.
// The numbers are compared to a micrometre: the compilers may differ in the last bits of the sums

namespace {
std::string number(double const Value) {
	auto rounded{std::round(Value * 1e6) / 1e6};
	if (rounded == 0.0) {
		rounded = 0.0; // no minus zero
	}
	auto text{std::format("{:.6f}", rounded)};
	text.erase(text.find_last_not_of('0') + 1);
	if (text.back() == '.') {
		text.pop_back();
	}
	return text;
}

std::string points(std::vector<catenary::point2> const &Points) {
	std::string text;
	for (auto const &point : Points) {
		text += std::format(" {},{}", number(point.x), number(point.y));
	}
	return text;
}

std::string half(catenary::y_half const &Half) {
	auto text{std::format("reach={} junction={} loads=", number(Half.reach), number(Half.junction))};
	for (auto const &[distance, force] : Half.loads) {
		text += std::format(" {},{}", number(distance), number(force));
	}
	return text;
}

std::string dump(catenary::span_result const &Result) {
	auto text{std::format("  y_length={} sag={} contact={}\n  hangers:", number(Result.y_length), number(Result.sag), Result.contact.size())};
	for (auto const &hanger : Result.hangers) {
		text += std::format(" {},{}{}", number(hanger.x), number(hanger.length), (hanger.on_y ? ",y" : ""));
	}
	text += "\n  messenger:" + points(Result.messenger) + "\n  y_start:" + points(Result.y_start) + "\n  y_end:" + points(Result.y_end) + "\n";
	text += "  half_start: " + half(Result.y_half_start) + "\n  half_end: " + half(Result.y_half_end) + "\n";
	return text;
}

struct Case {
	std::string name;
	catenary::network_type type;
	catenary::span_input input;
	double step{1.0};
};

std::string solved(std::vector<Case> const &Cases) {
	std::string text;
	for (auto const &item : Cases) {
		text += "== " + item.name + "\n";
		try {
			text += dump(catenary::solve_span(item.type, item.input, item.step));
		} catch (std::invalid_argument const &error) {
			text += std::string("  refused: ") + error.what() + "\n";
		}
	}
	return text;
}

catenary::span_input span(double const Length, std::vector<double> const &Gaps) {
	catenary::span_input input;
	input.length = Length;
	input.hanger_gaps = Gaps;
	return input;
}

// a net with one messenger wire and no Y ropes
catenary::network_type plain() {
	catenary::network_type type;
	type.symbol = "plain";
	type.messenger_tension = 15000.0;
	type.hanger_mass = 0.35;
	return type;
}

// a net with a Y rope at the supports, 14 m long in the spans from 55 m and 18 m long in those from 65 m
catenary::network_type withY() {
	auto type{plain()};
	type.symbol = "withY";
	type.messenger_tension = 15900.0;
	type.y_tension = 2100.0;
	type.y_mass = 0.31;
	type.y_length_by_span = {{65.0, 18.0}, {55.0, 14.0}};
	return type;
}

// a net with two messenger wires, the lower one clamped under the upper one
catenary::network_type twoRopes() {
	auto type{withY()};
	type.symbol = "twoRopes";
	type.messenger_count = 2;
	type.messenger_tension = 31800.0;
	type.y_tension = 15900.0;
	type.y_mass = 1.06;
	type.structure_height = 1.4;
	type.messenger_stack = 0.3;
	type.y_junction_drop = 0.25;
	type.y_hanger_drop = 0.02;
	return type;
}

std::vector<Case> plainCases() {
	std::vector<Case> cases;
	cases.emplace_back("an even span", plain(), span(60.0, {5.0, 10.0, 10.0, 10.0, 10.0, 10.0, 5.0}));
	auto uneven{span(60.0, {4.0, 9.0, 11.5, 12.5, 10.0, 8.0, 5.0})};
	uneven.height_start = 1.2;
	uneven.height_end = 1.9;
	cases.emplace_back("uneven gaps between supports of two heights, sampled every 5 m", plain(), uneven, 5.0);
	cases.emplace_back("a short span sampled as densely as it goes", plain(), span(4.0, {2.0, 2.0}), 0.01);
	cases.emplace_back("one hanger, sampled past the span", plain(), span(60.0, {30.0, 30.0}), 100.0);
	auto ground{span(40.0, {5.0, 15.0, 15.0, 5.0})};
	ground.height_start = 0.0;
	cases.emplace_back("a height of zero is a height, a negative one is the one of the type", plain(), ground, 8.0);
	auto heavy{plain()};
	heavy.contact_count = 1;
	heavy.contact_mass = 1.335;
	heavy.messenger_count = 2;
	heavy.messenger_mass = 0.85;
	heavy.hanger_mass = 0.0;
	heavy.messenger_stack = 0.2;
	cases.emplace_back("one contact wire under two messenger wires", heavy, span(50.0, {5.0, 13.0, 14.0, 13.0, 5.0}), 10.0);
	cases.emplace_back("two hangers in one place", plain(), span(30.0, {6.0, 9.0, 0.0, 9.0, 6.0}), 6.0);
	cases.emplace_back("gaps which add up within a centimetre", plain(), span(30.0, {7.0, 8.0, 8.0, 7.005}), 15.0);
	auto unused{withY()};
	cases.emplace_back("a span shorter than those with a Y rope", unused, span(40.0, {5.0, 15.0, 15.0, 5.0}), 10.0);
	unused.y_length_by_span = {{0.0, 100.0}};
	cases.emplace_back("a Y rope longer than the span", unused, span(40.0, {5.0, 15.0, 15.0, 5.0}), 10.0);
	unused = withY();
	unused.y_tension = 0.0;
	cases.emplace_back("a Y rope without a tension", unused, span(60.0, {5.0, 10.0, 10.0, 10.0, 10.0, 10.0, 5.0}), 10.0);
	return cases;
}

std::vector<Case> yCases() {
	std::vector<Case> cases;
	std::vector<double> const gaps{3.0, 3.0, 8.0, 8.0, 8.0, 8.0, 8.0, 8.0, 3.0, 3.0};
	cases.emplace_back("a Y rope at both supports", withY(), span(60.0, gaps), 4.0);
	auto one{span(60.0, gaps)};
	one.y_at_start = false;
	cases.emplace_back("a Y rope at the second support only", withY(), one, 4.0);
	one = span(60.0, gaps);
	one.y_at_end = false;
	one.height_start = 1.5;
	one.height_end = 2.0;
	cases.emplace_back("a Y rope at the first support only, the supports of two heights", withY(), one, 4.0);
	one.y_at_start = false;
	cases.emplace_back("a net with Y ropes, the span without them", withY(), one, 4.0);
	cases.emplace_back("a hanger where the Y rope meets the messenger wire", withY(), span(60.0, {3.0, 4.0, 9.0, 9.0, 10.0, 9.0, 9.0, 4.0, 3.0}), 6.0);
	cases.emplace_back("no hanger on the Y ropes", withY(), span(60.0, {8.0, 11.0, 11.0, 11.0, 11.0, 8.0}), 6.0);
	cases.emplace_back("two hangers in one place on a Y rope", withY(), span(60.0, {2.0, 3.0, 0.0, 10.0, 10.0, 10.0, 10.0, 10.0, 5.0}), 6.0);
	cases.emplace_back("the longer Y rope of the longer span", withY(), span(70.0, {2.5, 3.0, 3.0, 9.0, 9.0, 9.0, 9.0, 9.0, 9.0, 3.0, 2.0, 2.5}), 7.0);
	auto light{withY()};
	light.y_mass = 0.0;
	light.hanger_mass = 0.0;
	cases.emplace_back("a Y rope and hangers with no weight", light, span(60.0, gaps), 12.0);
	cases.emplace_back("two messenger wires", twoRopes(), span(70.0, {2.5, 3.0, 3.0, 9.0, 9.0, 9.0, 9.0, 9.0, 9.0, 3.0, 2.0, 2.5}), 7.0);
	auto tilted{span(58.0, {3.0, 3.5, 7.5, 7.5, 7.5, 7.5, 7.5, 7.5, 3.5, 3.0})};
	tilted.height_start = 1.1;
	tilted.height_end = 1.7;
	tilted.y_at_end = false;
	cases.emplace_back("two messenger wires between supports of two heights, the lower one let go at the second", twoRopes(), tilted, 5.8);
	return cases;
}

std::vector<Case> refusedCases() {
	std::vector<Case> cases;
	std::vector<double> const gaps{5.0, 10.0, 10.0, 10.0, 10.0, 10.0, 5.0};
	cases.emplace_back("no length", plain(), span(0.0, gaps));
	cases.emplace_back("a negative length and no hangers", plain(), span(-60.0, {}));
	cases.emplace_back("no hangers", plain(), span(60.0, {}));
	cases.emplace_back("one gap", plain(), span(60.0, {60.0}));
	cases.emplace_back("gaps longer than the span", plain(), span(60.0, {5.0, 10.0, 10.0, 10.0, 10.0, 10.0, 5.02}));
	cases.emplace_back("gaps shorter than the span", plain(), span(60.0, {5.0, 10.0, 10.0, 10.0, 10.0, 10.0, 4.98}));
	auto slack{plain()};
	slack.messenger_tension = 0.0;
	cases.emplace_back("no tension of the messenger wire", slack, span(60.0, gaps));
	slack.messenger_tension = -1.0;
	cases.emplace_back("a negative tension and gaps which don't add up", slack, span(60.0, {30.0, 20.0}));
	auto tight{withY()};
	tight.y_tension = tight.messenger_tension;
	cases.emplace_back("a Y rope as tight as the messenger wire", tight, span(60.0, gaps));
	tight.y_tension = tight.messenger_tension + 100.0;
	cases.emplace_back("a Y rope tighter than the messenger wire", tight, span(60.0, gaps));
	auto without{span(60.0, gaps)};
	without.y_at_start = false;
	without.y_at_end = false;
	cases.emplace_back("a Y rope tighter than the messenger wire in a span without it", tight, without, 30.0);
	cases.emplace_back("a Y rope tighter than the messenger wire in a span too short for it", tight, span(40.0, {5.0, 15.0, 15.0, 5.0}), 20.0);
	return cases;
}

// what the solver made of the spans above before it was restructured
std::string const expectedPlain{R"==(== an even span
  y_length=0 sag=0.845824 contact=0
  hangers: 5,1.426721 15,1.0508 25,0.862839 35,0.862839 45,1.0508 55,1.426721
  messenger: 0,1.7 1,1.643958 2,1.58861 3,1.533954 4,1.479991 5,1.426721 6,1.386011 7,1.345993 8,1.306668 9,1.268037 10,1.230098 11,1.192852 12,1.1563 13,1.12044 14,1.085273 15,1.0508 16,1.028885 17,1.007664 18,0.987135 19,0.967299 20,0.948157 21,0.929707 22,0.911951 23,0.894887 24,0.878517 25,0.862839 26,0.85972 27,0.857295 28,0.855562 29,0.854523 30,0.854176 31,0.854523 32,0.855562 33,0.857295 34,0.85972 35,0.862839 36,0.878517 37,0.894887 38,0.911951 39,0.929707 40,0.948157 41,0.967299 42,0.987135 43,1.007664 44,1.028885 45,1.0508 46,1.085273 47,1.12044 48,1.1563 49,1.192852 50,1.230098 51,1.268037 52,1.306668 53,1.345993 54,1.386011 55,1.426721 56,1.479991 57,1.533954 58,1.58861 59,1.643958 60,1.7
  y_start:
  y_end:
  half_start: reach=0 junction=0 loads=
  half_end: reach=0 junction=0 loads=
== uneven gaps between supports of two heights, sampled every 5 m
  y_length=0 sag=0.834492 contact=0
  hangers: 4,1.026316 13,0.767153 24.5,0.657492 37,0.819665 47,1.160573 55,1.568815
  messenger: 0,1.2 4,1.026316 5,0.994748 10,0.847304 13,0.767153 15,0.741498 20,0.689488 24.5,0.657492 25,0.6619 30,0.715508 35,0.786441 37,0.819665 40,0.914661 45,1.086848 47,1.160573 50,1.308466 55,1.568815 60,1.9
  y_start:
  y_end:
  half_start: reach=0 junction=0 loads=
  half_end: reach=0 junction=0 loads=
== a short span sampled as densely as it goes
  y_length=0 sag=0.00627 contact=0
  hangers: 2,1.69373
  messenger: 0,1.7 0.1,1.699621 0.2,1.699248 0.3,1.698883 0.4,1.698524 0.5,1.698173 0.6,1.697828 0.7,1.69749 0.8,1.697159 0.9,1.696836 1,1.696519 1.1,1.696209 1.2,1.695906 1.3,1.695609 1.4,1.69532 1.5,1.695038 1.6,1.694762 1.7,1.694494 1.8,1.694233 1.9,1.693978 2,1.69373 2.1,1.693978 2.2,1.694233 2.3,1.694494 2.4,1.694762 2.5,1.695038 2.6,1.69532 2.7,1.695609 2.8,1.695906 2.9,1.696209 3,1.696519 3.1,1.696836 3.2,1.697159 3.3,1.69749 3.4,1.697828 3.5,1.698173 3.6,1.698524 3.7,1.698883 3.8,1.699248 3.9,1.699621 4,1.7
  y_start:
  y_end:
  half_start: reach=0 junction=0 loads=
  half_end: reach=0 junction=0 loads=
== one hanger, sampled past the span
  y_length=0 sag=1.362634 contact=0
  hangers: 30,0.337366
  messenger: 0,1.7 30,0.337366 60,1.7
  y_start:
  y_end:
  half_start: reach=0 junction=0 loads=
  half_end: reach=0 junction=0 loads=
== a height of zero is a height, a negative one is the one of the type
  y_length=0 sag=0.389324 contact=0
  hangers: 5,0.033774 20,0.460676 35,1.308774
  messenger: 0,0 5,0.033774 8,0.10668 16,0.331589 20,0.460676 24,0.671589 32,1.12668 35,1.308774 40,1.7
  y_start:
  y_end:
  half_start: reach=0 junction=0 loads=
  half_end: reach=0 junction=0 loads=
== one contact wire under two messenger wires
  y_length=0 sag=0.5957 contact=0
  hangers: 5,1.265866 18,0.917637 32,0.917637 45,1.265866
  messenger: 0,1.7 5,1.465866 10,1.309704 18,1.117637 20,1.1043 30,1.1043 32,1.117637 40,1.309704 45,1.465866 50,1.7
  y_start:
  y_end:
  half_start: reach=0 junction=0 loads=
  half_end: reach=0 junction=0 loads=
== two hangers in one place
  y_length=0 sag=0.234634 contact=0
  hangers: 6,1.542623 15,1.465366 15,1.465366 24,1.542623
  messenger: 0,1.7 6,1.542623 12,1.484881 15,1.465366 18,1.484881 24,1.542623 30,1.7
  y_start:
  y_end:
  half_start: reach=0 junction=0 loads=
  half_end: reach=0 junction=0 loads=
== gaps which add up within a centimetre
  y_length=0 sag=0.240711 contact=0
  hangers: 7,1.51962 15,1.459289 23,1.51962
  messenger: 0,1.7 7,1.51962 15,1.459289 23,1.51962 30,1.7
  y_start:
  y_end:
  half_start: reach=0 junction=0 loads=
  half_end: reach=0 junction=0 loads=
== a span shorter than those with a Y rope
  y_length=0 sag=0.367287 contact=0
  hangers: 5,1.53139 20,1.332713 35,1.53139
  messenger: 0,1.7 5,1.53139 10,1.44882 20,1.332713 30,1.44882 35,1.53139 40,1.7
  y_start:
  y_end:
  half_start: reach=0 junction=0 loads=
  half_end: reach=0 junction=0 loads=
== a Y rope longer than the span
  y_length=0 sag=0.367287 contact=0
  hangers: 5,1.53139 20,1.332713 35,1.53139
  messenger: 0,1.7 5,1.53139 10,1.44882 20,1.332713 30,1.44882 35,1.53139 40,1.7
  y_start:
  y_end:
  half_start: reach=0 junction=0 loads=
  half_end: reach=0 junction=0 loads=
== a Y rope without a tension
  y_length=0 sag=0.797947 contact=0
  hangers: 5,1.44219 15,1.087547 25,0.910225 35,0.910225 45,1.087547 55,1.44219
  messenger: 0,1.7 5,1.44219 10,1.256696 15,1.087547 20,0.990714 25,0.910225 30,0.902053 35,0.910225 40,0.990714 45,1.087547 50,1.256696 55,1.44219 60,1.7
  y_start:
  y_end:
  half_start: reach=0 junction=0 loads=
  half_end: reach=0 junction=0 loads=
)=="};
std::string const expectedY{R"==(== a Y rope at both supports
  y_length=14 sag=0.898372 contact=0
  hangers: 3,1.043544,y 6,1.180206,y 14,1.029291 22,0.858544 30,0.801628 38,0.858544 46,1.029291 54,1.180206,y 57,1.043544,y
  messenger: 0,1.7 4,1.453199 7,1.276008 8,1.238801 12,1.096512 14,1.029291 16,0.982681 20,0.897308 22,0.858544 24,0.840392 28,0.811935 30,0.801628 32,0.811935 36,0.840392 38,0.858544 40,0.897308 44,0.982681 46,1.029291 48,1.096512 52,1.238801 53,1.276008 56,1.453199 60,1.7
  y_start: 0,1.037029 3,1.043544 6,1.180206 7,1.276008
  y_end: 53,1.276008 54,1.180206 57,1.043544 60,1.037029
  half_start: reach=7 junction=1.276008 loads= 3,81.983594 6,99.439431
  half_end: reach=7 junction=1.276008 loads= 6,99.439431 3,81.983594
== a Y rope at the second support only
  y_length=14 sag=0.851444 contact=0
  hangers: 3,1.537849 6,1.397051 14,1.100388 22,0.917557 30,0.848556 38,0.893387 46,1.052049 54,1.19239,y 57,1.055727,y
  messenger: 0,1.7 3,1.537849 4,1.490263 6,1.397051 8,1.318963 12,1.170632 14,1.100388 16,1.050758 20,0.959342 22,0.917557 24,0.896384 28,0.861884 30,0.848556 32,0.855841 36,0.878256 38,0.893387 40,0.92913 44,1.00846 46,1.052049 48,1.116249 52,1.252496 53,1.288192 56,1.460161 60,1.7
  y_start:
  y_end: 53,1.288192 54,1.19239 57,1.055727 60,1.049213
  half_start: reach=0 junction=0 loads=
  half_end: reach=7 junction=1.288192 loads= 6,99.439431 3,81.983594
== a Y rope at the first support only, the supports of two heights
  y_length=14 sag=0.847083 contact=0
  hangers: 3,0.921765,y 6,1.058428,y 14,0.975402 22,0.882244 30,0.902917 38,1.037421 46,1.285757 54,1.647924 57,1.813285
  messenger: 0,1.5 4,1.297897 7,1.154229 8,1.126721 12,1.023227 14,0.975402 16,0.94819 20,0.901611 22,0.882244 24,0.88349 28,0.893826 30,0.902917 32,0.932621 36,0.999873 38,1.037421 40,1.095583 44,1.21975 46,1.285757 48,1.372376 52,1.553459 54,1.647924 56,1.757511 57,1.813285 60,2
  y_start: 0,0.915251 3,0.921765 6,1.058428 7,1.154229
  y_end:
  half_start: reach=7 junction=1.154229 loads= 3,81.983594 6,99.439431
  half_end: reach=0 junction=0 loads=
== a net with Y ropes, the span without them
  y_length=0 sag=0.806125 contact=0
  hangers: 3,1.367381 6,1.256115 14,1.038204 22,0.934124 30,0.943875 38,1.067457 46,1.304871 54,1.656115 57,1.817381
  messenger: 0,1.5 3,1.367381 4,1.329639 6,1.256115 8,1.197715 12,1.088759 14,1.038204 16,1.008261 20,0.956221 22,0.934124 24,0.932639 28,0.937514 30,0.943875 32,0.970848 36,1.032639 38,1.067457 40,1.122888 44,1.241594 46,1.304871 48,1.388759 52,1.564381 54,1.656115 56,1.762972 57,1.817381 60,2
  y_start:
  y_end:
  half_start: reach=0 junction=0 loads=
  half_end: reach=0 junction=0 loads=
== a hanger where the Y rope meets the messenger wire
  y_length=14 sag=0.878532 contact=0
  hangers: 3,1.075142,y 7,1.276879 16,0.981347 25,0.82964 35,0.82964 44,0.981347 53,1.276879 57,1.075142,y
  messenger: 0,1.7 6,1.335065 7,1.276879 12,1.106157 16,0.981347 18,0.943058 24,0.843881 25,0.82964 30,0.821468 35,0.82964 36,0.843881 42,0.943058 44,0.981347 48,1.106157 53,1.276879 54,1.335065 60,1.7
  y_start: 0,1.068627 3,1.075142 7,1.276879
  y_end: 53,1.276879 57,1.075142 60,1.068627
  half_start: reach=7 junction=1.276879 loads= 3,90.711513
  half_end: reach=7 junction=1.276879 loads= 3,90.711513
== no hanger on the Y ropes
  y_length=14 sag=0.897338 contact=0
  hangers: 8,1.231305 19,0.909823 30,0.802662 41,0.909823 52,1.231305
  messenger: 0,1.7 6,1.337303 7,1.27949 8,1.231305 12,1.105249 18,0.935779 19,0.909823 24,0.851307 30,0.802662 36,0.851307 41,0.909823 42,0.935779 48,1.105249 52,1.231305 53,1.27949 54,1.337303 60,1.7
  y_start: 0,1.244023 7,1.27949
  y_end: 53,1.27949 60,1.244023
  half_start: reach=7 junction=1.27949 loads=
  half_end: reach=7 junction=1.27949 loads=
== two hangers in one place on a Y rope
  y_length=14 sag=0.887099 contact=0
  hangers: 2,0.974782,y 5,1.082165,y 5,1.082165,y 15,0.997554 25,0.820793 35,0.821353 45,0.999235 55,1.091281,y
  messenger: 0,1.7 6,1.33396 7,1.27559 12,1.096914 15,0.997554 18,0.937661 24,0.835527 25,0.820793 30,0.812901 35,0.821353 36,0.836199 42,0.939006 45,0.999235 48,1.098931 53,1.278168 54,1.33617 60,1.7
  y_start: 0,0.971887 2,0.974782 5,1.082165 7,1.27559
  y_end: 53,1.278168 55,1.091281 60,1.073185
  half_start: reach=7 junction=1.27559 loads= 2,64.527757 5,29.616083 5,90.711513
  half_end: reach=7 junction=1.278168 loads= 5,177.990698
== the longer Y rope of the longer span
  y_length=18 sag=1.239686 contact=0
  hangers: 2.5,0.664551,y 5.5,0.786573,y 8.5,1.001339,y 17.5,0.733016 26.5,0.524752 35.5,0.460314 44.5,0.5397 53.5,0.762911 62.5,0.890205,y 65.5,0.704719,y 67.5,0.63313,y
  messenger: 0,1.7 7,1.20018 9,1.064154 14,0.863646 17.5,0.733016 21,0.645732 26.5,0.524752 28,0.510335 35,0.462504 35.5,0.460314 42,0.512336 44.5,0.5397 49,0.644686 53.5,0.762911 56,0.859553 61,1.065096 63,1.200913 70,1.7
  y_start: 0,0.660027 2.5,0.664551 5.5,0.786573 8.5,1.001339 9,1.064154
  y_end: 61,1.065096 62.5,0.890205 65.5,0.704719 67.5,0.63313 70,0.628607
  half_start: reach=9 junction=1.064154 loads= 2.5,73.255676 5.5,55.799838 8.5,108.167349
  half_end: reach=9 junction=1.065096 loads= 7.5,108.167349 4.5,47.07192 2.5,64.527757
== a Y rope and hangers with no weight
  y_length=14 sag=0.872511 contact=0
  hangers: 3,1.099298,y 6,1.211514,y 14,1.051697 22,0.883541 30,0.827489 38,0.883541 46,1.051697 54,1.211514,y 57,1.099298,y
  messenger: 0,1.7 7,1.294637 12,1.11784 14,1.051697 22,0.883541 24,0.865605 30,0.827489 36,0.865605 38,0.883541 46,1.051697 48,1.11784 53,1.294637 60,1.7
  y_start: 0,1.099298 3,1.099298 6,1.211514 7,1.294637
  y_end: 53,1.294637 54,1.211514 57,1.099298 60,1.099298
  half_start: reach=7 junction=1.294637 loads= 3,78.551267 6,96.007104
  half_end: reach=7 junction=1.294637 loads= 6,96.007104 3,78.551267
== two messenger wires
  y_length=18 sag=1.154511 contact=0
)=="
                              R"==(  hangers: 2.5,0.317685,y 5.5,0.339353,y 8.5,0.377432,y 17.5,0.131783 26.5,-0.010559 35.5,-0.054511 44.5,-0.000073 53.5,0.152756 62.5,0.359604,y 65.5,0.32678,y 67.5,0.314087,y
  messenger: 0,1.4 7,0.81812 9,0.657752 14,0.519109 17.5,0.431783 21,0.370135 26.5,0.289441 28,0.278438 35,0.246541 35.5,0.245489 42,0.279494 44.5,0.299927 49,0.369722 53.5,0.452756 56,0.517227 61,0.658428 63,0.818645 70,1.4
  y_start: 0,0.335642 2.5,0.337685 5.5,0.359353 8.5,0.397432 9,0.407752
  y_end: 61,0.408428 62.5,0.379604 65.5,0.34678 67.5,0.334087 70,0.332044
  half_start: reach=9 junction=0.407752 loads= 2.5,73.255676 5.5,55.799838 8.5,108.167349
  half_end: reach=9 junction=0.408428 loads= 7.5,108.167349 4.5,47.07192 2.5,64.527757
== two messenger wires between supports of two heights, the lower one let go at the second
  y_length=14 sag=0.598309 contact=0
  hangers: 3,0.49822,y 6.5,0.528097,y 14,0.440159 21.5,0.436694 29,0.501691 36.5,0.635149 44,0.837069 51.5,1.107451 55,1.257159
  messenger: 0,1.1 5.8,0.854245 7,0.806146 11.6,0.759174 14,0.740159 17.4,0.734031 21.5,0.736694 23.2,0.748204 29,0.801691 34.8,0.901676 36.5,0.935149 40.6,1.040975 44,1.137069 46.4,1.21959 51.5,1.407451 52.2,1.436752 55,1.557159 58,1.7
  y_start: 0,0.515278 3,0.51822 6.5,0.548097 7,0.556146
  y_end:
  half_start: reach=7 junction=0.556146 loads= 3,86.347553 6.5,99.439431
  half_end: reach=0 junction=0 loads=
)=="};
std::string const expectedRefused{R"==(== no length
  refused: span length must be positive
== a negative length and no hangers
  refused: span length must be positive
== no hangers
  refused: at least one hanger is required
== one gap
  refused: at least one hanger is required
== gaps longer than the span
  refused: hanger gaps do not add up to span length
== gaps shorter than the span
  refused: hanger gaps do not add up to span length
== no tension of the messenger wire
  refused: messenger tension must be positive
== a negative tension and gaps which don't add up
  refused: hanger gaps do not add up to span length
== a Y rope as tight as the messenger wire
  refused: Y tension must be lower than messenger tension
== a Y rope tighter than the messenger wire
  refused: Y tension must be lower than messenger tension
== a Y rope tighter than the messenger wire in a span without it
  y_length=0 sag=0.797947 contact=0
  hangers: 5,1.44219 15,1.087547 25,0.910225 35,0.910225 45,1.087547 55,1.44219
  messenger: 0,1.7 5,1.44219 15,1.087547 25,0.910225 30,0.902053 35,0.910225 45,1.087547 55,1.44219 60,1.7
  y_start:
  y_end:
  half_start: reach=0 junction=0 loads=
  half_end: reach=0 junction=0 loads=
== a Y rope tighter than the messenger wire in a span too short for it
  y_length=0 sag=0.367287 contact=0
  hangers: 5,1.53139 20,1.332713 35,1.53139
  messenger: 0,1.7 5,1.53139 20,1.332713 35,1.53139 40,1.7
  y_start:
  y_end:
  half_start: reach=0 junction=0 loads=
  half_end: reach=0 junction=0 loads=
)=="};

} // namespace

TEST_CASE("catenary span solver: spans without Y ropes") {
	CHECK(solved(plainCases()) == expectedPlain);
}

TEST_CASE("catenary span solver: spans with Y ropes") {
	CHECK(solved(yCases()) == expectedY);
}

TEST_CASE("catenary span solver: the spans it refuses") {
	CHECK(solved(refusedCases()) == expectedRefused);
}
