#include "stdafx.h"
#include "doctest.h"
#include "editor/editorConnections.hpp"
#include "editor/editorSwitchDesign.hpp"

#include <cmath>
#include <cstdint>
#include <format>
#include <string>
#include <vector>


namespace
{

editor_track::switch_template shape(std::string const &Name)
{
	for (auto const &design : switch_design::catalogue())
		if (design.name == Name)
		{
			// as editor_track::template_of() makes it, which needs the scenery to link
			std::string error;
			auto const built{switch_design::build(design, error)};
			REQUIRE(built.paths.size() >= 2);
			editor_track::switch_template entry;
			entry.length = built.length;
			entry.ratio = built.ratio;
			entry.radius = built.radius;
			entry.local = {built.paths[0], built.paths[1]};
			entry.local[1].radius = static_cast<float>(built.radius);
			return entry;
		}
	FAIL("no such switch in the catalogue: " << Name);
	return {};
}

connection::line track(double const X, double const Z, double const Dx, double const Dz, double const Length, double const Grade = 0.0)
{
	connection::line result;
	result.start = {X, 0.0, Z};
	result.direction = glm::normalize(glm::dvec2{Dx, Dz});
	result.length = Length;
	result.grade = Grade;
	return result;
}

double rounded(double const Value)
{
	return std::round(Value * 1000.0) / 1000.0 + 0.0;
}

void point(std::string &Text, glm::dvec3 const &Point)
{
	Text += std::format(" ({:.3f} {:.3f} {:.3f})", rounded(Point.x), rounded(Point.y), rounded(Point.z));
}

void path_text(std::string &Text, segment_data const &Path)
{
	for (auto const &at : Path.points)
		point(Text, at);
	Text += std::format(" r{:.3f}", rounded(Path.radius));
	for (auto const &piece : Path.pieces)
	{
		Text += " piece";
		path_text(Text, piece);
	}
}

// what a plan says in words, which the test names in its messages
std::string head(connection::result const &Result)
{
	std::string text{std::format("{} [{}] [{}] sw{} in{} sp{:.3f} pt{:.3f} r{:.3f} cr{} an{:.4f} st", Result.valid, Result.error, Result.warning, Result.switches.size(), Result.inserts.size(), rounded(Result.spacing), rounded(Result.points), rounded(Result.radius),
	                             Result.crossing, rounded(Result.angle))};
	for (auto const value : Result.straights)
		text += std::format(" {:.3f}", rounded(value));
	text += " fan";
	for (auto const value : Result.fan)
		text += std::format(" {:.3f}", rounded(value));
	return text;
}

// and everything of it down to the millimetre, as a hash of the text of it
std::uint64_t detail(connection::result const &Result)
{
	std::string text;
	for (auto const &placed : Result.switches)
	{
		text += std::format(" |sw {} {:.3f} {} {} {}", placed.line, rounded(placed.along), placed.forward, placed.side, placed.second);
		for (auto const &path : placed.paths)
			path_text(text, path);
	}
	for (auto const &path : Result.inserts)
	{
		text += " |in";
		path_text(text, path);
	}
	for (auto const &end : Result.ends)
		point(text, end);
	point(text, Result.centre);
	std::uint64_t hash{14695981039346656037ULL};
	for (auto const character : text)
	{
		hash ^= static_cast<std::uint8_t>(character);
		hash *= 1099511628211ULL;
	}
	return hash;
}


using connection::kind;
using connection::request;

// the plan of every kind of connection over two parallel tracks Spacing apart, the starting track along +z
request between(kind const Kind, std::string const &First, std::string const &Second, double const Spacing, double const Along = 100.0, int const Forward = 1)
{
	request result;
	result.type = Kind;
	result.from = track(0.0, 0.0, 0.0, 1.0, 300.0);
	result.to = {track(Spacing, 0.0, 0.0, 1.0, 300.0)};
	result.along = Along;
	result.forward = Forward;
	result.first = shape(First);
	result.second = shape(Second);
	result.target = 150.0;
	return result;
}

request fan(std::string const &Name, std::vector<double> const &Offsets, double const Start = 200.0)
{
	request result;
	result.type = kind::ladder;
	result.from = track(0.0, 0.0, 0.0, 1.0, 300.0);
	for (auto const offset : Offsets)
		result.to.push_back(track(offset, Start, 0.0, 1.0, 300.0));
	result.along = 50.0;
	result.first = shape(Name);
	result.second = shape(Name);
	return result;
}

request spaced(std::string const &Name, std::vector<double> const &Spacings)
{
	request result;
	result.type = kind::ladder;
	result.from = track(0.0, 0.0, 0.0, 1.0, 300.0);
	result.spacings = Spacings;
	result.along = 50.0;
	result.first = shape(Name);
	result.second = shape(Name);
	return result;
}

using cases_list = std::vector<std::pair<std::string, request>>;

std::string const kA{"Rz 60E1-300-1:9"};
std::string const kB{"Rz 49E1-190-1:7,5"};
std::string const kC{"Rz 49E1-190-1:9"};

// crossovers, double crossovers and scissors over one spacing, with equal and unequal switches, both ways along the track
void spacing_cases(cases_list &List, int const Spacing10, std::string const &A, std::string const &B)
{
	using enum kind;
	for (auto const type : {crossover, double_crossover, scissors})
		for (int mixed = 0; mixed < 2; ++mixed)
			for (int forward : {1, -1})
				List.emplace_back(std::format("{} {} {} {}", connection::word(type), Spacing10, mixed, forward),
				                  between(type, A, mixed ? B : A, Spacing10 / 10.0, forward > 0 ? 100.0 : 200.0, forward));
}

// the switches not usable, the crossovers on their own
void crossover_cases(cases_list &List)
{
	std::string const a{kA};
	std::string const b{kB};
	auto const add = [&](std::string const &Name, request const &Request) { List.emplace_back(Name, Request); };
	// the switches not usable, one by one
	{
		auto request{between(kind::crossover, a, a, 4.5)};
		request.first.double_slip = true;
		add("slip first", request);
		request = between(kind::crossover, a, a, 4.5);
		request.second.double_slip = true;
		add("slip second", request);
		request = between(kind::crossover, a, a, 4.5);
		request.first.stagger = 5.0;
		add("twofold first", request);
		request = between(kind::crossover, a, a, 4.5);
		request.second.stagger = 5.0;
		add("twofold second", request);
		request = between(kind::crossover, a, a, 4.5);
		request.first.length = 0.5;
		add("short first", request);
		request = between(kind::crossover, a, a, 4.5);
		request.second.length = 0.4;
		add("short second", request);
		request = between(kind::crossover, a, a, 4.5);
		request.first.length = 0.51;
		add("just long enough", request);
	}
	// crossovers, double crossovers and scissors over several spacings, with equal and unequal switches, both ways along the track
	for (int spacing10 : {35, 45, 60, 100, 250})
		spacing_cases(List, spacing10, a, b);
	add("crossover no other track", [&] {
		auto request{between(kind::crossover, a, a, 4.5)};
		request.to.clear();
		return request;
	}());
	add("crossover on the other side", [&] {
		auto request{between(kind::crossover, a, a, -4.5)};
		return request;
	}());
	add("crossover with a radius", between(kind::crossover, a, b, 6.0));
	add("crossover with a given radius", [&] {
		auto request{between(kind::crossover, a, b, 6.0)};
		request.radius = 250.0;
		return request;
	}());
	add("crossover a long insert asked for", [&] {
		auto request{between(kind::crossover, a, a, 4.5)};
		request.insert = 40.0;
		return request;
	}());
	add("crossover with a long insert and a curve", [&] {
		auto request{between(kind::crossover, a, b, 6.0)};
		request.insert = 40.0;
		return request;
	}());
	add("crossover target low", [&] {
		auto request{between(kind::crossover, a, b, 6.0)};
		request.target = -50.0;
		return request;
	}());
	add("crossover target high", [&] {
		auto request{between(kind::crossover, a, b, 6.0)};
		request.target = 5000.0;
		return request;
	}());
	add("crossover off the start", between(kind::crossover, a, a, 4.5, 10.0, -1));
	add("crossover off the end", between(kind::crossover, a, a, 4.5, 295.0, 1));
	add("crossover on a grade", [&] {
		auto request{between(kind::crossover, a, a, 6.0)};
		request.from.grade = 0.01;
		request.to.front().grade = 0.01;
		return request;
	}());
	add("crossover to a track at an angle", [&] {
		auto request{between(kind::crossover, a, a, 6.0)};
		request.to = {track(6.0, 0.0, 0.05, 1.0, 300.0)};
		return request;
	}());
	add("crossover to a track at a bigger angle", [&] {
		auto request{between(kind::crossover, a, a, 6.0)};
		request.to = {track(6.0, 0.0, 0.3, 1.0, 300.0)};
		return request;
	}());
	add("crossover to a track meeting it", [&] {
		auto request{between(kind::crossover, a, a, 6.0)};
		request.to = {track(30.0, 0.0, -0.4, 1.0, 300.0)};
		return request;
	}());
	add("crossover to a track running away from it", [&] {
		auto request{between(kind::crossover, a, a, 6.0)};
		request.to = {track(6.0, 0.0, 0.4, 1.0, 300.0)};
		return request;
	}());
	add("crossover to a track against it", [&] {
		auto request{between(kind::crossover, a, a, 6.0)};
		request.to = {track(6.0, 300.0, 0.0, -1.0, 300.0)};
		return request;
	}());
	add("crossover to a track along it", [&] {
		auto request{between(kind::crossover, a, a, 6.0)};
		request.to = {track(0.0, 0.0, 0.0, 1.0, 300.0)};
		return request;
	}());
	add("crossover with the second template flat", [&] {
		auto request{between(kind::crossover, a, a, 6.0)};
		request.second.local[1] = request.second.local[0];
		return request;
	}());
	add("crossover with the first template flat", [&] {
		auto request{between(kind::crossover, a, a, 6.0)};
		request.first.local[1] = request.first.local[0];
		return request;
	}());
	add("crossover with the first template of one path", [&] {
		auto request{between(kind::crossover, a, a, 6.0)};
		request.first.local = {};
		return request;
	}());
	add("crossover with a template of other angles", between(kind::crossover, a, "Rz S42-70-1:5 industrial", 5.0));
	add("crossover steep switches", between(kind::crossover, "Rz S42-70-1:5 industrial", "Rz S42-70-1:5 industrial", 3.8));
	add("crossover long switches", between(kind::crossover, "Rz 60E1-2500-1:26,5 movable nose", "Rz 60E1-2500-1:26,5 movable nose", 4.5));
	add("crossover long and short", between(kind::crossover, "Rz 60E1-2500-1:26,5 movable nose", a, 4.5));
	add("crossover meeting at an angle too big", between(kind::crossover, a, "Rls 49E1-215-1:4,8", 6.0));
}

// the double crossovers and the scissors
void double_crossover_and_scissors_cases(cases_list &List)
{
	std::string const a{kA};
	std::string const b{kB};
	std::string const c{kC};
	auto const add = [&](std::string const &Name, request const &Request) { List.emplace_back(Name, Request); };
	for (auto const type : {kind::double_crossover, kind::scissors})
	{
		add(std::format("{} narrow", connection::word(type)), between(type, a, a, 4.0));
		add(std::format("{} on a grade", connection::word(type)), [&] {
			auto request{between(type, a, a, 6.0)};
			request.from.grade = 0.01;
			request.to.front().grade = 0.01;
			return request;
		}());
		add(std::format("{} to a track at an angle", connection::word(type)), [&] {
			auto request{between(type, a, a, 6.0)};
			request.to = {track(6.0, 0.0, 0.01, 1.0, 300.0)};
			return request;
		}());
		add(std::format("{} on the other side", connection::word(type)), between(type, a, a, -6.0));
		add(std::format("{} from the end", connection::word(type)), between(type, a, a, 6.0, 280.0, -1));
	}
	for (double gap : {-3.0, 0.0, 2.0, 10.0, 40.0, 150.0})
		for (bool together : {false, true})
		{
			auto request{between(kind::double_crossover, a, a, 6.0)};
			request.gap = gap;
			request.together = together;
			add(std::format("double crossover gap {} together {}", gap, together), request);
			request.forward = -1;
			request.along = 200.0;
			add(std::format("double crossover back gap {} together {}", gap, together), request);
		}
	for (double gap : {0.0, 10.0, 60.0})
		for (bool together : {false, true})
		{
			auto request{between(kind::double_crossover, a, b, 6.0)};
			request.gap = gap;
			request.together = together;
			add(std::format("double crossover mixed gap {} together {}", gap, together), request);
		}
	add("scissors close", between(kind::scissors, a, a, 4.5, 100.0, 1));
	add("scissors apart", between(kind::scissors, a, a, 12.0, 100.0, 1));
	add("scissors very close", between(kind::scissors, a, a, 4.2, 100.0, 1));
	add("scissors end of the track", between(kind::scissors, a, a, 6.0, 20.0, -1));
	add("scissors edge of the track", between(kind::scissors, a, a, 6.0, 280.0, 1));
	add("scissors steep", between(kind::scissors, "Rz S42-70-1:5 industrial", "Rz S42-70-1:5 industrial", 4.5));
	add("scissors steep apart", between(kind::scissors, "Rz S42-70-1:5 industrial", "Rz S42-70-1:5 industrial", 9.0));
	add("scissors the other switch", between(kind::scissors, a, c, 6.0));
}

// ladders onto a fan
void fan_ladder_cases(cases_list &List)
{
	std::string const a{kA};
	std::string const b{kB};
	auto const add = [&](std::string const &Name, request const &Request) { List.emplace_back(Name, Request); };
	// ladders onto a fan
	for (auto const offset : {0.5, 1.0, 3.5, 4.5, 5.0, 6.0})
		for (bool negative : {false, true})
			add(std::format("ladder one track {} {}", offset, negative), fan(a, {negative ? -offset : offset}));
	add("ladder two tracks", fan(a, {5.0, 10.0}));
	add("ladder two tracks the other side", fan(a, {-5.0, -10.0}));
	add("ladder three tracks", fan(a, {4.5, 9.0, 13.5}));
	add("ladder three tracks of other switches", [&] {
		auto request{fan(a, {4.5, 9.0, 13.5})};
		request.second = shape(b);
		return request;
	}());
	add("ladder tracks 1 m apart", fan(a, {5.0, 6.0}));
	add("ladder tracks too close", fan(a, {5.0, 5.5}));
	add("ladder tracks in the wrong order", fan(a, {10.0, 5.0}));
	add("ladder tracks on both sides", fan(a, {5.0, -10.0}));
	add("ladder tracks not parallel", [&] {
		auto request{fan(a, {5.0, 10.0})};
		request.to[1].direction = glm::normalize(glm::dvec2{0.01, 1.0});
		return request;
	}());
	add("ladder tracks against", [&] {
		auto request{fan(a, {5.0, 10.0})};
		request.to[1].direction = {0.0, -1.0};
		request.to[1].start.z = 500.0;
		return request;
	}());
	add("ladder track starting early", fan(a, {5.0, 10.0}, 0.0));
	add("ladder track starting late", fan(a, {5.0, 10.0}, 280.0));
	add("ladder tracks starting at the switch", fan(a, {5.0, 10.0}, 100.0));
	// a track of the fan starting exactly where the ladder lands on it: no straight between
	{
		auto const probe{connection::plan(fan(a, {5.0}))};
		REQUIRE(probe.valid);
		add("ladder track starting where the ladder lands", fan(a, {5.0}, probe.inserts.back().points[segment_data::point::start].z));
	}
	add("ladder tracks very close", fan(a, {1.2, 2.4}));
	add("ladder with a radius", [&] {
		auto request{fan(a, {5.0, 10.0})};
		request.radius = 500.0;
		return request;
	}());
	add("ladder with small switches", fan("Rz S42-70-1:5 industrial", {4.0, 8.0, 12.0}));
	add("ladder with long switches", fan("Rz 60E1-2500-1:26,5 movable nose", {5.0, 10.0}));
	add("ladder from the end of the track", [&] {
		auto request{fan(a, {5.0, 10.0})};
		request.along = 290.0;
		return request;
	}());
	add("ladder back", [&] {
		auto request{fan(a, {5.0, 10.0})};
		request.along = 250.0;
		request.forward = -1;
		for (auto &fanned : request.to)
		{
			fanned.start.z = 0.0;
		}
		return request;
	}());
	add("ladder back from the start", [&] {
		auto request{fan(a, {5.0, 10.0})};
		request.along = 5.0;
		request.forward = -1;
		return request;
	}());
	add("ladder switch flat", [&] {
		auto request{fan(a, {5.0, 10.0})};
		request.first.local[1] = request.first.local[0];
		return request;
	}());
	add("ladder switch no diverging", [&] {
		auto request{fan(a, {5.0})};
		request.first.local = {};
		return request;
	}());
	add("ladder second flat", [&] {
		auto request{fan(a, {5.0, 10.0})};
		request.second.local[1] = request.second.local[0];
		return request;
	}());
	add("ladder slip", [&] {
		auto request{fan(a, {5.0, 10.0})};
		request.second.double_slip = true;
		return request;
	}());
	add("ladder on a grade", [&] {
		auto request{fan(a, {5.0, 10.0})};
		request.from.grade = 0.02;
		for (auto &fanned : request.to)
			fanned.grade = 0.02;
		return request;
	}());
}

// ladders with no fan
void spaced_ladder_cases(cases_list &List)
{
	std::string const a{kA};
	std::string const b{kB};
	auto const add = [&](std::string const &Name, request const &Request) { List.emplace_back(Name, Request); };
	// ladders with no fan
	for (auto const &spacings : std::vector<std::vector<double>>{{}, {0.5}, {1.0}, {5.0}, {5.0, 0.5}, {5.0, 5.0}, {4.5, 4.5, 4.5}, {3.0, 3.0}, {5.0, 1.0, 5.0}})
	{
		std::string text;
		for (auto const spacing : spacings)
			text += std::format(" {}", spacing);
		add("ladder spacings" + text, spaced(a, spacings));
	}
	add("ladder spacings a stub", [&] {
		auto request{spaced(a, {5.0, 5.0})};
		request.stub = 0.2;
		return request;
	}());
	add("ladder spacings a long stub", [&] {
		auto request{spaced(a, {5.0, 5.0})};
		request.stub = 60.0;
		return request;
	}());
	add("ladder spacings on the other side", [&] {
		auto request{spaced(a, {5.0, 5.0})};
		request.side = -1;
		return request;
	}());
	add("ladder spacings back", [&] {
		auto request{spaced(a, {5.0, 5.0})};
		request.forward = -1;
		request.along = 200.0;
		return request;
	}());
	add("ladder spacings with a radius", [&] {
		auto request{spaced(a, {5.0, 5.0})};
		request.radius = 700.0;
		return request;
	}());
	add("ladder spacings of other switches", [&] {
		auto request{spaced(a, {5.0, 5.0})};
		request.second = shape(b);
		return request;
	}());
	add("ladder spacings of steep switches", spaced("Rz S42-70-1:5 industrial", {4.0, 4.0, 4.0}));
	add("ladder spacings of flat switches", [&] {
		auto request{spaced(a, {5.0, 5.0})};
		request.second.local[1] = request.second.local[0];
		return request;
	}());
}

cases_list cases()
{
	cases_list list;
	crossover_cases(list);
	double_crossover_and_scissors_cases(list);
	fan_ladder_cases(list);
	spaced_ladder_cases(list);
	return list;
}


struct expectation
{
	char const *name;
	char const *head;
	std::uint64_t detail;
};

// what the planning of the connections gave on 2026-12-19, before the plan of a ladder and of the crossings was split into
// functions: the words of the answer, and the hash of the rounded numbers of every switch and insert
std::vector<expectation> const golden{
	{"slip first", "false [A connection is made of ordinary switches, not of slips, crossings or double switches] [] sw0 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"slip second", "false [A connection is made of ordinary switches, not of slips, crossings or double switches] [] sw0 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"twofold first", "false [A connection is made of ordinary switches, not of slips, crossings or double switches] [] sw0 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"twofold second", "false [A connection is made of ordinary switches, not of slips, crossings or double switches] [] sw0 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"short first", "false [A connection is made of ordinary switches, not of slips, crossings or double switches] [] sw0 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"short second", "false [A connection is made of ordinary switches, not of slips, crossings or double switches] [] sw0 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"just long enough", "true [] [] sw2 in1 sp4.500 pt40.749 r0.000 crfalse an0.0000 st 7.518 fan", 0x623b9dd5dfa45a0bULL},
	{"crossover 35 0 1", "false [The tracks are 0.17 m too close for these switches] [] sw0 in0 sp3.500 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover 35 0 -1", "false [The tracks are 0.17 m too close for these switches] [] sw0 in0 sp3.500 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover 35 1 1", "false [The aligning curve R 190 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp3.500 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover 35 1 -1", "false [The aligning curve R 190 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp3.500 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double_crossover 35 0 1", "false [The tracks are 0.17 m too close for these switches] [] sw0 in0 sp3.500 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double_crossover 35 0 -1", "false [The tracks are 0.17 m too close for these switches] [] sw0 in0 sp3.500 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double_crossover 35 1 1", "false [The aligning curve R 190 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp3.500 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double_crossover 35 1 -1", "false [The aligning curve R 190 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp3.500 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"scissors 35 0 1", "false [The tracks are 0.17 m too close for these switches] [] sw0 in0 sp3.500 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"scissors 35 0 -1", "false [The tracks are 0.17 m too close for these switches] [] sw0 in0 sp3.500 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"scissors 35 1 1", "false [The aligning curve R 190 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp3.500 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"scissors 35 1 -1", "false [The aligning curve R 190 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp3.500 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover 45 0 1", "true [] [] sw2 in1 sp4.500 pt40.749 r0.000 crfalse an0.0000 st 7.518 fan", 0x623b9dd5dfa45a0bULL},
	{"crossover 45 0 -1", "true [] [] sw2 in1 sp4.500 pt40.749 r0.000 crfalse an0.0000 st 7.518 fan", 0x62050fe20417865aULL},
	{"crossover 45 1 1", "false [The aligning curve R 190 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp4.500 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover 45 1 -1", "false [The aligning curve R 190 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp4.500 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double_crossover 45 0 1", "true [] [] sw4 in2 sp4.500 pt40.749 r0.000 crfalse an0.0000 st 7.518 7.518 fan", 0xf446deb8569a5baeULL},
	{"double_crossover 45 0 -1", "true [] [] sw4 in2 sp4.500 pt40.749 r0.000 crfalse an0.0000 st 7.518 7.518 fan", 0x465016af57487d99ULL},
	{"double_crossover 45 1 1", "false [The aligning curve R 190 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp4.500 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double_crossover 45 1 -1", "false [The aligning curve R 190 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp4.500 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"scissors 45 0 1", "true [] [] sw4 in0 sp4.500 pt40.749 r0.000 crtrue an0.2210 st 7.518 7.518 fan", 0xb358e33ab110eed3ULL},
	{"scissors 45 0 -1", "true [] [] sw4 in0 sp4.500 pt40.749 r0.000 crtrue an0.2210 st 7.518 7.518 fan", 0x1f1e4400554d04e5ULL},
	{"scissors 45 1 1", "false [The aligning curve R 190 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp4.500 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"scissors 45 1 -1", "false [The aligning curve R 190 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp4.500 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover 60 0 1", "true [] [] sw2 in1 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 fan", 0xd4801f380145d112ULL},
	{"crossover 60 0 -1", "true [] [] sw2 in1 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 fan", 0x1ca2e8424f3b0753ULL},
	{"crossover 60 1 1", "true [] [] sw2 in3 sp6.000 pt49.456 r190.000 crfalse an0.0000 st 6.000 10.073 fan", 0xbdafb39eab5bbcb1ULL},
	{"crossover 60 1 -1", "true [] [] sw2 in3 sp6.000 pt49.456 r190.000 crfalse an0.0000 st 6.000 10.073 fan", 0x575ce378a3d72e7aULL},
	{"double_crossover 60 0 1", "true [] [] sw4 in2 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 21.101 fan", 0x983ac6b5b87bf17cULL},
	{"double_crossover 60 0 -1", "true [] [] sw4 in2 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 21.101 fan", 0xa33bff47f0cacfbfULL},
	{"double_crossover 60 1 1", "true [] [] sw4 in6 sp6.000 pt49.456 r190.000 crfalse an0.0000 st 6.000 10.073 10.073 6.000 fan", 0x26014c1964965dd6ULL},
	{"double_crossover 60 1 -1", "true [] [] sw4 in6 sp6.000 pt49.456 r190.000 crfalse an0.0000 st 6.000 10.073 10.073 6.000 fan", 0x2760249fcb177e75ULL},
	{"scissors 60 0 1", "true [] [] sw4 in0 sp6.000 pt54.332 r0.000 crtrue an0.2210 st 21.101 21.101 fan", 0x925ec5cb3ce7ac00ULL},
	{"scissors 60 0 -1", "true [] [] sw4 in0 sp6.000 pt54.332 r0.000 crtrue an0.2210 st 21.101 21.101 fan", 0xc4ba8e0f076a5e8eULL},
	{"scissors 60 1 1", "false [A scissors crossover needs parallel tracks and switches of the same angle] [] sw0 in0 sp6.000 pt49.456 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"scissors 60 1 -1", "false [A scissors crossover needs parallel tracks and switches of the same angle] [] sw0 in0 sp6.000 pt49.456 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover 100 0 1", "true [] [] sw2 in1 sp10.000 pt90.554 r0.000 crfalse an0.0000 st 57.323 fan", 0xb9e600d5499d34daULL},
	{"crossover 100 0 -1", "true [] [] sw2 in1 sp10.000 pt90.554 r0.000 crfalse an0.0000 st 57.323 fan", 0x2dbc6be691b91fcdULL},
	{"crossover 100 1 1", "true [] [] sw2 in3 sp10.000 pt79.720 r190.000 crfalse an0.0000 st 6.000 40.338 fan", 0xe2aac1bc86af9909ULL},
	{"crossover 100 1 -1", "true [] [] sw2 in3 sp10.000 pt79.720 r190.000 crfalse an0.0000 st 6.000 40.338 fan", 0xd006cf2b98a02776ULL},
	{"double_crossover 100 0 1", "false [The switch on the other track runs off the end of its straight] [] sw0 in0 sp10.000 pt90.554 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double_crossover 100 0 -1", "false [The switch on the other track runs off the end of its straight] [] sw0 in0 sp10.000 pt90.554 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double_crossover 100 1 1", "false [The aligning curve R 190 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp10.000 pt79.720 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double_crossover 100 1 -1", "false [The aligning curve R 190 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp10.000 pt79.720 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"scissors 100 0 1", "true [] [] sw4 in0 sp10.000 pt90.554 r0.000 crtrue an0.2210 st 57.323 57.323 fan", 0x292ad862c2f33e6cULL},
	{"scissors 100 0 -1", "true [] [] sw4 in0 sp10.000 pt90.554 r0.000 crtrue an0.2210 st 57.323 57.323 fan", 0x604d7e44026056fcULL},
	{"scissors 100 1 1", "false [A scissors crossover needs parallel tracks and switches of the same angle] [] sw0 in0 sp10.000 pt79.720 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"scissors 100 1 -1", "false [A scissors crossover needs parallel tracks and switches of the same angle] [] sw0 in0 sp10.000 pt79.720 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover 250 0 1", "false [The switch on the other track runs off the end of its straight] [] sw0 in0 sp25.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover 250 0 -1", "false [The switch on the other track runs off the end of its straight] [] sw0 in0 sp25.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover 250 1 1", "false [The aligning curve R 190 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp25.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover 250 1 -1", "false [The aligning curve R 190 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp25.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double_crossover 250 0 1", "false [The switch on the other track runs off the end of its straight] [] sw0 in0 sp25.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double_crossover 250 0 -1", "false [The switch on the other track runs off the end of its straight] [] sw0 in0 sp25.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double_crossover 250 1 1", "false [The aligning curve R 190 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp25.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double_crossover 250 1 -1", "false [The aligning curve R 190 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp25.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"scissors 250 0 1", "false [The switch on the other track runs off the end of its straight] [] sw0 in0 sp25.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"scissors 250 0 -1", "false [The switch on the other track runs off the end of its straight] [] sw0 in0 sp25.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"scissors 250 1 1", "false [The aligning curve R 190 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp25.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"scissors 250 1 -1", "false [The aligning curve R 190 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp25.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover no other track", "false [Drag onto the other track] [] sw0 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover on the other side", "true [] [] sw2 in1 sp4.500 pt40.749 r0.000 crfalse an0.0000 st 7.518 fan", 0xee4845e58d8d5da1ULL},
	{"crossover with a radius", "true [] [] sw2 in3 sp6.000 pt49.456 r190.000 crfalse an0.0000 st 6.000 10.073 fan", 0xbdafb39eab5bbcb1ULL},
	{"crossover with a given radius", "true [] [] sw2 in3 sp6.000 pt49.564 r250.000 crfalse an0.0000 st 6.000 8.867 fan", 0x89256a918de4114dULL},
	{"crossover a long insert asked for", "true [] [The straight between the curves of the switches is 7.52 m, under 40 m] sw2 in1 sp4.500 pt40.749 r0.000 crfalse an0.0000 st 7.518 fan", 0x623b9dd5dfa45a0bULL},
	{"crossover with a long insert and a curve", "false [The aligning curve R 190 m with 40 m straights doesn't fit between the switches] [] sw0 in0 sp6.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover target low", "true [] [] sw2 in3 sp6.000 pt49.456 r190.000 crfalse an0.0000 st 6.000 10.073 fan", 0xbdafb39eab5bbcb1ULL},
	{"crossover target high", "true [] [] sw2 in3 sp6.000 pt50.258 r190.000 crfalse an0.0000 st 10.874 6.000 fan", 0xbf78b52888f41006ULL},
	{"crossover off the start", "false [A switch of the connection runs off the end of its straight] [] sw0 in0 sp4.500 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover off the end", "false [A switch of the connection runs off the end of its straight] [] sw0 in0 sp4.500 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover on a grade", "true [] [] sw2 in1 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 fan", 0x0040922c694c576dULL},
	{"crossover to a track at an angle", "true [] [] sw2 in3 sp10.986 pt120.541 r300.000 crfalse an0.0000 st 6.000 66.347 fan", 0xc5eb5bcc8b204bc3ULL},
	{"crossover to a track at a bigger angle", "false [The aligning curve R 300 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp34.482 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover to a track meeting it", "false [The aligning curve R 300 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp9.285 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover to a track running away from it", "false [The aligning curve R 300 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp42.710 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover to a track against it", "true [] [] sw2 in1 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 fan", 0xd2d082532c3eefb7ULL},
	{"crossover to a track along it", "true [] [] sw2 in3 sp0.000 pt111.213 r300.000 crfalse an0.0000 st 6.000 6.000 fan", 0xef5e0a94a07e265eULL},
	{"crossover with the second template flat", "true [] [] sw2 in3 sp6.000 pt110.009 r300.000 crfalse an0.0000 st 21.101 6.000 fan", 0x6f4592ce9a8a937aULL},
	{"crossover with the first template flat", "true [] [] sw2 in3 sp6.000 pt110.009 r300.000 crfalse an0.0000 st 6.000 21.101 fan", 0x229891e5e14a1898ULL},
	{"crossover with the first template of one path", "false [The switch on the other track runs off the end of its straight] [] sw0 in0 sp6.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover with a template of other angles", "false [The aligning curve R 70 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp5.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover steep switches", "true [] [The straight between the curves of the switches is 5.53 m, under 6 m] sw2 in1 sp3.800 pt19.376 r0.000 crfalse an0.0000 st 1.960 fan", 0x7cda49aa7e5021fdULL},
	{"crossover long switches", "false [The switch on the other track runs off the end of its straight] [] sw0 in0 sp4.500 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover long and short", "false [The aligning curve R 300 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp4.500 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"crossover meeting at an angle too big", "true [] [] sw2 in3 sp6.000 pt59.311 r215.000 crfalse an0.0000 st 20.239 6.000 fan", 0x7d7280774f1ca9d9ULL},
	{"double_crossover narrow", "true [] [The straight between the curves of the switches is 2.99 m, under 6 m] sw4 in2 sp4.000 pt36.222 r0.000 crfalse an0.0000 st 2.990 2.990 fan", 0xe5d3adf472d5aa1cULL},
	{"double_crossover on a grade", "true [] [] sw4 in2 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 21.101 fan", 0xb4c981d35f97829bULL},
	{"double_crossover to a track at an angle", "false [The aligning curve R 300 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp7.000 pt67.060 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double_crossover on the other side", "true [] [] sw4 in2 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 21.101 fan", 0x2667194841521bd4ULL},
	{"double_crossover from the end", "true [] [] sw4 in2 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 21.101 fan", 0x4e1048ce71a9d7abULL},
	{"scissors narrow", "false [The tracks are too close for the crossing of a scissors crossover: 0.11 m more spacing is needed] [The straight between the curves of the switches is 2.99 m, under 6 m] sw4 in0 sp4.000 pt36.222 r0.000 crfalse an0.0000 st 2.990 2.990 fan", 0x9147c444432d131eULL},
	{"scissors on a grade", "true [] [] sw4 in0 sp6.000 pt54.332 r0.000 crtrue an0.2210 st 21.101 21.101 fan", 0xb10d02bc798559ecULL},
	{"scissors to a track at an angle", "false [A scissors crossover needs parallel tracks and switches of the same angle] [] sw0 in0 sp7.000 pt67.060 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"scissors on the other side", "true [] [] sw4 in0 sp6.000 pt54.332 r0.000 crtrue an0.2210 st 21.101 21.101 fan", 0x0cc8407415549aafULL},
	{"scissors from the end", "true [] [] sw4 in0 sp6.000 pt54.332 r0.000 crtrue an0.2210 st 21.101 21.101 fan", 0x19dfe917fd2b08cbULL},
	{"double crossover gap -3 together false", "true [] [] sw4 in2 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 21.101 fan", 0x42b7375440f436b4ULL},
	{"double crossover back gap -3 together false", "true [] [] sw4 in2 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 21.101 fan", 0x922d0c6b26ac6047ULL},
	{"double crossover gap -3 together true", "true [] [] sw4 in2 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 21.101 fan", 0x38f9619d9bd0994fULL},
	{"double crossover back gap -3 together true", "true [] [] sw4 in2 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 21.101 fan", 0xecfdc27f43b93445ULL},
	{"double crossover gap 0 together false", "true [] [] sw4 in2 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 21.101 fan", 0x42b7375440f436b4ULL},
	{"double crossover back gap 0 together false", "true [] [] sw4 in2 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 21.101 fan", 0x922d0c6b26ac6047ULL},
	{"double crossover gap 0 together true", "true [] [] sw4 in2 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 21.101 fan", 0x38f9619d9bd0994fULL},
	{"double crossover back gap 0 together true", "true [] [] sw4 in2 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 21.101 fan", 0xecfdc27f43b93445ULL},
	{"double crossover gap 2 together false", "true [] [] sw4 in2 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 21.101 fan", 0xcbbdcf5badd1b1f6ULL},
	{"double crossover back gap 2 together false", "true [] [] sw4 in2 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 21.101 fan", 0xdd8c3ca351af4ab1ULL},
	{"double crossover gap 2 together true", "true [] [] sw4 in2 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 21.101 fan", 0x93b7639062d78c19ULL},
	{"double crossover back gap 2 together true", "true [] [] sw4 in2 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 21.101 fan", 0x39f61020062f1031ULL},
	{"double crossover gap 10 together false", "true [] [] sw4 in2 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 21.101 fan", 0x6f47c5377182751aULL},
	{"double crossover back gap 10 together false", "true [] [] sw4 in2 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 21.101 fan", 0x0bd8d93af53a3f41ULL},
	{"double crossover gap 10 together true", "true [] [] sw4 in2 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 21.101 fan", 0x6245a8c7b30970ffULL},
	{"double crossover back gap 10 together true", "true [] [] sw4 in2 sp6.000 pt54.332 r0.000 crfalse an0.0000 st 21.101 21.101 fan", 0xe671cfcf7a8e687fULL},
	{"double crossover gap 40 together false", "false [The switch on the other track runs off the end of its straight] [] sw0 in0 sp6.000 pt54.332 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double crossover back gap 40 together false", "false [The switch on the other track runs off the end of its straight] [] sw0 in0 sp6.000 pt54.332 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double crossover gap 40 together true", "false [The switch on the other track runs off the end of its straight] [] sw0 in0 sp6.000 pt54.332 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double crossover back gap 40 together true", "false [The switch on the other track runs off the end of its straight] [] sw0 in0 sp6.000 pt54.332 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double crossover gap 150 together false", "false [A switch of the connection runs off the end of its straight] [] sw0 in0 sp6.000 pt54.332 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double crossover back gap 150 together false", "false [A switch of the connection runs off the end of its straight] [] sw0 in0 sp6.000 pt54.332 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double crossover gap 150 together true", "false [A switch of the connection runs off the end of its straight] [] sw0 in0 sp6.000 pt54.332 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double crossover back gap 150 together true", "false [A switch of the connection runs off the end of its straight] [] sw0 in0 sp6.000 pt54.332 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double crossover mixed gap 0 together false", "true [] [] sw4 in6 sp6.000 pt49.456 r190.000 crfalse an0.0000 st 6.000 10.073 10.073 6.000 fan", 0x6eeb693d5b19dde2ULL},
	{"double crossover mixed gap 0 together true", "true [] [] sw4 in6 sp6.000 pt49.456 r190.000 crfalse an0.0000 st 6.000 10.073 6.000 10.073 fan", 0x653ca41f1a7865a1ULL},
	{"double crossover mixed gap 10 together false", "true [] [] sw4 in6 sp6.000 pt49.456 r190.000 crfalse an0.0000 st 6.000 10.073 10.073 6.000 fan", 0x329cb345b3424a70ULL},
	{"double crossover mixed gap 10 together true", "true [] [] sw4 in6 sp6.000 pt49.456 r190.000 crfalse an0.0000 st 6.000 10.073 6.000 10.073 fan", 0xa53217ba3aec5c15ULL},
	{"double crossover mixed gap 60 together false", "false [The aligning curve R 190 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp6.000 pt49.456 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"double crossover mixed gap 60 together true", "false [The aligning curve R 190 m with 6 m straights doesn't fit between the switches] [] sw0 in0 sp6.000 pt49.456 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"scissors close", "true [] [] sw4 in0 sp4.500 pt40.749 r0.000 crtrue an0.2210 st 7.518 7.518 fan", 0xb358e33ab110eed3ULL},
	{"scissors apart", "true [] [] sw4 in0 sp12.000 pt108.665 r0.000 crtrue an0.2210 st 75.434 75.434 fan", 0x3732fcf6d3f34aedULL},
	{"scissors very close", "true [] [The straight between the curves of the switches is 4.80 m, under 6 m] sw4 in0 sp4.200 pt38.033 r0.000 crtrue an0.2210 st 4.802 4.802 fan", 0x282b844e9ebd8f42ULL},
	{"scissors end of the track", "false [A switch of the connection runs off the end of its straight] [] sw0 in0 sp6.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"scissors edge of the track", "false [A switch of the connection runs off the end of its straight] [] sw0 in0 sp6.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"scissors steep", "true [] [] sw4 in0 sp4.500 pt22.946 r0.000 crtrue an0.3950 st 5.530 5.530 fan", 0x03621d64e0fb3b4eULL},
	{"scissors steep apart", "true [] [] sw4 in0 sp9.000 pt45.891 r0.000 crtrue an0.3950 st 28.475 28.475 fan", 0x2557335c04520f48ULL},
	{"scissors the other switch", "true [] [] sw4 in0 sp6.000 pt54.332 r0.000 crtrue an0.2210 st 21.102 21.102 fan", 0x349ecfa87caddcfcULL},
	{"ladder one track 0.5 false", "false [The tracks of a fan have to be parallel, on one side and at least 1 m apart] [] sw0 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"ladder one track 0.5 true", "false [The tracks of a fan have to be parallel, on one side and at least 1 m apart] [] sw0 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"ladder one track 1 false", "false [Track 1 of the fan is 2.67 m too close to the previous one for these switches] [] sw1 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x84cd9107bbe09745ULL},
	{"ladder one track 1 true", "false [Track 1 of the fan is 2.67 m too close to the previous one for these switches] [] sw1 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x241f89d58d01b5a6ULL},
	{"ladder one track 3.5 false", "false [Track 1 of the fan is 0.17 m too close to the previous one for these switches] [] sw1 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x84cd9107bbe09745ULL},
	{"ladder one track 3.5 true", "false [Track 1 of the fan is 0.17 m too close to the previous one for these switches] [] sw1 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x241f89d58d01b5a6ULL},
	{"ladder one track 4.5 false", "true [] [] sw1 in3 sp4.500 pt0.000 r300.000 crfalse an0.0000 st 7.518 fan 4.500", 0x198bef5a82935394ULL},
	{"ladder one track 4.5 true", "true [] [] sw1 in3 sp4.500 pt0.000 r300.000 crfalse an0.0000 st 7.518 fan 4.500", 0x2315ef3286d816faULL},
	{"ladder one track 5 false", "true [] [] sw1 in3 sp5.000 pt0.000 r300.000 crfalse an0.0000 st 12.046 fan 5.000", 0x21cd568d84b87834ULL},
	{"ladder one track 5 true", "true [] [] sw1 in3 sp5.000 pt0.000 r300.000 crfalse an0.0000 st 12.046 fan 5.000", 0xa5a5944c45da7faeULL},
	{"ladder one track 6 false", "true [] [] sw1 in3 sp6.000 pt0.000 r300.000 crfalse an0.0000 st 21.101 fan 6.000", 0x91d7ad6be24d50afULL},
	{"ladder one track 6 true", "true [] [] sw1 in3 sp6.000 pt0.000 r300.000 crfalse an0.0000 st 21.101 fan 6.000", 0x7528b9f123cf07a9ULL},
	{"ladder two tracks", "true [] [] sw2 in5 sp5.000 pt0.000 r300.000 crfalse an0.0000 st 12.046 12.047 fan 5.000 10.000", 0x81b283e2223c1fa9ULL},
	{"ladder two tracks the other side", "true [] [] sw2 in5 sp5.000 pt0.000 r300.000 crfalse an0.0000 st 12.046 12.047 fan 5.000 10.000", 0x479f7b019d9f6e4aULL},
	{"ladder three tracks", "false [Track 3 of the fan reaches into the ladder, it has to start 4.73 m further on] [] sw3 in6 sp0.000 pt0.000 r300.000 crfalse an0.0000 st 7.518 7.519 7.519 fan", 0x6de0f0dc8603d066ULL},
	{"ladder three tracks of other switches", "true [] [] sw3 in9 sp4.500 pt0.000 r190.000 crfalse an0.0000 st 14.435 15.527 14.703 fan 4.500 9.000 13.500", 0x3f876d46a4bb8940ULL},
	{"ladder tracks 1 m apart", "false [Track 2 of the fan is 2.67 m too close to the previous one for these switches] [] sw2 in2 sp0.000 pt0.000 r0.000 crfalse an0.0000 st 12.046 fan", 0x1d662f1f3c34b186ULL},
	{"ladder tracks too close", "false [The tracks of a fan have to be parallel, on one side and at least 1 m apart] [] sw0 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"ladder tracks in the wrong order", "false [The tracks of a fan have to be parallel, on one side and at least 1 m apart] [] sw0 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"ladder tracks on both sides", "false [The tracks of a fan have to be parallel, on one side and at least 1 m apart] [] sw0 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"ladder tracks not parallel", "false [The tracks of a fan have to be parallel, on one side and at least 1 m apart] [] sw0 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"ladder tracks against", "true [] [] sw2 in5 sp5.000 pt0.000 r300.000 crfalse an0.0000 st 12.046 12.047 fan 5.000 10.000", 0x81b283e2223c1fa9ULL},
	{"ladder track starting early", "false [Track 1 of the fan reaches into the ladder, it has to start 128.23 m further on] [] sw2 in1 sp0.000 pt0.000 r0.000 crfalse an0.0000 st 12.046 fan", 0xa4bf4095543c7028ULL},
	{"ladder track starting late", "true [] [] sw2 in5 sp5.000 pt0.000 r300.000 crfalse an0.0000 st 12.046 12.047 fan 5.000 10.000", 0x4a83fc317c6e4bd9ULL},
	{"ladder tracks starting at the switch", "false [Track 1 of the fan reaches into the ladder, it has to start 28.23 m further on] [] sw2 in1 sp0.000 pt0.000 r0.000 crfalse an0.0000 st 12.046 fan", 0xa4bf4095543c7028ULL},
	{"ladder track starting where the ladder lands", "true [] [] sw1 in2 sp5.000 pt0.000 r300.000 crfalse an0.0000 st 12.046 fan 5.000", 0x7f4f921a39a90be6ULL},
	{"ladder tracks very close", "false [Track 1 of the fan is 2.47 m too close to the previous one for these switches] [] sw1 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x84cd9107bbe09745ULL},
	{"ladder with a radius", "true [] [] sw2 in5 sp5.000 pt0.000 r500.000 crfalse an0.0000 st 12.046 0.970 fan 5.000 10.000", 0x616bbed8c614681fULL},
	{"ladder with small switches", "true [] [] sw3 in7 sp4.000 pt0.000 r70.000 crfalse an0.0000 st 4.576 4.576 4.757 fan 4.000 8.000 12.000", 0xe7fc7a78abe06909ULL},
	{"ladder with long switches", "false [Track 1 of the fan reaches into the ladder, it has to start 76.81 m further on] [] sw2 in1 sp0.000 pt0.000 r0.000 crfalse an0.0000 st 38.288 fan", 0xf4967fb7b1522285ULL},
	{"ladder from the end of the track", "false [A switch of the connection runs off the end of its straight] [] sw0 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"ladder back", "false [Track 1 of the fan reaches into the ladder, it has to start 128.23 m further on] [] sw2 in1 sp0.000 pt0.000 r0.000 crfalse an0.0000 st 12.046 fan", 0x43dd397b6ddfaa34ULL},
	{"ladder back from the start", "false [A switch of the connection runs off the end of its straight] [] sw0 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"ladder switch flat", "false [The switch template has no diverging track] [] sw0 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"ladder switch no diverging", "true [] [] sw1 in0 sp5.000 pt0.000 r0.000 crfalse an0.0000 st fan 5.000", 0xa7f643c186c898c7ULL},
	{"ladder second flat", "false [Track 1 of the fan is 2.34 m too close to the previous one for these switches] [] sw1 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x84cd9107bbe09745ULL},
	{"ladder slip", "false [A connection is made of ordinary switches, not of slips, crossings or double switches] [] sw0 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"ladder on a grade", "true [] [] sw2 in5 sp5.000 pt0.000 r300.000 crfalse an0.0000 st 12.046 12.047 fan 5.000 10.000", 0x66238f3420d4f63aULL},
	{"ladder spacings", "false [Give the spacings of the tracks of the ladder] [] sw0 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"ladder spacings 0.5", "false [The spacings of the tracks of a ladder have to be at least 1 m] [] sw0 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"ladder spacings 1", "false [Track 1 of the fan is 2.67 m too close to the previous one for these switches] [] sw1 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x241f89d58d01b5a6ULL},
	{"ladder spacings 5", "true [] [] sw1 in3 sp5.000 pt0.000 r300.000 crfalse an0.0000 st 12.046 fan 5.000", 0xe7e1a119ea412869ULL},
	{"ladder spacings 5 0.5", "false [The spacings of the tracks of a ladder have to be at least 1 m] [] sw0 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x2ec7cb56da9f0eb8ULL},
	{"ladder spacings 5 5", "true [] [] sw2 in5 sp5.000 pt0.000 r300.000 crfalse an0.0000 st 12.046 12.047 fan 5.000 10.000", 0xde46f904021f9fb3ULL},
	{"ladder spacings 4.5 4.5 4.5", "true [] [] sw3 in7 sp4.500 pt0.000 r300.000 crfalse an0.0000 st 7.518 7.519 7.519 fan 4.500 9.000 13.500", 0x02d3375d8edfb5bcULL},
	{"ladder spacings 3 3", "false [Track 1 of the fan is 0.67 m too close to the previous one for these switches] [] sw1 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x241f89d58d01b5a6ULL},
	{"ladder spacings 5 1 5", "false [Track 2 of the fan is 2.67 m too close to the previous one for these switches] [] sw2 in2 sp0.000 pt0.000 r0.000 crfalse an0.0000 st 12.046 fan", 0x789ac40129a01751ULL},
	{"ladder spacings a stub", "true [] [] sw2 in5 sp5.000 pt0.000 r300.000 crfalse an0.0000 st 12.046 12.047 fan 5.000 10.000", 0xe2bf873106bea3acULL},
	{"ladder spacings a long stub", "true [] [] sw2 in5 sp5.000 pt0.000 r300.000 crfalse an0.0000 st 12.046 12.047 fan 5.000 10.000", 0x8d5746cd4c616e49ULL},
	{"ladder spacings on the other side", "true [] [] sw2 in5 sp5.000 pt0.000 r300.000 crfalse an0.0000 st 12.046 12.047 fan 5.000 10.000", 0x783299b09c3a218aULL},
	{"ladder spacings back", "true [] [] sw2 in5 sp5.000 pt0.000 r300.000 crfalse an0.0000 st 12.046 12.047 fan 5.000 10.000", 0x3fced6e7d05f6313ULL},
	{"ladder spacings with a radius", "false [Track 2 of the fan is 1.12 m too close to the previous one for these switches] [] sw2 in2 sp0.000 pt0.000 r0.000 crfalse an0.0000 st 12.046 fan", 0x789ac40129a01751ULL},
	{"ladder spacings of other switches", "true [] [] sw2 in6 sp5.000 pt0.000 r190.000 crfalse an0.0000 st 18.963 19.230 fan 5.000 10.000", 0x4d7688911cb80dc3ULL},
	{"ladder spacings of steep switches", "true [] [] sw3 in7 sp4.000 pt0.000 r70.000 crfalse an0.0000 st 4.576 4.576 4.757 fan 4.000 8.000 12.000", 0xb24462d44c216c7bULL},
	{"ladder spacings of flat switches", "false [Track 1 of the fan is 2.34 m too close to the previous one for these switches] [] sw1 in0 sp0.000 pt0.000 r0.000 crfalse an0.0000 st fan", 0x241f89d58d01b5a6ULL},
};

} // namespace

TEST_CASE("connection plan: every connection over the tracks planned as it was")
{
	auto const list{cases()};
	REQUIRE(list.size() == golden.size());
	std::size_t valid{0};
	for (std::size_t i = 0; i < list.size(); ++i)
	{
		auto const &[name, request] = list[i];
		CAPTURE(name);
		CHECK(name == golden[i].name);
		auto const result{connection::plan(request)};
		auto const words{head(result)};
		CHECK(words == golden[i].head);
		CHECK(detail(result) == golden[i].detail);
		valid += result.valid ? 1 : 0;
	}
	// the cases take both ways out of every kind of connection
	CHECK(valid > 60);
	CHECK(valid < list.size() - 60);
}

TEST_CASE("connection plan: a crossover which doesn't fit where it's asked for is settled rather than refused")
{
	connection::request request;
	request.from = track(0.0, 0.0, 0.0, 1.0, 200.0);
	request.to = {track(-4.75, 0.0, 0.0, 1.0, 200.0)};
	request.side = 1;
	request.first = shape("Rz 60E1-300-1:9");
	request.second = request.first;
	auto const straightoff = [](connection::request const &Request) {
		for (auto const &entry : connection::plan(Request).switches)
			for (auto const end : {segment_data::point::start, segment_data::point::end})
				if (auto const z{entry.paths.front().points[end].z}; z < -0.01 || z > Request.from.length + 0.01)
					return false;
		return true;
	};
	SUBCASE("past the end of the straight it goes back onto it")
	{
		request.along = 170.0;
		auto result{connection::plan(request)};
		REQUIRE_FALSE(result.valid);
		CHECK(connection::settle(request, result, {}));
		CHECK(result.valid);
		CHECK(request.along < 170.0);
		CHECK(straightoff(request));
		CHECK_FALSE(result.warning.empty());
	}
	SUBCASE("on a straight too short for its switches it's laid of shorter ones")
	{
		request.from.length = 72.0;
		request.to.front().length = 72.0;
		request.first = shape("Rz 60E1-500-1:12");
		request.second = request.first;
		auto result{connection::plan(request)};
		REQUIRE_FALSE(result.valid);
		CHECK(connection::settle(request, result, {shape("Rz 60E1-300-1:9"), shape("Rz 60E1-190-1:9")}));
		CHECK(request.first.radius < 400.0);
		CHECK(straightoff(request));
	}
	SUBCASE("one which fits stays as it was")
	{
		request.along = 50.0;
		auto result{connection::plan(request)};
		REQUIRE(result.valid);
		CHECK(connection::settle(request, result, {}));
		CHECK(request.along == 50.0);
	}
	SUBCASE("with no other track there's nothing to settle")
	{
		request.to.clear();
		auto result{connection::plan(request)};
		CHECK_FALSE(connection::settle(request, result, {}));
	}
}
