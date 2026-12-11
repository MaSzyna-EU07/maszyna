#include "stdafx.h"
#include "doctest.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "editor/editorProfile.hpp"

// what the grade lines of the editor (editor/editorProfile.cpp) make of their data: the joints complete() places, the faults
// check() tells, the line recognize() reads off the samples of a track, the humps humps() finds in the ground and the line
// fit_ground() lays onto the ground. All of it is compared as text, so that the functions can be restructured without changing
// what they compute.
// The numbers are compared to a micrometre: the compilers may differ in the last bits of the sums. None of the data is made
// with a function of the maths library other than the square root, which rounds the same everywhere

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

std::string dump(profile::line const &Line) {
	auto text{std::format("  join={}{} points={}\n", (Line.join_start ? "s" : "-"), (Line.join_end ? "e" : "-"), Line.points.size())};
	for (auto const &point : Line.points) {
		text += std::format("  {} {} R{}{}{}\n", number(point.chainage), number(point.elevation), number(point.radius), (point.automatic ? "" : " set"), (point.joint ? " joint" : ""));
	}
	return text;
}

std::string dump(std::vector<profile::issue> const &Issues) {
	std::string text;
	for (auto const &issue : Issues) {
		text += std::format("  {} {} {} {}\n", (issue.error ? "error" : "warning"), issue.point, number(issue.chainage), issue.text);
	}
	return text.empty() ? "  none\n" : text;
}

std::string dump(std::vector<profile::hump> const &Humps) {
	std::string text;
	for (auto const &hump : Humps) {
		text += std::format("  {} {} {} height={}\n", number(hump.from), number(hump.crest), number(hump.to), number(hump.height));
	}
	return text.empty() ? "  none\n" : text;
}

profile::line lineOf(std::vector<profile::pvi> Points) {
	profile::line line;
	line.points = std::move(Points);
	return line;
}

profile::context::zone zone(double const From, double const To, std::string Name = {}) {
	profile::context::zone result;
	result.from = From;
	result.to = To;
	result.name = std::move(Name);
	return result;
}

// ---- check ----

struct CheckCase {
	std::string name;
	profile::line line;
	profile::context context;
};

std::string checked(std::vector<CheckCase> const &Cases) {
	std::string text;
	for (auto const &item : Cases) {
		text += "== " + item.name + "\n" + dump(profile::check(item.line, item.context));
	}
	return text;
}

std::vector<CheckCase> checkCases() {
	std::vector<CheckCase> cases;
	cases.emplace_back("one point only", lineOf({{0.0, 100.0}}), profile::context{});
	cases.emplace_back("two points and nothing to tell", lineOf({{0.0, 100.0}, {400.0, 101.0}}), profile::context{});
	// a grade of 10 per mille, two points 0.3 m apart, a change of 9 per mille bare, one of 4 on a radius of 1000 m, none at the last
	cases.emplace_back("points too close, a grade over the limit, a change without its curve, a radius below the required",
	                   lineOf({{0.0, 100.0}, {200.0, 102.0}, {200.3, 102.003}, {500.0, 102.3027}, {800.0, 103.8027, 1000.0, false}, {1000.0, 104.8027}, {1200.0, 105.8027}}), profile::context{});
	{
		// breaks of the grade: inside a switch, on the bound of one, one too small to count inside one; the grade over the switches
		// against the limit of the switches
		CheckCase item{"the grade breaks inside a switch and is too steep over the switches", lineOf({{0.0, 100.0}, {200.0, 100.0}, {400.0, 100.1}, {650.0, 100.35}, {900.0, 100.62}}), {}};
		item.context.switches = {zone(150.0, 250.0, "z1"), zone(400.0, 450.0, "z2"), zone(600.0, 700.0, "z3")};
		item.line.norms.grade_switch_max = 0.9;
		cases.push_back(item);
		item.name = "the same without a limit of the switches";
		item.line.norms.grade_switch_max = 0.0;
		cases.push_back(item);
	}
	// the tangents: 40 m at the point 30 m from the start, 60 m each at the two points 80 m apart
	cases.emplace_back("a vertical curve past the end of the route, two overlapping",
	                   lineOf({{0.0, 100.0}, {30.0, 100.3, 8000.0, false}, {300.0, 100.3, 20000.0, false}, {380.0, 100.78, 20000.0, false}, {700.0, 100.78}}), profile::context{});
	{
		// grades of 5 per mille up and down; the curves: a convex one of 1500 m on two switches, a concave one on a switch, a convex
		// one of 2000 m on a switch, a concave one off the switches, a convex one of 1500 m on a switch of a hump
		CheckCase item{"vertical curves on switches",
		               lineOf({{0.0, 100.0}, {120.0, 100.6, 1500.0, false}, {500.0, 98.7, 1500.0, false}, {800.0, 100.2, 2000.0, false}, {1100.0, 98.7, 1500.0, false}, {1400.0, 100.2, 1500.0, false}, {1700.0, 98.7}}),
		               {}};
		item.line.norms.radius_min = 1000.0;
		item.line.norms.radius_factor = 0.1;
		item.line.norms.grade_switch_max = 4.0;
		item.context.switches = {zone(100.0, 140.0, "a"), zone(125.0, 160.0, "b"), zone(480.0, 520.0, "c"), zone(780.0, 820.0, "d"), zone(1380.0, 1420.0, "e")};
		item.context.humps = {zone(900.0, 950.0), zone(1350.0, 1450.0)};
		cases.push_back(item);
	}
	{
		// the tangents are 20 m at the points 200 and 290, none at 600
		CheckCase item{"constant grades shorter than the least element", lineOf({{0.0, 100.0}, {200.0, 101.0, 8000.0, false}, {290.0, 101.0, 8000.0, false}, {600.0, 102.55}, {900.0, 104.05}}), {}};
		item.line.norms.element_min = 100.0;
		cases.push_back(item);
		item.name = "the same, the least element longer than any";
		item.line.norms.element_min = 400.0;
		cases.push_back(item);
	}
	{
		CheckCase item{"fixed points: one kept, one missed, one more missed and not told", lineOf({{0.0, 100.0}, {400.0, 102.0}}), {}};
		item.context.fixed = {{100.0, 100.502}, {200.0, 101.2}, {300.0, 105.0}};
		cases.push_back(item);
	}
	{
		CheckCase item{"the start off the adjoining track in height and grade, the end on it", lineOf({{0.0, 100.0}, {400.0, 102.0}}), {}};
		item.context.start_joined = true;
		item.context.start_elevation = 100.2;
		item.context.start_grade = 0.01;
		item.context.end_joined = true;
		item.context.end_elevation = 102.0;
		item.context.end_grade = 0.005;
		cases.push_back(item);
		item.name = "the end off the adjoining track in height and grade, the start not joined";
		item.context.start_joined = false;
		item.context.end_elevation = 101.9;
		item.context.end_grade = -0.001;
		cases.push_back(item);
	}
	{
		// warnings found before errors come out after them
		CheckCase item{"errors before warnings", lineOf({{0.0, 100.0}, {200.0, 102.0}, {400.0, 102.1}, {400.2, 102.1}, {700.0, 102.1}}), {}};
		item.context.switches = {zone(150.0, 250.0, "z1")};
		item.context.fixed = {{600.0, 103.0}};
		item.context.end_joined = true;
		item.context.end_elevation = 102.5;
		cases.push_back(item);
	}
	return cases;
}

// ---- complete ----

struct CompleteCase {
	std::string name;
	profile::line line;
	profile::context context;
};

std::string completed(std::vector<CompleteCase> const &Cases) {
	std::string text;
	for (auto const &item : Cases) {
		auto line{item.line};
		profile::complete(line, item.context);
		text += "== " + item.name + "\n" + dump(line);
	}
	return text;
}

profile::context joinedContext(double const StartElevation, double const StartGrade, double const EndElevation, double const EndGrade) {
	profile::context context;
	context.start_joined = true;
	context.start_elevation = StartElevation;
	context.start_grade = StartGrade;
	context.end_joined = true;
	context.end_elevation = EndElevation;
	context.end_grade = EndGrade;
	return context;
}

std::vector<CompleteCase> completeCases() {
	std::vector<CompleteCase> cases;
	// the joint left by an earlier completion goes, the radii are set anew but for the point with its own
	cases.emplace_back("nothing joined", lineOf({{0.0, 100.0}, {50.0, 100.2, 300.0, false, true}, {500.0, 102.0}, {700.0, 102.0, 2500.0, false}, {1000.0, 104.0, 123.0}, {1300.0, 104.3}, {1600.0, 104.6}}), profile::context{});
	cases.emplace_back("one point left without the joint", lineOf({{0.0, 100.0}, {10.0, 100.0, 0.0, false, true}}), joinedContext(101.0, 0.0, 102.0, 0.0));
	cases.emplace_back("both ends joined, each with room for the curve of its joint", lineOf({{0.0, 100.0}, {500.0, 101.0}, {1000.0, 101.0}}), joinedContext(100.5, 0.004, 101.3, -0.003));
	cases.emplace_back("both ends joined, too little room for the curves", lineOf({{0.0, 100.0}, {20.0, 100.3}, {980.0, 101.0}, {1000.0, 101.0}}), joinedContext(100.0, 0.0, 101.2, 0.0));
	cases.emplace_back("both ends joined, the grades agreeing", lineOf({{0.0, 100.0}, {500.0, 101.0}, {1000.0, 101.0}}), joinedContext(100.0, 0.002, 101.0, 0.0005));
	cases.emplace_back("both ends joined, the next points within a metre", lineOf({{0.0, 100.0}, {0.8, 100.3}, {999.5, 101.0}, {1000.0, 101.0}}), joinedContext(100.0, 0.0, 101.2, 0.0));
	{
		// two switches one after another at the start, a third farther on; one at the end, another short of it
		CompleteCase item{"the ends on switches: the grade breaks past them, bare at the start, on a curve at the end", lineOf({{0.0, 100.0}, {500.0, 101.0}, {1000.0, 101.0}}), joinedContext(100.0, 0.0022, 101.4, 0.006)};
		item.context.switches = {zone(0.0, 30.0, "a"), zone(30.3, 60.0, "b"), zone(200.0, 230.0, "c"), zone(900.0, 930.0, "d"), zone(970.0, 1000.0, "e")};
		cases.push_back(item);
		item.name = "the ends on switches reaching all the way to the next points";
		item.context.switches = {zone(-5.0, 250.0, "a"), zone(250.2, 499.8, "b"), zone(500.5, 1010.0, "c")};
		cases.push_back(item);
	}
	{
		CompleteCase item{"the ends joined, the line told not to join them", lineOf({{0.0, 100.0}, {500.0, 101.0}, {1000.0, 101.0}}), joinedContext(100.5, 0.004, 101.3, -0.003)};
		item.line.join_start = false;
		item.line.join_end = false;
		cases.push_back(item);
		item.name = "the line told to join ends which are not joined";
		item.line.join_start = true;
		item.line.join_end = true;
		item.context.start_joined = false;
		item.context.end_joined = false;
		cases.push_back(item);
	}
	return cases;
}

// ---- recognize ----

struct Samples {
	std::vector<double> chainages;
	std::vector<double> elevations;
	std::vector<double> grades;
};

// the track of a grade line sampled from its start to its end
Samples sampled(profile::line const &Line, double const Spacing) {
	Samples result;
	auto const from{Line.points.front().chainage};
	auto const to{Line.points.back().chainage};
	auto const count{static_cast<int>(std::lround((to - from) / Spacing))};
	for (int i = 0; i <= count; ++i) {
		auto const chainage{i == count ? to : from + Spacing * i};
		result.chainages.push_back(chainage);
		result.elevations.push_back(profile::elevation(Line, chainage));
		result.grades.push_back(profile::grade(Line, chainage));
	}
	return result;
}

struct RecognizeCase {
	std::string name;
	Samples samples;
	profile::recognition options;
};

std::string recognized(std::vector<RecognizeCase> const &Cases) {
	std::string text;
	for (auto const &item : Cases) {
		text += "== " + item.name + "\n" + dump(profile::recognize(item.samples.chainages, item.samples.elevations, item.samples.grades, item.options));
	}
	return text;
}

// a track of one grade of 2 per mille, sampled every 5 m over 600 m
Samples oneGrade() {
	return sampled(lineOf({{0.0, 100.0}, {600.0, 101.2}}), 5.0);
}

std::vector<RecognizeCase> recognizeCases() {
	std::vector<RecognizeCase> cases;
	cases.emplace_back("one sample", Samples{{0.0}, {100.0}, {0.0}}, profile::recognition{});
	cases.emplace_back("more chainages than heights and grades", Samples{{0.0, 5.0, 10.0}, {100.0}, {0.0, 0.0}}, profile::recognition{});
	cases.emplace_back("one grade", oneGrade(), profile::recognition{});
	cases.emplace_back("two grades and the curve of 4000 m between them", sampled(lineOf({{0.0, 100.0}, {300.0, 101.5, 4000.0}, {600.0, 100.9}}), 5.0), profile::recognition{});
	cases.emplace_back("three grades and two curves, the radii of the sagittas", sampled(lineOf({{0.0, 100.0}, {300.0, 101.5, 6000.0}, {700.0, 100.7, 10000.0}, {1200.0, 103.2}}), 2.5), profile::recognition{});
	cases.emplace_back("two grades meeting bare", sampled(lineOf({{0.0, 100.0}, {300.0, 101.5}, {600.0, 100.9}}), 5.0), profile::recognition{});
	{
		RecognizeCase item{"two grades meeting bare, the gap between them too short for a curve", sampled(lineOf({{0.0, 100.0}, {300.0, 101.5}, {600.0, 100.9}}), 5.0), {}};
		item.options.sharp_gap = 6.0;
		cases.push_back(item);
	}
	{
		// the grade told wrong at one sample parts the track in two, which the heights make one again
		RecognizeCase item{"one grade parted by a sample and put together again", oneGrade(), {}};
		item.samples.grades[60] = 0.02;
		cases.push_back(item);
		// the second half of the track lifted by 0.1 m with the grade it had
		item.name = "a stretch lifted with its grade: a break where each part ends";
		for (std::size_t i = 60; i < item.samples.chainages.size(); ++i) {
			item.samples.elevations[i] += 0.1;
		}
		cases.push_back(item);
	}
	{
		// the second grade starts 0.5 m higher than the first one ends
		RecognizeCase item{"two grades which don't meet between them", sampled(lineOf({{0.0, 100.0}, {300.0, 100.6}}), 5.0), {}};
		auto const second{sampled(lineOf({{305.0, 101.1}, {600.0, 102.575}}), 5.0)};
		item.samples.chainages.insert(item.samples.chainages.end(), second.chainages.begin(), second.chainages.end());
		item.samples.elevations.insert(item.samples.elevations.end(), second.elevations.begin(), second.elevations.end());
		item.samples.grades.insert(item.samples.grades.end(), second.grades.begin(), second.grades.end());
		cases.push_back(item);
	}
	{
		// between 200 and 260 the grade swings too much from sample to sample for any part to be told
		RecognizeCase item{"a stretch with no grade to tell between two grades", sampled(lineOf({{0.0, 100.0}, {230.0, 100.46}, {600.0, 102.31}}), 5.0), {}};
		for (std::size_t i = 40; i <= 52; ++i) {
			item.samples.grades[i] = i % 2 == 0 ? 0.012 : -0.008;
		}
		cases.push_back(item);
	}
	{
		// with no least length a part is as short as one sample: the last one, of another grade, makes a bend at the very end
		RecognizeCase item{"a bend at the end of the track", sampled(lineOf({{0.0, 100.0}, {100.0, 100.2}}), 10.0), {}};
		item.samples.grades.back() = 0.02;
		item.options.minimum_length = 0.0;
		cases.push_back(item);
	}
	// the curve of 64000 m, its tangents 16 m long, has no room for itself 31 m from the start
	cases.emplace_back("a change of grade too small to tell its curve by", sampled(lineOf({{0.0, 100.0}, {31.0, 100.0, 64000.0}, {400.0, 100.1845}}), 1.0), profile::recognition{});
	{
		// the curve of 1000 m, its tangents 5 m long, 8 m from the start
		RecognizeCase item{"a curve with less room than its radius needs", sampled(lineOf({{0.0, 100.0}, {8.0, 100.0, 1000.0}, {200.0, 101.92}}), 1.0), {}};
		item.options.minimum_length = 2.0;
		cases.push_back(item);
	}
	{
		// two dents of a few millimetres, each within the tolerance of the grade: the second one with a level bottom 0.3 m long
		auto const track{lineOf({{0.0, 100.0}, {200.0, 100.0}, {230.0, 99.9955}, {260.0, 100.0}, {400.0, 100.0}, {430.0, 99.9955}, {430.3, 99.9955}, {460.0, 100.0}, {600.0, 100.0}})};
		RecognizeCase item{"the bends of the track where the line read departs from it", sampled(track, 5.0), {}};
		item.samples.chainages.insert(item.samples.chainages.begin() + 87, 430.3);
		item.samples.elevations.insert(item.samples.elevations.begin() + 87, 99.9955);
		item.samples.grades.insert(item.samples.grades.begin() + 87, 0.0);
		item.options.detail = 0.002;
		cases.push_back(item);
		item.name = "the same, every bend of the track kept";
		item.options.detail = 0.00001;
		cases.push_back(item);
		item.name = "the same, the line read near enough";
		item.options.detail = 0.05;
		cases.push_back(item);
	}
	{
		// the track dips over its last metres, the last samples 0.3 m apart
		RecognizeCase item{"the track bending by its end", sampled(lineOf({{0.0, 100.0}, {300.0, 100.0}}), 5.0), {}};
		item.samples.chainages.insert(item.samples.chainages.end() - 1, 299.7);
		item.samples.elevations.insert(item.samples.elevations.end() - 1, 99.99);
		item.samples.grades.insert(item.samples.grades.end() - 1, 0.0);
		item.samples.elevations[59] = 99.995;
		item.samples.elevations.back() = 99.99;
		item.options.detail = 0.002;
		cases.push_back(item);
	}
	return cases;
}

// ---- humps ----

struct HumpCase {
	std::string name;
	std::vector<double> chainages;
	std::vector<double> ground;
	profile::context context;
	double tolerance{0.15};
	std::vector<double> tolerances;
};

std::string humpsFound(std::vector<HumpCase> const &Cases) {
	std::string text;
	for (auto const &item : Cases) {
		text += "== " + item.name + "\n" + dump(profile::humps(item.chainages, item.ground, item.context, item.tolerance, item.tolerances));
	}
	return text;
}

// level ground with a hump: up at the grade of Rise (per mille) over the 100 m before Crest, down at Fall over the 100 m past it
struct HumpShape {
	double crest{600.0};
	double rise{15.0};
	double fall{30.0};
};

double heightOf(std::vector<HumpShape> const &Shapes, double const Chainage) {
	auto height{100.0};
	for (auto const &shape : Shapes) {
		auto const top{shape.rise * 0.1};
		if (Chainage > shape.crest - 100.0 && Chainage <= shape.crest) {
			height += top * (Chainage - (shape.crest - 100.0)) / 100.0;
		}
		else if (Chainage > shape.crest) {
			height += top - shape.fall * 0.1 * std::min(1.0, (Chainage - shape.crest) / 100.0);
		}
	}
	return height;
}

HumpCase humpCase(std::string Name, std::vector<HumpShape> const &Shapes, std::vector<profile::context::zone> Switches, double const Length = 1200.0) {
	HumpCase item;
	item.name = std::move(Name);
	for (int i = 0; i * 2.0 <= Length; ++i) {
		item.chainages.push_back(i * 2.0);
		item.ground.push_back(heightOf(Shapes, i * 2.0));
	}
	item.context.switches = std::move(Switches);
	return item;
}

std::vector<profile::context::zone> fanPast(double const Crest) {
	return {zone(Crest + 30.0, Crest + 60.0, "f1"), zone(Crest + 70.0, Crest + 100.0, "f2")};
}

std::vector<HumpCase> humpCases() {
	std::vector<HumpCase> cases;
	{
		HumpCase item;
		item.name = "one sample";
		item.chainages = {0.0};
		item.ground = {100.0};
		cases.push_back(item);
	}
	cases.push_back(humpCase("level ground", {}, fanPast(600.0)));
	cases.push_back(humpCase("a hump with the fan of its switches past it", {HumpShape{}}, fanPast(600.0)));
	cases.push_back(humpCase("a hump with the fan before it", {HumpShape{600.0, 30.0, 15.0}}, {zone(500.0, 530.0, "f1"), zone(540.0, 570.0, "f2")}));
	{
		// some of the ground missing, some of it rail tops told more closely than the tolerance, which don't count
		auto item{humpCase("the same hump, the ground with gaps and with rail tops beside", {HumpShape{}}, fanPast(600.0))};
		item.tolerances.assign(item.chainages.size() - 100, 0.0);
		for (std::size_t i = 0; i < item.chainages.size(); ++i) {
			if (i % 7 == 3) {
				item.ground[i] = std::numeric_limits<double>::quiet_NaN();
			}
			if (i % 5 == 1 && i < item.tolerances.size()) {
				item.tolerances[i] = 0.01;
				item.ground[i] += 3.0;
			}
			else if (i % 11 == 2 && i < item.tolerances.size()) {
				item.tolerances[i] = 0.5;
			}
		}
		cases.push_back(item);
	}
	cases.push_back(humpCase("a switch on the crest", {HumpShape{}}, {zone(590.0, 620.0, "x"), zone(630.0, 660.0, "f1"), zone(670.0, 700.0, "f2")}));
	cases.push_back(humpCase("no fan: one switch past the crest, a short one, one too near, one too far", {HumpShape{}}, {zone(630.0, 660.0, "f1"), zone(670.0, 680.0, "short"), zone(610.0, 628.0, "near"), zone(760.0, 790.0, "far")}));
	cases.push_back(humpCase("too low a hump", {HumpShape{600.0, 6.0, 9.0}}, fanPast(600.0)));
	cases.push_back(humpCase("too high a hump", {HumpShape{600.0, 30.0, 70.0}}, fanPast(600.0)));
	cases.push_back(humpCase("one side falling too gently", {HumpShape{600.0, 4.0, 40.0}}, fanPast(600.0)));
	cases.push_back(humpCase("neither side steep enough", {HumpShape{600.0, 22.0, 22.0}}, fanPast(600.0)));
	cases.push_back(humpCase("the two sides together not sharp enough", {HumpShape{600.0, 12.0, 26.0}}, fanPast(600.0)));
	{
		// the bank of a bridge 40 m past the crest: 1 m down within 4 m
		auto item{humpCase("a wall by the crest", {HumpShape{}}, fanPast(600.0))};
		for (std::size_t i = 320; i < item.ground.size(); ++i) {
			item.ground[i] -= 1.0;
		}
		cases.push_back(item);
	}
	{
		// no ground 10 m past the crest
		auto item{humpCase("no ground where the grade past the crest is told", {HumpShape{}}, fanPast(600.0))};
		for (std::size_t i = 304; i <= 306; ++i) {
			item.ground[i] = std::numeric_limits<double>::quiet_NaN();
		}
		cases.push_back(item);
	}
	{
		// too little of the ground known before the crest
		auto item{humpCase("the ground known only by the crest", {HumpShape{}}, fanPast(600.0))};
		for (std::size_t i = 0; i < 280; ++i) {
			item.ground[i] = std::numeric_limits<double>::quiet_NaN();
		}
		cases.push_back(item);
	}
	{
		auto fan{fanPast(600.0)};
		auto const second{fanPast(1000.0)};
		fan.insert(fan.end(), second.begin(), second.end());
		cases.push_back(humpCase("two humps", {HumpShape{}, HumpShape{1000.0, 20.0, 35.0}}, fan, 1600.0));
		// the second crest lies on the fall of the first hump, short of its foot
		fan = fanPast(600.0);
		auto const within{fanPast(690.0)};
		fan.insert(fan.end(), within.begin(), within.end());
		cases.push_back(humpCase("a second crest within the first hump", {HumpShape{600.0, 15.0, 30.0}, HumpShape{690.0, 28.0, 12.0}}, fan, 1600.0));
	}
	cases.push_back(humpCase("a hump by the start of the ground", {HumpShape{40.0, 15.0, 30.0}}, fanPast(40.0), 600.0));
	cases.push_back(humpCase("a hump by the end of the ground", {HumpShape{560.0, 30.0, 15.0}}, {zone(460.0, 490.0, "f1"), zone(500.0, 530.0, "f2")}, 600.0));
	return cases;
}

// ---- fit_ground ----

struct FitCase {
	std::string name;
	std::vector<double> chainages;
	std::vector<double> ground;
	profile::context context;
	profile::line settings;
	profile::ground_fit options;
	std::vector<double> tolerances;
	std::vector<double> reaches;
};

std::string fitted(std::vector<FitCase> const &Cases) {
	std::string text;
	for (auto const &item : Cases) {
		text += "== " + item.name + "\n" + dump(profile::fit_ground(item.chainages, item.ground, item.context, item.settings, item.options, item.tolerances, item.reaches));
	}
	return text;
}

using Knots = std::vector<std::pair<double, double>>;

// the ground straight between the knots given (chainage, height), sampled every Spacing; Noise: the most a sample is off it, up
// or down as a sequence of numbers has it, the same everywhere
FitCase groundCase(std::string Name, Knots const &Ground, double const Spacing = 2.0, double const Noise = 0.0) {
	FitCase item;
	item.name = std::move(Name);
	item.options.tolerance = 0.15;
	std::uint32_t state{12345};
	std::size_t knot{0};
	for (int i = 0; Ground.front().first + Spacing * i <= Ground.back().first; ++i) {
		auto const chainage{Ground.front().first + Spacing * i};
		while (knot + 2 < Ground.size() && chainage > Ground[knot + 1].first) {
			++knot;
		}
		auto const &[from, low]{Ground[knot]};
		auto const &[to, high]{Ground[knot + 1]};
		state = state * 1664525u + 1013904223u;
		item.chainages.push_back(chainage);
		item.ground.push_back(low + (high - low) * (chainage - from) / (to - from) + (static_cast<double>(state >> 8) / 16777216.0 - 0.5) * 2.0 * Noise);
	}
	item.context.length = item.chainages.back() - item.chainages.front();
	return item;
}

void joinEnds(FitCase &Item, double const StartElevation, double const StartGrade, double const EndElevation, double const EndGrade) {
	auto const switches{Item.context.switches};
	auto const length{Item.context.length};
	Item.context = joinedContext(StartElevation, StartGrade, EndElevation, EndGrade);
	Item.context.switches = switches;
	Item.context.length = length;
}

void followGround(FitCase &Item) {
	Item.options.follow_length = 60.0;
	Item.options.follow_height = 4.0;
	Item.options.follow_steepest = 100.0;
	Item.options.follow_tolerance = 0.05;
}

profile::ground_fit::bound bound(double const Chainage, double const Low, double const High, bool const Yielding = false) {
	profile::ground_fit::bound result;
	result.chainage = Chainage;
	result.low = Low;
	result.high = High;
	result.yielding = Yielding;
	return result;
}

// a sag between a grade of 5 per mille down and one of 4 up
Knots sag() {
	return {{0.0, 103.0}, {300.0, 101.5}, {600.0, 102.7}};
}

// several grades one after another over 1.5 km
Knots rolling() {
	return {{0.0, 100.0}, {250.0, 101.0}, {600.0, 100.2}, {900.0, 100.2}, {1300.0, 102.5}, {1500.0, 102.0}};
}

std::vector<FitCase> fitCases() {
	std::vector<FitCase> cases;
	{
		FitCase item;
		item.name = "one sample";
		item.chainages = {0.0};
		item.ground = {100.0};
		cases.push_back(item);
		item.name = "no ground known";
		item.chainages = {0.0, 50.0, 100.0};
		item.ground.assign(3, std::numeric_limits<double>::quiet_NaN());
		cases.push_back(item);
		item.name = "ground shorter than a metre";
		item.chainages = {0.0, 0.4, 0.8};
		item.ground = {100.0, 100.0, 100.0};
		cases.push_back(item);
	}
	cases.push_back(groundCase("a sag between two grades", sag()));
	cases.push_back(groundCase("a crest sharper than the norms let the line bend, between grades steeper than their limit", {{0.0, 100.0}, {200.0, 104.0}, {400.0, 100.0}}));
	cases.push_back(groundCase("several grades of rough ground", rolling(), 2.0, 0.1));
	{
		auto item{groundCase("the same with the limits of a slow line, the grade bound lower", rolling(), 2.0, 0.1)};
		item.settings.speed = 40.0;
		item.settings.norms.radius_min = 1000.0;
		item.settings.norms.curve_threshold = 1.0;
		item.options.grade_max = 2.5;
		cases.push_back(item);
	}
	{
		auto item{groundCase("the ends joined to tracks the ground goes on with", sag())};
		joinEnds(item, 103.02, -0.005, 102.68, 0.004);
		cases.push_back(item);
		item.name = "the ends joined to tracks of other grades";
		joinEnds(item, 103.3, 0.004, 102.4, -0.006);
		cases.push_back(item);
		item.name = "the same, the line told to keep the heights only";
		item.options.hold_grades = false;
		cases.push_back(item);
		item.name = "the same, the line told not to join its start";
		item.settings.join_start = false;
		cases.push_back(item);
	}
	{
		// 80 m of level ground between a track coming down at 12 per mille and one going on down at 12 per mille
		auto item{groundCase("a short piece between two lines whose grades it can't take over", {{0.0, 100.0}, {80.0, 100.0}}, 1.0)};
		joinEnds(item, 100.0, -0.012, 100.0, -0.012);
		cases.push_back(item);
		item.name = "a short piece between two lines of opposite grades";
		joinEnds(item, 100.0, 0.02, 100.0, -0.02);
		cases.push_back(item);
	}
	{
		// heights the line has to keep over level ground: above it, below it and yielding, two which contradict each other, one
		// with its bounds the wrong way round
		auto item{groundCase("heights the line keeps between", {{0.0, 100.0}, {700.0, 100.0}})};
		item.options.bounds = {bound(200.0, 100.5, 100.6), bound(400.0, 99.0, 99.2, true), bound(500.0, 100.3, 100.4), bound(500.5, 99.7, 99.8), bound(300.0, 100.2, 100.1), bound(-20.0, 100.0, 100.1), bound(900.0, 100.0, 100.1)};
		cases.push_back(item);
	}
	{
		// a hollow 1.5 m deep and 120 m long with gentle banks, a cutting under a viaduct 8 m deep with steep ones
		auto item{groundCase("a hollow the line follows and a viaduct it goes over",
		                     {{0.0, 100.0}, {200.0, 100.0}, {230.0, 98.5}, {290.0, 98.5}, {320.0, 100.0}, {500.0, 100.0}, {510.0, 92.0}, {590.0, 92.0}, {600.0, 100.0}, {800.0, 100.0}})};
		followGround(item);
		cases.push_back(item);
		item.name = "the same, the line told to go past whatever it parts from";
		item.options.follow_length = 0.0;
		cases.push_back(item);
	}
	{
		// the line comes off an embankment onto a field 3 m lower by either end, the banks steep; some of the field unknown, some
		// of it rail tops
		auto item{groundCase("loose ends over a field", {{0.0, 97.0}, {100.0, 97.0}, {106.0, 100.0}, {700.0, 100.0}, {706.0, 97.0}, {800.0, 97.0}})};
		item.tolerances.assign(item.chainages.size(), 0.0);
		for (std::size_t i = 0; i < item.chainages.size(); ++i) {
			if (i % 13 == 5) {
				item.ground[i] = std::numeric_limits<double>::quiet_NaN();
			}
			else if (i % 17 == 3) {
				item.tolerances[i] = 0.01;
			}
		}
		item.reaches.assign(item.chainages.size(), 0.3);
		followGround(item);
		cases.push_back(item);
		item.name = "the same, the ends joined to tracks";
		joinEnds(item, 100.0, 0.0, 100.0, 0.0);
		cases.push_back(item);
		item.name = "the same, the ground unknown by the ends";
		item.context = profile::context{};
		for (std::size_t i = 0; i < 6; ++i) {
			item.ground[i] = std::numeric_limits<double>::quiet_NaN();
			item.ground[item.ground.size() - 1 - i] = std::numeric_limits<double>::quiet_NaN();
		}
		cases.push_back(item);
	}
	{
		// rail tops told closely beside the model, the model missing over a stretch, some of the ground far off the line
		auto item{groundCase("samples with tolerances and reaches of their own", rolling(), 2.0, 0.08)};
		item.tolerances.assign(item.chainages.size() - 50, 0.0);
		item.reaches.assign(item.chainages.size() - 120, 0.0);
		for (std::size_t i = 0; i < item.chainages.size(); ++i) {
			if (i % 9 == 4 && i < item.tolerances.size()) {
				item.tolerances[i] = 0.004;
			}
			if (i % 6 == 1 && i < item.reaches.size()) {
				item.reaches[i] = 0.5;
			}
			if (i > 300 && i < 330) {
				item.ground[i] = std::numeric_limits<double>::quiet_NaN();
			}
			if (i > 450 && i < 470) {
				item.ground[i] += 4.0;
			}
		}
		cases.push_back(item);
	}
	{
		// the grade changes by 1.5 per mille on one switch and by 10 on another
		auto item{groundCase("changes of grade on switches", {{0.0, 100.0}, {300.0, 100.3}, {600.0, 101.05}, {900.0, 104.05}, {1200.0, 104.05}})};
		item.context.switches = {zone(250.0, 350.0, "a"), zone(585.0, 625.0, "b"), zone(880.0, 915.0, "c")};
		item.options.tolerance = 0.03;
		cases.push_back(item);
		item.name = "the same, the ends joined on switches";
		item.context.switches.push_back(zone(0.0, 35.0, "s"));
		item.context.switches.push_back(zone(1170.0, 1200.0, "e"));
		joinEnds(item, 100.0, 0.001, 104.05, 0.0);
		cases.push_back(item);
	}
	{
		// level ground, the line held 0.5 m over it at one place and on it 30 m before and after: a crest on a switch sharper than
		// the norms and than a switch may lie on
		auto item{groundCase("heights which bend the line over a switch sharper than it may lie on", {{0.0, 100.0}, {600.0, 100.0}})};
		item.options.bounds = {bound(270.0, 100.0, 100.05), bound(300.0, 100.5, 100.6), bound(330.0, 100.0, 100.05)};
		item.context.switches = {zone(285.0, 320.0, "a")};
		cases.push_back(item);
		item.name = "the same, the ends joined to tracks";
		joinEnds(item, 100.0, 0.0, 100.0, 0.0);
		cases.push_back(item);
		item.name = "the same, the line told not to join its end";
		item.settings.join_end = false;
		cases.push_back(item);
	}
	{
		// the track of the start comes up at 20 per mille onto level ground, a switch 5 m on
		auto item{groundCase("a short piece bent sharply off the grade of its start, over a switch", {{0.0, 100.0}, {80.0, 100.0}}, 1.0)};
		joinEnds(item, 100.0, 0.02, 100.0, -0.02);
		item.context.switches = {zone(5.0, 30.0, "a")};
		cases.push_back(item);
	}
	{
		// the hump of a yard, the line following it with curves as sharp as the ground bends
		auto const yard{humpCase("", {HumpShape{}}, fanPast(600.0))};
		FitCase item;
		item.name = "a hump with the radius of its own";
		item.chainages = yard.chainages;
		item.ground = yard.ground;
		item.context = yard.context;
		item.context.length = 1200.0;
		item.options.tolerance = 0.05;
		item.options.grade_max = 50.0;
		item.options.humps = profile::humps(item.chainages, item.ground, item.context, item.options.tolerance);
		item.options.hump_radius = 300.0;
		cases.push_back(item);
		item.name = "the same hump with the radius of the norms";
		item.options.hump_radius = 0.0;
		cases.push_back(item);
		item.name = "the same hump not told to be one";
		item.options.humps.clear();
		cases.push_back(item);
	}
	{
		// a hump with a crest rounded on 1500 m, 120 m long, grades of 40 per mille on from it for 40 m either way; a switch on it
		Knots ground{{0.0, 100.0}, {400.0, 100.0}};
		for (int i = -12; i <= 12; ++i) {
			auto const along{i * 5.0};
			ground.emplace_back(500.0 + along, 102.8 - along * along / 3000.0);
		}
		ground.emplace_back(600.0, 100.0);
		ground.emplace_back(1000.0, 100.0);
		auto item{groundCase("a rounded hump with a switch on it", ground, 1.0)};
		item.options.tolerance = 0.05;
		item.options.grade_max = 50.0;
		profile::hump hump;
		hump.from = 390.0;
		hump.crest = 500.0;
		hump.to = 610.0;
		hump.height = 2.8;
		item.options.humps = {hump};
		item.options.hump_radius = 300.0;
		item.context.switches = {zone(490.0, 520.0, "a")};
		cases.push_back(item);
		item.name = "the same hump without the switch";
		item.context.switches.clear();
		cases.push_back(item);
		item.name = "the same hump, the ground unknown before it";
		for (std::size_t i = 0; i < 300; ++i) {
			item.ground[i] = std::numeric_limits<double>::quiet_NaN();
		}
		cases.push_back(item);
	}
	return cases;
}

std::string const expectedFit{R"==(== one sample
  join=se points=0
== no ground known
  join=se points=0
== ground shorter than a metre
  join=se points=0
== a sag between two grades
  join=se points=3
  0 102.962863 R0
  300 101.539419 R4000
  600 102.662863 R0
== a crest sharper than the norms let the line bend, between grades steeper than their limit
  join=se points=2
  0 101.950289 R0
  400 101.950289 R0
== several grades of rough ground
  join=se points=6
  0 100.125331 R0
  251.315414 100.890636 R4000
  672.227467 100.166619 R0
  884.151256 100.208866 R4000
  1288.481203 102.357567 R4000
  1500 102.180117 R0
== the same with the limits of a slow line, the grade bound lower
  join=se points=5
  0 100.20606 R0
  259.781453 100.851856 R1000
  649.191126 100.223557 R1000
  805 100.214566 R1000
  1500 101.94846 R0
== the ends joined to tracks the ground goes on with
  join=se points=3
  0 103.02 R0
  301.066713 101.517544 R4000
  600 102.68 R0
== the ends joined to tracks of other grades
  join=se points=5
  0 103.3 R0
  22.462989 103.389851 R4000
  309.090794 101.676256 R4000
  579.144464 102.525133 R4000
  600 102.4 R0
== the same, the line told to keep the heights only
  join=-- points=3
  0 103.3 R0
  281.910723 101.61093 R4000
  600 102.4 R0
== the same, the line told not to join its start
  join=-- points=3
  0 102.9569 R0
  286.408743 101.616204 R4000
  600 102.4 R0
== a short piece between two lines whose grades it can't take over
  join=-- points=4
  0 100.000001 R0
  14.805558 99.835642 R1396.387572 set
  65.194442 100.164358 R1396.387572 set
  80 99.999999 R0
== a short piece between two lines of opposite grades
  join=-- points=4
  0 100 R0
  13.677898 100.248274 R1279.388467 set
  64.426983 100.282673 R1388.570555 set
  80 100 R0
== heights the line keeps between
  join=se points=6
  0 100 R0
  77.499685 100.076419 R3966.800329 set
  220.416836 100.577596 R4000
  419.999645 99.379856 R3999.330244 set
  529.333152 99.953904 R4000
  700 100.054056 R0
== a hollow the line follows and a viaduct it goes over
  join=se points=5
  0 100.144094 R0
  123.661557 99.93868 R4000
  259.720192 99.122381 R4000
  405.419242 99.996464 R4000
  800 100.011942 R0
== the same, the line told to go past whatever it parts from
  join=se points=2
  0 99.998889 R0
  800 100.000068 R0
== loose ends over a field
  join=se points=5
  0 96.99454 R0
  73.320078 96.988062 R4000
  401.584077 98.957243 R4000
  733.063006 96.968321 R4000
  800 96.98756 R0
== the same, the ends joined to tracks
  join=se points=2
  0 100 R0
  800 100 R0
== the same, the ground unknown by the ends
  join=se points=2
  0 99.999461 R0
  800 99.998817 R0
== samples with tolerances and reaches of their own
  join=se points=18
  0 99.90635 R0
  60 100.185439 R0
  100.068852 100.422239 R0
  164.906262 100.728818 R4000
  267.149723 100.954975 R4000
  350.539762 100.734351 R0
  430.668589 100.636489 R0
  532.063597 100.327366 R4000
  670.403039 100.201069 R0
  776.240222 100.13647 R4000
  819.924397 100.243475 R4000
  893.186672 100.152519 R4000
  959.101409 100.539949 R0
  1069.569975 101.201847 R0
  1105 101.377693 R0
  1222.534573 102.082633 R0
  1294.60822 102.402743 R4000
  1500 102.166336 R0
== changes of grade on switches
  join=se points=5
  0 99.999728 R0
  300.029893 100.301598 R4000 set
  491.190556 100.775071 R4000
  1037.052277 104.049309 R4000
  1200 104.052071 R0
== the same, the ends joined on switches
  join=se points=5
  0 100 R0
  299.966102 100.302638 R4000 set
  491.957662 100.779508 R4000
  1036.830534 104.047994 R4000
  1200 104.05 R0
== heights which bend the line over a switch sharper than it may lie on
  join=se points=8
  0 100.014571 R0
  247.331552 99.879463 R4000
  270.918192 100.045301 R1506.357398 set
  292.502405 100.4383 R995.154956 set
  302.855442 100.522824 R406.141045 set
  329.081808 100.045301 R1506.357398 set
  352.668448 99.879463 R4000
  600 100.014571 R0
== the same, the ends joined to tracks
  join=se points=8
  0 100 R0
  247.4252 99.880122 R4000
  270.918186 100.045301 R1506.35224 set
  292.502405 100.4383 R995.15486 set
  302.855442 100.522824 R406.141005 set
  329.081814 100.045301 R1506.35224 set
  352.5748 99.880122 R4000
  600 100 R0
== the same, the line told not to join its end
  join=s- points=8
  0 100 R0
  247.4252 99.880122 R4000
  270.918186 100.045301 R1506.352255 set
  292.502405 100.4383 R995.154908 set
  302.855442 100.522824 R406.141025 set
  329.081808 100.045301 R1506.357383 set
  352.668448 99.879463 R4000
  600 100.014571 R0
== a short piece bent sharply off the grade of its start, over a switch
  join=-- points=2
  0 100 R0
  80 100 R0
== a hump with the radius of its own
  join=se points=5
  0 99.999758 R0
  495.538775 100.003797 R443.522462 set
  599.999998 101.436025 R353.590132 set
  702.123995 98.503962 R322.196055 set
  1200 98.499758 R0
== the same hump with the radius of the norms
  join=se points=6
  0 100.001282 R0
  475.523916 99.994707 R4000
  594.203131 101.450842 R4000
  734.022869 98.047452 R4000
  919.761986 98.487037 R4000
  1200 98.506086 R0
== the same hump not told to be one
  join=se points=6
  0 100.000065 R0
  482.786596 100.001067 R4000
  579.707136 100.215568 R4000
  709.880757 98.729219 R4000
  745.45969 98.502958 R4000
  1200 98.500115 R0
== a rounded hump with a switch on it
  join=se points=8
  0 99.999924 R0
  396.992459 100.001327 R308.106822 set
  465.032351 102.434008 R746.625645 set
  489.234724 102.811007 R1328.19872 set
  518.722479 102.749288 R882.488158 set
  538.019558 102.325033 R650.715492 set
  603.007928 100.001311 R308.108843 set
  1000 99.999927 R0
== the same hump without the switch
  join=se points=8
  0 99.999924 R0
  396.992477 100.001328 R308.104908 set
  463.473759 102.378289 R693.621211 set
  484.872368 102.774791 R1467.398387 set
  509.967757 102.81661 R1500.54851 set
  534.542827 102.449187 R765.008777 set
  603.007523 100.001328 R308.107019 set
  1000 99.999924 R0
== the same hump, the ground unknown before it
  join=se points=8
  0 99.891194 R0
  397.087005 100.012464 R307.050056 set
  465.724402 102.453403 R797.378414 set
  490.043248 102.816592 R1500.722867 set
  515.127621 102.774791 R1467.398243 set
  536.526241 102.378289 R693.621206 set
  603.007523 100.001328 R308.104908 set
  1000 99.999924 R0
)=="};

std::string const expectedCheck{R"==(== one point only
  error -1 0 The grade line needs at least the two ends
== two points and nothing to tell
  none
== points too close, a grade over the limit, a change without its curve, a radius below the required
  error 2 200.3 Points 2 and 3 are closer than 0.5 m
  warning 0 0 Grade 10.00 per mille between points 1 and 2 exceeds 6.00
  warning 1 200 Grade 10.00 per mille between points 2 and 3 exceeds 6.00
  warning 2 200.3 Point 3: change of grade 9.00 per mille needs a vertical curve
  warning 3 500 Point 4: change of grade 4.00 per mille needs a vertical curve
  warning 4 800 Point 5: R 1000 m is below the required 4000 m for 100 km/h
== the grade breaks inside a switch and is too steep over the switches
  error 1 200 Point 2: the grade changes inside switch z1
  warning -1 400 Grade 1.00 per mille over switch z2 exceeds 0.90
  warning -1 600 Grade 1.08 per mille over switch z3 exceeds 0.90
== the same without a limit of the switches
  error 1 200 Point 2: the grade changes inside switch z1
== a vertical curve past the end of the route, two overlapping
  error 1 30 Point 2: the vertical curve reaches past the end of the route
  error 2 360 Vertical curves of points 3 and 4 overlap by 40.00 m
  warning 0 0 Grade 10.00 per mille between points 1 and 2 exceeds 6.00
== vertical curves on switches
  error 1 120 Point 2: the convex vertical curve on switch a is sharper than 2000 m
  warning 2 500 Point 3: the vertical curve lies on switch c
  warning 3 800 Point 4: the vertical curve lies on switch d
  warning 5 1400 Point 6: the vertical curve lies on switch e
  warning -1 125 Grade 5.00 per mille over switch b exceeds 4.00
== constant grades shorter than the least element
  warning 1 200 Constant grade between points 2 and 3 is 50.0 m long, less than 100 m
== the same, the least element longer than any
  warning 1 200 Constant grade between points 2 and 3 is 50.0 m long, less than 400 m
  warning 2 290 Constant grade between points 3 and 4 is 290.0 m long, less than 400 m
== fixed points: one kept, one missed, one more missed and not told
  error -1 200 At 0+200.00 the grade line departs -0.200 m from a fixed point
== the start off the adjoining track in height and grade, the end on it
  warning 0 0 The start of the grade line is -0.200 m off the adjoining track
  warning 0 0 Change of grade 5.00 per mille against the adjoining track at the start
== the end off the adjoining track in height and grade, the start not joined
  warning 1 400 The end of the grade line is 0.100 m off the adjoining track
  warning 1 400 Change of grade 6.00 per mille against the adjoining track at the end
== errors before warnings
  error 3 400.2 Points 3 and 4 are closer than 0.5 m
  error 1 200 Point 2: the grade changes inside switch z1
  error -1 600 At 0+600.00 the grade line departs -0.900 m from a fixed point
  warning 0 0 Grade 10.00 per mille between points 1 and 2 exceeds 6.00
  warning 1 200 Point 2: change of grade 9.50 per mille needs a vertical curve
  warning 4 700 The end of the grade line is -0.400 m off the adjoining track
)=="};
std::string const expectedComplete{R"==(== nothing joined
  join=se points=6
  0 100 R0
  500 102 R4000
  700 102 R2500 set
  1000 104 R4000
  1300 104.3 R0
  1600 104.6 R0
== one point left without the joint
  join=se points=1
  0 100 R0
== both ends joined, each with room for the curve of its joint
  join=se points=5
  0 100.5 R0
  6.073782 100.524295 R4000 set joint
  500 101 R0
  992.693222 101.32192 R4000 set joint
  1000 101.3 R0
== both ends joined, too little room for the curves
  join=se points=6
  0 100 R0
  10 100 R666.666667 set joint
  20 100.3 R4000
  980 101 R4000
  990 101.2 R1000 set joint
  1000 101.2 R0
== both ends joined, the grades agreeing
  join=se points=3
  0 100 R0
  500 101 R0
  1000 101 R0
== both ends joined, the next points within a metre
  join=se points=4
  0 100 R0
  0.8 100.3 R4000
  999.5 101 R4000
  1000 101.2 R0
== the ends on switches: the grade breaks past them, bare at the start, on a curve at the end
  join=se points=5
  0 100 R0
  60 100.132 R0 set joint
  500 101 R0
  958.662692 101.151976 R4000 set joint
  1000 101.4 R0
== the ends on switches reaching all the way to the next points
  join=se points=3
  0 100 R0
  500 101 R0
  1000 101.4 R0
== the ends joined, the line told not to join them
  join=-- points=3
  0 100 R0
  500 101 R0
  1000 101 R0
== the line told to join ends which are not joined
  join=se points=3
  0 100 R0
  500 101 R0
  1000 101 R0
)=="};
std::string const expectedRecognize{R"==(== one sample
  join=se points=0
== more chainages than heights and grades
  join=se points=0
== one grade
  join=se points=2
  0 100 R0
  600 101.2 R0
== two grades and the curve of 4000 m between them
  join=se points=3
  0 100 R0
  300 101.5 R4000 set
  600 100.9 R0
== three grades and two curves, the radii of the sagittas
  join=se points=4
  0 100 R0
  299.999362 101.499994 R5999 set
  700.000612 100.70001 R9999 set
  1200 103.2 R0
== two grades meeting bare
  join=se points=3
  0 100 R0
  300 101.5 R0 set
  600 100.9 R0
== two grades meeting bare, the gap between them too short for a curve
  join=se points=3
  0 100 R0
  300 101.5 R0 set
  600 100.9 R0
== one grade parted by a sample and put together again
  join=se points=2
  0 100 R0
  600 101.2 R0
== a stretch lifted with its grade: a break where each part ends
  join=se points=4
  0 100 R0
  295 100.59 R0 set
  305 100.71 R0 set
  600 101.3 R0
== two grades which don't meet between them
  join=se points=4
  0 100 R0
  300 100.6 R0 set
  305 101.1 R0 set
  600 102.575 R0
== a stretch with no grade to tell between two grades
  join=se points=3
  0 100 R0
  230 100.46 R0 set
  600 102.31 R0
== a bend at the end of the track
  join=se points=2
  0 100 R0
  100 100.2 R0
== a change of grade too small to tell its curve by
  join=se points=3
  0 100 R0
  40 100.003176 R0 set
  400 100.1845 R0
== a curve with less room than its radius needs
  join=se points=3
  0 100 R0
  8 100 R799 set
  200 101.92 R0
== the bends of the track where the line read departs from it
  join=se points=8
  0 100 R0
  210 99.9985 R0 set
  230 99.9955 R0 set
  250 99.9985 R0 set
  410 99.9985 R0 set
  430 99.9955 R0 set
  450 99.998485 R0 set
  600 100 R0
== the same, every bend of the track kept
  join=se points=8
  0 100 R0
  200 100 R0 set
  230 99.9955 R0 set
  260 100 R0 set
  400 100 R0 set
  430 99.9955 R0 set
  460 100 R0 set
  600 100 R0
== the same, the line read near enough
  join=se points=2
  0 100 R0
  600 100 R0
== the track bending by its end
  join=se points=4
  0 100 R0
  60 100 R0 set
  290 100 R0 set
  300 99.99 R0
)=="};
std::string const expectedHumps{R"==(== one sample
  none
== level ground
  none
== a hump with the fan of its switches past it
  480 600 720 height=2.97
== a hump with the fan before it
  480 600 720 height=2.97
== the same hump, the ground with gaps and with rail tops beside
  485 600 720 height=2.985
== a switch on the crest
  none
== no fan: one switch past the crest, a short one, one too near, one too far
  none
== too low a hump
  none
== too high a hump
  none
== one side falling too gently
  none
== neither side steep enough
  none
== the two sides together not sharp enough
  none
== a wall by the crest
  none
== no ground where the grade past the crest is told
  none
== the ground known only by the crest
  none
== two humps
  480 600 720 height=2.97
  880 1000 1120 height=3.463333
== a second crest within the first hump
  none
== a hump by the start of the ground
  none
== a hump by the end of the ground
  none
)=="};

} // namespace

TEST_CASE("grade line: the faults check tells") {
	CHECK(checked(checkCases()) == expectedCheck);
}

TEST_CASE("grade line: the joints and the radii complete sets") {
	CHECK(completed(completeCases()) == expectedComplete);
}

TEST_CASE("grade line: the line recognize reads off the samples of a track") {
	CHECK(recognized(recognizeCases()) == expectedRecognize);
}

TEST_CASE("grade line: the humps of the ground") {
	CHECK(humpsFound(humpCases()) == expectedHumps);
}

TEST_CASE("grade line: the line fit_ground lays onto the ground") {
	CHECK(fitted(fitCases()) == expectedFit);
}

TEST_CASE("grade line: recognize, a change of grade the track passes right through has no curve") {
	// a level grade and one of 5 per mille meeting bare at 230 m, the grades between 200 and 260 told wrong: the gap between
	// the two grades read gives a radius of its own, which the sagitta, the track through the very point, takes back to none.
	// A sagitta of a few nanometres made it none before too; one of exactly 0 left the radius of the gap
	auto samples{sampled(lineOf({{0.0, 100.0}, {230.0, 100.0}, {600.0, 101.85}}), 5.0)};
	for (std::size_t i = 40; i <= 52; ++i) {
		samples.grades[i] = i % 2 == 0 ? 0.012 : -0.008;
	}
	auto const read{profile::recognize(samples.chainages, samples.elevations, samples.grades, profile::recognition{})};
	CAPTURE(dump(read));
	REQUIRE(read.points.size() == 3);
	CHECK(read.points[1].chainage == doctest::Approx(230.0).epsilon(1e-6));
	CHECK(read.points[1].radius == 0.0);
}
