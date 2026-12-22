#include "stdafx.h"
#include "doctest.h"
#include "editor/editorAlignment.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <format>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <numbers>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

// what the alignments, the curves traced and the joins give (editor/editorAlignment.cpp), every field of it, so that the functions
// can be restructured without changing any: designs written by hand compared as text, and some hundreds of random ones, each as the
// number of its fields, a hash of its texts and a weighted sum of all its numbers. The expected values are in
// data/alignment_characterisation.txt; with EU07_ALIGNMENT_RECORD=<file> the test writes there what the code gives now.
// The numbers are compared with a tolerance: the compilers and their maths libraries differ in the last bits

namespace {

using glm::dvec2;

double constexpr pi{std::numbers::pi};

// the same numbers with every standard library, which the distributions of <random> don't give
class Random {
  public:
	explicit Random(std::uint64_t const seed) : state(seed * 0x9E3779B97F4A7C15ULL + 0x1234567ULL) {}
	double between(double const low, double const high) {
		return low + (high - low) * unit();
	}
	bool chance(double const share) {
		return unit() < share;
	}
	int below(int const count) {
		return static_cast<int>(next() % static_cast<std::uint64_t>(count));
	}
	// spread evenly over the orders of magnitude
	double scaled(double const low, double const high) {
		return std::exp(between(std::log(low), std::log(high)));
	}
	double sign() {
		return chance(0.5) ? 1.0 : -1.0;
	}

  private:
	std::uint64_t next() {
		state += 0x9E3779B97F4A7C15ULL;
		auto mixed{state};
		mixed = (mixed ^ (mixed >> 30)) * 0xBF58476D1CE4E5B9ULL;
		mixed = (mixed ^ (mixed >> 27)) * 0x94D049BB133111EBULL;
		return mixed ^ (mixed >> 31);
	}
	double unit() {
		return static_cast<double>(next() >> 11) / 9007199254740992.0;
	}

	std::uint64_t state;
};

// all the fields of what a function gave
class Record {
  public:
	void add(double const value) {
		numbers.push_back(value);
	}
	void add(int const value) {
		add(static_cast<double>(value));
	}
	void add(bool const value) {
		add(value ? 1.0 : 0.0);
	}
	void add(std::size_t const value) {
		add(static_cast<double>(value));
	}
	void add(std::string const &value) {
		texts += value + "\n";
	}
	void add(dvec2 const &value) {
		add(value.x);
		add(value.y);
	}
	void add(glm::dvec3 const &value) {
		add(value.x);
		add(value.y);
		add(value.z);
	}
	template <typename Type>
	void add(std::vector<Type> const &values) {
		add(values.size());
		for (auto const &value : values) {
			add(value);
		}
	}
	void add(alignment::compound_arc const &arc) {
		add(arc.radius);
		add(arc.transition);
		add(arc.share);
		add(arc.cant);
	}
	void add(alignment::vertex const &vertex) {
		add(vertex.position);
		add(vertex.offset);
		add(vertex.radius);
		add(vertex.transition_in);
		add(vertex.transition_out);
		add(vertex.cant);
		add(vertex.reverse_turn);
		add(vertex.compound);
		add(vertex.share);
		add(vertex.arcs);
		add(vertex.first_cant);
		add(vertex.spirals);
		add(vertex.ramp_in_offset);
		add(vertex.ramp_in_length);
		add(vertex.ramp_out_offset);
		add(vertex.ramp_out_length);
	}
	void add(alignment::element const &element) {
		add(static_cast<int>(element.kind));
		add(element.vertex);
		add(element.chainage);
		add(element.length);
		add(element.radius);
		add(element.transition);
		add(element.turn);
		add(element.cant);
		add(element.curvature_start);
		add(element.curvature_end);
		add(element.cant_start);
		add(element.cant_end);
		add(element.origin);
		add(element.direction);
		add(element.normal);
	}
	void add(alignment::recommendation const &recommended) {
		add(recommended.cant_equilibrium);
		add(recommended.cant_min);
		add(recommended.cant);
		add(recommended.radius_min);
		add(recommended.transition);
	}
	void add(alignment::curve_report const &curve) {
		add(curve.vertex);
		add(curve.radius);
		add(curve.radii);
		add(curve.cants);
		add(curve.transition_in);
		add(curve.transition_out);
		add(curve.deflection);
		add(curve.arc_length);
		add(curve.tangent_in);
		add(curve.tangent_out);
		add(curve.unbalanced);
		add(curve.cant_rate_in);
		add(curve.cant_rate_out);
		add(curve.jerk_in);
		add(curve.jerk_out);
		add(curve.recommended);
		add(curve.spirals);
		add(curve.cant);
		add(curve.curvature_in);
		add(curve.cant_in);
		add(curve.curvature_out);
		add(curve.cant_out);
	}
	void add(alignment::profile_point const &point) {
		add(point.chainage);
		add(point.elevation);
		add(point.radius);
		add(point.tangent);
	}
	void add(alignment::result::cant_ramp const &ramp) {
		add(ramp.vertex);
		add(ramp.from);
		add(ramp.to);
		add(ramp.cant);
		add(ramp.own);
	}
	void add(alignment::result const &line) {
		add(line.valid);
		add(static_cast<int>(line.shape));
		add(line.gauge);
		add(line.errors);
		add(line.warnings);
		add(line.radius_warnings);
		add(line.vertices);
		add(line.vertex_chainages);
		add(line.vertex_elevations);
		add(line.elements);
		add(line.curves);
		add(line.profile);
		add(line.cants);
		add(line.ramps);
		add(line.length);
		add(line.start);
		add(line.end);
		add(line.start_extension);
		add(line.end_extension);
	}
	void add(segment_data const &path) {
		for (auto const &point : path.points) {
			add(point);
		}
		for (auto const roll : path.rolls) {
			add(static_cast<double>(roll));
		}
		add(static_cast<double>(path.radius));
	}
	void add(alignment::trace_fit const &fit) {
		add(fit.valid);
		add(fit.fitted);
		add(fit.rms);
		add(fit.worst);
	}
	void add(alignment::trace_stretch const &fit) {
		add(fit.valid);
		add(fit.vertices);
		add(fit.offsets);
		add(fit.rms);
		add(fit.worst);
		add(fit.leaving);
		add(fit.ending);
	}
	// the number of the numbers, the hash of the texts and the weighted sum of the numbers, each number pressed to the scale of the
	// others, so that a small one counts as much as a large one
	std::string line() const {
		std::uint32_t hash{2166136261U};
		for (auto const letter : texts) {
			hash = (hash ^ static_cast<unsigned char>(letter)) * 16777619U;
		}
		Random weights{numbers.size()};
		double sum{0.0};
		for (auto const number : numbers) {
			sum += weights.between(0.5, 1.5) * (std::isfinite(number) ? std::asinh(number * 100.0) : 1000.0);
		}
		return std::format("{} {:08x} {:.7f}", numbers.size(), hash, sum);
	}

  private:
	std::vector<double> numbers;
	std::string texts;
};

dvec2 heading(double const angle) {
	return {std::cos(angle), std::sin(angle)};
}

dvec2 planOf(glm::dvec3 const &point) {
	return {point.x, point.z};
}

// straights from the origin, bending at the vertices by the angles given (radians, to the left positive), each leg the length given
alignment::design straights(std::vector<double> const &legs, std::vector<double> const &bends, double const first = 0.0) {
	alignment::design design;
	dvec2 point{0.0};
	auto direction{first};
	for (std::size_t i = 0; i < legs.size(); ++i) {
		point += heading(direction) * legs[i];
		if (i < bends.size()) {
			alignment::vertex vertex;
			vertex.position = point;
			design.vertices.push_back(vertex);
			direction += bends[i];
		}
	}
	design.end = {point.x, 0.0, point.y};
	design.start_direction = heading(first);
	design.end_direction = heading(direction);
	if (design.vertices.size() >= 2) {
		design.vertices.front().offset = legs.front();
		design.vertices.back().offset = legs.back();
	}
	return design;
}

alignment::transition_shape randomShape(Random &random) {
	return random.chance(0.5) ? alignment::transition_shape::clothoid : alignment::transition_shape::cubic_parabola;
}

alignment::limits randomNorms(Random &random) {
	alignment::limits norms;
	norms.checked = random.chance(0.85);
	if (random.chance(0.2)) {
		norms.tangent_min_time = random.between(0.5, 5.0);
	}
	if (random.chance(0.1)) {
		norms.arc_min = random.between(5.0, 80.0);
	}
	if (random.chance(0.1)) {
		norms.cant_max = random.between(60.0, 180.0);
	}
	if (random.chance(0.1)) {
		norms.unbalanced = random.between(0.3, 1.1);
	}
	return norms;
}

double randomBend(Random &random) {
	auto const sign{random.sign()};
	switch (random.below(12)) {
	case 0:
		return random.chance(0.5) ? 0.0 : sign * 1e-8;
	case 1:
	case 2:
		return sign * random.scaled(0.001, 0.05);
	case 3:
		return sign * random.between(1.2, 3.0);
	case 4:
		return sign * (random.chance(0.3) ? 3.1412 : random.between(2.0, 3.1));
	default:
		return sign * random.between(0.05, 1.2);
	}
}

void randomArcs(Random &random, alignment::vertex &vertex) {
	vertex.compound = true;
	vertex.share = random.between(0.1, 1.0);
	if (random.chance(0.3)) {
		vertex.first_cant = random.between(0.0, 150.0);
	}
	for (int i = random.below(4); i > 0; --i) {
		alignment::compound_arc arc;
		arc.radius = random.scaled(60.0, 4000.0);
		arc.transition = random.chance(0.3) ? 0.0 : random.between(0.0, 80.0);
		arc.share = random.chance(0.05) ? 0.0 : random.between(0.05, 1.0);
		if (random.chance(0.4)) {
			arc.cant = random.between(0.0, 150.0);
		}
		vertex.arcs.push_back(arc);
	}
}

void randomCurve(Random &random, alignment::vertex &vertex) {
	vertex.radius = random.chance(0.03) ? 0.0 : random.scaled(60.0, 4000.0);
	if (random.chance(0.8)) {
		vertex.transition_in = std::round(random.between(0.0, 130.0));
		vertex.transition_out = random.chance(0.7) ? vertex.transition_in : random.between(0.0, 130.0);
	}
	if (random.chance(0.7)) {
		vertex.cant = std::round(random.between(0.0, 32.0)) * 5.0;
	}
	vertex.reverse_turn = random.chance(0.06);
	if (random.chance(0.3)) {
		randomArcs(random, vertex);
	}
	else {
		vertex.spirals = random.chance(0.15);
	}
	if (random.chance(0.12)) {
		vertex.ramp_in_length = random.between(0.0, 120.0);
		vertex.ramp_in_offset = random.between(-80.0, 60.0);
	}
	if (random.chance(0.12)) {
		vertex.ramp_out_length = random.between(0.0, 120.0);
		vertex.ramp_out_offset = random.between(-80.0, 60.0);
	}
}

// the tracks adjoining, straight or curved, with some room on them, and the grades
void randomEnds(Random &random, alignment::design &design, std::vector<double> const &bends) {
	auto const turn = [&random](double const bend) {
		if (random.chance(0.75)) {
			return bend > 0.0 ? 1 : -1;
		}
		return random.below(3) - 1;
	};
	if (random.chance(0.35)) {
		design.start_radius = random.chance(0.1) ? 12000.0 : random.scaled(100.0, 3000.0);
		design.start_turn = turn(bends.empty() ? 0.0 : bends.front());
		design.start_curved = random.chance(0.7);
		design.start_held = random.chance(0.3);
		design.start_cant = random.chance(0.5) ? 0.0 : random.between(-10.0, 120.0);
	}
	if (random.chance(0.35)) {
		design.end_radius = random.chance(0.1) ? 12000.0 : random.scaled(100.0, 3000.0);
		design.end_turn = turn(bends.empty() ? 0.0 : bends.back());
		design.end_curved = random.chance(0.7);
		design.end_held = random.chance(0.3);
		design.end_cant = random.chance(0.5) ? 0.0 : random.between(-10.0, 120.0);
	}
	if (random.chance(0.25)) {
		design.start_reserve = random.between(-5.0, 300.0);
	}
	if (random.chance(0.25)) {
		design.end_reserve = random.between(-5.0, 300.0);
	}
	if (random.chance(0.4)) {
		design.start.y = random.between(-5.0, 5.0);
		design.end.y = random.between(-5.0, 5.0);
		design.start_grade = random.between(-0.02, 0.02);
		design.end_grade = random.between(-0.02, 0.02);
	}
}

// any design, many of them impossible to lay
alignment::design anyDesign(Random &random, int const most = 4) {
	std::vector<double> legs;
	std::vector<double> bends;
	int const count{random.below(most + 1)};
	for (int i = 0; i <= count; ++i) {
		legs.push_back(random.chance(0.05) ? random.between(-100.0, 0.0) : random.scaled(15.0, 900.0));
		if (i < count) {
			bends.push_back(randomBend(random));
		}
	}
	auto design{straights(legs, bends, random.chance(0.3) ? 0.0 : random.between(-3.1, 3.1))};
	for (auto &vertex : design.vertices) {
		randomCurve(random, vertex);
	}
	design.speed = std::round(random.between(3.0, 20.0)) * 10.0;
	design.norms = randomNorms(random);
	design.shape = randomShape(random);
	design.transition_pieces = random.below(4);
	if (random.chance(0.3)) {
		design.arc_piece_angle = random.between(3.0, 90.0);
	}
	randomEnds(random, design, bends);
	if (random.chance(0.02)) {
		design.end_direction = design.start_direction;
	}
	return design;
}

// one which can mostly be laid
alignment::design layableDesign(Random &random, int const least, int const most) {
	std::vector<double> legs;
	std::vector<double> bends;
	int const count{least + random.below(most - least + 1)};
	for (int i = 0; i <= count; ++i) {
		legs.push_back(random.between(150.0, 700.0));
		if (i < count) {
			auto const way{random.sign()};
			bends.push_back(way * (random.chance(0.15) ? random.between(0.01, 0.05) : random.between(0.05, 1.0)));
		}
	}
	auto design{straights(legs, bends, random.chance(0.5) ? 0.0 : random.between(-3.1, 3.1))};
	design.speed = std::round(random.between(4.0, 16.0)) * 10.0;
	design.shape = randomShape(random);
	for (auto &vertex : design.vertices) {
		vertex.radius = random.scaled(200.0, 2000.0);
		if (random.chance(0.7)) {
			auto const recommended{alignment::recommend(design.speed, vertex.radius, design.norms)};
			vertex.transition_in = std::min(recommended.transition, 100.0);
			vertex.transition_out = vertex.transition_in;
			vertex.cant = recommended.cant;
		}
		if (random.chance(0.3)) {
			vertex.compound = true;
			vertex.share = random.between(0.3, 1.0);
			vertex.arcs.resize(static_cast<std::size_t>(1 + random.below(2)));
			for (auto &arc : vertex.arcs) {
				arc.radius = random.scaled(200.0, 2000.0);
				arc.share = random.between(0.3, 1.0);
				arc.transition = random.chance(0.5) ? 0.0 : 20.0;
			}
		}
		else {
			vertex.spirals = random.chance(0.1);
		}
	}
	return design;
}

// points clicked along the curves of the line, from 30 m before the first one to two points on the straight after the last
std::vector<dvec2> traced(Random &random, alignment::result const &line, double const spacing, double const noise) {
	auto from{line.length};
	auto to{0.0};
	for (auto const &element : line.elements) {
		if (element.kind != alignment::element_kind::straight) {
			from = std::min(from, element.chainage);
			to = std::max(to, element.chainage + element.length);
		}
	}
	if (to <= from) {
		from = 0.0;
		to = line.length;
	}
	auto const along = [&line](double const chainage, double const shift) {
		auto const station{alignment::evaluate(line, chainage)};
		dvec2 const across{-station.direction.z, station.direction.x};
		return planOf(station.position) + glm::normalize(across) * shift;
	};
	std::vector<dvec2> points;
	auto const first{std::max(0.0, from - 30.0)};
	for (int i = 0; first + i * spacing <= to; ++i) {
		points.push_back(along(first + i * spacing, random.between(-noise, noise)));
	}
	points.push_back(along(to + 30.0, noise * 0.5));
	points.push_back(along(to + 60.0, -noise * 0.5));
	return points;
}

struct Trace {
	alignment::design base;
	std::vector<dvec2> points;
};

// the end of a line from the origin along x through segments of the curvature going evenly from the first to the second over the
// length, the points on the way about as far apart as the spacing
struct Walk {
	dvec2 position{0.0};
	double angle{0.0};
	std::vector<dvec2> points;
};
Walk walked(std::vector<std::array<double, 3>> const &segments, double const spacing) {
	Walk walk;
	double since{0.0};
	for (auto const &[from, to, length] : segments) {
		int const steps{std::max(1, static_cast<int>(std::ceil(length / 0.25)))};
		auto const step{length / steps};
		for (int i = 0; i < steps; ++i) {
			auto const middle{step * (i + 0.5)};
			walk.position += heading(walk.angle + from * middle + (to - from) * middle * middle / (2.0 * length)) * step;
			since += step;
			if (since >= spacing) {
				since = 0.0;
				walk.points.push_back(walk.position);
			}
		}
		walk.angle += (from + to) * 0.5 * length;
	}
	if (walk.points.empty() || glm::distance(walk.points.back(), walk.position) > 1.0) {
		walk.points.push_back(walk.position);
	}
	return walk;
}

// points clicked on from a curved free end
Trace goingOn(Random &random, bool const straight) {
	auto const radius{random.scaled(120.0, 1500.0)};
	auto curvature{1.0 / radius};
	std::vector<std::array<double, 3>> segments;
	if (random.chance(0.6)) {
		auto const next{1.0 / random.scaled(120.0, 1500.0)};
		segments.push_back({curvature, next, random.between(10.0, 60.0)});
		curvature = next;
	}
	segments.push_back({curvature, curvature, random.between(0.05, 1.0) / curvature});
	if (random.chance(0.35)) {
		auto const next{1.0 / random.scaled(120.0, 1500.0)};
		segments.push_back({curvature, next, random.between(10.0, 40.0)});
		segments.push_back({next, next, random.between(0.05, 0.5) / next});
		curvature = next;
	}
	if (random.chance(0.7)) {
		segments.push_back({curvature, 0.0, random.between(5.0, 60.0)});
	}
	if (straight) {
		segments.push_back({0.0, 0.0, random.between(5.0, 100.0)});
	}
	double length{0.0};
	for (auto const &segment : segments) {
		length += segment[2];
	}
	auto walk{walked(segments, std::max(5.0, length / (2 + random.below(9))))};
	auto const side{random.sign()};
	auto const noise{random.chance(0.4) ? 0.0 : random.scaled(0.005, 0.5)};
	for (auto &point : walk.points) {
		point += dvec2{random.between(-noise, noise), random.between(-noise, noise)};
		point.y *= side;
	}
	Trace trace;
	trace.points = walk.points;
	auto &base{trace.base};
	base.speed = std::round(random.between(3.0, 14.0)) * 10.0;
	base.start_direction = heading(0.0);
	base.end = {trace.points.back().x, 0.0, trace.points.back().y};
	base.end_direction = heading(side * walk.angle);
	base.start_radius = radius;
	base.start_turn = side > 0.0 ? 1 : -1;
	base.start_curved = true;
	base.start_held = random.chance(0.35);
	base.start_cant = random.chance(0.5) ? 0.0 : random.between(0.0, 100.0);
	base.shape = randomShape(random);
	return trace;
}

// the same clicked from the other end, into the curve
void turnRound(Trace &trace) {
	auto &base{trace.base};
	std::swap(base.start, base.end);
	std::swap(base.start_direction, base.end_direction);
	base.start_direction = -base.start_direction;
	base.end_direction = -base.end_direction;
	std::swap(base.start_radius, base.end_radius);
	base.end_turn = -base.start_turn;
	base.start_turn = 0;
	std::swap(base.start_curved, base.end_curved);
	std::swap(base.start_held, base.end_held);
	std::swap(base.start_cant, base.end_cant);
	std::ranges::reverse(trace.points);
}

// the stations, the projections and the pieces of the line laid
void addLaid(Record &record, Random &random, alignment::design const &design, alignment::result const &line) {
	// ends meeting nearly parallel make a line of thousands of kilometres, of as many pieces
	if (line.elements.empty() || false == (line.length < 5e4)) {
		return;
	}
	std::vector<dvec2> points;
	for (int i = -1; i <= 12; ++i) {
		auto const station{alignment::evaluate(line, line.length * i / 11.0)};
		record.add(station.position);
		record.add(station.direction);
		record.add(station.cant);
		record.add(station.turn);
		points.push_back(planOf(station.position) + dvec2{random.between(-3.0, 3.0), random.between(-3.0, 3.0)});
	}
	for (auto const &projection : alignment::project(line, points)) {
		record.add(projection.chainage);
		record.add(projection.offset);
	}
	record.add(alignment::minimum_pieces(line, design));
	record.add(alignment::pieces(line, design, static_cast<std::size_t>(random.below(40))));
	std::vector<double> breaks;
	double at{0.0};
	for (int i = random.below(5); i > 0; --i) {
		at += random.chance(0.2) ? random.between(0.0, 0.3) : line.length * random.between(0.05, 0.4);
		breaks.push_back(at);
	}
	std::vector<std::size_t> counts;
	for (std::size_t i = 0; i <= breaks.size(); ++i) {
		counts.push_back(static_cast<std::size_t>(random.below(5)));
	}
	std::vector<std::size_t> intervals;
	record.add(alignment::pieces(line, design, static_cast<std::size_t>(random.below(10)), breaks, counts, &intervals));
	record.add(intervals);
	record.add(alignment::pieces_at(line, design, static_cast<std::size_t>(random.below(12)), {points[4], points[8]}, intervals));
	record.add(intervals);
	for (auto const &curve : line.curves) {
		record.add(alignment::meets_norms(curve, design));
	}
}

void addComputed(Record &record, Random &random) {
	auto design{anyDesign(random)};
	if (random.chance(0.4)) {
		design = layableDesign(random, 0, 3);
		std::vector<double> bends;
		for (std::size_t i = 0; i < design.vertices.size(); ++i) {
			bends.push_back(random.sign());
		}
		randomEnds(random, design, bends);
	}
	auto const line{alignment::compute(design)};
	record.add(line);
	addLaid(record, random, design, line);
	auto vertices{design.vertices};
	alignment::settle_laid(vertices, line);
	record.add(vertices);
}

void addRecommended(Record &record, Random &random) {
	auto design{random.chance(0.5) ? anyDesign(random) : layableDesign(random, 1, 3)};
	record.add(alignment::compute_recommended(design));
	record.add(design.vertices);
	record.add(design.speed);
}

void addTransitions(Record &record, Random &random) {
	auto design{anyDesign(random)};
	for (auto &vertex : design.vertices) {
		record.add(alignment::compound_cants(vertex));
		alignment::norm_transitions(vertex, design.speed, design.norms);
		record.add(vertex);
	}
	dvec2 meeting{0.0};
	record.add(alignment::tangent_intersection(design, meeting));
	record.add(meeting);
	record.add(alignment::collinear(design));
	double in{0.0};
	double out{0.0};
	auto const before{random.between(-0.1, 1.7)};
	auto const after{random.between(-0.1, 1.7)};
	record.add(alignment::spiral_tangents(design.shape, before, after, in, out));
	record.add(in);
	record.add(out);
}

// the bends of a random line eased; Rows: slight bends one after another, as clicked along a curve
void addEased(Record &record, Random &random, bool const rows) {
	std::vector<double> legs;
	std::vector<double> bends;
	auto const way{random.sign()};
	int const count{1 + random.below(5)};
	for (int i = 0; i <= count; ++i) {
		legs.push_back(rows ? random.between(40.0, 160.0) : random.scaled(30.0, 700.0));
		if (i < count) {
			auto const slight{(random.chance(0.9) ? way : -way) * 0.03};
			bends.push_back(rows ? slight * random.between(1.0, 10.0) : randomBend(random));
		}
	}
	auto design{straights(legs, bends, random.between(-3.0, 3.0))};
	design.speed = std::round(random.between(3.0, 16.0)) * 10.0;
	design.shape = randomShape(random);
	if (random.chance(0.3)) {
		design.norms = randomNorms(random);
	}
	randomEnds(random, design, bends);
	std::vector<char> corners;
	for (auto &vertex : design.vertices) {
		corners.push_back(random.chance(0.85) ? 1 : 0);
		if (corners.back() == 0) {
			randomCurve(random, vertex);
		}
	}
	alignment::corner_radii radii;
	if (random.chance(0.5)) {
		radii.low = random.scaled(5.0, 3000.0);
		radii.high = radii.low * (random.chance(0.1) ? 0.5 : random.between(1.0, 5.0));
	}
	// a fit which finds nothing, a curve or isn't done yet by turns: the one of the points themselves takes long
	int asked{0};
	auto const until{random.below(4)};
	alignment::stretch_fit const fit{[&record, &asked, until](alignment::design const &base, std::vector<dvec2> const &points) -> std::optional<alignment::trace_stretch> {
		record.add(base.start);
		record.add(base.end);
		record.add(base.start_reserve);
		record.add(base.end_reserve);
		record.add(points);
		++asked;
		if (asked > until) {
			return std::nullopt;
		}
		alignment::trace_stretch stretch;
		if (asked % 2 == 0) {
			stretch.valid = true;
			stretch.worst = 0.1;
			stretch.vertices.resize(1);
			stretch.vertices.front().radius = 700.0;
			stretch.vertices.front().transition_in = 40.0;
			stretch.vertices.front().transition_out = 40.0;
		}
		return stretch;
	}};
	record.add(alignment::ease_corners(design, corners, radii, fit));
	record.add(design.vertices);
	for (auto const corner : corners) {
		record.add(static_cast<int>(corner));
	}
}

void addLaidOn(Record &record, Random &random) {
	alignment::lay_request request;
	request.start.position = {random.between(-100.0, 100.0), random.between(-2.0, 2.0), random.between(-100.0, 100.0)};
	auto const angle{random.between(-3.1, 3.1)};
	request.start.direction = heading(angle) * random.between(0.5, 2.0);
	if (random.chance(0.7)) {
		auto const side{random.sign()};
		request.curvature = side / random.scaled(100.0, 3000.0);
	}
	if (random.chance(0.6)) {
		auto const side{random.chance(0.8) == (request.curvature >= 0.0) ? 1.0 : -1.0};
		request.start.roll = side * random.between(0.0, 6.0);
	}
	auto const aside{random.chance(0.15) ? random.between(-0.01, 0.01) : random.between(-1.2, 1.2)};
	auto const target{planOf(request.start.position) + heading(angle + aside) * random.scaled(10.0, 1500.0)};
	request.target = {target.x, random.between(-3.0, 3.0), target.y};
	request.kind = static_cast<alignment::lay_kind>(random.below(4));
	request.radius = random.scaled(100.0, 3000.0);
	request.speed = std::round(random.between(2.0, 20.0)) * 10.0;
	request.piece_length = random.between(20.0, 200.0);
	if (random.chance(0.3)) {
		request.norms = randomNorms(random);
	}
	auto const laid{alignment::lay_on(request)};
	record.add(laid.has_value());
	if (false == laid.has_value()) {
		return;
	}
	record.add(laid->note);
	record.add(laid->length);
	record.add(laid->radius);
	record.add(laid->cant);
	record.add(laid->entry);
	record.add(laid->exit);
	record.add(laid->from_radius);
	record.add(laid->compound);
	record.add(laid->pieces);
}

void addJoined(Record &record, Random &random) {
	alignment::join_request request;
	auto const angle{random.between(-3.1, 3.1)};
	auto const aside{random.chance(0.3) ? 0.0 : random.between(-0.8, 0.8)};
	auto const end{heading(angle + aside) * random.scaled(1.0, 800.0)};
	request.start.direction = heading(angle);
	request.end.position = {end.x, random.between(-1.0, 1.0), end.y};
	// ends on an arc, on a straight or anyhow
	auto leaving{angle + 2.0 * aside};
	if (random.chance(0.6)) {
		leaving = random.chance(0.5) ? angle + aside : random.between(-3.1, 3.1);
	}
	request.end.direction = heading(leaving + (random.chance(0.5) ? random.between(-0.003, 0.003) : 0.0));
	request.start.roll = random.between(-5.0, 5.0);
	request.end.roll = random.between(-5.0, 5.0);
	request.radius = random.chance(0.5) ? 0.0 : random.scaled(50.0, 3000.0);
	request.variant = random.below(8) - 3;
	request.speed = std::round(random.between(2.0, 16.0)) * 10.0;
	request.shape = randomShape(random);
	auto const joined{alignment::join(request)};
	record.add(static_cast<int>(joined.kind));
	record.add(joined.pieces);
	record.add(joined.length);
	record.add(joined.radius);
	record.add(joined.cant);
	record.add(joined.transition);
	record.add(joined.speed);
	record.add(joined.kink);
	record.add(joined.variants);
	record.add(joined.warnings);
	record.add(joined.radius_warnings);
}

void addGoingOn(Record &record, Random &random) {
	auto const trace{goingOn(random, random.chance(0.4))};
	record.add(alignment::fit_going_on(trace.base, trace.points));
}

// a line laid and traced; none where the design can't be laid
std::optional<alignment::design> traceable(Random &random, int const least, int const most) {
	for (int i = 0; i < 6; ++i) {
		if (auto design{layableDesign(random, least, most)}; alignment::compute(design).valid) {
			return design;
		}
	}
	return std::nullopt;
}

void addStretch(Record &record, Random &random) {
	Trace trace;
	if (random.chance(0.35)) {
		trace = goingOn(random, true);
		if (random.chance(0.4)) {
			turnRound(trace);
		}
	}
	else {
		auto const design{traceable(random, 0, random.chance(0.7) ? 2 : 4)};
		REQUIRE(design.has_value());
		auto const line{alignment::compute(*design)};
		auto const spacing{random.scaled(12.0, 90.0)};
		auto const noise{random.chance(0.3) ? 0.0 : random.scaled(0.01, 0.6)};
		trace.points = traced(random, line, spacing, noise);
		trace.base = *design;
		trace.base.vertices.clear();
		if (false == design->vertices.empty()) {
			trace.base.end = {trace.points.back().x, 0.0, trace.points.back().y};
			trace.base.end_direction = glm::normalize(trace.points.back() - trace.points[trace.points.size() - 2]);
		}
	}
	auto const radii{random.chance(0.6) ? 0 : 1 + random.below(4)};
	record.add(alignment::fit_trace_stretch(trace.base, trace.points, radii, random.chance(0.7)));
}

void addTrace(Record &record, Random &random) {
	auto design{traceable(random, 1, 2)};
	REQUIRE(design.has_value());
	auto const spacing{random.scaled(10.0, 80.0)};
	auto const noise{random.chance(0.3) ? 0.0 : random.scaled(0.01, 0.6)};
	auto const points{traced(random, alignment::compute(*design), spacing, noise)};
	design->vertices.front().radius *= random.between(0.6, 1.6);
	record.add(alignment::fit_trace(*design, 0, points, random.below(4)));
	record.add(alignment::refit_radii(*design, 0, points));
}

// the random cases by their names in the data file: the name and the seed
using Adder = std::function<void(Record &, Random &)>;
std::map<std::string, Adder, std::less<>> const &adders() {
	static std::map<std::string, Adder, std::less<>> const known{
	    {"compute", addComputed},
	    {"recommended", addRecommended},
	    {"transitions", addTransitions},
	    {"ease", [](Record &record, Random &random) { addEased(record, random, false); }},
	    {"easerow", [](Record &record, Random &random) { addEased(record, random, true); }},
	    {"layon", addLaidOn},
	    {"join", addJoined},
	    {"goingon", addGoingOn},
	    {"stretch", addStretch},
	    {"trace", addTrace},
	};
	return known;
}

std::string randomCase(std::string const &name, std::uint64_t const seed) {
	Record record;
	Random random{seed};
	adders().find(name)->second(record, random);
	return record.line();
}

// the designs written by hand, one for each way fit_between goes
struct Written {
	std::string_view name;
	std::function<alignment::design()> design;
};

alignment::vertex curve(double const radius, double const transition, double const cant) {
	alignment::vertex vertex;
	vertex.radius = radius;
	vertex.transition_in = transition;
	vertex.transition_out = transition;
	vertex.cant = cant;
	return vertex;
}

// the design with the curve at its vertex, the place of the vertex kept
alignment::design curved(alignment::design design, std::size_t const index, alignment::vertex vertex) {
	vertex.position = design.vertices[index].position;
	vertex.offset = design.vertices[index].offset;
	design.vertices[index] = vertex;
	return design;
}

alignment::vertex compound(alignment::vertex vertex) {
	vertex.compound = true;
	vertex.share = 0.5;
	vertex.arcs = {{300.0, 30.0, 0.5, -1.0}};
	return vertex;
}

// on from the curve of an adjoining track to the left, R 600 m
alignment::design fromCurve(alignment::design design, bool const held) {
	design.start_radius = 600.0;
	design.start_turn = 1;
	design.start_curved = true;
	design.start_held = held;
	design.start_cant = 40.0;
	return design;
}

alignment::design intoCurve(alignment::design design, bool const held) {
	design.end_radius = 600.0;
	design.end_turn = 1;
	design.end_curved = true;
	design.end_held = held;
	design.end_cant = 40.0;
	return design;
}

std::vector<Written> writtenDesigns() {
	auto const one = []() { return straights({300.0, 300.0}, {0.4}); };
	auto const two = []() { return straights({200.0, 220.0, 200.0}, {0.5, -0.6}); };
	return {
	    {"straight", []() { return straights({500.0}, {}); }},
	    {"ends not on one straight", []() {
		     auto design{straights({500.0}, {})};
		     design.end.z = 3.0;
		     return design;
	     }},
	    {"no direction", [one]() {
		     auto design{one()};
		     design.start_direction = {0.0, 0.0};
		     return design;
	     }},
	    {"parallel tangents", [one]() {
		     auto design{one()};
		     design.end_direction = design.start_direction;
		     return design;
	     }},
	    {"tangents crossing outside", []() { return straights({-50.0, 300.0}, {0.4}); }},
	    {"a tangent of no length", []() { return straights({200.0, 0.0, 200.0}, {0.4, 0.4}); }},
	    {"a turn back", []() { return straights({300.0, 100.0, 300.0}, {3.1412, 0.4}); }},
	    {"no turn at a vertex", []() { return straights({300.0, 100.0, 300.0}, {0.0, 0.4}); }},
	    {"an arc with transitions", [one]() { return curved(one(), 0, curve(600.0, 60.0, 80.0)); }},
	    {"an arc with clothoids", [one]() {
		     auto design{curved(one(), 0, curve(600.0, 60.0, 80.0))};
		     design.shape = alignment::transition_shape::clothoid;
		     return design;
	     }},
	    {"an arc without transitions", [one]() { return curved(one(), 0, curve(300.0, 0.0, 60.0)); }},
	    {"transitions too long for the bend", []() { return curved(straights({300.0, 300.0}, {0.1}), 0, curve(400.0, 90.0, 100.0)); }},
	    {"a curve too large for the straights", []() { return curved(straights({80.0, 90.0}, {0.8}), 0, curve(900.0, 60.0, 80.0)); }},
	    {"a curve reaching past the start", []() {
		     auto design{curved(straights({80.0, 200.0}, {0.8}), 0, curve(400.0, 40.0, 60.0))};
		     design.start_reserve = 150.0;
		     design.start_grade = 0.01;
		     return design;
	     }},
	    {"two curves sharing a straight", [two]() { return curved(curved(two(), 0, curve(700.0, 50.0, 80.0)), 1, curve(500.0, 40.0, 60.0)); }},
	    {"the longer way round", []() {
		     auto design{curved(straights({300.0, 300.0}, {1.2}), 0, curve(80.0, 0.0, 0.0))};
		     design.vertices.front().reverse_turn = true;
		     return design;
	     }},
	    {"two transitions meeting", []() {
		     auto design{curved(straights({300.0, 300.0}, {0.05}), 0, curve(1500.0, 0.0, 0.0))};
		     design.vertices.front().spirals = true;
		     return design;
	     }},
	    {"a compound curve", [one]() { return curved(one(), 0, compound(curve(600.0, 50.0, 100.0))); }},
	    {"a compound curve too large", []() { return curved(straights({90.0, 80.0}, {0.9}), 0, compound(curve(900.0, 50.0, 100.0))); }},
	    {"on from a curve", [one]() { return fromCurve(curved(one(), 0, curve(900.0, 50.0, 60.0)), false); }},
	    {"on from a curve without a transition", [one]() { return fromCurve(curved(one(), 0, curve(900.0, 0.0, 60.0)), false); }},
	    {"on from a switch, one arc", []() { return fromCurve(curved(straights({150.0, 300.0}, {0.4}), 0, curve(600.0, 30.0, 40.0)), true); }},
	    {"on from a switch, no room", []() { return fromCurve(curved(straights({20.0, 300.0}, {0.4}), 0, curve(600.0, 30.0, 40.0)), true); }},
	    {"on from a switch, two arcs", [one]() { return fromCurve(curved(one(), 0, compound(curve(600.0, 50.0, 60.0))), true); }},
	    {"on from a curve, another curve after", []() { return fromCurve(curved(curved(straights({200.0, 220.0, 200.0}, {0.5, -0.6}), 0, curve(900.0, 30.0, 40.0)), 1, curve(1500.0, 40.0, 60.0)), false); }},
	    {"into a curve", [one]() { return intoCurve(curved(one(), 0, curve(900.0, 50.0, 60.0)), false); }},
	    {"into a switch, one arc", []() { return intoCurve(curved(straights({300.0, 150.0}, {0.4}), 0, curve(600.0, 30.0, 40.0)), true); }},
	    {"into a switch, two arcs", [one]() { return intoCurve(curved(one(), 0, compound(curve(600.0, 50.0, 60.0))), true); }},
	    {"an adjoining curve turning away", [one]() {
		     auto design{fromCurve(curved(one(), 0, curve(600.0, 60.0, 80.0)), false)};
		     design.start_turn = -1;
		     return design;
	     }},
	    {"cant ramps of their own", [one]() {
		     auto design{curved(one(), 0, curve(600.0, 60.0, 80.0))};
		     design.vertices.front().ramp_in_offset = -40.0;
		     design.vertices.front().ramp_in_length = 50.0;
		     design.vertices.front().ramp_out_offset = 10.0;
		     design.vertices.front().ramp_out_length = 30.0;
		     return design;
	     }},
	    {"a grade", [two]() {
		     auto design{curved(curved(two(), 0, curve(300.0, 30.0, 60.0)), 1, curve(300.0, 30.0, 60.0))};
		     design.end.y = 4.0;
		     design.norms.tangent_min_time = 3.0;
		     return design;
	     }},
	};
}

std::string textOf(alignment::result const &line) {
	auto text{std::format("{} length {:.4f} extended {:.4f} {:.4f}\n", line.valid ? "valid" : "invalid", line.length, line.start_extension, line.end_extension)};
	for (auto const &error : line.errors) {
		text += std::format("error {}\n", error);
	}
	for (auto const &warning : line.warnings) {
		text += std::format("warning {}\n", warning);
	}
	for (auto const &element : line.elements) {
		text += std::format("element {} vertex {} at {:.4f} length {:.4f} R {:.4f} turn {} curvature {:.7f} {:.7f} cant {:.3f} {:.3f} {:.3f}\n", static_cast<int>(element.kind), element.vertex, element.chainage, element.length,
		                    element.radius, element.turn, element.curvature_start, element.curvature_end, element.cant, element.cant_start, element.cant_end);
	}
	for (auto const &curve : line.curves) {
		text += std::format("curve {} R {:.4f} transitions {:.4f} {:.4f} arc {:.4f} tangents {:.4f} {:.4f} unbalanced {:.5f} cant {:.3f}\n", curve.vertex, curve.radius, curve.transition_in, curve.transition_out, curve.arc_length,
		                    curve.tangent_in, curve.tangent_out, curve.unbalanced, curve.cant);
	}
	for (auto const &cant : line.cants) {
		text += std::format("cant {:.4f} {:.4f}\n", cant.x, cant.y);
	}
	for (auto const &point : line.profile) {
		text += std::format("profile {:.4f} {:.4f} {:.4f} {:.4f}\n", point.chainage, point.elevation, point.radius, point.tangent);
	}
	return text;
}

// the words the same, the numbers but for the tolerance
bool alike(std::string const &one, std::string const &other, double const tolerance) {
	std::istringstream first{one};
	std::istringstream second{other};
	std::string a;
	std::string b;
	while (first >> a) {
		if (false == static_cast<bool>(second >> b)) {
			return false;
		}
		if (a == b) {
			continue;
		}
		char *enda{nullptr};
		char *endb{nullptr};
		auto const x{std::strtod(a.c_str(), &enda)};
		auto const y{std::strtod(b.c_str(), &endb)};
		if (enda == a.c_str() || *enda != '\0' || endb == b.c_str() || *endb != '\0' || std::abs(x - y) > tolerance) {
			return false;
		}
	}
	return false == static_cast<bool>(second >> b);
}

// what is expected: after a line "= <name>" the text of it, up to the next one
std::map<std::string, std::string, std::less<>> expected() {
	std::map<std::string, std::string, std::less<>> texts;
	std::ifstream file{EU07_UNIT_TESTS_DATA "/alignment_characterisation.txt"};
	std::string name;
	std::string line;
	while (std::getline(file, line)) {
		if (false == line.empty() && line.back() == '\r') {
			line.pop_back();
		}
		if (line.starts_with("= ")) {
			name = line.substr(2);
			texts[name];
		}
		else if (false == name.empty()) {
			texts[name] += line + "\n";
		}
	}
	return texts;
}

// what the code gives now, written where it's asked for
void recorded(std::string const &name, std::string const &text) {
	if (auto const *path{std::getenv("EU07_ALIGNMENT_RECORD")}; path != nullptr) {
		std::ofstream file{path, std::ios::app};
		file << "= " << name << "\n" << text;
	}
}

} // namespace

TEST_CASE("alignment characterisation: designs written by hand are laid as they were") {
	auto const texts{expected()};
	for (auto const &written : writtenDesigns()) {
		auto const name{std::string{written.name}};
		auto const text{textOf(alignment::compute(written.design()))};
		recorded(name, text);
		CAPTURE(name);
		CAPTURE(text);
		auto const found{texts.find(name)};
		CHECK(alike(text, found == texts.end() ? std::string{} : found->second, 2e-4));
	}
}

TEST_CASE("alignment characterisation: random designs, traces and joins give what they gave") {
	std::size_t count{0};
	for (auto const &[kind, text] : expected()) {
		if (false == adders().contains(kind)) {
			continue;
		}
		// each line: the seed, the number of the fields, the hash of the texts and the sum
		std::istringstream lines{text};
		std::string line;
		std::string now;
		while (std::getline(lines, line)) {
			auto const space{line.find(' ')};
			auto const seed{line.substr(0, space)};
			auto const given{randomCase(kind, std::stoull(seed))};
			now += seed + " " + given + "\n";
			CAPTURE(kind);
			CAPTURE(seed);
			CAPTURE(given);
			CHECK(alike(given, line.substr(space + 1), 1e-3));
			++count;
		}
		recorded(kind, now);
	}
	CHECK(count > 300);
}
