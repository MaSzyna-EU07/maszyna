/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/continuousload.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <format>
#include <limits>

namespace continuous_load {

namespace {

// the line the load follows, sampled densely, with the distance along it
struct line_point {
	glm::dvec3 position;
	glm::dvec3 up;
	double distance;
};

double constexpr sample_step{0.25}; // m between the samples of the line

glm::dvec3 unit_or(glm::dvec3 const &Vector, glm::dvec3 const &Fallback) {
	auto const length{glm::length(Vector)};
	return length > 1e-9 ? Vector / length : Fallback;
}

// the tangent at a support from it and its neighbours (Bessel's, for a line measured along its chords): the supports
// are spaced unevenly, far apart on a wagon and close together across a coupling, and a Catmull-Rom spline through
// them would wave by centimetres where a circle through them doesn't
glm::dvec3 bessel_tangent(glm::dvec3 const &Before, glm::dvec3 const &At, glm::dvec3 const &After) {
	auto const d0{std::max(glm::length(At - Before), 1e-6)};
	auto const d1{std::max(glm::length(After - At), 1e-6)};
	return (At - Before) * (d1 / ((d0 + d1) * d0)) + (After - At) * (d0 / ((d0 + d1) * d1));
}

// the cubic Hermite curve from P1 to P2 with the unit tangents given, at T from 0 (P1) to 1 (P2)
glm::dvec3 hermite(glm::dvec3 const &P1, glm::dvec3 const &M1, glm::dvec3 const &P2, glm::dvec3 const &M2, double const T) {
	auto const h{glm::length(P2 - P1)};
	auto const t2{T * T};
	auto const t3{t2 * T};
	return P1 * (2.0 * t3 - 3.0 * t2 + 1.0) + M1 * (h * (t3 - 2.0 * t2 + T)) + P2 * (-2.0 * t3 + 3.0 * t2) + M2 * (h * (t3 - t2));
}

void append(std::vector<line_point> &Line, glm::dvec3 const &Position, glm::dvec3 const &Up) {
	auto const distance{Line.empty() ? 0.0 : Line.back().distance + glm::length(Position - Line.back().position)};
	Line.push_back({Position, Up, distance});
}

// the point of the line at the distance given, the line going on straight past its ends
line_point point_at(std::vector<line_point> const &Line, double const Distance) {
	if (Line.size() == 1) {
		return Line.front();
	}
	auto const after{std::ranges::upper_bound(Line, Distance, {}, &line_point::distance)};
	auto const second{after == Line.begin() ? Line.begin() + 1 : (after == Line.end() ? Line.end() - 1 : after)};
	auto const &b{*second};
	auto const &a{*(second - 1)};
	auto const span{b.distance - a.distance};
	auto const t{span > 1e-9 ? (Distance - a.distance) / span : 0.0};
	return {a.position + (b.position - a.position) * t, unit_or(a.up + (b.up - a.up) * std::clamp(t, 0.0, 1.0), a.up), Distance};
}

struct bundle {
	std::size_t first;
	std::size_t last;
	double length;
};

// the wagons each bundle lies on, cut from the row front to back
std::vector<bundle> bundles_of(std::vector<wagon> const &Row, settings const &Settings) {
	std::vector<bundle> bundles;
	std::size_t first{0};
	while (first < Row.size()) {
		auto last{first};
		auto span{Row[first].length};
		if (Settings.bundle_length > 0.0) {
			while (span < Settings.bundle_length + 2.0 * Settings.margin && last + 1 < Row.size()) {
				span += Row[++last].length;
			}
		}
		else {
			for (last = first + 1; last < Row.size(); ++last) {
				span += Row[last].length;
			}
			--last;
		}
		auto const room{std::max(span - 2.0 * Settings.margin, 0.0)};
		bundles.push_back({first, last, Settings.bundle_length > 0.0 ? std::min(Settings.bundle_length, room) : room});
		first = last + 1;
	}
	return bundles;
}

} // namespace

std::string piece_name(std::size_t const Index) {
	return std::format("ciagly_{:02}", Index);
}

std::string far_piece_name(std::size_t const Index) {
	return piece_name(Index) + "_daleko";
}

double bundle_length_of(std::string_view const Loadname) {
	auto const underscore{Loadname.rfind('_')};
	if (underscore == std::string_view::npos || underscore + 1 >= Loadname.size()) {
		return 0.0;
	}
	auto const digits{Loadname.substr(underscore + 1)};
	double length{0.0};
	auto const [end, error]{std::from_chars(digits.data(), digits.data() + digits.size(), length)};
	if (error != std::errc{} || end != digits.data() + digits.size() || false == std::isfinite(length) || length <= 0.0) {
		return 0.0;
	}
	return length;
}

std::vector<piece> lay_out(std::vector<wagon> const &Row, settings const &Settings) {
	std::vector<piece> pieces;
	if (Row.empty() || Settings.piece_length <= 0.0) {
		return pieces;
	}
	auto const count{Row.size()};
	// each wagon turned to face along the row, front to back
	std::vector<glm::dvec3> along(count);
	for (std::size_t i = 0; i < count; ++i) {
		auto const toward{count == 1 ? Row[i].front : (i + 1 < count ? Row[i + 1].centre - Row[i].centre : Row[i].centre - Row[i - 1].centre)};
		along[i] = glm::dot(Row[i].front, toward) < 0.0 ? -Row[i].front : Row[i].front;
	}
	// the supports, two a wagon
	std::vector<glm::dvec3> supports;
	std::vector<glm::dvec3> ups;
	supports.reserve(2 * count);
	ups.reserve(2 * count);
	for (std::size_t i = 0; i < count; ++i) {
		auto const support{std::clamp(Row[i].support, 0.05, 0.5 * Row[i].length)};
		supports.push_back(Row[i].centre - along[i] * support);
		supports.push_back(Row[i].centre + along[i] * support);
		ups.push_back(Row[i].up);
		ups.push_back(Row[i].up);
	}
	// the line: straight from a wagon length ahead of the row to its first support, smooth through the supports, then
	// straight on a wagon length behind the row
	std::vector<line_point> line;
	std::vector<double> supportdistance(supports.size());
	auto const lead{Row.front().length};
	auto const leadsteps{static_cast<int>(std::ceil(lead / sample_step))};
	for (int step = 0; step < leadsteps; ++step) {
		append(line, supports.front() - along.front() * (lead * (leadsteps - step) / leadsteps), ups.front());
	}
	// at the outer supports the line runs along the end wagons
	std::vector<glm::dvec3> tangents(supports.size());
	tangents.front() = along.front();
	tangents.back() = along.back();
	for (std::size_t j = 1; j + 1 < supports.size(); ++j) {
		tangents[j] = bessel_tangent(supports[j - 1], supports[j], supports[j + 1]);
	}
	for (std::size_t j = 0; j + 1 < supports.size(); ++j) {
		auto const &p1{supports[j]};
		auto const &p2{supports[j + 1]};
		append(line, p1, ups[j]);
		supportdistance[j] = line.back().distance;
		auto const steps{std::max(1, static_cast<int>(std::ceil(glm::length(p2 - p1) / sample_step)))};
		for (int step = 1; step < steps; ++step) {
			auto const t{static_cast<double>(step) / steps};
			append(line, hermite(p1, tangents[j], p2, tangents[j + 1], t), unit_or(ups[j] * (1.0 - t) + ups[j + 1] * t, ups[j]));
		}
	}
	append(line, supports.back(), ups.back());
	supportdistance.back() = line.back().distance;
	auto const trail{Row.back().length};
	auto const trailsteps{static_cast<int>(std::ceil(trail / sample_step))};
	for (int step = 1; step <= trailsteps; ++step) {
		append(line, supports.back() + along.back() * (trail * step / trailsteps), ups.back());
	}
	// the stretch of the line each wagon owns: to the middle of the gap to the next one
	std::vector<double> boundary(count + 1);
	boundary.front() = -std::numeric_limits<double>::infinity();
	boundary.back() = std::numeric_limits<double>::infinity();
	for (std::size_t i = 1; i < count; ++i) {
		boundary[i] = 0.5 * (supportdistance[2 * i - 1] + supportdistance[2 * i]);
	}
	auto const owner = [&](double const Distance) {
		auto const found{std::ranges::upper_bound(boundary, Distance)};
		return static_cast<std::size_t>(std::clamp<std::ptrdiff_t>(found - boundary.begin() - 1, 0, static_cast<std::ptrdiff_t>(count) - 1));
	};
	// the bundles, each tied to its middle wagon: where it ends follows from where that wagon is
	for (auto const &bundle : bundles_of(Row, Settings)) {
		if (bundle.length <= 0.0) {
			continue;
		}
		auto span{0.0};
		for (auto i = bundle.first; i <= bundle.last; ++i) {
			span += Row[i].length;
		}
		auto const anchor{(bundle.first + bundle.last) / 2};
		auto anchorstraight{0.5 * Row[anchor].length}; // the anchor's centre from the front of the bundle's wagons, laid straight
		for (auto i = bundle.first; i < anchor; ++i) {
			anchorstraight += Row[i].length;
		}
		auto const startstraight{0.5 * (span - bundle.length)};
		auto const anchordistance{0.5 * (supportdistance[2 * anchor] + supportdistance[2 * anchor + 1])};
		auto const start{anchordistance - (anchorstraight - startstraight)};
		auto const end{start + bundle.length};
		auto const piececount{static_cast<std::size_t>(std::ceil(bundle.length / Settings.piece_length - 1e-9))};
		auto const firstpiece{pieces.size()};
		for (std::size_t k = 0; k < piececount; ++k) {
			auto const from{start + static_cast<double>(k) * Settings.piece_length};
			auto const to{std::min(from + Settings.piece_length, end)};
			auto const a{point_at(line, from)};
			auto const b{point_at(line, to)};
			auto const middle{point_at(line, 0.5 * (from + to))};
			auto const direction{unit_or(b.position - a.position, along[owner(middle.distance)])};
			piece item;
			item.wagon = owner(middle.distance);
			item.start = a.position;
			item.end = b.position;
			item.up = unit_or(middle.up - direction * glm::dot(middle.up, direction), middle.up);
			item.fraction = (to - from) / Settings.piece_length;
			item.first = (k == 0);
			item.last = (k + 1 == piececount);
			pieces.push_back(item);
		}
		// the joints: two pieces bent by an angle meet on the line, a gap opens between them on the outside of the bend.
		// The piece before reaches across it: at the distance d from the line the end of the next one is d tan(angle) on
		for (auto k = firstpiece; Settings.reach > 0.0 && k + 1 < pieces.size(); ++k) {
			auto const here{unit_or(pieces[k].end - pieces[k].start, glm::dvec3{0.0, 0.0, 1.0})};
			auto const next{unit_or(pieces[k + 1].end - pieces[k + 1].start, here)};
			auto const angle{std::acos(std::clamp(glm::dot(here, next), -1.0, 1.0))};
			pieces[k].end += here * (Settings.reach * std::tan(angle));
		}
	}
	return pieces;
}

} // namespace continuous_load
