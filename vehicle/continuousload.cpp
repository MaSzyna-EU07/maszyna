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
#include <numbers>
#include <ranges>

namespace continuous_load {

namespace {

// a point of the line the load follows, sampled densely, with the distance along it
struct LinePoint {
	glm::dvec3 position;
	glm::dvec3 up;
	double distance;
};

double constexpr sampleStep{0.25}; // m between the samples of the line
// the sharpest bend a joint is closed over: wagons still coupled but jackknifed would stretch a piece without end
double constexpr sharpestJoint{std::numbers::pi / 6.0};

glm::dvec3 unitOr(glm::dvec3 const &vector, glm::dvec3 const &fallback) {
	auto const length{glm::length(vector)};
	return length > 1e-9 ? vector / length : fallback;
}

// the tangent at a support from it and its neighbours (Bessel's, for a line measured along its chords): the supports
// are spaced unevenly, far apart on a wagon and close together across a coupling, and a Catmull-Rom spline through
// them would wave by centimetres where a circle through them doesn't
glm::dvec3 besselTangent(glm::dvec3 const &before, glm::dvec3 const &at, glm::dvec3 const &after) {
	auto const d0{std::max(glm::length(at - before), 1e-6)};
	auto const d1{std::max(glm::length(after - at), 1e-6)};
	return (at - before) * (d1 / ((d0 + d1) * d0)) + (after - at) * (d0 / ((d0 + d1) * d1));
}

// the cubic Hermite curve from p1 to p2 with the unit tangents given, at t from 0 (p1) to 1 (p2)
glm::dvec3 hermite(glm::dvec3 const &p1, glm::dvec3 const &m1, glm::dvec3 const &p2, glm::dvec3 const &m2, double const t) {
	auto const h{glm::length(p2 - p1)};
	auto const t2{t * t};
	auto const t3{t2 * t};
	return p1 * (2.0 * t3 - 3.0 * t2 + 1.0) + m1 * (h * (t3 - 2.0 * t2 + t)) + p2 * (-2.0 * t3 + 3.0 * t2) + m2 * (h * (t3 - t2));
}

int stepsOver(double const length) {
	return static_cast<int>(std::ceil(length / sampleStep));
}

// each wagon turned to face along the row, front to back
std::vector<glm::dvec3> directionsOf(std::vector<Wagon> const &row) {
	std::vector<glm::dvec3> along;
	along.reserve(row.size());
	for (std::size_t i = 0; i < row.size(); ++i) {
		auto toward{row[i].front};
		if (i + 1 < row.size()) {
			toward = row[i + 1].centre - row[i].centre;
		}
		else if (i > 0) {
			toward = row[i].centre - row[i - 1].centre;
		}
		along.push_back(glm::dot(row[i].front, toward) < 0.0 ? -row[i].front : row[i].front);
	}
	return along;
}

// the line along the row: straight from a wagon length ahead of it to its first support, smooth through the supports, then
// straight on a wagon length behind it
class Line {
public:
	Line(std::vector<Wagon> const &row, std::vector<glm::dvec3> const &along);

	// the point at the distance given, the line going on straight past its ends
	LinePoint At(double distance) const;
	// the distance of the middle between the two supports of a wagon
	double Middle(std::size_t const wagon) const {
		return 0.5 * (supportDistance[2 * wagon] + supportDistance[2 * wagon + 1]);
	}
	// the wagon the point at the distance given lies on: each has the line up to the middle of the gap to the next one
	std::size_t Owner(double distance) const;

private:
	void append(glm::dvec3 const &position, glm::dvec3 const &up);
	void appendSpan(std::size_t support, std::vector<glm::dvec3> const &tangents);

	std::vector<glm::dvec3> supports; // two a wagon
	std::vector<glm::dvec3> ups;
	std::vector<LinePoint> points;
	std::vector<double> supportDistance;
	std::vector<double> boundaries; // between the wagons
};

Line::Line(std::vector<Wagon> const &row, std::vector<glm::dvec3> const &along) {
	auto const count{row.size()};
	supports.reserve(2 * count);
	ups.reserve(2 * count);
	for (std::size_t i = 0; i < count; ++i) {
		auto const support{std::clamp(row[i].support, 0.05, 0.5 * row[i].length)};
		supports.push_back(row[i].centre - along[i] * support);
		supports.push_back(row[i].centre + along[i] * support);
		ups.push_back(row[i].up);
		ups.push_back(row[i].up);
	}
	// at the outer supports the line runs along the end wagons
	std::vector<glm::dvec3> tangents(supports.size());
	tangents.front() = along.front();
	tangents.back() = along.back();
	for (std::size_t j = 1; j + 1 < supports.size(); ++j) {
		tangents[j] = besselTangent(supports[j - 1], supports[j], supports[j + 1]);
	}

	auto const lead{row.front().length};
	auto const leadSteps{stepsOver(lead)};
	for (int step = 0; step < leadSteps; ++step) {
		append(supports.front() - along.front() * (lead * (leadSteps - step) / leadSteps), ups.front());
	}
	supportDistance.resize(supports.size());
	for (std::size_t j = 0; j + 1 < supports.size(); ++j) {
		append(supports[j], ups[j]);
		supportDistance[j] = points.back().distance;
		appendSpan(j, tangents);
	}
	append(supports.back(), ups.back());
	supportDistance.back() = points.back().distance;
	auto const trail{row.back().length};
	auto const trailSteps{stepsOver(trail)};
	for (int step = 1; step <= trailSteps; ++step) {
		append(supports.back() + along.back() * (trail * step / trailSteps), ups.back());
	}

	boundaries.reserve(count - 1);
	for (std::size_t i = 1; i < count; ++i) {
		boundaries.push_back(0.5 * (supportDistance[2 * i - 1] + supportDistance[2 * i]));
	}
}

void Line::append(glm::dvec3 const &position, glm::dvec3 const &up) {
	auto const distance{points.empty() ? 0.0 : points.back().distance + glm::length(position - points.back().position)};
	points.emplace_back(LinePoint{position, up, distance});
}

// the samples between a support and the next one
void Line::appendSpan(std::size_t const support, std::vector<glm::dvec3> const &tangents) {
	auto const &p1{supports[support]};
	auto const &p2{supports[support + 1]};
	auto const &up1{ups[support]};
	auto const &up2{ups[support + 1]};
	auto const steps{std::max(1, stepsOver(glm::length(p2 - p1)))};
	for (int step = 1; step < steps; ++step) {
		auto const t{static_cast<double>(step) / steps};
		append(hermite(p1, tangents[support], p2, tangents[support + 1], t), unitOr(up1 * (1.0 - t) + up2 * t, up1));
	}
}

LinePoint Line::At(double const distance) const {
	// the first and the last stretch go on past the ends of the line
	auto const second{std::clamp(std::ranges::upper_bound(points, distance, {}, &LinePoint::distance), points.begin() + 1, points.end() - 1)};
	auto const &b{*second};
	auto const &a{*(second - 1)};
	auto const span{b.distance - a.distance};
	auto const t{span > 1e-9 ? (distance - a.distance) / span : 0.0};
	return {a.position + (b.position - a.position) * t, unitOr(a.up + (b.up - a.up) * std::clamp(t, 0.0, 1.0), a.up), distance};
}

std::size_t Line::Owner(double const distance) const {
	return static_cast<std::size_t>(std::ranges::upper_bound(boundaries, distance) - boundaries.begin());
}

struct Bundle {
	std::size_t first;
	std::size_t last;
	double length;
};

double lengthOf(std::vector<Wagon> const &row, std::size_t const first, std::size_t const end) {
	double length{0.0};
	for (auto i = first; i < end; ++i) {
		length += row[i].length;
	}
	return length;
}

// the wagons each bundle lies on, cut from the row front to back
std::vector<Bundle> bundlesOf(std::vector<Wagon> const &row, Settings const &settings) {
	auto const wanted{settings.bundleLength > 0.0 ? settings.bundleLength : std::numeric_limits<double>::infinity()};
	std::vector<Bundle> bundles;
	std::size_t first{0};
	while (first < row.size()) {
		auto last{first};
		auto span{row[first].length};
		while (span < wanted + 2.0 * settings.margin && last + 1 < row.size()) {
			++last;
			span += row[last].length;
		}
		bundles.emplace_back(Bundle{first, last, std::min(wanted, std::max(span - 2.0 * settings.margin, 0.0))});
		first = last + 1;
	}
	return bundles;
}

// the pieces of a bundle, which is tied to its middle wagon: where it ends follows from where that wagon is
std::vector<Piece> piecesOf(Bundle const &bundle, std::vector<Wagon> const &row, std::vector<glm::dvec3> const &along, Line const &line, Settings const &settings) {
	auto const span{lengthOf(row, bundle.first, bundle.last + 1)};
	auto const anchor{(bundle.first + bundle.last) / 2};
	// the anchor's centre from the front of the bundle's wagons, laid straight
	auto const anchorStraight{lengthOf(row, bundle.first, anchor) + 0.5 * row[anchor].length};
	auto const startStraight{0.5 * (span - bundle.length)};
	auto const start{line.Middle(anchor) - (anchorStraight - startStraight)};
	auto const count{static_cast<std::size_t>(std::ceil(bundle.length / settings.pieceLength - 1e-9))};
	auto const step{bundle.length / static_cast<double>(count)};
	std::vector<Piece> pieces;
	pieces.reserve(count);
	for (std::size_t k = 0; k < count; ++k) {
		auto const from{start + static_cast<double>(k) * step};
		auto const a{line.At(from)};
		auto const b{line.At(from + step)};
		auto const middle{line.At(from + 0.5 * step)};
		Piece piece;
		piece.wagon = line.Owner(middle.distance);
		auto const direction{unitOr(b.position - a.position, along[piece.wagon])};
		piece.start = a.position;
		piece.end = b.position;
		piece.up = unitOr(middle.up - direction * glm::dot(middle.up, direction), middle.up);
		piece.first = (k == 0);
		piece.last = (k + 1 == count);
		pieces.push_back(piece);
	}
	return pieces;
}

// the joints: two pieces bent by an angle meet on the line, a gap opens between them on the outside of the bend. The piece
// before reaches across it: at the distance d from the line the end of the next one is d tan(angle) on
void closeJoints(std::vector<Piece> &pieces, double const reach) {
	for (std::size_t k = 0; k + 1 < pieces.size(); ++k) {
		auto const here{unitOr(pieces[k].end - pieces[k].start, glm::dvec3{0.0, 0.0, 1.0})};
		auto const next{unitOr(pieces[k + 1].end - pieces[k + 1].start, here)};
		auto const angle{std::acos(std::clamp(glm::dot(here, next), -1.0, 1.0))};
		pieces[k].end += here * (reach * std::tan(std::min(angle, sharpestJoint)));
	}
}

} // namespace

std::string PieceName(std::size_t const index) {
	return std::format("ciagly_{:02}", index);
}

std::string FarPieceName(std::size_t const index) {
	return PieceName(index) + "_daleko";
}

double BundleLengthOf(std::string_view const loadName) {
	auto const underscore{loadName.rfind('_')};
	if (underscore == std::string_view::npos || underscore + 1 >= loadName.size()) {
		return 0.0;
	}
	auto const digits{loadName.substr(underscore + 1)};
	double length{0.0};
	auto const [end, error]{std::from_chars(digits.data(), digits.data() + digits.size(), length)};
	if (error != std::errc{} || end != digits.data() + digits.size() || false == std::isfinite(length) || length <= 0.0) {
		return 0.0;
	}
	return length;
}

bool TakenFromRear(std::span<std::string const> const names) {
	return std::ranges::lexicographical_compare(std::views::reverse(names), names);
}

std::vector<Piece> LayOut(std::vector<Wagon> const &row, Settings const &settings) {
	std::vector<Piece> pieces;
	if (row.empty() || settings.pieceLength <= 0.0) {
		return pieces;
	}
	auto const along{directionsOf(row)};
	Line const line{row, along};
	for (auto const &bundle : bundlesOf(row, settings)) {
		if (bundle.length <= 0.0) {
			continue;
		}
		auto laid{piecesOf(bundle, row, along, line, settings)};
		if (settings.reach > 0.0) {
			closeJoints(laid, settings.reach);
		}
		pieces.insert(pieces.end(), laid.begin(), laid.end());
	}
	return pieces;
}

} // namespace continuous_load
