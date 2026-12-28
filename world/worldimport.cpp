/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldimport.h"

#include <array>
#include <cmath>
#include <format>

namespace world_geometry {

namespace {

// steps of the iteration of Vincenty's formula; it settles to the last bit in a few for any distance a scenery has
constexpr int vincenty_iterations{20};

struct geodesic_point {
	double latitude{0.0};
	double longitude{0.0};
};

// the point at the distance along the geodesic of the body leaving the start in the azimuth: Vincenty's direct formula (1975), to a
// fraction of a millimetre at any distance short of the antipodes; on a sphere the great circle
geodesic_point geodesic_direct(body const &Body, double const Latitude, double const Longitude, double const Azimuth, double const Distance) {
	auto const flattening{1.0 - Body.b / Body.a};
	auto const reduced{std::atan((1.0 - flattening) * std::tan(Latitude))};
	auto const sinu{std::sin(reduced)};
	auto const cosu{std::cos(reduced)};
	auto const sina1{std::sin(Azimuth)};
	auto const cosa1{std::cos(Azimuth)};
	auto const sigma1{std::atan2(std::tan(reduced), cosa1)};
	auto const sinalpha{cosu * sina1};
	auto const cos2alpha{1.0 - sinalpha * sinalpha};
	auto const u2{cos2alpha * (Body.a * Body.a - Body.b * Body.b) / (Body.b * Body.b)};
	auto const a{1.0 + u2 / 16384.0 * (4096.0 + u2 * (-768.0 + u2 * (320.0 - 175.0 * u2)))};
	auto const b{u2 / 1024.0 * (256.0 + u2 * (-128.0 + u2 * (74.0 - 47.0 * u2)))};
	auto sigma{Distance / (Body.b * a)};
	double cos2sigmam{0.0};
	for (int step = 0; step < vincenty_iterations; ++step) {
		cos2sigmam = std::cos(2.0 * sigma1 + sigma);
		auto const sinsigma{std::sin(sigma)};
		auto const cossigma{std::cos(sigma)};
		auto const deltasigma{b * sinsigma
		                      * (cos2sigmam + b / 4.0 * (cossigma * (-1.0 + 2.0 * cos2sigmam * cos2sigmam) - b / 6.0 * cos2sigmam * (-3.0 + 4.0 * sinsigma * sinsigma) * (-3.0 + 4.0 * cos2sigmam * cos2sigmam)))};
		auto const next{Distance / (Body.b * a) + deltasigma};
		auto const settled{std::abs(next - sigma) < 1e-14};
		sigma = next;
		if (settled)
			break;
	}
	cos2sigmam = std::cos(2.0 * sigma1 + sigma);
	auto const sinsigma{std::sin(sigma)};
	auto const cossigma{std::cos(sigma)};
	auto const across{sinu * sinsigma - cosu * cossigma * cosa1};
	geodesic_point result;
	result.latitude = std::atan2(sinu * cossigma + cosu * sinsigma * cosa1, (1.0 - flattening) * std::sqrt(sinalpha * sinalpha + across * across));
	auto const lambda{std::atan2(sinsigma * sina1, cosu * cossigma - sinu * sinsigma * cosa1)};
	auto const c{flattening / 16.0 * cos2alpha * (4.0 + flattening * (4.0 - 3.0 * cos2alpha))};
	auto const l{lambda - (1.0 - c) * flattening * sinalpha * (sigma + c * sinsigma * (cos2sigmam + c * cossigma * (-1.0 + 2.0 * cos2sigmam * cos2sigmam)))};
	result.longitude = Longitude + l;
	return result;
}

} // namespace

position place_on_body(body const &Body, placement const &Placement, glm::dvec3 const &Local) {
	// the distance from the zero along the surface, and the bearing of the point clockwise from the north of the body; east is -x
	auto const distance{std::hypot(Local.x, Local.z)};
	geodesic_point point{Placement.latitude, Placement.longitude};
	if (distance > 0.0) {
		auto const bearing{std::atan2(-Local.x, Local.z) + Placement.azimuth};
		point = geodesic_direct(Body, Placement.latitude, Placement.longitude, bearing, distance);
	}
	return from_metres(to_cartesian(Body, {point.latitude, point.longitude, Placement.height + Local.y}));
}

glm::dmat3 placement_frame(body const &Body, placement const &Placement, glm::dvec3 const &Local) {
	// the north from the points 10 m north and south of the point: the micrometres of the positions leave it 1e-7 off at most
	double constexpr step{10.0};
	auto const centre{to_metres(place_on_body(Body, Placement, Local))};
	auto const ahead{to_metres(place_on_body(Body, Placement, Local + glm::dvec3{0.0, 0.0, step}))};
	auto const behind{to_metres(place_on_body(Body, Placement, Local - glm::dvec3{0.0, 0.0, step}))};
	auto const up{Body.up(centre)};
	auto const along{ahead - behind};
	auto const north{glm::normalize(along - up * glm::dot(along, up))};
	auto const west{glm::cross(up, north)};
	return glm::dmat3{west, up, north};
}

glm::dvec3 scenery_placement::place(glm::dvec3 const &Local) const {
	return to_metres(place_on_body(Body, Placement, Local + shift));
}

glm::dmat3 scenery_placement::frame(glm::dvec3 const &Local) const {
	return placement_frame(Body, Placement, Local + shift);
}

glm::dvec3 scenery_placement::locate(glm::dvec3 const &World) const {
	// from the frame at the zero, then steps by the frame where the guess is placed: the projection differs from the frame by about
	// (rho / R)^2, so each step leaves that much of the miss, and two or three reach the micrometre the positions are kept in
	auto local{glm::transpose(frame(glm::dvec3{0.0})) * (World - place(glm::dvec3{0.0}))};
	for (int step = 0; step < 6; ++step) {
		auto const miss{World - place(local)};
		local += glm::transpose(frame(local)) * miss;
		if (glm::length(miss) < 1e-5) {
			break;
		}
	}
	return local;
}

block_frame scenery_placement::block(glm::dvec3 const &Centre) const {
	return {Centre, place(Centre), frame(Centre)};
}

namespace {

struct placement_state {
	scenery_placement placement;
	bool active{false};
	bool session{false};
};

placement_state &placement_storage() {
	static placement_state storage;
	return storage;
}

} // namespace

scenery_placement const *current_scenery_placement() {
	auto const &storage{placement_storage()};
	return storage.active ? &storage.placement : nullptr;
}

void set_scenery_placement(scenery_placement const &Placement) {
	auto &storage{placement_storage()};
	storage.placement = Placement;
	storage.active = true;
	storage.session = true;
}

void clear_scenery_placement() {
	placement_storage().active = false;
}

scenery_placement const *session_scenery_placement() {
	auto const &storage{placement_storage()};
	return storage.session ? &storage.placement : nullptr;
}

void forget_scenery_placement() {
	auto &storage{placement_storage()};
	storage.active = false;
	storage.session = false;
}

scenery_placement_scope::scenery_placement_scope() {
	auto &storage{placement_storage()};
	if (storage.session && false == storage.active) {
		storage.active = true;
		m_active = true;
	}
}

scenery_placement_scope::~scenery_placement_scope() {
	if (m_active) {
		placement_storage().active = false;
	}
}

glm::dvec3 scenery_point(glm::dvec3 const &Local) {
	auto const *placement{current_scenery_placement()};
	return (placement != nullptr ? placement->place(Local) : Local);
}

PlacementPause::PlacementPause() {
	if (auto const *placement{current_scenery_placement()}; placement != nullptr) {
		paused = *placement;
		clear_scenery_placement();
	}
}

PlacementPause::~PlacementPause() {
	if (paused.has_value()) {
		set_scenery_placement(*paused);
	}
}

PlacementResume::PlacementResume(std::optional<scenery_placement> const &Placement) {
	if (Placement.has_value() && current_scenery_placement() == nullptr) {
		set_scenery_placement(*Placement);
		resumed = true;
	}
}

PlacementResume::~PlacementResume() {
	if (resumed) {
		clear_scenery_placement();
	}
}

placement DefaultAnchor() {
	return {defaultAnchorLatitude, defaultAnchorLongitude, 0.0, 0.0};
}

placement eu07_424_anchor() {
	return DefaultAnchor();
}

glm::dvec3 eu07_424_grid_point(double const EastKm, double const NorthKm, glm::dvec3 const &Local) {
	// the zero of the scenery lies east and north of the anchor by the difference of the grid points; x of .scn grows to the west
	auto const east{(EastKm - eu07_424_anchor_east) * 1000.0};
	auto const north{(NorthKm - eu07_424_anchor_north) * 1000.0};
	return {Local.x - east, Local.y, Local.z + north};
}

namespace {

// the series of Krueger in the third flattening n, to n^4 (Karney, "Transverse Mercator with an accuracy of a few nanometers", 2011):
// the radius of the rectifying sphere, alpha of the way to the grid, beta of the way back, delta from the conformal latitude
struct kruger_series {
	double radius{0.0};
	std::array<double, 4> alpha{};
	std::array<double, 4> beta{};
	std::array<double, 4> delta{};
	double eccentricity{0.0};
};

kruger_series series_of(TransverseMercator const &Projection) {
	auto const n{Projection.f / (2.0 - Projection.f)};
	auto const n2{n * n};
	auto const n3{n2 * n};
	auto const n4{n3 * n};
	kruger_series series;
	series.radius = Projection.a / (1.0 + n) * (1.0 + n2 / 4.0 + n4 / 64.0);
	series.alpha = {n / 2.0 - 2.0 * n2 / 3.0 + 5.0 * n3 / 16.0 + 41.0 * n4 / 180.0, 13.0 * n2 / 48.0 - 3.0 * n3 / 5.0 + 557.0 * n4 / 1440.0,
	                61.0 * n3 / 240.0 - 103.0 * n4 / 140.0, 49561.0 * n4 / 161280.0};
	series.beta = {n / 2.0 - 2.0 * n2 / 3.0 + 37.0 * n3 / 96.0 - n4 / 360.0, n2 / 48.0 + n3 / 15.0 - 437.0 * n4 / 1440.0, 17.0 * n3 / 480.0 - 37.0 * n4 / 840.0,
	               4397.0 * n4 / 161280.0};
	series.delta = {2.0 * n - 2.0 * n2 / 3.0 - 2.0 * n3 + 116.0 * n4 / 45.0, 7.0 * n2 / 3.0 - 8.0 * n3 / 5.0 - 227.0 * n4 / 45.0, 56.0 * n3 / 15.0 - 136.0 * n4 / 35.0,
	                4279.0 * n4 / 630.0};
	series.eccentricity = std::sqrt(Projection.f * (2.0 - Projection.f));
	return series;
}

} // namespace

GridPlace GridToGeodetic(TransverseMercator const &Projection, double const East, double const North) {
	auto const series{series_of(Projection)};
	auto const xi{(North - Projection.falseNorthing) / (Projection.scale * series.radius)};
	auto const eta{(East - Projection.falseEasting) / (Projection.scale * series.radius)};
	// the grid taken back to the transverse Mercator of the conformal sphere, and the derivative of that step, which turns the north
	// of the grid by its argument
	auto xis{xi};
	auto etas{eta};
	auto p{1.0};
	auto q{0.0};
	for (std::size_t j = 0; j < series.beta.size(); ++j) {
		auto const k{2.0 * static_cast<double>(j + 1)};
		xis -= series.beta[j] * std::sin(k * xi) * std::cosh(k * eta);
		etas -= series.beta[j] * std::cos(k * xi) * std::sinh(k * eta);
		p -= k * series.beta[j] * std::cos(k * xi) * std::cosh(k * eta);
		q += k * series.beta[j] * std::sin(k * xi) * std::sinh(k * eta);
	}
	auto const chi{std::asin(std::sin(xis) / std::cosh(etas))};
	GridPlace place;
	place.latitude = chi;
	for (std::size_t j = 0; j < series.delta.size(); ++j) {
		place.latitude += series.delta[j] * std::sin(2.0 * static_cast<double>(j + 1) * chi);
	}
	place.longitude = Projection.centralMeridian + std::atan2(std::sinh(etas), std::cos(xis));
	// the convergence of the sphere, then the turn of the step from the ellipsoid
	place.convergence = std::atan(std::tan(xis) * std::tanh(etas)) + std::atan2(q, p);
	return place;
}

glm::dvec2 GeodeticToGrid(TransverseMercator const &Projection, double const Latitude, double const Longitude) {
	auto const series{series_of(Projection)};
	auto const e{series.eccentricity};
	auto const sine{std::sin(Latitude)};
	auto const t{std::sinh(std::atanh(sine) - e * std::atanh(e * sine))};
	auto const lambda{Longitude - Projection.centralMeridian};
	auto const xis{std::atan2(t, std::cos(lambda))};
	auto const etas{std::atanh(std::sin(lambda) / std::sqrt(1.0 + t * t))};
	auto xi{xis};
	auto eta{etas};
	for (std::size_t j = 0; j < series.alpha.size(); ++j) {
		auto const k{2.0 * static_cast<double>(j + 1)};
		xi += series.alpha[j] * std::sin(k * xis) * std::cosh(k * etas);
		eta += series.alpha[j] * std::cos(k * xis) * std::sinh(k * etas);
	}
	return {Projection.falseEasting + Projection.scale * series.radius * eta, Projection.falseNorthing + Projection.scale * series.radius * xi};
}

scenery_placement PlacementOf(body const &Body, SceneryGeoreference const &Georeference) {
	scenery_placement result{Body, DefaultAnchor()};
	switch (Georeference.grid) {
	case SceneryGrid::puwg1992: {
		auto const place{GridToGeodetic(puwg1992_projection, Georeference.east, Georeference.north)};
		result.Placement = {place.latitude, place.longitude, place.convergence, 0.0};
		break;
	}
	case SceneryGrid::eu07424:
		result.Placement = eu07_424_anchor();
		result.shift = eu07_424_grid_point(Georeference.east, Georeference.north, glm::dvec3{0.0});
		break;
	case SceneryGrid::none:
		break;
	}
	return result;
}

std::string PlacementKey(body const &Body, SceneryGeoreference const &Georeference) {
	// what the placement is made of, not its results: the same on every compiler, as the caches are shipped
	return std::format("anchor 1 {} {:a} {:a} {:a} {:a} {} {:a} {:a}", static_cast<int>(Body.kind), Body.a, Body.b, defaultAnchorLatitude, defaultAnchorLongitude,
	                   static_cast<int>(Georeference.grid), Georeference.east, Georeference.north);
}

} // namespace world_geometry
