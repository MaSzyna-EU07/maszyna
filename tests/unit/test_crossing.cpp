#include "stdafx.h"

#include "doctest.h"

#include "editor/editorCrossing.hpp"

#include <algorithm>
#include <cmath>

namespace
{

// an embankment of a track at Angle degrees to the road along x, its crown 7 m wide at Formation, the slopes 1:1.5, the
// ground and the road at 0
crossing::site embankment(double const Formation, double const Angle)
{
	crossing::site site;
	auto const a{glm::radians(Angle)};
	site.track = {std::cos(a), std::sin(a)};
	site.formation = Formation;
	site.ground = [site](glm::dvec2 const &P, double &Height) {
		glm::dvec2 const m{-site.track.y, site.track.x};
		auto const d{std::abs(glm::dot(P, m))};
		Height = std::max(0.0, site.formation - std::max(0.0, d - site.half_width) / site.slope);
		return true;
	};
	return site;
}

bool in_triangle(glm::dvec2 const &P, glm::dvec2 const &A, glm::dvec2 const &B, glm::dvec2 const &C)
{
	auto const side = [](glm::dvec2 const &U, glm::dvec2 const &V, glm::dvec2 const &W) { return (V.x - U.x) * (W.y - U.y) - (W.x - U.x) * (V.y - U.y); };
	auto const a{side(A, B, P)};
	auto const b{side(B, C, P)};
	auto const c{side(C, A, P)};
	return (a >= -1e-9 && b >= -1e-9 && c >= -1e-9) || (a <= 1e-9 && b <= 1e-9 && c <= 1e-9);
}

bool in_outline(std::vector<glm::dvec2> const &Outline, glm::dvec2 const &P)
{
	bool inside{false};
	for (std::size_t i = 0, j = Outline.size() - 1; i < Outline.size(); j = i++)
	{
		auto const &a{Outline[i]};
		auto const &b{Outline[j]};
		if ((a.y > P.y) != (b.y > P.y) && P.x < (b.x - a.x) * (P.y - a.y) / (b.y - a.y) + a.x)
			inside = !inside;
	}
	return inside;
}

// the triangles of the floor of the model: the pipe's own floor, or the opening's
std::vector<std::array<glm::dvec2, 3>> floor_triangles(crossing::result const &Made)
{
	std::vector<std::array<glm::dvec2, 3>> floor;
	for (auto const &part : Made.mesh.parts())
	{
		if (part.name != "dno")
			continue;
		for (std::size_t i = 0; i + 2 < part.points.size(); i += 3)
		{
			std::array<glm::dvec2, 3> const triangle{glm::dvec2{part.points[i].x, part.points[i].z}, glm::dvec2{part.points[i + 1].x, part.points[i + 1].z}, glm::dvec2{part.points[i + 2].x, part.points[i + 2].z}};
			floor.emplace_back(triangle);
		}
	}
	return floor;
}

// the point, and the points half a metre round it, over the floor
bool floor_under_point(std::vector<std::array<glm::dvec2, 3>> const &Floor, glm::dvec2 const &P)
{
	// the floor reaches a little past the hole, so no edge of it is seen at the edge of the ground laid round the hole
	for (auto const &offset : {glm::dvec2{0.0}, glm::dvec2{0.25, 0.0}, glm::dvec2{-0.25, 0.0}, glm::dvec2{0.0, 0.25}, glm::dvec2{0.0, -0.25}})
		if (std::ranges::none_of(Floor, [&P, &offset](auto const &T) { return in_triangle(P + offset, T[0], T[1], T[2]); }))
			return false;
	return true;
}

// every point of a hole over a floor
bool floor_under_hole(std::vector<std::array<glm::dvec2, 3>> const &Floor, std::vector<glm::dvec2> const &Hole)
{
	glm::dvec2 low{Hole.front()};
	glm::dvec2 high{Hole.front()};
	for (auto const &p : Hole)
	{
		low = glm::min(low, p);
		high = glm::max(high, p);
	}
	for (int iz = 0; low.y + 0.25 * iz <= high.y; ++iz)
		for (int ix = 0; low.x + 0.25 * ix <= high.x; ++ix)
		{
			auto const z{low.y + 0.25 * iz};
			auto const x{low.x + 0.25 * ix};
			glm::dvec2 const p{x, z};
			if (in_outline(Hole, p) && false == floor_under_point(Floor, p))
				return false;
		}
	return true;
}

// every point of the holes, and half a metre round them, over a floor of the model (the pipe's own floor, or the opening's)
bool floor_under_holes(crossing::result const &Made)
{
	auto const floor{floor_triangles(Made)};
	for (auto const &hole : Made.holes)
		if (false == floor_under_hole(floor, hole))
			return false;
	return true;
}

// the girders of a structure over two tracks stand outside both of them
void check_girders_outside_tracks(crossing::result const &Made, crossing::site const &Site)
{
	glm::dvec2 const m{-Site.track.y, Site.track.x};
	for (auto const &part : Made.mesh.parts())
	{
		if (part.name != "dzwigary" && part.name != "kratownice" && part.name != "balustrady")
			continue;
		for (auto const &p : part.points)
		{
			if (p.y < Site.formation + 0.1)
				continue; // under the trough: the cross beams go from one girder to the other
			auto const d{glm::dot(glm::dvec2{p.x, p.z}, m)};
			// over the formation steel stands only outside the tracks, 2 m off the outer axes at least
			CHECK(std::abs(d) > 2.25 + 1.9);
		}
	}
}

// the hole turns the same way at every corner
bool convex_outline(std::vector<glm::dvec2> const &Hole)
{
	int turn{0};
	bool convex{true};
	for (std::size_t i = 0; i < Hole.size(); ++i)
	{
		auto const &a{Hole[i]};
		auto const &b{Hole[(i + 1) % Hole.size()]};
		auto const &c{Hole[(i + 2) % Hole.size()]};
		auto const cross{(b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x)};
		if (std::abs(cross) < 1e-9)
			continue;
		int const sign{cross > 0.0 ? 1 : -1};
		if (turn == 0)
			turn = sign;
		else if (sign != turn)
			convex = false;
	}
	return convex;
}

// the holes of a crossing of the Type on an embankment of the Height, at the Angle, are convex, when it is built at all
void check_convex_holes(int const Type, double const Angle, double const Height)
{
	auto const site{embankment(Height, Angle)};
	crossing::options options;
	options.type = static_cast<crossing::kind>(Type);
	options.clearance = 4.0;
	auto const made{crossing::build(site, options)};
	if (false == made.built)
		return;
	for (auto const &hole : made.holes)
	{
		REQUIRE(hole.size() >= 3);
		CHECK(convex_outline(hole));
	}
}

} // namespace

TEST_CASE("crossing: every kind is built on a high embankment, its holes over a floor of its own")
{
	for (int kind = 0; kind < static_cast<int>(crossing::kind::count); ++kind)
		for (auto const angle : {90.0, 70.0})
		{
			CAPTURE(kind);
			CAPTURE(angle);
			crossing::options options;
			options.type = static_cast<crossing::kind>(kind);
			auto const made{crossing::build(embankment(6.5, angle), options)};
			REQUIRE(made.built);
			CHECK(made.mesh.triangles() > 100);
			CHECK(false == made.holes.empty());
			for (auto const &hole : made.holes)
				CHECK(hole.size() >= 3);
			CHECK(floor_under_holes(made));
			// the faces where the slopes come down to the structure: no longer than the embankment and its wings
			CHECK(made.length < 2.0 * (3.5 + 6.5 * 1.5) / std::sin(glm::radians(angle)) + 16.0);
		}
}

TEST_CASE("crossing: a structure too deep for a low embankment is refused, saying by how much; a through girder bridge fits")
{
	crossing::options arch;
	arch.type = crossing::kind::arch;
	auto const refused{crossing::build(embankment(3.4, 90.0), arch)};
	CHECK(false == refused.built);
	CHECK(refused.refused == crossing::refusal::too_low);
	CHECK(refused.short_by > 0.0);
	crossing::options through;
	through.type = crossing::kind::through_girders;
	auto const built{crossing::build(embankment(3.4, 90.0), through)};
	CHECK(built.built);
	CHECK(built.lowered);
	CHECK(built.clearance >= crossing::kLeastClearance);
	CHECK(crossing::depth_under(crossing::kind::through_girders, 8.0) < crossing::depth_under(crossing::kind::deck_girders, 8.0));
}

TEST_CASE("crossing: a road along the track gets no structure")
{
	crossing::options options;
	auto const made{crossing::build(embankment(6.0, 10.0), options)};
	CHECK(false == made.built);
	CHECK(made.refused == crossing::refusal::along_track);
}

TEST_CASE("crossing: two tracks get the girders outside both of them, never between")
{
	for (auto const type : {crossing::kind::through_girders, crossing::kind::truss, crossing::kind::deck_girders})
	{
		auto site{embankment(6.5, 90.0)};
		site.axes = {-2.25, 2.25};
		site.half_width = 2.25 + 3.5;
		crossing::options options;
		options.type = type;
		options.clearance = 4.0;
		auto const made{crossing::build(site, options)};
		REQUIRE(made.built);
		check_girders_outside_tracks(made, site);
	}
}

TEST_CASE("crossing: the ground laid round a hole covers its cells outside it, on the terrain's planes")
{
	// a cell 2 m wide sloping along x, a hole over its left half
	crossing::ground_cell cell{{0.0, 0.0}, 2.0, {1.0, 3.0, 1.0, 3.0}};
	std::vector<std::vector<glm::dvec2>> const holes{{{-1.0, -1.0}, {1.0, -1.0}, {1.0, 3.0}, {-1.0, 3.0}}};
	auto const triangles{crossing::ground_outside({cell}, holes)};
	REQUIRE(triangles.size() % 3 == 0);
	double area{0.0};
	for (std::size_t i = 0; i < triangles.size(); i += 3)
	{
		auto const &a{triangles[i]};
		auto const &b{triangles[i + 1]};
		auto const &c{triangles[i + 2]};
		area += 0.5 * std::abs((b.x - a.x) * (c.z - a.z) - (c.x - a.x) * (b.z - a.z));
		for (auto const *p : {&a, &b, &c})
		{
			CHECK(p->x >= 1.0 - 1e-9); // nothing inside the hole
			CHECK(p->y == doctest::Approx(1.0 + p->x)); // on the plane of the terrain
		}
	}
	CHECK(area == doctest::Approx(2.0));
	// no hole: the whole cell; a hole over all of it: nothing
	auto const whole{crossing::ground_outside({cell}, {})};
	CHECK(whole.size() == 6);
	CHECK(crossing::ground_outside({cell}, {{{-1.0, -1.0}, {3.0, -1.0}, {3.0, 3.0}, {-1.0, 3.0}}}).empty());
}

TEST_CASE("crossing: the holes are convex, so the ground laid round them is cut right")
{
	for (int type = 0; type < static_cast<int>(crossing::kind::count); ++type)
		for (auto const angle : {90.0, 70.0, 55.0})
			for (auto const height : {6.5, 9.0})
				check_convex_holes(type, angle, height);
}

TEST_CASE("crossing: the earth heaped along a structure starts on it and ends in the terrain")
{
	// on the structure at the share 0, in the terrain at 1, over it on the way when the structure stands no lower than it
	CHECK(crossing::skirt_height(0.0, 3.0, 2.5, 2.5, 0.18, 0.08) == doctest::Approx(3.0));
	CHECK(crossing::skirt_height(1.0, 3.0, 2.5, 1.0, 0.18, 0.08) == doctest::Approx(1.0 - 0.08));
	for (int step = 1; step < 15; ++step)
		CHECK(crossing::skirt_height(0.05 * step, 2.5, 2.5, 2.4, 0.18, 0.08) > 2.4);
	// a wall half a metre lower than the terrain: over the terrain again within a third of the way
	CHECK(crossing::skirt_height(0.35, 2.0, 2.5, 2.5, 0.18, 0.08) > 2.5);

	for (int type = 0; type < static_cast<int>(crossing::kind::count); ++type)
	{
		auto const site{embankment(6.5, 75.0)};
		crossing::options options;
		options.type = static_cast<crossing::kind>(type);
		options.clearance = 4.0;
		auto const made{crossing::build(site, options)};
		if (false == made.built)
			continue;
		CHECK(false == made.skirts.empty());
		auto const ground = [&site](glm::dvec2 const &P) {
			double h{0.0};
			site.ground(P, h);
			return h;
		};
		auto const earth{crossing::skirt(made.skirts, ground, 3.4)};
		CHECK(earth.size() % 3 == 0);
		CHECK(false == earth.empty());
		// every point of the earth starts on the structure's line or lies near the terrain: no sheet hanging in the air
		for (auto const &p : earth)
			CHECK(p.y < ground({p.x, p.z}) + 4.5);
	}
}
