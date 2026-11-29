#include "stdafx.h"
#include "doctest.h"
#include "application/rmluifringe.h"

#include <vector>

// the strip which smooths the edges of the meshes of RmlUi: along the outline only, the curved edges apart from the straight ones
using rmlui::fringe_of;
using rmlui::point;

TEST_CASE("a square has its four sides in the outline, the diagonal between its triangles isn't")
{
	std::vector<point> const square{{0.f, 0.f}, {10.f, 0.f}, {10.f, 10.f}, {0.f, 10.f}};
	std::vector<int> const triangles{0, 1, 2, 0, 2, 3};
	auto const strip{fringe_of(square, triangles, 1.f)};
	CHECK(strip.curved.empty());
	CHECK(strip.straight.size() == 4 * 6);
	REQUIRE(strip.sources.size() == 4);
	CHECK(strip.sources[0] == 0);
	// the corner mitred: a pixel out from both sides
	CHECK(strip.positions[0].x == doctest::Approx(-1.f));
	CHECK(strip.positions[0].y == doctest::Approx(-1.f));
	CHECK(strip.positions[2].x == doctest::Approx(11.f));
	CHECK(strip.positions[2].y == doctest::Approx(11.f));
}

TEST_CASE("a slanted edge is a curved one, smoothed whether the mesh is turned or not")
{
	std::vector<point> const triangle{{0.f, 0.f}, {10.f, 0.f}, {0.f, 10.f}};
	std::vector<int> const indices{0, 1, 2};
	auto const strip{fringe_of(triangle, indices, 1.f)};
	REQUIRE(strip.curved.size() == 6);
	CHECK(strip.straight.size() == 2 * 6);
	// the edge from the vertex 1 to the vertex 2, and the outer side of the strip past the vertices of the mesh
	CHECK(strip.curved[0] == 1);
	CHECK(strip.curved[1] == 2);
	CHECK(strip.curved[2] >= 3);
	CHECK(strip.curved[5] >= 3);
}

TEST_CASE("triangles of vertices of their own meet where their vertices are in the same places")
{
	// the background of a box and its border are made so
	std::vector<point> const halves{{0.f, 0.f}, {10.f, 0.f}, {10.f, 10.f}, {0.f, 0.f}, {10.f, 10.f}, {0.f, 10.f}};
	std::vector<int> const indices{0, 1, 2, 3, 4, 5};
	auto const strip{fringe_of(halves, indices, 1.f)};
	CHECK(strip.curved.empty());
	CHECK(strip.straight.size() == 4 * 6);
	// the corner where a side of each half ends goes out from both sides, for both of its vertices
	REQUIRE(strip.positions.size() == 6);
	CHECK(strip.positions[0].x == doctest::Approx(-1.f));
	CHECK(strip.positions[0].y == doctest::Approx(-1.f));
	CHECK(strip.positions[3].x == doctest::Approx(-1.f));
	CHECK(strip.positions[3].y == doctest::Approx(-1.f));
}

TEST_CASE("nothing to smooth")
{
	auto const strip{fringe_of({}, {}, 1.f)};
	CHECK(strip.sources.empty());
	CHECK(strip.curved.empty());
	CHECK(strip.straight.empty());
}
