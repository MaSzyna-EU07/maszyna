#include "stdafx.h"
#include "doctest.h"
#include "editor/editorGroundMesh.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <random>
#include <vector>

// ground_mesh::collect(): the triangles whose bounds overlap a rectangle seen from above, each once, cell after cell


namespace
{

using triangle = ground_mesh::triangle;
using world_triangle = ground_mesh::world_triangle;

// a number from [Low, High), worked out from the bits of the generator alone: std::uniform_real_distribution gives other numbers
// with GCC than with MSVC, and the orders below are kept as numbers
float uniform(std::mt19937 &Random, float const Low, float const High) // NOSONAR(cpp:S2245) only turns the bits of the seeded generator into a number; nothing secret
{
	return Low + (High - Low) * (static_cast<float>(Random() >> 8) * 0x1p-24f);
}

double uniform(std::mt19937 &Random, double const Low, double const High) // NOSONAR(cpp:S2245) as above
{
	return Low + (High - Low) * (static_cast<double>(Random()) * 0x1p-32);
}

std::vector<triangle> scatter(unsigned const Seed, int const Count, float const Extent, float const Size)
{
	std::mt19937 random{Seed}; // NOSONAR(cpp:S2245) seeded on purpose, the test scatters the same triangles every run; nothing secret
	std::vector<triangle> result;
	for (int i = 0; i < Count; ++i)
	{
		auto const x{uniform(random, 0.f, Extent)};
		auto const y{uniform(random, 0.f, Extent) * 0.1f};
		auto const z{uniform(random, 0.f, Extent)};
		glm::vec3 const base{x, y, z};
		auto const x1{uniform(random, -Size, Size)};
		auto const z1{uniform(random, -Size, Size)};
		auto const x2{uniform(random, -Size, Size)};
		auto const z2{uniform(random, -Size, Size)};
		triangle const corners{base, base + glm::vec3{x1, 1.f, z1}, base + glm::vec3{x2, 2.f, z2}};
		result.push_back(corners);
	}
	return result;
}

// the numbers of the triangles the answer is made of, as the mesh keeps them
std::vector<std::size_t> numbers(std::vector<triangle> const &Triangles, glm::dvec3 const &Origin, std::vector<world_triangle> const &Found)
{
	std::vector<std::size_t> result;
	for (auto const &entry : Found)
	{
		auto const at{std::ranges::find_if(Triangles, [&](triangle const &Candidate) {
			return Origin + glm::dvec3{Candidate[0]} == entry[0] && Origin + glm::dvec3{Candidate[1]} == entry[1] && Origin + glm::dvec3{Candidate[2]} == entry[2];
		})};
		REQUIRE(at != Triangles.end());
		result.push_back(static_cast<std::size_t>(at - Triangles.begin()));
	}
	return result;
}

// the answer worked out by going through all of the triangles
std::vector<std::size_t> brute(std::vector<triangle> const &Triangles, glm::dvec3 const &Origin, glm::dvec2 const &Min, glm::dvec2 const &Max)
{
	glm::vec2 const low{static_cast<float>(Min.x - Origin.x) - 0.001f, static_cast<float>(Min.y - Origin.z) - 0.001f};
	glm::vec2 const high{static_cast<float>(Max.x - Origin.x) + 0.001f, static_cast<float>(Max.y - Origin.z) + 0.001f};
	std::vector<std::size_t> result;
	for (std::size_t i = 0; i < Triangles.size(); ++i)
	{
		if (auto const &entry{Triangles[i]}; std::max({entry[0].x, entry[1].x, entry[2].x}) < low.x || std::min({entry[0].x, entry[1].x, entry[2].x}) > high.x || std::max({entry[0].z, entry[1].z, entry[2].z}) < low.y ||
		    std::min({entry[0].z, entry[1].z, entry[2].z}) > high.y)
			continue;
		result.push_back(i);
	}
	return result;
}

std::vector<world_triangle> ask(ground_mesh const &Mesh, glm::dvec2 const &Min, glm::dvec2 const &Max)
{
	std::vector<world_triangle> found;
	Mesh.collect(Min, Max, found);
	return found;
}

} // namespace

TEST_CASE("ground mesh: an empty mesh gives nothing and leaves what the caller had")
{
	ground_mesh mesh;
	CHECK(mesh.size() == 0);
	std::vector found{world_triangle{glm::dvec3{1.0}, glm::dvec3{2.0}, glm::dvec3{3.0}}};
	mesh.collect({-1e9, -1e9}, {1e9, 1e9}, found);
	CHECK(found.size() == 1);
	mesh.assign({}, glm::dvec3{5.0});
	mesh.collect({-1e9, -1e9}, {1e9, 1e9}, found);
	CHECK(found.size() == 1);
}

TEST_CASE("ground mesh: the answer is appended and has the triangles of the rectangle only, each once")
{
	std::array const meshes{std::pair{1u, 300}, std::pair{2u, 3000}, std::pair{3u, 40}};
	std::array const extents{600.f, 5000.f, 90.f};
	std::array const sizes{20.f, 60.f, 400.f};
	for (std::size_t m = 0; m < meshes.size(); ++m)
	{
		auto const triangles{scatter(meshes[m].first, meshes[m].second, extents[m], sizes[m])};
		glm::dvec3 const origin{1000.0 * static_cast<double>(m + 1), 3.0, -500.0 * static_cast<double>(m)};
		ground_mesh mesh;
		mesh.assign(triangles, origin);
		CHECK(mesh.size() == triangles.size());
		std::mt19937 random{meshes[m].first + 100}; // NOSONAR(cpp:S2245) seeded on purpose, the same rectangles every run; nothing secret
		for (int query = 0; query < 400; ++query)
		{
			auto const minx{origin.x + extents[m] * uniform(random, -0.2, 1.2)};
			auto const minz{origin.z + extents[m] * uniform(random, -0.2, 1.2)};
			glm::dvec2 const min{minx, minz};
			auto const maxx{min.x + extents[m] * uniform(random, 0.0, 0.5)};
			auto const maxz{min.y + extents[m] * uniform(random, 0.0, 0.5)};
			glm::dvec2 const max{maxx, maxz};
			auto expected{brute(triangles, origin, min, max)};
			auto got{numbers(triangles, origin, ask(mesh, min, max))};
			CHECK(got.size() == expected.size());
			std::ranges::sort(expected);
			std::ranges::sort(got);
			CHECK(got == expected);
		}
	}
	// appended to what was there
	auto const triangles{scatter(7, 50, 100.f, 10.f)};
	ground_mesh mesh;
	mesh.assign(triangles, glm::dvec3{0.0});
	std::vector found{world_triangle{glm::dvec3{9.0}, glm::dvec3{8.0}, glm::dvec3{7.0}}};
	mesh.collect({-1e9, -1e9}, {1e9, 1e9}, found);
	CHECK(found.size() == 51);
	CHECK(found.front()[0] == glm::dvec3{9.0});
}

TEST_CASE("ground mesh: the triangles come cell after cell, the first cell a triangle is listed in reporting it")
{
	auto const triangles{scatter(3, 40, 90.f, 400.f)};
	glm::dvec3 const origin{2000.0, 3.0, -500.0};
	ground_mesh mesh;
	mesh.assign(triangles, origin);
	using order = std::vector<std::size_t>;
	CHECK(numbers(triangles, origin, ask(mesh, {2010.0, -480.0}, {2050.0, -440.0})) == order{0, 1, 3, 5, 6, 7, 9, 10, 12, 13, 14, 15, 18, 19, 21, 23, 24, 27, 28, 30, 32, 33, 35, 38, 39, 29, 37, 31, 20});
	CHECK(numbers(triangles, origin, ask(mesh, {1900.0, -600.0}, {2100.0, -400.0})) ==
	      order{0, 1, 2, 3, 6, 7, 14, 18, 19, 21, 23, 28, 32, 33, 35, 38, 5, 24, 27, 22, 29, 37, 4, 36, 39, 15, 10, 13, 12, 9, 30, 34, 11, 31, 20, 17, 16, 26, 25, 8});
	CHECK(numbers(triangles, origin, ask(mesh, {2040.0, -470.0}, {2045.0, -430.0})) == order{0, 1, 3, 5, 6, 7, 9, 10, 12, 13, 15, 19, 21, 23, 24, 27, 28, 29, 30, 32, 35, 37, 38, 39, 20, 16, 17});
}

TEST_CASE("ground mesh: a rectangle reaching to infinity or lying far off the mesh is clamped, not turned into nonsense")
{
	auto const triangles{scatter(11, 500, 800.f, 30.f)};
	glm::dvec3 const origin{200.0, 0.0, 300.0};
	ground_mesh mesh;
	mesh.assign(triangles, origin);
	double const infinity{std::numeric_limits<double>::infinity()};
	CHECK(ask(mesh, {-infinity, -infinity}, {infinity, infinity}).size() == triangles.size());
	CHECK(ask(mesh, {-1e12, -1e12}, {-1e11, -1e11}).empty());
	CHECK(ask(mesh, {1e11, 1e11}, {1e12, 1e12}).empty());
	// a strip across the mesh reached from beyond both ends, a point, and a rectangle given the wrong way round
	for (auto const &[min, max] : {std::pair{glm::dvec2{-infinity, 400.0}, glm::dvec2{infinity, 420.0}}, std::pair{glm::dvec2{300.0, 300.0}, glm::dvec2{300.0, 300.0}}, std::pair{glm::dvec2{500.0, 500.0}, glm::dvec2{100.0, 100.0}}})
	{
		auto expected{brute(triangles, origin, min, max)};
		auto got{numbers(triangles, origin, ask(mesh, min, max))};
		std::ranges::sort(expected);
		std::ranges::sort(got);
		CHECK(got == expected);
	}
}

TEST_CASE("ground mesh: a triangle spanning many cells is reported once, and one beside the rectangle in a cell it reaches is left out")
{
	// a long thin triangle across the mesh, and small ones around it
	std::vector<triangle> triangles{{glm::vec3{0.f, 0.f, 0.f}, glm::vec3{500.f, 0.f, 1.f}, glm::vec3{500.f, 0.f, 0.f}}};
	for (int i = 0; i < 20; ++i)
	{
		triangle const beside{glm::vec3{i * 25.f, 0.f, 10.f}, glm::vec3{i * 25.f + 2.f, 0.f, 10.f}, glm::vec3{i * 25.f, 0.f, 12.f}};
		triangles.push_back(beside);
	}
	ground_mesh mesh;
	mesh.assign(triangles, glm::dvec3{0.0});
	CHECK(ask(mesh, {0.0, 0.0}, {500.0, 20.0}).size() == 21);
	// the rectangle in the cell of the small triangles, but past each side of their bounds
	CHECK(ask(mesh, {3.0, 5.0}, {4.0, 6.0}).empty());
	CHECK(ask(mesh, {-3.0, 5.0}, {-1.0, 6.0}).empty());
	CHECK(ask(mesh, {0.0, 13.0}, {1.0, 14.0}).empty());
	CHECK(ask(mesh, {26.5, 5.0}, {27.5, 9.0}).empty());
	// beside the long triangle but touching a small one
	CHECK(numbers(triangles, glm::dvec3{0.0}, ask(mesh, {0.0, 11.0}, {1.0, 13.0})) == std::vector<std::size_t>{1});
	// repeated questions give the same answer: the scratch state of one doesn't leak into the next
	for (int i = 0; i < 5; ++i)
		CHECK(ask(mesh, {0.0, 0.0}, {500.0, 20.0}).size() == 21);
}
