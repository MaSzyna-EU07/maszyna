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

// ground_mesh::collect(): the triangles whose bounds overlap a rectangle seen from above. the legacy copy is the class as it stood
// before the loop of collect() was split up, to compare the order of the answer with

namespace legacy
{

class ground_mesh
{
  public:
	using triangle = std::array<glm::vec3, 3>; // relative to the origin of the mesh
	using world_triangle = std::array<glm::dvec3, 3>;

	// takes over provided triangles. Origin: the point their vertices are relative to
	void assign(std::vector<triangle> Triangles, glm::dvec3 const &Origin)
	{
		std::scoped_lock lock{m_lookup};
		m_triangles = std::move(Triangles);
		m_origin = Origin;
		m_starts.clear();
		m_items.clear();
		m_seen.assign(m_triangles.size(), 0);
		m_query = 0;
		if (m_triangles.empty())
			return;

		glm::vec2 low{m_triangles.front()[0].x, m_triangles.front()[0].z};
		glm::vec2 high{low};
		for (auto const &entry : m_triangles)
		{
			for (auto const &vertex : entry)
			{
				low = glm::min(low, glm::vec2{vertex.x, vertex.z});
				high = glm::max(high, glm::vec2{vertex.x, vertex.z});
			}
		}
		m_low = low;
		auto const extent{glm::max(high - low, glm::vec2{1.f})};
		// cells of a few metres, larger for a large mesh so the grid stays small
		m_cellsize = std::max(8.f, std::max(extent.x, extent.y) / 96.f);
		m_columns = static_cast<int>(extent.x / m_cellsize) + 1;
		m_rows = static_cast<int>(extent.y / m_cellsize) + 1;

		// a triangle is listed in every cell its bounds reach. the lists are kept one after another, with the place each starts at
		std::vector<std::uint32_t> counts(static_cast<std::size_t>(m_columns) * m_rows + 1, 0);
		for (auto const &entry : m_triangles)
		{
			auto const span{cells(entry)};
			for (int row = span[1]; row <= span[3]; ++row)
				for (int column = span[0]; column <= span[2]; ++column)
					++counts[static_cast<std::size_t>(row) * m_columns + column + 1];
		}
		for (std::size_t cell = 1; cell < counts.size(); ++cell)
			counts[cell] += counts[cell - 1];
		m_starts = counts;
		m_items.resize(m_starts.back());
		for (std::uint32_t index = 0; index < m_triangles.size(); ++index)
		{
			auto const span{cells(m_triangles[index])};
			for (int row = span[1]; row <= span[3]; ++row)
				for (int column = span[0]; column <= span[2]; ++column)
					m_items[counts[static_cast<std::size_t>(row) * m_columns + column]++] = index;
		}
	}
	std::size_t size() const
	{
		return m_triangles.size();
	}
	// appends the triangles whose bounds overlap specified rectangle of the world, seen from above (x, z)
	void collect(glm::dvec2 const &Min, glm::dvec2 const &Max, std::vector<world_triangle> &Out) const
	{
		if (m_triangles.empty())
			return;
		// the rectangle as the mesh sees it, widened by what's lost turning the numbers into single precision
		glm::vec2 const low{static_cast<float>(Min.x - m_origin.x) - 0.001f, static_cast<float>(Min.y - m_origin.z) - 0.001f};
		glm::vec2 const high{static_cast<float>(Max.x - m_origin.x) + 0.001f, static_cast<float>(Max.y - m_origin.z) + 0.001f};
		auto const firstcolumn{column(low.x)};
		auto const lastcolumn{column(high.x)};
		auto const firstrow{row(low.y)};
		auto const lastrow{row(high.y)};
		std::scoped_lock lock{m_lookup};
		if (++m_query == 0)
		{
			// the counter went all the way round
			std::ranges::fill(m_seen, 0);
			m_query = 1;
		}
		for (int row = firstrow; row <= lastrow; ++row)
		{
			for (int column = firstcolumn; column <= lastcolumn; ++column)
			{
				auto const cell{static_cast<std::size_t>(row) * m_columns + column};
				for (auto item = m_starts[cell]; item < m_starts[cell + 1]; ++item)
				{
					auto const index{m_items[item]};
					if (m_seen[index] == m_query)
						continue;
					m_seen[index] = m_query;
					auto const &entry{m_triangles[index]};
					if (std::max({entry[0].x, entry[1].x, entry[2].x}) < low.x || std::min({entry[0].x, entry[1].x, entry[2].x}) > high.x || std::max({entry[0].z, entry[1].z, entry[2].z}) < low.y ||
					    std::min({entry[0].z, entry[1].z, entry[2].z}) > high.y)
						continue;
					Out.push_back({m_origin + glm::dvec3{entry[0]}, m_origin + glm::dvec3{entry[1]}, m_origin + glm::dvec3{entry[2]}});
				}
			}
		}
	}

  private:
	// NOTE: clamped before the conversion: a rectangle asked about can reach far beyond the mesh (to infinity even),
	// and a float out of the range of int doesn't turn into anything sensible
	int column(float const X) const
	{
		return static_cast<int>(std::clamp(std::floor((X - m_low.x) / m_cellsize), 0.f, static_cast<float>(m_columns - 1)));
	}
	int row(float const Z) const
	{
		return static_cast<int>(std::clamp(std::floor((Z - m_low.y) / m_cellsize), 0.f, static_cast<float>(m_rows - 1)));
	}
	// cells the bounds of a triangle reach: first column, first row, last column, last row
	std::array<int, 4> cells(triangle const &Triangle) const
	{
		return {column(std::min({Triangle[0].x, Triangle[1].x, Triangle[2].x})), row(std::min({Triangle[0].z, Triangle[1].z, Triangle[2].z})), column(std::max({Triangle[0].x, Triangle[1].x, Triangle[2].x})),
		        row(std::max({Triangle[0].z, Triangle[1].z, Triangle[2].z}))};
	}

	std::vector<triangle> m_triangles;
	glm::dvec3 m_origin{0.0};
	glm::vec2 m_low{0.f};
	float m_cellsize{8.f};
	int m_columns{1};
	int m_rows{1};
	std::vector<std::uint32_t> m_starts; // for each cell: where its list starts; one more entry closes the last list
	std::vector<std::uint32_t> m_items; // numbers of the triangles, cell after cell
	mutable std::mutex m_lookup; // guards the scratch state of a lookup below
	mutable std::vector<std::uint32_t> m_seen; // number of the last lookup each triangle was reported in
	mutable std::uint32_t m_query{0};
};

} // namespace legacy

namespace
{

using triangle = ground_mesh::triangle;
using world_triangle = ground_mesh::world_triangle;

std::vector<triangle> scatter(unsigned const Seed, int const Count, float const Extent, float const Size)
{
	std::mt19937 random{Seed};
	std::uniform_real_distribution<float> place{0.f, Extent};
	std::uniform_real_distribution<float> spread{-Size, Size};
	std::vector<triangle> result;
	for (int i = 0; i < Count; ++i)
	{
		glm::vec3 const base{place(random), place(random) * 0.1f, place(random)};
		result.push_back({base, base + glm::vec3{spread(random), 1.f, spread(random)}, base + glm::vec3{spread(random), 2.f, spread(random)}});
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
		auto const &entry{Triangles[i]};
		if (std::max({entry[0].x, entry[1].x, entry[2].x}) < low.x || std::min({entry[0].x, entry[1].x, entry[2].x}) > high.x || std::max({entry[0].z, entry[1].z, entry[2].z}) < low.y ||
		    std::min({entry[0].z, entry[1].z, entry[2].z}) > high.y)
			continue;
		result.push_back(i);
	}
	return result;
}

template <typename Mesh>
std::vector<world_triangle> ask(Mesh const &Mesh_, glm::dvec2 const &Min, glm::dvec2 const &Max)
{
	std::vector<world_triangle> found;
	Mesh_.collect(Min, Max, found);
	return found;
}

} // namespace

TEST_CASE("ground mesh: an empty mesh gives nothing and leaves what the caller had")
{
	ground_mesh mesh;
	CHECK(mesh.size() == 0);
	std::vector<world_triangle> found{world_triangle{glm::dvec3{1.0}, glm::dvec3{2.0}, glm::dvec3{3.0}}};
	mesh.collect({-1e9, -1e9}, {1e9, 1e9}, found);
	CHECK(found.size() == 1);
	mesh.assign({}, glm::dvec3{5.0});
	mesh.collect({-1e9, -1e9}, {1e9, 1e9}, found);
	CHECK(found.size() == 1);
}

TEST_CASE("ground mesh: the answer is appended and has the triangles of the rectangle only, each once, as the legacy walk gave them")
{
	std::array const meshes{std::pair{1u, 300}, std::pair{2u, 3000}, std::pair{3u, 40}};
	std::array const extents{600.f, 5000.f, 90.f};
	std::array const sizes{20.f, 60.f, 400.f};
	for (std::size_t m = 0; m < meshes.size(); ++m)
	{
		auto const triangles{scatter(meshes[m].first, meshes[m].second, extents[m], sizes[m])};
		glm::dvec3 const origin{1000.0 * (m + 1), 3.0, -500.0 * m};
		ground_mesh mesh;
		legacy::ground_mesh old;
		mesh.assign(triangles, origin);
		old.assign(triangles, origin);
		CHECK(mesh.size() == triangles.size());
		std::mt19937 random{meshes[m].first + 100};
		std::uniform_real_distribution<double> at{-0.2, 1.2};
		std::uniform_real_distribution<double> wide{0.0, 0.5};
		for (int query = 0; query < 400; ++query)
		{
			glm::dvec2 const min{origin.x + extents[m] * at(random), origin.z + extents[m] * at(random)};
			glm::dvec2 const max{min.x + extents[m] * wide(random), min.y + extents[m] * wide(random)};
			auto const found{ask(mesh, min, max)};
			auto const before{ask(old, min, max)};
			REQUIRE(found.size() == before.size());
			CHECK(found == before);
			auto expected{brute(triangles, origin, min, max)};
			auto got{numbers(triangles, origin, found)};
			std::ranges::sort(expected);
			std::ranges::sort(got);
			CHECK(got == expected);
		}
	}
	// appended to what was there
	auto const triangles{scatter(7, 50, 100.f, 10.f)};
	ground_mesh mesh;
	mesh.assign(triangles, glm::dvec3{0.0});
	std::vector<world_triangle> found{world_triangle{glm::dvec3{9.0}, glm::dvec3{8.0}, glm::dvec3{7.0}}};
	mesh.collect({-1e9, -1e9}, {1e9, 1e9}, found);
	CHECK(found.size() == 51);
	CHECK(found.front()[0] == glm::dvec3{9.0});
}

TEST_CASE("ground mesh: a rectangle reaching to infinity or lying far off the mesh is clamped, not turned into nonsense")
{
	auto const triangles{scatter(11, 500, 800.f, 30.f)};
	glm::dvec3 const origin{200.0, 0.0, 300.0};
	ground_mesh mesh;
	legacy::ground_mesh old;
	mesh.assign(triangles, origin);
	old.assign(triangles, origin);
	double const infinity{std::numeric_limits<double>::infinity()};
	for (auto const &[min, max] : {std::pair{glm::dvec2{-infinity, -infinity}, glm::dvec2{infinity, infinity}}, std::pair{glm::dvec2{-1e12, -1e12}, glm::dvec2{-1e11, -1e11}}, std::pair{glm::dvec2{1e11, 1e11}, glm::dvec2{1e12, 1e12}},
	                               std::pair{glm::dvec2{-infinity, 400.0}, glm::dvec2{infinity, 420.0}}, std::pair{glm::dvec2{300.0, 300.0}, glm::dvec2{300.0, 300.0}}, std::pair{glm::dvec2{500.0, 500.0}, glm::dvec2{100.0, 100.0}}})
		CHECK(ask(mesh, min, max) == ask(old, min, max));
	CHECK(ask(mesh, {-infinity, -infinity}, {infinity, infinity}).size() == triangles.size());
	CHECK(ask(mesh, {-1e12, -1e12}, {-1e11, -1e11}).empty());
	CHECK(ask(mesh, {1e11, 1e11}, {1e12, 1e12}).empty());
}

TEST_CASE("ground mesh: a triangle spanning many cells is reported once, and one beside the rectangle in a cell it reaches is left out")
{
	// a long thin triangle across the mesh, and small ones around it
	std::vector<triangle> triangles{{glm::vec3{0.f, 0.f, 0.f}, glm::vec3{500.f, 0.f, 1.f}, glm::vec3{500.f, 0.f, 0.f}}};
	for (int i = 0; i < 20; ++i)
		triangles.push_back({glm::vec3{i * 25.f, 0.f, 10.f}, glm::vec3{i * 25.f + 2.f, 0.f, 10.f}, glm::vec3{i * 25.f, 0.f, 12.f}});
	ground_mesh mesh;
	legacy::ground_mesh old;
	mesh.assign(triangles, glm::dvec3{0.0});
	old.assign(triangles, glm::dvec3{0.0});
	auto const all{ask(mesh, {0.0, 0.0}, {500.0, 20.0})};
	CHECK(all.size() == 21);
	CHECK(all == ask(old, {0.0, 0.0}, {500.0, 20.0}));
	// the rectangle in the cell of the small triangles, but past each side of their bounds
	for (auto const &[min, max] : {std::pair{glm::dvec2{3.0, 5.0}, glm::dvec2{4.0, 6.0}}, std::pair{glm::dvec2{-3.0, 5.0}, glm::dvec2{-1.0, 6.0}}, std::pair{glm::dvec2{0.0, 13.0}, glm::dvec2{1.0, 14.0}}, std::pair{glm::dvec2{0.0, 2.0}, glm::dvec2{1.0, 8.0}}})
	{
		auto const found{ask(mesh, min, max)};
		CHECK(found == ask(old, min, max));
		CHECK(found.size() <= 1);
	}
	CHECK(ask(mesh, {3.0, 5.0}, {4.0, 6.0}).empty());
	// repeated questions give the same answer: the scratch state of one doesn't leak into the next
	for (int i = 0; i < 5; ++i)
		CHECK(ask(mesh, {0.0, 0.0}, {500.0, 20.0}).size() == 21);
}
