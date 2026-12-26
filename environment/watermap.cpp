/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "environment/watermap.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace
{

// no water found yet
constexpr float NONE{std::numeric_limits<float>::max()};

double cross(glm::dvec2 const &A, glm::dvec2 const &B)
{
	return A.x * B.y - A.y * B.x;
}

// the square of the distance of a point from a segment
double segment_distance2(glm::dvec2 const &Point, glm::dvec2 const &A, glm::dvec2 const &B)
{
	auto const along{B - A};
	auto const length2{glm::dot(along, along)};
	auto const share{length2 > 0.0 ? std::clamp(glm::dot(Point - A, along) / length2, 0.0, 1.0) : 0.0};
	auto const offset{Point - (A + along * share)};
	return glm::dot(offset, offset);
}

// true if the point lies within the triangle, or on its sides
bool within(glm::dvec2 const &Point, water_map::triangle const &Triangle)
{
	auto const ab{cross(Triangle.b - Triangle.a, Point - Triangle.a)};
	auto const bc{cross(Triangle.c - Triangle.b, Point - Triangle.b)};
	auto const ca{cross(Triangle.a - Triangle.c, Point - Triangle.c)};
	auto const area{cross(Triangle.b - Triangle.a, Triangle.c - Triangle.a)};
	return (area != 0.0) && (((ab >= 0.0) && (bc >= 0.0) && (ca >= 0.0)) || ((ab <= 0.0) && (bc <= 0.0) && (ca <= 0.0)));
}

// the square of the distance of a point from a triangle, 0 within it
double triangle_distance2(glm::dvec2 const &Point, water_map::triangle const &Triangle)
{
	if (within(Point, Triangle))
		return 0.0;
	return std::min({segment_distance2(Point, Triangle.a, Triangle.b), segment_distance2(Point, Triangle.b, Triangle.c), segment_distance2(Point, Triangle.c, Triangle.a)});
}

// the range of x of the part of a triangle between two lines of z; false where it doesn't reach between them. the part is
// convex with its corners on the sides of the triangle, so the ends of the sides cut to the lines give the range
bool span_between(water_map::triangle const &Triangle, double const Low, double const High, double &First, double &Last)
{
	First = std::numeric_limits<double>::max();
	Last = std::numeric_limits<double>::lowest();
	std::array const points{Triangle.a, Triangle.b, Triangle.c};
	for (std::size_t side = 0; side < points.size(); ++side)
	{
		auto const &from{points[side]};
		auto const along{points[(side + 1) % points.size()] - from};
		// the shares of the side where it runs between the lines
		auto start{0.0};
		auto end{1.0};
		if (along.y != 0.0)
		{
			auto const low{(Low - from.y) / along.y};
			auto const high{(High - from.y) / along.y};
			start = std::max(0.0, std::min(low, high));
			end = std::min(1.0, std::max(low, high));
		}
		else if ((from.y < Low) || (from.y > High))
			continue;
		if (start > end)
			continue;
		First = std::min({First, from.x + along.x * start, from.x + along.x * end});
		Last = std::max({Last, from.x + along.x * start, from.x + along.x * end});
	}
	return First <= Last;
}

// the lower envelope of the parabolas of a line of cells (the distance transform of Felzenszwalb and Huttenlocher): for each cell
// the least of Values[other] + (cell - other)^2 and the other cell it comes from. cells with NONE take no part; a line with no
// other cell at all is left with NONE and -1
class line_transform
{
  public:
	explicit line_transform(int const Count) : m_values(static_cast<std::size_t>(Count), NONE), m_least(m_values.size(), NONE), m_from(m_values.size(), -1), m_vertices(m_values.size(), 0), m_bounds(m_values.size() + 1, 0.0) {}

	// the value of a cell, set before run()
	void set(int const Cell, float const Value)
	{
		m_values[static_cast<std::size_t>(Cell)] = Value;
	}
	// what run() found for a cell: the least value and the cell it comes from
	float least(int const Cell) const
	{
		return m_least[static_cast<std::size_t>(Cell)];
	}
	int from(int const Cell) const
	{
		return m_from[static_cast<std::size_t>(Cell)];
	}

	void run()
	{
		auto const count{static_cast<int>(m_values.size())};
		auto last{-1};
		for (int cell = 0; cell < count; ++cell)
		{
			if (m_values[static_cast<std::size_t>(cell)] < NONE)
				last = add(cell, last);
		}
		std::ranges::fill(m_least, NONE);
		std::ranges::fill(m_from, -1);
		if (last < 0)
			return;
		auto parabola{0};
		for (int cell = 0; cell < count; ++cell)
		{
			while ((parabola < last) && (m_bounds[static_cast<std::size_t>(parabola) + 1] < static_cast<double>(cell)))
				++parabola;
			auto const vertex{m_vertices[static_cast<std::size_t>(parabola)]};
			auto const step{static_cast<float>(cell - vertex)};
			m_least[static_cast<std::size_t>(cell)] = step * step + m_values[static_cast<std::size_t>(vertex)];
			m_from[static_cast<std::size_t>(cell)] = vertex;
		}
	}

  private:
	// where the parabola of Cell meets that of Vertex
	double meeting(int const Cell, int const Vertex) const
	{
		auto const cell{static_cast<double>(Cell)};
		auto const vertex{static_cast<double>(Vertex)};
		return ((static_cast<double>(m_values[static_cast<std::size_t>(Cell)]) + cell * cell) - (static_cast<double>(m_values[static_cast<std::size_t>(Vertex)]) + vertex * vertex)) / (2.0 * (cell - vertex));
	}
	// puts the parabola of Cell on the envelope, whose last one is Last; gives the new last one
	int add(int const Cell, int Last)
	{
		while ((Last >= 0) && (meeting(Cell, m_vertices[static_cast<std::size_t>(Last)]) <= m_bounds[static_cast<std::size_t>(Last)]))
			--Last;
		auto const place{static_cast<std::size_t>(Last + 1)};
		m_bounds[place] = (Last >= 0 ? meeting(Cell, m_vertices[static_cast<std::size_t>(Last)]) : std::numeric_limits<double>::lowest());
		m_vertices[place] = Cell;
		return Last + 1;
	}

	std::vector<float> m_values;
	std::vector<float> m_least;
	std::vector<int> m_from;
	std::vector<int> m_vertices;
	std::vector<double> m_bounds;
};

} // namespace

water_map::water_map(int const Side, float const Cell, float const Reach) : m_side{std::max(Side, 2)}, m_cellsize{std::max(Cell, 0.1f)}, m_reach{std::max(Reach, 0.f)}
{
	clear();
}

void water_map::clear()
{
	m_cells.assign(static_cast<std::size_t>(m_side) * static_cast<std::size_t>(m_side), cell{m_reach, 0.f});
	m_watercells = 0;
}

void water_map::build(glm::dvec2 const &Centre, std::vector<triangle> const &Water)
{
	auto const cellsize{static_cast<double>(m_cellsize)};
	m_corner = glm::floor(Centre / cellsize) * cellsize - glm::dvec2{0.5 * size()};
	clear();
	// how near the nearest triangle comes to the middle of each cell it marks, squared
	std::vector nearest(m_cells.size(), NONE);
	for (auto const &entry : Water)
		stamp(entry, nearest);
	spread();
}

void water_map::stamp(triangle const &Triangle, std::vector<float> &Nearest)
{
	auto const cellsize{static_cast<double>(m_cellsize)};
	auto const low{(glm::min(Triangle.a, glm::min(Triangle.b, Triangle.c)) - m_corner) / cellsize};
	auto const high{(glm::max(Triangle.a, glm::max(Triangle.b, Triangle.c)) - m_corner) / cellsize};
	auto const limit{static_cast<double>(m_side)};
	// the triangles away from the map, and those with broken coordinates
	if (false == ((high.x >= -1.0) && (high.y >= -1.0) && (low.x <= limit + 1.0) && (low.y <= limit + 1.0)))
		return;
	// the cells whose middles lie within half a cell of the bounds of the triangle
	auto const first{glm::ivec2{glm::clamp(glm::floor(low - 0.5), glm::dvec2{0.0}, glm::dvec2{limit - 1.0})}};
	auto const last{glm::ivec2{glm::clamp(glm::floor(high + 0.5), glm::dvec2{0.0}, glm::dvec2{limit - 1.0})}};
	// a little over half a cell, so a bank along the line between two cells marks one of them whatever the rounding
	auto const near2{cellsize * cellsize * 0.2501};
	// the triangle in cells, and a little over what near2 reaches, in cells
	triangle const cells{(Triangle.a - m_corner) / cellsize, (Triangle.b - m_corner) / cellsize, (Triangle.c - m_corner) / cellsize, Triangle.level};
	constexpr double REACH{0.51};
	for (int z = first.y; z <= last.y; ++z)
	{
		// only the cells of the row near the part of the triangle which can reach their middles: a long thin triangle lying
		// askew takes a few cells of each row, not the whole of its box
		auto from{0.0};
		auto to{0.0};
		if (false == span_between(cells, z + 0.5 - REACH, z + 0.5 + REACH, from, to))
			continue;
		auto const rowfirst{std::max(first.x, static_cast<int>(std::ceil(std::max(from - 0.5 - REACH, -1.0))))};
		auto const rowlast{std::min(last.x, static_cast<int>(std::floor(std::min(to - 0.5 + REACH, limit))))};
		for (int x = rowfirst; x <= rowlast; ++x)
		{
			glm::dvec2 const middle{m_corner + glm::dvec2{x + 0.5, z + 0.5} * cellsize};
			auto const distance2{triangle_distance2(middle, Triangle)};
			auto const place{index(x, z)};
			if ((distance2 > near2) || (static_cast<float>(distance2) >= Nearest[place]))
				continue;
			if (Nearest[place] == NONE)
				++m_watercells;
			Nearest[place] = static_cast<float>(distance2);
			m_cells[place] = cell{0.f, Triangle.level};
		}
	}
}

void water_map::spread()
{
	if (m_watercells == 0)
		return;
	auto const count{m_cells.size()};
	// along z: for each cell the distance in cells to the nearest water of its column, squared, and the row of that water
	std::vector column2(count, NONE);
	std::vector row(count, -1);
	line_transform line{m_side};
	for (int x = 0; x < m_side; ++x)
	{
		for (int z = 0; z < m_side; ++z)
			line.set(z, m_cells[index(x, z)].distance == 0.f ? 0.f : NONE);
		line.run();
		for (int z = 0; z < m_side; ++z)
		{
			column2[index(x, z)] = line.least(z);
			row[index(x, z)] = line.from(z);
		}
	}
	// along x: the nearest water of all the columns, the level taken from where it lies
	std::vector result(count, cell{m_reach, 0.f});
	for (int z = 0; z < m_side; ++z)
	{
		for (int x = 0; x < m_side; ++x)
			line.set(x, column2[index(x, z)]);
		line.run();
		for (int x = 0; x < m_side; ++x)
		{
			auto const column{line.from(x)};
			if (column < 0)
				continue;
			auto const distance{std::sqrt(line.least(x)) * m_cellsize};
			result[index(x, z)] = cell{std::min(distance, m_reach), m_cells[index(column, row[index(column, z)])].level};
		}
	}
	m_cells = std::move(result);
}

water_map::cell water_map::sample(glm::dvec2 const &Position) const
{
	auto const place{(Position - m_corner) / static_cast<double>(m_cellsize) - 0.5};
	auto const limit{static_cast<double>(m_side - 1)};
	if (false == ((place.x >= -0.5) && (place.y >= -0.5) && (place.x <= limit + 0.5) && (place.y <= limit + 0.5)))
		return cell{m_reach, 0.f};
	auto const clamped{glm::clamp(place, glm::dvec2{0.0}, glm::dvec2{limit})};
	auto const x0{std::min(static_cast<int>(clamped.x), m_side - 2)};
	auto const z0{std::min(static_cast<int>(clamped.y), m_side - 2)};
	auto const fx{static_cast<float>(clamped.x - x0)};
	auto const fz{static_cast<float>(clamped.y - z0)};
	auto const &a{m_cells[index(x0, z0)]};
	auto const &b{m_cells[index(x0 + 1, z0)]};
	auto const &c{m_cells[index(x0, z0 + 1)]};
	auto const &d{m_cells[index(x0 + 1, z0 + 1)]};
	auto const &nearest{m_cells[index(fx < 0.5f ? x0 : x0 + 1, fz < 0.5f ? z0 : z0 + 1)]};
	return cell{std::lerp(std::lerp(a.distance, b.distance, fx), std::lerp(c.distance, d.distance, fx), fz), nearest.level};
}

double water_map::offset(glm::dvec2 const &Position) const
{
	auto const centre{m_corner + glm::dvec2{0.5 * size()}};
	return std::max(std::abs(Position.x - centre.x), std::abs(Position.y - centre.y));
}
