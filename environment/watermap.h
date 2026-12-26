/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <vector>

#include <glm/glm.hpp>

// the water around a place seen from above: a square of cells, each with the distance to the nearest water and the level of that
// water. it tells the fog over the water (water_fog) where to lie: on the water itself, and how far from it over the banks.
// the map is made of the triangles of the water surfaces (build()), which whoever keeps it gathers from the scenery
// (gfx::water_surroundings). a cell is water when a triangle comes within half a cell of its middle, so a stream narrower than a
// cell is kept; the distances are those between the middles of the cells, exact but for that half a cell.
// nothing here knows of the scenery or of the renderers
class water_map
{
  public:
	// a piece of a water surface: x and z of the world, and its height
	struct triangle
	{
		glm::dvec2 a{0.0};
		glm::dvec2 b{0.0};
		glm::dvec2 c{0.0};
		float level{0.f};
	};
	struct cell
	{
		float distance{0.f}; // metres to the nearest water, 0 on it, no more than reach()
		float level{0.f}; // metres, the height of that water; 0 where there is none within the map
	};

	// Side: cells across the map, Cell: metres across a cell, Reach: the distance the cells are kept up to, metres
	explicit water_map(int const Side = 320, float const Cell = 8.f, float const Reach = 400.f);

	// the map around Centre (x and z of the world; moved to the lines between the cells) of the water given
	void build(glm::dvec2 const &Centre, std::vector<triangle> const &Water);
	// no water anywhere, the map left where it was
	void clear();

	// the water at a place: the distance between the cells around it, the level of the nearest of them. outside the map: none
	cell sample(glm::dvec2 const &Position) const;
	// how far a place is from the middle of the map, along the axis it is farther on, metres
	double offset(glm::dvec2 const &Position) const;

	int side() const
	{
		return m_side;
	}
	float cell_size() const
	{
		return m_cellsize;
	}
	float reach() const
	{
		return m_reach;
	}
	// metres across the map
	double size() const
	{
		return static_cast<double>(m_side) * static_cast<double>(m_cellsize);
	}
	// the corner of the map with the lowest x and z
	glm::dvec2 const &corner() const
	{
		return m_corner;
	}
	// how many of the cells are water
	int water_cells() const
	{
		return m_watercells;
	}
	// the cells: rows along x, one after another along z
	std::vector<cell> const &cells() const
	{
		return m_cells;
	}

  private:
	// marks the cells a triangle comes within half a cell of
	void stamp(triangle const &Triangle, std::vector<float> &Nearest);
	// the distances and the levels of all the cells from those marked
	void spread();
	std::size_t index(int const X, int const Z) const
	{
		return static_cast<std::size_t>(Z) * static_cast<std::size_t>(m_side) + static_cast<std::size_t>(X);
	}

	int m_side;
	float m_cellsize;
	float m_reach;
	glm::dvec2 m_corner{0.0};
	int m_watercells{0};
	std::vector<cell> m_cells;
};
