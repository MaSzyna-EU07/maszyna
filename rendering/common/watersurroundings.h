/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include "environment/watermap.h"
#include "utilities/Classes.h"

namespace scene
{
class basic_region;
class shape_node;
} // namespace scene

namespace gfx
{

// the water of the scenery around the camera, as the fog over the water needs it (gfx.water.fog): keeps a water_map around the
// camera, made of what the scenery holds as water:
// - the shapes of the region drawn with a material of the water shaders (mat_water, mat_water_specgloss), opaque or translucent:
//   the water of the old sceneries and the bodies of water of the heightmap terrain; only their triangles which lie nearly flat
//   (not the slope of a weir);
// - the outlines of the bodies of water of the heightmap terrain themselves, whatever material they are given.
// the water of the models (a pond that is a part of an .e3d) isn't found.
// the map is made anew when the camera has gone a part of its size away from its middle, and when the water found around it
// changed (the editor, the terrain coming in), which is looked at every few seconds. without gfx.water.fog nothing is gathered
// and the map is empty
class water_surroundings
{
  public:
	// the one of the simulation
	static water_surroundings &instance();

	// once a frame of the simulation, with the region of the scenery and the camera (world space)
	void update(scene::basic_region *Region, glm::dvec3 const &Camera);
	// a scenery is being loaded or let go
	void clear();

	water_map const &map() const
	{
		return m_map;
	}
	// grows each time the map is made anew, so whoever copies it elsewhere knows when to
	std::uint32_t version() const
	{
		return m_version;
	}
	// line for the window of the weather: the water at a place, and what the map took
	std::string info(glm::dvec3 const &Position) const;

  private:
	// the triangles of the water around the middle of a map there
	void gather(scene::basic_region *Region, glm::dvec2 const &Centre, std::vector<water_map::triangle> &Water);
	void gather_shape(scene::shape_node const &Shape, glm::dvec2 const &Low, glm::dvec2 const &High, std::vector<water_map::triangle> &Water);
	void gather_terrain(glm::dvec2 const &Low, glm::dvec2 const &High, std::vector<water_map::triangle> &Water);
	// whether a material is drawn by one of the water shaders
	bool is_water(material_handle const Material);

	water_map m_map;
	bool m_built{false};
	std::uint32_t m_version{0};
	std::uint64_t m_signature{0}; // of the triangles the map is made of
	std::chrono::steady_clock::time_point m_checktime{}; // when the water around was looked at last
	double m_buildtime{0.0}; // what the last making of the map took, milliseconds
	std::size_t m_triangles{0};
	// what is known of the materials met; one whose shader isn't there yet is asked about again
	std::unordered_map<material_handle, bool> m_materials;
	// the triangles of a body of water of the heightmap terrain (indices of its outline), kept while the outline stays as it was
	struct body_triangles
	{
		std::uint64_t signature{0};
		std::vector<std::uint32_t> indices;
	};
	std::vector<body_triangles> m_bodies; // by the place of the body in the list of the terrain
};

} // namespace gfx
