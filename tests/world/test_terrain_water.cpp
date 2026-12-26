#include "stdafx.h"
#include "doctest.h"

#include "engine.h"
#include "editor/editorTerrainStreamer.hpp"
#include "rendering/nullrenderer.h"
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "tracks.h"

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <memory>
#include <string>
#include <utility>
#include <vector>

// the water of the heightmap terrain (editor/editorTerrainStreamer.hpp) put into the sections of the scene

namespace {

// the renderers which draw keep their materials in a std::vector (model/material.h), so a new material may move all the others.
// here each new one does: what a pointer taken before points to is left without its name, as a material moved from is, and is kept so
// that looking at it is no error of the test itself
class MovingMaterials : public null_renderer
{
  public:
	material_handle Fetch_Material(std::string const &Filename, bool const) override
	{
		auto const known{std::ranges::find(m_names, Filename)};
		auto const place{std::distance(m_names.begin(), known)};
		if (known == m_names.end())
		{
			m_names.push_back(Filename);
			move_materials();
		}
		return static_cast<material_handle>(place + 1);
	}
	IMaterial const *Material(material_handle const Material) const override
	{
		return Material > 0 && static_cast<std::size_t>(Material) <= m_materials.size() ? m_materials[static_cast<std::size_t>(Material) - 1].get() : &m_none;
	}

  private:
	void move_materials()
	{
		for (auto &material : m_materials)
		{
			material->name.clear();
			m_left.push_back(std::move(material));
		}
		m_materials.clear();
		for (auto const &name : m_names)
			m_materials.emplace_back(std::make_unique<opengl_material>())->name = name;
	}

	std::vector<std::string> m_names;
	std::vector<std::unique_ptr<opengl_material>> m_materials;
	std::vector<std::unique_ptr<opengl_material>> m_left;
	opengl_material m_none;
};

// the scene and the renderer of the game for the life of the object
class Scene
{
  public:
	Scene()
	{
		test::reset_engine();
		GfxRenderer = std::make_unique<MovingMaterials>();
		simulation::Region = &region;
	}
	~Scene()
	{
		simulation::Region = nullptr;
		GfxRenderer.reset();
	}
	Scene(Scene const &) = delete;
	Scene &operator=(Scene const &) = delete;

	scene::basic_region region;
};

glm::dvec3 const middle{100.0, 0.0, 100.0};

heightmap::water_body pond(std::string_view const Material)
{
	heightmap::water_body body;
	body.name = "pond";
	body.material = Material;
	body.size = 8.f;
	body.outline = {{90.0, 90.0}, {110.0, 90.0}, {110.0, 110.0}, {90.0, 110.0}};
	return body;
}

// how many shapes the pond of the Material gives the cell it's in, as translucent ones, and its section, as opaque ones. the section
// has a track in it whose geometry isn't made yet
std::pair<std::size_t, std::size_t> shapes_of_pond(std::string const &Material)
{
	Scene scene;
	test::Railway railway;
	auto &track{railway.add("track")};
	track.location(middle);
	scene.region.insert(&track);
	terrain_streamer streamer;
	streamer.open("no such terrain");
	streamer.water({pond(Material)});
	streamer.update(middle);
	auto &section{scene.region.section(middle)};
	std::pair const shapes{section.cell(middle).m_shapestranslucent.size(), section.m_shapes.size()};
	// the material of the track came with its geometry
	CHECK(GfxRenderer->Material(2)->GetName() == "track track");
	streamer.close();
	return shapes;
}

} // namespace

TEST_CASE("terrain water: translucent water is told so though the geometry of its section brings new materials")
{
	auto const [translucent, opaque]{shapes_of_pond("glass water")};
	CHECK(translucent == 1);
	CHECK(opaque == 0);
}

TEST_CASE("terrain water: opaque water goes with the shapes of its section")
{
	auto const [translucent, opaque]{shapes_of_pond("water")};
	CHECK(translucent == 0);
	CHECK(opaque == 1);
}
