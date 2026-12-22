#include "stdafx.h"
#include "doctest.h"

#include "draw.h"
#include "drawing.h"
#include "engine.h"
#include "golden_text.h"
#include "model/Model3d.h"
#include "rendering/renderer.h"
#include "scene/scenenode.h"

#include <format>
#include <string>
#include <string_view>
#include <vector>

// the shape made of a submodel (scene/scenenode.cpp), its triangles listed or indexed. kept as it was before convert() was taken apart

namespace {

using test::number;

struct geometry
{
	gfx::vertex_array vertices;
	gfx::userdata_array userdata;
	gfx::index_array indices;
};

std::string converted(geometry Geometry, std::string const &Material, scene::shape_node Shape = {})
{
	TSubModel submodel;
	submodel.pName = "piece";
	submodel.f4Ambient = {0.1f, 0.2f, 0.3f, 1.f};
	submodel.f4Diffuse = {0.4f, 0.5f, 0.6f, 0.7f};
	submodel.f4Specular = {0.8f, 0.9f, 1.f, 0.25f};
	submodel.m_material = GfxRenderer->Fetch_Material(Material);
	if (false == Geometry.vertices.empty())
	{
		auto const bank{GfxRenderer->Create_Bank()};
		submodel.m_geometry.handle = Geometry.indices.empty() ? GfxRenderer->Insert(Geometry.vertices, Geometry.userdata, bank, GL_TRIANGLES) :
		                                                        GfxRenderer->Insert(Geometry.indices, Geometry.vertices, Geometry.userdata, bank, GL_TRIANGLES);
	}
	auto const *made{&Shape.convert(&submodel)};
	auto const &data{Shape.data()};
	auto text{std::format("  {}{} of {}{}, range {} {}, centre {} {} {}, radius {}, colours", made == &Shape ? "" : "another ", Shape.Name(), GfxRenderer->Material(data.material)->GetName(),
	                      data.translucent ? ", seen through" : "", number(data.rangesquared_min), number(data.rangesquared_max), number(data.area.center.x), number(data.area.center.y), number(data.area.center.z),
	                      number(data.area.radius))};
	for (auto const &colour : {data.lighting.diffuse, data.lighting.ambient, data.lighting.specular})
	{
		text += std::format(" ({} {} {} {})", number(colour.r), number(colour.g), number(colour.b), number(colour.a));
	}
	text += "\n";
	for (auto const &vertex : data.vertices)
	{
		text += std::format("    ({} {} {}) ({} {} {}) ({} {})\n", number(vertex.position.x), number(vertex.position.y), number(vertex.position.z), number(vertex.normal.x), number(vertex.normal.y),
		                    number(vertex.normal.z), number(vertex.texture.x), number(vertex.texture.y));
	}
	for (auto const &entry : data.userdata)
	{
		text += std::format("    data {} {} {} {}\n", number(entry.data.x), number(entry.data.y), number(entry.data.z), number(entry.data.w));
	}
	return text;
}

// some triangles next to one another, the vertices of which come one after another; the third of the Flat one lies on the first
geometry triangles(test::Draw &Draw, int const Count, int const Flat, bool const Userdata)
{
	geometry result;
	for (auto index{0}; index < 3 * Count; ++index)
	{
		auto const x{static_cast<float>(10 * (index / 3))};
		glm::vec3 const place{x + (index % 3 == 1 ? 5.f : 0.f), static_cast<float>(Draw.between(-2.0, 2.0)), index % 3 == 2 ? 7.f : 0.f};
		auto const &position{index == 3 * Flat + 2 ? result.vertices[static_cast<std::size_t>(index) - 2].position : place};
		result.vertices.emplace_back(position, glm::vec3{0.25f, 1.f, -0.5f}, glm::vec2{static_cast<float>(Draw.between(-1.0, 1.0)), 0.5f});
		if (Userdata)
		{
			result.userdata.emplace_back().data = glm::vec4{static_cast<float>(index), 0.5f, 0.f, 1.f};
		}
	}
	return result;
}

geometry indexed(geometry Geometry, gfx::index_array Indices)
{
	Geometry.indices = std::move(Indices);
	return Geometry;
}

} // namespace

TEST_CASE("shape node: made of a submodel")
{
	test::reset_engine();
	test::start_drawing();
	test::Draw draw{31U};
	std::string text{"no geometry\n" + converted({}, "stone") + converted({}, "glass")};
	for (auto const userdata : {false, true})
	{
		text += std::format("listed{}\n", userdata ? ", with data" : "");
		for (auto const flat : {-1, 0, 1})
		{
			text += converted(triangles(draw, 3, flat, userdata), "stone");
		}
		text += "indexed, a flat one too\n" + converted(indexed(triangles(draw, 2, 1, userdata), {5, 4, 3, 0, 1, 2, 0, 2, 4}), "glass");
	}
	text += "all flat\n" + converted(triangles(draw, 1, 0, true), "stone");
	auto cut{triangles(draw, 2, -1, true)};
	cut.vertices.pop_back();
	cut.userdata.pop_back();
	text += "with a triangle cut short\n" + converted(cut, "stone");
	// a shape which was something already
	scene::shape_node used;
	used.make_terrain(null_handle, {world_vertex{{100.0, 0.0, 0.0}, {}, {}}, world_vertex{{200.0, 0.0, 0.0}, {}, {}}, world_vertex{{150.0, 0.0, 90.0}, {}, {}}}, glm::dvec3{0.0});
	text += "put into another shape\n" + converted(triangles(draw, 1, -1, false), "stone", used);
	for (auto run{0}; run < test::runs(4, 3000); ++run)
	{
		auto const count{1 + draw.below(6)};
		auto const flat{draw.below(2 * count)};
		auto const userdata{draw.one_in(2)};
		auto some{triangles(draw, count, flat, userdata)};
		if (draw.one_in(2))
		{
			for (auto index{3 * (1 + draw.below(5))}; index > 0; --index)
			{
				some.indices.push_back(static_cast<gfx::basic_index>(draw.below(3 * count)));
			}
		}
		text += std::format("random {}\n{}", run, converted(some, draw.one_in(3) ? "glass" : "stone"));
	}
	test::check_golden_text("shape_converted", text);
}
