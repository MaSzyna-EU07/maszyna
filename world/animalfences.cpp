/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/animalfences.h"

#include <algorithm>
#include <cstdint>
#include <vector>

#include <glm/gtc/type_ptr.hpp>

#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "rendering/renderer.h"
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "world/worldgeometry.h"

namespace animal_fences {

namespace {

// the fences are looked for among the instances placed this near to the start of the way [m]: the longest models of a fence are 200 m,
// some of them placed by their end
constexpr float search{250.f};

// the corners of a box, a bit for each axis, as the triangles of its sides
constexpr std::array<std::array<std::uint8_t, 3>, 12> sides{{{0, 1, 3}, {0, 3, 2}, {4, 5, 7}, {4, 7, 6}, {0, 1, 5}, {0, 5, 4}, {2, 3, 7}, {2, 7, 6}, {0, 2, 6}, {0, 6, 4}, {1, 3, 7}, {1, 7, 5}}};

// the way, and the instance looked through
struct Look {
	std::span<glm::dvec2 const> way;
	glm::dvec3 location{0.0};
	glm::mat4 placed{1.f}; // the turn and the scale of the instance
};

// a submodel of the instance seen from above: where its origin is and where its axes point. one for all of its points, which may be
// a hundred thousand: the plan is as good as flat over the length of a fence
struct Seen {
	glm::dvec2 origin{0.0};
	std::array<glm::dvec2, 3> axes;

	Seen(Look const &Fence, glm::mat4 const &Model) {
		auto const matrix{Fence.placed * Model};
		auto const place{world_geometry::plan_point(Fence.location + glm::dvec3{matrix[3]})};
		origin = {place.x, place.z};
		for (int i = 0; i < 3; ++i) {
			auto const axis{world_geometry::plan_vector(glm::dvec3{matrix[i]})};
			axes[i] = {axis.x, axis.z};
		}
	}
	glm::dvec2 Above(glm::vec3 const &Point) const {
		return origin + axes[0] * static_cast<double>(Point.x) + axes[1] * static_cast<double>(Point.y) + axes[2] * static_cast<double>(Point.z);
	}
};

bool submodel_in_the_way(TSubModel const &Submodel, Look const &Fence) {
	if (Submodel.m_geometry.handle == null_handle) {
		return false;
	}
	float4x4 matrix;
	Submodel.ParentMatrix(&matrix);
	Seen const seen{Fence, glm::make_mat4(matrix.readArray())};
	auto const blocks{[&Fence, &seen](glm::vec3 const &A, glm::vec3 const &B, glm::vec3 const &C) {
		return InTheWay(Fence.way, {seen.Above(A), seen.Above(B), seen.Above(C)});
	}};
	if (Submodel.m_nodebounds != nullptr) {
		// a submodel of a streamed model, whose vertices may not be there: the box it's in
		auto const &bounds{*Submodel.m_nodebounds};
		auto const corner{[&bounds](std::uint8_t const Index) { return glm::vec3{bounds[Index & 1].x, bounds[(Index >> 1) & 1].y, bounds[(Index >> 2) & 1].z}; }};
		return std::ranges::any_of(sides, [&blocks, &corner](auto const &Side) { return blocks(corner(Side[0]), corner(Side[1]), corner(Side[2])); });
	}
	auto const &vertices{GfxRenderer->Vertices(Submodel.m_geometry.handle)};
	auto const &indices{GfxRenderer->Indices(Submodel.m_geometry.handle)};
	auto const count{indices.empty() ? vertices.size() : indices.size()};
	auto const vertex{[&vertices, &indices](std::size_t const Index) -> glm::vec3 const & { return vertices[indices.empty() ? Index : indices[Index]].position; }};
	for (std::size_t i = 0; i + 2 < count; i += 3) {
		if (blocks(vertex(i), vertex(i + 1), vertex(i + 2))) {
			return true;
		}
	}
	return false;
}

bool model_in_the_way(TAnimModel &Instance, std::span<glm::dvec2 const> const Way) {
	Look const fence{Way, Instance.location(), Instance.rotation_scale()};
	std::vector<TSubModel *> left{Instance.Model()->GetSMRoot()};
	while (false == left.empty()) {
		auto *submodel{left.back()};
		left.pop_back();
		if (submodel == nullptr) {
			continue;
		}
		if (submodel_in_the_way(*submodel, fence)) {
			return true;
		}
		left.emplace_back(submodel->NextGet());
		left.emplace_back(submodel->ChildGet());
	}
	return false;
}

// the way, and the circle about its start it stays in
struct Path {
	std::vector<glm::dvec2> points;
	glm::dvec3 start{0.0}; // in the world
	double length{0.0};
};

std::string find_in_cell(scene::basic_cell const &Cell, Path const &Way) {
	if (glm::distance(Cell.m_area.center, Way.start) > Cell.m_area.radius + search) {
		return {};
	}
	for (auto const *instances : {&Cell.m_instancesopaque, &Cell.m_instancetranslucent}) {
		for (auto *instance : *instances) {
			if (instance == nullptr || instance->Model() == nullptr || glm::distance(instance->location(), Way.start) > Way.length + instance->radius() + Halfroom) {
				continue;
			}
			if (auto const name{instance->Model()->NameGet()}; IsFence(name) && model_in_the_way(*instance, Way.points)) {
				return name;
			}
		}
	}
	return {};
}

} // namespace

std::string Find(std::span<glm::dvec3 const> const Way) {
	if (Way.size() < 2 || simulation::Region == nullptr || GfxRenderer == nullptr) {
		return {};
	}
	Path way;
	way.start = world_geometry::plan_world_point(Way.front());
	way.points.reserve(Way.size());
	for (auto const &point : Way) {
		way.points.emplace_back(point.x, point.z);
		way.length = std::max(way.length, glm::distance(point, Way.front()));
	}
	for (auto const *section : simulation::Region->sections(way.start, search)) {
		for (auto const &cell : section->m_cells) {
			if (auto found{find_in_cell(cell, way)}; false == found.empty()) {
				return found;
			}
		}
	}
	return {};
}

} // namespace animal_fences
