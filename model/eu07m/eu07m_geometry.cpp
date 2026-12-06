/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"

#include "model/eu07m/eu07m_geometry.h"

#include <algorithm>
#include <span>

namespace eu07m {

std::vector<std::uint32_t> drawn_primitives(model const &Model) {
	std::vector<std::uint32_t> primitives;
	for (auto const &node : Model.nodes) {
		if (node.mesh < 0 || static_cast<std::size_t>(node.mesh) >= Model.meshes.size())
			continue;
		auto const &mesh{Model.meshes[node.mesh]};
		if (mesh.primitive_count == 0 || mesh.primitive_first >= Model.primitives.size())
			continue;
		if (Model.primitives[mesh.primitive_first].vertex_count > 0)
			primitives.push_back(mesh.primitive_first);
	}
	return primitives;
}

std::string_view not_streamable(model const &Model) {
	if (false == Model.skins.empty())
		return "it has skins";
	if (std::ranges::any_of(Model.components, [](component_record const &Record) { return Record.type == component::legacy_stars || Record.type == component::legacy_text; }))
		return "it has stars or texts";
	if (Model.bounds.size() != Model.nodes.size() + 1)
		return "it has no bounds of its nodes";
	return {};
}

primitive_geometry geometry_of(model const &Model, std::uint32_t const Primitive) {
	primitive_geometry geometry;
	if (Primitive >= Model.primitives.size())
		return geometry;
	auto const &primitive{Model.primitives[Primitive]};
	if (std::uint64_t{primitive.base_vertex} + primitive.vertex_count > Model.vertex_count() || Model.vertex_attributes.size() != Model.vertex_count())
		return geometry;
	auto const positions{std::span{Model.positions}.subspan(primitive.base_vertex, primitive.vertex_count)};
	auto const attributes{std::span{Model.vertex_attributes}.subspan(primitive.base_vertex, primitive.vertex_count)};
	geometry.positions.assign(positions.begin(), positions.end());
	geometry.vertex_attributes.assign(attributes.begin(), attributes.end());
	if (Model.vertex_userdata.size() == Model.vertex_count()) {
		auto const userdata{std::span{Model.vertex_userdata}.subspan(primitive.base_vertex, primitive.vertex_count)};
		geometry.vertex_userdata.assign(userdata.begin(), userdata.end());
	}
	if ((primitive.flags & primitive_flags::indexed) == 0)
		return geometry;
	if ((primitive.flags & primitive_flags::index32) != 0) {
		if (std::uint64_t{primitive.first_index} + primitive.index_count <= Model.indices32.size()) {
			auto const source{std::span{Model.indices32}.subspan(primitive.first_index, primitive.index_count)};
			geometry.indices.assign(source.begin(), source.end());
		}
	}
	else if (std::uint64_t{primitive.first_index} + primitive.index_count <= Model.indices16.size()) {
		auto const source{std::span{Model.indices16}.subspan(primitive.first_index, primitive.index_count)};
		geometry.indices.assign(source.begin(), source.end());
	}
	return geometry;
}

} // namespace eu07m
