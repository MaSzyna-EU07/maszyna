/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"

#include "model/eu07m/eu07m_build.h"
#include "model/eu07m/eu07m_store.h"

#include <glm/gtc/quaternion.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <numbers>
#include <numeric>
#include <optional>
#include <unordered_map>

namespace eu07m {

namespace {

constexpr float snorm16_scale{32767.f};
constexpr float minimum_length{1e-12f};

glm::vec3 perpendicular(glm::vec3 const &Normal) {
	// the axis least along the normal gives the steadiest cross product
	auto const absolute{glm::abs(Normal)};
	glm::vec3 axis{1.f, 0.f, 0.f};
	if (absolute.y < absolute.x && absolute.y <= absolute.z)
		axis = {0.f, 1.f, 0.f};
	else if (absolute.z < absolute.x && absolute.z < absolute.y)
		axis = {0.f, 0.f, 1.f};
	return glm::normalize(glm::cross(axis, Normal));
}

std::int16_t pack_snorm16(float const Value) {
	return static_cast<std::int16_t>(std::lround(std::clamp(Value, -1.f, 1.f) * snorm16_scale));
}

glm::mat4 compose(node_record const &Node) {
	glm::quat const rotation{Node.rotation[3], Node.rotation[0], Node.rotation[1], Node.rotation[2]};
	auto transform{glm::mat4_cast(glm::normalize(rotation))};
	transform[0] *= Node.scale[0];
	transform[1] *= Node.scale[1];
	transform[2] *= Node.scale[2];
	transform[3] = glm::vec4{Node.translation[0], Node.translation[1], Node.translation[2], 1.f};
	return transform;
}

std::unordered_map<std::uint32_t, std::size_t> matrix_lookup(model const &Model) {
	std::unordered_map<std::uint32_t, std::size_t> lookup;
	for (std::size_t idx = 0; idx < Model.transforms.size(); ++idx)
		lookup.try_emplace(Model.transforms[idx].node, idx);
	return lookup;
}

glm::mat4 node_transform(model const &Model, std::uint32_t const Node, std::unordered_map<std::uint32_t, std::size_t> const &Matrices) {
	auto const &node{Model.nodes[Node]};
	if ((node.flags & node_flags::matrix) != 0) {
		if (auto const lookup{Matrices.find(Node)}; lookup != Matrices.end())
			return glm::make_mat4(Model.transforms[lookup->second].matrix.data());
	}
	return compose(node);
}

std::string lowercase(std::string_view const Text) {
	std::string result{Text};
	for (auto &character : result) {
		if (character >= 'A' && character <= 'Z')
			character = static_cast<char>(character - 'A' + 'a');
	}
	return result;
}

struct box {
	glm::vec3 min{std::numeric_limits<float>::max()};
	glm::vec3 max{std::numeric_limits<float>::lowest()};
	bool empty() const {
		return min.x > max.x;
	}
	void add(glm::vec3 const &Point) {
		min = glm::min(min, Point);
		max = glm::max(max, Point);
	}
	glm::vec3 centre() const {
		return empty() ? glm::vec3{0.f} : (min + max) * 0.5f;
	}
};

glm::vec3 to_vec3(position const &Position) {
	return {Position[0], Position[1], Position[2]};
}

// the sphere around the centre of the box of the vertices, reaching the farthest of them
std::array<float, 4> sphere_of(model const &Model, std::size_t const First, std::size_t const Count, box &Box) {
	for (auto idx = First; idx < First + Count; ++idx)
		Box.add(to_vec3(Model.positions[idx]));
	auto const centre{Box.centre()};
	float radius{0.f};
	for (auto idx = First; idx < First + Count; ++idx)
		radius = std::max(radius, glm::length(to_vec3(Model.positions[idx]) - centre));
	return {centre.x, centre.y, centre.z, radius};
}

bounds_record to_bounds(box const &Box, float const Radius) {
	bounds_record bounds;
	if (Box.empty())
		return bounds;
	auto const centre{Box.centre()};
	bounds.min = {Box.min.x, Box.min.y, Box.min.z};
	bounds.max = {Box.max.x, Box.max.y, Box.max.z};
	bounds.sphere = {centre.x, centre.y, centre.z, Radius};
	return bounds;
}

} // namespace

std::array<std::int16_t, 4> encode_qtangent(tangent_frame const &Frame) {
	auto const normal{glm::dot(Frame.normal, Frame.normal) > minimum_length ? glm::normalize(Frame.normal) : glm::vec3{0.f, 0.f, 1.f}};
	auto tangent{Frame.tangent - normal * glm::dot(normal, Frame.tangent)};
	tangent = glm::dot(tangent, tangent) > minimum_length ? glm::normalize(tangent) : perpendicular(normal);
	auto const bitangent{glm::cross(normal, tangent)};
	auto rotation{glm::normalize(glm::quat_cast(glm::mat3{tangent, bitangent, normal}))};
	if (rotation.w < 0.f)
		rotation = -rotation;
	// w keeps its sign through the packing, the sign of the bitangent rides on it
	if (constexpr float bias{1.f / snorm16_scale}; rotation.w < bias) {
		auto const scale{std::sqrt(1.f - bias * bias) / std::max(glm::length(glm::vec3{rotation.x, rotation.y, rotation.z}), minimum_length)};
		rotation = glm::quat{bias, rotation.x * scale, rotation.y * scale, rotation.z * scale};
	}
	if (Frame.handedness < 0.f)
		rotation = -rotation;
	return {pack_snorm16(rotation.x), pack_snorm16(rotation.y), pack_snorm16(rotation.z), pack_snorm16(rotation.w)};
}

packed_rotation encode_rotation(std::array<float, 4> const &Quaternion) {
	auto quaternion{Quaternion};
	auto const length{std::sqrt(quaternion[0] * quaternion[0] + quaternion[1] * quaternion[1] + quaternion[2] * quaternion[2] + quaternion[3] * quaternion[3])};
	if (false == std::isfinite(length) || length <= 0.f)
		return {};
	std::size_t largest{0};
	for (std::size_t idx = 0; idx < 4; ++idx) {
		quaternion[idx] /= length;
		if (std::abs(quaternion[idx]) > std::abs(quaternion[largest]))
			largest = idx;
	}
	auto const sign{quaternion[largest] < 0.f ? -1.f : 1.f};
	packed_rotation packed;
	packed.largest = static_cast<std::uint16_t>(largest);
	std::size_t slot{0};
	for (std::size_t idx = 0; idx < 4; ++idx) {
		if (idx == largest)
			continue;
		// the other components lie within +-1/sqrt(2)
		auto const scaled{std::clamp(sign * quaternion[idx] * std::numbers::sqrt2_v<float>, -1.f, 1.f)};
		packed.components[slot] = static_cast<std::int16_t>(std::lround(scaled * 32767.f));
		++slot;
	}
	return packed;
}

std::array<float, 4> decode_rotation(packed_rotation const &Packed) {
	std::array<float, 4> quaternion{0.f, 0.f, 0.f, 1.f};
	auto const largest{static_cast<std::size_t>(std::min<std::uint16_t>(Packed.largest, 3))};
	auto sum{0.f};
	std::size_t slot{0};
	for (std::size_t idx = 0; idx < 4; ++idx) {
		if (idx == largest)
			continue;
		quaternion[idx] = static_cast<float>(Packed.components[slot]) / 32767.f / std::numbers::sqrt2_v<float>;
		++slot;
		sum += quaternion[idx] * quaternion[idx];
	}
	quaternion[largest] = std::sqrt(std::max(0.f, 1.f - sum));
	return quaternion;
}

tangent_frame decode_qtangent(std::array<std::int16_t, 4> const &Packed) {
	// the first and the third column of the rotation matrix of the quaternion, which 2 / |q|^2 makes unit without a square root:
	// what glm::mat3_cast(glm::normalize(q)) gives, for the two columns needed, at a part of the cost (this runs for every vertex)
	auto const x{Packed[0] / snorm16_scale};
	auto const y{Packed[1] / snorm16_scale};
	auto const z{Packed[2] / snorm16_scale};
	auto const w{Packed[3] / snorm16_scale};
	tangent_frame frame;
	frame.handedness = w < 0.f ? -1.f : 1.f;
	auto const norm{x * x + y * y + z * z + w * w};
	if (norm < 1e-12f)
		return frame;
	auto const s{2.f / norm};
	frame.tangent = {1.f - s * (y * y + z * z), s * (x * y + w * z), s * (x * z - w * y)};
	frame.normal = {s * (x * z + w * y), s * (y * z - w * x), 1.f - s * (x * x + y * y)};
	return frame;
}

glm::mat4 local_transform(model const &Model, std::uint32_t const Node) {
	return node_transform(Model, Node, matrix_lookup(Model));
}

std::vector<glm::mat4> local_transforms(model const &Model) {
	auto const matrices{matrix_lookup(Model)};
	std::vector<glm::mat4> transforms(Model.nodes.size());
	for (std::uint32_t idx = 0; idx < Model.nodes.size(); ++idx)
		transforms[idx] = node_transform(Model, idx, matrices);
	return transforms;
}

std::vector<glm::mat4> model_transforms(model const &Model) {
	auto const matrices{matrix_lookup(Model)};
	std::vector<glm::mat4> transforms(Model.nodes.size());
	for (std::uint32_t idx = 0; idx < Model.nodes.size(); ++idx) {
		auto const local{node_transform(Model, idx, matrices)};
		auto const parent{Model.nodes[idx].parent};
		transforms[idx] = (parent >= 0 && parent < static_cast<std::int64_t>(idx)) ? transforms[parent] * local : local;
	}
	return transforms;
}

bool set_transform(node_record &Node, glm::mat4 const &Matrix, float const Tolerance) {
	glm::vec3 scale{glm::length(glm::vec3{Matrix[0]}), glm::length(glm::vec3{Matrix[1]}), glm::length(glm::vec3{Matrix[2]})};
	glm::mat3 rotation{1.f};
	if (scale.x > minimum_length && scale.y > minimum_length && scale.z > minimum_length) {
		rotation = glm::mat3{glm::vec3{Matrix[0]} / scale.x, glm::vec3{Matrix[1]} / scale.y, glm::vec3{Matrix[2]} / scale.z};
		// a mirror goes into the scale, the rotation stays proper
		if (glm::determinant(rotation) < 0.f) {
			scale.x = -scale.x;
			rotation[0] = -rotation[0];
		}
	}
	auto const quaternion{glm::normalize(glm::quat_cast(rotation))};
	Node.translation = {Matrix[3].x, Matrix[3].y, Matrix[3].z};
	Node.rotation = {quaternion.x, quaternion.y, quaternion.z, quaternion.w};
	Node.scale = {scale.x, scale.y, scale.z};
	auto const composed{compose(Node)};
	for (int column = 0; column < 4; ++column) {
		for (int row = 0; row < 4; ++row) {
			auto const original{Matrix[column][row]};
			if (std::abs(composed[column][row] - original) > Tolerance * std::max(1.f, std::abs(original)))
				return false;
		}
	}
	return true;
}

void build_name_index(model &Model) {
	Model.name_index.clear();
	for (std::uint32_t idx = 0; idx < Model.nodes.size(); ++idx) {
		if (auto const name{Model.nodes[idx].name}; name != no_index && name < Model.strings.size())
			Model.name_index.push_back({hash_name(Model.strings[name]), idx, 0});
	}
	std::ranges::sort(Model.name_index, [](name_index_record const &Left, name_index_record const &Right) { return Left.hash != Right.hash ? Left.hash < Right.hash : Left.node < Right.node; });
}

std::vector<std::uint32_t> find_nodes(model const &Model, std::string_view const Name) {
	auto const key{lowercase(Name)};
	std::vector<std::uint32_t> found;
	auto const matches{[&Model, &key](std::uint32_t const Node) { return lowercase(Model.string(Model.nodes[Node].name)) == key; }};
	if (Model.name_index.empty()) {
		for (std::uint32_t idx = 0; idx < Model.nodes.size(); ++idx) {
			if (Model.nodes[idx].name != no_index && matches(idx))
				found.push_back(idx);
		}
		return found;
	}
	auto const hash{hash_name(Name)};
	auto const range{std::ranges::equal_range(Model.name_index, hash, {}, &name_index_record::hash)};
	for (auto const &entry : range) {
		if (matches(entry.node))
			found.push_back(entry.node);
	}
	return found;
}

void compute_bounds(model &Model) {
	std::vector<box> boxes(Model.nodes.size());
	std::vector radii(Model.nodes.size(), 0.f);
	for (auto &primitive : Model.primitives) {
		if (primitive.node >= Model.nodes.size() || primitive.vertex_count == 0)
			continue;
		box own;
		primitive.sphere = sphere_of(Model, primitive.base_vertex, primitive.vertex_count, own);
		auto &nodebox{boxes[primitive.node]};
		nodebox.add(own.min);
		nodebox.add(own.max);
	}
	// the radius of the node around the centre of its box, from all its vertices
	for (auto const &primitive : Model.primitives) {
		if (primitive.node >= Model.nodes.size() || primitive.vertex_count == 0)
			continue;
		auto const centre{boxes[primitive.node].centre()};
		auto &radius{radii[primitive.node]};
		for (auto idx = std::size_t{primitive.base_vertex}; idx < std::size_t{primitive.base_vertex} + primitive.vertex_count; ++idx)
			radius = std::max(radius, glm::length(to_vec3(Model.positions[idx]) - centre));
	}
	Model.bounds.clear();
	Model.bounds.reserve(Model.nodes.size() + 1);
	auto const transforms{model_transforms(Model)};
	box whole;
	for (std::size_t idx = 0; idx < Model.nodes.size(); ++idx) {
		Model.bounds.push_back(to_bounds(boxes[idx], radii[idx]));
		if (boxes[idx].empty())
			continue;
		for (int corner = 0; corner < 8; ++corner) {
			glm::vec3 const point{(corner & 1) ? boxes[idx].max.x : boxes[idx].min.x, (corner & 2) ? boxes[idx].max.y : boxes[idx].min.y, (corner & 4) ? boxes[idx].max.z : boxes[idx].min.z};
			whole.add(glm::vec3{transforms[idx] * glm::vec4{point, 1.f}});
		}
	}
	Model.bounds.push_back(to_bounds(whole, whole.empty() ? 0.f : glm::length(whole.max - whole.centre())));
}

namespace {

// how the indices of the nodes change: after a node put in at At, those from At on move one place on; after the node At taken
// out, those after it move one place back and At itself is gone
struct node_shift {
	std::uint32_t at{0};
	bool removal{false};

	void operator()(std::uint32_t &Node) const {
		if (Node == no_index)
			return;
		if (false == removal) {
			if (Node >= at)
				++Node;
			return;
		}
		if (Node == at)
			Node = no_index;
		else if (Node > at)
			--Node;
	}
};

template <typename Type_> bool read_at(std::span<std::byte const> const Data, std::size_t const Offset, Type_ &Value) {
	if (Offset + sizeof(Type_) > Data.size())
		return false;
	std::memcpy(&Value, Data.data() + Offset, sizeof(Type_));
	return true;
}

template <typename Type_> void write_at(std::span<std::byte> const Data, std::size_t const Offset, Type_ const &Value) {
	std::memcpy(Data.data() + Offset, &Value, sizeof(Type_));
}

// Count indices from Offset of the data, each given to Visit, which may change it
template <typename Visit_> void visit_index_list(std::span<std::byte> const Data, std::size_t const Offset, std::size_t const Count, Visit_ const &Visit) {
	for (std::size_t idx = 0; idx < Count; ++idx) {
		auto const offset{Offset + idx * sizeof(std::uint32_t)};
		std::uint32_t index{0};
		if (false == read_at(Data, offset, index))
			return;
		Visit(index);
		write_at(Data, offset, index);
	}
}

// the values of the properties of the type (a node, a component), each given to Visit, which may change it
template <typename Visit_> void visit_properties(std::span<std::byte> const Data, payload::value_type const Type, Visit_ const &Visit) {
	std::uint32_t count{0};
	if (false == read_at(Data, 0, count))
		return;
	for (std::uint32_t idx = 0; idx < count; ++idx) {
		auto const offset{sizeof(std::uint32_t) + idx * sizeof(payload::property)};
		payload::property property;
		if (false == read_at(Data, offset, property))
			return;
		if (property.type != Type)
			continue;
		Visit(property.value[0]);
		write_at(Data, offset, property);
	}
}

template <typename Visit_> void visit_spring(std::span<std::byte> const Data, Visit_ const &Visit) {
	payload::spring spring;
	if (false == read_at(Data, 0, spring))
		return;
	Visit(spring.anchor_a);
	Visit(spring.anchor_b);
	write_at(Data, 0, spring);
}

template <typename Visit_> void visit_chain(std::span<std::byte> const Data, Visit_ const &Visit) {
	if (payload::chain chain; read_at(Data, 0, chain))
		visit_index_list(Data, sizeof(chain), chain.joint_count, Visit);
}

template <typename Visit_> void visit_variants(std::span<std::byte> const Data, Visit_ const &Visit) {
	payload::variants variants;
	if (false == read_at(Data, 0, variants))
		return;
	std::size_t listsize{0};
	for (std::uint32_t idx = 0; idx < variants.state_count; ++idx) {
		if (payload::variant_state state; read_at(Data, sizeof(variants) + idx * sizeof(state), state))
			listsize = std::max<std::size_t>(listsize, std::size_t{state.node_first} + state.node_count);
	}
	visit_index_list(Data, sizeof(variants) + variants.state_count * sizeof(payload::variant_state), listsize, Visit);
}

template <typename Visit_> void visit_light_slot(std::span<std::byte> const Data, Visit_ const &Visit) {
	if (payload::light_slot slot; read_at(Data, 0, slot))
		visit_index_list(Data, sizeof(slot), std::size_t{slot.on_count} + slot.off_count, Visit);
}

// the data of the component, none when it runs past the data of the model
std::span<std::byte> payload_of(model &Model, component_record const &Record) {
	if (std::size_t{Record.data_offset} + Record.data_size > Model.component_data.size())
		return {};
	return {Model.component_data.data() + Record.data_offset, Record.data_size};
}

// the nodes in the data of the component, each given to Visit, which may change it
template <typename Visit_> void visit_payload_nodes(model &Model, component_record const &Record, Visit_ const &Visit) {
	auto const data{payload_of(Model, Record)};
	switch (Record.type) {
		case component::properties: visit_properties(data, payload::value_type::node, Visit); break;
		case component::spring: visit_spring(data, Visit); break;
		case component::chain: visit_chain(data, Visit); break;
		case component::variants: visit_variants(data, Visit); break;
		case component::light_slot: visit_light_slot(data, Visit); break;
		default: break;
	}
}

// the light sources of a light slot
template <typename Visit_> void visit_slot_lights(std::span<std::byte> const Data, Visit_ const &Visit) {
	if (payload::light_slot slot; read_at(Data, 0, slot))
		visit_index_list(Data, sizeof(slot) + (std::size_t{slot.on_count} + slot.off_count) * sizeof(std::uint32_t), slot.light_count, Visit);
}

// the sockets of the two ends of a spring
template <typename Visit_> void visit_spring_sockets(std::span<std::byte> const Data, Visit_ const &Visit) {
	payload::spring spring;
	if (false == read_at(Data, 0, spring))
		return;
	Visit(spring.socket_a);
	Visit(spring.socket_b);
	write_at(Data, 0, spring);
}

// the sockets of the two ends of a chain
template <typename Visit_> void visit_chain_ends(std::span<std::byte> const Data, Visit_ const &Visit) {
	payload::chain chain;
	if (false == read_at(Data, 0, chain))
		return;
	Visit(chain.end_a);
	Visit(chain.end_b);
	write_at(Data, 0, chain);
}

// the socket a model reference is put in at
template <typename Visit_> void visit_reference_socket(std::span<std::byte> const Data, Visit_ const &Visit) {
	payload::model_reference reference;
	if (false == read_at(Data, 0, reference))
		return;
	Visit(reference.socket);
	write_at(Data, 0, reference);
}

// the targets of the bindings of a channel, those of the clips aside
template <typename Visit_> void visit_channel_targets(std::span<std::byte> const Data, Visit_ const &Visit) {
	payload::channel channel;
	if (false == read_at(Data, 0, channel))
		return;
	for (std::uint16_t idx = 0; idx < channel.binding_count; ++idx) {
		auto const offset{sizeof(channel) + idx * sizeof(payload::channel_binding)};
		payload::channel_binding binding;
		if (false == read_at(Data, offset, binding))
			return;
		if (binding.kind == payload::binding_kind::clip)
			continue;
		Visit(binding.target);
		write_at(Data, offset, binding);
	}
}

// the components the data of the component points at, each given to Visit, which may change it: the targets of the bindings of a
// channel other than clips, the light sources of a light slot, the sockets of a spring, of the ends of a chain and of a model
// reference, and the properties whose value is a component. no_index (none) is given too
template <typename Visit_> void visit_payload_components(model &Model, component_record const &Record, Visit_ const &Visit) {
	auto const data{payload_of(Model, Record)};
	switch (Record.type) {
		case component::light_slot: visit_slot_lights(data, Visit); break;
		case component::channel: visit_channel_targets(data, Visit); break;
		case component::spring: visit_spring_sockets(data, Visit); break;
		case component::chain: visit_chain_ends(data, Visit); break;
		case component::model_reference: visit_reference_socket(data, Visit); break;
		case component::properties: visit_properties(data, payload::value_type::component, Visit); break;
		default: break;
	}
}

// each place but the tree itself where the model points at a node, given to Visit, which may change it: the transforms, the
// primitives, the joints of the skins, the tracks of the clips, the targets of the components and the nodes in their data. the
// roots of the skins are signed, the callers see to them
template <typename Visit_> void visit_node_references(model &Model, Visit_ const &Visit) {
	for (auto &transform : Model.transforms)
		Visit(transform.node);
	for (auto &primitive : Model.primitives)
		Visit(primitive.node);
	for (auto &joint : Model.skin_joints)
		Visit(joint.node);
	for (auto &track : Model.clip_tracks)
		Visit(track.node);
	for (auto &record : Model.components) {
		if (record.kind == target_kind::node)
			Visit(record.target);
		visit_payload_nodes(Model, record, Visit);
	}
}

// the subtrees which end at At and hold Parent take the new node in; the others after it move on
void shift_subtrees(model &Model, std::int32_t const Parent, std::uint32_t const At) {
	std::vector<bool> holding(Model.nodes.size(), false);
	for (auto node{Parent}; node >= 0 && node < static_cast<std::int32_t>(Model.nodes.size()); node = Model.nodes[node].parent)
		holding[node] = true;
	for (std::uint32_t idx = 0; idx < Model.nodes.size(); ++idx) {
		auto &node{Model.nodes[idx]};
		if (holding[idx] || node.subtree_end > At)
			++node.subtree_end;
		if (node.parent >= static_cast<std::int32_t>(At))
			++node.parent;
	}
}

// the mesh of the node, which no other node draws; none when it has none or shares it
std::optional<std::uint32_t> own_mesh(model const &Model, std::uint32_t const Node) {
	auto const mesh{Model.nodes[Node].mesh};
	if ((mesh < 0) || (static_cast<std::size_t>(mesh) >= Model.meshes.size()))
		return std::nullopt;
	if (std::ranges::count(Model.nodes, mesh, &node_record::mesh) != 1)
		return std::nullopt;
	return static_cast<std::uint32_t>(mesh);
}

// the primitive is one of the mesh
bool in_mesh(model const &Model, std::optional<std::uint32_t> const Mesh, std::uint32_t const Primitive) {
	if (false == Mesh.has_value())
		return false;
	auto const &mesh{Model.meshes[*Mesh]};
	return (Primitive >= mesh.primitive_first) && (std::size_t{Primitive} < std::size_t{mesh.primitive_first} + mesh.primitive_count);
}

// something other than what goes with it points at the node: a primitive of another mesh, a skin, a clip, the data of a component,
// a vertex group of its mesh. its own transform, the primitives of its own mesh and its own components go with it
bool node_referenced(model &Model, std::uint32_t const Node) {
	auto found{false};
	auto const check = [Node, &found](std::uint32_t const &Index) { found |= (Index == Node); };
	auto const mesh{own_mesh(Model, Node)};
	for (std::uint32_t idx = 0; idx < Model.primitives.size(); ++idx) {
		if (false == in_mesh(Model, mesh, idx))
			check(Model.primitives[idx].node);
	}
	for (auto const &joint : Model.skin_joints)
		check(joint.node);
	for (auto const &track : Model.clip_tracks)
		check(track.node);
	for (auto const &record : Model.components)
		visit_payload_nodes(Model, record, check);
	found |= std::ranges::any_of(Model.skins, [Node](skin_record const &Skin) { return Skin.root == static_cast<std::int32_t>(Node); });
	if (mesh.has_value())
		found |= std::ranges::any_of(Model.vertex_groups, [&mesh](vertex_group_record const &Group) { return Group.mesh == *mesh; });
	return found;
}

// the data of a component other than those Leaving with it points at the component (visit_payload_components())
bool component_referenced(model &Model, std::uint32_t const Component, std::span<std::uint32_t const> const Leaving) {
	auto found{false};
	auto const check = [Component, &found](std::uint32_t const &Index) { found |= (Index == Component); };
	for (std::uint32_t idx = 0; idx < Model.components.size(); ++idx) {
		if (std::ranges::find(Leaving, idx) == Leaving.end())
			visit_payload_components(Model, Model.components[idx], check);
	}
	return found;
}

// a component aimed at the mesh: it would aim at another one once the mesh is taken out
bool mesh_targeted(model const &Model, std::uint32_t const Mesh) {
	return std::ranges::any_of(Model.components, [Mesh](component_record const &Record) { return (Record.kind == target_kind::mesh) && (Record.target == Mesh); });
}

// the items of the vertex groups past the vertices taken out, Count from First, moved back over them: they are vertices of the
// streams of the file. the groups of the mesh the vertices were of go with it
void shift_vertex_groups(model &Model, std::size_t const First, std::size_t const Count) {
	auto const end{First + Count};
	for (auto const &group : Model.vertex_groups) {
		auto const ranges{(group.flags & vertex_group_flags::ranges) != 0};
		// an item of ranges is a pair (first, count) in two places: only its first vertex moves
		auto const step{ranges ? std::size_t{2} : std::size_t{1}};
		auto const itemend{std::min(std::size_t{group.item_first} + std::size_t{group.item_count} * step, Model.vertex_group_items.size())};
		for (auto item{std::size_t{group.item_first}}; item < itemend; item += step) {
			auto &vertex{Model.vertex_group_items[item]};
			if (vertex >= end)
				vertex -= static_cast<std::uint32_t>(Count);
		}
	}
}

// a range of components after the component taken out of the table
void close_range(std::uint32_t &First, std::uint32_t &Count, std::uint32_t const Component) {
	if (First > Component)
		--First;
	else if (std::size_t{Component} < std::size_t{First} + Count)
		--Count;
}

// the component taken out of the table: the ranges of the nodes and the vertex groups and the references in the data of the others
// close up. its data stays where it is, nothing points at it any more
void erase_component(model &Model, std::uint32_t const Component) {
	Model.components.erase(Model.components.begin() + Component);
	for (auto &node : Model.nodes)
		close_range(node.component_first, node.component_count, Component);
	for (auto &group : Model.vertex_groups)
		close_range(group.component_first, group.component_count, Component);
	auto const close = [Component](std::uint32_t &Index) {
		if ((Index != no_index) && (Index > Component))
			--Index;
	};
	for (auto const &record : Model.components)
		visit_payload_components(Model, record, close);
}

// the components aimed at the node
std::vector<std::uint32_t> components_of(model const &Model, std::uint32_t const Node) {
	std::vector<std::uint32_t> components;
	for (std::uint32_t idx = 0; idx < Model.components.size(); ++idx) {
		if ((Model.components[idx].kind == target_kind::node) && (Model.components[idx].target == Node))
			components.push_back(idx);
	}
	return components;
}

// the range of each vertex stream the model has, Count elements from First, taken out
void cut_vertices(model &Model, std::size_t const First, std::size_t const Count) {
	auto const vertices{Model.vertex_count()};
	auto const cut = [vertices, First, Count](auto &Stream) {
		if ((Stream.size() == vertices) && (First + Count <= Stream.size()))
			Stream.erase(Stream.begin() + static_cast<std::ptrdiff_t>(First), Stream.begin() + static_cast<std::ptrdiff_t>(First + Count));
	};
	// the positions last: the others are checked against their count
	cut(Model.vertex_attributes);
	cut(Model.weights);
	cut(Model.weights_wide);
	cut(Model.vertex_userdata);
	cut(Model.bindings);
	cut(Model.positions);
}

// the vertices and the indices of the primitive taken out of the streams, when they are its own, and the other primitives after them
// moved back over them; shared ones stay
void cut_geometry(model &Model, std::uint32_t const Primitive) {
	if (false == shareable(Model, Primitive))
		return;
	auto const removed{Model.primitives[Primitive]};
	auto const vertex_end{std::size_t{removed.base_vertex} + removed.vertex_count};
	auto const vertices{Model.vertex_count()};
	cut_vertices(Model, removed.base_vertex, removed.vertex_count);
	if (Model.vertex_count() < vertices)
		shift_vertex_groups(Model, removed.base_vertex, removed.vertex_count);
	auto const indexed{(removed.flags & primitive_flags::indexed) != 0};
	auto const wide{(removed.flags & primitive_flags::index32) != 0};
	auto const index_end{std::size_t{removed.first_index} + removed.index_count};
	if (indexed && wide && (index_end <= Model.indices32.size()))
		Model.indices32.erase(Model.indices32.begin() + removed.first_index, Model.indices32.begin() + static_cast<std::ptrdiff_t>(index_end));
	else if (indexed && (false == wide) && (index_end <= Model.indices16.size()))
		Model.indices16.erase(Model.indices16.begin() + removed.first_index, Model.indices16.begin() + static_cast<std::ptrdiff_t>(index_end));
	for (std::uint32_t idx = 0; idx < Model.primitives.size(); ++idx) {
		auto &primitive{Model.primitives[idx]};
		if (idx == Primitive)
			continue;
		if (primitive.base_vertex >= vertex_end)
			primitive.base_vertex -= removed.vertex_count;
		auto const same_indices{indexed && ((primitive.flags & primitive_flags::indexed) != 0) && (((primitive.flags & primitive_flags::index32) != 0) == wide)};
		if (same_indices && (primitive.first_index >= index_end))
			primitive.first_index -= removed.index_count;
	}
}

// the primitive taken out with its geometry; the meshes and the references to the store after it close up
void erase_primitive(model &Model, std::uint32_t const Primitive) {
	cut_geometry(Model, Primitive);
	std::erase_if(Model.geometry_references, [Primitive](geometry_reference_record const &Reference) { return Reference.primitive == Primitive; });
	for (auto &reference : Model.geometry_references) {
		if (reference.primitive > Primitive)
			--reference.primitive;
	}
	Model.primitives.erase(Model.primitives.begin() + Primitive);
	for (auto &mesh : Model.meshes)
		close_range(mesh.primitive_first, mesh.primitive_count, Primitive);
}

// the mesh taken out with its primitives; the meshes after it move back by one
void erase_mesh(model &Model, std::uint32_t const Mesh) {
	while (Model.meshes[Mesh].primitive_count > 0)
		erase_primitive(Model, Model.meshes[Mesh].primitive_first + Model.meshes[Mesh].primitive_count - 1);
	Model.meshes.erase(Model.meshes.begin() + Mesh);
	for (auto &node : Model.nodes) {
		if (node.mesh > static_cast<std::int32_t>(Mesh))
			--node.mesh;
	}
	for (auto &group : Model.vertex_groups) {
		if (group.mesh > Mesh)
			--group.mesh;
	}
	// a component aimed at a mesh after it moves back with it; none is aimed at this one (node_removable())
	for (auto &record : Model.components) {
		if ((record.kind == target_kind::mesh) && (record.target > Mesh))
			--record.target;
	}
}

} // namespace

std::uint32_t insert_node(model &Model, std::int32_t const Parent, node_record Node) {
	auto const valid_parent{Parent >= 0 && Parent < static_cast<std::int32_t>(Model.nodes.size())};
	auto const at{valid_parent ? Model.nodes[Parent].subtree_end : static_cast<std::uint32_t>(Model.nodes.size())};
	shift_subtrees(Model, valid_parent ? Parent : -1, at);
	visit_node_references(Model, node_shift{at, false});
	for (auto &skin : Model.skins) {
		if (skin.root >= static_cast<std::int32_t>(at))
			++skin.root;
	}
	Node.parent = valid_parent ? Parent : -1;
	Node.subtree_end = at + 1;
	Model.nodes.insert(Model.nodes.begin() + at, Node);
	if (false == Model.name_index.empty())
		build_name_index(Model);
	if (false == Model.bounds.empty())
		compute_bounds(Model);
	return at;
}

namespace {

// the order of the nodes after it: the others as they were, with the subtree after the last node of the subtree of the parent
std::vector<std::uint32_t> order_after_move(model const &Model, std::uint32_t const Node, std::int32_t const Parent) {
	auto const count{static_cast<std::uint32_t>(Model.nodes.size())};
	auto const end{Model.nodes[Node].subtree_end};
	std::vector<std::uint32_t> order;
	order.reserve(count);
	for (std::uint32_t idx = 0; idx < count; ++idx) {
		if ((idx < Node) || (idx >= end))
			order.push_back(idx);
	}
	auto at{Parent >= 0 ? Model.nodes[Parent].subtree_end : count};
	if (at > Node)
		at -= end - Node;
	std::vector<std::uint32_t> block(end - Node);
	std::iota(block.begin(), block.end(), Node);
	order.insert(order.begin() + at, block.begin(), block.end());
	return order;
}

std::vector<node_record> nodes_after_move(model const &Model, std::vector<std::uint32_t> const &Order, std::vector<std::uint32_t> const &Place, std::uint32_t const Node, std::int32_t const Parent) {
	auto const count{static_cast<std::uint32_t>(Model.nodes.size())};
	std::vector<node_record> nodes(count);
	for (std::uint32_t idx = 0; idx < count; ++idx) {
		auto record{Model.nodes[Order[idx]]};
		if (Order[idx] == Node)
			record.parent = Parent;
		if (record.parent >= 0)
			record.parent = static_cast<std::int32_t>(Place[static_cast<std::size_t>(record.parent)]);
		record.subtree_end = idx + 1;
		nodes[idx] = record;
	}
	// each subtree ends where the last of the nodes under it does: the children come after their parents
	for (auto idx{count}; idx-- > 0;) {
		if (auto const parent{nodes[idx].parent}; parent >= 0)
			nodes[static_cast<std::size_t>(parent)].subtree_end = std::max(nodes[static_cast<std::size_t>(parent)].subtree_end, nodes[idx].subtree_end);
	}
	return nodes;
}

} // namespace

bool move_node(model &Model, std::uint32_t const Node, std::int32_t const Parent, std::uint32_t &Moved) {
	auto const count{static_cast<std::uint32_t>(Model.nodes.size())};
	if ((Node >= count) || (Parent >= static_cast<std::int32_t>(count)) || (Parent < -1))
		return false;
	auto const end{Model.nodes[Node].subtree_end};
	if ((Parent >= static_cast<std::int32_t>(Node)) && (Parent < static_cast<std::int32_t>(end)))
		return false;
	auto const order{order_after_move(Model, Node, Parent)};
	std::vector<std::uint32_t> place(count);
	for (std::uint32_t idx = 0; idx < count; ++idx)
		place[order[idx]] = idx;
	auto const remap = [&place](std::uint32_t &Index) {
		if (Index < place.size())
			Index = place[Index];
	};
	Model.nodes = nodes_after_move(Model, order, place, Node, Parent);
	visit_node_references(Model, remap);
	for (auto &skin : Model.skins) {
		if (skin.root >= 0)
			skin.root = static_cast<std::int32_t>(place[static_cast<std::size_t>(skin.root)]);
	}
	if (false == Model.name_index.empty())
		build_name_index(Model);
	if (false == Model.bounds.empty())
		compute_bounds(Model);
	Moved = place[Node];
	return true;
}

bool node_removable(model &Model, std::uint32_t const Node) {
	if ((Node >= Model.nodes.size()) || (Model.nodes[Node].subtree_end != Node + 1) || node_referenced(Model, Node))
		return false;
	// geometry which another node draws too stays, and with it the node
	if ((Model.nodes[Node].mesh >= 0) && (false == own_mesh(Model, Node).has_value()))
		return false;
	// so does a mesh a component is aimed at
	if (auto const mesh{own_mesh(Model, Node)}; mesh && mesh_targeted(Model, *mesh))
		return false;
	// its components go with it: what they point at among themselves doesn't keep it
	auto const components{components_of(Model, Node)};
	return std::ranges::none_of(components, [&Model, &components](std::uint32_t const Component) { return component_referenced(Model, Component, components); });
}

bool remove_node(model &Model, std::uint32_t const Node) {
	if (false == node_removable(Model, Node))
		return false;
	// its components first, the last of them first so the indices of the others hold
	auto const components{components_of(Model, Node)};
	for (auto component{components.rbegin()}; component != components.rend(); ++component)
		erase_component(Model, *component);
	// its own transform and its geometry go with it
	std::erase_if(Model.transforms, [Node](transform_record const &Transform) { return Transform.node == Node; });
	if (auto const mesh{own_mesh(Model, Node)}; mesh.has_value())
		erase_mesh(Model, *mesh);
	Model.nodes[Node].mesh = -1;
	visit_node_references(Model, node_shift{Node, true});
	for (auto &skin : Model.skins) {
		if (skin.root > static_cast<std::int32_t>(Node))
			--skin.root;
	}
	// the subtrees which held it, and those after it, end one place sooner
	for (auto &node : Model.nodes) {
		if (node.subtree_end > Node)
			--node.subtree_end;
		if (node.parent > static_cast<std::int32_t>(Node))
			--node.parent;
	}
	Model.nodes.erase(Model.nodes.begin() + Node);
	if (false == Model.name_index.empty())
		build_name_index(Model);
	if (false == Model.bounds.empty())
		compute_bounds(Model);
	return true;
}

std::uint32_t add_component(model &Model, std::uint32_t const Type, target_kind const Kind, std::uint32_t const Target, std::span<std::byte const> const Data) {
	// the data of each component starts at a multiple of 4
	Model.component_data.resize((Model.component_data.size() + 3) & ~std::size_t{3});
	component_record record;
	record.type = Type;
	record.kind = Kind;
	record.target = Target;
	record.data_offset = static_cast<std::uint32_t>(Model.component_data.size());
	record.data_size = static_cast<std::uint32_t>(Data.size());
	Model.component_data.insert(Model.component_data.end(), Data.begin(), Data.end());
	auto const index{static_cast<std::uint32_t>(Model.components.size())};
	Model.components.push_back(record);
	auto const list = [index](std::uint32_t &First, std::uint32_t &Count) {
		if (Count == 0) {
			First = index;
			Count = 1;
		}
	};
	if (Kind == target_kind::node && Target < Model.nodes.size())
		list(Model.nodes[Target].component_first, Model.nodes[Target].component_count);
	if (Kind == target_kind::vertex_group && Target < Model.vertex_groups.size())
		list(Model.vertex_groups[Target].component_first, Model.vertex_groups[Target].component_count);
	return index;
}


} // namespace eu07m
