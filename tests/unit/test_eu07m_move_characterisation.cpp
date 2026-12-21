#include "stdafx.h"

#include "doctest.h"

#include "model/eu07m/eu07m_build.h"

#include <array>
#include <cstring>
#include <format>
#include <string>
#include <vector>

namespace {

// root (0) { lamp (1) { bulb (2) }, door (3) }, rear (4) { wheel (5) }; a light slot of the root lists the door and the rear node,
// a joint is aimed at the rear node, a clip moves it and a skin is rooted at the lamp
eu07m::model move_model() {
	eu07m::model model;
	auto const node = [&model](std::string_view const Name, std::int32_t const Parent, std::uint32_t const End) {
		eu07m::node_record record;
		record.name = model.intern(Name);
		record.parent = Parent;
		record.subtree_end = End;
		model.nodes.push_back(record);
	};
	node("root", -1, 4);
	node("lamp", 0, 3);
	node("bulb", 1, 3);
	node("door", 0, 4);
	node("rear", -1, 6);
	node("wheel", 4, 6);
	eu07m::payload::light_slot slot;
	slot.on_count = 1;
	slot.off_count = 1;
	std::vector<std::byte> data(sizeof(slot) + 2 * sizeof(std::uint32_t));
	std::memcpy(data.data(), &slot, sizeof(slot));
	std::uint32_t const lit{3};
	std::uint32_t const dark{4};
	std::memcpy(data.data() + sizeof(slot), &lit, sizeof(lit));
	std::memcpy(data.data() + sizeof(slot) + sizeof(lit), &dark, sizeof(dark));
	eu07m::add_component(model, eu07m::component::light_slot, eu07m::target_kind::node, 0, data);
	eu07m::payload::joint joint;
	std::vector<std::byte> jointdata(sizeof(joint));
	std::memcpy(jointdata.data(), &joint, sizeof(joint));
	eu07m::add_component(model, eu07m::component::joint, eu07m::target_kind::node, 4, jointdata);
	eu07m::clip_record clip;
	clip.name = model.intern("open");
	clip.track_first = 0;
	clip.track_count = 1;
	model.clips.push_back(clip);
	eu07m::track_record track;
	track.node = 4;
	track.key_count = 1;
	model.clip_tracks.push_back(track);
	model.key_times.push_back(0.f);
	model.key_vectors.push_back({0.f, 0.f, 0.f});
	eu07m::skin_record skin;
	skin.root = 1;
	model.skins.push_back(skin);
	eu07m::build_name_index(model);
	return model;
}

std::string dump(eu07m::model const &Model) {
	std::string text;
	for (std::size_t idx = 0; idx < Model.nodes.size(); ++idx) {
		auto const &node{Model.nodes[idx]};
		text += std::format("{}:{} p{} e{} c{}+{};", idx, Model.string(node.name), node.parent, node.subtree_end, node.component_first, node.component_count);
	}
	for (auto const &component : Model.components)
		text += std::format("t{};", component.target);
	std::array<std::uint32_t, 2> listed{};
	std::memcpy(listed.data(), Model.component_data.data() + Model.components[0].data_offset + sizeof(eu07m::payload::light_slot), sizeof(listed));
	text += std::format("l{},{};", listed[0], listed[1]);
	text += std::format("k{} s{};", Model.clip_tracks[0].node, Model.skins[0].root);
	for (auto const &name : {"root", "lamp", "bulb", "door", "rear", "wheel"}) {
		text += std::format("f{}:", name);
		for (auto const found : eu07m::find_nodes(Model, name))
			text += std::format(" {}", found);
		text += ";";
	}
	return text;
}

std::string moved(std::uint32_t const Node, std::int32_t const Parent) {
	auto model{move_model()};
	std::uint32_t result{99};
	auto const ok{eu07m::move_node(model, Node, Parent, result)};
	return std::format("ok {} moved {} {}", ok, result, dump(model));
}

} // namespace

TEST_CASE("eu07m: move_node refuses what cannot be moved and leaves the model alone") {
	auto const before{dump(move_model())};
	for (auto const &[node, parent] : std::vector<std::pair<std::uint32_t, std::int32_t>>{{6, -1}, {0, 6}, {0, -2}, {1, 1}, {1, 2}, {0, 3}}) {
		auto model{move_model()};
		std::uint32_t result{77};
		CHECK_FALSE(eu07m::move_node(model, node, parent, result));
		CHECK(result == 77);
		CHECK(dump(model) == before);
	}
}

TEST_CASE("eu07m: move_node dump of every kind of move") {
	CHECK(moved(1, 4) == "ok true moved 4 0:root p-1 e2 c0+1;1:door p0 e2 c0+0;2:rear p-1 e6 c1+1;3:wheel p2 e4 c0+0;4:lamp p2 e6 c0+0;5:bulb p4 e6 c0+0;t0;t2;l1,2;k2 s4;froot: 0;flamp: 4;fbulb: 5;fdoor: 1;frear: 2;fwheel: 3;");
	CHECK(moved(1, 5) == "ok true moved 4 0:root p-1 e2 c0+1;1:door p0 e2 c0+0;2:rear p-1 e6 c1+1;3:wheel p2 e6 c0+0;4:lamp p3 e6 c0+0;5:bulb p4 e6 c0+0;t0;t2;l1,2;k2 s4;froot: 0;flamp: 4;fbulb: 5;fdoor: 1;frear: 2;fwheel: 3;");
	CHECK(moved(1, 3) == "ok true moved 2 0:root p-1 e4 c0+1;1:door p0 e4 c0+0;2:lamp p1 e4 c0+0;3:bulb p2 e4 c0+0;4:rear p-1 e6 c1+1;5:wheel p4 e6 c0+0;t0;t4;l1,4;k4 s2;froot: 0;flamp: 2;fbulb: 3;fdoor: 1;frear: 4;fwheel: 5;");
	CHECK(moved(1, -1) == "ok true moved 4 0:root p-1 e2 c0+1;1:door p0 e2 c0+0;2:rear p-1 e4 c1+1;3:wheel p2 e4 c0+0;4:lamp p-1 e6 c0+0;5:bulb p4 e6 c0+0;t0;t2;l1,2;k2 s4;froot: 0;flamp: 4;fbulb: 5;fdoor: 1;frear: 2;fwheel: 3;");
	CHECK(moved(4, 0) == "ok true moved 4 0:root p-1 e6 c0+1;1:lamp p0 e3 c0+0;2:bulb p1 e3 c0+0;3:door p0 e4 c0+0;4:rear p0 e6 c1+1;5:wheel p4 e6 c0+0;t0;t4;l3,4;k4 s1;froot: 0;flamp: 1;fbulb: 2;fdoor: 3;frear: 4;fwheel: 5;");
	CHECK(moved(4, 1) == "ok true moved 3 0:root p-1 e6 c0+1;1:lamp p0 e5 c0+0;2:bulb p1 e3 c0+0;3:rear p1 e5 c1+1;4:wheel p3 e5 c0+0;5:door p0 e6 c0+0;t0;t3;l5,3;k3 s1;froot: 0;flamp: 1;fbulb: 2;fdoor: 5;frear: 3;fwheel: 4;");
	CHECK(moved(4, -1) == "ok true moved 4 0:root p-1 e4 c0+1;1:lamp p0 e3 c0+0;2:bulb p1 e3 c0+0;3:door p0 e4 c0+0;4:rear p-1 e6 c1+1;5:wheel p4 e6 c0+0;t0;t4;l3,4;k4 s1;froot: 0;flamp: 1;fbulb: 2;fdoor: 3;frear: 4;fwheel: 5;");
	CHECK(moved(0, 4) == "ok true moved 2 0:rear p-1 e6 c1+1;1:wheel p0 e2 c0+0;2:root p0 e6 c0+1;3:lamp p2 e5 c0+0;4:bulb p3 e5 c0+0;5:door p2 e6 c0+0;t2;t0;l5,0;k0 s3;froot: 2;flamp: 3;fbulb: 4;fdoor: 5;frear: 0;fwheel: 1;");
	CHECK(moved(0, 5) == "ok true moved 2 0:rear p-1 e6 c1+1;1:wheel p0 e6 c0+0;2:root p1 e6 c0+1;3:lamp p2 e5 c0+0;4:bulb p3 e5 c0+0;5:door p2 e6 c0+0;t2;t0;l5,0;k0 s3;froot: 2;flamp: 3;fbulb: 4;fdoor: 5;frear: 0;fwheel: 1;");
	CHECK(moved(0, -1) == "ok true moved 2 0:rear p-1 e2 c1+1;1:wheel p0 e2 c0+0;2:root p-1 e6 c0+1;3:lamp p2 e5 c0+0;4:bulb p3 e5 c0+0;5:door p2 e6 c0+0;t2;t0;l5,0;k0 s3;froot: 2;flamp: 3;fbulb: 4;fdoor: 5;frear: 0;fwheel: 1;");
	CHECK(moved(5, 0) == "ok true moved 4 0:root p-1 e5 c0+1;1:lamp p0 e3 c0+0;2:bulb p1 e3 c0+0;3:door p0 e4 c0+0;4:wheel p0 e5 c0+0;5:rear p-1 e6 c1+1;t0;t5;l3,5;k5 s1;froot: 0;flamp: 1;fbulb: 2;fdoor: 3;frear: 5;fwheel: 4;");
	CHECK(moved(3, 2) == "ok true moved 3 0:root p-1 e4 c0+1;1:lamp p0 e4 c0+0;2:bulb p1 e4 c0+0;3:door p2 e4 c0+0;4:rear p-1 e6 c1+1;5:wheel p4 e6 c0+0;t0;t4;l3,4;k4 s1;froot: 0;flamp: 1;fbulb: 2;fdoor: 3;frear: 4;fwheel: 5;");
}
