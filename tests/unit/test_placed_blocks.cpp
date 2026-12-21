#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

#include "model/eu07m/eu07m_build.h"
#include "model/vertex.h"
#include "rendering/compactmesh.h"
#include "scene/placedblocks.h"
#include "scene/shapeblocks.h"
#include "world/worldimport.h"
#include "world/worldlogiccache.h"

#include <array>
#include <cmath>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

// world.planet with the cache of the shapes (scene/placedblocks.h): a section of the plane of the scenery goes onto the body whole, by
// the frame of the placement at its middle, instead of each vertex by the projection; and the placement of the session, which the
// regions of the logic loaded later are placed with
using namespace world_geometry;

namespace {

// the Earth's size, as the sphere the frames are measured on
constexpr double radius{6'371'000.0};
// half a side of a section of the plane (scene::EU07_SECTIONSIZE)
constexpr double half{500.0};

scenery_placement planet() {
	return {body::fictional_planet(radius), eu07_424_anchor()};
}

// the corners and the middles of the edges of the section about the middle, in the axes of the scenery
std::array<glm::dvec3, 8> edge_points(glm::dvec3 const &Middle) {
	return {Middle + glm::dvec3{half, 0.0, half},  Middle + glm::dvec3{-half, 0.0, half}, Middle + glm::dvec3{half, 0.0, -half},
	        Middle + glm::dvec3{-half, 0.0, -half}, Middle + glm::dvec3{half, 0.0, 0.0},  Middle + glm::dvec3{-half, 0.0, 0.0},
	        Middle + glm::dvec3{0.0, 0.0, half},   Middle + glm::dvec3{0.0, 0.0, -half}};
}

// a quad of two triangles about the origin, lying in the plane y = 0 and facing up, welded as the sections weld their shapes
gfx::CompactMesh flat_quad(float const Side) {
	gfx::vertex_array vertices;
	auto const corner = [&vertices](float const X, float const Z) {
		auto &vertex{vertices.emplace_back(glm::vec3{X, 0.f, Z}, glm::vec3{0.f, 1.f, 0.f}, glm::vec2{X, Z})};
		vertex.tangent = glm::vec4{1.f, 0.f, 0.f, 1.f};
	};
	corner(-Side, -Side);
	corner(Side, -Side);
	corner(Side, Side);
	corner(-Side, -Side);
	corner(Side, Side);
	corner(-Side, Side);
	gfx::CompactMesh mesh;
	REQUIRE(gfx::MakeCompactMesh(vertices, {}, false, mesh));
	return mesh;
}

} // namespace

TEST_SUITE("placed blocks") {

TEST_CASE("the frame of a block: its middle lands where the placement puts it, turned by the frame of the placement there") {
	auto const placement{planet()};
	for (auto const &middle : {glm::dvec3{0.0}, glm::dvec3{-1500.0, 0.0, 2500.0}, glm::dvec3{48'500.0, 0.0, -61'500.0}}) {
		auto const block{placement.block(middle)};
		CHECK(block.centre == middle);
		CHECK(block.placed == placement.place(middle));
		CHECK(block.frame == placement.frame(middle));
		CHECK(block.point(middle) == block.placed);
		// local() takes a point of the world back into the axes of the block
		glm::dvec3 const point{middle + glm::dvec3{321.0, 12.5, -478.0}};
		CHECK(glm::length(block.local(block.point(point)) - point) < 1e-8);
		// a direction turns as the frame does, and keeps its length
		CHECK(glm::length(block.vector({0.0, 1.0, 0.0}) - placement.frame(middle)[1]) < 1e-15);
	}
}

TEST_CASE("a vertex at the edge of a section lands within d^2 / 2R of its exact place: 2 cm at the middle of an edge, 4 cm at a corner") {
	auto const placement{planet()};
	auto const edge{half * half / (2.0 * radius)};
	auto const corner{2.0 * half * half / (2.0 * radius)};
	MESSAGE("bend of a section of 1 km on a sphere of 6371 km: ", edge, " m at the middle of an edge, ", corner, " m at a corner");
	for (auto const &middle : {glm::dvec3{0.0}, glm::dvec3{-1500.0, 0.0, 2500.0}, glm::dvec3{48'500.0, 0.0, -61'500.0}}) {
		auto const block{placement.block(middle)};
		// away from the zero the projection shrinks the lengths across the way from it by (rho / R)^2 / 6, which the frame doesn't
		auto const rho{glm::length(middle)};
		auto const shrink{rho * rho / (6.0 * radius * radius)};
		for (auto const &point : edge_points(middle)) {
			auto const miss{glm::length(block.point(point) - placement.place(point))};
			auto const distance{glm::length(point - middle)};
			// the tangent plane at the middle above the bent plane of the projection by d^2 / 2R
			auto const bend{distance * distance / (2.0 * radius)};
			CHECK(miss >= bend * 0.99);
			CHECK(miss <= bend * 1.01 + distance * shrink);
		}
	}
	CHECK(scene::placed_blocks::SectionBend(placement, half) == doctest::Approx(corner).epsilon(0.01));
	CHECK(scene::placed_blocks::SectionBend(placement, half) < scene::placed_blocks::sectionBendLimit);
	// a small planet bends the section too much: its shapes go onto it one vertex at a time
	CHECK(scene::placed_blocks::SectionBend({body::fictional_planet(20'000.0), eu07_424_anchor()}, half) > scene::placed_blocks::sectionBendLimit);
}

TEST_CASE("neighbouring sections meet at their shared edges and corners with no step, overlapping by what the projection shrinks") {
	auto const placement{planet()};
	for (auto const &middle : {glm::dvec3{500.0, 0.0, 500.0}, glm::dvec3{40'500.0, 0.0, -30'500.0}}) {
		// the two sections are 1 km apart on the plane and a hair less on the body, (rho / R)^2 / 6 less across the way from the zero:
		// 1 cm at 50 km. the bend of both is the same at their shared edge, d^2 / 2R up along the vertical of each
		auto const rho{glm::length(middle)};
		auto const overlap{2.0 * half * rho * rho / (6.0 * radius * radius)};
		MESSAGE("sections ", rho / 1000.0, " km from the zero overlap by at most ", overlap, " m");
		auto const left{placement.block(middle)};
		auto const right{placement.block(middle + glm::dvec3{2.0 * half, 0.0, 0.0})};
		auto const ahead{placement.block(middle + glm::dvec3{0.0, 0.0, 2.0 * half})};
		auto const across{placement.block(middle + glm::dvec3{2.0 * half, 0.0, 2.0 * half})};
		for (auto const step : {-1.0, -0.5, 0.0, 0.5, 1.0}) {
			// along the edge shared with the section to the side
			glm::dvec3 const side{middle + glm::dvec3{half, 0.0, step * half}};
			CHECK(glm::length(left.point(side) - right.point(side)) < overlap * 1.5 + 1e-4);
		}
		// the corner the four sections share
		glm::dvec3 const shared{middle + glm::dvec3{half, 0.0, half}};
		for (auto const *other : {&right, &ahead, &across}) {
			CHECK(glm::length(left.point(shared) - other->point(shared)) < overlap * 2.0 + 1e-4);
		}
	}
}

TEST_CASE("a block put onto the body: the meshes turned about their origins, their tangent frames with them, the origins moved") {
	auto const placement{planet()};
	glm::dvec3 const middle{-2500.0, 0.0, 7500.0};
	auto const frame{placement.block(middle)};
	scene::shape_blocks::SectionBlock block;
	block.Add({0, 6, false, false, 1}, flat_quad(120.f));
	scene::shape_blocks::ShapeNode node;
	node.origin = middle + glm::dvec3{-375.0, 0.0, 125.0};
	node.center = node.origin + glm::dvec3{4.0, 0.0, -2.0};
	block.nodes.push_back(node);
	auto const flat{block};

	scene::placed_blocks::Place(block, frame);

	CHECK(block.nodes[0].origin == frame.point(node.origin));
	CHECK(block.nodes[0].center == frame.point(node.center));
	REQUIRE(block.positions.size() == flat.positions.size());
	for (std::size_t index = 0; index < block.positions.size(); ++index) {
		// the vertex in the world: where the frame puts it, to the float of its offset
		auto const placed{block.nodes[0].origin + glm::dvec3{block.positions[index]}};
		CHECK(glm::length(placed - frame.point(node.origin + glm::dvec3{flat.positions[index]})) < 1e-4);
		// the normal of the quad is the up of the frame, the tangent its x
		auto const tangents{eu07m::decode_qtangent(block.attributes[index].qtangent)};
		CHECK(glm::length(glm::dvec3{tangents.normal} - frame.frame[1]) < 1e-3);
		CHECK(glm::length(glm::dvec3{tangents.tangent} - frame.frame[0]) < 1e-3);
		CHECK(tangents.handedness == eu07m::decode_qtangent(flat.attributes[index].qtangent).handedness);
		CHECK(block.attributes[index].texture == flat.attributes[index].texture);
	}
	CHECK(block.indices == flat.indices);
	CHECK(block.shapes == flat.shapes);

	// the ground of the logic and the vertices of a shape held go likewise
	std::vector<scene::shape_blocks::GroundShape> ground(1);
	ground[0].origin = node.origin;
	ground[0].positions = flat.positions;
	scene::placed_blocks::Place(ground, frame);
	CHECK(ground[0].origin == frame.point(node.origin));
	CHECK(ground[0].positions == block.positions);
	for (auto const &position : ground[0].positions) {
		CHECK(glm::all(glm::lessThanEqual(ground[0].lowest, position)));
		CHECK(glm::all(glm::greaterThanEqual(ground[0].highest, position)));
	}
	std::vector<world_vertex> vertices(1);
	vertices[0].position = node.origin + glm::dvec3{10.0, 1.0, -20.0};
	vertices[0].normal = glm::vec3{0.f, 1.f, 0.f};
	scene::placed_blocks::Place(vertices, frame);
	CHECK(vertices[0].position == frame.point(node.origin + glm::dvec3{10.0, 1.0, -20.0}));
	CHECK(glm::length(glm::dvec3{vertices[0].normal} - frame.frame[1]) < 1e-6);
}

TEST_CASE("a region loaded later is placed as the scenery was: the placement of the session stays once the scenery is read") {
	forget_scenery_placement();
	set_scenery_placement(planet());
	// the load ends
	clear_scenery_placement();
	CHECK(current_scenery_placement() == nullptr);
	REQUIRE(session_scenery_placement() != nullptr);
	glm::dvec3 const point{1200.0, 3.0, -800.0};
	CHECK(scenery_point(point) == point);
	{
		// a region loaded as the simulation runs
		scenery_placement_scope const region;
		REQUIRE(current_scenery_placement() != nullptr);
		CHECK(scenery_point(point) == planet().place(point));
		{
			// a region loaded during the load itself, inside another scope, leaves the placement to the outer one
			scenery_placement_scope const inner;
		}
		CHECK(current_scenery_placement() != nullptr);
	}
	CHECK(current_scenery_placement() == nullptr);
	CHECK(session_scenery_placement() != nullptr);
	forget_scenery_placement();
}

TEST_CASE("without the planet nothing is placed: no placement of the session, and a scope places nothing") {
	forget_scenery_placement();
	CHECK(current_scenery_placement() == nullptr);
	CHECK(session_scenery_placement() == nullptr);
	glm::dvec3 const point{1200.0, 3.0, -800.0};
	{
		scenery_placement_scope const region;
		CHECK(current_scenery_placement() == nullptr);
		CHECK(scenery_point(point) == point);
	}
	CHECK(current_scenery_placement() == nullptr);
	// a placement set and cleared during a load on the planet is forgotten by the next scenery of the plane
	set_scenery_placement(planet());
	clear_scenery_placement();
	forget_scenery_placement();
	CHECK(session_scenery_placement() == nullptr);
}

TEST_CASE("a scenery put at its //$g place is located back on its own plane: the shift of EU07-424, the turn of PUWG 1992") {
	auto const sphere{body::fictional_planet(radius)};
	std::array const placements{PlacementOf(sphere, {SceneryGrid::puwg1992, 488'000.0, 320'000.0}), PlacementOf(sphere, {SceneryGrid::eu07424, 512.0, 487.0}),
	                            PlacementOf(sphere, {})};
	CHECK(placements[0].Placement.azimuth != 0.0);
	CHECK(glm::length(placements[1].shift) > 0.0);
	for (auto const &placement : placements) {
		for (auto const &point : {glm::dvec3{12'345.0, 3.0, -23'456.0}, glm::dvec3{-40'700.0, 120.0, 61'300.0}}) {
			auto const world{placement.place(point)};
			auto const located{placement.locate(world)};
			CHECK(glm::length(located - point) < 1e-5);
			// so the region of the logic of the point (simulation::LogicRegionOf()) and its tile of the surroundings are those of the plane
			CHECK(world_logic_cache::statement_region(located.x, located.z) == world_logic_cache::statement_region(point.x, point.z));
			// a section about the point goes where the placement puts its middle, and its corners come back to where they were
			auto const block{placement.block(point)};
			CHECK(block.placed == world);
			glm::dvec3 const corner{point + glm::dvec3{half, 0.0, half}};
			CHECK(glm::length(block.local(block.point(corner)) - corner) < 1e-8);
			CHECK(glm::length(block.point(corner) - placement.place(corner)) < scene::placed_blocks::sectionBendLimit);
		}
	}
}

TEST_CASE("the cache of the shapes made on the planet is read only at the place it was made at: it's stamped with the source of the logic cache") {
	// the source of the logic cache the caches kept on the planet are stamped with (the shapes, the height layer), and the regions of the
	// logic held in it: on the planet of the place of the scenery too, on the plane as it was
	auto const sphere{body::fictional_planet(radius)};
	world_logic_cache::load_settings plane;
	auto keyedplane{plane};
	keyedplane.planetPlacement = PlacementKey(sphere, {SceneryGrid::puwg1992, 488'000.0, 320'000.0});
	CHECK(world_logic_cache::source_hash({}, {}, keyedplane) == world_logic_cache::source_hash({}, {}, plane));
	auto here{keyedplane};
	here.planet = true;
	auto there{here};
	there.planetPlacement = PlacementKey(sphere, {SceneryGrid::puwg1992, 464'000.0, 368'000.0});
	auto const herehash{world_logic_cache::source_hash({}, {}, here)};
	auto const therehash{world_logic_cache::source_hash({}, {}, there)};
	CHECK(herehash != therehash);

	test::scratch_folder const folder{"placed_blocks_key"};
	auto const path{folder.path("planet.shapes.eu07")};
	std::vector<std::pair<tile_id, scene::shape_blocks::SectionBlock>> blocks;
	blocks.emplace_back(*scene::shape_blocks::SectionTile(6, 250, 250), scene::shape_blocks::SectionBlock{});
	blocks.back().second.Add({0, 6, false, false, 1}, flat_quad(120.f));
	std::uint64_t const engine{0x1234'5678'9ABC'DEF0ULL};
	{
		std::ofstream output{path, std::ios::binary};
		REQUIRE(scene::shape_blocks::Write(output, blocks, {"grass"}, engine, herehash).empty());
	}
	CHECK(scene::shape_blocks::Reader{}.Open(path, engine, herehash).empty());
	CHECK_FALSE(scene::shape_blocks::Reader{}.Open(path, engine, therehash).empty());
}

} // TEST_SUITE
