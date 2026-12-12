#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

#include "rendering/geometrystreamer.h"
#include "scene/shapeblocks.h"
#include "utilities/Globals.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

// world.streaming, S3 (docs/world-streaming.md): the shapes of a section are made of its block on a thread of the geometry streamer,
// and their meshes go into a streamed bank, let go of when it isn't used for a while and read from the block again when it's wanted
namespace {

// the compact mesh of a triangle at a height
gfx::CompactMesh triangleMesh(float const Height) {
	gfx::vertex_array vertices;
	for (auto const &corner : std::array<glm::vec2, 3>{{{0.f, 0.f}, {1.f, 0.f}, {0.f, 1.f}}}) {
		auto &vertex{vertices.emplace_back(glm::vec3{corner.x, Height, corner.y}, glm::vec3{0.f, 1.f, 0.f}, corner)};
		vertex.tangent = glm::vec4{1.f, 0.f, 0.f, 1.f};
	}
	gfx::CompactMesh mesh;
	REQUIRE(gfx::MakeCompactMesh(vertices, {}, false, mesh));
	return mesh;
}

// the block of a section holding its shapes whole: two meshes around a shape which couldn't be made compact, the second with user data
scene::shape_blocks::SectionBlock heldSection() {
	scene::shape_blocks::SectionBlock block;
	block.Add({0, 3, false, false, 0x11ull}, triangleMesh(1.f));
	block.Add({0, 4, false, false, 0x22ull}, gfx::CompactMesh{});
	auto withdata{triangleMesh(5.f)};
	withdata.userdata.assign(withdata.positions.size(), gfx::vertex_userdata{glm::vec4{0.5f, 0.25f, 0.f, 1.f}});
	block.Add({1, 3, true, true, 0x33ull}, withdata);
	for (std::uint32_t cell = 0; cell < 3; ++cell) {
		auto &node{block.nodes.emplace_back()};
		node.cell = cell;
		node.name = "shape" + std::to_string(cell);
		node.radius = 1.f;
	}
	block.cells = {{0, 1.f}, {1, 1.f}, {2, 1.f}};
	return block;
}

bool sameAttributes(gfx::compact_array const &Left, gfx::compact_array const &Right) {
	return std::ranges::equal(Left, Right, [](gfx::compact_attributes const &A, gfx::compact_attributes const &B) { return (A.qtangent == B.qtangent) && (A.texture == B.texture); });
}

bool sameUserdata(gfx::userdata_array const &Left, gfx::userdata_array const &Right) {
	return std::ranges::equal(Left, Right, [](gfx::vertex_userdata const &A, gfx::vertex_userdata const &B) { return A.data == B.data; });
}

// a job which counts its runs and notes the threads it ran and was finished on
class CountingJob final : public gfx::streamer_job {
  public:
	void run() override {
		++runs;
		runThread = std::this_thread::get_id();
	}
	std::size_t finish() override {
		++finishes;
		finishThread = std::this_thread::get_id();
		return 0;
	}
	std::atomic<int> runs{0};
	int finishes{0};
	std::thread::id runThread;
	std::thread::id finishThread;
};

// the meshes of a streamed bank, counting the loads asked of it
class CountingSource final : public gfx::geometry_source {
  public:
	auto load(gfx::bank_data &Data, bool const /*Plain*/, std::string & /*Error*/) const -> bool override {
		++loads;
		Data = meshes;
		return true;
	}
	auto name() const -> std::string const & override { return label; }
	gfx::bank_data meshes;
	mutable std::atomic<int> loads{0};
	std::string label{"a test section"};
};

// a bank keeping nothing on a gpu
class CpuBank final : public gfx::geometry_bank {
	void create_(gfx::geometry_handle const & /*Geometry*/) override {}
	void replace_(gfx::geometry_handle const & /*Geometry*/) override {}
	auto draw_(gfx::geometry_handle const & /*Geometry*/, gfx::stream_units const & /*Units*/, unsigned int const /*Streams*/) -> std::size_t override { return 0; }
	void release_() override {}
};

} // namespace

TEST_CASE("world streaming: the data a block gives the streamed bank of its section are the meshes RestoreShapes() makes, in their order") {
	auto const block{heldSection()};
	auto const meshes{scene::shape_blocks::BankData(block)};
	// the shape without a mesh has no chunk
	REQUIRE(meshes.size() == 2);
	for (auto const [chunk, shape] : std::array<std::pair<std::size_t, std::size_t>, 2>{{{0, 0}, {1, 2}}}) {
		CAPTURE(shape);
		auto const mesh{block.Mesh(shape)};
		CHECK(meshes[chunk].indices == mesh.indices);
		CHECK(meshes[chunk].positions == mesh.positions);
		CHECK(sameAttributes(meshes[chunk].attributes, mesh.attributes));
		CHECK(sameUserdata(meshes[chunk].userdata, mesh.userdata));
		CHECK(meshes[chunk].vertices.empty());
	}
}

TEST_CASE("world streaming: a block read through a stream of its own is the block Read() gives") {
	test::scratch_folder folder{"world_streaming_read_apart"};
	auto const path{folder.path("l053.shapes.eu07")};
	auto const tile{*scene::shape_blocks::SectionTile(6, 250, 250)};
	{
		std::vector<std::pair<world_geometry::tile_id, scene::shape_blocks::SectionBlock>> blocks;
		blocks.emplace_back(tile, heldSection());
		std::ofstream output{path, std::ios::binary};
		REQUIRE(scene::shape_blocks::Write(output, blocks, {"grass", "water"}, 1u, 2u).empty());
	}
	scene::shape_blocks::Reader reader;
	REQUIRE(reader.Open(path, 1u, 2u).empty());
	scene::shape_blocks::SectionBlock read;
	scene::shape_blocks::SectionBlock apart;
	std::string reason;
	REQUIRE(reader.Read(tile, read, reason));
	REQUIRE(reader.ReadApart(tile, apart, reason));
	CHECK(apart.shapes == read.shapes);
	CHECK(apart.nodes == read.nodes);
	CHECK(apart.cells == read.cells);
	CHECK(apart.positions == read.positions);
	CHECK(apart.indices == read.indices);
	CHECK(sameAttributes(apart.attributes, read.attributes));
	CHECK(sameUserdata(apart.userdata, read.userdata));
	// a section without a block
	CHECK_FALSE(reader.ReadApart(*scene::shape_blocks::SectionTile(6, 251, 250), apart, reason));
	CHECK_FALSE(reason.empty());
}

TEST_CASE("world streaming: a job of the streamer runs once on a thread of the streamer, and is finished by the thread handing the loads over") {
	gfx::geometry_streamer streamer;
	auto job{std::make_shared<CountingJob>()};
	streamer.request(job, 10.f);
	// asked for sooner: moved ahead in the queue, not run twice
	streamer.request(job, 5.f);
	CHECK(streamer.finish(std::chrono::seconds{20}) == 0);
	CHECK(job->runs == 1);
	CHECK(job->finishes == 1);
	CHECK(job->runThread != std::this_thread::get_id());
	CHECK(job->finishThread == std::this_thread::get_id());
	// done: asked for again, it isn't run again
	streamer.request(job, 0.f);
	CHECK(streamer.pending() == 0);
	CHECK(streamer.finish(std::chrono::seconds{20}) == 0);
	CHECK(job->runs == 1);
	CHECK(job->finishes == 1);
}

TEST_CASE("world streaming: a streamed bank given its data as it's made goes once unused, the one used since stays, and is read again when it's wanted") {
	auto &streamer{gfx::geometry_streamer::instance()};
	auto const evictafter{Global.modelstreaming_evictafter};
	auto const budget{Global.modelstreaming_budget};
	Global.modelstreaming_evictafter = 1.f;
	Global.modelstreaming_budget = 0;
	auto source{std::make_shared<CountingSource>()};
	source->meshes = scene::shape_blocks::BankData(heldSection());
	streamer.update();
	CpuBank used;
	CpuBank unused;
	for (auto *bank : std::array<CpuBank *, 2>{&used, &unused}) {
		bank->stream_from(source);
		CHECK(bank->state() == gfx::residency::absent);
		bank->create_streamed(GL_TRIANGLES);
		bank->create_streamed(GL_TRIANGLES);
		auto meshes{source->meshes};
		REQUIRE(bank->supply(meshes));
		CHECK(bank->state() == gfx::residency::resident);
		CHECK(bank->data_bytes() > 0);
	}
	// a bank with its data doesn't take it again
	auto again{source->meshes};
	CHECK_FALSE(used.supply(again));
	// one of them used again after a while; past modelstreaming.evictafter the other one goes
	std::this_thread::sleep_for(std::chrono::milliseconds{700});
	streamer.update();
	used.touch(0.f);
	std::this_thread::sleep_for(std::chrono::milliseconds{700});
	streamer.update();
	CHECK(used.state() == gfx::residency::resident);
	CHECK(unused.state() == gfx::residency::absent);
	CHECK(unused.data_bytes() == 0);
	CHECK(source->loads == 0);
	// wanted again: not drawn till its data is read from the source once more
	CHECK_FALSE(unused.ready(0.f));
	CHECK(streamer.finish(std::chrono::seconds{20}) == 0);
	CHECK(unused.state() == gfx::residency::resident);
	CHECK(source->loads == 1);
	CHECK(unused.ready(0.f));
	CHECK(unused.vertices({0, 1}).size() == source->meshes[0].positions.size());

	streamer.evict_all();
	Global.modelstreaming_evictafter = evictafter;
	Global.modelstreaming_budget = budget;
}
