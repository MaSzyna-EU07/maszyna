#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

#include "rendering/geometrystreamer.h"
#include "scene/shapeblocks.h"
#include "utilities/Globals.h"

#include <algorithm>
#include <format>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <system_error>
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
	block.Add({0, 3, false, false, 0x11ULL}, triangleMesh(1.f));
	block.Add({0, 4, false, false, 0x22ULL}, gfx::CompactMesh{});
	auto withdata{triangleMesh(5.f)};
	withdata.userdata.assign(withdata.positions.size(), gfx::vertex_userdata{glm::vec4{0.5f, 0.25f, 0.f, 1.f}});
	block.Add({1, 3, true, true, 0x33ULL}, withdata);
	for (std::uint32_t cell = 0; cell < 3; ++cell) {
		auto &node{block.nodes.emplace_back()};
		node.cell = cell;
		node.name = std::format("shape{}", cell);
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
	void create_(gfx::geometry_handle const & /*Geometry*/) override { /* nothing to create: the bank keeps no geometry */ }
	void replace_(gfx::geometry_handle const & /*Geometry*/) override { /* nothing to replace: the bank keeps no geometry */ }
	auto draw_(gfx::geometry_handle const & /*Geometry*/, gfx::stream_units const & /*Units*/, unsigned int const /*Streams*/) -> std::size_t override { return 0; }
	void release_() override { /* nothing to release: the bank keeps no geometry */ }
};

// the meshes of a section, as the block of the cache gives them to its bank: they don't count against modelstreaming.budget; the loads
// fail while Fails is set
class SectionSource final : public gfx::geometry_source {
  public:
	auto load(gfx::bank_data &Data, bool const /*Plain*/, std::string &Error) const -> bool override {
		++loads;
		if (fails) {
			Error = "the file can't be opened";
			return false;
		}
		Data = meshes;
		return true;
	}
	auto name() const -> std::string const & override { return label; }
	auto Budgeted() const -> bool override { return false; }
	gfx::bank_data meshes;
	std::atomic<bool> fails{false};
	mutable std::atomic<int> loads{0};
	std::string label{"the shapes of a test section"};
};

// the eviction settings of the streamer for a test, and the banks of the process-wide streamer let go of at its end, before the banks of
// the test go: declared after them. the clock of the streamer is moved on by the test, not waited for
class StreamingSettings {
  public:
	StreamingSettings(float const Evictafter, int const Budget) {
		Global.modelstreaming_evictafter = Evictafter;
		Global.modelstreaming_budget = Budget;
		gfx::geometry_streamer::instance().update();
	}
	~StreamingSettings() {
		auto &streamer{gfx::geometry_streamer::instance()};
		streamer.finish(std::chrono::seconds{20});
		streamer.evict_all();
		Global.modelstreaming_evictafter = evictafter;
		Global.modelstreaming_budget = budget;
	}
	StreamingSettings(StreamingSettings const &) = delete;
	StreamingSettings &operator=(StreamingSettings const &) = delete;

	// a frame of Milliseconds: the clock moved on, then the update of the frame
	static void Frame(std::uint32_t const Milliseconds) {
		auto &streamer{gfx::geometry_streamer::instance()};
		streamer.advance_clock_for_test(Milliseconds);
		streamer.update();
	}

  private:
	float evictafter{Global.modelstreaming_evictafter};
	int budget{Global.modelstreaming_budget};
};

// a streamed bank of one chunk given Data as it's made
void supplied(CpuBank &Bank, std::shared_ptr<gfx::geometry_source const> Source, gfx::bank_data Data) {
	Bank.stream_from(std::move(Source));
	std::ranges::for_each(Data, [&Bank](gfx::chunk_data const &) { Bank.create_streamed(GL_TRIANGLES); });
	REQUIRE(Bank.supply(Data));
}

// the data of a bank of one chunk of Indices indices
gfx::bank_data indexData(std::size_t const Indices) {
	gfx::bank_data data(1);
	data[0].indices.assign(Indices, 0u);
	data[0].positions.assign(3, glm::vec3{0.f});
	data[0].attributes.resize(3);
	return data;
}

// the file of blocks of l053 with the block of the held section, opened by Reader
void writeHeldFile(std::string const &Path, world_geometry::tile_id const Tile) {
	std::vector<std::pair<world_geometry::tile_id, scene::shape_blocks::SectionBlock>> blocks;
	blocks.emplace_back(Tile, heldSection());
	std::ofstream output{Path, std::ios::binary};
	REQUIRE(scene::shape_blocks::Write(output, blocks, {"grass", "water"}, 1u, 2u).empty());
}

bool sameBlock(scene::shape_blocks::SectionBlock const &Left, scene::shape_blocks::SectionBlock const &Right) {
	return (Left.shapes == Right.shapes) && (Left.nodes == Right.nodes) && (Left.cells == Right.cells) && (Left.positions == Right.positions) && (Left.indices == Right.indices)
	    && sameAttributes(Left.attributes, Right.attributes) && sameUserdata(Left.userdata, Right.userdata);
}

} // namespace

TEST_CASE("world streaming: the data a block gives the streamed bank of its section are the meshes of its shapes (SectionBlock::Mesh(), which RestoreShapes() makes them of), in their order") {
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
	writeHeldFile(path, tile);
	scene::shape_blocks::Reader reader;
	REQUIRE(reader.Open(path, 1u, 2u).empty());
	scene::shape_blocks::SectionBlock read;
	scene::shape_blocks::SectionBlock apart;
	std::string reason;
	REQUIRE(reader.Read(tile, read, reason));
	REQUIRE(reader.ReadApart(tile, apart, reason));
	CHECK(sameBlock(apart, read));
	// a section without a block
	CHECK_FALSE(reader.ReadApart(*scene::shape_blocks::SectionTile(6, 251, 250), apart, reason));
	CHECK_FALSE(reason.empty());
}

TEST_CASE("world streaming: the blocks read apart by the threads of the streamer while the main thread reads them as before are the same") {
	test::scratch_folder folder{"world_streaming_read_apart_threads"};
	auto const path{folder.path("l053.shapes.eu07")};
	auto const tile{*scene::shape_blocks::SectionTile(6, 250, 250)};
	writeHeldFile(path, tile);
	scene::shape_blocks::Reader reader;
	REQUIRE(reader.Open(path, 1u, 2u).empty());
	scene::shape_blocks::SectionBlock expected;
	std::string reason;
	REQUIRE(reader.Read(tile, expected, reason));
	constexpr int rounds{200};
	std::atomic<int> same{0};
	auto const readApart = [&reader, &expected, &same, tile]() {
		for (int round = 0; round < rounds; ++round) {
			scene::shape_blocks::SectionBlock block;
			std::string failure;
			if (reader.ReadApart(tile, block, failure) && sameBlock(block, expected)) {
				++same;
			}
		}
	};
	int sameRead{0};
	{
		std::jthread first{readApart};
		std::jthread second{readApart};
		for (int round = 0; round < rounds; ++round) {
			scene::shape_blocks::SectionBlock block;
			if (reader.Read(tile, block, reason) && sameBlock(block, expected)) {
				++sameRead;
			}
		}
	}
	CHECK(same == 2 * rounds);
	CHECK(sameRead == rounds);
}

TEST_CASE("world streaming: a block can't be read apart from a file cut short or deleted since it was opened, and the reason is given") {
	test::scratch_folder folder{"world_streaming_read_apart_damaged"};
	auto const path{folder.path("l053.shapes.eu07")};
	auto const tile{*scene::shape_blocks::SectionTile(6, 250, 250)};
	writeHeldFile(path, tile);
	scene::shape_blocks::Reader reader;
	REQUIRE(reader.Open(path, 1u, 2u).empty());
	scene::shape_blocks::SectionBlock block;
	std::string reason;
	// cut short: the block lay past the end that's left
	std::error_code error;
	std::filesystem::resize_file(path, 64, error);
	REQUIRE_FALSE(error);
	CHECK_FALSE(reader.ReadApart(tile, block, reason));
	CHECK_FALSE(reason.empty());
	// deleted: where the system lets a file open for reading be deleted (not windows, whose streams don't share the deletion)
	if (std::filesystem::remove(path, error)) {
		reason.clear();
		CHECK_FALSE(reader.ReadApart(tile, block, reason));
		CHECK(reason == "the file can't be opened");
	}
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

TEST_CASE("world streaming: a job dropped by stop() before it was finished is run and finished when it's asked for again after resume()") {
	gfx::geometry_streamer streamer;
	auto job{std::make_shared<CountingJob>()};
	streamer.request(job, 10.f);
	// whether a thread ran it already or not, it wasn't handed over
	streamer.stop();
	CHECK(job->finishes == 0);
	CHECK(streamer.pending() == 0);
	// asked for while stopped: nothing
	streamer.request(job, 10.f);
	CHECK(streamer.pending() == 0);
	streamer.resume();
	streamer.request(job, 10.f);
	CHECK(streamer.finish(std::chrono::seconds{20}) == 0);
	CHECK(job->runs >= 1);
	CHECK(job->finishes == 1);
	CHECK(job->finishThread == std::this_thread::get_id());
}

TEST_CASE("world streaming: a streamed bank given its data as it's made goes once unused, the one used since stays, and is read again when it's wanted") {
	auto source{std::make_shared<SectionSource>()};
	source->meshes = scene::shape_blocks::BankData(heldSection());
	CpuBank used;
	CpuBank unused;
	StreamingSettings const settings{60.f, 0};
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
	StreamingSettings::Frame(40'000);
	used.touch(0.f);
	StreamingSettings::Frame(40'000);
	StreamingSettings::Frame(16);
	CHECK(used.state() == gfx::residency::resident);
	CHECK(unused.state() == gfx::residency::absent);
	CHECK(unused.data_bytes() == 0);
	CHECK(source->loads == 0);
	// wanted again: not drawn till its data is read from the source once more
	CHECK_FALSE(unused.ready(0.f));
	CHECK(gfx::geometry_streamer::instance().finish(std::chrono::seconds{20}) == 0);
	CHECK(unused.state() == gfx::residency::resident);
	CHECK(source->loads == 1);
	CHECK(unused.ready(0.f));
	CHECK(unused.vertices({0, 1}).size() == source->meshes[0].positions.size());
}

TEST_CASE("world streaming: a frame longer than modelstreaming.evictafter doesn't let go of the banks used in the frame before it") {
	auto source{std::make_shared<SectionSource>()};
	source->meshes = scene::shape_blocks::BankData(heldSection());
	CpuBank bank;
	StreamingSettings const settings{30.f, 0};
	supplied(bank, source, source->meshes);
	// used in each frame, as the ring asks for it ahead of the update of the streamer; then a frame of 31 s (a window dragged, a stop
	// in a debugger)
	for (int frame = 0; frame < 3; ++frame) {
		bank.touch(0.f);
		StreamingSettings::Frame(16);
	}
	bank.touch(0.f);
	StreamingSettings::Frame(31'000);
	CHECK(bank.state() == gfx::residency::resident);
	// not used after it: it goes once it wasn't used for longer than that
	StreamingSettings::Frame(16);
	CHECK(bank.state() == gfx::residency::absent);
}

TEST_CASE("world streaming: the banks of the sections don't count against modelstreaming.budget, nor go sooner past it") {
	auto sectionSource{std::make_shared<SectionSource>()};
	auto modelSource{std::make_shared<CountingSource>()};
	CpuBank section;
	CpuBank model;
	CpuBank large;
	StreamingSettings const settings{30.f, 1};
	// the section holds 2 MB, more than the budget; the model a little
	supplied(section, sectionSource, indexData(512 * 1024));
	supplied(model, modelSource, indexData(1024));
	REQUIRE(section.data_bytes() > (std::size_t{1} << 20));
	// unused for 5 s: past the 2 s a model goes after when over the budget, short of modelstreaming.evictafter
	StreamingSettings::Frame(5'000);
	StreamingSettings::Frame(16);
	CHECK(model.state() == gfx::residency::resident);
	CHECK(section.state() == gfx::residency::resident);
	// the models alone past the budget: they go sooner, the section doesn't
	supplied(large, modelSource, indexData(512 * 1024));
	StreamingSettings::Frame(5'000);
	StreamingSettings::Frame(16);
	CHECK(large.state() == gfx::residency::absent);
	CHECK(model.state() == gfx::residency::absent);
	CHECK(section.state() == gfx::residency::resident);
}

TEST_CASE("world streaming: what is drawn with a streamed bank waits for it while it loads, not once a load of it failed") {
	auto source{std::make_shared<SectionSource>()};
	source->meshes = scene::shape_blocks::BankData(heldSection());
	CpuBank plain;
	CpuBank bank;
	StreamingSettings const settings{30.f, 0};
	auto &streamer{gfx::geometry_streamer::instance()};
	// a bank which isn't streamed
	CHECK(plain.settled(0.f));
	bank.stream_from(source);
	bank.create_streamed(GL_TRIANGLES);
	bank.create_streamed(GL_TRIANGLES);
	// absent: asked for, waited for while it loads
	CHECK(bank.state() == gfx::residency::absent);
	CHECK_FALSE(bank.settled(0.f));
	CHECK(bank.state() == gfx::residency::loading);
	CHECK_FALSE(bank.settled(0.f));
	CHECK(streamer.finish(std::chrono::seconds{20}) == 0);
	CHECK(bank.state() == gfx::residency::resident);
	CHECK(bank.settled(0.f));
	// let go of: waited for again
	StreamingSettings::Frame(31'000);
	StreamingSettings::Frame(16);
	REQUIRE(bank.state() == gfx::residency::absent);
	source->fails = true;
	CHECK_FALSE(bank.settled(0.f));
	CHECK(streamer.finish(std::chrono::seconds{20}) == 0);
	// failed: drawn without it
	CHECK(bank.state() == gfx::residency::failed);
	CHECK(bank.failures() == 1);
	CHECK(bank.settled(0.f));
	CHECK_FALSE(bank.ready(0.f));
	// tried again after a while: still drawn without it while that load runs
	source->fails = false;
	StreamingSettings::Frame(6'000);
	CHECK(bank.settled(0.f));
	CHECK(bank.state() == gfx::residency::loading);
	CHECK(bank.settled(0.f));
	CHECK(streamer.finish(std::chrono::seconds{20}) == 0);
	CHECK(bank.state() == gfx::residency::resident);
	CHECK(bank.failures() == 0);
	CHECK(bank.settled(0.f));
	CHECK(source->loads == 3);
}
