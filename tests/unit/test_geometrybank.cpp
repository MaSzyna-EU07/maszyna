// characterisation of the geometry of the renderers before it goes to the graphics card (rendering/geometrybank.h): the vertices as
// the files keep them, their tangents and indices, the chunks of a bank and the manager of the banks

#include "stdafx.h"
#include "doctest.h"

#include "light_stubs.h"

#include "model/vertex.h"
#include "rendering/geometrybank.h"
#include "rendering/geometrystreamer.h"
#include "utilities/Globals.h"

#include <array>
#include <atomic>
#include <cstdint>
#include <format>
#include <limits>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace {

// the banks of the renderers let go of what they made of a chunk or make it anew; this one writes down what it was told
class NotingBank final : public gfx::geometry_bank {
  public:
	explicit NotingBank(std::vector<std::string> &Notes, std::uint32_t const Group = 0, std::uint32_t const Apart = 0) : m_notes{Notes}, m_group{Group}, m_apart{Apart} {}

  private:
	void create_(gfx::geometry_handle const &Geometry) override { m_notes.push_back(std::format("create {}", Geometry.chunk)); }
	void replace_(gfx::geometry_handle const &Geometry) override { m_notes.push_back(std::format("replace {}", Geometry.chunk)); }
	auto draw_(gfx::geometry_handle const &Geometry, gfx::stream_units const & /*Units*/, unsigned int const Streams) -> std::size_t override {
		m_notes.push_back(std::format("draw {} {}", Geometry.chunk, Streams));
		return Geometry.chunk * 10;
	}
	auto draw_group_() const -> std::uint32_t override { return m_group; }
	auto drawn_apart_(gfx::geometry_handle const &Geometry) const -> bool override { return Geometry.chunk == m_apart; }
	void release_() override { m_notes.emplace_back("release"); }

	std::vector<std::string> &m_notes;
	std::uint32_t m_group;
	std::uint32_t m_apart; // the chunk drawn from other buffers than the rest
};

using notes = std::vector<std::string>;

gfx::basic_vertex vertex(glm::vec3 const &Position, glm::vec3 const &Normal, glm::vec2 const &Texture) {
	gfx::basic_vertex made{Position, Normal, Texture};
	made.tangent = glm::vec4{0.f};
	return made;
}

// vertices along the x axis from First on, a metre apart
gfx::vertex_array row(int const First, int const Count) {
	gfx::vertex_array vertices;
	for (int idx = First; idx < First + Count; ++idx)
		vertices.push_back(vertex({static_cast<float>(idx), 0.f, 0.f}, {0.f, 1.f, 0.f}, {0.f, 0.f}));
	return vertices;
}

// where along the x axis the vertices are
std::vector<int> places(gfx::vertex_array const &Vertices) {
	std::vector<int> result;
	for (auto const &one : Vertices)
		result.push_back(static_cast<int>(one.position.x));
	return result;
}

// a square in the x-y plane, its texture running along x and y; Turned: the texture runs against x
gfx::vertex_array square(bool const Turned = false) {
	gfx::vertex_array vertices;
	for (auto const &corner : std::array<glm::vec2, 4>{{{0.f, 0.f}, {1.f, 0.f}, {0.f, 1.f}, {1.f, 1.f}}})
		vertices.push_back(vertex({corner, 0.f}, {0.f, 0.f, 1.f}, {Turned ? -corner.x : corner.x, corner.y}));
	return vertices;
}

bool alike(glm::vec4 const &Left, glm::vec4 const &Right) { return glm::length(Left - Right) < 1e-5f; }
bool alike(glm::vec3 const &Left, glm::vec3 const &Right) { return glm::length(Left - Right) < 1e-5f; }

bool is(gfx::geometry_handle const &Handle, std::uint32_t const Bank, std::uint32_t const Chunk) { return (Handle.bank == Bank) && (Handle.chunk == Chunk); }

// a compact chunk of three vertices along the x axis
struct compact_data {
	gfx::index_array indices{0u, 1u, 2u};
	gfx::position_array positions{{0.f, 0.f, 0.f}, {1.f, 0.f, 0.f}, {2.f, 0.f, 0.f}};
	gfx::compact_array attributes = gfx::compact_array(3);
	gfx::userdata_array userdata;
};

// the data of a streamed bank of one chunk
gfx::bank_data streamed_data(int const Vertices) {
	gfx::bank_data data(1);
	data[0].vertices = row(0, Vertices);
	return data;
}

class Source final : public gfx::geometry_source {
  public:
	auto load(gfx::bank_data &Data, bool const Plain, std::string & /*Error*/) const -> bool override {
		m_plain = Plain;
		++m_loads;
		Data = streamed_data(4);
		return true;
	}
	auto name() const -> std::string const & override { return m_label; }
	// how many times the data was loaded, and whether as basic_vertex the last time
	int loads() const { return m_loads; }
	bool plain() const { return m_plain; }

  private:
	// a source is loaded from any thread
	mutable std::atomic<int> m_loads{0};
	mutable std::atomic<bool> m_plain{false};
	std::string m_label{"a test bank"};
};

// the process-wide streamer keeps the address of a bank which got its data: let go of before the bank goes, so declared after it
struct forget_banks {
	forget_banks() = default;
	~forget_banks() { gfx::geometry_streamer::instance().evict_all(); }
	forget_banks(forget_banks const &) = delete;
	forget_banks &operator=(forget_banks const &) = delete;
};

} // namespace

TEST_CASE("vertices: put around an origin and back, the double precision of the world kept by the origin") {
	world_vertex const world{{6'400'000.5, 2.0, -3.0}, {0.f, 1.f, 0.f}, {0.25f, 0.75f}};
	glm::dvec3 const origin{6'400'000.0, 0.0, 0.0};
	auto const local{gfx::basic_vertex::convert(world, origin)};
	CHECK(local.position == glm::vec3{0.5f, 2.f, -3.f});
	CHECK(local.normal == glm::vec3{0.f, 1.f, 0.f});
	CHECK(local.texture == glm::vec2{0.25f, 0.75f});
	CHECK(local.tangent == glm::vec4{0.f});
	auto const back{local.to_world(origin)};
	CHECK(back.position == world.position);
	CHECK(back.normal == world.normal);
	CHECK(back.texture == world.texture);
	CHECK(local.to_world().position == glm::dvec3{0.5, 2.0, -3.0});
}

TEST_CASE("vertices: written whole and packed, with the tangent and without it") {
	auto written{vertex({1.5f, -2.f, 0.25f}, {0.f, -1.f, 0.f}, {0.5f, -4.f})};
	written.tangent = {1.f, 0.f, 0.f, -1.f};
	for (bool const tangent : {false, true}) {
		CAPTURE(tangent);
		std::stringstream whole;
		written.serialize(whole, tangent);
		CHECK(whole.str().size() == (tangent ? 48 : 32));
		auto read{vertex({}, {}, {})};
		read.deserialize(whole, tangent);
		CHECK(read.position == written.position);
		CHECK(read.normal == written.normal);
		CHECK(read.texture == written.texture);
		CHECK(read.tangent == (tangent ? written.tangent : glm::vec4{0.f}));

		// halves for the place and the texture, ten bits for each part of the directions
		std::stringstream packed;
		written.serialize_packed(packed, tangent);
		CHECK(packed.str().size() == (tangent ? 20 : 16));
		read = vertex({}, {}, {});
		read.deserialize_packed(packed, tangent);
		CHECK(read.position == written.position);
		CHECK(alike(read.normal, written.normal));
		CHECK(read.texture == written.texture);
		CHECK(alike(read.tangent, tangent ? written.tangent : glm::vec4{0.f}));
	}
}

TEST_CASE("vertices: the user data written whole and packed") {
	gfx::vertex_userdata const written{{1.f, 0.5f, -0.25f, 2.f}};
	std::stringstream whole;
	written.serialize(whole);
	CHECK(whole.str().size() == 16);
	gfx::vertex_userdata read{glm::vec4{0.f}};
	read.deserialize(whole);
	CHECK(read.data == written.data);
	std::stringstream packed;
	written.serialize_packed(packed);
	CHECK(packed.str().size() == 8);
	read.data = glm::vec4{0.f};
	read.deserialize_packed(packed);
	CHECK(read.data == written.data);
}

TEST_CASE("tangents: along the texture, the hand told by its other direction, for each kind of geometry") {
	gfx::index_array const none;
	SUBCASE("a strip") {
		auto vertices{square()};
		gfx::calculate_tangents(vertices, none, GL_TRIANGLE_STRIP);
		for (auto const &one : vertices)
			CHECK(alike(one.tangent, {1.f, 0.f, 0.f, 1.f}));
	}
	SUBCASE("a strip with the texture mirrored") {
		auto vertices{square(true)};
		gfx::calculate_tangents(vertices, none, GL_TRIANGLE_STRIP);
		for (auto const &one : vertices)
			CHECK(alike(one.tangent, {-1.f, 0.f, 0.f, -1.f}));
	}
	SUBCASE("a fan") {
		auto vertices{square()};
		std::swap(vertices[2], vertices[3]);
		gfx::calculate_tangents(vertices, none, GL_TRIANGLE_FAN);
		for (auto const &one : vertices)
			CHECK(alike(one.tangent, {1.f, 0.f, 0.f, 1.f}));
	}
	SUBCASE("triangles, a vertex left over in none of them") {
		auto vertices{square()};
		gfx::calculate_tangents(vertices, none, GL_TRIANGLES);
		for (int idx = 0; idx < 3; ++idx)
			CHECK(alike(vertices[idx].tangent, {1.f, 0.f, 0.f, 1.f}));
		CHECK(alike(vertices[3].tangent, {0.f, 1.f, 0.f, 1.f})); // any direction across its normal
	}
	SUBCASE("indexed triangles") {
		auto vertices{square()};
		gfx::calculate_tangents(vertices, {0u, 1u, 2u, 2u, 1u, 3u}, GL_TRIANGLES);
		for (auto const &one : vertices)
			CHECK(alike(one.tangent, {1.f, 0.f, 0.f, 1.f}));
	}
}

TEST_CASE("tangents: lines, no vertices and vertices which have them are left as they are") {
	gfx::vertex_array empty;
	gfx::calculate_tangents(empty, {}, GL_TRIANGLES);
	CHECK(empty.empty());
	auto lines{square()};
	gfx::calculate_tangents(lines, {}, GL_LINES);
	CHECK(lines[0].tangent == glm::vec4{0.f});
	// told by the first of them
	auto ready{square()};
	ready[0].tangent = {0.f, 1.f, 0.f, 1.f};
	gfx::calculate_tangents(ready, {}, GL_TRIANGLE_STRIP);
	CHECK(ready[0].tangent == glm::vec4{0.f, 1.f, 0.f, 1.f});
	CHECK(ready[1].tangent == glm::vec4{0.f});
}

TEST_CASE("tangents: across the normal and never NaN, also where the texture runs nowhere") {
	auto leaning{square()};
	for (auto &one : leaning)
		one.normal = {0.6f, 0.f, 0.8f};
	gfx::calculate_tangents(leaning, {}, GL_TRIANGLE_STRIP);
	CHECK(alike(leaning[0].tangent, {0.8f, 0.f, -0.6f, 1.f}));

	// all the vertices at one spot of the texture
	auto const tangent = [](glm::vec3 const &Normal) {
		auto vertices{square()};
		for (auto &one : vertices) {
			one.normal = Normal;
			one.texture = {0.5f, 0.5f};
		}
		gfx::calculate_tangents(vertices, {}, GL_TRIANGLE_STRIP);
		return vertices[0].tangent;
	};
	CHECK(alike(tangent({0.f, 0.f, 1.f}), {0.f, 1.f, 0.f, 1.f}));
	CHECK(alike(tangent({1.f, 0.f, 0.f}), {0.f, 0.f, 1.f, 1.f}));
	CHECK(alike(tangent({0.f, 0.f, 0.f}), {1.f, 0.f, 0.f, 1.f})); // no normal either
}

TEST_CASE("tangents: those read without a direction get one across the normal, the others stay as they were read") {
	auto constexpr nan{std::numeric_limits<float>::quiet_NaN()};
	auto constexpr infinity{std::numeric_limits<float>::infinity()};
	auto const repaired = [](glm::vec3 const &Normal, glm::vec4 const &Tangent) {
		gfx::vertex_array vertices{vertex({}, Normal, {})};
		vertices[0].tangent = Tangent;
		gfx::repair_tangents(vertices);
		return vertices[0].tangent;
	};
	glm::vec3 const up{0.f, 0.f, 1.f};
	CHECK(alike(repaired(up, {nan, nan, nan, 1.f}), {0.f, 1.f, 0.f, 1.f}));
	CHECK(alike(repaired(up, {nan, nan, nan, -1.f}), {0.f, 1.f, 0.f, -1.f})); // the hand is kept
	CHECK(alike(repaired(up, {1.f, 0.f, nan, 1.f}), {0.f, 1.f, 0.f, 1.f}));
	CHECK(alike(repaired(up, {infinity, 0.f, 0.f, 1.f}), {0.f, 1.f, 0.f, 1.f}));
	CHECK(alike(repaired(up, {0.f, 0.f, 0.f, nan}), {0.f, 1.f, 0.f, 1.f}));
	CHECK(alike(repaired(up, {0.f, 0.f, 1.f, 1.f}), {0.f, 1.f, 0.f, 1.f})); // along the normal
	CHECK(alike(repaired({nan, nan, nan}, {nan, nan, nan, 1.f}), {1.f, 0.f, 0.f, 1.f}));
	// neither made a unit long nor put across the normal: that is up to the shader, as before
	CHECK(repaired(up, {0.5f, 0.f, 0.25f, -1.f}) == glm::vec4{0.5f, 0.f, 0.25f, -1.f});
	CHECK(repaired(up, {1.f, 0.f, 0.f, 0.f}) == glm::vec4{1.f, 0.f, 0.f, 0.f});
}

TEST_CASE("vertices at the same place: each points to the next one, as a search through all of them finds it") {
	std::mt19937 engine{1394}; // NOSONAR: the same vertices in each run of the test
	std::uniform_int_distribution coordinate{-1, 1};
	gfx::vertex_array vertices;
	for (int idx = 0; idx < 300; ++idx)
		vertices.push_back(vertex({static_cast<float>(coordinate(engine)), 0.5f * static_cast<float>(coordinate(engine)), static_cast<float>(coordinate(engine))}, {0.f, 1.f, 0.f}, {0.f, 0.f}));
	vertices[7].position = {0.f, -0.f, 0.f}; // the sign of a zero makes no difference
	vertices[9].position = {-0.f, 0.f, -0.f};
	vertices[20].position.y = std::numeric_limits<float>::quiet_NaN(); // the same place as none, not even its own
	vertices[21].position = vertices[20].position;
	auto const next{gfx::vertices_at_same_place(vertices, 290)};
	REQUIRE(next.size() == 290);
	for (int idx = 0; idx < 290; ++idx) {
		auto found{idx + 1};
		while (found < 290 && vertices[found].position != vertices[idx].position)
			++found;
		CAPTURE(idx);
		CHECK(next[idx] == (found < 290 ? found : -1));
	}
	CHECK(next[20] == -1);
	CHECK(gfx::vertices_at_same_place(vertices, 0).empty());
}

TEST_CASE("indices: alike vertices joined, the first of them kept, in the order they come in") {
	auto vertices{row(0, 5)};
	vertices[2].position.x = 0.f;
	vertices[4].position.x = 1.f;
	gfx::index_array indices;
	gfx::userdata_array userdata;
	gfx::calculate_indices(indices, vertices, userdata);
	CHECK(indices == gfx::index_array{0u, 1u, 0u, 2u, 1u});
	CHECK(places(vertices) == std::vector{0, 1, 3});
	CHECK(userdata.empty());
}

TEST_CASE("indices: a vertex of another normal, texture or user data stays apart, the difference of rounding doesn't count") {
	auto vertices{row(0, 1)};
	vertices.resize(5, vertices[0]);
	vertices[1].normal = {1.f, 0.f, 0.f};
	vertices[2].texture = {0.5f, 0.f};
	vertices[3].position.x = 5e-6f;
	gfx::userdata_array userdata(5, gfx::vertex_userdata{glm::vec4{0.f}});
	userdata[4].data.x = 1.f;
	gfx::index_array indices;
	gfx::calculate_indices(indices, vertices, userdata);
	CHECK(indices == gfx::index_array{0u, 1u, 2u, 0u, 3u});
	CHECK(vertices.size() == 4);
	REQUIRE(userdata.size() == 4);
	CHECK(userdata[3].data.x == 1.f);
}

TEST_CASE("indices: the tolerance grows with the scale, and only the vertices near in the list are looked at") {
	auto const joined = [](float const Shift, float const Scale) {
		auto vertices{row(0, 1)};
		vertices.push_back(vertices[0]);
		vertices[1].position.x = Shift;
		gfx::index_array indices;
		gfx::userdata_array userdata;
		gfx::calculate_indices(indices, vertices, userdata, Scale);
		return vertices.size() == 1;
	};
	CHECK_FALSE(joined(5e-5f, 1.f));
	CHECK(joined(5e-5f, 10.f));

	test::setting const range{Global.iConvertIndexRange, 2};
	auto vertices{row(0, 4)};
	vertices[1].position.x = 0.f;
	vertices[3].position.x = 0.f;
	gfx::index_array indices;
	gfx::userdata_array userdata;
	gfx::calculate_indices(indices, vertices, userdata);
	CHECK(indices == gfx::index_array{0u, 0u, 1u, 2u});
}

TEST_CASE("compact vertices: the normal and the tangent are those of the turn, the hand is the sign of its w") {
	gfx::position_array const positions{{1.f, 2.f, 3.f}, {}, {}, {}, {}};
	gfx::compact_array attributes(4); // the fifth place has none, so it's left out
	attributes[0].texture = {0.25f, 0.5f};
	attributes[1].qtangent = {0, 0, 0, -32767};
	attributes[2].qtangent = {32767, 0, 0, 0}; // half a turn around x
	attributes[3].qtangent = {0, 0, 0, 0}; // no turn at all
	auto const vertices{gfx::decode_compact(positions, attributes)};
	REQUIRE(vertices.size() == 4);
	CHECK(vertices[0].position == glm::vec3{1.f, 2.f, 3.f});
	CHECK(vertices[0].texture == glm::vec2{0.25f, 0.5f});
	CHECK(alike(vertices[0].normal, {0.f, 0.f, 1.f}));
	CHECK(alike(vertices[0].tangent, {1.f, 0.f, 0.f, 1.f}));
	CHECK(alike(vertices[1].normal, {0.f, 0.f, 1.f}));
	CHECK(alike(vertices[1].tangent, {1.f, 0.f, 0.f, -1.f}));
	CHECK(alike(vertices[2].normal, {0.f, 0.f, -1.f}));
	CHECK(alike(vertices[2].tangent, {1.f, 0.f, 0.f, 1.f}));
	CHECK(alike(vertices[3].normal, {0.f, 0.f, 1.f}));
	CHECK(alike(vertices[3].tangent, {1.f, 0.f, 0.f, 1.f}));
}

TEST_CASE("geometry bank: the chunks take the data given, numbered from one, none made of no vertices") {
	notes told;
	NotingBank bank{told};
	gfx::userdata_array userdata;
	gfx::vertex_array empty;
	CHECK(is(bank.create(empty, userdata, GL_TRIANGLES), 0, 0));
	gfx::index_array indices{0u, 1u, 2u};
	CHECK(is(bank.create(indices, empty, userdata, GL_TRIANGLES), 0, 0));
	CHECK(indices.size() == 3);

	auto vertices{row(0, 3)};
	auto const first{bank.create(vertices, userdata, GL_TRIANGLE_STRIP)};
	CHECK(is(first, 0, 1));
	CHECK(vertices.empty());
	vertices = row(3, 3);
	userdata.resize(3, gfx::vertex_userdata{glm::vec4{1.f}});
	auto const second{bank.create(indices, vertices, userdata, GL_TRIANGLES)};
	CHECK(is(second, 0, 2));
	CHECK(indices.empty());
	CHECK(userdata.empty());
	CHECK(told == notes{"create 1", "create 2"});

	CHECK(places(bank.vertices(first)) == std::vector{0, 1, 2});
	CHECK(bank.indices(first).empty());
	CHECK(places(bank.vertices(second)) == std::vector{3, 4, 5});
	CHECK(bank.indices(second) == gfx::index_array{0u, 1u, 2u});
	CHECK(bank.userdata(second).size() == 3);
	CHECK(bank.positions(second)[1] == glm::vec3{4.f, 0.f, 0.f});
	CHECK(bank.type(first) == GL_TRIANGLE_STRIP);
	CHECK(bank.primitive(second) == GL_TRIANGLES);
	for (std::uint32_t const nothing : {0u, 3u}) {
		CHECK(bank.type({0, nothing}) == 0);
		CHECK(bank.primitive({0, nothing}) == gfx::geometry_bank::no_primitive);
	}
}

TEST_CASE("geometry bank: the vertices of a chunk replaced, all of them or from one on, and added at its end") {
	notes told;
	NotingBank bank{told};
	gfx::userdata_array userdata;
	auto vertices{row(0, 3)};
	auto const chunk{bank.create(vertices, userdata, GL_LINES)};
	told.clear();

	vertices = row(10, 3);
	CHECK(bank.replace(vertices, userdata, chunk));
	CHECK(places(bank.vertices(chunk)) == std::vector{10, 11, 12});
	CHECK(places(vertices) == std::vector{0, 1, 2}); // as many as there were: the old ones are given back

	vertices = row(20, 1);
	CHECK(bank.replace(vertices, userdata, chunk, 1));
	CHECK(places(bank.vertices(chunk)) == std::vector{10, 20}); // the chunk ends with the last one given

	vertices = row(30, 2);
	CHECK(bank.append(vertices, userdata, chunk));
	CHECK(places(bank.vertices(chunk)) == std::vector{10, 20, 30, 31});

	vertices = row(40, 1);
	CHECK(bank.replace(vertices, userdata, chunk, 6));
	CHECK(places(bank.vertices(chunk)) == std::vector{10, 20, 30, 31, 0, 0, 40}); // blank ones in between
	CHECK(told == notes{"replace 1", "replace 1", "replace 1", "replace 1"});

	for (std::uint32_t const nothing : {0u, 2u}) {
		CHECK_FALSE(bank.replace(vertices, userdata, {0, nothing}));
		CHECK_FALSE(bank.append(vertices, userdata, {0, nothing}));
		bank.erase({0, nothing});
	}
	CHECK(told.size() == 4);
}

TEST_CASE("geometry bank: an indexed chunk is replaced only by one of the same counts") {
	notes told;
	NotingBank bank{told};
	gfx::userdata_array userdata;
	auto vertices{row(0, 3)};
	gfx::index_array indices{0u, 1u, 2u};
	auto const chunk{bank.create(indices, vertices, userdata, GL_TRIANGLES)};
	told.clear();

	vertices = row(10, 3);
	indices = {2u, 1u, 0u};
	CHECK_FALSE(bank.replace(indices, vertices, userdata, {0, 2}));
	CHECK(bank.replace(indices, vertices, userdata, chunk));
	CHECK(places(bank.vertices(chunk)) == std::vector{10, 11, 12});
	CHECK(bank.indices(chunk) == gfx::index_array{2u, 1u, 0u});

	indices = {0u, 1u, 2u, 2u, 1u, 0u};
	CHECK_FALSE(bank.replace(indices, vertices, userdata, chunk));
	indices = {0u, 1u, 2u};
	vertices = row(20, 4);
	CHECK_FALSE(bank.replace(indices, vertices, userdata, chunk));
	vertices = row(20, 3);
	userdata.resize(3);
	CHECK_FALSE(bank.replace(indices, vertices, userdata, chunk));
	CHECK(places(bank.vertices(chunk)) == std::vector{10, 11, 12});
	CHECK(told == notes{"replace 1"});
}

TEST_CASE("geometry bank: a chunk erased is empty and keeps its number, a bank cleared starts anew") {
	notes told;
	NotingBank bank{told};
	gfx::userdata_array userdata;
	auto vertices{row(0, 3)};
	auto const first{bank.create(vertices, userdata, GL_LINES)};
	vertices = row(5, 2);
	auto const second{bank.create(vertices, userdata, GL_LINES)};
	told.clear();

	bank.erase(first);
	bank.erase(first); // nothing left to erase
	CHECK(told == notes{"replace 1"});
	CHECK(bank.vertices(first).empty());
	CHECK(places(bank.vertices(second)) == std::vector{5, 6});

	bank.clear();
	CHECK(told == notes{"replace 1", "release"});
	CHECK(bank.type(second) == 0);
	vertices = row(7, 1);
	CHECK(is(bank.create(vertices, userdata, GL_POINTS), 0, 1));
}

TEST_CASE("geometry bank: a compact chunk gives its vertices when they're read, and turns plain when it's changed") {
	notes told;
	NotingBank bank{told};
	compact_data data;
	data.attributes.pop_back();
	CHECK(is(bank.create_compact(data.indices, data.positions, data.attributes, data.userdata, GL_TRIANGLES), 0, 0)); // the counts differ
	data = {};
	auto const chunk{bank.create_compact(data.indices, data.positions, data.attributes, data.userdata, GL_TRIANGLES)};
	CHECK(is(chunk, 0, 1));
	CHECK(data.positions.empty());

	CHECK(bank.positions(chunk).size() == 3);
	CHECK(places(bank.vertices(chunk)) == std::vector{0, 1, 2});
	CHECK(alike(bank.vertices(chunk)[1].normal, {0.f, 0.f, 1.f}));
	CHECK(bank.indices(chunk).size() == 3);

	auto vertices{row(8, 1)};
	CHECK(bank.append(vertices, data.userdata, chunk));
	CHECK(places(bank.vertices(chunk)) == std::vector{0, 1, 2, 8});
	CHECK(bank.positions(chunk).size() == 4);
	bank.erase(chunk);
	CHECK(bank.positions(chunk).empty());
}

TEST_CASE("geometry bank: drawn chunk by chunk, unless the bank knows better") {
	notes told;
	NotingBank bank{told};
	gfx::userdata_array userdata;
	std::vector<gfx::geometry_handle> chunks;
	for (int idx = 0; idx < 2; ++idx) {
		auto vertices{row(idx, 3)};
		chunks.push_back(bank.create(vertices, userdata, GL_TRIANGLES));
	}
	told.clear();
	gfx::stream_units const units;
	CHECK(bank.draw(chunks[1], units, gfx::color_streams) == 20);
	CHECK(bank.draw_instanced(chunks[0], units, 0, 5) == 0);
	CHECK(bank.draw_instanced(chunks[0], units, 2, 5) == 20);
	CHECK(bank.draw_batch(chunks.data(), chunks.data() + chunks.size(), units) == 30);
	CHECK(bank.draw(chunks.begin(), chunks.end(), units) == 30);
	CHECK(told == notes{"draw 2 13", "draw 1 11", "draw 1 11", "draw 1 11", "draw 2 11", "draw 1 11", "draw 2 11"});
	gfx::indirect_source source;
	CHECK_FALSE(bank.indirect_source(chunks[0], source));
	CHECK_FALSE(bank.draw_indirect_multi(chunks[0], 0, 1, 20));
	CHECK(bank.draw_group() == 0);
	CHECK_FALSE(bank.drawn_apart(chunks[0]));
}

TEST_CASE("geometry bank: a streamed bank is empty until it's given its data, once") {
	notes told;
	NotingBank bank{told};
	forget_banks const forget{};
	auto const source{std::make_shared<Source>()};
	CHECK_FALSE(bank.streamed());
	CHECK(bank.ready());
	gfx::bank_data nothing;
	CHECK_FALSE(bank.supply(nothing)); // not a streamed one
	bank.stream_from(source);
	auto const chunk{bank.create_streamed(GL_TRIANGLES)};
	CHECK(bank.streamed());
	CHECK(bank.state() == gfx::residency::absent);
	CHECK_FALSE(bank.supply(nothing)); // the data of another number of chunks

	auto data{streamed_data(2)};
	CHECK(bank.supply(data));
	CHECK(bank.state() == gfx::residency::resident);
	CHECK(bank.ready());
	CHECK(bank.data_bytes() >= 2 * sizeof(gfx::basic_vertex));
	data = streamed_data(3);
	CHECK_FALSE(bank.supply(data));
	CHECK(places(bank.vertices(chunk)) == std::vector{0, 1});
	CHECK(source->loads() == 0);

	bank.clear(); // the chunks of a streamed bank stay
	CHECK(bank.type(chunk) == GL_TRIANGLES);

	auto const epoch{bank.epoch()};
	bank.evict();
	CHECK(bank.state() == gfx::residency::absent);
	CHECK(bank.epoch() != epoch);
	CHECK(bank.data_bytes() == 0);
	// loaded by whoever reads it
	CHECK(places(bank.vertices(chunk)) == std::vector{0, 1, 2, 3});
	CHECK(source->loads() == 1);
	CHECK(source->plain()); // this bank doesn't take the compact layout
}

TEST_CASE("geometry bank: the load of the streamer counts only for the bank as it was when it was begun") {
	notes told;
	NotingBank bank{told};
	bank.stream_from(std::make_shared<Source>());
	auto const chunk{bank.create_streamed(GL_TRIANGLES)};
	auto data{streamed_data(3)};
	CHECK_FALSE(bank.adopt(data, bank.epoch())); // no load begun

	CHECK(bank.begin_load(0.5f));
	CHECK_FALSE(bank.begin_load(0.25f)); // under way
	CHECK(bank.state() == gfx::residency::loading);
	CHECK_FALSE(bank.ready(1.f)); // wanted no sooner than it was, so it isn't asked for again
	CHECK_FALSE(bank.settled(1.f));
	CHECK_FALSE(bank.adopt(data, bank.epoch() + 1));
	CHECK_FALSE(bank.fail_load(bank.epoch() + 1));
	CHECK(bank.fail_load(bank.epoch()));
	CHECK(bank.state() == gfx::residency::failed);
	CHECK(bank.failures() == 1);
	CHECK_FALSE(bank.ready());
	CHECK(bank.settled(0.f)); // what is drawn with it goes without it
	CHECK_FALSE(bank.begin_load(0.f)); // not until it's tried again

	NotingBank other{told};
	other.stream_from(std::make_shared<Source>());
	other.create_streamed(GL_TRIANGLES);
	CHECK(other.begin_load(0.f));
	CHECK(other.adopt(data, other.epoch()));
	CHECK(other.state() == gfx::residency::resident);
	CHECK(places(other.vertices(chunk)) == std::vector{0, 1, 2});
}

TEST_CASE("geometry banks: chunks are named by their bank and number, and drawn by the banks they're in") {
	notes first;
	notes second;
	gfx::geometrybank_manager banks;
	auto const one{banks.register_bank(std::make_unique<NotingBank>(first, 0u, 2u))};
	auto const other{banks.register_bank(std::make_unique<NotingBank>(second, 7u))};
	CHECK(is(one, 1, 0));
	CHECK(is(other, 2, 0));

	gfx::userdata_array userdata;
	gfx::vertex_array vertices;
	CHECK(is(banks.create_chunk(vertices, userdata, one, GL_TRIANGLES), 0, 0));
	vertices = row(0, 3);
	auto const a{banks.create_chunk(vertices, userdata, one, GL_TRIANGLES)};
	vertices = row(3, 3);
	gfx::index_array indices{0u, 1u, 2u};
	auto const b{banks.create_chunk(indices, vertices, userdata, one, GL_TRIANGLES)};
	compact_data data;
	auto const c{banks.create_chunk_compact(data.indices, data.positions, data.attributes, data.userdata, other, GL_TRIANGLE_FAN)};
	CHECK(is(a, 1, 1));
	CHECK(is(b, 1, 2));
	CHECK(is(c, 2, 1));
	CHECK(places(banks.vertices(b)) == std::vector{3, 4, 5});
	CHECK(banks.indices(b).size() == 3);
	CHECK(banks.positions(c).size() == 3);
	CHECK(banks.userdata(a).empty());
	CHECK(banks.type(c) == GL_TRIANGLE_FAN);
	CHECK(banks.primitive(c) == GL_TRIANGLE_FAN);
	first.clear();
	second.clear();

	gfx::geometry_handle const none{};
	banks.draw(none);
	banks.draw_instanced(none, 3, 0);
	banks.draw_instanced(a, 0, 0);
	CHECK(banks.primitives_count() == 0);
	banks.draw(b);
	CHECK(banks.primitives_count() == 20);
	// the neighbours of one bank go to it together, those of none are passed over
	std::array const batch{none, a, b, c, none, a};
	banks.draw_batch(batch.data(), batch.data() + batch.size());
	CHECK(first == notes{"draw 2 11", "draw 1 11", "draw 2 11", "draw 1 11"});
	CHECK(second == notes{"draw 1 11"});
	CHECK(banks.primitives_count() == 70);

	// chunks go into one multi draw when their banks share the buffers, those of a bank of its own only with each other
	CHECK(banks.draw_group(none) == 0);
	CHECK(banks.draw_group(a) == 1);
	CHECK(banks.draw_group(b) == 0x40000001u); // drawn apart from the rest of its bank
	CHECK(banks.draw_group(c) == 0x80000007u);

	auto const memory{banks.memory()};
	CHECK(memory.banks == 2);
	CHECK(memory.vertices.count == 3);
	CHECK(memory.vertices.bytes >= 6 * sizeof(gfx::basic_vertex) + 3 * (sizeof(glm::vec3) + sizeof(gfx::compact_attributes)));
	CHECK(memory.indices.bytes >= 6 * sizeof(gfx::basic_index));
	CHECK(memory.userdata.bytes == 0);
}

TEST_CASE("geometry banks: a chunk or a bank which isn't there") {
	notes told;
	gfx::geometrybank_manager banks;
	auto const bank{banks.register_bank(std::make_unique<NotingBank>(told))};
	for (std::uint32_t const number : {0u, 2u}) {
		gfx::geometry_handle const nothing{number, 1};
		CHECK(banks.type(nothing) == 0);
		CHECK(banks.primitive(nothing) == gfx::geometry_bank::no_primitive);
		CHECK_FALSE(banks.streamed(nothing));
		CHECK(banks.settled(nothing, 0.f)); // nothing to wait for
		CHECK(is(banks.create_chunk_streamed(nothing, GL_TRIANGLES), 0, 0));
		gfx::bank_data data;
		CHECK_FALSE(banks.supply(nothing, data));
		banks.stream(nothing, std::make_shared<Source>());
		banks.pin(nothing);
		banks.touch(nothing, 0.f);
		banks.mark_used(nothing);
		banks.erase(nothing);
		banks.clear(nothing);
	}
	CHECK(told.empty());

	gfx::userdata_array userdata;
	auto vertices{row(0, 3)};
	auto const chunk{banks.create_chunk(vertices, userdata, bank, GL_LINES)};
	vertices = row(4, 3);
	CHECK(banks.replace(vertices, userdata, chunk));
	vertices = row(9, 1);
	CHECK(banks.append(vertices, userdata, chunk));
	CHECK(places(banks.vertices(chunk)) == std::vector{4, 5, 6, 9});
	banks.erase(chunk);
	CHECK(banks.vertices(chunk).empty());
	banks.clear(bank);
	CHECK(told == notes{"create 1", "replace 1", "replace 1", "replace 1", "release"});
	banks.update(); // a bank which was never drawn has nothing to let go of
	CHECK(told.size() == 5);
}
