#include "stdafx.h"
#include "doctest.h"
#include "world/RailJoints.h"
#include "world/SwitchJoint.h"

#include <array>
#include <cmath>

// the joints of jointed track, world/RailJoints.h: the gap by the temperature, where the joints lie, the strip of the rail cut at them
// and the mesh put into the cut

namespace {

// the rail the simulator falls back on without the files of the profiles
std::vector<glm::vec2> const rail_outline{{0.111f, -0.180f}, {0.046f, -0.150f},  {0.044f, -0.050f},  {0.073f, -0.038f}, {0.072f, -0.010f}, {0.052f, 0.f},
                                           {0.020f, 0.f},     {0.000f, -0.010f},  {-0.001f, -0.038f}, {0.028f, -0.050f}, {0.026f, -0.150f}, {-0.039f, -0.180f}};
double constexpr texture_length{4.0};

// the strip of a straight right rail along +z, in blocks of the lengths given
gfx::vertex_array rail_strip(std::vector<double> const &Blocks)
{
	gfx::vertex_array strip;
	auto from{0.0};
	for (auto const length : Blocks)
	{
		for (auto const &point : rail_outline)
		{
			for (auto const distance : {from, from + length})
			{
				strip.emplace_back(glm::vec3{-0.7175f - point.x, point.y, distance}, glm::vec3{-1.f, 0.f, 0.f}, glm::vec2{0.5f, 1.0 - distance / texture_length});
			}
		}
		from += length;
	}
	return strip;
}

bool all_finite(gfx::vertex_array const &Vertices)
{
	return std::ranges::all_of(Vertices, [](gfx::basic_vertex const &Vertex) {
		return std::isfinite(glm::dot(Vertex.position, Vertex.position)) && std::abs(glm::length(Vertex.normal) - 1.f) < 1e-3f && std::isfinite(Vertex.texture.x + Vertex.texture.y); });
}

} // namespace

TEST_CASE("rail joints: the gap closes in the heat, opens in the cold and stops at the bolts")
{
	// a 25 m rail grows by 0.29 mm for each degree
	CHECK(1000.0 * (rail_joints::gap(25.0, 10.0) - rail_joints::gap(25.0, 20.0)) == doctest::Approx(2.875));
	CHECK(1000.0 * rail_joints::gap(25.0, 20.0) == doctest::Approx(7.19).epsilon(0.01));
	// a longer rail grows more
	CHECK(rail_joints::gap(30.0, 20.0) > rail_joints::gap(25.0, 20.0));
	CHECK(rail_joints::gap(25.0, rail_joints::closing_temperature) == 0.0);
	CHECK(rail_joints::gap(25.0, 60.0) == 0.0);
	CHECK(rail_joints::gap(25.0, -30.0) == rail_joints::most_gap);
}

TEST_CASE("rail joints: the wider the gap, the louder the clatter")
{
	CHECK(rail_joints::clatter(0.0) == doctest::Approx(0.5));
	CHECK(rail_joints::clatter(rail_joints::usual_gap) == doctest::Approx(1.0));
	CHECK(rail_joints::clatter(0.0144) > 1.4);
	// no wider than the bolts let it, whatever is asked
	CHECK(rail_joints::clatter(1.0) == doctest::Approx(rail_joints::clatter(rail_joints::most_gap)));
	CHECK(rail_joints::clatter(rail_joints::most_gap) < 2.0);
	CHECK(rail_joints::clatter(-1.0) == doctest::Approx(0.5));
}

TEST_CASE("rail joints: an axle passes the joint at an end of a switch once, either way")
{
	// only told apart, never looked into
	std::array<char, 2> places{};
	auto const *one{static_cast<TTrack const *>(static_cast<void const *>(&places[0]))};
	auto const *other{static_cast<TTrack const *>(static_cast<void const *>(&places[1]))};
	SwitchJoint const ahead{one, 0, -0.4};
	SwitchJoint const past{one, 0, 0.3};
	CHECK(past.PassedSince(ahead));
	CHECK(ahead.PassedSince(past));
	CHECK_FALSE(past.PassedSince(past));
	CHECK_FALSE(SwitchJoint{one, 0, 5.0}.PassedSince(past));
	// another end or another switch come near, or none seen before
	CHECK_FALSE(SwitchJoint{one, 1, -0.4}.PassedSince(past));
	CHECK_FALSE(SwitchJoint{other, 0, -0.4}.PassedSince(past));
	CHECK_FALSE(past.PassedSince(SwitchJoint{}));
	CHECK_FALSE(SwitchJoint{}.PassedSince(SwitchJoint{}));
	// from one switch straight on to another
	CHECK(SwitchJoint{other, 0, 0.3}.PassedSince(SwitchJoint{one, 1, 0.4}));
	CHECK(SwitchJoint{one, 1, 0.4}.PassedSince(SwitchJoint{other, 0, 0.3}));
	CHECK(SwitchJoint{other, 4, -0.2}.PassedSince(SwitchJoint{one, 1, 0.4}));
	// the wheel set past the joint already, or not yet, as its follower goes on to the other one: told by the sign, not twice
	CHECK_FALSE(SwitchJoint{other, 0, 0.3}.PassedSince(SwitchJoint{one, 1, -0.2}));
	CHECK_FALSE(SwitchJoint{other, 0, -0.2}.PassedSince(SwitchJoint{one, 1, 0.3}));
	CHECK_FALSE(SwitchJoint{other, 3, 0.3, true}.PassedSince(SwitchJoint{one, 1, 0.4, true}));
	// inside of a double slip
	CHECK_FALSE(SwitchJoint{one, 1, 0.3, true}.PassedSince(SwitchJoint{one, 1, -0.4, true}));
}

TEST_CASE("rail joints: a sound distance is a rail only when it is as long as one")
{
	CHECK(rail_joints::jointed(12.0));
	CHECK(rail_joints::jointed(25.0));
	CHECK(rail_joints::jointed(40.0));
	CHECK_FALSE(rail_joints::jointed(-1.0));
	CHECK_FALSE(rail_joints::jointed(0.0));
	CHECK_FALSE(rail_joints::jointed(4.0));
	CHECK_FALSE(rail_joints::jointed(999.0));
}

TEST_CASE("rail joints: they run on across the tracks, one where two tracks meet")
{
	CHECK(rail_joints::places(0.0, 1.0, 60.0, 25.0) == std::vector<double>{0.0, 25.0, 50.0});
	CHECK(rail_joints::places(60.0, 1.0, 40.0, 25.0) == std::vector<double>{15.0});
	// laid against the run: the joints at 75 of it from its end at 100
	CHECK(rail_joints::places(100.0, -1.0, 40.0, 25.0) == std::vector<double>{25.0});
	// tracks as long as the rails, joined either way: each joint once
	CHECK(rail_joints::places(0.0, 1.0, 25.0, 25.0) == std::vector<double>{0.0});
	CHECK(rail_joints::places(50.0, -1.0, 25.0, 25.0) == std::vector<double>{25.0});
	CHECK(rail_joints::places(50.0 + 1e-9, 1.0, 25.0, 25.0).size() == 1);
	CHECK(rail_joints::places(50.0 - 1e-9, 1.0, 25.0, 25.0).size() == 1);
}

TEST_CASE("rail joints: the strip is cut at them and the rest of it stays as it was")
{
	auto const ring{rail_outline.size()};
	auto const whole{rail_strip({10.0, 10.0})};
	auto strip{whole};
	// one within a block, one on the ring between two blocks, one at the end of the track
	auto const sites{rail_joints::cut(strip, ring, texture_length, 0.0, {4.0, 10.0, 20.0})};
	REQUIRE(sites.size() == 3);
	REQUIRE(strip.size() == whole.size() + 3 * 2 * ring);
	CHECK(sites[0].ring.front().position.z == doctest::Approx(4.0));
	CHECK(sites[1].ring.front().position.z == doctest::Approx(10.0).epsilon(0.002));
	CHECK(sites[2].ring.front().position.z == doctest::Approx(20.0).epsilon(0.002));
	CHECK(sites[0].along.z == doctest::Approx(1.0));
	CHECK(sites[0].texturestep == doctest::Approx(-1.0 / texture_length));
	// the blocks leave out just the cuts
	auto left{0.0};
	for (std::size_t first = 0; first < strip.size(); first += 2 * ring)
	{
		CHECK(strip[first + 1].position.z > strip[first].position.z);
		left += strip[first + 1].position.z - strip[first].position.z;
	}
	CHECK(left == doctest::Approx(20.0 - 3 * 2.0 * rail_joints::half_cut).epsilon(1e-5));
	CHECK(strip.front().position == whole.front().position);
	CHECK(strip.back().position == whole.back().position);
	CHECK(all_finite(strip));
}

TEST_CASE("rail joints: a strip with no room or no joints is left alone")
{
	auto const ring{rail_outline.size()};
	auto strip{rail_strip({0.02})};
	auto const size{strip.size()};
	CHECK(rail_joints::cut(strip, ring, texture_length, 0.0, {0.01}).empty());
	CHECK(strip.size() == size);
	CHECK(rail_joints::cut(strip, ring, texture_length, 0.0, {}).empty());
	CHECK(strip.size() == size);
}

TEST_CASE("rail joints: the ends of the rails leave the gap of the temperature between them")
{
	auto const ring{rail_outline.size()};
	auto strip{rail_strip({10.0})};
	auto const sites{rail_joints::cut(strip, ring, texture_length, 0.0, {5.0})};
	REQUIRE(sites.size() == 1);
	for (auto const gap : {0.0, 0.007, rail_joints::most_gap})
	{
		auto const before{rail_joints::rail_end(sites[0], gap, false)};
		auto const after{rail_joints::rail_end(sites[0], gap, true)};
		CHECK(after[0].position.z - before[1].position.z == doctest::Approx(gap).epsilon(0.001));
		// they go on from the strip
		CHECK(before[0].position.z == doctest::Approx(strip[1].position.z));
		CHECK(after[1].position.z == doctest::Approx(strip[2 * ring].position.z));
		CHECK(before[0].texture.y == doctest::Approx(strip[1].texture.y));
	}
}

TEST_CASE("rail joints: the fishplates lie beside the web, under the head and over the foot, on either rail")
{
	auto const ring{rail_outline.size()};
	for (auto const mirrored : {false, true})
	{
		auto strip{rail_strip({10.0})};
		auto sites{rail_joints::cut(strip, ring, texture_length, 0.0, {5.0})};
		REQUIRE(sites.size() == 1);
		auto const side{mirrored ? 1.f : -1.f};
		if (mirrored)
		{
			// the left rail: across the track, its points the other way round
			std::ranges::reverse(sites[0].ring);
			for (auto &vertex : sites[0].ring)
				vertex.position.x = -vertex.position.x;
		}
		gfx::vertex_array triangles;
		REQUIRE(rail_joints::add_fishplates(sites[0], rail_outline, mirrored, triangles));
		CHECK(triangles.size() % 3 == 0);
		CHECK(all_finite(triangles));
		auto extent{0.f};
		for (auto const &vertex : triangles)
		{
			auto const across{side * vertex.position.x - 0.7175f};
			extent = std::max(extent, std::abs(vertex.position.z - 5.f));
			// below the flanges of the wheels, over the foot
			CHECK(vertex.position.y < -0.038f);
			CHECK(vertex.position.y > -0.180f);
			CHECK(across > -0.02f);
			CHECK(across < 0.10f);
		}
		CHECK(extent == doctest::Approx(rail_joints::half_plate).epsilon(1e-4));
		// every face is wound the way it looks
		auto wrong{0};
		for (std::size_t i = 0; i < triangles.size(); i += 3)
		{
			auto const normal{glm::cross(triangles[i + 1].position - triangles[i].position, triangles[i + 2].position - triangles[i].position)};
			wrong += (glm::dot(normal, triangles[i].normal) < -1e-9f ? 1 : 0);
		}
		CHECK(wrong == 0);
	}
}

TEST_CASE("rail joints: the plate of a model is fitted between the head and the foot, on both sides of the web")
{
	auto const ring{rail_outline.size()};
	auto strip{rail_strip({10.0})};
	auto const sites{rail_joints::cut(strip, ring, texture_length, 0.0, {5.0})};
	REQUIRE(sites.size() == 1);
	// a triangle facing out from the web, higher than the room by the rail
	gfx::vertex_array plate;
	for (auto const &point : {glm::vec3{0.02f, 0.f, 0.4f}, glm::vec3{0.02f, 0.f, -0.4f}, glm::vec3{0.02f, 0.2f, -0.4f}})
		plate.emplace_back(point, glm::vec3{1.f, 0.f, 0.f}, glm::vec2{0.25f, 0.75f});
	gfx::vertex_array triangles;
	REQUIRE(rail_joints::add_fishplates(sites[0], rail_outline, false, plate, triangles));
	REQUIRE(triangles.size() == 6);
	CHECK(all_finite(triangles));
	auto const [lowest, highest]{std::ranges::minmax(triangles, {}, [](gfx::basic_vertex const &Vertex) { return Vertex.position.y; })};
	CHECK(lowest.position.y > -0.18f);
	CHECK(highest.position.y < -0.038f);
	CHECK(highest.position.y - lowest.position.y > 0.08f);
	// the web is 28 to 44 mm out of the running edge: one plate inside it and one outside, facing away from it
	CHECK(-triangles[0].position.x - 0.7175f < 0.028f);
	CHECK(triangles[0].normal.x == doctest::Approx(1.f));
	CHECK(-triangles[3].position.x - 0.7175f > 0.044f);
	CHECK(triangles[3].normal.x == doctest::Approx(-1.f));
	// textured as the web of the rail, not as the model
	CHECK(triangles[0].texture != glm::vec2{0.25f, 0.75f});
	// no plate, nothing drawn
	CHECK_FALSE(rail_joints::add_fishplates(sites[0], rail_outline, false, gfx::vertex_array{}, triangles));
}

TEST_CASE("rail joints: no fishplates where the rail has no web to put them beside")
{
	std::vector<glm::vec2> const block{{0.05f, -0.1f}, {0.05f, 0.f}, {0.f, 0.f}, {0.f, -0.1f}};
	rail_joints::site site;
	for (auto const &point : block)
		site.ring.emplace_back(glm::vec3{point, 0.f}, glm::vec3{0.f, 1.f, 0.f}, glm::vec2{0.f});
	gfx::vertex_array triangles;
	CHECK_FALSE(rail_joints::plate_fits(block));
	CHECK(rail_joints::plate_fits(rail_outline));
	CHECK_FALSE(rail_joints::plate_fits({}));
	CHECK_FALSE(rail_joints::add_fishplates(site, block, false, triangles));
	CHECK(triangles.empty());
}
