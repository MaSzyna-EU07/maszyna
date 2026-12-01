/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "doctest.h"
#include "vehicle/snowwake.h"
#include "rendering/common/snowwakefield.h"

#include <algorithm>
#include <cmath>
#include <vector>

TEST_CASE("snow wake: none standing, none without snow, none in wet snow")
{
	CHECK(snow_wake::strength({0.0, 0.4, 1.f, 0.f}) == 0.f);
	CHECK(snow_wake::strength({30.0, 0.0, 1.f, 0.f}) == 0.f);
	CHECK(snow_wake::strength({30.0, 0.4, 1.f, 1.f}) < 0.2f);
}

TEST_CASE("snow wake: full in deep dry powder at speed, more the faster")
{
	CHECK(snow_wake::strength({30.0, 0.4, 1.f, 0.f}) == doctest::Approx(1.f));
	CHECK(snow_wake::strength({30.0, 0.4, 0.f, 0.f}) < snow_wake::strength({30.0, 0.4, 1.f, 0.f}));
	CHECK(snow_wake::strength({-30.0, 0.4, 1.f, 0.f}) == snow_wake::strength({30.0, 0.4, 1.f, 0.f}));
	CHECK(snow_wake::rate_scale(30.0) > snow_wake::rate_scale(5.0));
	CHECK(snow_wake::velocity_scale(30.0) > snow_wake::velocity_scale(5.0));
	CHECK(snow_wake::carried_share(3.0) == 0.f);
	CHECK(snow_wake::carried_share(11.0) > 0.f);
	CHECK(snow_wake::carried_share(30.0) == doctest::Approx(0.6f));
}

TEST_CASE("snow wake: a vehicle on a cleared track still lifts the snow beside it")
{
	// the first one meets the snow on the track
	CHECK(snow_wake::lifted(0.22, 0.22) == doctest::Approx(0.22));
	// the ones behind it half of what lies beside the track
	CHECK(snow_wake::lifted(0.0, 0.22) == doctest::Approx(0.11));
	CHECK(snow_wake::strength({30.0, snow_wake::lifted(0.0, 0.22), 1.f, 0.f}) > 0.5f);
	CHECK(snow_wake::lifted(0.0, 0.0) == 0.0);
}

TEST_CASE("snow wake: the levels of gfx.snow.wake, the values of a switch among them")
{
	CHECK(snow_wake::level("no") == snow_wake::LEVEL_NONE);
	CHECK(snow_wake::level("0") == snow_wake::LEVEL_NONE);
	CHECK(snow_wake::level("false") == snow_wake::LEVEL_NONE);
	CHECK(snow_wake::level("medium") == snow_wake::LEVEL_MEDIUM);
	CHECK(snow_wake::level("1") == snow_wake::LEVEL_MEDIUM);
	// taken for a switch
	CHECK(snow_wake::level("yes") == snow_wake::LEVEL_MEDIUM);
	CHECK(snow_wake::level("true") == snow_wake::LEVEL_MEDIUM);
	CHECK(snow_wake::level("max") == snow_wake::LEVEL_MAX);
	CHECK(snow_wake::level("2") == snow_wake::LEVEL_MAX);
}

TEST_CASE("snow wake: the particles are the detail next to the camera, fewer at the medium level")
{
	auto const none{snow_wake::detail_of(snow_wake::LEVEL_NONE)};
	auto const medium{snow_wake::detail_of(snow_wake::LEVEL_MEDIUM)};
	auto const most{snow_wake::detail_of(snow_wake::LEVEL_MAX)};
	CHECK(none.places == 0);
	CHECK(snow_wake::detail_share(none, 5.0) == 0.f);
	CHECK(medium.places < most.places);
	CHECK(medium.rate < most.rate);
	CHECK(medium.none < most.none);
	// room for the most a vehicle throws in the life of a particle (the rate four times over, about 3 seconds), and no more: the
	// places are simulated and looked through every frame, used or not
	CHECK(most.places >= static_cast<std::size_t>(most.rate * 4.f * 3.f));
	CHECK(most.places < 2000);
	// all of them next to the camera, none where the haze takes over, fewer in between; three cars of a mirror are within
	CHECK(snow_wake::detail_share(most, 10.0) == 1.f);
	CHECK(snow_wake::detail_share(most, most.none + 1.0) == 0.f);
	CHECK(snow_wake::detail_share(most, 0.5 * (most.full + most.none)) == doctest::Approx(0.5f));
	CHECK(snow_wake::detail_share(medium, 75.0) > 0.f);
}

namespace
{

// a train of Length m going at Speed m/s along x over the haze for Seconds, its head at Head at the end; 60 updates a second
void run_train(snow_wake::haze &Haze, double const Length, double const Speed, double const Seconds, double const Head, float const Strength = 1.f)
{
	auto const step{1.0 / 60.0};
	auto const steps{static_cast<int>(std::round(Seconds / step))};
	for (auto update = 0; update < steps; ++update)
	{
		auto const head{Head - Speed * step * (steps - 1 - update)};
		snow_wake::stir stir;
		stir.velocity = glm::vec3{static_cast<float>(Speed), 0.f, 0.f};
		stir.way = static_cast<float>(Speed * step);
		stir.seconds = static_cast<float>(step);
		stir.strength = Strength;
		stir.height = 4.f;
		stir.width = 3.f;
		stir.pass = Haze.begin_pass();
		auto const places{static_cast<int>(Length / snow_wake::haze::SPACING) + 1};
		for (auto place = 0; place < places; ++place)
		{
			stir.place = glm::dvec3{head - snow_wake::haze::SPACING * place, 0.0, 0.0};
			Haze.stir(stir);
		}
		Haze.update(step, snow_wake::ground_wind{0.f});
	}
}

// the slice of the haze nearest to X along the track
snow_wake::slice const &slice_at(snow_wake::haze const &Haze, double const X)
{
	auto const &slices{Haze.slices()};
	REQUIRE(false == slices.empty());
	return *std::ranges::min_element(slices, {}, [X](snow_wake::slice const &Slice) { return std::abs(Slice.place.x - X); });
}

} // namespace

TEST_CASE("snow haze: nothing is stirred without snow thrown up")
{
	snow_wake::haze haze;
	run_train(haze, 100.0, 40.0, 2.0, 500.0, 0.f);
	CHECK(haze.slices().empty());
}

TEST_CASE("snow haze: it rises and thickens along the train")
{
	snow_wake::haze haze;
	// 250 m of train at 144 km/h, its head at 1000 m
	run_train(haze, 250.0, 40.0, 10.0, 1000.0);
	auto const front{haze.state(slice_at(haze, 990.0))};
	auto const middle{haze.state(slice_at(haze, 880.0))};
	auto const rear{haze.state(slice_at(haze, 760.0))};
	// about the floor under the first vehicle, about the roofs by the last
	CHECK(front.top < 2.f);
	CHECK(rear.top > 3.3f);
	CHECK(rear.top <= 4.f);
	CHECK(front.top < middle.top);
	CHECK(middle.top < rear.top);
	CHECK(front.density < middle.density);
	CHECK(middle.density < rear.density);
	CHECK(rear.density == doctest::Approx(0.12f).epsilon(0.1));
	CHECK(front.radius < rear.radius);
	// under the train it stays where it was thrown up
	CHECK(rear.centre.x == doctest::Approx(slice_at(haze, 760.0).place.x));
}

TEST_CASE("snow haze: behind the last vehicle it rolls up higher, wider and thicker, then thins and goes")
{
	snow_wake::haze haze;
	run_train(haze, 250.0, 40.0, 10.0, 1000.0);
	auto const &passed{slice_at(haze, 700.0)};
	// 50 m behind the tail: 1.25 s since the last vehicle went over it
	auto const justbehind{haze.state(passed)};
	auto const under{snow_wake::haze::state(passed, 0.0, snow_wake::ground_wind{0.f})};
	CHECK(justbehind.top > under.top);
	CHECK(justbehind.top > 4.f);
	CHECK(justbehind.radius > under.radius);
	CHECK(justbehind.density > under.density);
	// the air the train drags along took it some way after the train
	CHECK(justbehind.centre.x > passed.place.x + 2.0);
	CHECK(justbehind.centre.x < passed.place.x + 20.0);
	// thick for a few seconds, thin by ten, nothing left to draw well before the slice is dropped
	auto const still{snow_wake::haze::state(passed, 4.0, snow_wake::ground_wind{0.f})};
	auto const thin{snow_wake::haze::state(passed, 10.0, snow_wake::ground_wind{0.f})};
	CHECK(still.density > 0.4f * under.density);
	CHECK(thin.density < 0.25f * under.density);
	CHECK(thin.density > 0.f);
	CHECK(snow_wake::haze::state(passed, 28.0, snow_wake::ground_wind{0.f}).density == 0.f);
	// never thicker than what a car is seen through at arm's length
	for (auto quarter = 0; quarter < 80; ++quarter)
	{
		CHECK(snow_wake::haze::state(passed, 0.25 * quarter, snow_wake::ground_wind{0.f}).density < 0.2f);
	}
}

TEST_CASE("snow haze: the wind takes it along and thins it sooner")
{
	snow_wake::haze haze;
	run_train(haze, 250.0, 40.0, 10.0, 1000.0);
	auto const &passed{slice_at(haze, 650.0)};
	auto const calm{snow_wake::haze::state(passed, 5.0, snow_wake::ground_wind{0.f})};
	auto const windy{snow_wake::haze::state(passed, 5.0, snow_wake::ground_wind{0.f, 8.f})};
	CHECK(windy.centre.z > calm.centre.z + 20.0);
	CHECK(windy.density < calm.density);
	CHECK(windy.radius > calm.radius);
}

TEST_CASE("snow haze: the slices nothing is left of go, and the track takes a new passage")
{
	snow_wake::haze haze;
	run_train(haze, 100.0, 40.0, 3.0, 1000.0);
	auto const made{haze.slices().size()};
	CHECK(made > 40);
	// no closer than the spacing: one slice a place of the grid
	CHECK(made <= static_cast<std::size_t>((100.0 + 40.0 * 3.0) / snow_wake::haze::SPACING) + 2);
	auto const version{haze.version()};
	for (auto update = 0; update < 40 * 60; ++update)
	{
		haze.update(1.0 / 60.0, snow_wake::ground_wind{0.f});
	}
	CHECK(haze.slices().empty());
	CHECK(haze.version() != version);
	// settled: the updates change nothing any more
	auto const settled{haze.version()};
	haze.update(1.0 / 60.0, snow_wake::ground_wind{0.f});
	CHECK(haze.version() == settled);
	// the next train over the same place starts from the floor again
	run_train(haze, 20.0, 40.0, 0.5, 1000.0);
	CHECK(haze.state(slice_at(haze, 999.0)).top < 2.f);
}

TEST_CASE("snow haze: a slower train throws up a thinner cloud")
{
	snow_wake::haze fast;
	snow_wake::haze slow;
	run_train(fast, 250.0, 40.0, 10.0, 1000.0, snow_wake::strength({40.0, 0.2, 1.f, 0.f}));
	run_train(slow, 250.0, 6.0, 10.0, 1000.0, snow_wake::strength({6.0, 0.2, 1.f, 0.f}));
	CHECK(slow.state(slice_at(slow, 800.0)).density < 0.6f * fast.state(slice_at(fast, 800.0)).density);
}

namespace
{

gfx::snow_wake_field::placement test_map()
{
	gfx::snow_wake_field::placement place;
	place.map = gfx::snow_wake_field::layout_of(snow_wake::LEVEL_MAX);
	auto const half{0.5 * place.map.texel * place.map.side};
	place.corner = glm::dvec3{-half, 100.0, -half};
	return place;
}

// the texel of the map over a world place
float const *texel_at(std::vector<float> const &Texels, gfx::snow_wake_field::placement const &Place, double const X, double const Z)
{
	auto const column{static_cast<std::size_t>((X - Place.corner.x) / Place.map.texel)};
	auto const row{static_cast<std::size_t>((Z - Place.corner.z) / Place.map.texel)};
	return Texels.data() + 4 * (row * static_cast<std::size_t>(Place.map.side) + column);
}

// slices as a train leaves them along a track going from (X, Z) in the direction (Dx, Dz), Spacing m apart
std::vector<snow_wake::cloud> track_of_clouds(double const X, double const Z, double const Dx, double const Dz, double const Spacing, int const Count)
{
	std::vector<snow_wake::cloud> clouds;
	for (auto index = 0; index < Count; ++index)
	{
		snow_wake::cloud cloud;
		cloud.centre = glm::dvec3{X + Dx * Spacing * index, 103.0, Z + Dz * Spacing * index};
		cloud.radius = 5.f;
		cloud.top = 3.5f;
		cloud.density = 0.1f;
		clouds.push_back(cloud);
	}
	return clouds;
}

} // namespace

TEST_CASE("snow wake map: finer at the max level, the same ground at both, none at none")
{
	auto const none{gfx::snow_wake_field::layout_of(snow_wake::LEVEL_NONE)};
	auto const medium{gfx::snow_wake_field::layout_of(snow_wake::LEVEL_MEDIUM)};
	auto const most{gfx::snow_wake_field::layout_of(snow_wake::LEVEL_MAX)};
	CHECK(none.side == 0);
	CHECK(most.texel < medium.texel);
	CHECK(most.texel * most.side == doctest::Approx(medium.texel * medium.side));
}

TEST_CASE("snow wake map: even over the track however far apart the slices lie, fading out to its sides")
{
	auto const place{test_map()};
	gfx::snow_wake_field::work_room room;
	std::vector<float> texels;
	// along x 2.5 m apart, as a track along the grid of the places leaves them
	auto const straight{gfx::snow_wake_field::rasterize(track_of_clouds(-100.0, 0.75, 1.0, 0.0, 2.5, 80), place, room, texels)};
	CHECK(false == straight.empty());
	for (auto step = 0; step < 23; ++step)
	{
		auto const *over{texel_at(texels, place, -80.0 + 7.0 * step, 0.75)};
		CHECK(over[0] == doctest::Approx(0.1f).epsilon(0.02));
		CHECK(over[1] == doctest::Approx(3.5f).epsilon(0.01));
		CHECK(over[2] == doctest::Approx(3.f).epsilon(0.01));
	}
	// thinner to the side, none past the radius
	CHECK(texel_at(texels, place, 0.0, 0.75 + 3.5)[0] < 0.07f);
	CHECK(texel_at(texels, place, 0.0, 0.75 + 3.5)[0] > 0.f);
	CHECK(texel_at(texels, place, 0.0, 0.75 + 7.0)[0] == 0.f);
	// over the track the haze covers the texels whole; to its side less, and the heights are kept multiplied by the coverage, so
	// divided by it (as the shader does after the filtering) they are those of the slices however thin the haze is there
	CHECK(texel_at(texels, place, 0.0, 0.75)[3] == doctest::Approx(1.f));
	auto const *side{texel_at(texels, place, 0.0, 0.75 + 3.5)};
	CHECK(side[3] > 0.f);
	CHECK(side[3] < 1.f);
	CHECK(side[1] / side[3] == doctest::Approx(3.5f).epsilon(0.01));
	CHECK(side[2] / side[3] == doctest::Approx(3.f).epsilon(0.01));
	// past the radius nothing at all, the coverage included
	auto const *beyond{texel_at(texels, place, 0.0, 0.75 + 7.0)};
	CHECK(beyond[1] == 0.f);
	CHECK(beyond[2] == 0.f);
	CHECK(beyond[3] == 0.f);
	// and before the first slice
	CHECK(texel_at(texels, place, -107.0, 0.75)[0] == 0.f);
	// a track across the grid leaves them 3.5 m apart: as thick over it all the same
	auto const diagonal{gfx::snow_wake_field::rasterize(track_of_clouds(-100.0, -100.0, 0.7071, 0.7071, 3.5, 80), place, room, texels)};
	CHECK(false == diagonal.empty());
	for (auto step = 0; step < 18; ++step)
	{
		auto const along{20.0 + 13.0 * step};
		CHECK(texel_at(texels, place, -100.0 + 0.7071 * along, -100.0 + 0.7071 * along)[0] == doctest::Approx(0.1f).epsilon(0.04));
	}
}

TEST_CASE("snow wake map: the rectangle with the haze, within the map; nothing of a call is left in the next")
{
	auto const place{test_map()};
	gfx::snow_wake_field::work_room room;
	std::vector<float> texels;
	auto const first{gfx::snow_wake_field::rasterize(track_of_clouds(-50.0, 10.0, 1.0, 0.0, 2.5, 20), place, room, texels)};
	CHECK(first.x0 >= 0);
	CHECK(first.y0 >= 0);
	CHECK(first.x1 <= place.map.side);
	CHECK(first.y1 <= place.map.side);
	CHECK((first.x1 - first.x0) * place.map.texel < 80.f);
	CHECK((first.y1 - first.y0) * place.map.texel < 20.f);
	// the same slices again give the same map: the sums of the call before don't add to it
	auto const before{texel_at(texels, place, -30.0, 10.0)[0]};
	gfx::snow_wake_field::rasterize(track_of_clouds(-50.0, 10.0, 1.0, 0.0, 2.5, 20), place, room, texels);
	CHECK(texel_at(texels, place, -30.0, 10.0)[0] == before);
	// slices out of the map, half out of it, and none at all
	auto const edge{gfx::snow_wake_field::rasterize(track_of_clouds(370.0, 0.0, 1.0, 0.0, 2.5, 20), place, room, texels)};
	CHECK(edge.x1 == place.map.side);
	CHECK(gfx::snow_wake_field::rasterize(track_of_clouds(600.0, 0.0, 1.0, 0.0, 2.5, 20), place, room, texels).empty());
	CHECK(gfx::snow_wake_field::rasterize({}, place, room, texels).empty());
}

TEST_CASE("snow wake map: a rectangle takes in another")
{
	gfx::snow_wake_field::rectangle none;
	CHECK(none.empty());
	gfx::snow_wake_field::rectangle some{4, 5, 10, 9};
	none.include(some);
	CHECK(none.x0 == 4);
	CHECK(none.y1 == 9);
	some.include(gfx::snow_wake_field::rectangle{0, 7, 6, 20});
	CHECK(some.x0 == 0);
	CHECK(some.y0 == 5);
	CHECK(some.x1 == 10);
	CHECK(some.y1 == 20);
	some.include(gfx::snow_wake_field::rectangle{});
	CHECK(some.x1 == 10);
}

namespace
{

// the map without a gpu: what it was given
class recorded_map : public gfx::snow_wake_field
{
  public:
	struct upload
	{
		int x;
		int y;
		int width;
		int height;
		bool any; // a texel with haze in it
	};
	std::vector<upload> uploads;
	int allocated{0};

  protected:
	bool gpu_allocate(int const Side) override
	{
		allocated = Side;
		return true;
	}
	void gpu_release() override
	{
		allocated = 0;
	}
	void gpu_upload(int const X, int const Y, int const Width, int const Height, std::uint16_t const *Texels) override
	{
		auto const values{4 * static_cast<std::size_t>(Width) * Height};
		uploads.push_back(upload{X, Y, Width, Height, std::any_of(Texels, Texels + values, [](std::uint16_t const Value) { return Value != 0; })});
	}
};

} // namespace

TEST_CASE("snow wake map: given to the gpu only while the haze changes, where it is or was")
{
	recorded_map map;
	snow_wake::haze haze;
	glm::dvec3 const camera{950.0, 2.0, 30.0};
	// no map at the level none, and nothing to say of it
	map.update(haze, camera, snow_wake::LEVEL_NONE);
	CHECK(map.allocated == 0);
	CHECK(map.origin(camera).w == 0.f);
	// a map, and nothing given while no vehicle stirred the air
	map.update(haze, camera, snow_wake::LEVEL_MEDIUM);
	CHECK(map.allocated == 256);
	CHECK(map.uploads.empty());
	CHECK(map.origin(camera).w == 0.f);
	// a train went by: the rectangle with its haze, far smaller than the map
	run_train(haze, 100.0, 40.0, 3.0, 1000.0);
	map.update(haze, camera, snow_wake::LEVEL_MEDIUM);
	REQUIRE(map.uploads.size() == 1);
	CHECK(map.uploads.back().any);
	CHECK(map.uploads.back().width < 100);
	CHECK(map.uploads.back().height < 20);
	CHECK(map.origin(camera).w == 1.f);
	CHECK(map.params().x == doctest::Approx(1.f / 768.f));
	// the same haze again: nothing to give
	map.update(haze, camera, snow_wake::LEVEL_MEDIUM);
	CHECK(map.uploads.size() == 1);
	// the camera a little further: the map stays where it lies, its middle is told from the new place
	auto const before{map.origin(camera)};
	glm::dvec3 const stepped{camera.x + 10.0, camera.y, camera.z};
	map.update(haze, stepped, snow_wake::LEVEL_MEDIUM);
	CHECK(map.uploads.size() == 1);
	CHECK(map.origin(stepped).x == doctest::Approx(before.x - 10.f));
	// far enough for the map to be laid around it again: the haze lies 200 m (66 or 67 texels) further to the -x in the map now.
	// what the gpu holds outside the rectangle of the haze is zero, so only the rectangle where it was and the one where it is
	// now are given, not all of the map
	auto const first{map.uploads.front()};
	glm::dvec3 const away{camera.x + 200.0, camera.y, camera.z};
	map.update(haze, away, snow_wake::LEVEL_MEDIUM);
	REQUIRE(map.uploads.size() == 2);
	auto const moved{map.uploads.back()};
	CHECK(moved.any);
	CHECK(moved.x <= first.x - 66);
	CHECK(moved.x + moved.width == first.x + first.width);
	CHECK(moved.width <= first.width + 67);
	CHECK(moved.y == first.y);
	CHECK(moved.height == first.height);
	CHECK(std::abs(map.origin(away).x) < 3.f);
	// the haze settled: where it was is given once more, empty, and then nothing
	for (auto update = 0; update < 40 * 60; ++update)
	{
		haze.update(1.0 / 60.0, snow_wake::ground_wind{0.f});
	}
	map.update(haze, away, snow_wake::LEVEL_MEDIUM);
	REQUIRE(map.uploads.size() == 3);
	CHECK_FALSE(map.uploads.back().any);
	CHECK(map.origin(away).w == 0.f);
	haze.update(1.0 / 60.0, snow_wake::ground_wind{0.f});
	map.update(haze, away, snow_wake::LEVEL_MEDIUM);
	CHECK(map.uploads.size() == 3);
	// another level: another map
	map.update(haze, away, snow_wake::LEVEL_MAX);
	CHECK(map.allocated == 512);
}
