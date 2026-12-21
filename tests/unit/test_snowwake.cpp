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
#include "world/worldgeometry.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

TEST_CASE("snow wake: none standing, none without snow, none in wet snow")
{
	CHECK(snow_wake::Strength({0.0, 0.4, 1.f, 0.f}) == 0.f);
	CHECK(snow_wake::Strength({30.0, 0.0, 1.f, 0.f}) == 0.f);
	CHECK(snow_wake::Strength({30.0, 0.4, 1.f, 1.f}) < 0.2f);
}

TEST_CASE("snow wake: full in deep dry powder at speed, more the faster")
{
	CHECK(snow_wake::Strength({30.0, 0.4, 1.f, 0.f}) == doctest::Approx(1.f));
	CHECK(snow_wake::Strength({30.0, 0.4, 0.f, 0.f}) < snow_wake::Strength({30.0, 0.4, 1.f, 0.f}));
	CHECK(snow_wake::Strength({-30.0, 0.4, 1.f, 0.f}) == snow_wake::Strength({30.0, 0.4, 1.f, 0.f}));
	CHECK(snow_wake::RateScale(30.0) > snow_wake::RateScale(5.0));
	CHECK(snow_wake::VelocityScale(30.0) > snow_wake::VelocityScale(5.0));
	CHECK(snow_wake::CarriedShare(3.0) == 0.f);
	CHECK(snow_wake::CarriedShare(11.0) > 0.f);
	CHECK(snow_wake::CarriedShare(30.0) == doctest::Approx(0.6f));
}

TEST_CASE("snow wake: a vehicle on a cleared track still lifts the snow beside it")
{
	// the first one meets the snow on the track
	CHECK(snow_wake::Lifted(0.22, 0.22) == doctest::Approx(0.22));
	// the ones behind it half of what lies beside the track
	CHECK(snow_wake::Lifted(0.0, 0.22) == doctest::Approx(0.11));
	CHECK(snow_wake::Strength({30.0, snow_wake::Lifted(0.0, 0.22), 1.f, 0.f}) > 0.5f);
	CHECK(snow_wake::Lifted(0.0, 0.0) == 0.0);
}

TEST_CASE("snow wake: the levels of gfx.snow.wake, the values of a switch among them")
{
	CHECK(snow_wake::ParseLevel("no") == snow_wake::LEVEL_NONE);
	CHECK(snow_wake::ParseLevel("0") == snow_wake::LEVEL_NONE);
	CHECK(snow_wake::ParseLevel("false") == snow_wake::LEVEL_NONE);
	CHECK(snow_wake::ParseLevel("medium") == snow_wake::LEVEL_MEDIUM);
	CHECK(snow_wake::ParseLevel("1") == snow_wake::LEVEL_MEDIUM);
	// taken for a switch
	CHECK(snow_wake::ParseLevel("yes") == snow_wake::LEVEL_MEDIUM);
	CHECK(snow_wake::ParseLevel("true") == snow_wake::LEVEL_MEDIUM);
	CHECK(snow_wake::ParseLevel("max") == snow_wake::LEVEL_MAX);
	CHECK(snow_wake::ParseLevel("2") == snow_wake::LEVEL_MAX);
}

TEST_CASE("snow wake: the particles are the detail next to the camera, fewer at the medium level")
{
	auto const none{snow_wake::DetailOf(snow_wake::LEVEL_NONE)};
	auto const medium{snow_wake::DetailOf(snow_wake::LEVEL_MEDIUM)};
	auto const most{snow_wake::DetailOf(snow_wake::LEVEL_MAX)};
	CHECK(none.places == 0);
	CHECK(snow_wake::DetailShare(none, 5.0) == 0.f);
	CHECK(medium.places < most.places);
	CHECK(medium.rate < most.rate);
	CHECK(medium.noneFrom < most.noneFrom);
	// room for the most a vehicle throws in the life of a particle (the rate four times over, about 3 seconds), and no more: the
	// places are simulated and looked through every frame, used or not
	CHECK(most.places >= static_cast<std::size_t>(most.rate * 4.f * 3.f));
	CHECK(most.places < 2000);
	// all of them next to the camera, none where the haze takes over, fewer in between; three cars of a mirror are within
	CHECK(snow_wake::DetailShare(most, 10.0) == 1.f);
	CHECK(snow_wake::DetailShare(most, most.noneFrom + 1.0) == 0.f);
	CHECK(snow_wake::DetailShare(most, 0.5 * (most.fullUpTo + most.noneFrom)) == doctest::Approx(0.5f));
	CHECK(snow_wake::DetailShare(medium, 75.0) > 0.f);
}

TEST_CASE("snow wake sources: a fixed number for the vehicles near the camera, within the places of the gpu")
{
	auto const none{snow_wake::DetailOf(snow_wake::LEVEL_NONE)};
	auto const medium{snow_wake::DetailOf(snow_wake::LEVEL_MEDIUM)};
	auto const most{snow_wake::DetailOf(snow_wake::LEVEL_MAX)};
	CHECK(none.sources == 0);
	CHECK(medium.sources > 0);
	CHECK(medium.sources <= most.sources);
	// a small share of the places of particles of the gpu (rendering/common/gpuparticles.cpp, 1 << 19), the smoke has the rest
	CHECK(most.sources * most.places < (std::size_t{1} << 19) / 4);
	CHECK(medium.sources * medium.places < (std::size_t{1} << 19) / 4);
}

namespace
{

snow_wake::SourcePool::Rules const sourceRules{110.0, 3.0};

std::vector<std::size_t> lentVehicles(snow_wake::SourcePool const &Pool)
{
	std::vector<std::size_t> result;
	for (std::size_t source = 0; source < Pool.Size(); ++source)
	{
		if (auto const vehicle{Pool.VehicleOf(source)}; vehicle != snow_wake::SourcePool::UNLENT)
		{
			result.emplace_back(vehicle);
		}
	}
	std::ranges::sort(result);
	return result;
}

} // namespace

TEST_CASE("snow wake sources: lent to the nearest vehicles within the reach, as many as there are")
{
	snow_wake::SourcePool pool{2};
	std::vector<snow_wake::Candidate> const candidates{{0, 90.0, true}, {1, 10.0, true}, {2, 50.0, true}, {3, 200.0, true}, {4, 5.0, false}};
	auto const &changes{pool.Lend(candidates, 0.0, sourceRules)};
	CHECK(changes.size() == 2);
	CHECK(lentVehicles(pool) == std::vector<std::size_t>{1, 2});
	// the same again: nothing changes, no source goes over to another vehicle
	CHECK(pool.Lend(candidates, 0.1, sourceRules).empty());
	CHECK(lentVehicles(pool) == std::vector<std::size_t>{1, 2});
	// the size stays: the storage of the particles is laid out once
	CHECK(pool.Size() == 2);
	CHECK(pool.VehicleOf(7) == snow_wake::SourcePool::UNLENT);
}

TEST_CASE("snow wake sources: kept a little past the reach, taken back beyond it, off the tracks or gone")
{
	snow_wake::SourcePool pool{3};
	pool.Lend(std::vector<snow_wake::Candidate>{{0, 100.0, true}, {1, 100.0, true}, {2, 100.0, true}}, 0.0, sourceRules);
	REQUIRE(lentVehicles(pool) == std::vector<std::size_t>{0, 1, 2});
	// 0 just past the reach keeps it; 1 far past it, 2 not on the tracks any more
	auto const &changes{pool.Lend(std::vector<snow_wake::Candidate>{{0, 115.0, true}, {1, 130.0, true}, {2, 50.0, false}}, 1.0, sourceRules)};
	CHECK(changes.size() == 2);
	CHECK(std::ranges::all_of(changes, [](snow_wake::SourcePool::Change const &Change) { return Change.vehicle == snow_wake::SourcePool::UNLENT; }));
	CHECK(lentVehicles(pool) == std::vector<std::size_t>{0});
	// one the caller no longer gives gives its source back too
	pool.Lend({}, 2.0, sourceRules);
	CHECK(lentVehicles(pool).empty());
}

TEST_CASE("snow wake sources: one taken back is lent again only once the particles it threw are gone")
{
	snow_wake::SourcePool pool{1};
	pool.Lend(std::vector<snow_wake::Candidate>{{0, 20.0, true}}, 0.0, sourceRules);
	// 0 leaves the tracks at 1 s, 1 comes near: the particles of 0 live until 4 s
	std::vector<snow_wake::Candidate> const after{{0, 20.0, false}, {1, 30.0, true}};
	pool.Lend(after, 1.0, sourceRules);
	CHECK(lentVehicles(pool).empty());
	CHECK(pool.Lend(after, 3.9, sourceRules).empty());
	auto const &changes{pool.Lend(after, 4.0, sourceRules)};
	REQUIRE(changes.size() == 1);
	CHECK(changes.front().source == 0);
	CHECK(changes.front().vehicle == 1);
}

TEST_CASE("snow wake sources: a vehicle much nearer the camera takes over the furthest source, once its particles are gone")
{
	snow_wake::SourcePool pool{2};
	pool.Lend(std::vector<snow_wake::Candidate>{{0, 100.0, true}, {1, 60.0, true}}, 0.0, sourceRules);
	REQUIRE(lentVehicles(pool) == std::vector<std::size_t>{0, 1});
	// a little nearer than the furthest one isn't enough: no swapping back and forth
	CHECK(pool.Lend(std::vector<snow_wake::Candidate>{{0, 100.0, true}, {1, 60.0, true}, {2, 90.0, true}}, 0.5, sourceRules).empty());
	// 2 and 3 come close: each takes the source of one of the furthest, which throws no more
	std::vector<snow_wake::Candidate> const closer{{0, 100.0, true}, {1, 60.0, true}, {2, 10.0, true}, {3, 20.0, true}};
	auto const &changes{pool.Lend(closer, 1.0, sourceRules)};
	CHECK(changes.size() == 2);
	CHECK(lentVehicles(pool).empty());
	// the next updates wait for them rather than take more
	CHECK(pool.Lend(closer, 2.0, sourceRules).empty());
	// free: the two near ones get them, and keep them
	CHECK(pool.Lend(closer, 4.0, sourceRules).size() == 2);
	CHECK(lentVehicles(pool) == std::vector<std::size_t>{2, 3});
	CHECK(pool.Lend(closer, 5.0, sourceRules).empty());
}

TEST_CASE("snow wake sources: all taken back when the vehicles are moved elsewhere")
{
	snow_wake::SourcePool pool{2};
	std::vector<snow_wake::Candidate> const candidates{{0, 10.0, true}, {1, 20.0, true}};
	pool.Lend(candidates, 0.0, sourceRules);
	CHECK(pool.TakeBackAll(1.0, sourceRules.drain).size() == 2);
	CHECK(lentVehicles(pool).empty());
	// nothing to take back from a pool with none lent, or with no sources at all
	CHECK(pool.TakeBackAll(1.5, sourceRules.drain).empty());
	CHECK(snow_wake::SourcePool{}.TakeBackAll(0.0, 1.0).empty());
	// lent again where they are, after the particles are gone
	CHECK(pool.Lend(candidates, 3.9, sourceRules).empty());
	pool.Lend(candidates, 4.0, sourceRules);
	CHECK(lentVehicles(pool) == std::vector<std::size_t>{0, 1});
}

TEST_CASE("snow wake sources: vehicles standing on the snow hold none, a train passing them gets them")
{
	// two tracks of standing wagons next to the camera, more of them than there are sources
	snow_wake::SourcePool pool{4};
	std::vector<snow_wake::Candidate> candidates;
	for (std::size_t wagon = 0; wagon < 6; ++wagon)
	{
		candidates.emplace_back(wagon, 10.0 + 5.0 * static_cast<double>(wagon), true);
	}
	pool.Lend(candidates, 0.0, sourceRules);
	CHECK(lentVehicles(pool).size() == 4);
	// they stand: nothing is thrown up, their sources come back
	for (auto &candidate : candidates)
	{
		candidate.throws = false;
	}
	pool.Lend(candidates, 1.0, sourceRules);
	CHECK(lentVehicles(pool).empty());
	// a train comes by further from the camera than any of them: once the particles of the sources are gone it has them all
	for (std::size_t vehicle = 6; vehicle < 9; ++vehicle)
	{
		candidates.emplace_back(vehicle, 60.0 + 20.0 * static_cast<double>(vehicle - 6), true);
	}
	pool.Lend(candidates, 1.0 + sourceRules.drain, sourceRules);
	CHECK(lentVehicles(pool) == std::vector<std::size_t>{6, 7, 8});
	// a number far past the others is as good as any
	candidates.emplace_back(1000, 5.0, true);
	pool.Lend(candidates, 2.0 + sourceRules.drain, sourceRules);
	CHECK(lentVehicles(pool) == std::vector<std::size_t>{6, 7, 8, 1000});
}

TEST_CASE("snow wake sources: their places grow with the fidelity of the smoke, within what the gpu is given")
{
	for (auto const level : {snow_wake::LEVEL_MEDIUM, snow_wake::LEVEL_MAX})
	{
		auto const detail{snow_wake::DetailOf(level)};
		CHECK(snow_wake::PlacesOf(detail, 1.f) == detail.places);
		CHECK(snow_wake::PlacesOf(detail, 0.5f) == detail.places / 2);
		CHECK(snow_wake::PlacesOf(detail, 0.f) == detail.places / 4);
		CHECK(snow_wake::PlacesOf(detail, 2.f) >= detail.places);
		for (auto const fidelity : {1.f, 2.f, 4.f, 100.f})
		{
			CHECK(detail.sources * snow_wake::PlacesOf(detail, fidelity) <= snow_wake::MOST_PLACES);
		}
	}
	// a quarter of the places of particles of the gpu at most (rendering/common/gpuparticles.cpp, 1 << 19)
	CHECK(snow_wake::MOST_PLACES <= (std::size_t{1} << 19) / 4);
	CHECK(snow_wake::PlacesOf(snow_wake::DetailOf(snow_wake::LEVEL_NONE), 1.f) == 0);
}

TEST_CASE("snow haze: stirred as far as it can be seen, and as far beyond as the camera gets while it hangs")
{
	// a camera standing in thick fog leaves the trains it can't see alone
	CHECK(snow_wake::StirReach(120.0, 0.0) < 200.0);
	CHECK(snow_wake::StirReach(120.0, 0.0) > 120.0);
	// one going fast meets the cloud a train left ahead of it
	CHECK(snow_wake::StirReach(120.0, 20.0) > snow_wake::StirReach(120.0, 0.0) + 250.0);
	// never past the reach of the haze, whatever the sight and the speed, a camera put elsewhere in an update included
	CHECK(snow_wake::StirReach(543.0, 44.0) == snow_wake::HAZE_REACH);
	CHECK(snow_wake::StirReach(1.0e9, 0.0) == snow_wake::HAZE_REACH);
	CHECK(snow_wake::StirReach(50.0, 1.0e6) == snow_wake::HAZE_REACH);
	CHECK(snow_wake::StirReach(std::numeric_limits<double>::infinity(), 0.0) == snow_wake::HAZE_REACH);
	CHECK(snow_wake::StirReach(std::numeric_limits<double>::quiet_NaN(), 0.0) == snow_wake::HAZE_REACH);
	CHECK(snow_wake::StirReach(100.0, std::numeric_limits<double>::quiet_NaN()) == snow_wake::HAZE_REACH);
}

namespace
{

// the line a train runs along: from origin, along along
struct TrainLine
{
	glm::dvec3 origin{0.0};
	glm::dvec3 along{1.0, 0.0, 0.0};
};

// a train of Length m going at Speed m/s along x (or Line) over the haze for Seconds, its head at Head at the end; 60 updates a
// second
void runTrain(snow_wake::Haze &Into, double const Length, double const Speed, double const Seconds, double const Head, float const Strength = 1.f,
              TrainLine const &Line = TrainLine{})
{
	auto const step{1.0 / 60.0};
	auto const steps{static_cast<int>(std::round(Seconds / step))};
	for (auto update = 0; update < steps; ++update)
	{
		auto const head{Head - Speed * step * (steps - 1 - update)};
		snow_wake::Stir stir;
		stir.velocity = glm::vec3{Line.along * Speed};
		stir.way = static_cast<float>(Speed * step);
		stir.seconds = static_cast<float>(step);
		stir.strength = Strength;
		stir.height = 4.f;
		stir.width = 3.f;
		stir.pass = Into.BeginPass();
		auto const places{static_cast<int>(Length / snow_wake::Haze::SPACING) + 1};
		for (auto place = 0; place < places; ++place)
		{
			stir.place = Line.origin + Line.along * (head - snow_wake::Haze::SPACING * place);
			Into.Stir(stir);
		}
		Into.Update(step, snow_wake::GroundWind{0.f});
	}
}

// the slice of the haze nearest to X along the track
snow_wake::Slice const &sliceAt(snow_wake::Haze const &Of, double const X)
{
	auto const &slices{Of.Slices()};
	REQUIRE(false == slices.empty());
	return *std::ranges::min_element(slices, {}, [X](snow_wake::Slice const &Candidate) { return std::abs(Candidate.place.x - X); });
}

} // namespace

TEST_CASE("snow haze: nothing is stirred without snow thrown up")
{
	snow_wake::Haze haze;
	runTrain(haze, 100.0, 40.0, 2.0, 500.0, 0.f);
	CHECK(haze.Slices().empty());
}

TEST_CASE("snow haze: it rises and thickens along the train")
{
	snow_wake::Haze haze;
	// 250 m of train at 144 km/h, its head at 1000 m
	runTrain(haze, 250.0, 40.0, 10.0, 1000.0);
	auto const front{haze.State(sliceAt(haze, 990.0))};
	auto const middle{haze.State(sliceAt(haze, 880.0))};
	auto const rear{haze.State(sliceAt(haze, 760.0))};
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
	CHECK(rear.centre.x == doctest::Approx(sliceAt(haze, 760.0).place.x));
}

TEST_CASE("snow haze: behind the last vehicle it rolls up higher, wider and thicker, then thins and goes")
{
	snow_wake::Haze haze;
	runTrain(haze, 250.0, 40.0, 10.0, 1000.0);
	auto const &passed{sliceAt(haze, 700.0)};
	// 50 m behind the tail: 1.25 s since the last vehicle went over it
	auto const justbehind{haze.State(passed)};
	auto const under{snow_wake::Haze::State(passed, 0.0, snow_wake::GroundWind{0.f})};
	CHECK(justbehind.top > under.top);
	CHECK(justbehind.top > 4.f);
	CHECK(justbehind.radius > under.radius);
	CHECK(justbehind.density > under.density);
	// the air the train drags along took it some way after the train
	CHECK(justbehind.centre.x > passed.place.x + 2.0);
	CHECK(justbehind.centre.x < passed.place.x + 20.0);
	// thick for a few seconds, thin by ten, nothing left to draw well before the slice is dropped
	auto const still{snow_wake::Haze::State(passed, 4.0, snow_wake::GroundWind{0.f})};
	auto const thin{snow_wake::Haze::State(passed, 10.0, snow_wake::GroundWind{0.f})};
	CHECK(still.density > 0.4f * under.density);
	CHECK(thin.density < 0.25f * under.density);
	CHECK(thin.density > 0.f);
	CHECK(snow_wake::Haze::State(passed, 28.0, snow_wake::GroundWind{0.f}).density == 0.f);
	// never thicker than what a car is seen through at arm's length
	for (auto quarter = 0; quarter < 80; ++quarter)
	{
		CHECK(snow_wake::Haze::State(passed, 0.25 * quarter, snow_wake::GroundWind{0.f}).density < 0.2f);
	}
}

TEST_CASE("snow haze: the wind takes it along and thins it sooner")
{
	snow_wake::Haze haze;
	runTrain(haze, 250.0, 40.0, 10.0, 1000.0);
	auto const &passed{sliceAt(haze, 650.0)};
	auto const calm{snow_wake::Haze::State(passed, 5.0, snow_wake::GroundWind{0.f})};
	auto const windy{snow_wake::Haze::State(passed, 5.0, snow_wake::GroundWind{0.f, 0.f, 8.f})};
	CHECK(windy.centre.z > calm.centre.z + 20.0);
	CHECK(windy.density < calm.density);
	CHECK(windy.radius > calm.radius);
}

TEST_CASE("snow haze: the slices nothing is left of go, and the track takes a new passage")
{
	snow_wake::Haze haze;
	runTrain(haze, 100.0, 40.0, 3.0, 1000.0);
	auto const made{haze.Slices().size()};
	CHECK(made > 40);
	// no closer than the spacing: one slice a place of the grid
	CHECK(made <= static_cast<std::size_t>((100.0 + 40.0 * 3.0) / snow_wake::Haze::SPACING) + 2);
	auto const version{haze.Version()};
	for (auto update = 0; update < 40 * 60; ++update)
	{
		haze.Update(1.0 / 60.0, snow_wake::GroundWind{0.f});
	}
	CHECK(haze.Slices().empty());
	CHECK(haze.Version() != version);
	// settled: the updates change nothing any more
	auto const settled{haze.Version()};
	haze.Update(1.0 / 60.0, snow_wake::GroundWind{0.f});
	CHECK(haze.Version() == settled);
	// the next train over the same place starts from the floor again
	runTrain(haze, 20.0, 40.0, 0.5, 1000.0);
	CHECK(haze.State(sliceAt(haze, 999.0)).top < 2.f);
}

TEST_CASE("snow haze: cleared when the vehicles are moved elsewhere, out of date for the drawing")
{
	snow_wake::Haze haze;
	auto const empty{haze.Version()};
	// nothing to clear: what was drawn stays as it is
	haze.Clear();
	CHECK(haze.Version() == empty);
	runTrain(haze, 100.0, 40.0, 2.0, 500.0);
	REQUIRE(false == haze.Slices().empty());
	auto const version{haze.Version()};
	haze.Clear();
	CHECK(haze.Slices().empty());
	CHECK(haze.Version() != version);
	// the places are free for a new passage
	runTrain(haze, 20.0, 40.0, 0.5, 500.0);
	CHECK(false == haze.Slices().empty());
	CHECK(haze.State(sliceAt(haze, 499.0)).top < 2.f);
}

TEST_CASE("snow haze: a slower train throws up a thinner cloud")
{
	snow_wake::Haze fast;
	snow_wake::Haze slow;
	runTrain(fast, 250.0, 40.0, 10.0, 1000.0, snow_wake::Strength({40.0, 0.2, 1.f, 0.f}));
	runTrain(slow, 250.0, 6.0, 10.0, 1000.0, snow_wake::Strength({6.0, 0.2, 1.f, 0.f}));
	CHECK(slow.State(sliceAt(slow, 800.0)).density < 0.6f * fast.State(sliceAt(fast, 800.0)).density);
}

namespace
{

gfx::SnowWakeField::Placement testMap()
{
	gfx::SnowWakeField::Placement place;
	place.map = gfx::SnowWakeField::LayoutOf(snow_wake::LEVEL_MAX);
	auto const half{0.5 * place.map.texel * place.map.side};
	place.corner = glm::dvec3{-half, 100.0, -half};
	return place;
}

// the texel of the map over a world place
float const *texelAt(std::vector<float> const &Texels, gfx::SnowWakeField::Placement const &Place, double const X, double const Z)
{
	auto const column{static_cast<std::size_t>((X - Place.corner.x) / Place.map.texel)};
	auto const row{static_cast<std::size_t>((Z - Place.corner.z) / Place.map.texel)};
	return Texels.data() + 4 * (row * static_cast<std::size_t>(Place.map.side) + column);
}

// slices as a train leaves them along a track going from (X, Z) in the direction (Dx, Dz), Spacing m apart
std::vector<snow_wake::Cloud> trackOfClouds(double const X, double const Z, double const Dx, double const Dz, double const Spacing, int const Count)
{
	std::vector<snow_wake::Cloud> clouds;
	for (auto index = 0; index < Count; ++index)
	{
		snow_wake::Cloud cloud;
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
	auto const none{gfx::SnowWakeField::LayoutOf(snow_wake::LEVEL_NONE)};
	auto const medium{gfx::SnowWakeField::LayoutOf(snow_wake::LEVEL_MEDIUM)};
	auto const most{gfx::SnowWakeField::LayoutOf(snow_wake::LEVEL_MAX)};
	CHECK(none.side == 0);
	CHECK(most.texel < medium.texel);
	CHECK(most.texel * most.side == doctest::Approx(medium.texel * medium.side));
}

TEST_CASE("snow wake map: even over the track however far apart the slices lie, fading out to its sides")
{
	auto const place{testMap()};
	gfx::SnowWakeField::WorkRoom room;
	std::vector<float> texels;
	// along x 2.5 m apart, as a track along the grid of the places leaves them
	auto const straight{gfx::SnowWakeField::Rasterize(trackOfClouds(-100.0, 0.75, 1.0, 0.0, 2.5, 80), place, room, texels)};
	CHECK(false == straight.Empty());
	for (auto step = 0; step < 23; ++step)
	{
		auto const *over{texelAt(texels, place, -80.0 + 7.0 * step, 0.75)};
		CHECK(over[0] == doctest::Approx(0.1f).epsilon(0.02));
		CHECK(over[1] == doctest::Approx(3.5f).epsilon(0.01));
		CHECK(over[2] == doctest::Approx(3.f).epsilon(0.01));
	}
	// thinner to the side, none past the radius
	CHECK(texelAt(texels, place, 0.0, 0.75 + 3.5)[0] < 0.07f);
	CHECK(texelAt(texels, place, 0.0, 0.75 + 3.5)[0] > 0.f);
	CHECK(texelAt(texels, place, 0.0, 0.75 + 7.0)[0] == 0.f);
	// over the track the haze covers the texels whole; to its side less, and the heights are kept multiplied by the coverage, so
	// divided by it (as the shader does after the filtering) they are those of the slices however thin the haze is there
	CHECK(texelAt(texels, place, 0.0, 0.75)[3] == doctest::Approx(1.f));
	auto const *side{texelAt(texels, place, 0.0, 0.75 + 3.5)};
	CHECK(side[3] > 0.f);
	CHECK(side[3] < 1.f);
	CHECK(side[1] / side[3] == doctest::Approx(3.5f).epsilon(0.01));
	CHECK(side[2] / side[3] == doctest::Approx(3.f).epsilon(0.01));
	// past the radius nothing at all, the coverage included
	auto const *beyond{texelAt(texels, place, 0.0, 0.75 + 7.0)};
	CHECK(beyond[1] == 0.f);
	CHECK(beyond[2] == 0.f);
	CHECK(beyond[3] == 0.f);
	// and before the first slice
	CHECK(texelAt(texels, place, -107.0, 0.75)[0] == 0.f);
	// a track across the grid leaves them 3.5 m apart: as thick over it all the same
	auto const diagonal{gfx::SnowWakeField::Rasterize(trackOfClouds(-100.0, -100.0, 0.7071, 0.7071, 3.5, 80), place, room, texels)};
	CHECK(false == diagonal.Empty());
	for (auto step = 0; step < 18; ++step)
	{
		auto const along{20.0 + 13.0 * step};
		CHECK(texelAt(texels, place, -100.0 + 0.7071 * along, -100.0 + 0.7071 * along)[0] == doctest::Approx(0.1f).epsilon(0.04));
	}
}

TEST_CASE("snow wake map: the rectangle with the haze, within the map; nothing of a call is left in the next")
{
	auto const place{testMap()};
	gfx::SnowWakeField::WorkRoom room;
	std::vector<float> texels;
	auto const first{gfx::SnowWakeField::Rasterize(trackOfClouds(-50.0, 10.0, 1.0, 0.0, 2.5, 20), place, room, texels)};
	CHECK(first.x0 >= 0);
	CHECK(first.y0 >= 0);
	CHECK(first.x1 <= place.map.side);
	CHECK(first.y1 <= place.map.side);
	CHECK((first.x1 - first.x0) * place.map.texel < 80.f);
	CHECK((first.y1 - first.y0) * place.map.texel < 20.f);
	// the same slices again give the same map: the sums of the call before don't add to it
	auto const before{texelAt(texels, place, -30.0, 10.0)[0]};
	gfx::SnowWakeField::Rasterize(trackOfClouds(-50.0, 10.0, 1.0, 0.0, 2.5, 20), place, room, texels);
	CHECK(texelAt(texels, place, -30.0, 10.0)[0] == before);
	// slices out of the map, half out of it, and none at all
	auto const edge{gfx::SnowWakeField::Rasterize(trackOfClouds(370.0, 0.0, 1.0, 0.0, 2.5, 20), place, room, texels)};
	CHECK(edge.x1 == place.map.side);
	CHECK(gfx::SnowWakeField::Rasterize(trackOfClouds(600.0, 0.0, 1.0, 0.0, 2.5, 20), place, room, texels).Empty());
	CHECK(gfx::SnowWakeField::Rasterize({}, place, room, texels).Empty());
}

TEST_CASE("snow wake map: a rectangle takes in another")
{
	gfx::SnowWakeField::Rectangle none;
	CHECK(none.Empty());
	gfx::SnowWakeField::Rectangle some{4, 5, 10, 9};
	none.Include(some);
	CHECK(none.x0 == 4);
	CHECK(none.y1 == 9);
	some.Include(gfx::SnowWakeField::Rectangle{0, 7, 6, 20});
	CHECK(some.x0 == 0);
	CHECK(some.y0 == 5);
	CHECK(some.x1 == 10);
	CHECK(some.y1 == 20);
	some.Include(gfx::SnowWakeField::Rectangle{});
	CHECK(some.x1 == 10);
}

namespace
{

// the map without a gpu: what it was given
class RecordedMap : public gfx::SnowWakeField
{
  public:
	struct Upload
	{
		int x;
		int y;
		int width;
		int height;
		bool any; // a texel with haze in it
	};
	std::vector<Upload> uploads;
	int allocated{0};

  protected:
	bool gpuAllocate(int const Side) override
	{
		allocated = Side;
		return true;
	}
	void gpuRelease() override
	{
		allocated = 0;
	}
	void gpuUpload(int const X, int const Y, int const Width, int const Height, std::uint16_t const *Texels) override
	{
		auto const values{4 * static_cast<std::size_t>(Width) * Height};
		uploads.push_back(Upload{X, Y, Width, Height, std::any_of(Texels, Texels + values, [](std::uint16_t const Value) { return Value != 0; })});
	}
};

} // namespace

// a view which takes in the ground all around, however far
static gfx::SnowWakeField::Sight const allAround{};

TEST_CASE("snow wake map: given to the gpu only while the haze changes, where it is or was")
{
	RecordedMap map;
	snow_wake::Haze haze;
	glm::dvec3 const camera{950.0, 2.0, 30.0};
	// no map at the level none, and nothing to say of it
	map.Update(haze, camera, snow_wake::LEVEL_NONE, allAround);
	CHECK(map.allocated == 0);
	CHECK(map.Origin(camera).w == 0.f);
	// a map, and nothing given while no vehicle stirred the air
	map.Update(haze, camera, snow_wake::LEVEL_MEDIUM, allAround);
	CHECK(map.allocated == 256);
	CHECK(map.uploads.empty());
	CHECK(map.Origin(camera).w == 0.f);
	// a train went by: the rectangle with its haze, far smaller than the map
	runTrain(haze, 100.0, 40.0, 3.0, 1000.0);
	map.Update(haze, camera, snow_wake::LEVEL_MEDIUM, allAround);
	REQUIRE(map.uploads.size() == 1);
	CHECK(map.uploads.back().any);
	CHECK(map.uploads.back().width < 100);
	CHECK(map.uploads.back().height < 20);
	CHECK(map.Origin(camera).w == 1.f);
	CHECK(map.Params().x == doctest::Approx(1.f / 768.f));
	// the same haze again: nothing to give
	map.Update(haze, camera, snow_wake::LEVEL_MEDIUM, allAround);
	CHECK(map.uploads.size() == 1);
	// the camera a little further: the map stays where it lies, its middle is told from the new place
	auto const before{map.Origin(camera)};
	glm::dvec3 const stepped{camera.x + 10.0, camera.y, camera.z};
	map.Update(haze, stepped, snow_wake::LEVEL_MEDIUM, allAround);
	CHECK(map.uploads.size() == 1);
	CHECK(map.Origin(stepped).x == doctest::Approx(before.x - 10.f));
	// far enough for the map to be laid around it again: the haze lies 200 m (66 or 67 texels) further to the -x in the map now.
	// what the gpu holds outside the rectangle of the haze is zero, so only the rectangle where it was and the one where it is
	// now are given, not all of the map
	auto const first{map.uploads.front()};
	glm::dvec3 const away{camera.x + 200.0, camera.y, camera.z};
	map.Update(haze, away, snow_wake::LEVEL_MEDIUM, allAround);
	REQUIRE(map.uploads.size() == 2);
	auto const moved{map.uploads.back()};
	CHECK(moved.any);
	CHECK(moved.x <= first.x - 66);
	CHECK(moved.x + moved.width == first.x + first.width);
	CHECK(moved.width <= first.width + 67);
	CHECK(moved.y == first.y);
	CHECK(moved.height == first.height);
	CHECK(std::abs(map.Origin(away).x) < 3.f);
	// the haze settled: where it was is given once more, empty, and then nothing
	for (auto update = 0; update < 40 * 60; ++update)
	{
		haze.Update(1.0 / 60.0, snow_wake::GroundWind{0.f});
	}
	map.Update(haze, away, snow_wake::LEVEL_MEDIUM, allAround);
	REQUIRE(map.uploads.size() == 3);
	CHECK_FALSE(map.uploads.back().any);
	CHECK(map.Origin(away).w == 0.f);
	haze.Update(1.0 / 60.0, snow_wake::GroundWind{0.f});
	map.Update(haze, away, snow_wake::LEVEL_MEDIUM, allAround);
	CHECK(map.uploads.size() == 3);
	// another level: another map
	map.Update(haze, away, snow_wake::LEVEL_MAX, allAround);
	CHECK(map.allocated == 512);
}

TEST_CASE("snow wake map: on a curved body laid out in the local axes of the body at the camera")
{
	// at 52 N, 19 E the y of the world is 78 degrees off the vertical: a train running north lies along z of the map, not across the
	// x and z of the world
	auto const earth{world_geometry::body::earth()};
	world_geometry::set_current_body(earth);
	auto const ground{world_geometry::to_cartesian(earth, {0.9075712110370514, 0.3316125578789226, 100.0})};
	auto const north{world_geometry::from_local(ground, glm::dvec3{0.0, 0.0, 1.0})};
	snow_wake::Haze haze;
	runTrain(haze, 100.0, 40.0, 3.0, 50.0, 1.f, TrainLine{ground, north});
	RecordedMap map;
	auto const camera{ground + 2.0 * earth.up(ground)};
	map.Update(haze, camera, snow_wake::LEVEL_MEDIUM, allAround);
	REQUIRE(map.uploads.size() == 1);
	CHECK(map.uploads.back().any);
	CHECK(map.uploads.back().width < 20);
	CHECK(map.uploads.back().height > 50);
	CHECK(map.uploads.back().height < 100);
	CHECK(map.Origin(camera).w == 1.f);
	// the camera a little further along the north: the same map, its middle told from the new place in its axes
	auto const before{map.Origin(camera)};
	map.Update(haze, camera + 10.0 * north, snow_wake::LEVEL_MEDIUM, allAround);
	CHECK(map.uploads.size() == 1);
	CHECK(map.Origin(camera + 10.0 * north).y == doctest::Approx(before.y - 10.f).epsilon(1e-3));
	CHECK(map.Origin(camera + 10.0 * north).x == doctest::Approx(before.x).epsilon(1e-3));
	world_geometry::set_current_body(world_geometry::body::plane());
}

namespace
{

// the rotation of a view from the world axes to those of the eye: turned Yaw rad to the right of -z, tipped Pitch rad up
glm::dmat3 viewRotation(double const Yaw, double const Pitch)
{
	auto const pitched{glm::rotate(glm::dmat4{1.0}, -Pitch, glm::dvec3{1.0, 0.0, 0.0})};
	return glm::dmat3{glm::rotate(pitched, Yaw, glm::dvec3{0.0, 1.0, 0.0})};
}

double const tanWidth{std::tan(glm::radians(35.0))};
double const tanHeight{std::tan(glm::radians(22.5))};

} // namespace

TEST_CASE("snow wake sight: the ground the view takes in, up to its range")
{
	// level, along -z
	auto const ahead{gfx::SnowWakeField::SightOf(viewRotation(0.0, 0.0), tanWidth, tanHeight, 400.0)};
	REQUIRE(false == ahead.everywhere);
	CHECK(ahead.forward.x == doctest::Approx(0.0));
	CHECK(ahead.forward.y == doctest::Approx(-1.0));
	// what the view takes in and a margin, no more
	CHECK(ahead.halfAngle > glm::radians(35.0));
	CHECK(ahead.halfAngle < glm::radians(50.0));
	CHECK(ahead.Sees(glm::dvec2{0.0, -200.0}, 5.0));
	CHECK(ahead.Sees(glm::dvec2{100.0, -200.0}, 5.0));
	CHECK(false == ahead.Sees(glm::dvec2{0.0, 200.0}, 5.0));
	CHECK(false == ahead.Sees(glm::dvec2{200.0, 0.0}, 5.0));
	CHECK(false == ahead.Sees(glm::dvec2{-200.0, -50.0}, 5.0));
	// a cloud wide enough to reach into the view from beside it
	CHECK(ahead.Sees(glm::dvec2{200.0, -150.0}, 60.0));
	// around the camera whatever the direction
	CHECK(ahead.Sees(glm::dvec2{0.0, 20.0}, 5.0));
	CHECK(ahead.Sees(glm::dvec2{0.0, 0.0}, 5.0));
	// not past the range, but for what reaches into it
	CHECK(false == ahead.Sees(glm::dvec2{0.0, -420.0}, 5.0));
	CHECK(ahead.Sees(glm::dvec2{0.0, -420.0}, 30.0));

	// turned a quarter to the right: along +x
	auto const right{gfx::SnowWakeField::SightOf(viewRotation(glm::radians(90.0), 0.0), tanWidth, tanHeight, 400.0)};
	REQUIRE(false == right.everywhere);
	CHECK(right.forward.x == doctest::Approx(1.0));
	CHECK(right.Sees(glm::dvec2{200.0, 0.0}, 5.0));
	CHECK(false == right.Sees(glm::dvec2{0.0, -200.0}, 5.0));

	// tipped down, the view takes in more of the ground to its sides; straight down, all around
	auto const down{gfx::SnowWakeField::SightOf(viewRotation(0.0, glm::radians(-40.0)), tanWidth, tanHeight, 400.0)};
	REQUIRE(false == down.everywhere);
	CHECK(down.halfAngle > ahead.halfAngle);
	auto const steep{gfx::SnowWakeField::SightOf(viewRotation(0.0, glm::radians(-75.0)), tanWidth, tanHeight, 400.0)};
	CHECK(steep.everywhere);
	CHECK(steep.Sees(glm::dvec2{0.0, 200.0}, 5.0));
	CHECK(false == steep.Sees(glm::dvec2{0.0, 450.0}, 5.0));
	CHECK(gfx::SnowWakeField::SightOf(viewRotation(0.3, glm::radians(89.0)), tanWidth, tanHeight, 400.0).everywhere);

	// a view as good as the same needs no new map; one turned, or seeing further, does
	CHECK(ahead.Near(ahead));
	CHECK(ahead.Near(gfx::SnowWakeField::SightOf(viewRotation(glm::radians(0.1), 0.0), tanWidth, tanHeight, 400.5)));
	CHECK(false == ahead.Near(gfx::SnowWakeField::SightOf(viewRotation(glm::radians(3.0), 0.0), tanWidth, tanHeight, 400.0)));
	CHECK(false == ahead.Near(gfx::SnowWakeField::SightOf(viewRotation(0.0, 0.0), tanWidth, tanHeight, 300.0)));
	CHECK(false == ahead.Near(steep));
	CHECK(allAround.Near(gfx::SnowWakeField::Sight{}));
	CHECK(allAround.Sees(glm::dvec2{0.0, 5000.0}, 1.0));
}

TEST_CASE("snow wake map: only the haze the main view can show is worked into it")
{
	RecordedMap map;
	snow_wake::Haze haze;
	// the haze of a train lies along x from 880 to 1000, the camera stands beside its middle, 30 m off the track
	glm::dvec3 const camera{950.0, 2.0, 30.0};
	runTrain(haze, 100.0, 40.0, 3.0, 1000.0);
	map.Update(haze, camera, snow_wake::LEVEL_MEDIUM, allAround);
	REQUIRE(map.uploads.size() == 1);
	auto const whole{map.uploads.back()};
	CHECK(whole.any);
	// looking away from the track (+z): the slices next to the camera stay, the ends of the cloud behind its back don't
	auto const away{gfx::SnowWakeField::SightOf(viewRotation(glm::radians(180.0), 0.0), tanWidth, tanHeight, 1000.0)};
	map.Update(haze, camera, snow_wake::LEVEL_MEDIUM, away);
	REQUIRE(map.uploads.size() == 2);
	// the same view again: nothing to give
	map.Update(haze, camera, snow_wake::LEVEL_MEDIUM, away);
	CHECK(map.uploads.size() == 2);
	// turned to the track: all of the cloud in the view is there again
	auto const towards{gfx::SnowWakeField::SightOf(viewRotation(0.0, 0.0), tanWidth, tanHeight, 1000.0)};
	map.Update(haze, camera, snow_wake::LEVEL_MEDIUM, towards);
	REQUIRE(map.uploads.size() == 3);
	CHECK(map.uploads.back().any);
	CHECK(map.Origin(camera).w == 1.f);
	// in fog one sees 10 m through, a cloud 30 m away isn't drawn at all: the map is emptied where it was
	auto fogged{towards};
	fogged.range = 10.0;
	map.Update(haze, camera, snow_wake::LEVEL_MEDIUM, fogged);
	REQUIRE(map.uploads.size() == 4);
	CHECK(false == map.uploads.back().any);
	CHECK(map.Origin(camera).w == 0.f);
}

TEST_CASE("snow wake map: the air inside the vehicle of the camera is clear of the haze")
{
	// a vehicle 20 m long, 3 m wide and 4 m high, 2 m below the camera and 5 m ahead of it, turned a quarter (along x)
	auto const vehicle{glm::translate(glm::dmat4{1.0}, glm::dvec3{0.0, -2.0, -5.0}) * glm::rotate(glm::dmat4{1.0}, glm::radians(90.0), glm::dvec3{0.0, 1.0, 0.0})};
	auto const box{gfx::SnowWakeField::ClearBoxOf(vehicle, glm::dvec3{3.0, 4.0, 20.0})};
	auto const inBox{[&box](glm::vec3 const &World) {
		auto const place{glm::abs(glm::vec3{box * glm::vec4{World, 1.f}})};
		return std::max({place.x, place.y, place.z}) < 1.f;
	}};
	// the block reads the matrix as set when its last element is
	CHECK(box[3][3] == doctest::Approx(1.f));
	// in the vehicle: over its floor, under its roof, along it
	CHECK(inBox(glm::vec3{0.f, 0.f, -5.f}));
	CHECK(inBox(glm::vec3{9.f, 1.5f, -4.f}));
	CHECK(inBox(glm::vec3{-9.f, -1.5f, -6.f}));
	// beside it, past its ends, over its roof and under its floor
	CHECK(false == inBox(glm::vec3{0.f, 0.f, -2.f}));
	CHECK(false == inBox(glm::vec3{0.f, 0.f, -8.f}));
	CHECK(false == inBox(glm::vec3{11.f, 0.f, -5.f}));
	CHECK(false == inBox(glm::vec3{0.f, 2.5f, -5.f}));
	CHECK(false == inBox(glm::vec3{0.f, -2.5f, -5.f}));
	// the camera in no vehicle: the matrix is zero, and reads as not set
	CHECK(glm::mat4{0.f}[3][3] == 0.f);
}
