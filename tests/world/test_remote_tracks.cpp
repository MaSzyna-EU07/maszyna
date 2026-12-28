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

#include "engine.h"
#include "network/mp_tracks.h"
#include "scene/scene.h"
#include "scenery.h"
#include "simulation/simulation.h"
#include "tracks.h"
#include "vehicles.h"

#include <array>
#include <memory>
#include <string>
#include <vector>

// where the vehicles of the other players of a multiplayer session stand in this scenery (network/mp_tracks.cpp): the places of the
// axles go out as they are and are found again, on tracks without a name by the place of the vehicle, and a false place is refused

namespace {

using network::AxlePlaces;
using network::AxleTracks;
using network::NearestPlaces;
using network::RateLimit;
using network::RemoteVehicleState;
using test::Car;
using test::PathEnd;

// a scenery with a region the tracks laid are in
class Scenery
{
  public:
	Scenery()
	{
		test::reset_engine();
		test::reset_scenery();
		test::measured_tracks() = true;
		simulation::Region = m_region.get();
	}
	~Scenery()
	{
		test::measured_tracks() = false;
		simulation::Region = nullptr;
	}
	Scenery(Scenery const &) = delete;
	Scenery &operator=(Scenery const &) = delete;

	// puts the track in the region, at the middle of its ends
	TTrack &add(TTrack &Track)
	{
		Track.location(0.5 * (Track.Segment->FastGetPoint_0() + Track.Segment->FastGetPoint_1()));
		simulation::Region->insert(&Track);
		return Track;
	}
	// a track without a name along z, 64 m long
	TTrack &nameless(double const X, double const Z) { return add(railway.straight("", {X, 0.0, Z}, {X, 0.0, Z + 64.0})); }
	// one with a name, as the simulation finds it
	TTrack &named(std::string const &Name, glm::dvec3 const &From, glm::dvec3 const &To)
	{
		auto &track{test::lay_path(Name, test::straight_path(From, To), 1)};
		track.Segment = std::make_shared<TSegment>(&track);
		track.Segment->Init(From, To, 5.0);
		return add(track);
	}

	test::Railway railway;

  private:
	std::unique_ptr<scene::basic_region> m_region{std::make_unique<scene::basic_region>()};
};

AxlePlace at(TTrack &Track, double const Distance, double const Direction = 1.0, int const Path = 0)
{
	return {&Track, Path, Distance, Direction, 0, 0};
}

// what the player of the vehicle sends when its axles are at the places
RemoteVehicleState sent(AxlePlaces const &Places)
{
	Car car{"sender"};
	REQUIRE(car.object().PlaceAxles(Places));
	auto const &front{car.object().Axle0.pPosition};
	auto const &rear{car.object().Axle1.pPosition};
	RemoteVehicleState state;
	state.pos = 0.5 * (front + rear);
	state.front = glm::normalize(front - rear);
	state.axles = network::AxlesToSend(car.object().AxlePlaces());
	car.object().LiftAxles();
	REQUIRE(state.axles.size() == 2);
	return state;
}

double spacingOf(AxlePlaces const &Places)
{
	return std::abs(Places[0].distance - Places[1].distance);
}

bool same(std::optional<AxlePlaces> const &Found, AxlePlaces const &Places)
{
	if (false == Found.has_value())
	{
		return false;
	}
	for (std::size_t axle = 0; axle < Places.size(); ++axle)
	{
		auto const &found{(*Found)[axle]};
		auto const &place{Places[axle]};
		if (found.track != place.track || found.path != place.path || found.distance != doctest::Approx(place.distance) || found.direction != doctest::Approx(place.direction))
		{
			return false;
		}
	}
	return true;
}

} // namespace

TEST_CASE("remote tracks: axles on tracks without a name are found by the place of the vehicle")
{
	Scenery scenery;
	auto &first{scenery.nameless(0.0, 0.0)};
	auto &second{scenery.nameless(0.0, 64.0)};
	auto &third{scenery.nameless(0.0, 128.0)};
	scenery.railway.join(first, PathEnd::end, second, PathEnd::start);
	scenery.railway.join(second, PathEnd::end, third, PathEnd::start);
	// the tracks beside them, the same distances along them
	scenery.nameless(4.5, 0.0);
	scenery.nameless(4.5, 64.0);
	scenery.nameless(-4.5, 64.0);

	AxlePlaces const places{at(second, 40.0), at(second, 28.0)};
	auto const state{sent(places)};
	CHECK(state.axles[0].track.empty());
	RateLimit searches{{1.0, 0.0}};
	AxleTracks tracks;
	CHECK(same(tracks.Find(state, 12.0, searches), places));
	CHECK_FALSE(searches.Ready());

	// on over the joint: found among the tracks joined, with no more searches
	AxlePlaces const joint{at(third, 4.0), at(second, 56.0)};
	CHECK(same(tracks.Find(sent(joint), 12.0, searches), joint));
	AxlePlaces const beyond{at(third, 30.0), at(third, 18.0)};
	CHECK(same(tracks.Find(sent(beyond), 12.0, searches), beyond));

	// a vehicle just made, whose axles are how far apart isn't known yet
	RateLimit more{{8.0, 0.0}};
	CHECK(same(AxleTracks{}.Find(state, 0.0, more), places));
}

TEST_CASE("remote tracks: the tracks near are looked through as often as the limit lets it, and again after it")
{
	Scenery scenery;
	auto &here{scenery.nameless(0.0, 0.0)};
	auto &distant{scenery.nameless(0.0, 5000.0)};
	RateLimit searches{{1.0, 1.0}};
	AxleTracks tracks;
	AxlePlaces const places{at(here, 40.0), at(here, 28.0)};
	REQUIRE(same(tracks.Find(sent(places), 12.0, searches), places));
	AxlePlaces const moved{at(distant, 40.0), at(distant, 28.0)};
	auto const state{sent(moved)};
	CHECK_FALSE(tracks.Find(state, 12.0, searches).has_value());
	searches.Refill(1.0);
	CHECK(same(tracks.Find(state, 12.0, searches), moved));
	// the same state again takes no search
	searches.Refill(1.0);
	CHECK(same(tracks.Find(state, 12.0, searches), moved));
	CHECK(searches.Ready());

	// where there's no track it isn't looked for with each state
	auto lost{state};
	lost.pos = {500.0, 0.0, 500.0};
	CHECK_FALSE(tracks.Find(lost, 12.0, searches).has_value());
	searches.Refill(1.0);
	lost.pos.z += 1.0;
	CHECK_FALSE(tracks.Find(lost, 12.0, searches).has_value());
	CHECK(searches.Ready());
	lost.pos.z += 10.0;
	CHECK_FALSE(tracks.Find(lost, 12.0, searches).has_value());
	CHECK_FALSE(searches.Ready());
}

TEST_CASE("remote tracks: of short tracks without a name the ones the axles are on")
{
	Scenery scenery;
	std::vector<TTrack *> line;
	for (auto index = 0; index < 8; ++index)
	{
		line.push_back(&scenery.add(scenery.railway.straight("", {0.0, 0.0, 4.0 * index}, {0.0, 0.0, 4.0 * (index + 1)})));
		if (index > 0)
		{
			scenery.railway.join(*line[line.size() - 2], PathEnd::end, *line.back(), PathEnd::start);
		}
	}
	RateLimit searches{{1.0, 0.0}};
	AxleTracks tracks;
	for (auto index = 3; index < 8; ++index)
	{
		AxlePlaces const places{at(*line[index], 1.0), at(*line[index - 3], 1.0)};
		CHECK(same(tracks.Find(sent(places), 12.0, searches), places));
	}
}

TEST_CASE("remote tracks: a track laid the other way, a switch and a crossing without a name")
{
	Scenery scenery;
	RateLimit searches{{100.0, 0.0}};

	// from its end to its start, and a vehicle turned on it
	auto &against{scenery.add(scenery.railway.straight("", {50.0, 0.0, 64.0}, {50.0, 0.0, 0.0}))};
	AxlePlaces const turned{at(against, 20.0, -1.0), at(against, 32.0, -1.0)};
	CHECK(same(AxleTracks{}.Find(sent(turned), 12.0, searches), turned));

	// off to the side over the switch, whichever way it's set
	auto &turnout{scenery.add(scenery.railway.turnout("", {100.0, 0.0, 0.0}, {100.0, 0.0, 40.0}, {104.0, 0.0, 40.0}))};
	AxlePlaces const diverging{at(turnout, 34.0, 1.0, 1), at(turnout, 22.0, 1.0, 1)};
	CHECK(same(AxleTracks{}.Find(sent(diverging), 12.0, searches), diverging));

	// over a crossing against the points of the way: a negative one
	auto &crossing{scenery.add(scenery.railway.crossroads("", {{200.0, 0.0, 0.0}, {210.0, 0.0, 10.0}, {200.0, 0.0, 20.0}, {190.0, 0.0, 10.0}}))};
	for (auto const way : {-1, -2, -3, -4, -5, -6, 1, 6})
	{
		auto const direction{way < 0 ? -1.0 : 1.0};
		AxlePlaces const across{at(crossing, 6.0 + 1.5 * direction, direction, way), at(crossing, 6.0 - 1.5 * direction, direction, way)};
		auto const state{sent(across)};
		CHECK(state.axles[0].path == way);
		CHECK(same(AxleTracks{}.Find(state, 3.0, searches), across));
	}
	// a way the crossing doesn't have
	auto state{sent({at(crossing, 7.0, 1.0, 1), at(crossing, 4.0, 1.0, 1)})};
	state.axles[0].path = 7;
	CHECK_FALSE(AxleTracks{}.Find(state, 3.0, searches).has_value());
	test::take_journal();
}

TEST_CASE("remote tracks: one axle on a track with a name, the other on one without")
{
	Scenery scenery;
	auto &named{scenery.named("named", {0.0, 0.0, 0.0}, {0.0, 0.0, 64.0})};
	auto &nameless{scenery.nameless(0.0, 64.0)};
	scenery.railway.join(named, PathEnd::end, nameless, PathEnd::start);
	RateLimit searches{{100.0, 0.0}};
	AxlePlaces const places{at(nameless, 5.0), at(named, 57.0)};
	auto state{sent(places)};
	CHECK(state.axles[0].track.empty());
	CHECK(state.axles[1].track == "named");
	CHECK(same(AxleTracks{}.Find(state, 12.0, searches), places));
	// a track this scenery doesn't have
	state.axles[1].track = "unknown";
	CHECK_FALSE(AxleTracks{}.Find(state, 12.0, searches).has_value());
	// both with names, no search
	RateLimit none{{0.0, 0.0}};
	AxlePlaces const whole{at(named, 40.0), at(named, 28.0)};
	CHECK(same(AxleTracks{}.Find(sent(whole), 12.0, none), whole));
}

TEST_CASE("remote tracks: axles which can't be where the vehicle is are refused")
{
	Scenery scenery;
	auto &track{scenery.nameless(0.0, 0.0)};
	RateLimit searches{{100.0, 0.0}};
	AxlePlaces const places{at(track, 40.0), at(track, 28.0)};
	auto const honest{sent(places)};
	REQUIRE(same(AxleTracks{}.Find(honest, 12.0, searches), places));

	auto state{honest};
	SUBCASE("the vehicle is further along") { state.pos.z += 8.0; }
	SUBCASE("beside the track") { state.pos.x += 8.0; }
	SUBCASE("far away") { state.pos = {3000.0, 0.0, 3000.0}; }
	SUBCASE("facing the other way") { state.front = -state.front; }
	SUBCASE("across the track") { state.front = {1.0, 0.0, 0.0}; }
	SUBCASE("past the end of the track") { state.axles[0].distance = 90.0; }
	SUBCASE("both axles at one point") { state.axles[1].distance = state.axles[0].distance; }
	SUBCASE("an axle too far from the other") { state.axles[1].distance = 2.0; }
	SUBCASE("on a way of a switch the track doesn't have") { state.axles[0].path = 1; }
	SUBCASE("none sent") { state.axles.clear(); }
	CHECK_FALSE(AxleTracks{}.Find(state, 12.0, searches).has_value());
	// nor with the track known from the state before
	AxleTracks tracks;
	REQUIRE(tracks.Find(honest, 12.0, searches).has_value());
	CHECK_FALSE(tracks.Find(state, 12.0, searches).has_value());

	// looking counts no axle
	CHECK(track.Dynamics.empty());
}

TEST_CASE("remote tracks: a track with a name isn't taken for one without")
{
	Scenery scenery;
	auto &named{scenery.named("named", {0.0, 0.0, 0.0}, {0.0, 0.0, 64.0})};
	auto state{sent({at(named, 40.0), at(named, 28.0)})};
	state.axles[0].track.clear();
	state.axles[1].track.clear();
	RateLimit searches{{100.0, 0.0}};
	CHECK_FALSE(AxleTracks{}.Find(state, 12.0, searches).has_value());
}

TEST_CASE("remote tracks: places which can't be sent aren't")
{
	Scenery scenery;
	auto &track{scenery.nameless(0.0, 0.0)};
	CHECK(network::AxlesToSend({at(track, 40.0), at(track, 28.0)}).size() == 2);
	CHECK(network::AxlesToSend({at(track, 40.0), AxlePlace{}}).empty());
	CHECK(network::AxlesToSend({at(track, 40.0), at(track, -1.0)}).empty());
	CHECK(network::AxlesToSend({at(track, 40.0, 1.0, 8), at(track, 28.0)}).empty());
	// "none" is how the scenery files write no name, and a name in the letters of one machine isn't found on another
	auto const sentname = [&scenery](std::string const &Name) {
		auto &other{scenery.railway.straight(Name, {0.0, 0.0, 0.0}, {0.0, 0.0, 64.0})};
		return network::AxlesToSend({at(other, 40.0), at(other, 28.0)}).front().track;
	};
	CHECK(sentname("none").empty());
	CHECK(sentname("t\xB3uszcz").empty());
	CHECK(sentname("t1") == "t1");
}

TEST_CASE("remote tracks: the nearest track, also in the next section and for a long one")
{
	Scenery scenery;
	// its middle is 40 m into the next section of the region
	auto &next{scenery.named("next", {0.0, 0.0, 1008.0}, {0.0, 0.0, 1072.0})};
	auto const found{NearestPlaces({3.0, 0.0, 996.0}, {0.0, 0.0, -1.0}, 0.0)};
	REQUIRE(found.has_value());
	CHECK((*found)[0].track == &next);
	CHECK((*found)[0].direction == doctest::Approx(-1.0));
	CHECK_FALSE(NearestPlaces({40.0, 0.0, 1040.0}, {0.0, 0.0, 1.0}, 0.0).has_value());

	auto &longtrack{scenery.named("long", {-300.0, 0.0, -2000.0}, {-300.0, 0.0, -500.0})};
	auto const end{NearestPlaces({-300.0, 0.0, -510.0}, {0.0, 0.0, 1.0}, 6.0)};
	REQUIRE(end.has_value());
	CHECK((*end)[0].track == &longtrack);
	CHECK((*end)[0].distance == doctest::Approx(1496.0).epsilon(0.001));
	CHECK((*end)[1].distance == doctest::Approx(1484.0).epsilon(0.001));
}
