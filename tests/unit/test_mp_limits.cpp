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
#include "network/mp_limits.h"
#include "network/mp_protocol.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

// what the multiplayer client takes at most from the network (network/mp_limits.h)

TEST_CASE("mp_limits: a rate allows a burst, then what comes back with time")
{
	network::RateLimit limit{{3.0, 0.5}};
	CHECK(limit.Take());
	CHECK(limit.Take());
	CHECK(limit.Take());
	CHECK_FALSE(limit.Take());
	limit.Refill(1.0);
	CHECK_FALSE(limit.Take());
	limit.Refill(1.0);
	CHECK(limit.Take());
	CHECK_FALSE(limit.Take());
	// a long quiet gives no more than the burst
	limit.Refill(1000.0);
	CHECK(limit.Take());
	CHECK(limit.Take());
	CHECK(limit.Take());
	CHECK_FALSE(limit.Take());
}

TEST_CASE("mp_limits: the vehicles made for one player and for all of them")
{
	network::VehicleBudget budget;
	constexpr int perPlayer{static_cast<int>(network::limits::vehiclesMadePerPlayer)};
	for (int i = 0; i < perPlayer; ++i)
	{
		REQUIRE_FALSE(budget.Spent("greedy"));
		budget.Count("greedy");
	}
	CHECK(budget.Spent("greedy"));
	CHECK_FALSE(budget.Spent("other"));
	// one who changes the train all evening gets no more than a quarter of what all share
	int made{perPlayer};
	while (made < 10'000)
	{
		budget.Refill(network::limits::vehiclesMadeTime);
		if (budget.Spent("greedy"))
		{
			break;
		}
		budget.Count("greedy");
		++made;
	}
	CHECK(made == network::limits::vehiclesMadeSure + network::limits::vehiclesMadeShare);
}

TEST_CASE("mp_limits: whatever the others took, a player's first train is made")
{
	network::VehicleBudget budget;
	for (auto const *const login : {"a", "b", "c", "d", "e"})
	{
		for (int i = 0; i < network::limits::vehiclesMade; ++i)
		{
			budget.Refill(network::limits::vehiclesMadeTime);
			if (false == budget.Spent(login))
			{
				budget.Count(login);
			}
		}
	}
	for (int i = 0; i < network::limits::vehiclesMadeSure; ++i)
	{
		REQUIRE_FALSE(budget.Spent("late"));
		budget.Count("late");
	}
	CHECK(budget.Spent("late"));
}

TEST_CASE("mp_limits: what a player was given comes back with time")
{
	network::VehicleBudget budget;
	while (false == budget.Spent("jan"))
	{
		budget.Count("jan");
	}
	budget.Refill(std::numeric_limits<double>::quiet_NaN());
	budget.Refill(-10.0);
	CHECK(budget.Spent("jan"));
	budget.Refill(network::limits::vehiclesMadeTime / network::limits::vehiclesMadePerPlayer);
	CHECK_FALSE(budget.Spent("jan"));

	network::RateLimit limit{{2.0, 1.0}};
	CHECK(limit.Take(2.0));
	limit.Refill(std::numeric_limits<double>::quiet_NaN());
	CHECK_FALSE(limit.Ready());
	CHECK(limit.Wait() == doctest::Approx(1.0));
	limit.Refill(1.0);
	CHECK(limit.Take());
}

namespace
{

constexpr double frame{1.0 / 60.0};

// goes on along z from the position for so many frames
glm::dvec3 run(network::MotionCheck &motion, glm::dvec3 position, double const speed, int const frames)
{
	for (int i = 0; i < frames; ++i)
	{
		position.z += speed * frame;
		motion.Moved(position, speed, frame, true);
	}
	return position;
}

} // namespace

TEST_CASE("mp_limits: a vehicle collides only once it moved steadily for a while")
{
	network::MotionCheck motion;
	auto const position{run(motion, {0.0, 0.0, 0.0}, 30.0, 120)};
	CHECK_FALSE(motion.Steady());
	run(motion, position, 30.0, 90);
	CHECK(motion.Steady());

	network::MotionCheck standing;
	run(standing, {5.0, 0.0, 0.0}, 0.0, 200);
	CHECK(standing.Steady());
}

TEST_CASE("mp_limits: a vehicle which jumps doesn't collide for a while")
{
	network::MotionCheck motion;
	auto position{run(motion, {0.0, 0.0, 0.0}, 10.0, 240)};
	REQUIRE(motion.Steady());

	SUBCASE("onto the train of the player")
	{
		position.z += 40.0;
		motion.Moved(position, 10.0, frame, true);
	}
	SUBCASE("to the next track")
	{
		position.x += 4.0;
		motion.Moved(position, 10.0, frame, true);
	}
	SUBCASE("spread over some frames, as it is drawn")
	{
		for (int i = 0; i < 12; ++i)
		{
			position.z += 1.0;
			motion.Moved(position, 0.0, frame, true);
		}
	}
	SUBCASE("a speed it doesn't go with")
	{
		for (int i = 0; i < 30; ++i)
		{
			motion.Moved(position, 138.0, frame, true);
		}
	}
	SUBCASE("off the track of its axles")
	{
		motion.Moved(position, 10.0, frame, false);
	}
	SUBCASE("to nowhere")
	{
		motion.Moved(glm::dvec3{std::numeric_limits<double>::quiet_NaN()}, 10.0, frame, true);
	}
	CHECK_FALSE(motion.Steady());
	run(motion, position, 0.0, 240);
	CHECK(motion.Steady());
}

TEST_CASE("mp_limits: the unevenness of a network keeps a vehicle in the collisions")
{
	network::MotionCheck motion;
	double const speed{44.0};
	bool steady{true};
	for (int i = 0; i < 1200; ++i)
	{
		// drawn up to 40 ms early or late
		double const late{0.02 * std::sin(i * 0.7) + 0.02 * std::sin(i * 0.05)};
		motion.Moved({0.0, 0.0, speed * (i * frame + late)}, speed, frame, true);
		steady = steady && (i < 300 || motion.Steady());
	}
	CHECK(steady);
}

TEST_CASE("mp_limits: a vehicle standing in another one is looked at again later")
{
	network::MotionCheck motion;
	run(motion, {0.0, 0.0, 0.0}, 0.0, 240);
	REQUIRE(motion.Steady());
	motion.Postpone();
	CHECK_FALSE(motion.Steady());
	run(motion, {0.0, 0.0, 0.0}, 0.0, 40);
	CHECK(motion.Steady());
}

TEST_CASE("mp_limits: the wait before another login grows up to the longest")
{
	network::RetryDelay delay{30.0, 120.0};
	CHECK(delay.Next(0.0) == doctest::Approx(30.0));
	CHECK(delay.Next(0.0) == doctest::Approx(60.0));
	CHECK(delay.Next(0.0) == doctest::Approx(120.0));
	CHECK(delay.Next(0.0) == doctest::Approx(120.0));
	delay.Reset();
	// not the same for all
	CHECK(delay.Next(1.0) == doctest::Approx(45.0));
	CHECK(delay.Next(0.5) == doctest::Approx(75.0));
}

namespace
{

struct Ride
{
	double slowest{1.0}; // of the speed it goes with
	double fastest{1.0};
	bool steady{true}; // stayed in the collisions
};

// a train going at the speed [m/s], drawn from states which come so many (first) apart by so many seconds (second), each up to the
// jitter [s] late; looked at once it went for 4 s
Ride ride(double const speed, std::vector<std::pair<int, double>> const &paces, double const jitter)
{
	network::StateClock clock;
	network::MotionCheck motion;
	clock.Restart();
	Ride seen;
	double sentAt{0.0};
	double now{0.0};
	network::RemoteVehicleState drawn;
	network::RemoteVehicleState from;
	network::RemoteVehicleState to;
	to.vel = speed * 3.6;
	int count{0};
	for (auto const &[states, apart] : paces)
	{
		for (int i = 0; i < states; ++i)
		{
			sentAt += apart;
			double const comes = sentAt + 0.05 + jitter * std::abs(std::sin(1.7 * ++count));
			while (now < comes)
			{
				clock.Advance(frame);
				auto const next = network::DrawnState(from, to, clock);
				motion.Moved(next.pos, speed, frame, true);
				if (now > 4.0)
				{
					seen.slowest = std::min(seen.slowest, (next.pos.z - drawn.pos.z) / (speed * frame));
					seen.fastest = std::max(seen.fastest, (next.pos.z - drawn.pos.z) / (speed * frame));
					seen.steady = seen.steady && motion.Steady();
				}
				drawn = next;
				now += frame;
			}
			clock.StateCame();
			from = drawn;
			to.pos.z = speed * sentAt;
		}
	}
	return seen;
}

} // namespace

TEST_CASE("mp_limits: a train is drawn evenly from 20 states a second and from 5, and when the pace changes")
{
	for (double const speed : {3.0, 15.0, 44.0, 83.0})
	{
		CAPTURE(speed);
		auto const close = ride(speed, {{200, 0.05}}, 0.0);
		CHECK(close.slowest > 0.8);
		CHECK(close.fastest < 1.2);
		CHECK(close.steady);
		auto const distant = ride(speed, {{60, 0.2}}, 0.0);
		CHECK(distant.slowest > 0.85);
		CHECK(distant.fastest < 1.15);
		CHECK(distant.steady);
		// over a network which holds them back by up to 40 ms, away and back again: it never stops, goes back or leaves the collisions
		auto const changed = ride(speed, {{120, 0.05}, {60, 0.2}, {200, 0.05}}, 0.04);
		CHECK(changed.slowest > 0.5);
		CHECK(changed.fastest < 1.6);
		CHECK(changed.steady);
	}
}
