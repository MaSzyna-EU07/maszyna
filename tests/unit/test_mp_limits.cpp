#include "stdafx.h"
#include "doctest.h"
#include "network/mp_limits.h"

#include <cmath>
#include <limits>
#include <string>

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
	for (int i = 0; i < network::limits::vehiclesMadePerPlayer; ++i)
	{
		REQUIRE_FALSE(budget.Spent("greedy"));
		budget.Count("greedy");
	}
	CHECK(budget.Spent("greedy"));
	CHECK_FALSE(budget.Spent("other"));
	// under new logins all the time, as a hostile server could send them
	for (int i = network::limits::vehiclesMadePerPlayer; i < network::limits::vehiclesMade; ++i)
	{
		auto const login{"player" + std::to_string(i)};
		REQUIRE_FALSE(budget.Spent(login));
		budget.Count(login);
	}
	CHECK(budget.Spent("other"));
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
