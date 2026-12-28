/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what is taken at most from the network, whoever sends it: another player, a dispatcher or the server itself. what the server takes
// from the games beside that is in network/server/serverlimits.h

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <unordered_map>
#include <glm/glm.hpp>

namespace network::limits
{

// the connection
constexpr std::size_t handshakeBytes{16 * 1024};
constexpr int handshakeSeconds{15};
constexpr int lookups{4}; // of the name of the server at once, each on a thread of its own
constexpr double loginAnswerSeconds{45.0}; // the server may have other logins to check first
constexpr double silenceSeconds{35.0}; // the server answers a ping every 10 s
constexpr double firstRetrySeconds{5.0};
constexpr double longestRetrySeconds{60.0};
constexpr double lostLineSeconds{20.0}; // the trains of the others wait for the line to the server to come back
constexpr double leftPlayerSeconds{10.0}; // the train of a player who left waits for them to come back
constexpr std::size_t messageBytes{4 * 1024 * 1024};
constexpr std::size_t waitingBytes{32 * 1024 * 1024}; // received and not read by the game yet, as while the scenery loads
constexpr std::size_t eventOverhead{64}; // what a message counts for beside its text
constexpr std::size_t unsentBytes{16 * 1024 * 1024};
constexpr std::size_t bytesPerFrame{2 * 1024 * 1024}; // handled in one frame, the rest waits for the next one

// the messages
constexpr int jsonDepth{16};
constexpr std::size_t jsonValues{400'000};
constexpr std::size_t players{64};
constexpr std::size_t vehiclesPerConsist{64};
constexpr std::size_t refusedInTrain{4}; // of those the others can't be shown, which hold the vehicles of a train apart
constexpr double coordinate{1e6}; // [m]
constexpr double speed{500.0}; // [km/h]
constexpr std::size_t nameBytes{256}; // of a vehicle, a model or an event of the scenery
constexpr std::size_t loginBytes{64};
constexpr std::size_t textBytes{512};

// the dispatcher's changes waiting for the scenery (the server keeps 4096 events and the lights of 1000 models), and those run
// in a frame
constexpr std::size_t dispatcherChanges{16'384};
constexpr std::size_t dispatcherChangesPerFrame{64};

// the vehicles made for the other players: each loads its files and stays until the scenario ends. the first ones of a player, a whole
// train, are always made; the rest comes out of what all share, of which nobody gets more than a quarter
constexpr int vehiclesMade{1536};
constexpr int vehiclesMadeSure{64};
constexpr int vehiclesMadeShare{vehiclesMade / 4};
constexpr double vehiclesMadePerPlayer{256.0};
constexpr double vehiclesMadeTime{600.0}; // [s] in which the vehicles of a player are given back to the budget, as the server has it

constexpr int claimedTrains{8}; // of the scenery, which one player drives

constexpr std::size_t radioSounds{256}; // different ones, each stays in the memory

// so many at once, then so many a second
struct Rate
{
	double burst;
	double perSecond;
};
constexpr Rate vehicleRate{1.0, 20.0};
constexpr Rate playerVehicleRate{1.0, 10.0};
constexpr Rate trackSearchRate{64.0, 64.0}; // of one player, for vehicles on tracks without a name or sent without their axles
constexpr Rate radioCallRate{4.0, 0.5};
constexpr Rate radioMessageRate{4.0, 0.5};
constexpr Rate radioStopRate{3.0, 0.05};
constexpr Rate noticeRate{4.0, 0.2}; // the lines over the picture
constexpr Rate logRate{200.0, 5.0};

} // namespace network::limits

namespace network
{

class RateLimit
{
public:
	explicit RateLimit(limits::Rate const limit) : rate(limit), left(limit.burst) {}

	// a time which isn't one, or goes back, adds nothing
	void Refill(double const seconds)
	{
		if (seconds > 0.0)
		{
			left = std::min(rate.burst, left + seconds * rate.perSecond);
		}
	}
	bool Ready(double const cost = 1.0) const { return left >= cost; }
	// how long until it's ready for the cost [s]
	double Wait(double const cost = 1.0) const { return Ready(cost) ? 0.0 : (std::min(cost, rate.burst) - left) / rate.perSecond; }
	// whether one more is allowed now
	bool Take(double const cost = 1.0)
	{
		if (false == Ready(cost))
		{
			return false;
		}
		left -= cost;
		return true;
	}

private:
	limits::Rate rate;
	double left;
};

// how many vehicles were made for the other players in the session. counted by their logins: a player who comes back goes on
// with the budget of before
class VehicleBudget
{
public:
	bool Spent(std::string const &login) const
	{
		auto const entry = madeFor.find(login);
		if (entry == madeFor.end() || entry->second.all < limits::vehiclesMadeSure)
		{
			return false;
		}
		return shared >= limits::vehiclesMade || entry->second.all >= limits::vehiclesMadeSure + limits::vehiclesMadeShare ||
		       entry->second.lately > limits::vehiclesMadePerPlayer - 1.0;
	}
	void Count(std::string const &login)
	{
		auto &entry = madeFor[login];
		if (entry.all >= limits::vehiclesMadeSure)
		{
			++shared;
		}
		++entry.all;
		entry.lately += 1.0;
	}
	// what a player was given lately comes back with time; the number of all of them doesn't, as each stays in the memory
	void Refill(double const seconds)
	{
		if (false == (seconds > 0.0))
		{
			return;
		}
		for (auto &[login, count] : madeFor)
		{
			count.lately = std::max(0.0, count.lately - seconds * limits::vehiclesMadePerPlayer / limits::vehiclesMadeTime);
		}
	}

private:
	struct Made
	{
		int all{0};
		double lately{0.0};
	};
	int shared{0};
	std::unordered_map<std::string, Made> madeFor;
};

// whether the vehicle of another player moves as a vehicle does, so that it may take part in the collisions here: one which has just
// appeared, jumps, or gives a speed it doesn't go with has to go on for a while first
class MotionCheck
{
public:
	// the vehicle drawn at the position after so many seconds, going with the speed [m/s] as its player says; onTrack: its axles are
	// on the tracks where its body is
	void Moved(glm::dvec3 const &position, double const speed, double const seconds, bool const onTrack)
	{
		double const expected = std::abs(speed) * seconds;
		if (last)
		{
			drift += glm::distance(position, *last) - expected;
		}
		last = position;
		if (double const allowed = allowedJump + allowedDelay * std::abs(speed); false == onTrack || false == (std::abs(drift) <= allowed))
		{
			drift = 0.0;
			steady = 0.0;
			return;
		}
		// small differences are forgotten with time: the clocks of the two games and the network don't agree to the frame
		double const forgotten = 0.2 * expected + 0.5 * seconds;
		drift = drift > 0.0 ? std::max(0.0, drift - forgotten) : std::min(0.0, drift + forgotten);
		steady += std::min(seconds, 0.1);
	}
	bool Steady() const { return steady >= steadyTime; }
	// looked at again a while later: something stands where the vehicle is
	void Postpone() { steady = steadyTime - 0.5; }
	void Reset() { *this = {}; }

private:
	static constexpr double allowedJump{2.0}; // [m]
	static constexpr double allowedDelay{0.1}; // [s]
	static constexpr double steadyTime{3.0}; // [s]
	std::optional<glm::dvec3> last;
	double drift{0.0}; // how far the vehicle went more (or less) than its speed takes it [m]
	double steady{0.0}; // [s]
};

// when the last state of a player came and how often they come, for the vehicles to be drawn between two of them and a while past the
// last one. they come 20 times a second, or 5 for a train far away
class StateClock
{
public:
	// the first one, or one of another train: it's drawn as it is
	void Restart()
	{
		sinceState = 0.0;
		elapsed = step + reserve;
	}
	void StateCame()
	{
		double const last = std::clamp(sinceState, shortestStep, longestStep);
		// a quarter of the way, so that one late or a change of the pace doesn't make the train jerk
		step = std::clamp(step + 0.25 * (last - step), shortestStep, longestStep);
		sinceState = 0.0;
		elapsed = 0.0;
	}
	void Advance(double const seconds)
	{
		sinceState += seconds;
		elapsed += seconds;
	}
	// how far on the way from the state drawn when the last one came to the last one, 0..1
	double Share() const { return std::clamp(elapsed / (step + reserve), 0.0, 1.0); }
	// how long past the last one the vehicles go on with their speed [s]
	double Beyond() const { return std::clamp(elapsed - step - reserve, 0.0, longestStep); }

private:
	static constexpr double shortestStep{0.04}; // [s]
	static constexpr double longestStep{0.2}; // [s]
	// [s] the way to a state takes longer than the next one is away: one which comes a frame or two late or early then changes the
	// speed drawn by a tenth rather than by half, and the trains are drawn as much behind at each pace
	static constexpr double reserve{0.1};
	double sinceState{0.0};
	double elapsed{0.0};
	double step{0.05};
};

// how long to wait before another try: longer each time
class RetryDelay
{
public:
	// [s]
	RetryDelay(double const firstWait, double const longestWait) : first(firstWait), longest(longestWait) {}

	// part: 0..1, drawn: up to a half longer, so that those who were cut off together don't come back together
	double Next(double const part)
	{
		double const now = next * (1.0 + 0.5 * part);
		next = std::min(longest, 2.0 * next);
		return now;
	}
	void Reset() { next = first; }

private:
	double first;
	double longest;
	double next{first};
};

} // namespace network
