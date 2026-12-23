/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what the multiplayer client takes at most from the network, whoever sends it: another player, a dispatcher or the server itself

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
constexpr double coordinate{1e6}; // [m]
constexpr std::size_t loginBytes{64};
constexpr std::size_t textBytes{512};

// the dispatcher's changes waiting for the scenery (the server keeps 4096 events and the lights of 1000 models), and those run
// in a frame
constexpr std::size_t dispatcherChanges{16'384};
constexpr std::size_t dispatcherChangesPerFrame{64};

// the vehicles made for the other players: each loads its files and stays until the scenario ends
constexpr int vehiclesMade{1536};
constexpr int vehiclesMadePerPlayer{256};

constexpr std::size_t radioSounds{256}; // different ones, each stays in the memory

// so many at once, then so many a second
struct Rate
{
	double burst;
	double perSecond;
};
constexpr Rate vehicleRate{1.0, 20.0};
constexpr Rate playerVehicleRate{1.0, 10.0};
constexpr Rate trackSearchRate{64.0, 160.0}; // of one player, for vehicles sent without the places of their axles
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
	explicit RateLimit(limits::Rate const rate) : rate(rate), left(rate.burst) {}

	void Refill(double const seconds) { left = std::min(rate.burst, left + seconds * rate.perSecond); }
	bool Ready() const { return left >= 1.0; }
	// whether one more is allowed now
	bool Take()
	{
		if (false == Ready())
		{
			return false;
		}
		left -= 1.0;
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
		return made >= limits::vehiclesMade || (entry != madeFor.end() && entry->second >= limits::vehiclesMadePerPlayer);
	}
	void Count(std::string const &login)
	{
		++made;
		++madeFor[login];
	}

private:
	int made{0};
	std::unordered_map<std::string, int> madeFor;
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

} // namespace network
