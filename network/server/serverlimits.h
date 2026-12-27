/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what the server takes from the games, and what its connections share

#pragma once

#include <cstddef>
#include <deque>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "network/mp_limits.h"
#include "network/mp_protocol.h"

namespace network::mp_server
{

constexpr std::size_t roomCount{50};
constexpr std::size_t playersPerRoom{limits::players};
constexpr std::size_t playerCount{256};
constexpr std::size_t vehiclesPerRoom{1024};
constexpr std::size_t chatKept{100}; // for the administrators
constexpr std::size_t trackSegments{50'000};
constexpr std::size_t trackChunks{40};
constexpr std::size_t segmentsPerChunk{2'000};
constexpr std::size_t lightsKept{8'000}; // of 1000 models
constexpr std::size_t eventsKept{4'096};
// [s] a room without players is kept: a line which dropped at the server's end drops all of them, and what the dispatchers set has to
// be there when they come back
constexpr double roomKeptSeconds{300.0};

constexpr double trackMapSeconds{30.0}; // for one player to send the map of the tracks, then another one may

constexpr double loginSeconds{10.0};
constexpr double heartbeatSeconds{15.0};
// a connection which answers none of so many pings in a row is ended
constexpr int missedAnswers{2};
constexpr std::size_t messageBytes{256 * 1024};
constexpr std::size_t loginMessageBytes{4 * 1024};
constexpr std::size_t waitingLogins{256};
// a school or a dormitory is one address, and after a restart of the server all of its players come back at once
constexpr std::size_t waitingLoginsPerAddress{16};

// the states of the trains further away than that go to a player only every so many times, five times a second, which the game still
// draws smoothly; and few while the scenery loads, as the game doesn't read them then
constexpr double farDistance{3'000.0}; // [m]
constexpr unsigned int farEvery{4};
constexpr unsigned int loadingEvery{20};

constexpr double radioRange{200.0}; // [m] between the sender of a radio message and the train
constexpr double blockedSeconds{300.0}; // an account can't log in after being disconnected for moving in an impossible way
constexpr double tokenSeconds{900.0}; // a lost connection can be made again without the password
constexpr double adminSessionSeconds{12.0 * 60.0 * 60.0};

// a limit of a rate which knows the time of the server
class TimedLimit
{
  public:
	explicit TimedLimit(limits::Rate const rate) : limit(rate) {}

	bool Take(double const now, double const cost = 1.0)
	{
		pass(now);
		return limit.Take(cost);
	}
	// how long until Take() would do [s]
	double Wait(double const now, double const cost = 1.0)
	{
		pass(now);
		return limit.Wait(cost);
	}

  private:
	void pass(double const now)
	{
		limit.Refill(now - last.value_or(now));
		last = now;
	}

	RateLimit limit;
	std::optional<double> last;
};

// the messages of one connection: all of them, and those of each type
class MessageBudget
{
  public:
	MessageBudget();
	bool Count(std::size_t bytes, double now);
	bool Take(std::string_view type, double now);
	double WaitForConsist(double now);
	// true the first time in a second that a type is refused: the sender is told once, not for every message
	bool FirstRefusal(std::string_view type, double now);

  private:
	TimedLimit messages;
	TimedLimit bytes;
	TimedLimit consists;
	std::map<std::string, TimedLimit, std::less<>> types;
	std::map<std::string, double, std::less<>> refusedAt;
};

// a login which has to wait
struct LoginWait
{
	std::string_view code; // of the refusal
	double seconds{0.0};
};

// the guesses of passwords. nobody is locked out for good by the guesses of others: the waits grow with the wrong passwords, end with the
// right one, and an address the account logged in from before doesn't wait for the guesses made from elsewhere
class LoginGuard
{
  public:
	// a login is about to be checked, which counts as a wrong one until it's told otherwise; or how long to wait with it
	std::optional<LoginWait> Begin(std::string_view login, std::string_view address, double now);
	void Succeeded(std::string_view login, std::string_view address, double now);
	// it was given up without an answer
	void Cancelled(std::string_view login, std::string_view address);
	void Forget(double now);

  private:
	struct Failures
	{
		int count{0};
		double last{0.0};
	};
	using FailureMap = std::unordered_map<std::string, Failures>;

	static double wait(FailureMap const &map, std::string const &key, int free, double now);
	static void takeBack(FailureMap &map, std::string const &key);

	std::unordered_map<std::string, std::deque<double>> attempts; // of the addresses
	FailureMap pairs; // of an account from an address
	FailureMap accounts;
	std::unordered_map<std::string, std::vector<std::string>> known; // the addresses an account logged in from
};

// the other players' games load each vehicle of a kind they haven't got yet and keep it until the scenario ends. an account may show
// only so many new ones in a time; those it showed before cost nothing
class VehicleLoads
{
  public:
	// 0 when the consist may be shown now, else how long to wait [s]
	double Take(std::string const &account, std::span<remote_vehicle_desc const> consist, double now);

  private:
	struct Shown
	{
		std::map<std::string, int> kinds;
		TimedLimit budget{{256.0, 256.0 / 600.0}};
	};
	std::unordered_map<std::string, Shown> accounts;
};

// the logins of lost connections: a secret given with each login, which takes the place of the password for a while and is good for once
class LoginTokens
{
  public:
	std::string Issue(std::string const &account, double now);
	// keeps it alive while the player is connected
	void Extend(std::string const &account, double now);
	bool Use(std::string const &account, std::string_view token, double now);
	void Forget(std::string const &account);

  private:
	struct Kept
	{
		std::string digest; // of the token, not the token itself
		double until{0.0};
	};
	std::unordered_map<std::string, Kept> tokens;
};

// an address as the limits count it: an IPv4 one whole, of an IPv6 one the network (/64), which one customer has all of
std::string AddressKey(std::string_view address);

} // namespace network::mp_server
