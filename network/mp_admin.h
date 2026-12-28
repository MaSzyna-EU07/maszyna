/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the game's side of the panel of the administrators (--admin): what the server said last, and what it's asked for

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>
#include <nlohmann/json_fwd.hpp>

#include "network/mp_websocket.h"

namespace network
{

struct AdminPlayer
{
	std::string id;
	std::string login;
	std::string address;
	std::string connectedAt;
	std::string lead; // the type of the first vehicle
	bool dispatcher{false};
	bool muted{false};
	bool stopped{false};
	int vehicles{0};
	double speed{0.0}; // [km/h]
	std::vector<glm::dvec2> cars; // where they are: x and z
};

struct AdminChatLine
{
	std::string time;
	std::string login;
	std::string text;
	bool dispatcher{false};
};

struct AdminRoom
{
	std::string scenery;
	bool hasMap{false};
	std::vector<AdminPlayer> players;
	std::vector<AdminChatLine> chat;
};

struct AdminStatus
{
	std::int64_t uptime{0}; // [s]
	int players{0};
	int accounts{0};
	std::vector<AdminRoom> rooms;
};

// of a player, or of an administrator, who has only the id, the login and the time
struct AdminAccount
{
	std::string id;
	std::string login;
	std::string email;
	std::string createdAt;
	bool muted{false};
	bool dispatcher{false};
};

struct AdminMap
{
	std::string scenery;
	std::vector<glm::dvec4> segments; // x and z of both ends of each piece of the tracks
};

// what became of a request
struct AdminOutcome
{
	std::string what;
	std::string code; // empty when it was done
};

class AdminClient
{
public:
	enum class State
	{
		offline,
		connecting,
		online
	};

	struct Server
	{
		std::string host;
		std::uint16_t port{0};
		bool useTls{true};
	};

	void LogIn(Server const &server, std::string const &login, std::string password);
	// makes the first administrator of a new server, by the code from its console
	void SetUp(Server const &server, std::string const &setupCode, std::string const &login, std::string password);
	void LogOut();
	// to be called every frame
	void Update(double seconds);

	State Current() const noexcept { return state; }
	// why it isn't connected: a code of the server, else the text of the connection; both empty when nothing went wrong
	std::string const &Code() const noexcept { return code; }
	std::string const &Fault() const noexcept { return fault; }
	std::string const &OwnId() const noexcept { return ownId; }

	AdminStatus const &Status() const noexcept { return status; }
	AdminMap const &Map() const noexcept { return map; }
	std::vector<AdminAccount> const &Accounts() const noexcept { return accounts; }
	std::vector<AdminAccount> const &Admins() const noexcept { return admins; }

	// asks for the map of the scenery, once; a room may have none yet
	void WantMap(std::string const &scenery);
	// a request which changes something: its name and fields, as network/server/adminservice.cpp reads them
	void Do(std::string_view what, nlohmann::json const &fields);
	// of the last such request, once
	std::optional<AdminOutcome> TakeOutcome();

private:
	void open(Server const &server, nlohmann::json const &login);
	void close(std::string newCode, std::string newFault);
	void ask(std::string_view what, nlohmann::json const &fields);
	void onEvent(SocketEvent const &event);
	void onMessage(std::string_view text);
	void onResult(nlohmann::json const &message);
	void onAnswer(std::string const &what, nlohmann::json const &data);

	WebSocket socket;
	State state{State::offline};
	std::string greeting; // sent once connected
	std::string code;
	std::string fault;
	std::string ownId;
	double silence{0.0}; // [s]
	double untilStatus{0.0}; // [s]
	int requests{0};
	std::string wantedMap;
	AdminStatus status;
	AdminMap map;
	std::vector<AdminAccount> accounts;
	std::vector<AdminAccount> admins;
	std::optional<AdminOutcome> outcome;
};

} // namespace network
