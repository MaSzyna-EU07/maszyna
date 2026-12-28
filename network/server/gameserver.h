/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the server of the multiplayer sessions: takes the messages of the connections and answers through the outbox. it knows neither the
// sockets nor the clock, so that the tests run it whole

#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "network/server/accountstore.h"
#include "network/server/adminservice.h"
#include "network/server/clientmessage.h"
#include "network/server/movementguard.h"
#include "network/server/outbox.h"
#include "network/server/rooms.h"
#include "network/server/serverlimits.h"

namespace network::mp_server
{

struct GameServerParts
{
	AccountStore &store;
	Outbox &outbox;
	Worker &worker;
	Clock clock;
	Log log;
	bool playerCollisions{false}; // the trains of different players collide
};

class GameServer
{
  public:
	explicit GameServer(GameServerParts const &newParts);

	void Connected(ConnectionId id, std::string const &address);
	void Received(ConnectionId id, std::string_view text);
	// a ping or a pong of the WebSocket: counts in the budget of the connection as a message does
	void ReceivedControl(ConnectionId id, std::size_t bytes);
	void Closed(ConnectionId id);
	// what waits for its time; several times a second
	void Tick();
	// tells everybody that the server ends: the players come back by themselves once it is there again
	void Stopping();

	// lets the first administrator be made from the panel; empty once there is one
	std::string const &SetupCode() const { return admins.SetupCode(); }

  private:
	struct Connection
	{
		std::string address;
		std::string addressKey;
		double since{0.0};
		MessageBudget budget;
		bool checking{false}; // a password
		bool closing{false};
		std::string player; // the id, once logged in
		std::string account; // of the player
		std::optional<AdminSession> admin;
		// a consist over the budget waits for its time, as the game sends one only when it changes
		std::optional<ClientMessage> consist;
		double consistAt{0.0};
	};
	// what goes on for an account over the connections of its player: a new one begins none of it anew
	struct Activity
	{
		std::string room;
		MovementGuard guard;
		MessageBudget budget;
		TimedLimit logins{loginRate};
		double usedAt{0.0};
	};

	void send(ConnectionId id, nlohmann::json const &message);
	void close(ConnectionId id, std::uint16_t code, std::string_view reason);
	void refuse(ConnectionId id, std::string_view code, double wait = 0.0);
	MessageBudget &budgetOf(Connection &connection);
	// false once the connection is over its budget, it's closed then
	bool count(ConnectionId id, Connection &connection, std::size_t bytes);
	void refuseMessage(ConnectionId id, ClientMessage const &message, std::string_view reason);
	std::size_t waitingLoginsOf(std::string_view addressKey) const;

	void logIn(ConnectionId id, ClientMessage const &message);
	void logInPlayer(ConnectionId id, ClientMessage const &message, std::string const &room);
	void logInAdmin(ConnectionId id, ClientMessage const &message);
	void setUpAdmin(ConnectionId id, ClientMessage const &message);
	void welcomeAdmin(ConnectionId id, Admin const &admin);
	// waits for the password to be checked against the hash, then goes on with the action when it's right and the line still there
	// with a new hash of it when the kept one is weak, else an empty text
	void checkPassword(ConnectionId id, ClientMessage const &message, std::string const &hash, std::function<void(std::string const &)> action);
	void join(ConnectionId id, std::string const &accountId, ClientMessage const &message, std::string const &room);

	void handle(ConnectionId id, Player &player, ClientMessage const &message);
	void takeOverBudget(ConnectionId id, Player &player, ClientMessage const &message);
	void takeConsist(ConnectionId id, Player &player, ClientMessage const &message);
	bool takeState(ConnectionId id, Player &player, ClientMessage const &message);
	void takeChat(ConnectionId id, Player &player, ClientMessage const &message);
	void takeDispatcher(ConnectionId id, Player &player, ClientMessage const &message);
	void takeRadio(ConnectionId id, Player &player, ClientMessage const &message);
	MovementGuard &guardOf(Player const &player);
	// runs the change of what is on the disk. one which fails is told in the log, once until one succeeds
	void save(std::function<void()> const &change);
	void saveSessions();
	void forgetOld();

	GameServerParts parts;
	Rooms rooms;
	LoginTokens tokens;
	AdminService admins;
	std::unordered_map<ConnectionId, Connection> connections;
	LoginGuard playerLogins;
	LoginGuard adminLogins;
	VehicleLoads vehicleLoads;
	std::unordered_map<std::string, Activity> activities; // by the accounts
	std::unordered_map<std::string, double> blocked; // the accounts and until when
	double forgetAt{0.0};
	double saveAt{0.0};
	bool saveFailed{false};
};

} // namespace network::mp_server
