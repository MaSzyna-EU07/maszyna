/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the players of the server and the rooms they meet in, one for each scenery

#pragma once

#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "network/mp_protocol.h"
#include "network/server/clientmessage.h"
#include "network/server/outbox.h"

namespace network::mp_server
{

struct Player
{
	std::string id;
	std::string accountId;
	std::string login;
	std::string address;
	std::string connectedAt;
	std::string room; // its name
	ConnectionId connection{0};
	bool muted{false};
	bool dispatcher{false};
	bool stopped{false}; // by an administrator, see Rooms::Stop()
	bool loading{true}; // until its first message: the game sends nothing while it loads the scenery
	unsigned int statesSent{0};
	std::vector<RemoteVehicleDescription> consist;
	std::vector<RemoteVehicleState> state;
};

struct ChatLine
{
	std::string time;
	std::string login;
	std::string text;
	bool dispatcher{false};
};

// what the dispatchers did in a room, which a player who joins later has to do too: the last run of each event and the last level of
// each light, in the order they came
class DispatcherChanges
{
  public:
	// the change as the message with its number, which goes to the others; events by their names, lights by their models and indices
	nlohmann::json Record(nlohmann::json change, std::string const &key, bool light);
	std::vector<SharedText> Since(std::int64_t seq) const;

  private:
	std::int64_t last{0};
	std::map<std::int64_t, std::pair<std::string, SharedText>> changes; // by their numbers
	std::unordered_map<std::string, std::int64_t> numbers; // by the keys
	std::size_t lights{0};
};

struct Room
{
	std::string epoch; // tells the numbers of the changes of this room from those of one which ended
	std::vector<Player *> players;
	std::unordered_map<std::string, std::string> claims; // the players by the names of the vehicles they drive
	std::deque<ChatLine> chat;
	DispatcherChanges changes;
	std::optional<double> emptySince;
	std::vector<TrackSegment> trackMap;
	// the map being sent by one of the players
	std::string mapSender;
	double mapSince{0.0};
	std::vector<std::optional<std::vector<TrackSegment>>> mapChunks;
};

class Rooms
{
  public:
	Rooms(Outbox &newOutbox, Clock newClock) : outbox(newOutbox), clock(std::move(newClock)) {}

	// the code of the reason, empty when the account can join. a session it has already ends when it does and doesn't count
	std::string_view RefusalToJoin(std::string const &room, std::string const &accountId) const;
	// tells the others of the room
	Player &Join(Player player);
	void Leave(std::string const &playerId);
	// the reason is a text of the administrator, or empty
	void Kick(std::string const &playerId, std::string_view code, std::string_view reason = {});
	void KickAccount(std::string const &accountId, std::string_view code);
	// the train of the player stands until it is let go of, also when the player comes back meanwhile
	void Stop(Player &player, bool active);
	// ends the rooms which have been empty for long
	void Forget();

	Player *Find(std::string const &playerId);
	std::vector<Player *> OfAccount(std::string const &accountId);
	Room *FindRoom(std::string const &name);
	std::map<std::string, Room> const &All() const { return rooms; }
	std::size_t PlayerCount() const { return players.size(); }

	struct Claimed
	{
		std::vector<RemoteVehicleDescription> accepted;
		std::vector<std::string> taken; // by others
		bool roomFull{false};
	};
	Claimed Claim(Player const &player, std::span<RemoteVehicleDescription const> consist);
	void AddTrackMap(Player const &player, ClientMessage message);

	void Send(Player const &player, nlohmann::json const &message);
	void Broadcast(std::string const &room, nlohmann::json const &message, Player const *except = nullptr);
	void BroadcastState(Player &sender, double time);
	void TellDispatchers(std::string const &room);

  private:
	void release(Room &room, std::string const &playerId);

	Outbox &outbox;
	Clock clock;
	std::map<std::string, Room> rooms;
	std::unordered_map<std::string, std::unique_ptr<Player>> players;
	std::set<std::string, std::less<>> stopped; // the accounts
};

SharedText Shared(nlohmann::json const &message);
std::string_view RoleName(bool dispatcher);

} // namespace network::mp_server
