/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "network/server/gameserver.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <memory>
#include <stdexcept>
#include <utility>

#include "network/mp_json.h"

namespace network::mp_server
{

namespace
{

constexpr std::uint16_t closeRefused{4001};
constexpr std::uint16_t closeLimit{4008};
constexpr double forgetEvery{30.0}; // [s]
constexpr double activityKept{600.0}; // [s] after the player left
constexpr double busyWait{5.0}; // [s] another try after a refusal for too many passwords being checked

double wallNow()
{
	return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

nlohmann::json describe(Player const &player)
{
	return {{"playerId", player.id},
	        {"login", player.login},
	        {"role", RoleName(player.dispatcher)},
	        {"consist", wire::ConsistJson(player.consist)},
	        {"state", wire::StatesJson(player.state)}};
}

LoginGuard::Addresses readAddresses(nlohmann::json const &kept, char const *const name)
{
	LoginGuard::Addresses addresses;
	auto const logins{kept.find(name)};
	if (logins == kept.end() || false == logins->is_object())
	{
		return addresses;
	}
	for (auto const &[login, list] : logins->items())
	{
		for (auto const &address : list)
		{
			if (address.is_string())
			{
				addresses[login].push_back(address.get<std::string>());
			}
		}
	}
	return addresses;
}

// without those of the accounts which are gone
nlohmann::json addressesJson(LoginGuard::Addresses const &addresses, std::function<bool(std::string const &)> const &isThere)
{
	auto kept = nlohmann::json::object();
	for (auto const &[login, list] : addresses)
	{
		if (isThere(login))
		{
			kept[login] = list;
		}
	}
	return kept;
}

} // namespace

GameServer::GameServer(GameServerParts const &newParts) :
    parts(newParts), rooms(parts.outbox, parts.clock), admins({parts.store, parts.outbox, parts.worker, rooms, tokens, parts.clock, parts.log})
{
	auto const kept = parts.store.ReadSessions();
	if (kept.is_null())
	{
		return;
	}
	tokens = LoginTokens{kept.value("tokens", nlohmann::json::array()), parts.clock(), wallNow()};
	playerLogins.SetKnown(readAddresses(kept, "players"));
	adminLogins.SetKnown(readAddresses(kept, "administrators"));
}

void GameServer::save(std::function<void()> const &change)
{
	try
	{
		change();
		saveFailed = false;
	}
	catch (std::runtime_error const &error)
	{
		if (false == std::exchange(saveFailed, true))
		{
			parts.log(error.what());
		}
	}
}

void GameServer::saveSessions()
{
	saveAt = parts.clock() + sessionsWrittenEvery;
	nlohmann::json sessions{
	    {"tokens", tokens.ToJson(parts.clock(), wallNow())},
	    {"players", addressesJson(playerLogins.Known(), [this](std::string const &login) { return parts.store.FindLogin(login) != nullptr; })},
	    {"administrators", addressesJson(adminLogins.Known(), [this](std::string const &login) { return parts.store.FindAdminLogin(login) != nullptr; })}};
	save([this, &sessions]() { parts.store.SaveSessions(sessions); });
}

void GameServer::send(ConnectionId const id, nlohmann::json const &message)
{
	parts.outbox.Send(id, Shared(message), false);
}

void GameServer::close(ConnectionId const id, std::uint16_t const code, std::string_view const reason)
{
	if (auto const connection{connections.find(id)}; connection != connections.end())
	{
		connection->second.closing = true;
	}
	parts.outbox.Close(id, code, reason);
}

void GameServer::refuse(ConnectionId const id, std::string_view const code, double const wait)
{
	send(id, {{"type", "auth_error"}, {"code", code}, {"retryAfter", static_cast<int>(std::ceil(wait))}});
	close(id, closeRefused, code);
}

// once in a second for each type, not for every message
void GameServer::refuseMessage(ConnectionId const id, ClientMessage const &message, std::string_view const reason)
{
	if (budgetOf(connections.at(id)).FirstRefusal(message.type, parts.clock()))
	{
		send(id, {{"type", "rejected"}, {"what", message.type}, {"reason", reason}, {"name", message.name}});
	}
}

std::size_t GameServer::waitingLoginsOf(std::string_view const addressKey) const
{
	return static_cast<std::size_t>(std::ranges::count_if(connections, [addressKey](auto const &entry) {
		auto const &connection{entry.second};
		return connection.player.empty() && false == connection.admin.has_value() && (addressKey.empty() || connection.addressKey == addressKey);
	}));
}

void GameServer::Connected(ConnectionId const id, std::string const &address)
{
	auto const key{AddressKey(address)};
	bool const tooMany{waitingLoginsOf({}) >= waitingLogins || waitingLoginsOf(key) >= waitingLoginsPerAddress};
	auto &connection{connections[id]};
	connection.address = address;
	connection.addressKey = key;
	connection.since = parts.clock();
	if (tooMany)
	{
		close(id, closeLimit, "Too many pending connections");
	}
}

MessageBudget &GameServer::budgetOf(Connection &connection)
{
	return connection.account.empty() ? connection.budget : activities[connection.account].budget;
}

bool GameServer::count(ConnectionId const id, Connection &connection, std::size_t const bytes)
{
	if (budgetOf(connection).Count(bytes, parts.clock()))
	{
		return true;
	}
	close(id, closeLimit, "Rate limit exceeded");
	return false;
}

void GameServer::ReceivedControl(ConnectionId const id, std::size_t const bytes)
{
	if (auto const found{connections.find(id)}; found != connections.end() && false == found->second.closing)
	{
		count(id, found->second, bytes);
	}
}

void GameServer::Received(ConnectionId const id, std::string_view const text)
{
	auto const found{connections.find(id)};
	if (found == connections.end() || found->second.closing)
	{
		return;
	}
	auto &connection{found->second};
	if (false == count(id, connection, text.size()))
	{
		return;
	}
	double const now{parts.clock()};
	bool const loggedIn{false == connection.player.empty() || connection.admin.has_value()};
	auto const message{loggedIn || text.size() <= loginMessageBytes ? ParseClientMessage(text) : std::nullopt};
	if (false == loggedIn)
	{
		logIn(id, message.value_or(ClientMessage{}));
		return;
	}
	if (false == message.has_value())
	{
		return;
	}
	auto *const player{rooms.Find(connection.player)};
	if (player != nullptr && std::exchange(player->loading, false)) // the ping counts too: a player without a train sends nothing else
	{
		tokens.Confirm(player->accountId);
	}
	if (message->type == "ping")
	{
		send(id, {{"type", "pong"}, {"t", message->time}});
		return;
	}
	bool const inBudget{budgetOf(connection).Take(message->type, now)};
	if (connection.admin.has_value())
	{
		if (message->type == "admin" && inBudget)
		{
			admins.Handle(id, *connection.admin, message->request);
		}
		return;
	}
	if (player == nullptr)
	{
		return; // kicked, the connection is about to end
	}
	if (inBudget)
	{
		handle(id, *player, *message);
	}
	else
	{
		takeOverBudget(id, *player, *message);
	}
}

void GameServer::Closed(ConnectionId const id)
{
	auto const connection{connections.extract(id)};
	if (connection.empty())
	{
		return;
	}
	if (auto const *const player{rooms.Find(connection.mapped().player)}; player != nullptr)
	{
		// the train stands where it is until its player is back
		guardOf(*player).SetConsist({}, parts.clock());
		tokens.Extend(player->accountId, parts.clock());
		parts.log(std::format("- {} left \"{}\"", player->login, player->room));
		rooms.Leave(connection.mapped().player);
	}
}

void GameServer::Stopping()
{
	for (auto const &[id, connection] : connections)
	{
		send(id, {{"type", "server_stopping"}});
		tokens.Extend(connection.account, parts.clock());
	}
	saveSessions();
}

void GameServer::Tick()
{
	double const now{parts.clock()};
	std::vector<ConnectionId> late;
	std::vector<ConnectionId> due;
	for (auto const &[id, connection] : connections)
	{
		bool const waits{connection.player.empty() && false == connection.admin.has_value() && false == connection.checking && false == connection.closing};
		if (waits && now - connection.since > loginSeconds)
		{
			late.push_back(id);
		}
		if (connection.consist.has_value() && now >= connection.consistAt)
		{
			due.push_back(id);
		}
	}
	for (auto const id : late)
	{
		// without an auth_error: on a slow line this is nobody's mistake, and the game tries again by itself
		close(id, closeLimit, "No login came");
	}
	for (auto const id : due)
	{
		auto &connection{connections.at(id)};
		auto const message{std::exchange(connection.consist, std::nullopt)};
		auto *const player{rooms.Find(connection.player)};
		if (player == nullptr)
		{
			continue;
		}
		if (budgetOf(connection).Take(message->type, now))
		{
			takeConsist(id, *player, *message);
		}
		else
		{
			takeOverBudget(id, *player, *message);
		}
	}
	if (now >= forgetAt)
	{
		forgetAt = now + forgetEvery;
		forgetOld();
	}
	bool const tokensChanged{tokens.TakeChanged()};
	bool const playersChanged{playerLogins.TakeChanged()};
	bool const adminsChanged{adminLogins.TakeChanged()};
	if (tokensChanged || playersChanged || adminsChanged || (now >= saveAt && rooms.PlayerCount() > 0))
	{
		saveSessions();
	}
}

void GameServer::forgetOld()
{
	double const now{parts.clock()};
	// the time of a token runs from the end of the connection
	for (auto const &[id, connection] : connections)
	{
		if (rooms.Find(connection.player) != nullptr)
		{
			tokens.Extend(connection.account, now);
		}
	}
	tokens.ForgetOld(now);
	rooms.Forget();
	playerLogins.Forget(now);
	adminLogins.Forget(now);
	std::erase_if(blocked, [now](auto const &entry) { return now >= entry.second; });
	std::erase_if(activities, [now, this](auto const &entry) { return now - entry.second.usedAt > activityKept && rooms.OfAccount(entry.first).empty(); });
}

// ---- the logins

void GameServer::logIn(ConnectionId const id, ClientMessage const &message)
{
	if (connections.at(id).checking)
	{
		refuse(id, "auth_in_progress");
		return;
	}
	bool const isPlayer{message.type == "auth"};
	if (false == isPlayer && message.type != "admin_auth" && message.type != "admin_setup")
	{
		refuse(id, "auth_required");
		return;
	}
	if (message.protocol != protocolVersion)
	{
		refuse(id, "protocol_mismatch");
		return;
	}
	if (isPlayer)
	{
		if (auto const room{RoomName(message.scenery)}; room.empty())
		{
			refuse(id, "no_scenery");
		}
		else
		{
			logInPlayer(id, message, room);
		}
	}
	else if (message.type == "admin_auth")
	{
		logInAdmin(id, message);
	}
	else
	{
		setUpAdmin(id, message);
	}
}

void GameServer::logInPlayer(ConnectionId const id, ClientMessage const &message, std::string const &room)
{
	auto const &address{connections.at(id).addressKey};
	double const now{parts.clock()};
	auto const *const account{parts.store.FindLogin(message.login)};
	// before the guesses of others are looked at: nobody guesses 32 bytes, and one who has them doesn't wait for those who guess
	if (false == message.token.empty())
	{
		if (account != nullptr && false == rooms.OfAccount(account->id).empty())
		{
			// the player's line dropped and the server hasn't noticed yet: the time of the token hasn't begun to run
			tokens.Extend(account->id, now);
		}
		if (account == nullptr || false == tokens.Use(account->id, message.token, now))
		{
			refuse(id, "token_expired");
			return;
		}
		playerLogins.Succeeded(message.login, address, now);
		join(id, account->id, message, room);
		return;
	}
	if (auto const wait{playerLogins.Begin(message.login, address, now)}; wait.has_value())
	{
		refuse(id, wait->code, wait->seconds);
		return;
	}
	auto const hash{account != nullptr ? account->passwordHash : std::string{}};
	checkPassword(id, message, hash, [this, id, message, room, hash, accountId = account != nullptr ? account->id : std::string{}](std::string const &newHash) {
		playerLogins.Succeeded(message.login, connections.at(id).addressKey, parts.clock());
		// unless it was given another password meanwhile
		if (auto const *const current{parts.store.FindAccount(accountId)}; false == newHash.empty() && current != nullptr && current->passwordHash == hash)
		{
			auto changed{*current};
			changed.passwordHash = newHash;
			save([this, &changed]() { parts.store.Save(changed); });
		}
		// the one of before, with which nobody logged in now
		tokens.Forget(accountId);
		join(id, accountId, message, room);
	});
}

void GameServer::logInAdmin(ConnectionId const id, ClientMessage const &message)
{
	if (auto const wait{adminLogins.Begin(message.login, connections.at(id).addressKey, parts.clock())}; wait.has_value())
	{
		refuse(id, wait->code, wait->seconds);
		return;
	}
	auto const *const admin{parts.store.FindAdminLogin(message.login)};
	auto const hash{admin != nullptr ? admin->passwordHash : std::string{}};
	checkPassword(id, message, hash, [this, id, hash, login = message.login, adminId = admin != nullptr ? admin->id : std::string{}](std::string const &newHash) {
		adminLogins.Succeeded(login, connections.at(id).addressKey, parts.clock());
		if (auto const *const current{parts.store.FindAdmin(adminId)}; false == newHash.empty() && current != nullptr && current->passwordHash == hash)
		{
			auto changed{*current};
			changed.passwordHash = newHash;
			save([this, &changed]() { parts.store.Save(changed); });
		}
		// it may have been deleted meanwhile
		if (auto const *const found{parts.store.FindAdmin(adminId)}; found != nullptr)
		{
			welcomeAdmin(id, *found);
		}
		else
		{
			refuse(id, "bad_credentials");
		}
	});
}

void GameServer::setUpAdmin(ConnectionId const id, ClientMessage const &message)
{
	// first: nobody guesses its 10 bytes, and whoever has it doesn't wait for those who guess
	if (false == admins.IsSetupCode(message.setupCode))
	{
		auto const wait{adminLogins.Begin("setup", connections.at(id).addressKey, parts.clock())};
		refuse(id, wait.has_value() ? wait->code : "bad_setup_code", wait.has_value() ? wait->seconds : 0.0);
		return;
	}
	connections.at(id).checking = true;
	admins.CreateFirst(message.login, message.password, [this, id](Mistake const mistake) {
		auto const connection{connections.find(id)};
		if (connection == connections.end())
		{
			return;
		}
		connection->second.checking = false;
		if (false == mistake.empty())
		{
			refuse(id, mistake);
			return;
		}
		welcomeAdmin(id, parts.store.Admins().front());
	});
}

void GameServer::welcomeAdmin(ConnectionId const id, Admin const &admin)
{
	auto &connection{connections.at(id)};
	connection.admin = AdminSession{admin.id, admin.login, connection.addressKey, admin.passwordHash, parts.clock()};
	parts.log(std::format("the administrator {} logged in from {}", admin.login, connection.address));
	send(id, {{"type", "admin_ok"}, {"id", admin.id}, {"login", admin.login}, {"protocol", protocolVersion}});
}

void GameServer::checkPassword(ConnectionId const id, ClientMessage const &message, std::string const &hash, std::function<void(std::string const &)> action)
{
	connections.at(id).checking = true;
	bool const isPlayer{message.type == "auth"};
	auto const right{std::make_shared<bool>(false)};
	auto const newHash{std::make_shared<std::string>()};
	auto work{[right, newHash, hash, password = message.password]() {
		if (hash.empty())
		{
			VerifyNothing(password);
			return;
		}
		*right = VerifyPassword(password, hash);
		if (*right && IsWeakHash(hash))
		{
			*newHash = HashPassword(password);
		}
	}};
	auto then{[this, id, isPlayer, right, newHash, login = message.login, address = connections.at(id).addressKey, action = std::move(action)](bool const done) {
		auto &logins{isPlayer ? playerLogins : adminLogins};
		auto const connection{connections.find(id)};
		if (false == done || connection == connections.end() || connection->second.closing)
		{
			// no wrong password when the line dropped with the right one being checked
			if (false == done || *right)
			{
				logins.Cancelled(login, address);
			}
			if (false == done && connection != connections.end())
			{
				refuse(id, "server_busy", busyWait);
			}
			return;
		}
		connection->second.checking = false;
		if (*right)
		{
			action(*newHash);
			return;
		}
		parts.log(std::format("a wrong password from {}", connection->second.address));
		refuse(id, "bad_credentials");
	}};
	if (false == parts.worker.Run(std::move(work), then))
	{
		then(false);
	}
}

void GameServer::join(ConnectionId const id, std::string const &accountId, ClientMessage const &message, std::string const &room)
{
	double const now{parts.clock()};
	auto const *const account{parts.store.FindAccount(accountId)};
	if (account == nullptr)
	{
		refuse(id, "bad_credentials");
		return;
	}
	auto &activity{activities[accountId]};
	activity.usedAt = now;
	if (false == activity.logins.Take(now))
	{
		refuse(id, "too_many_attempts", activity.logins.Wait(now));
		return;
	}
	if (auto const until{blocked.find(accountId)}; until != blocked.end() && now < until->second)
	{
		refuse(id, "account_blocked", until->second - now);
		return;
	}
	if (auto const code{rooms.RefusalToJoin(room, accountId)}; false == code.empty())
	{
		refuse(id, code);
		return;
	}
	for (auto const *const player : rooms.OfAccount(accountId))
	{
		guardOf(*player).SetConsist({}, now);
	}
	rooms.KickAccount(accountId, "other_login");

	Player newPlayer;
	newPlayer.id = NewId();
	newPlayer.accountId = accountId;
	newPlayer.login = account->login;
	newPlayer.address = connections.at(id).address;
	newPlayer.connectedAt = TimeText();
	newPlayer.room = room;
	newPlayer.connection = id;
	newPlayer.muted = account->muted;
	newPlayer.dispatcher = account->dispatcher;
	auto const &player{rooms.Join(std::move(newPlayer))};
	connections.at(id).player = player.id;
	connections.at(id).account = accountId;

	auto const &joined{*rooms.FindRoom(room)};
	auto others = nlohmann::json::array();
	for (auto const *const other : joined.players)
	{
		if (other != &player)
		{
			others.push_back(describe(*other));
		}
	}
	send(id, {{"type", "auth_ok"},
	          {"protocol", protocolVersion},
	          {"playerId", player.id},
	          {"login", player.login},
	          {"muted", player.muted},
	          {"role", RoleName(player.dispatcher)},
	          {"scenery", room},
	          {"epoch", joined.epoch},
	          {"token", tokens.Issue(accountId, now)},
	          {"dispatcherCount", std::ranges::count_if(joined.players, &Player::dispatcher)},
	          {"needTrackMap", joined.trackMap.empty()},
	          {"playerCollisions", parts.playerCollisions},
	          {"players", std::move(others)}});
	// what the dispatchers did and the player hasn't got yet; everything when the numbers are of another room
	for (auto const &change : joined.changes.Since(message.epoch == joined.epoch ? message.lastSeq : 0))
	{
		parts.outbox.Send(id, change, false);
	}
	if (player.stopped)
	{
		send(id, {{"type", "admin_stop"}, {"active", true}});
	}
	rooms.TellDispatchers(room);
	parts.log(std::format("+ {} joined \"{}\" ({})", player.login, room, player.address));
}

// ---- the messages of a player

MovementGuard &GameServer::guardOf(Player const &player)
{
	auto &activity{activities[player.accountId]};
	if (activity.room != player.room)
	{
		activity.room = player.room;
		activity.guard.NewScenery();
	}
	activity.usedAt = parts.clock();
	return activity.guard;
}

void GameServer::handle(ConnectionId const id, Player &player, ClientMessage const &message)
{
	if (message.type == "state")
	{
		if (takeState(id, player, message))
		{
			rooms.BroadcastState(player, message.time);
		}
	}
	else if (message.type == "consist")
	{
		connections.at(id).consist.reset();
		takeConsist(id, player, message);
	}
	else if (message.type == "chat")
	{
		takeChat(id, player, message);
	}
	else if (message.type.starts_with("dispatcher_"))
	{
		takeDispatcher(id, player, message);
	}
	else if (message.type.starts_with("radio_"))
	{
		takeRadio(id, player, message);
	}
	else if (message.type == "track_map_chunk")
	{
		rooms.AddTrackMap(player, message);
	}
}

// a state over its budget isn't passed on, but it still tells where the train is: after a stall of the network many come at once, and
// nobody needs the old ones
void GameServer::takeOverBudget(ConnectionId const id, Player &player, ClientMessage const &message)
{
	if (message.type == "state")
	{
		takeState(id, player, message);
		return;
	}
	if (message.type == "consist")
	{
		auto &connection{connections.at(id)};
		double const now{parts.clock()};
		connection.consistAt = now + budgetOf(connection).WaitForConsist(now);
		connection.consist = message;
		return;
	}
	refuseMessage(id, message, "rate");
}

void GameServer::takeConsist(ConnectionId const id, Player &player, ClientMessage const &message)
{
	double const now{parts.clock()};
	if (double const wait{vehicleLoads.Take(player.accountId, message.consist, now)}; wait > 0.0)
	{
		refuseMessage(id, message, "vehicles");
		auto &connection{connections.at(id)};
		connection.consist = message;
		connection.consistAt = now + wait;
		return;
	}
	auto claimed{rooms.Claim(player, message.consist)};
	auto const tell{[this, id](std::string_view const code, std::vector<std::string> const &vehicles) {
		send(id, {{"type", "consist_rejected"}, {"vehicles", vehicles}, {"code", code}});
	}};
	if (false == claimed.taken.empty())
	{
		tell("vehicles_taken", claimed.taken);
	}
	if (false == message.consistRest.refused.empty())
	{
		tell("bad_vehicle", message.consistRest.refused);
	}
	if (claimed.roomFull)
	{
		tell("too_many_vehicles", {});
	}
	guardOf(player).SetConsist(claimed.accepted, now, message.consistRest.train);
	if (claimed.accepted == player.consist)
	{
		return;
	}
	player.consist = std::move(claimed.accepted);
	// the states of vehicles given back are no longer of this player
	player.state = guardOf(player).Own(std::move(player.state));
	rooms.Broadcast(player.room, {{"type", "player_consist"}, {"playerId", player.id}, {"login", player.login}, {"vehicles", wire::ConsistJson(player.consist)}}, &player);
}

// whether the state is a possible one; it's the player's current one then
bool GameServer::takeState(ConnectionId const id, Player &player, ClientMessage const &message)
{
	auto &guard{guardOf(player)};
	auto states{guard.Own(message.states)};
	if (states.empty())
	{
		return false;
	}
	using enum MovementGuard::Verdict;
	auto const verdict{guard.Check(states, parts.clock())};
	if (verdict == good)
	{
		player.state = std::move(states);
		return true;
	}
	if (verdict == refused)
	{
		refuseMessage(id, message, "movement");
		return false;
	}
	parts.log(std::format("! {} disconnected: impossible movement of the train", player.login));
	blocked[player.accountId] = parts.clock() + blockedSeconds;
	tokens.Forget(player.accountId);
	connections.at(id).closing = true;
	rooms.Kick(std::string{player.id}, "impossible_movement");
	return false;
}

void GameServer::takeChat(ConnectionId const id, Player &player, ClientMessage const &message)
{
	if (player.muted)
	{
		send(id, {{"type", "chat_error"}, {"code", "muted"}});
		return;
	}
	auto &chat{rooms.FindRoom(player.room)->chat};
	chat.emplace_back(TimeText(), player.login, message.text, player.dispatcher);
	if (chat.size() > chatKept)
	{
		chat.pop_front();
	}
	rooms.Broadcast(player.room, {{"type", "chat"},
	                              {"playerId", player.id},
	                              {"login", player.login},
	                              {"role", RoleName(player.dispatcher)},
	                              {"text", message.text},
	                              {"time", chat.back().time}});
}

void GameServer::takeDispatcher(ConnectionId const id, Player &player, ClientMessage const &message)
{
	if (false == player.dispatcher)
	{
		refuseMessage(id, message, "role");
		return;
	}
	bool const light{message.type == "dispatcher_light"};
	nlohmann::json change{{"type", message.type}, {"by", player.login}};
	std::string key;
	if (light)
	{
		change["model"] = message.name;
		change["index"] = message.index;
		change["level"] = message.level;
		key = std::format("light\n{}\n{}", message.name, message.index);
	}
	else
	{
		change["event"] = message.name;
		key = "event\n" + message.name;
	}
	auto const recorded = rooms.FindRoom(player.room)->changes.Record(std::move(change), key, light);
	rooms.Broadcast(player.room, recorded, &player);
	// the sender did it already, and learns the number: the change doesn't come back to it after a lost connection
	send(id, {{"type", "dispatcher_ack"}, {"seq", recorded["seq"]}});
}

// the radio is heard, and a Radio-Stop obeyed, near its position: it can only be where the train of the player is
void GameServer::takeRadio(ConnectionId const id, Player &player, ClientMessage const &message)
{
	if (player.muted)
	{
		refuseMessage(id, message, "muted");
		return;
	}
	if (std::ranges::none_of(player.state, [&message](remote_vehicle_state const &state) { return glm::distance(state.pos, message.position) <= radioRange; }))
	{
		refuseMessage(id, message, "position");
		return;
	}
	auto const &at{message.position};
	nlohmann::json radio{{"type", message.type}, {"playerId", player.id}, {"login", player.login}, {"channel", message.channel}, {"pos", {at.x, at.y, at.z}}};
	if (message.type == "radio_call")
	{
		radio["call"] = message.call;
	}
	else if (message.type == "radio_msg")
	{
		radio["sound"] = message.sound;
	}
	rooms.Broadcast(player.room, radio, &player);
}

} // namespace network::mp_server
