/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "network/server/rooms.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <iterator>

#include "network/mp_json.h"
#include "network/server/accountstore.h"
#include "network/server/serverlimits.h"

namespace network::mp_server
{

namespace
{

// whether a player gets this state of the sender
bool getsState(Player const &receiver, Player const &sender)
{
	if (receiver.loading)
	{
		return sender.statesSent % loadingEvery == 0;
	}
	// one without a train (a dispatcher, a passenger) may be looking anywhere
	if (receiver.state.empty() || sender.state.empty())
	{
		return true;
	}
	auto const apart{receiver.state.front().pos - sender.state.front().pos};
	return glm::length(glm::dvec2{apart.x, apart.z}) <= farDistance || sender.statesSent % farEvery == 0;
}

} // namespace

SharedText Shared(nlohmann::json const &message)
{
	return std::make_shared<std::string const>(wire::Dump(message));
}

std::string_view RoleName(bool const dispatcher)
{
	return dispatcher ? "dispatcher" : "driver";
}

nlohmann::json DispatcherChanges::Record(nlohmann::json change, std::string const &key, bool const light)
{
	++last;
	change["seq"] = last;
	if (auto const before{numbers.find(key)}; before != numbers.end())
	{
		changes.erase(before->second);
	}
	else if (light && lights >= lightsKept)
	{
		return change; // passed on, not kept
	}
	else if (light)
	{
		++lights;
	}
	else if (numbers.size() - lights >= eventsKept)
	{
		auto const oldest{std::ranges::find_if(changes, [](auto const &entry) { return entry.second.first.starts_with("event"); })};
		numbers.erase(oldest->second.first);
		changes.erase(oldest);
	}
	numbers.insert_or_assign(key, last);
	changes.try_emplace(last, key, Shared(change));
	return change;
}

std::vector<SharedText> DispatcherChanges::Since(std::int64_t const seq) const
{
	std::vector<SharedText> messages;
	std::ranges::transform(changes.upper_bound(seq), changes.end(), std::back_inserter(messages), [](auto const &entry) { return entry.second.second; });
	return messages;
}

std::string_view Rooms::RefusalToJoin(std::string const &room, std::string const &accountId) const
{
	auto const isOther{[&accountId](Player const &player) { return player.accountId != accountId; }};
	auto const allOthers{std::ranges::count_if(players, [&isOther](auto const &entry) { return isOther(*entry.second); })};
	if (static_cast<std::size_t>(allOthers) >= playerCount)
	{
		return "server_full";
	}
	auto const found{rooms.find(room)};
	if (found == rooms.end())
	{
		auto const used{std::ranges::count_if(rooms, [](auto const &entry) { return false == entry.second.players.empty(); })};
		return static_cast<std::size_t>(used) >= roomCount ? "too_many_rooms" : "";
	}
	auto const others{std::ranges::count_if(found->second.players, [&isOther](Player const *const player) { return isOther(*player); })};
	return static_cast<std::size_t>(others) >= playersPerRoom ? "room_full" : "";
}

Player &Rooms::Join(Player player)
{
	if (false == rooms.contains(player.room) && rooms.size() >= roomCount)
	{
		// the one empty for the longest ends early; there is one, or RefusalToJoin() would have told
		auto const since{[](auto const &entry) { return entry.second.emptySince.value_or(HUGE_VAL); }};
		rooms.erase(std::ranges::min_element(rooms, {}, since));
	}
	auto &room{rooms[player.room]};
	if (room.epoch.empty())
	{
		room.epoch = NewId();
	}
	room.emptySince.reset();
	player.stopped = stopped.contains(player.accountId);
	auto &joined{players[player.id]};
	joined = std::make_unique<Player>(std::move(player));
	room.players.push_back(joined.get());
	Broadcast(joined->room, {{"type", "player_joined"}, {"playerId", joined->id}, {"login", joined->login}, {"role", RoleName(joined->dispatcher)}}, joined.get());
	return *joined;
}

void Rooms::Leave(std::string const &playerId)
{
	auto const left{players.extract(playerId)};
	if (left.empty())
	{
		return;
	}
	auto const &player{*left.mapped()};
	auto &room{rooms.at(player.room)};
	release(room, playerId);
	std::erase(room.players, &player);
	if (room.players.empty())
	{
		room.emptySince = clock();
	}
	Broadcast(player.room, {{"type", "player_left"}, {"playerId", player.id}, {"login", player.login}});
	if (player.dispatcher)
	{
		TellDispatchers(player.room);
	}
}

void Rooms::Kick(std::string const &playerId, std::string_view const code, std::string_view const reason)
{
	auto const *const player{Find(playerId)};
	if (player == nullptr)
	{
		return;
	}
	Send(*player, {{"type", "kicked"}, {"code", code}, {"reason", reason}});
	outbox.Close(player->connection, 4003, code);
	Leave(playerId);
}

void Rooms::KickAccount(std::string const &accountId, std::string_view const code)
{
	for (auto const *const player : OfAccount(accountId))
	{
		Kick(std::string{player->id}, code);
	}
}

void Rooms::Stop(Player &player, bool const active)
{
	player.stopped = active;
	if (active)
	{
		stopped.insert(player.accountId);
	}
	else
	{
		stopped.erase(player.accountId);
	}
	Send(player, {{"type", "admin_stop"}, {"active", active}});
}

void Rooms::Forget()
{
	double const now{clock()};
	std::erase_if(rooms, [now](auto const &entry) { return entry.second.emptySince.has_value() && now - *entry.second.emptySince > roomKeptSeconds; });
}

Player *Rooms::Find(std::string const &playerId)
{
	auto const found{players.find(playerId)};
	return found != players.end() ? found->second.get() : nullptr;
}

std::vector<Player *> Rooms::OfAccount(std::string const &accountId)
{
	std::vector<Player *> found;
	for (auto const &[id, player] : players)
	{
		if (player->accountId == accountId)
		{
			found.push_back(player.get());
		}
	}
	return found;
}

Room *Rooms::FindRoom(std::string const &name)
{
	auto const found{rooms.find(name)};
	return found != rooms.end() ? &found->second : nullptr;
}

void Rooms::release(Room &room, std::string const &playerId)
{
	std::erase_if(room.claims, [&playerId](auto const &claim) { return claim.second == playerId; });
}

Rooms::Claimed Rooms::Claim(Player const &player, std::span<RemoteVehicleDescription const> const consist)
{
	auto &room{rooms.at(player.room)};
	release(room, player.id);
	Claimed claimed;
	for (auto const &vehicle : consist)
	{
		if (room.claims.contains(vehicle.name))
		{
			claimed.taken.push_back(vehicle.name);
		}
		else if (room.claims.size() >= vehiclesPerRoom)
		{
			claimed.roomFull = true;
		}
		else
		{
			room.claims.try_emplace(vehicle.name, player.id);
			claimed.accepted.push_back(vehicle);
		}
	}
	return claimed;
}

// one player of a room sends the map at a time, so that the parts of many unfinished ones don't fill the memory
void Rooms::AddTrackMap(Player const &player, ClientMessage message)
{
	auto &room{rooms.at(player.room)};
	double const now{clock()};
	if (false == room.trackMap.empty() || (false == room.mapSender.empty() && room.mapSender != player.id && now - room.mapSince < trackMapSeconds))
	{
		return;
	}
	if (room.mapSender != player.id || room.mapChunks.size() != static_cast<std::size_t>(message.chunks))
	{
		room.mapSender = player.id;
		room.mapSince = now;
		room.mapChunks.assign(static_cast<std::size_t>(message.chunks), std::nullopt);
	}
	room.mapChunks[static_cast<std::size_t>(message.chunk)] = std::move(message.segments);
	if (false == std::ranges::all_of(room.mapChunks, [](auto const &chunk) { return chunk.has_value(); }))
	{
		return;
	}
	for (auto const &chunk : room.mapChunks)
	{
		auto const taken{std::min(chunk->size(), trackSegments - room.trackMap.size())};
		room.trackMap.insert(room.trackMap.end(), chunk->begin(), chunk->begin() + static_cast<std::ptrdiff_t>(taken));
	}
	room.mapSender.clear();
	room.mapChunks.clear();
}

void Rooms::Send(Player const &player, nlohmann::json const &message)
{
	outbox.Send(player.connection, Shared(message), false);
}

void Rooms::Broadcast(std::string const &room, nlohmann::json const &message, Player const *const except)
{
	auto const text{Shared(message)};
	for (auto const *const player : rooms.at(room).players)
	{
		if (player != except)
		{
			outbox.Send(player->connection, text, false);
		}
	}
}

void Rooms::BroadcastState(Player &sender, double const time)
{
	SharedText text; // made for the first who gets it
	for (auto const *const player : rooms.at(sender.room).players)
	{
		if (player == &sender || false == getsState(*player, sender))
		{
			continue;
		}
		if (text == nullptr)
		{
			text = Shared({{"type", "player_state"}, {"playerId", sender.id}, {"t", time}, {"vehicles", wire::StatesJson(sender.state)}});
		}
		outbox.Send(player->connection, text, true);
	}
	++sender.statesSent;
}

void Rooms::TellDispatchers(std::string const &room)
{
	auto const count{std::ranges::count_if(rooms.at(room).players, &Player::dispatcher)};
	Broadcast(room, {{"type", "dispatcher_presence"}, {"count", count}});
}

} // namespace network::mp_server
