/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "network/mp_admin.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

#include "network/mp_json.h"
#include "network/mp_limits.h"

namespace network
{

namespace
{

using Json = nlohmann::json;

constexpr double statusSeconds{1.0};

// the list in the field, none when it isn't one
template <typename Item> std::vector<Item> readList(Json const &from, char const *const name, Item (*read)(Json const &))
{
	std::vector<Item> items;
	if (auto const list{from.find(name)}; list != from.end() && list->is_array())
	{
		std::ranges::transform(*list, std::back_inserter(items), read);
	}
	return items;
}

std::vector<double> readNumbers(Json const &from, char const *const name)
{
	std::vector<double> numbers;
	auto const list{from.find(name)};
	if (list == from.end() || false == list->is_array())
	{
		return numbers;
	}
	for (auto const &value : *list)
	{
		double const number{value.is_number() ? value.get<double>() : 0.0};
		numbers.push_back(std::abs(number) <= limits::coordinate ? number : 0.0);
	}
	return numbers;
}

AdminPlayer readPlayer(Json const &from)
{
	AdminPlayer player;
	if (false == from.is_object())
	{
		return player;
	}
	wire::ReadPlayerId(from, player.id);
	wire::ReadLogin(from, player.login);
	wire::ReadText(from, "address", player.address);
	wire::ReadText(from, "connectedAt", player.connectedAt);
	wire::ReadText(from, "lead", player.lead);
	wire::ReadBool(from, "dispatcher", player.dispatcher);
	wire::ReadBool(from, "muted", player.muted);
	wire::ReadBool(from, "stopped", player.stopped);
	wire::ReadInt(from, "vehicles", player.vehicles);
	wire::ReadClampedDouble(from, "speed", player.speed, 0.0, limits::speed);
	auto const numbers{readNumbers(from, "cars")};
	for (std::size_t index{1}; index < numbers.size(); index += 2)
	{
		player.cars.emplace_back(numbers[index - 1], numbers[index]);
	}
	return player;
}

AdminChatLine readChatLine(Json const &from)
{
	AdminChatLine line;
	if (from.is_object())
	{
		wire::ReadText(from, "time", line.time);
		wire::ReadLogin(from, line.login);
		wire::ReadText(from, "text", line.text);
		wire::ReadBool(from, "dispatcher", line.dispatcher);
	}
	return line;
}

AdminRoom readRoom(Json const &from)
{
	AdminRoom room;
	if (from.is_object())
	{
		wire::ReadText(from, "scenery", room.scenery);
		wire::ReadBool(from, "map", room.hasMap);
		room.players = readList(from, "players", &readPlayer);
		room.chat = readList(from, "chat", &readChatLine);
	}
	return room;
}

AdminAccount readAccount(Json const &from)
{
	AdminAccount account;
	if (from.is_object())
	{
		wire::ReadPlayerId(from, account.id);
		wire::ReadLogin(from, account.login);
		wire::ReadText(from, "email", account.email);
		wire::ReadText(from, "createdAt", account.createdAt);
		wire::ReadBool(from, "muted", account.muted);
		wire::ReadBool(from, "dispatcher", account.dispatcher);
	}
	return account;
}

std::vector<AdminAccount> readAccounts(Json const &list)
{
	std::vector<AdminAccount> accounts;
	if (list.is_array())
	{
		std::ranges::transform(list, std::back_inserter(accounts), &readAccount);
	}
	return accounts;
}

AdminStatus readStatus(Json const &from)
{
	AdminStatus status;
	wire::ReadWhole(from, "uptime", status.uptime);
	wire::ReadInt(from, "players", status.players);
	wire::ReadInt(from, "accounts", status.accounts);
	status.rooms = readList(from, "rooms", &readRoom);
	return status;
}

AdminMap readMap(Json const &from)
{
	AdminMap map;
	wire::ReadText(from, "scenery", map.scenery);
	auto const numbers{readNumbers(from, "segments")};
	for (std::size_t index{3}; index < numbers.size(); index += 4)
	{
		map.segments.emplace_back(numbers[index - 3], numbers[index - 2], numbers[index - 1], numbers[index]);
	}
	return map;
}

} // namespace

void AdminClient::LogIn(Server const &server, std::string const &login, std::string password)
{
	open(server, {{"type", "admin_auth"}, {"protocol", protocolVersion}, {"login", login}, {"password", std::move(password)}});
}

void AdminClient::SetUp(Server const &server, std::string const &setupCode, std::string const &login, std::string password)
{
	open(server, {{"type", "admin_setup"}, {"protocol", protocolVersion}, {"code", setupCode}, {"login", login}, {"password", std::move(password)}});
}

void AdminClient::LogOut()
{
	close({}, {});
}

void AdminClient::open(Server const &server, Json const &login)
{
	close({}, {});
	state = State::connecting;
	greeting = wire::Dump(login);
	socket.Connect(server.host, server.port, server.useTls);
}

void AdminClient::close(std::string newCode, std::string newFault)
{
	socket.Disconnect();
	state = State::offline;
	code = std::move(newCode);
	fault = std::move(newFault);
	greeting.clear();
	ownId.clear();
	silence = 0.0;
	untilStatus = 0.0;
	wantedMap.clear();
	status = {};
	map = {};
	accounts.clear();
	admins.clear();
	outcome.reset();
}

void AdminClient::Update(double const seconds)
{
	if (state == State::offline)
	{
		return;
	}
	// a window which stood still for a while didn't ask the server for anything either
	silence += std::min(seconds, 1.0);
	for (auto const &event : socket.PollEvents(limits::bytesPerFrame))
	{
		silence = 0.0;
		onEvent(event);
	}
	if (silence > (state == State::online ? limits::silenceSeconds : limits::loginAnswerSeconds))
	{
		close({}, "No answer from the server");
		return;
	}
	untilStatus -= seconds;
	if (state == State::online && untilStatus <= 0.0)
	{
		untilStatus = statusSeconds;
		ask("status", Json::object());
	}
}

void AdminClient::onEvent(SocketEvent const &event)
{
	switch (event.kind)
	{
		using enum SocketEvent::Kind;
	case connected:
		socket.SendText(std::exchange(greeting, {}));
		break;
	case message:
		onMessage(event.text);
		break;
	case disconnected:
		// the code said before why
		close(std::string{code}, code.empty() ? CleanText(event.text, limits::textBytes) : std::string{});
		break;
	}
}

void AdminClient::onMessage(std::string_view const text)
{
	auto const message{wire::Parse(text)};
	std::string type;
	if (false == message.has_value() || false == message->is_object() || false == wire::ReadString(*message, "type", type, 64))
	{
		return;
	}
	if (type == "admin_ok")
	{
		state = State::online;
		code.clear();
		wire::ReadPlayerId(*message, ownId);
		ask("accounts", Json::object());
		ask("admins", Json::object());
	}
	else if (type == "auth_error" || type == "server_stopping")
	{
		code = type;
		wire::ReadString(*message, "code", code, 64);
	}
	else if (type == "admin_result")
	{
		onResult(*message);
	}
}

void AdminClient::onResult(Json const &message)
{
	std::string what;
	std::string result;
	if (false == wire::ReadString(message, "do", what, 64) || false == wire::ReadString(message, "code", result, 64))
	{
		return;
	}
	if (what == "map" && false == result.empty())
	{
		wantedMap.clear(); // the room is gone
		return;
	}
	if (what == "status" || what == "map" || what == "accounts" || what == "admins")
	{
		if (auto const data{message.find("data")}; data != message.end() && result.empty())
		{
			onAnswer(what, *data);
		}
		return;
	}
	outcome = AdminOutcome{what, result};
	untilStatus = 0.0;
	ask(what.starts_with("admin_") ? "admins" : "accounts", Json::object());
}

void AdminClient::onAnswer(std::string const &what, Json const &data)
{
	if (what == "accounts")
	{
		accounts = readAccounts(data);
	}
	else if (what == "admins")
	{
		admins = readAccounts(data);
	}
	else if (data.is_object() && what == "status")
	{
		status = readStatus(data);
	}
	else if (data.is_object())
	{
		map = readMap(data);
	}
}

void AdminClient::ask(std::string_view const what, Json const &fields)
{
	Json request = fields;
	request["type"] = "admin";
	request["request"] = ++requests;
	request["do"] = what;
	socket.SendText(wire::Dump(request));
}

void AdminClient::WantMap(std::string const &scenery)
{
	if (state == State::online && scenery != wantedMap)
	{
		wantedMap = scenery;
		map = {};
		ask("map", {{"scenery", scenery}});
	}
}

void AdminClient::Do(std::string_view const what, Json const &fields)
{
	if (state == State::online)
	{
		ask(what, fields);
	}
}

std::optional<AdminOutcome> AdminClient::TakeOutcome()
{
	return std::exchange(outcome, std::nullopt);
}

} // namespace network
