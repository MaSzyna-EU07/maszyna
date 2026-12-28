/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "network/server/adminservice.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <format>
#include <memory>
#include <stdexcept>
#include <utility>

#include "application/phonecrypto.h"
#include "network/mp_json.h"
#include "network/server/scrypt.h"

namespace network::mp_server
{

namespace
{

using Json = nlohmann::json;

std::string field(Json const &request, char const *const name)
{
	std::string value;
	wire::ReadString(request, name, value, 1024);
	return value;
}

Json describe(Account const &account)
{
	return {{"id", account.id},       {"login", account.login},           {"email", account.email},
	        {"muted", account.muted}, {"dispatcher", account.dispatcher}, {"createdAt", account.createdAt}};
}

// the fields which aren't there stay as they are
void readAccount(Json const &request, Account &account)
{
	wire::ReadString(request, "login", account.login, 1024);
	wire::ReadString(request, "email", account.email, 1024);
	wire::ReadBool(request, "muted", account.muted);
	wire::ReadBool(request, "dispatcher", account.dispatcher);
}

Json positionOf(Player const &player)
{
	auto cars = Json::array();
	for (auto const &state : player.state)
	{
		cars.push_back(std::round(state.pos.x));
		cars.push_back(std::round(state.pos.z));
	}
	return cars;
}

Json describe(Player const &player)
{
	return {{"id", player.id},
	        {"login", player.login},
	        {"dispatcher", player.dispatcher},
	        {"muted", player.muted},
	        {"stopped", player.stopped},
	        {"address", player.address},
	        {"connectedAt", player.connectedAt},
	        {"vehicles", player.consist.size()},
	        {"lead", player.consist.empty() ? std::string{} : player.consist.front().type_name},
	        {"speed", player.state.empty() ? 0.0 : std::round(std::abs(player.state.front().vel))},
	        {"cars", positionOf(player)}};
}

} // namespace

AdminService::AdminService(AdminServiceParts newParts) : parts(std::move(newParts)), startedAt(parts.clock())
{
	if (parts.store.Admins().empty())
	{
		setupCode = phone_crypto::Hex(phone_crypto::Random(10));
	}
}

bool AdminService::IsSetupCode(std::string_view const code) const
{
	return false == setupCode.empty() && parts.store.Admins().empty() && SameSecret(code, setupCode);
}

template <typename Change> Mistake AdminService::store(Change change)
{
	try
	{
		change();
		return {};
	}
	catch (std::runtime_error const &error)
	{
		parts.log(error.what());
		return "storage";
	}
}

void AdminService::hash(std::string const &password, std::function<void(std::string const &, Mistake)> then)
{
	auto const made{std::make_shared<std::string>()};
	bool const taken{parts.worker.Run([made, password]() { *made = HashPassword(password); }, [made, then](bool const done) { then(*made, done ? Mistake{} : "server_busy"); })};
	if (false == taken)
	{
		then({}, "server_busy");
	}
}

void AdminService::CreateFirst(std::string const &login, std::string const &password, std::function<void(Mistake)> then)
{
	auto mistake{parts.store.CheckAdmin(login)};
	if (mistake.empty())
	{
		mistake = CheckPassword(password, login, adminPasswordLength);
	}
	if (false == mistake.empty())
	{
		then(mistake);
		return;
	}
	hash(password, [this, login, then = std::move(then)](std::string const &made, Mistake const failed) {
		if (false == failed.empty() || false == parts.store.Admins().empty())
		{
			then(failed.empty() ? "bad_setup_code" : failed);
			return;
		}
		auto const stored{store([this, &login, &made]() { parts.store.Save(Admin{NewId(), login, made, TimeText()}); })};
		if (stored.empty())
		{
			setupCode.clear();
			parts.log(std::format("the first administrator is {}", login));
		}
		then(stored);
	});
}

AdminService::Handler AdminService::handlerOf(std::string_view const what)
{
	static constexpr std::array<std::pair<std::string_view, Handler>, 12> handlers{{
	    {"status", &AdminService::status},
	    {"map", &AdminService::map},
	    {"stop", &AdminService::stop},
	    {"kick", &AdminService::kick},
	    {"accounts", &AdminService::listAccounts},
	    {"account_create", &AdminService::createAccount},
	    {"account_update", &AdminService::updateAccount},
	    {"account_delete", &AdminService::deleteAccount},
	    {"admins", &AdminService::listAdmins},
	    {"admin_create", &AdminService::createAdmin},
	    {"admin_delete", &AdminService::deleteAdmin},
	    {"password", &AdminService::changePassword},
	}};
	auto const found{std::ranges::find(handlers, what, &std::pair<std::string_view, Handler>::first)};
	return found != handlers.end() ? found->second : nullptr;
}

void AdminService::Handle(ConnectionId const connection, AdminSession const &session, Json const &request)
{
	Request const current{connection, session, request};
	// an administrator deleted, with another password, or one who left the panel open for the night
	auto const *const admin{parts.store.FindAdmin(session.id)};
	if (admin == nullptr || admin->passwordHash != session.passwordHash || parts.clock() - session.since > adminSessionSeconds)
	{
		parts.outbox.Send(connection, Shared({{"type", "auth_error"}, {"code", "session_expired"}}), false);
		parts.outbox.Close(connection, 4001, "session_expired");
		return;
	}
	auto const what{field(request, "do")};
	auto const handler{handlerOf(what)};
	if (handler == nullptr)
	{
		answer(current, "unknown_request");
		return;
	}
	if (what != "status" && what != "map" && what != "accounts" && what != "admins")
	{
		parts.log(std::format("the administrator {}: {} {}", session.login, what, clean_text(field(request, "id"), 64)));
	}
	(this->*handler)(current);
}

void AdminService::answer(Request const &request, Mistake const mistake, Json data)
{
	int number{0};
	wire::ReadInt(request.fields, "request", number);
	parts.outbox.Send(request.connection, Shared({{"type", "admin_result"}, {"request", number}, {"do", field(request.fields, "do")}, {"code", mistake}, {"data", std::move(data)}}), false);
}

void AdminService::status(Request const &request)
{
	auto list = Json::array();
	for (auto const &[name, room] : parts.rooms.All())
	{
		if (room.players.empty())
		{
			continue;
		}
		auto players = Json::array();
		std::ranges::transform(room.players, std::back_inserter(players), [](Player const *const player) { return describe(*player); });
		auto chat = Json::array();
		for (auto const &line : room.chat)
		{
			chat.push_back({{"time", line.time}, {"login", line.login}, {"text", line.text}, {"dispatcher", line.dispatcher}});
		}
		list.push_back({{"scenery", name}, {"map", false == room.trackMap.empty()}, {"players", std::move(players)}, {"chat", std::move(chat)}});
	}
	answer(request, {},
	       {{"uptime", static_cast<std::int64_t>(parts.clock() - startedAt)}, {"players", parts.rooms.PlayerCount()}, {"accounts", parts.store.Accounts().size()}, {"rooms", std::move(list)}});
}

// the tracks of a room as numbers in a row, four for each piece, to a decimetre
void AdminService::map(Request const &request)
{
	auto const name{field(request.fields, "scenery")};
	auto const *const room{parts.rooms.FindRoom(name)};
	auto numbers = Json::array();
	if (room != nullptr)
	{
		for (auto const &segment : room->trackMap)
		{
			std::ranges::transform(segment, std::back_inserter(numbers), [](float const value) { return std::round(static_cast<double>(value) * 10.0) / 10.0; });
		}
	}
	answer(request, room != nullptr ? Mistake{} : "not_found", {{"scenery", name}, {"segments", std::move(numbers)}});
}

void AdminService::stop(Request const &request)
{
	auto *const player{parts.rooms.Find(field(request.fields, "id"))};
	if (player == nullptr)
	{
		answer(request, "not_found");
		return;
	}
	bool active{true};
	wire::ReadBool(request.fields, "active", active);
	player->stopped = active;
	parts.rooms.Send(*player, {{"type", "admin_stop"}, {"active", active}});
	answer(request, {});
}

void AdminService::kick(Request const &request)
{
	auto const *const player{parts.rooms.Find(field(request.fields, "id"))};
	if (player == nullptr)
	{
		answer(request, "not_found");
		return;
	}
	parts.tokens.Forget(player->accountId);
	parts.rooms.Kick(std::string{player->id}, "kicked_by_admin", clean_text(field(request.fields, "reason"), 200));
	answer(request, {});
}

void AdminService::listAccounts(Request const &request)
{
	auto list = Json::array();
	std::ranges::transform(parts.store.Accounts(), std::back_inserter(list), [](Account const &account) { return describe(account); });
	answer(request, {}, std::move(list));
}

void AdminService::createAccount(Request const &request)
{
	Account account;
	account.id = NewId();
	account.createdAt = TimeText();
	readAccount(request.fields, account);
	saveAccount(request, account, true);
}

void AdminService::updateAccount(Request const &request)
{
	auto const *const before{parts.store.FindAccount(field(request.fields, "id"))};
	if (before == nullptr)
	{
		answer(request, "not_found");
		return;
	}
	auto account{*before};
	readAccount(request.fields, account);
	saveAccount(request, account, false == field(request.fields, "password").empty());
}

void AdminService::saveAccount(Request const &request, Account const &account, bool const newPassword)
{
	auto const password{field(request.fields, "password")};
	auto mistake{parts.store.CheckAccount(account)};
	if (mistake.empty() && newPassword)
	{
		mistake = CheckPassword(password, account.login, playerPasswordLength);
	}
	if (false == mistake.empty())
	{
		answer(request, mistake);
		return;
	}
	bool const isNew{parts.store.FindAccount(account.id) == nullptr};
	auto const save{[this, request, account, isNew, newPassword](std::string const &passwordHash, Mistake const failed) {
		// another administrator may have deleted or changed it while the password was hashed: only what was asked for here is changed
		auto const *const current{parts.store.FindAccount(account.id)};
		bool const gone{false == isNew && current == nullptr};
		auto changed{current != nullptr ? *current : account};
		readAccount(request.fields, changed);
		if (newPassword)
		{
			changed.passwordHash = passwordHash;
		}
		auto result{failed.empty() && gone ? "not_found" : failed};
		if (result.empty())
		{
			result = parts.store.CheckAccount(changed);
		}
		if (result.empty())
		{
			result = store([this, &changed]() { parts.store.Save(changed); });
		}
		if (false == result.empty())
		{
			answer(request, result);
			return;
		}
		if (newPassword)
		{
			parts.tokens.Forget(changed.id);
			parts.rooms.KickAccount(changed.id, "password_changed");
		}
		applyToPlayers(changed);
		answer(request, {}, describe(changed));
	}};
	if (newPassword)
	{
		hash(password, save);
	}
	else
	{
		save({}, {});
	}
}

// what the account was changed to, for the player who is in the game
void AdminService::applyToPlayers(Account const &account)
{
	for (auto *const player : parts.rooms.OfAccount(account.id))
	{
		player->login = account.login;
		if (std::exchange(player->muted, account.muted) != account.muted)
		{
			parts.rooms.Send(*player, {{"type", "mute_status"}, {"muted", account.muted}});
		}
		if (std::exchange(player->dispatcher, account.dispatcher) != account.dispatcher)
		{
			parts.rooms.Send(*player, {{"type", "role_status"}, {"role", RoleName(account.dispatcher)}});
			parts.rooms.TellDispatchers(player->room);
		}
	}
}

void AdminService::deleteAccount(Request const &request)
{
	auto const id{field(request.fields, "id")};
	if (parts.store.FindAccount(id) == nullptr)
	{
		answer(request, "not_found");
		return;
	}
	auto const mistake{store([this, &id]() { parts.store.RemoveAccount(id); })};
	if (mistake.empty())
	{
		parts.tokens.Forget(id);
		parts.rooms.KickAccount(id, "account_deleted");
	}
	answer(request, mistake);
}

void AdminService::listAdmins(Request const &request)
{
	auto list = Json::array();
	std::ranges::transform(parts.store.Admins(), std::back_inserter(list),
	                       [](Admin const &admin) { return Json{{"id", admin.id}, {"login", admin.login}, {"createdAt", admin.createdAt}}; });
	answer(request, {}, std::move(list));
}

void AdminService::createAdmin(Request const &request)
{
	auto const login{field(request.fields, "login")};
	auto const password{field(request.fields, "password")};
	auto mistake{parts.store.CheckAdmin(login)};
	if (mistake.empty())
	{
		mistake = CheckPassword(password, login, adminPasswordLength);
	}
	if (false == mistake.empty())
	{
		answer(request, mistake);
		return;
	}
	hash(password, [this, request, login](std::string const &made, Mistake const failed) {
		auto result{failed.empty() ? parts.store.CheckAdmin(login) : failed};
		if (result.empty())
		{
			result = store([this, &login, &made]() { parts.store.Save(Admin{NewId(), login, made, TimeText()}); });
		}
		answer(request, result);
	});
}

void AdminService::deleteAdmin(Request const &request)
{
	auto const id{field(request.fields, "id")};
	if (id == request.session.id)
	{
		// there is always one left this way
		answer(request, "own_account");
		return;
	}
	if (parts.store.FindAdmin(id) == nullptr)
	{
		answer(request, "not_found");
		return;
	}
	answer(request, store([this, &id]() { parts.store.RemoveAdmin(id); }));
}

void AdminService::changePassword(Request const &request)
{
	auto const &session{request.session};
	auto const password{field(request.fields, "password")};
	if (auto const mistake{CheckPassword(password, session.login, adminPasswordLength)}; false == mistake.empty())
	{
		answer(request, mistake);
		return;
	}
	if (passwords.Begin(session.login, session.addressKey, parts.clock()).has_value())
	{
		answer(request, "too_many_attempts");
		return;
	}
	auto const made{std::make_shared<std::string>()};
	auto work{[made, password, current = field(request.fields, "current"), before = session.passwordHash]() {
		if (VerifyPassword(current, before))
		{
			*made = HashPassword(password);
		}
	}};
	auto then{[this, request, made](bool const done) {
		auto const *const admin{parts.store.FindAdmin(request.session.id)};
		if (false == done || made->empty() || admin == nullptr)
		{
			answer(request, done ? "bad_credentials" : "server_busy");
			return;
		}
		passwords.Succeeded(request.session.login, request.session.addressKey, parts.clock());
		auto changed{*admin};
		changed.passwordHash = *made;
		answer(request, store([this, &changed]() { parts.store.Save(changed); }));
	}};
	if (false == parts.worker.Run(std::move(work), then))
	{
		then(false);
	}
}

} // namespace network::mp_server
