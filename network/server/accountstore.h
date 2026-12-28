/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the accounts of the players and of the administrators, in the files accounts.json and admins.json of the server's folder

#pragma once

#include <cstddef>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include <nlohmann/json.hpp>

#include "network/server/credentials.h"

namespace network::mp_server
{

struct Account
{
	std::string id;
	std::string email;
	std::string login;
	std::string passwordHash;
	std::string createdAt;
	bool muted{false};
	bool dispatcher{false};
};

struct Admin
{
	std::string id;
	std::string login;
	std::string passwordHash;
	std::string createdAt;
};

// a change is written to the disk first and only then made in the memory: when the write fails, which throws std::runtime_error, both
// stay as they were
class AccountStore
{
  public:
	// reads the files, none is an empty store. throws std::runtime_error for a damaged one: a server started with an empty list
	// instead would write it over the accounts
	explicit AccountStore(std::filesystem::path newFolder);

	std::vector<Account> const &Accounts() const { return accounts; }
	std::vector<Admin> const &Admins() const { return admins; }
	Account const *FindAccount(std::string_view id) const;
	Account const *FindLogin(std::string_view login) const;
	Admin const *FindAdmin(std::string_view id) const;
	Admin const *FindAdminLogin(std::string_view login) const;

	// what is wrong with the login or the e-mail of the account, which another one may have; its id tells it from the others
	Mistake CheckAccount(Account const &account) const;
	Mistake CheckAdmin(std::string_view login) const;
	// adds the account, or puts it in the place of the one with its id
	void Save(Account const &account);
	void Save(Admin const &admin);
	void RemoveAccount(std::string_view id);
	void RemoveAdmin(std::string_view id);

	// what the server remembers of the logins over a restart (sessions.json). it can do without: null for a missing or damaged file
	nlohmann::json ReadSessions() const;
	void SaveSessions(nlohmann::json const &sessions) const;

  private:
	std::filesystem::path folder;
	std::vector<Account> accounts;
	std::vector<Admin> admins;
};

// a new id of an account, a player or a room, which nobody can guess
std::string NewId();
// the time of the clock as 2026-12-27T18:30:00Z
std::string TimeText();

} // namespace network::mp_server
