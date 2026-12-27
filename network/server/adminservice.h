/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what an administrator of the server does from the panel of the game (--admin): each request has a number, "do" and its fields, and gets
// one answer with the number

#pragma once

#include <functional>
#include <string>
#include <string_view>

#include <nlohmann/json.hpp>

#include "network/server/accountstore.h"
#include "network/server/outbox.h"
#include "network/server/rooms.h"
#include "network/server/serverlimits.h"

namespace network::mp_server
{

struct AdminSession
{
	std::string id;
	std::string login;
	std::string addressKey;
	std::string passwordHash; // as it logged in: another password ends the sessions made with the old one
	double since{0.0};
};

struct AdminServiceParts
{
	AccountStore &store;
	Outbox &outbox;
	Worker &worker;
	Rooms &rooms;
	LoginTokens &tokens;
	Clock clock;
	Log log;
};

class AdminService
{
  public:
	explicit AdminService(AdminServiceParts newParts);

	void Handle(ConnectionId connection, AdminSession const &session, nlohmann::json const &request);

	std::string const &SetupCode() const { return setupCode; }
	bool IsSetupCode(std::string_view code) const;
	// the first administrator, whom only the setup code lets in. then gets the mistake, empty when there is none
	void CreateFirst(std::string const &login, std::string const &password, std::function<void(Mistake)> then);

  private:
	// a request being answered
	struct Request
	{
		ConnectionId connection{0};
		AdminSession session;
		nlohmann::json fields;
	};
	using Handler = void (AdminService::*)(Request const &);

	static Handler handlerOf(std::string_view what);
	void answer(Request const &request, Mistake mistake, nlohmann::json data = nlohmann::json::object());
	void hash(std::string const &password, std::function<void(std::string const &, Mistake)> then);
	// the change written to the disk; "storage" when that fails
	template <typename Change> Mistake store(Change change);

	void status(Request const &request);
	void map(Request const &request);
	void stop(Request const &request);
	void kick(Request const &request);
	void listAccounts(Request const &request);
	void createAccount(Request const &request);
	void updateAccount(Request const &request);
	void deleteAccount(Request const &request);
	void listAdmins(Request const &request);
	void createAdmin(Request const &request);
	void deleteAdmin(Request const &request);
	void changePassword(Request const &request);

	void saveAccount(Request const &request, Account const &account, bool newPassword);
	void applyToPlayers(Account const &account);

	AdminServiceParts parts;
	std::string setupCode;
	double startedAt;
	LoginGuard passwords; // of changePassword()
};

} // namespace network::mp_server
