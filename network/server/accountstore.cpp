/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "network/server/accountstore.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <format>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <system_error>
#include <utility>

#ifdef _WIN32
#include <io.h>
#include <windows.h>
#else
#include <fcntl.h>
#include <unistd.h>
#endif

#include "application/phonecrypto.h"
#include "network/mp_json.h"

namespace network::mp_server
{

namespace
{

[[noreturn]] void fail(std::filesystem::path const &file, std::string_view const what)
{
	throw std::runtime_error(std::format("{}: {}", file.string(), what)); // NOSONAR: cpp:S112 - the message is all there is to tell
}

// the text on the disk, in a file only the user of the server reads, before it goes by the name of the old one: whatever stops the
// machine, one of the two is there whole
void writeWhole(std::filesystem::path const &file, std::string const &text)
{
	auto temporary{file};
	temporary += ".tmp";
#ifdef _WIN32
	std::FILE *const out{_wfopen(temporary.c_str(), L"wb")};
#else
	int const descriptor{::open(temporary.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, S_IRUSR | S_IWUSR)};
	std::FILE *const out{descriptor >= 0 ? ::fdopen(descriptor, "wb") : nullptr};
#endif
	if (out == nullptr)
	{
		fail(temporary, "can't be written");
	}
	bool written{std::fwrite(text.data(), 1, text.size(), out) == text.size() && std::fflush(out) == 0};
#ifdef _WIN32
	written = written && _commit(_fileno(out)) == 0;
#else
	written = written && ::fsync(::fileno(out)) == 0;
#endif
	written = std::fclose(out) == 0 && written;
	std::error_code error;
	if (written)
	{
		std::filesystem::rename(temporary, file, error);
	}
	if (false == written || error)
	{
		std::error_code ignored;
		std::filesystem::remove(temporary, ignored);
		fail(file, "can't be written");
	}
}

nlohmann::json readList(std::filesystem::path const &file)
{
	std::error_code error;
	if (false == std::filesystem::exists(file, error))
	{
		return nlohmann::json::array();
	}
	std::ifstream in{file, std::ios::binary};
	std::string const text{std::istreambuf_iterator<char>{in}, {}};
	auto list = nlohmann::json::parse(text, nullptr, false); // not in braces, which would make a list with it
	if (in.bad() || false == list.is_array())
	{
		fail(file, "the file is damaged; put a copy of it back, or move it away to start with no accounts");
	}
	return list;
}

std::string field(nlohmann::json const &item, char const *const name)
{
	std::string value;
	wire::ReadString(item, name, value);
	return value;
}

// the fields every account has. throws when one is missing: left out quietly, the account would be gone with the next write
template <typename Kept> Kept readCommon(nlohmann::json const &item, std::filesystem::path const &file)
{
	Kept kept;
	if (item.is_object())
	{
		kept.id = field(item, "id");
		kept.login = field(item, "login");
		kept.passwordHash = field(item, "passwordHash");
		kept.createdAt = field(item, "createdAt");
	}
	if (kept.id.empty() || kept.login.empty() || false == IsPasswordHash(kept.passwordHash))
	{
		fail(file, std::format("the account \"{}\" is damaged", kept.login));
	}
	return kept;
}

nlohmann::json toJson(Account const &account)
{
	return {{"id", account.id},
	        {"email", account.email},
	        {"login", account.login},
	        {"passwordHash", account.passwordHash},
	        {"muted", account.muted},
	        {"role", account.dispatcher ? "dispatcher" : "driver"},
	        {"createdAt", account.createdAt}};
}

nlohmann::json toJson(Admin const &admin)
{
	return {{"id", admin.id}, {"login", admin.login}, {"passwordHash", admin.passwordHash}, {"createdAt", admin.createdAt}};
}

template <typename Kept> void write(std::filesystem::path const &file, std::vector<Kept> const &list)
{
	auto text = nlohmann::json::array();
	for (auto const &item : list)
	{
		text.push_back(toJson(item));
	}
	writeWhole(file, text.dump(2, ' ', false, nlohmann::json::error_handler_t::replace));
}

template <typename Kept> Kept const *findId(std::vector<Kept> const &list, std::string_view const id)
{
	auto const found{std::ranges::find(list, id, &Kept::id)};
	return found != list.end() ? &*found : nullptr;
}

template <typename Kept> Kept const *findLogin(std::vector<Kept> const &list, std::string_view const login)
{
	auto const key{LoginKey(login)};
	auto const found{std::ranges::find_if(list, [&key](Kept const &item) { return LoginKey(item.login) == key; })};
	return found != list.end() ? &*found : nullptr;
}

template <typename Kept> std::vector<Kept> with(std::vector<Kept> list, Kept const &item)
{
	if (auto const found{std::ranges::find(list, item.id, &Kept::id)}; found != list.end())
	{
		*found = item;
	}
	else
	{
		list.push_back(item);
	}
	return list;
}

template <typename Kept> std::vector<Kept> without(std::vector<Kept> list, std::string_view const id)
{
	std::erase_if(list, [id](Kept const &item) { return item.id == id; });
	return list;
}

constexpr char const *accountsFile{"accounts.json"};
constexpr char const *adminsFile{"admins.json"};
constexpr char const *sessionsFile{"sessions.json"};

} // namespace

AccountStore::AccountStore(std::filesystem::path newFolder) : folder(std::move(newFolder))
{
	std::error_code error;
	std::filesystem::create_directories(folder, error);
	if (error)
	{
		fail(folder, "the folder can't be made");
	}
	for (auto const &item : readList(folder / accountsFile))
	{
		auto &account{accounts.emplace_back(readCommon<Account>(item, folder / accountsFile))};
		account.email = field(item, "email");
		account.dispatcher = field(item, "role") == "dispatcher";
		wire::ReadBool(item, "muted", account.muted);
	}
	for (auto const &item : readList(folder / adminsFile))
	{
		admins.push_back(readCommon<Admin>(item, folder / adminsFile));
	}
}

Account const *AccountStore::FindAccount(std::string_view const id) const
{
	return findId(accounts, id);
}

Account const *AccountStore::FindLogin(std::string_view const login) const
{
	return findLogin(accounts, login);
}

Admin const *AccountStore::FindAdmin(std::string_view const id) const
{
	return findId(admins, id);
}

Admin const *AccountStore::FindAdminLogin(std::string_view const login) const
{
	return findLogin(admins, login);
}

Mistake AccountStore::CheckAccount(Account const &account) const
{
	auto const *const before{FindAccount(account.id)};
	// a login from before the rules stays while it isn't changed
	if (before == nullptr || before->login != account.login)
	{
		if (auto const mistake{CheckPlayerLogin(account.login)}; false == mistake.empty())
		{
			return mistake;
		}
		auto const look{LoginLook(account.login)};
		if (std::ranges::any_of(accounts, [&account, &look](Account const &other) { return other.id != account.id && LoginLook(other.login) == look; }))
		{
			return "login_taken";
		}
	}
	if (auto const mistake{CheckEmail(account.email)}; false == mistake.empty())
	{
		return mistake;
	}
	bool const taken{false == account.email.empty() &&
	                 std::ranges::any_of(accounts, [&account](Account const &other) { return other.id != account.id && LoginKey(other.email) == LoginKey(account.email); })};
	return taken ? "email_taken" : Mistake{};
}

Mistake AccountStore::CheckAdmin(std::string_view const login) const
{
	if (auto const mistake{CheckLogin(login)}; false == mistake.empty())
	{
		return mistake;
	}
	auto const look{LoginLook(login)};
	return std::ranges::any_of(admins, [&look](Admin const &other) { return LoginLook(other.login) == look; }) ? "login_taken" : Mistake{};
}

void AccountStore::Save(Account const &account)
{
	auto changed{with(accounts, account)};
	write(folder / accountsFile, changed);
	accounts = std::move(changed);
}

void AccountStore::Save(Admin const &admin)
{
	auto changed{with(admins, admin)};
	write(folder / adminsFile, changed);
	admins = std::move(changed);
}

void AccountStore::RemoveAccount(std::string_view const id)
{
	auto changed{without(accounts, id)};
	write(folder / accountsFile, changed);
	accounts = std::move(changed);
}

void AccountStore::RemoveAdmin(std::string_view const id)
{
	auto changed{without(admins, id)};
	write(folder / adminsFile, changed);
	admins = std::move(changed);
}

nlohmann::json AccountStore::ReadSessions() const
{
	std::ifstream in{folder / sessionsFile, std::ios::binary};
	std::string const text{std::istreambuf_iterator<char>{in}, {}};
	auto sessions = nlohmann::json::parse(text, nullptr, false); // not in braces, as in readList()
	return sessions.is_object() ? sessions : nlohmann::json{};
}

void AccountStore::SaveSessions(nlohmann::json const &sessions) const
{
	writeWhole(folder / sessionsFile, sessions.dump(2, ' ', false, nlohmann::json::error_handler_t::replace));
}

std::string NewId()
{
	return phone_crypto::Hex(phone_crypto::Random(16));
}

std::string TimeText()
{
	return std::format("{:%FT%TZ}", std::chrono::floor<std::chrono::seconds>(std::chrono::system_clock::now()));
}

} // namespace network::mp_server
