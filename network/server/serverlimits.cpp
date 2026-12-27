/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "network/server/serverlimits.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <utility>

#include "application/phonecrypto.h"
#include "network/server/credentials.h"
#include "network/server/scrypt.h"

namespace network::mp_server
{

namespace
{

// what a stall of the network held back comes at once: up to 45 s of 20 states a second
constexpr limits::Rate allMessages{1200.0, 80.0};
constexpr limits::Rate allBytes{32.0 * 1024.0 * 1024.0, 5.0 * 1024.0 * 1024.0};
// beside the budget of a second: shunting changes the consist often, but not for long
constexpr limits::Rate allConsists{20.0, 1.0 / 3.0};
constexpr std::array<std::pair<std::string_view, limits::Rate>, 10> messageRates{{
    {"state", {30.0, 30.0}},
    {"chat", {5.0, 1.0}},
    {"consist", {2.0, 2.0}},
    {"radio_call", {5.0, 1.0}},
    {"radio_stop", {5.0, 0.2}},
    {"radio_msg", {5.0, 1.0}},
    // a change refused would leave the dispatcher's own switches other than everybody else's
    {"dispatcher_event", {100.0, 20.0}},
    {"dispatcher_light", {100.0, 20.0}},
    {"track_map_chunk", {60.0, 60.0}},
    {"admin", {40.0, 20.0}},
}};

constexpr std::size_t attemptsPerAddress{30};
constexpr double attemptsTime{60.0}; // [s]
constexpr int freeFailuresOfPair{4};
constexpr int freeFailuresOfAccount{20};
constexpr double longestWait{60.0}; // [s]
constexpr double failuresKept{900.0}; // [s]
constexpr std::size_t entriesKept{65'536};
constexpr std::size_t addressesKept{8}; // of one account
constexpr std::size_t kindsKept{4'096};

std::string pairKey(std::string_view const login, std::string_view const address)
{
	return std::format("{}\n{}", login, address);
}

} // namespace

MessageBudget::MessageBudget() : messages(allMessages), bytes(allBytes), consists(allConsists)
{
	for (auto const &[type, rate] : messageRates)
	{
		types.try_emplace(std::string{type}, rate);
	}
}

bool MessageBudget::Count(std::size_t const size, double const now)
{
	return messages.Take(now) && bytes.Take(now, static_cast<double>(size));
}

bool MessageBudget::Take(std::string_view const type, double const now)
{
	auto const limit{types.find(type)};
	if (limit == types.end())
	{
		return true;
	}
	if (type == "consist")
	{
		return WaitForConsist(now) <= 0.0 && limit->second.Take(now) && consists.Take(now);
	}
	return limit->second.Take(now);
}

double MessageBudget::WaitForConsist(double const now)
{
	return std::max(types.find("consist")->second.Wait(now), consists.Wait(now));
}

bool MessageBudget::FirstRefusal(std::string_view const type, double const now)
{
	auto const [last, first]{refusedAt.try_emplace(std::string{type}, now)};
	if (first || now - last->second >= 1.0)
	{
		last->second = now;
		return true;
	}
	return false;
}

double LoginGuard::wait(FailureMap const &map, std::string const &key, int const free, double const now)
{
	auto const entry{map.find(key)};
	if (entry == map.end() || entry->second.count < free)
	{
		return 0.0;
	}
	double const delay{std::min(longestWait, std::exp2(std::min(entry->second.count - free, 10)))};
	return entry->second.last + delay - now;
}

void LoginGuard::takeBack(FailureMap &map, std::string const &key)
{
	if (auto const entry{map.find(key)}; entry != map.end() && --entry->second.count <= 0)
	{
		map.erase(entry);
	}
}

std::optional<LoginWait> LoginGuard::Begin(std::string_view const login, std::string_view const address, double const now)
{
	if (attempts.size() + pairs.size() + accounts.size() > entriesKept)
	{
		Forget(now);
	}
	auto const account{LoginKey(login)};
	auto &tried{attempts[std::string{address}]};
	std::erase_if(tried, [now](double const at) { return now - at > attemptsTime; });
	if (tried.size() >= attemptsPerAddress)
	{
		return LoginWait{"too_many_attempts", tried.front() + attemptsTime - now};
	}
	auto const pair{pairKey(account, address)};
	auto const &addresses{known[account]};
	double pause{wait(pairs, pair, freeFailuresOfPair, now)};
	if (std::ranges::find(addresses, address) == addresses.end())
	{
		pause = std::max(pause, wait(accounts, account, freeFailuresOfAccount, now));
	}
	if (addresses.empty())
	{
		known.erase(account);
	}
	if (pause > 0.0)
	{
		return LoginWait{"account_locked", pause};
	}
	tried.push_back(now);
	for (auto *const failures : {&pairs[pair], &accounts[account]})
	{
		++failures->count;
		failures->last = now;
	}
	return std::nullopt;
}

void LoginGuard::Succeeded(std::string_view const login, std::string_view const address, double const /*now*/)
{
	auto const account{LoginKey(login)};
	pairs.erase(pairKey(account, address));
	accounts.erase(account);
	if (auto const tried{attempts.find(std::string{address})}; tried != attempts.end() && false == tried->second.empty())
	{
		tried->second.pop_back();
	}
	auto &addresses{known[account]};
	std::erase(addresses, address);
	addresses.emplace_back(address);
	if (addresses.size() > addressesKept)
	{
		addresses.erase(addresses.begin());
	}
}

void LoginGuard::Cancelled(std::string_view const login, std::string_view const address)
{
	auto const account{LoginKey(login)};
	takeBack(pairs, pairKey(account, address));
	takeBack(accounts, account);
	if (auto const tried{attempts.find(std::string{address})}; tried != attempts.end() && false == tried->second.empty())
	{
		tried->second.pop_back();
	}
}

void LoginGuard::Forget(double const now)
{
	std::erase_if(attempts, [now](auto const &entry) { return entry.second.empty() || now - entry.second.back() > attemptsTime; });
	auto const isOld{[now](auto const &entry) { return now - entry.second.last > failuresKept; }};
	std::erase_if(pairs, isOld);
	std::erase_if(accounts, isOld);
}

double VehicleLoads::Take(std::string const &account, std::span<remote_vehicle_desc const> const consist, double const now)
{
	std::map<std::string, int> counts;
	for (auto const &vehicle : consist)
	{
		++counts[std::format("{}\n{}\n{}\n{}", vehicle.basedir, vehicle.type_name, vehicle.skin, vehicle.reversed)];
	}
	auto &shown{accounts[account]};
	int added{0};
	for (auto const &[kind, count] : counts)
	{
		auto const before{shown.kinds.find(kind)};
		added += std::max(0, count - (before != shown.kinds.end() ? before->second : 0));
	}
	if (added > 0 && false == shown.budget.Take(now, added))
	{
		return std::max(0.1, shown.budget.Wait(now, added));
	}
	if (shown.kinds.size() > kindsKept)
	{
		shown.kinds.clear();
	}
	for (auto const &[kind, count] : counts)
	{
		auto &most{shown.kinds[kind]};
		most = std::max(most, count);
	}
	return 0.0;
}

namespace
{

std::string digestOf(std::string_view const token)
{
	auto const digest{Sha256(token)};
	return {digest.begin(), digest.end()};
}

} // namespace

std::string LoginTokens::Issue(std::string const &account, double const now)
{
	auto token{phone_crypto::Hex(phone_crypto::Random(32))};
	tokens.insert_or_assign(account, Kept{digestOf(token), now + tokenSeconds});
	return token;
}

void LoginTokens::Extend(std::string const &account, double const now)
{
	if (auto const kept{tokens.find(account)}; kept != tokens.end())
	{
		kept->second.until = now + tokenSeconds;
	}
}

bool LoginTokens::Use(std::string const &account, std::string_view const token, double const now)
{
	auto const kept{tokens.find(account)};
	return kept != tokens.end() && now <= kept->second.until && SameSecret(kept->second.digest, digestOf(token));
}

void LoginTokens::Forget(std::string const &account)
{
	tokens.erase(account);
}

std::string AddressKey(std::string_view address)
{
	if (address.starts_with("::ffff:") && address.find('.') != std::string_view::npos)
	{
		address.remove_prefix(7);
	}
	if (address.find(':') == std::string_view::npos)
	{
		return std::string{address};
	}
	// the first four groups; one shortened with :: before them has zeros there
	std::string key;
	auto const gap{address.find("::")};
	auto front{address.substr(0, gap)};
	for (int group = 0; group < 4; ++group)
	{
		auto const colon{front.find(':')};
		key += front.empty() ? "0" : front.substr(0, colon);
		key += ':';
		front = colon == std::string_view::npos ? std::string_view{} : front.substr(colon + 1);
	}
	return key + ":/64";
}

} // namespace network::mp_server
