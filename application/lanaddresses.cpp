/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/lanaddresses.h"

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#include <iphlpapi.h>
#else
#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>
#endif

#include <algorithm>
#include <array>
#include <cctype>
#include <cstddef>
#include <format>
#include <fstream>
#include <iterator>
#include <memory>
#include <sstream>
#include <string>

namespace
{

// parts of the names of the interfaces no phone reaches this machine through
constexpr std::array<std::string_view, 11> virtualParts{"vethernet", "wsl",       "hyper-v",  "virtualbox", "vmware",   "docker",
                                                        "vpn",       "tailscale", "zerotier", "hamachi",    "wireguard"};
constexpr std::array<std::string_view, 9> virtualPrefixes{"veth", "br-", "virbr", "tun", "tap", "wg", "ppp", "zt", "vmnet"};

std::string lowercase(std::string_view const text)
{
	std::string result{text};
	std::ranges::transform(result, result.begin(), [](char const c) { return static_cast<char>(std::tolower(static_cast<unsigned char>(c))); });
	return result;
}

bool isPrivate(std::uint32_t const ip)
{
	return (ip >> 24) == 10 || (ip >> 20) == 0xAC1 || (ip >> 16) == 0xC0A8;
}

bool isVirtual(lan::Candidate const &candidate)
{
	auto const name{lowercase(candidate.adapter)};
	auto const description{lowercase(candidate.description)};
	// the switch of Hyper-V which the network of the machine itself goes through has the gateway
	if (candidate.hasGateway && name.starts_with("vethernet") && name.find("wsl") == std::string::npos)
		return false;
	return std::ranges::any_of(virtualParts, [&](std::string_view const part) { return name.find(part) != std::string::npos || description.find(part) != std::string::npos; }) ||
	       std::ranges::any_of(virtualPrefixes, [&](std::string_view const prefix) { return name.starts_with(prefix); });
}

std::string dotted(std::uint32_t const ip)
{
	return std::format("{}.{}.{}.{}", ip >> 24, (ip >> 16) & 0xFF, (ip >> 8) & 0xFF, ip & 0xFF);
}

#ifdef _WIN32
std::string toUtf8(wchar_t const *const text)
{
	if (text == nullptr)
		return {};
	auto const size{WideCharToMultiByte(CP_UTF8, 0, text, -1, nullptr, 0, nullptr, nullptr)};
	if (size <= 1)
		return {};
	std::string result(static_cast<std::size_t>(size), '\0');
	WideCharToMultiByte(CP_UTF8, 0, text, -1, result.data(), size, nullptr, nullptr);
	result.pop_back();
	return result;
}

std::vector<lan::Candidate> systemInterfaces()
{
	ULONG constexpr flags{GAA_FLAG_INCLUDE_GATEWAYS | GAA_FLAG_SKIP_ANYCAST | GAA_FLAG_SKIP_MULTICAST | GAA_FLAG_SKIP_DNS_SERVER};
	ULONG size{16 * 1024};
	std::vector<std::byte> buffer;
	ULONG status{ERROR_BUFFER_OVERFLOW};
	// the list may grow between the calls
	for (auto attempt{0}; attempt < 3 && status == ERROR_BUFFER_OVERFLOW; ++attempt)
	{
		buffer.resize(size);
		status = GetAdaptersAddresses(AF_INET, flags, nullptr, reinterpret_cast<IP_ADAPTER_ADDRESSES *>(buffer.data()), &size);
	}
	std::vector<lan::Candidate> result;
	if (status != NO_ERROR)
		return result;
	for (auto const *adapter{reinterpret_cast<IP_ADAPTER_ADDRESSES const *>(buffer.data())}; adapter != nullptr; adapter = adapter->Next)
	{
		if (adapter->OperStatus != IfOperStatusUp || adapter->IfType == IF_TYPE_SOFTWARE_LOOPBACK)
			continue;
		for (auto const *unicast{adapter->FirstUnicastAddress}; unicast != nullptr; unicast = unicast->Next)
		{
			auto const *address{reinterpret_cast<sockaddr_in const *>(unicast->Address.lpSockaddr)};
			result.emplace_back(ntohl(address->sin_addr.s_addr), toUtf8(adapter->FriendlyName), toUtf8(adapter->Description), adapter->FirstGatewayAddress != nullptr);
		}
	}
	return result;
}
#else
// the interfaces the default routes go through
std::vector<std::string> gatewayInterfaces()
{
	std::vector<std::string> result;
	std::ifstream routes{"/proc/net/route"};
	std::string line;
	while (std::getline(routes, line))
	{
		std::istringstream fields{line};
		std::string name;
		std::string destination;
		if (fields >> name >> destination && destination == "00000000")
			result.push_back(name);
	}
	return result;
}

std::vector<lan::Candidate> systemInterfaces()
{
	std::vector<lan::Candidate> result;
	ifaddrs *first{nullptr};
	if (getifaddrs(&first) != 0)
		return result;
	std::unique_ptr<ifaddrs, decltype(&freeifaddrs)> const list{first, &freeifaddrs};
	auto const gateways{gatewayInterfaces()};
	for (auto const *entry{list.get()}; entry != nullptr; entry = entry->ifa_next)
	{
		if (entry->ifa_addr == nullptr || entry->ifa_addr->sa_family != AF_INET)
			continue;
		if ((entry->ifa_flags & IFF_UP) == 0 || (entry->ifa_flags & IFF_RUNNING) == 0 || (entry->ifa_flags & IFF_LOOPBACK) != 0)
			continue;
		auto const *address{reinterpret_cast<sockaddr_in const *>(entry->ifa_addr)};
		std::string const name{entry->ifa_name};
		result.emplace_back(ntohl(address->sin_addr.s_addr), name, std::string{}, std::ranges::find(gateways, name) != gateways.end());
	}
	return result;
}
#endif

} // namespace

namespace lan
{

bool IsLocalPeer(std::uint32_t const ip)
{
	return isPrivate(ip) || (ip >> 24) == 127 || (ip >> 16) == 0xA9FE;
}

std::vector<Address> Choose(std::vector<Candidate> const &candidates)
{
	std::vector<Candidate> usable;
	std::ranges::copy_if(candidates, std::back_inserter(usable), [](Candidate const &candidate) { return isPrivate(candidate.ip); });
	if (std::ranges::any_of(usable, [](Candidate const &candidate) { return false == isVirtual(candidate); }))
		std::erase_if(usable, isVirtual);
	std::ranges::stable_partition(usable, [](Candidate const &candidate) { return candidate.hasGateway; });

	std::vector<Address> result;
	result.reserve(usable.size());
	for (auto const &candidate : usable)
		result.emplace_back(dotted(candidate.ip), candidate.adapter);
	return result;
}

std::vector<Address> Addresses()
{
	return Choose(systemInterfaces());
}

} // namespace lan
