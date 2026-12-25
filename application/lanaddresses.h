/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

// the addresses of this machine in the local network, for a phone or a tablet to connect to. IPv4 only; an address is the
// number with its first byte the most significant
namespace lan
{

struct Address
{
	std::string ip;
	std::string adapter; // the name of its network interface, utf-8
};

// an interface as the system tells it
struct Candidate
{
	std::uint32_t ip{0};
	std::string adapter;
	std::string description; // empty where the system has none
	bool hasGateway{false};
};

// whether the address is of this machine or of a private network: 127/8, 10/8, 172.16/12, 192.168/16, 169.254/16
bool IsLocalPeer(std::uint32_t ip);
// the addresses worth showing: private ones, without those of virtual machines and tunnels unless there is nothing else, the
// ones with a gateway first
std::vector<Address> Choose(std::vector<Candidate> const &candidates);
std::vector<Address> Addresses();

} // namespace lan
