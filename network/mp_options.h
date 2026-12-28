/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the options of the command line for the multiplayer sessions: --host runs the server, --ip connects to one

#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <string_view>

#include "network/mp_protocol.h"

namespace network
{

constexpr std::uint16_t defaultPort{42400};

struct ServerOptions
{
	std::string interfaceAddress; // an address of this machine; 0.0.0.0 or :: for all of them
	std::uint16_t port{defaultPort};
	std::filesystem::path data{"mp_server"}; // the folder of the accounts
	bool playerCollisions{false};
	bool behindProxy{false}; // the address of a player is the one a proxy on this machine tells
};

struct ClientOptions
{
	ServerAddress server;
	std::uint16_t port{defaultPort};
	std::string login;
	std::string passFile;
	bool insecure{false}; // an unencrypted connection to another machine was asked for; an address without a scheme is then ws://
	bool admin{false}; // the panel of the administrators instead of the game
};

template <typename Options> struct ParsedOptions
{
	std::optional<Options> options; // none without --host or --ip, or with an error
	std::string error; // for the user, empty when there's none
};

// whether the program is to be the server and nothing else
bool WantsServer(std::span<std::string const> arguments);
// all the arguments have to be of the server
ParsedOptions<ServerOptions> ParseServerOptions(std::span<std::string const> arguments);
// takes its own arguments and leaves the others, which are of the game
ParsedOptions<ClientOptions> ParseClientOptions(std::span<std::string const> arguments);
// the variable of the environment as UTF-8, empty when there's none. it's gone from the environment then: neither the programs started
// from here nor a crash dump are to have a password
std::string TakeEnvironment(char const *name);
// how many arguments after the option belong to it, nothing when it isn't one of ParseClientOptions()
std::optional<int> ClientOptionValues(std::string_view option);

} // namespace network
