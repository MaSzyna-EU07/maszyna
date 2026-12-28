/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "network/server/serverprogram.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <format>
#include <iostream>
#include <optional>
#include <string_view>

#ifdef _WIN32
#include <windows.h>
#endif

#include "network/mp_options.h"
#include "network/server/gameserver.h"
#include "network/server/logwriter.h"
#include "network/server/websocketserver.h"

namespace network::mp_server
{

namespace
{

// the program has no console of its own on Windows: that of the shell it was started from, or a new one
void openConsole()
{
#ifdef _WIN32
	// one the output is sent to a file or a pipe with is left alone
	if (auto const *const out{GetStdHandle(STD_OUTPUT_HANDLE)}; out != nullptr && out != INVALID_HANDLE_VALUE)
	{
		return;
	}
	if (FALSE == AttachConsole(ATTACH_PARENT_PROCESS) && FALSE == AllocConsole())
	{
		return;
	}
	std::FILE *ignored{nullptr};
	freopen_s(&ignored, "CONOUT$", "w", stdout);
	freopen_s(&ignored, "CONOUT$", "w", stderr);
	SetConsoleOutputCP(CP_UTF8);
#endif
}

constexpr std::chrono::seconds logTime{2}; // for the last lines at the end

// one for the program
LogWriter &logWriter()
{
	static LogWriter writer{[](std::string const &line) { std::cout << line << std::endl; }};
	return writer;
}

void log(std::string_view const line)
{
	logWriter().Write(std::format("{} {}", TimeText(), clean_text(line, 1024)));
}

// for a server set up without anybody at the panel. false when what is given can't be used
bool addAdminOfEnvironment(AccountStore &store)
{
	auto const login{TakeEnvironment("EU07_MP_ADMIN_LOGIN")};
	auto const password{TakeEnvironment("EU07_MP_ADMIN_PASS")};
	if (login.empty() || password.empty())
	{
		return true;
	}
	if (store.FindAdminLogin(login) != nullptr)
	{
		log("the administrator of EU07_MP_ADMIN_LOGIN is there already, with the password of before");
		return true;
	}
	auto mistake{store.CheckAdmin(login)};
	if (mistake.empty())
	{
		mistake = CheckPassword(password, login, adminPasswordLength);
	}
	if (false == mistake.empty())
	{
		std::cerr << std::format("EU07_MP_ADMIN_LOGIN and EU07_MP_ADMIN_PASS can't be used ({}): the password needs at least {} characters, 5 different ones and not the login in it", mistake,
		                         adminPasswordLength)
		          << std::endl;
		return false;
	}
	store.Save(Admin{NewId(), login, HashPassword(password), TimeText()});
	return true;
}

void tellHowToConnect(ServerOptions const &options, std::string const &setupCode)
{
	bool const everywhere{options.interfaceAddress == "0.0.0.0" || options.interfaceAddress == "::"};
	bool const local{false == everywhere && is_loopback_host(options.interfaceAddress)};
	auto address{everywhere ? std::string{"<address of this machine>"} : options.interfaceAddress};
	if (false == local)
	{
		// without a scheme the game takes another machine for one with TLS, which this server leaves to a proxy
		address = std::format("ws://{}", address.find(':') != std::string::npos ? std::format("[{}]", address) : address); // NOSONAR(cpp:S5332): the server leaves TLS to a proxy and says so
	}
	log(std::format("listening on {} port {}, the accounts are in {}", options.interfaceAddress, options.port, std::filesystem::absolute(options.data).string()));
	log(std::format("players: eu07 --ip {} --port {}", address, options.port));
	log(std::format("administrators: eu07 --ip {} --port {} --admin", address, options.port));
	if (false == local) // behind a proxy too: nothing keeps the players from going around it then
	{
		log("WARNING: the connections are not encrypted, others on the way can read the passwords. a local network or a VPN needs no certificate. "
		    "for players from the internet keep the server on 127.0.0.1 behind a proxy with TLS and give it --behind-proxy; see "
		    "docs/multiplayer-architecture.md");
	}
	if (false == setupCode.empty())
	{
		logWriter().Finish(logTime);
		// not through the log: it's for whoever sees this console
		std::cout << "\nThere is no administrator yet. Open the panel and make one with this setup code: " << setupCode << "\n" << std::endl;
	}
}

int run(ServerOptions const &options)
{
	AccountStore store{options.data};
	if (false == addAdminOfEnvironment(store))
	{
		return EXIT_FAILURE;
	}
	WebSocketServer sockets{{options.interfaceAddress, options.port, options.behindProxy, log}};
	GameServer game{{store, sockets.Out(), sockets.Hashing(), WebSocketServer::Now, log, options.playerCollisions}};
	tellHowToConnect(options, game.SetupCode());
	sockets.Run(game, true);
	log("stopped");
	if (false == logWriter().Finish(logTime))
	{
		// the console has stopped, and the end of the program would wait for it. all that is kept is on the disk
		std::_Exit(EXIT_SUCCESS);
	}
	return EXIT_SUCCESS;
}

} // namespace

int RunServerProgram(std::span<std::string const> const arguments)
{
	openConsole();
	auto const parsed{ParseServerOptions(arguments)};
	if (false == parsed.options.has_value())
	{
		std::cerr << parsed.error << "\nusage: --host <address of the interface> [--port <port>] [--data <folder>] [--player-collisions] [--behind-proxy]" << std::endl;
		return EXIT_FAILURE;
	}
	try
	{
		return run(*parsed.options);
	}
	catch (std::exception const &error) // NOSONAR: cpp:S1181 - whatever it is, it's told and the program ends
	{
		std::cerr << error.what() << std::endl;
		return EXIT_FAILURE;
	}
}

} // namespace network::mp_server
