/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the connections of the server: accepts them, speaks the WebSocket protocol with them and hands their messages to the GameServer

#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "network/server/gameserver.h"
#include "network/server/outbox.h"

namespace network::mp_server
{

struct WebSocketServerSettings
{
	std::string address; // of the interface it listens on
	std::uint16_t port{0}; // 0: one the system picks
	bool behindProxy{false}; // on this machine: nobody else's X-Forwarded-For counts
	Log log;
};

class WebSocketServer
{
  public:
	// throws std::runtime_error when it can't listen there
	explicit WebSocketServer(WebSocketServerSettings settings);
	~WebSocketServer();
	WebSocketServer(WebSocketServer const &) = delete;
	WebSocketServer &operator=(WebSocketServer const &) = delete;

	// what a GameServer needs, for its construction
	Outbox &Out();
	Worker &Hashing();
	static double Now();

	std::uint16_t Port() const;
	// until Stop() or, when asked for, a signal of the system to end the program
	void Run(GameServer &game, bool endOnSignals);
	// from any thread: the players are told, and Run() returns within two seconds
	void Stop();

  private:
	struct State;
	std::unique_ptr<State> state;
};

} // namespace network::mp_server
