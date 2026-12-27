/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what the logic of the server needs of the program around it: the connections, the clock and the threads. the tests give their own

#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <string_view>

namespace network::mp_server
{

using ConnectionId = std::uint64_t;
using SharedText = std::shared_ptr<std::string const>; // one text goes to many players
using Clock = std::function<double()>; // [s], one which never goes back
using Log = std::function<void(std::string_view)>;

class Outbox
{
  public:
	virtual ~Outbox() = default;
	// droppable: left out for a player who doesn't read fast enough, as a newer one comes soon
	virtual void Send(ConnectionId connection, SharedText const &text, bool droppable) = 0;
	// after what was sent before
	virtual void Close(ConnectionId connection, std::uint16_t code, std::string_view reason) = 0;
};

// the hashes of the passwords, which take a while, are made beside the thread of the server
class Worker
{
  public:
	virtual ~Worker() = default;
	// then is called on the thread of the server once the work is done, with whether it went without an exception. false, and nothing
	// is done, when too much waits already
	virtual bool Run(std::function<void()> work, std::function<void(bool)> then) = 0;
};

} // namespace network::mp_server
