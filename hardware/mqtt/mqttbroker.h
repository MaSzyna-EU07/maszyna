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
#include <memory>
#include <string>
#include <string_view>
#include <vector>

// the broker the programs and devices on this machine talk to the simulator through: MQTT 3.1.1 and 5 on 127.0.0.1, on a thread
// of its own. it isn't a broker between its clients: what they publish goes to the simulator only, and what the simulator publishes is
// kept and goes to those who subscribed. everything is sent to them with QoS 0, and no session outlives its connection

namespace hardware
{

// a value of the simulator; an empty one is no longer there. it's kept for those who subscribe later, unless it's for one client only
struct MqttValue
{
	std::string topic;
	std::string value;
	std::uint64_t client{0}; // the one it's for, 0 all of them
	bool operator==(MqttValue const &) const = default;
};

// a message of a client, or, with closed, the end of its connection, whichever way it came
struct MqttEvent
{
	std::uint64_t client{0};
	std::string topic;
	std::string value;
	bool closed{false};
};

// whether a filter of a subscription, with + and #, takes the topic
bool MqttMatches(std::string_view Filter, std::string_view Topic);
// whether + and # stand in it only where they may
bool MqttValidFilter(std::string_view Filter);

class MqttBroker
{
  public:
	// throws when the port can't be opened, or another program listens on it; 0 is any free one
	explicit MqttBroker(std::uint16_t Port);
	~MqttBroker();
	MqttBroker(MqttBroker const &) = delete;
	MqttBroker &operator=(MqttBroker const &) = delete;

	std::uint16_t Port() const;
	void Publish(std::vector<MqttValue> Values);
	// what came since the last call, in its order
	std::vector<MqttEvent> Take();

  private:
	struct State;
	std::unique_ptr<State> impl;
};

} // namespace hardware
