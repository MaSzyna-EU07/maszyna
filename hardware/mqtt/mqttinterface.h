/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "hardware/hardware_config.h"
#include "hardware/mqtt/mqttbroker.h"
#include "hardware/registry/hardware_symbol_registry.h"
#include "hardware/registry/state_registry.h"
#include "input/command.h"

// what the clients of the broker see of the simulator and do in it (docs/mqtt.md). on the thread of the simulation

namespace hardware
{

// turns the topics into the commands of the simulator, and its state into topics
class MqttControls
{
  public:
	void Handle(MqttEvent const &Event);
	// the values which changed since the last call, a new session (vehicle/session) before the others
	std::vector<MqttValue> Changes(state_snapshot const &Snapshot);
	// the answer to the request for topics which waits the longest, none without one. one at a time: that of all the topics is
	// long, and is made anew each time
	std::optional<MqttValue> Answer();
	// gives the train what the clients sent since the last call: of each lever the last value before each press of a button
	void Post();
	// all the clients are gone, and new ones know nothing
	void Reset();

  private:
	struct HeldCommand
	{
		user_command command{user_command::none};
		std::uint16_t recipient{0};
	};
	struct ClientState
	{
		std::vector<HeldCommand> held;
		std::uint32_t shown{0}; // the session in which its controller was without power, see mayDrive()
	};
	struct Order
	{
		user_command command{user_command::none};
		double value{0.0};
		int action{0};
		std::uint16_t recipient{0};
		bool button{false}; // pressed by it
		std::string place; // of one which gives power, the only cab it's for (TTrain::Place())
	};
	// the client which set a lever last, and in which train
	struct Hand
	{
		std::uint64_t client{0};
		std::uint16_t recipient{0};
	};

	// the client which set a controller to power last, or switched the cruise control on, and the vehicle whose one it is. not the number of the train: it stays the same as the
	// player goes to another vehicle
	struct Driver
	{
		std::uint64_t client{0};
		physics::Vehicle const *vehicle{nullptr}; // only compared
	};

	void drives(std::uint64_t Client, user_command Command);
	bool mayDrive(ClientState &Client, user_command Command, bool HasPower);
	void set(std::uint64_t Client, user_command Command, double Value, bool HasPower);
	void letGo(std::uint64_t Client, user_command Command);
	bool press(ClientState &Client, user_command Command, bool HasPower);
	void release(ClientState &Client, user_command Command);
	void noteSession(std::uint8_t Cab);
	void leave(std::uint64_t Client);
	// the topics which start so, with their values, in JSON
	std::string list(std::string_view Start) const;
	void ask(MqttEvent const &Event);
	void refuse(MqttEvent const &Event, std::string_view Reason);

	[[no_unique_address]] command_relay relay;
	std::map<std::uint64_t, ClientState> clients;
	std::map<user_command, Hand> hands; // on the levers
	std::vector<Order> orders; // not given yet
	std::map<std::string, symbol_value, std::less<>> known; // the values given last
	// the vehicle (only compared) and the cab the player is in, and how many times they changed
	std::optional<std::pair<TDynamicObject const *, std::uint8_t>> place;
	std::uint32_t session{0};
	std::vector<MqttEvent> requests; // for the topics
	std::set<std::string, std::less<>> refused; // the topics logged already
	std::map<user_command, Driver> drivers; // by what gives the power, see powerSource()
};

// the broker, open while the player drives
class MqttInterface
{
  public:
	explicit MqttInterface(mqtt_config const &Config) : port{static_cast<std::uint16_t>(Config.port)} {}

	// called once per frame of the drive. opens the port once there's a train: what a desk sends as it connects would be lost before
	void Update();
	// the player doesn't drive now: the clients are let go rather than left with nobody to hear them. the next Update() opens it again
	void Close();

  private:
	void open();

	std::uint16_t port;
	std::unique_ptr<MqttBroker> broker; // none when its port isn't open
	std::optional<std::chrono::steady_clock::time_point> failed; // to open it, the last time
	MqttControls controls;
	std::chrono::steady_clock::time_point published;
};

} // namespace hardware
