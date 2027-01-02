/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "hardware/mqtt/mqttinterface.h"

#include "hardware/registry/command_registry.h"
#include "hardware/registry/hardware_symbol_registry.h"
#include "physics/vehicle.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "vehicle/cablever.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <format>
#include <optional>
#include <system_error>
#include <utility>
#include <variant>

namespace hardware
{

namespace
{

using namespace std::chrono_literals;

// how often the values which changed are given
constexpr auto publishInterval{50ms};
// how often a port which couldn't be opened is tried
constexpr auto openInterval{5s};
// a client making topics up can't fill the log
constexpr std::size_t mostRefused{32};
constexpr std::ptrdiff_t mostRequests{8}; // of a client

// the presses which wait for the train at once
constexpr std::ptrdiff_t mostPresses{64};
// of the names and what they carry (interface/version)
constexpr std::int32_t interfaceVersion{1};

constexpr std::string_view commandPrefix{"command/"};
constexpr std::string_view statePrefix{"state/"};
constexpr std::string_view sessionTopic{"vehicle/session"};
// these are SimRail's too
constexpr std::string_view listRequest{"request_topics"};
constexpr std::string_view listAnswer{"request_topics_response"};
// over it a button is pressed; SimRail lets one go with 0 or -1
constexpr double pressed{0.5};

// a value is a byte of its kind, then what it carries, numbers the lowest byte first; the same in both directions, so that text or a value
// of another kind isn't taken for a number. in the order of the types of symbol_value
constexpr std::array<char, std::variant_size_v<symbol_value>> kinds{0x03, 0x04, 0x01, 0x02};
constexpr char numberKind{kinds[2]};
constexpr char textKind{kinds[3]};
constexpr std::size_t numberSize{4};

std::string bytesOf(std::uint32_t Bits)
{
	std::string made;
	for (std::size_t i{0}; i < numberSize; ++i)
	{
		made += static_cast<char>(Bits % 256);
		Bits /= 256;
	}
	return made;
}

std::string encoded(symbol_value const &Value)
{
	std::string made(1, kinds[Value.index()]);
	if (auto const *isOn{std::get_if<bool>(&Value)}; isOn != nullptr)
	{
		return made.append(1, *isOn ? '\x01' : '\0');
	}
	if (auto const *whole{std::get_if<std::int32_t>(&Value)}; whole != nullptr)
	{
		return made.append(bytesOf(static_cast<std::uint32_t>(*whole)));
	}
	if (auto const *number{std::get_if<float>(&Value)}; number != nullptr)
	{
		return made.append(bytesOf(std::bit_cast<std::uint32_t>(*number)));
	}
	return made.append(std::get<std::string>(Value));
}

// to a thousandth, or the noise under it would be sent over and over
float rounded(double const Value)
{
	return static_cast<float>(std::round(Value * 1000.0) / 1000.0 + 0.0);
}

// the value of a state as it's given here
symbol_value told(state_value const &Value)
{
	auto made{to_symbol_value(Value)};
	if (auto *number{std::get_if<float>(&made)}; number != nullptr)
	{
		*number = rounded(Value.numeric);
	}
	return made;
}

// the aliases of the protocol v2 are left out: the ranges of the levers are given in topics here
bool isOffered(command_descriptor const &Command)
{
	return Command.cab_control && Command.transform == command_transform::none;
}

// the number a command is sent
std::optional<symbol_value> decoded(std::string_view const Value)
{
	if (Value.size() != 1 + numberSize || Value.front() != numberKind)
	{
		return std::nullopt;
	}
	std::uint32_t bits{0};
	for (std::size_t i{numberSize}; i > 0; --i)
	{
		bits = bits * 256 + static_cast<std::uint8_t>(Value[i]);
	}
	return std::bit_cast<float>(bits);
}

// what request_topics gives of a topic beside its value
void describe(nlohmann::json &Topic, std::string_view const Type, std::string_view const Unit, value_range const &Range)
{
	Topic["type"] = Type;
	if (false == Unit.empty())
	{
		Topic["unit"] = Unit;
	}
	if (Range.minimum.has_value())
	{
		Topic["min"] = *Range.minimum;
	}
	if (Range.maximum.has_value())
	{
		Topic["max"] = *Range.maximum;
	}
}

std::string const &nameOf(user_command const Command)
{
	return simulation::Commands_descriptions[static_cast<std::size_t>(Command)].name;
}

// the train the commands go to now
std::uint16_t currentTrain()
{
	return simulation::Train != nullptr ? simulation::Train->id() : std::uint16_t{0};
}

bool setsPower(user_command const Command)
{
	using enum user_command;
	switch (Command)
	{
	case mastercontrollerset:
	case mastercontrollerincrease:
	case mastercontrollerincreasefast:
	case jointcontrollerset:
	case secondcontrollerset:
	case secondcontrollerincrease:
	case secondcontrollerincreasefast:
		return true;
	default:
		return false;
	}
}

// what the command gives power by: the main controller, the second one or the cruise control. each may be in the hands of another client
user_command powerSource(user_command const Command)
{
	using enum user_command;
	switch (Command)
	{
	case secondcontrollerset:
	case secondcontrollerincrease:
	case secondcontrollerincreasefast:
		return secondcontrollerset;
	case tempomattoggle:
		return tempomattoggle;
	default:
		return mastercontrollerset;
	}
}

// whether the command asks for power now, with the value for one which takes it
bool givesPower(user_command const Command, double const Value)
{
	using enum user_command;
	if (simulation::Train == nullptr)
	{
		return false;
	}
	auto const &controlled{*simulation::Train->Controlled()};
	auto const firstPower{controlled.MainCtrlNoPowerPos() + 1.0};
	switch (Command)
	{
	case mastercontrollerset:
		return Value >= firstPower;
	case jointcontrollerset:
		// the position OnCommand_jointcontrollerset() makes of it: the value of the position 0 is a little over 0.5
		return (Value * 2.0 - 1.0) * (controlled.MainCtrlPosNo + (controlled.CoupledCtrl ? controlled.ScndCtrlPosNo() : 0)) >= firstPower;
	case secondcontrollerset:
		return Value >= 1.0;
	case tempomattoggle:
		return controlled.SpeedCtrl() && false == controlled.IsSpeedCtrlEngaged();
	default:
		return setsPower(Command);
	}
}

using Values = std::map<std::string, symbol_value, std::less<>>;

// where the driver's brake valve does what, for the feel of a lever with a motor
void addValvePositions(Values &Told, std::string const &Topic, TDriverHandle &Valve)
{
	constexpr std::array positions{std::pair{"charging", bh_FS}, std::pair{"running", bh_RP}, std::pair{"braking", bh_MB}, std::pair{"full", bh_FB}, std::pair{"emergency", bh_EB}};
	for (auto const &[name, function] : positions)
	{
		Told.try_emplace(Topic + name, rounded(Valve.GetPos(function)));
	}
}

// the position of a controller which is the emergency brake, where it has one
std::optional<double> emergencyPosition(cab_lever const &Lever, TTrain const &Train)
{
	using enum user_command;
	auto const &controlled{*Train.Controlled()};
	auto const &occupied{*Train.Occupied()};
	if (Lever.command == mastercontrollerset && controlled.EIMCtrlEmergencyPositions() + controlled.UniCtrlEmergencyPositions() > 0)
	{
		return 0.0;
	}
	// the end of the independent brake (UpdateEmergencyValve()), which the joint controller moves below 0
	if (Lever.command == jointcontrollerset && occupied.EIMCtrlEmergency() && false == controlled.brakes.electrodynamic.splitFromPneumatic)
	{
		return Lever.low;
	}
	if (Lever.command == independentbrakeset && occupied.EIMCtrlEmergency())
	{
		return Lever.high;
	}
	return std::nullopt;
}

void addLever(Values &Told, cab_lever const &Lever, TTrain const &Train)
{
	using enum user_command;
	auto const isSet{Lever.command != none};
	auto const position{rounded(Lever.gauge->GetDesiredValue())};
	// these take the position itself; Parameter() adds to it, against what's cut off a fraction, and so comes over the 1 of the others
	auto const takesPosition{Lever.command == mastercontrollerset || Lever.command == secondcontrollerset};
	auto const topic{std::format("lever/{}/", isSet ? nameOf(Lever.command) : "reverser")};
	// of the copies of a lever on another desk the first one is enough
	Told.try_emplace(topic + "low", rounded(Lever.low));
	Told.try_emplace(topic + "high", rounded(Lever.high));
	Told.try_emplace(topic + "steps", Lever.steps);
	Told.try_emplace(topic + "position", position);
	if (isSet)
	{
		// not rounded: the cab cuts the fraction of the position off, so a little less would be the position before
		Told.try_emplace(topic + "value", takesPosition ? position : static_cast<float>(std::min(Lever.Parameter(position), 1.0)));
	}
	if (Lever.command == mastercontrollerset)
	{
		Told.try_emplace(topic + "nopower", rounded(Train.Controlled()->MainCtrlNoPowerPos()));
	}
	if (auto const emergency{emergencyPosition(Lever, Train)}; emergency.has_value())
	{
		Told.try_emplace(topic + "emergency", rounded(*emergency));
	}
	if (Lever.command == trainbrakeset && Train.Occupied()->brakes.driverValve != nullptr)
	{
		addValvePositions(Told, topic, *Train.Occupied()->brakes.driverValve);
	}
}

} // namespace

void MqttControls::Handle(MqttEvent const &Event)
{
	if (Event.closed)
	{
		leave(Event.client);
		return;
	}
	std::string_view const topic{Event.topic};
	if (topic == listRequest)
	{
		ask(Event);
		return;
	}
	auto const *command{topic.starts_with(commandPrefix) ? command_registry::instance().find(topic.substr(commandPrefix.size())) : nullptr};
	if (command == nullptr || false == isOffered(*command))
	{
		refuse(Event, "there's no such command");
		return;
	}
	if (Event.value.empty() && command->continuous)
	{
		letGo(Event.client, command->command);
		return;
	}
	auto const sent{decoded(Event.value)};
	auto const value{sent.has_value() ? command_parameter(*command, *sent) : std::nullopt};
	if (false == value.has_value())
	{
		refuse(Event, "the value isn't a number (the byte 0x01, then a float of four bytes), or is out of the range");
		return;
	}
	if (command->continuous)
	{
		auto const hasPower{givesPower(command->command, *value)};
		if (false == mayDrive(clients[Event.client], command->command, hasPower))
		{
			refuse(Event, "after a connection or a change of the cab the controller has to be without power first");
			return;
		}
		if (hasPower)
		{
			drives(Event.client, command->command);
		}
		set(Event.client, command->command, *value, hasPower);
		return;
	}
	if (auto &client{clients[Event.client]}; *value > pressed)
	{
		auto const hasPower{givesPower(command->command, 0.0)};
		if (false == press(client, command->command, hasPower))
		{
			refuse(Event, "too many buttons at once");
			return;
		}
		if (hasPower)
		{
			drives(Event.client, command->command);
		}
	}
	else
	{
		release(client, command->command);
	}
}

// not for a value without power: a client which gives none doesn't take over from the one whose power it is
void MqttControls::drives(std::uint64_t const Client, user_command const Command)
{
	drivers.insert_or_assign(powerSource(Command), Driver{.client = Client, .vehicle = simulation::Train->Controlled()});
}

// a lever of the desk which stands at power as it's connected, or as the player comes to another cab, gives none before it was without it:
// the client may not know of either
bool MqttControls::mayDrive(ClientState &Client, user_command const Command, bool const HasPower)
{
	if (false == setsPower(Command) || simulation::Train == nullptr)
	{
		return true;
	}
	noteSession(simulation::Train->get_state().cab);
	if (false == HasPower && Command != user_command::secondcontrollerset)
	{
		Client.shown = session;
	}
	return false == HasPower || Client.shown == session;
}

void MqttControls::set(std::uint64_t const Client, user_command const Command, double const Value, bool const HasPower)
{
	auto const recipient{currentTrain()};
	hands.insert_or_assign(Command, Hand{.client = Client, .recipient = recipient});
	// only the ones after the last button: it may need the lever where it was as it was pressed (the reverser the controller at zero)
	auto const afterButton{std::ranges::find(orders.rbegin(), orders.rend(), true, &Order::button).base()};
	auto const replaced{std::ranges::remove_if(afterButton, orders.end(), [Command, recipient](Order const &Before) { return Before.command == Command && Before.recipient == recipient; })};
	orders.erase(replaced.begin(), replaced.end());
	orders.push_back({.command = Command, .value = Value, .action = GLFW_PRESS, .recipient = recipient, .place = HasPower ? simulation::Train->Place() : std::string{}});
}

void MqttControls::letGo(std::uint64_t const Client, user_command const Command)
{
	if (auto const hand{hands.find(Command)}; hand != hands.end() && hand->second.client == Client)
	{
		orders.push_back({.command = Command, .action = GLFW_RELEASE, .recipient = hand->second.recipient});
		hands.erase(hand);
	}
}

void MqttControls::Post()
{
	for (auto const &order : std::exchange(orders, {}))
	{
		relay.post(order.command, order.value, 0.0, order.action, order.recipient, glm::vec3{0.f}, &order.place);
	}
}

// false when too many wait already
bool MqttControls::press(ClientState &Client, user_command const Command, bool const HasPower)
{
	auto const recipient{currentTrain()};
	if (auto const held{std::ranges::find(Client.held, Command, &HeldCommand::command)}; held != Client.held.end() && held->recipient == recipient)
	{
		// the message came again, or the client says over and over what it holds: a switch isn't to go back by it
		return true;
	}
	if (std::ranges::count(orders, true, &Order::button) >= mostPresses)
	{
		return false;
	}
	// pressed anew in another vehicle, its release would never get to the one before
	release(Client, Command);
	Client.held.emplace_back(Command, recipient);
	orders.push_back({.command = Command, .action = GLFW_PRESS, .recipient = recipient, .button = true, .place = HasPower ? simulation::Train->Place() : std::string{}});
	return true;
}

void MqttControls::release(ClientState &Client, user_command const Command)
{
	if (auto const held{std::ranges::find(Client.held, Command, &HeldCommand::command)}; held != Client.held.end())
	{
		orders.push_back({.command = Command, .action = GLFW_RELEASE, .recipient = held->recipient});
		Client.held.erase(held);
	}
}

void MqttControls::leave(std::uint64_t const Client)
{
	// after what the client sent before, whenever the train comes to it. the vehicle the player has left took its power off by itself
	auto const *controlled{simulation::Train != nullptr ? simulation::Train->Controlled() : nullptr};
	auto const drove = [Client](auto const &Entry) { return Entry.second.client == Client; };
	if (std::ranges::any_of(drivers, [controlled, &drove](auto const &Entry) { return drove(Entry) && Entry.second.vehicle == controlled; }))
	{
		orders.push_back({.command = user_command::controllerpoweroff, .action = GLFW_PRESS, .recipient = currentTrain()});
	}
	std::erase_if(drivers, drove);
	std::erase_if(hands, [this, Client](auto const &Entry) {
		auto const &[command, hand]{Entry};
		if (hand.client == Client)
		{
			orders.push_back({.command = command, .action = GLFW_RELEASE, .recipient = hand.recipient});
		}
		return hand.client == Client;
	});
	std::erase_if(requests, [Client](MqttEvent const &Request) { return Request.client == Client; });
	auto const left{clients.find(Client)};
	if (left == clients.end())
	{
		return;
	}
	for (auto const &held : left->second.held)
	{
		orders.push_back({.command = held.command, .action = GLFW_RELEASE, .recipient = held.recipient});
	}
	clients.erase(left);
}

void MqttControls::Reset()
{
	while (false == clients.empty())
	{
		leave(clients.begin()->first);
	}
	Post();
	requests.clear();
	known.clear();
}

void MqttControls::ask(MqttEvent const &Event)
{
	if (false == Event.value.starts_with(textKind))
	{
		refuse(Event, "the request isn't a text (the byte 0x02, then UTF-8)");
		return;
	}
	auto const isSame = [&Event](MqttEvent const &Request) { return Request.client == Event.client && Request.value == Event.value; };
	// the same one asked for again gets one answer, and those over the limit none
	if (std::ranges::count(requests, Event.client, &MqttEvent::client) < mostRequests && std::ranges::none_of(requests, isSame))
	{
		requests.push_back(Event);
	}
}

std::optional<MqttValue> MqttControls::Answer()
{
	if (requests.empty())
	{
		return std::nullopt;
	}
	auto const request{std::move(requests.front())};
	requests.erase(requests.begin());
	auto const start{std::string_view{request.value}.substr(1)};
	return MqttValue{.topic = std::string{listAnswer}, .value = encoded(symbol_value{list(start == "all" ? std::string_view{} : start)}), .client = request.client};
}

std::string MqttControls::list(std::string_view const Start) const
{
	auto topics = nlohmann::json::array(); // not braces: they would make a list of it with gcc
	for (auto const &[topic, value] : known)
	{
		if (false == topic.starts_with(Start))
		{
			continue;
		}
		nlohmann::json entry{{"topic", topic}, {"direction", "from"}};
		auto const *state{topic.starts_with(statePrefix) ? state_registry::instance().find(std::string_view{topic}.substr(statePrefix.size())) : nullptr};
		describe(entry, type_name(value), state != nullptr ? state->unit : std::string_view{}, state != nullptr ? value_range{state->minimum, state->maximum} : value_range{});
		std::visit([&entry](auto const &Value) { entry["value"] = Value; }, value);
		topics.push_back(std::move(entry));
	}
	for (auto const &command : command_registry::instance().entries())
	{
		if (auto topic{std::string{commandPrefix} + command.name}; isOffered(command) && topic.starts_with(Start))
		{
			nlohmann::json entry{{"topic", std::move(topic)}, {"direction", "to"}, {"button", false == command.continuous}};
			describe(entry, type_name(command.parameter_type), {}, command_range(command));
			topics.push_back(std::move(entry));
		}
	}
	// a name in another encoding than UTF-8 doesn't end the simulator
	return topics.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
}

void MqttControls::refuse(MqttEvent const &Event, std::string_view const Reason)
{
	if (refused.size() < mostRefused && refused.insert(Event.topic).second)
	{
		auto topic{Event.topic.substr(0, 64)};
		// a new line in it can't pass for one of the log
		std::ranges::replace_if(topic, [](char const Sign) { return static_cast<unsigned char>(Sign) < ' '; }, '?');
		WriteLog(std::format("mqtt: what was sent to {} is left out: {}", topic, Reason));
	}
}

void MqttControls::noteSession(std::uint8_t const Cab)
{
	if (std::pair const now{static_cast<TDynamicObject const *>(simulation::Train->Dynamic()), Cab}; place != now)
	{
		place = now;
		++session;
	}
}

std::vector<MqttValue> MqttControls::Changes(state_snapshot const &Snapshot)
{
	Values values;
	values.try_emplace("interface/version", interfaceVersion);
	for (auto const &state : state_registry::instance().entries())
	{
		if (auto const value{state.getter(Snapshot)}; value.quality == value_quality::valid)
		{
			values.try_emplace(std::string{statePrefix} + state.name, told(value));
		}
	}
	if (auto *train{simulation::Train}; train != nullptr && train->Controlled() != nullptr)
	{
		noteSession(Snapshot.train.cab);
		values.try_emplace(std::string{sessionTopic}, static_cast<std::int32_t>(session));
		values.try_emplace("vehicle/name", train->name());
		values.try_emplace("vehicle/type", train->Controlled()->TypeName);
		for (auto const &lever : train->Levers())
		{
			addLever(values, lever, *train);
		}
	}
	else
	{
		place.reset();
	}

	// one which isn't a number is never the same as before, and would be sent over and over
	std::erase_if(values, [](auto const &Entry) {
		auto const *number{std::get_if<float>(&Entry.second)};
		return number != nullptr && false == std::isfinite(*number);
	});

	std::vector<MqttValue> changes;
	for (auto const &[topic, value] : values)
	{
		if (auto const before{known.find(topic)}; before == known.end() || before->second != value)
		{
			changes.emplace_back(topic, encoded(value));
		}
	}
	// what isn't there any more, of the vehicle left for example
	for (auto const &[topic, value] : known)
	{
		if (false == values.contains(topic))
		{
			changes.emplace_back(topic, std::string{});
		}
	}
	known = std::move(values);
	// a client has to know that it's another cab before it hears of its levers
	std::ranges::stable_partition(changes, [](MqttValue const &Value) { return Value.topic == sessionTopic; });
	return changes;
}

void MqttInterface::open()
{
	auto const now{std::chrono::steady_clock::now()};
	if (simulation::Train == nullptr || (failed.has_value() && now - *failed < openInterval))
	{
		return;
	}
	try
	{
		broker = std::make_unique<MqttBroker>(port);
		failed.reset();
		WriteLog(std::format("mqtt: listening on 127.0.0.1:{}", broker->Port()));
	}
	catch (std::system_error const &error)
	{
		if (false == failed.has_value())
		{
			ErrorLog(std::format("mqtt: port {} can't be opened, another program may use it (mqtt.port in eu07.ini sets another one): {}", port, error.what()));
		}
		failed = now;
	}
}

void MqttInterface::Close()
{
	broker.reset();
	controls.Reset();
}

void MqttInterface::Update()
{
	if (broker == nullptr)
	{
		open();
	}
	if (broker == nullptr)
	{
		return;
	}
	for (auto const &event : broker->Take())
	{
		controls.Handle(event);
	}
	auto const now{std::chrono::steady_clock::now()};
	// in a pause the train takes no commands: they wait here, where only the last value of a lever does
	if (Timer::GetDeltaTime() > 0.0)
	{
		controls.Post();
	}
	if (auto answer{controls.Answer()}; answer.has_value())
	{
		broker->Publish({*std::move(answer)});
	}
	if (now - published < publishInterval)
	{
		return;
	}
	published = now;
	state_snapshot snapshot;
	state_registry::capture(snapshot);
	if (auto changes{controls.Changes(snapshot)}; false == changes.empty())
	{
		broker->Publish(std::move(changes));
	}
}

} // namespace hardware
