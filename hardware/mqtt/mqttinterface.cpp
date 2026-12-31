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

#include "audio/fmradio.h"
#include "hardware/registry/command_registry.h"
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
constexpr double interfaceVersion{1.0};

constexpr std::string_view commandPrefix{"command/"};
constexpr std::string_view sessionTopic{"vehicle/session"};
// these are SimRail's too
constexpr std::string_view listRequest{"request_topics"};
constexpr std::string_view listAnswer{"request_topics_response"};
// over it a button is pressed; SimRail lets one go with 0 or -1
constexpr float pressed{0.5f};

// a value is a byte of its kind, then a float of four bytes, the lowest first, or a text; the same in both directions, so that text or
// a value of another kind isn't taken for a number
constexpr char numberKind{0x01};
constexpr char textKind{0x02};
constexpr std::size_t numberSize{4};

std::string encoded(double const Value)
{
	// to a thousandth, or the noise under it would be sent over and over
	auto bits{std::bit_cast<std::uint32_t>(static_cast<float>(std::round(Value * 1000.0) / 1000.0 + 0.0))};
	std::string made(1, numberKind);
	for (std::size_t i{0}; i < numberSize; ++i)
	{
		made += static_cast<char>(bits % 256);
		bits /= 256;
	}
	return made;
}

std::string encoded(std::string_view const Text)
{
	return std::string(1, textKind).append(Text);
}

bool within(user_command const Command, user_command const First, user_command const Last)
{
	return Command >= First && Command <= Last;
}

// what a cab has, commands next to each other in user_command. a new command isn't offered until it's put here. left out are those of
// the simulator and the camera, and of the ones for a vehicle: the AI driver, the couplings, the pushing of the debug mode, and lightsset
// and etcsdmi, which take two values
struct Run
{
	user_command first;
	user_command last;
};
constexpr std::array offered{
    Run{user_command::jointcontrollerset, user_command::modernlightdimmerincrease}, Run{user_command::doortoggleleft, user_command::invertertoggle12},
    Run{user_command::wiperswitchincrease, user_command::wiper4reducerset},         Run{user_command::fmradiotoggle, user_command::gensetdisable},
    Run{user_command::emergencymotorstoggle, user_command::tempomatdisable},
};

// the aliases of the protocol v2 are left out: the ranges of the levers are given in topics here
bool isOffered(command_descriptor const &Command)
{
	return Command.command != user_command::none && Command.transform == command_transform::none &&
	       simulation::Commands_descriptions[static_cast<std::size_t>(Command.command)].target == command_target::vehicle &&
	       std::ranges::any_of(offered, [&Command](Run const &Part) { return within(Command.command, Part.first, Part.last); });
}

std::optional<float> decoded(std::string_view const Value)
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
	auto const number{std::bit_cast<float>(bits)};
	return std::isfinite(number) ? std::optional{number} : std::nullopt;
}

// the commands which set something to the value; the rest are pressed and let go
bool takesValue(command_descriptor const &Command)
{
	using enum user_command;
	constexpr std::array settings{fmradiovolumeset, fmradiotuneset, radiochannelset, radiovolumeset};
	return Command.continuous || within(Command.command, genericset0, genericset29) || within(Command.command, wiper1handleset, wiper4handleset) ||
	       within(Command.command, wiper1reducerset, wiper4reducerset) || std::ranges::find(settings, Command.command) != settings.end();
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

// what a command which takes a value can be given. the cab makes the nearest one of what is over it, so a wrong number would be full power
bool isInRange(user_command const Command, double const Value)
{
	using enum user_command;
	auto const isWithin = [Value](double const Least, double const Most) { return Value >= Least && Value <= Most; };
	auto const *controlled{simulation::Train != nullptr ? simulation::Train->Controlled() : nullptr};
	switch (Command)
	{
	case mastercontrollerset:
		return controlled != nullptr && isWithin(0.0, controlled->MainCtrlPosNo + (controlled->CoupledCtrl ? controlled->ScndCtrlPosNo() : 0));
	case secondcontrollerset:
		return controlled != nullptr && isWithin(0.0, controlled->ScndCtrlPosNo());
	case radiochannelset:
		return isWithin(1.0, 10.0);
	case fmradiotuneset:
		return isWithin(audio::EU07_FMRADIO_BANDSTART, audio::EU07_FMRADIO_BANDEND);
	default:
		return isWithin(0.0, 1.0);
	}
}

using Values = std::map<std::string, std::string, std::less<>>;

// where the driver's brake valve does what, for the feel of a lever with a motor
void addValvePositions(Values &Told, std::string const &Topic, TDriverHandle &Valve)
{
	constexpr std::array positions{std::pair{"charging", bh_FS}, std::pair{"running", bh_RP}, std::pair{"braking", bh_MB}, std::pair{"full", bh_FB}, std::pair{"emergency", bh_EB}};
	for (auto const &[name, function] : positions)
	{
		Told.try_emplace(Topic + name, encoded(Valve.GetPos(function)));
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
	auto const position{Lever.gauge->GetDesiredValue()};
	// these take the position itself; Parameter() adds to it, against what's cut off a fraction, and so comes over the 1 of the others
	auto const takesPosition{Lever.command == mastercontrollerset || Lever.command == secondcontrollerset};
	auto const topic{std::format("lever/{}/", isSet ? nameOf(Lever.command) : "reverser")};
	// of the copies of a lever on another desk the first one is enough
	Told.try_emplace(topic + "low", encoded(Lever.low));
	Told.try_emplace(topic + "high", encoded(Lever.high));
	Told.try_emplace(topic + "steps", encoded(Lever.steps ? 1.0 : 0.0));
	Told.try_emplace(topic + "position", encoded(position));
	if (isSet)
	{
		Told.try_emplace(topic + "value", encoded(takesPosition ? position : std::min(Lever.Parameter(position), 1.0)));
	}
	if (Lever.command == mastercontrollerset)
	{
		Told.try_emplace(topic + "nopower", encoded(Train.Controlled()->MainCtrlNoPowerPos()));
	}
	if (auto const emergency{emergencyPosition(Lever, Train)}; emergency.has_value())
	{
		Told.try_emplace(topic + "emergency", encoded(*emergency));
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
	if (Event.value.empty() && takesValue(*command))
	{
		letGo(Event.client, command->command);
		return;
	}
	auto const value{decoded(Event.value)};
	if (false == value.has_value() || (takesValue(*command) && false == isInRange(command->command, *value)))
	{
		refuse(Event, "the value isn't a number (the byte 0x01, then a float of four bytes), or is out of the range");
		return;
	}
	if (takesValue(*command))
	{
		if (false == mayDrive(clients[Event.client], command->command, *value))
		{
			refuse(Event, "after a connection or a change of the cab the controller has to be without power first");
			return;
		}
		drives(Event.client, command->command);
		set(Event.client, command->command, *value);
		return;
	}
	if (auto &client{clients[Event.client]}; *value > pressed)
	{
		if (false == press(client, command->command))
		{
			refuse(Event, "too many buttons at once");
			return;
		}
		drives(Event.client, command->command);
	}
	else
	{
		release(client, command->command);
	}
}

void MqttControls::drives(std::uint64_t const Client, user_command const Command)
{
	if (setsPower(Command) && simulation::Train != nullptr)
	{
		driver = Driver{.client = Client, .vehicle = simulation::Train->Controlled()};
	}
}

// a lever of the desk which stands at power as it's connected, or as the player comes to another cab, gives none before it was without it:
// the client may not know of either
bool MqttControls::mayDrive(ClientState &Client, user_command const Command, double const Value)
{
	if (false == setsPower(Command) || simulation::Train == nullptr)
	{
		return true;
	}
	noteSession(simulation::Train->get_state().cab);
	auto const isSecond{Command == user_command::secondcontrollerset};
	auto givesPower{Value > (isSecond ? 0.0 : 0.5)};
	if (Command == user_command::mastercontrollerset)
	{
		givesPower = Value >= simulation::Train->Controlled()->MainCtrlNoPowerPos() + 1.0;
	}
	if (false == givesPower && false == isSecond)
	{
		Client.shown = session;
	}
	return false == givesPower || Client.shown == session;
}

void MqttControls::set(std::uint64_t const Client, user_command const Command, double const Value)
{
	auto const recipient{currentTrain()};
	hands.insert_or_assign(Command, Hand{.client = Client, .recipient = recipient});
	std::erase_if(orders, [Command, recipient](Order const &Before) { return Before.command == Command && Before.recipient == recipient; });
	orders.emplace_back(Command, Value, GLFW_PRESS, recipient);
}

void MqttControls::letGo(std::uint64_t const Client, user_command const Command)
{
	if (auto const hand{hands.find(Command)}; hand != hands.end() && hand->second.client == Client)
	{
		orders.emplace_back(Command, 0.0, GLFW_RELEASE, hand->second.recipient);
		hands.erase(hand);
	}
}

void MqttControls::Post()
{
	for (auto const &order : std::exchange(orders, {}))
	{
		relay.post(order.command, order.value, 0.0, order.action, order.recipient);
	}
}

// false when too many wait already
bool MqttControls::press(ClientState &Client, user_command const Command)
{
	auto const recipient{currentTrain()};
	if (auto const held{std::ranges::find(Client.held, Command, &HeldCommand::command)}; held != Client.held.end() && held->recipient == recipient)
	{
		// the message came again, or the client says over and over what it holds: a switch isn't to go back by it
		return true;
	}
	if (std::ranges::count(orders, GLFW_PRESS, &Order::action) >= mostPresses)
	{
		return false;
	}
	// pressed anew in another vehicle, its release would never get to the one before
	release(Client, Command);
	Client.held.emplace_back(Command, recipient);
	orders.emplace_back(Command, 0.0, GLFW_PRESS, recipient);
	return true;
}

void MqttControls::release(ClientState &Client, user_command const Command)
{
	if (auto const held{std::ranges::find(Client.held, Command, &HeldCommand::command)}; held != Client.held.end())
	{
		orders.emplace_back(Command, 0.0, GLFW_RELEASE, held->recipient);
		Client.held.erase(held);
	}
}

void MqttControls::leave(std::uint64_t const Client)
{
	if (driver.has_value() && driver->client == Client)
	{
		// after what the client sent before, whenever the train comes to it. the vehicle the player has left took its power off by itself
		if (simulation::Train != nullptr && simulation::Train->Controlled() == driver->vehicle)
		{
			orders.emplace_back(user_command::controllerpoweroff, 0.0, GLFW_PRESS, currentTrain());
		}
		driver.reset();
	}
	std::erase_if(hands, [this, Client](auto const &Entry) {
		auto const &[command, hand]{Entry};
		if (hand.client == Client)
		{
			orders.emplace_back(command, 0.0, GLFW_RELEASE, hand.recipient);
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
		orders.emplace_back(held.command, 0.0, GLFW_RELEASE, held.recipient);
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
	return MqttValue{.topic = std::string{listAnswer}, .value = encoded(list(start == "all" ? std::string_view{} : start)), .client = request.client};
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
		if (value.front() == textKind)
		{
			topics.push_back({{"topic", topic}, {"type", "string"}, {"value", std::string_view{value}.substr(1)}});
		}
		else
		{
			topics.push_back({{"topic", topic}, {"type", "float"}, {"value", decoded(value).value_or(0.f)}});
		}
	}
	for (auto const &command : command_registry::instance().entries())
	{
		if (auto topic{std::string{commandPrefix} + command.name}; isOffered(command) && topic.starts_with(Start))
		{
			topics.push_back({{"topic", std::move(topic)}, {"type", "float"}, {"button", false == takesValue(command)}});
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
	values.try_emplace("interface/version", encoded(interfaceVersion));
	for (auto const &state : state_registry::instance().entries())
	{
		if (auto const value{state.getter(Snapshot)}; value.quality == value_quality::valid)
		{
			values.try_emplace("state/" + state.name, encoded(value.numeric));
		}
	}
	if (auto *train{simulation::Train}; train != nullptr && train->Controlled() != nullptr)
	{
		noteSession(Snapshot.train.cab);
		values.try_emplace(std::string{sessionTopic}, encoded(session));
		values.try_emplace("vehicle/name", encoded(train->name()));
		values.try_emplace("vehicle/type", encoded(train->Controlled()->TypeName));
		for (auto const &lever : train->Levers())
		{
			addLever(values, lever, *train);
		}
	}
	else
	{
		place.reset();
	}

	std::vector<MqttValue> changes;
	for (auto const &[topic, value] : values)
	{
		if (auto const before{known.find(topic)}; before == known.end() || before->second != value)
		{
			changes.emplace_back(topic, value);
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
