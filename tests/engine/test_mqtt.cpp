// the mqtt interface (hardware/mqtt/): the broker with clients at the bytes of the protocol, and what the simulator does with their
// messages

#include "stdafx.h"
#include "doctest.h"

#ifdef WITH_HARDWARE_PROTOCOL_V2

#include "engine.h"
#include "fake_cab.h"

#include "hardware/mqtt/mqttbroker.h"
#include "hardware/mqtt/mqttinterface.h"
#include "hardware/registry/command_registry.h"
#include "simulation/simulation.h"
#include "vehicle/cablever.h"

#include <asio.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <format>
#include <iterator>
#include <limits>
#include <memory>
#include <ranges>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

namespace
{

using hardware::MqttBroker;
using hardware::MqttControls;
using hardware::MqttEvent;
using hardware::MqttValue;
using namespace std::chrono_literals;
using namespace std::string_literals;

// the levers of the cab, given by TTrain::Levers()
std::vector<cab_lever> &levers()
{
	static std::vector<cab_lever> made;
	return made;
}

std::string packet(char const Type, std::string const &Body)
{
	REQUIRE(Body.size() < 128);
	return Type + (static_cast<char>(Body.size()) + Body);
}

std::string field(std::string const &Text)
{
	return '\0' + (static_cast<char>(Text.size()) + Text);
}

// the greeting of a client, silent for as long as it likes, with a session of its own
std::string greeting(std::string const &Name, char const Level = 4, char const KeepAlive = 0)
{
	return packet('\x10', field("MQTT") + Level + '\x02' + '\0' + KeepAlive + (Level == 5 ? "\0"s : ""s) + field(Name));
}

std::string const welcome{"\x20\x02\0\0", 4};

class Peer
{
  public:
	explicit Peer(MqttBroker const &Broker) { socket.connect({asio::ip::address_v4::loopback(), Broker.Port()}); }
	Peer(MqttBroker const &Broker, std::string const &Name) : Peer{Broker}
	{
		send(greeting(Name));
		CHECK(receive(4) == welcome);
	}

	void send(std::string const &Data) { asio::write(socket, asio::buffer(Data)); }
	// so many bytes, or fewer when the broker ends the connection
	std::string receive(std::size_t const Count)
	{
		std::string data(Count, '\0');
		asio::error_code ended;
		data.resize(asio::read(socket, asio::buffer(data), ended));
		return data;
	}
	bool ended() { return receive(1).empty(); }

	asio::io_context context;
	asio::ip::tcp::socket socket{context};
};

std::vector<MqttEvent> waitFor(MqttBroker &Broker, std::size_t const Count)
{
	std::vector<MqttEvent> events;
	auto const until{std::chrono::steady_clock::now() + 5s};
	while (events.size() < Count && std::chrono::steady_clock::now() < until)
	{
		std::ranges::move(Broker.Take(), std::back_inserter(events));
		std::this_thread::sleep_for(1ms);
	}
	return events;
}

// a number as a client sends it
std::string sent(float const Value)
{
	std::string data(sizeof(Value), '\0');
	std::memcpy(data.data(), &Value, sizeof(Value));
	return '\x01' + data;
}

// and as it's told one, a whole number and whether something is on
std::string told(float const Value)
{
	return sent(Value);
}
std::string told(int const Value)
{
	std::string data{'\x04'};
	for (int shift = 0; shift < 32; shift += 8)
	{
		data += static_cast<char>(static_cast<unsigned int>(Value) >> shift & 0xFFu);
	}
	return data;
}
std::string told(bool const Value)
{
	return {'\x03', Value ? '\x01' : '\0'};
}

class CabWithDesk
{
  public:
	CabWithDesk()
	{
		test::trainState() = {};
		test::takeJournal();
	}
	~CabWithDesk()
	{
		test::trainState() = {};
		test::trainId() = id;
		levers().clear();
		test::takeJournal();
	}
	CabWithDesk(CabWithDesk const &) = delete;
	CabWithDesk &operator=(CabWithDesk const &) = delete;

	// what the train is given for it at the next frame
	std::string send(std::string const &Topic, std::string const &Value, std::uint64_t const Client = 1)
	{
		sendInPause(Topic, Value, Client);
		return frame();
	}
	void sendInPause(std::string const &Topic, std::string const &Value, std::uint64_t const Client = 1) { controls.Handle({.client = Client, .topic = Topic, .value = Value}); }
	std::string leave(std::uint64_t const Client = 1)
	{
		controls.Handle({.client = Client, .closed = true});
		return frame();
	}
	std::string frame()
	{
		controls.Post();
		return test::takeJournal();
	}
	// a client shows the controller without power and takes it to the position
	std::string drive(float const Position, std::uint64_t const Client = 1)
	{
		send("command/mastercontrollerset", sent(0.f), Client);
		return send("command/mastercontrollerset", sent(Position), Client);
	}
	std::string place() const { return simulation::Train->Place(); }
	std::vector<MqttValue> changes()
	{
		hardware::state_snapshot snapshot;
		hardware::state_registry::capture(snapshot);
		return controls.Changes(snapshot);
	}
	// the value of the topic among the changes, "-" when it isn't there
	static std::string of(std::vector<MqttValue> const &Changes, std::string_view const Topic)
	{
		auto const found{std::ranges::find(Changes, Topic, &MqttValue::topic)};
		return found == Changes.end() ? "-" : found->value;
	}

	std::uint16_t id{test::trainId()};
	test::Cab cab{"Cntrl. BrakeSystem=Pneumatic MCPN=10 SCPN=5\n"};
	MqttControls controls;
};

} // namespace

std::vector<cab_lever> TTrain::Levers() const
{
	return levers();
}

TEST_CASE("mqtt filters")
{
	using hardware::MqttMatches;
	CHECK(MqttMatches("state/velocity", "state/velocity"));
	CHECK_FALSE(MqttMatches("state/velocity", "state/velocity/x"));
	CHECK_FALSE(MqttMatches("state/velocity/x", "state/velocity"));
	CHECK(MqttMatches("#", "state/velocity"));
	CHECK(MqttMatches("state/#", "state/velocity"));
	CHECK(MqttMatches("state/#", "state"));
	CHECK_FALSE(MqttMatches("state/#", "lever/velocity"));
	CHECK(MqttMatches("lever/+/low", "lever/trainbrakeset/low"));
	CHECK_FALSE(MqttMatches("lever/+", "lever/trainbrakeset/low"));

	using hardware::MqttValidFilter;
	for (auto const *filter : {"#", "+", "a/+/b", "a/#", "/", "a"})
	{
		CAPTURE(filter);
		CHECK(MqttValidFilter(filter));
	}
	for (auto const *filter : {"", "a/#/b", "a#", "a/b+", "+a", "$share/x/a"})
	{
		CAPTURE(filter);
		CHECK_FALSE(MqttValidFilter(filter));
	}
}

TEST_CASE("mqtt broker: a client of MQTT 3.1.1 is told what it subscribed to and heard")
{
	MqttBroker broker{0};
	broker.Publish({{"state/shp", "one"}, {"state/velocity", "87"}, {"lever/x", "1"}});
	Peer desk{broker, "desk"};

	desk.send(packet('\x82', "\0\x07"s + field("state/+") + '\x01' + field("a#") + '\0'));
	CHECK(desk.receive(6) == "\x90\x04\0\x07\0\x80"s);
	// what is there already comes at once, marked as kept
	CHECK(desk.receive(16) == packet('\x31', field("state/shp") + "one"));
	CHECK(desk.receive(20) == packet('\x31', field("state/velocity") + "87"));

	// one for a client only isn't kept
	broker.Publish({{"lever/x", "2"}, {"state/velocity", "88"}, {"state/shp", ""}, {.topic = "state/now", .value = "3", .client = 1}});
	CHECK(desk.receive(20) == packet('\x30', field("state/velocity") + "88"));
	CHECK(desk.receive(13) == packet('\x30', field("state/shp")));
	CHECK(desk.receive(14) == packet('\x30', field("state/now") + "3"));
	Peer late{broker, "late"};
	late.send(packet('\x82', "\0\x01"s + field("state/+") + '\0') + "\xC0\0"s);
	CHECK(late.receive(5 + 20 + 2) == "\x90\x03\0\x01\0"s + packet('\x31', field("state/velocity") + "88") + "\xD0\0"s);
	late.send("\xE0\0"s);
	CHECK(late.ended());
	CHECK(waitFor(broker, 1).size() == 1);

	desk.send(packet('\xA2', "\0\x08"s + field("state/+")) + "\xC0\0"s);
	CHECK(desk.receive(6) == "\xB0\x02\0\x08\xD0\0"s);

	// with each quality, the last one sent twice as after a lost answer
	desk.send(packet('\x30', field("command/a") + "0") + packet('\x32', field("command/b") + "\0\x01"s + "1"));
	desk.send(packet('\x34', field("command/c") + "\0\x02"s + "2") + packet('\x3C', field("command/c") + "\0\x02"s + "2") + "\x62\x02\0\x02"s);
	CHECK(desk.receive(16) == "\x40\x02\0\x01\x50\x02\0\x02\x50\x02\0\x02\x70\x02\0\x02"s);
	auto const events{waitFor(broker, 3)};
	REQUIRE(events.size() == 3);
	CHECK(events[0].topic == "command/a");
	CHECK(events[0].value == "0");
	CHECK(events[1].value == "1");
	CHECK(events[2].value == "2");

	desk.send("\xE0\0"s);
	CHECK(desk.ended());
	auto const farewell{waitFor(broker, 1)};
	REQUIRE(farewell.size() == 1);
	CHECK(farewell.front().closed);
	CHECK(farewell.front().client == events[0].client);
}

TEST_CASE("mqtt broker: a client of MQTT 5")
{
	MqttBroker broker{0};
	broker.Publish({{"a", "1"}});
	Peer desk{broker};
	desk.send(greeting("", 5));
	// the session ends with the connection, no shared subscriptions nor identifiers of them, the longest packet, and a name for one without it
	CHECK(desk.receive(31) == packet('\x20', "\0\0\x1A\x11\0\0\0\0\x2A\0\x29\0\x27\0\0\x40\0\x12"s + field("maszyna-1")));

	// the values kept are wanted, then not
	desk.send(packet('\x82', "\0\x01\0"s + field("a") + '\x01'));
	CHECK(desk.receive(6) == "\x90\x04\0\x01\0\0"s);
	CHECK(desk.receive(7) == packet('\x31', field("a") + '\0' + "1"));
	desk.send(packet('\x82', "\0\x02\0"s + field("a") + '\x20'));
	CHECK(desk.receive(6) == "\x90\x04\0\x02\0\0"s);
	broker.Publish({{"a", "2"}});
	CHECK(desk.receive(7) == packet('\x30', field("a") + '\0' + "2"));

	// a message with a property, the format of its payload
	desk.send(packet('\x30', field("command/a") + "\x02\x01\0"s + "5"));
	auto const events{waitFor(broker, 1)};
	REQUIRE(events.size() == 1);
	CHECK(events.front().value == "5");

	desk.send(packet('\xA2', "\0\x03\0"s + field("a") + field("b")));
	CHECK(desk.receive(7) == "\xB0\x05\0\x03\0\0\x11"s);
}

TEST_CASE("mqtt broker: what isn't MQTT ends the connection, and only that one")
{
	MqttBroker broker{0};
	Peer good{broker, "good"};
	std::array const wrong{
	    "GET / HTTP/1.1\r\n"s,                                                          // a web page
	    "\x30\x03\0\x01x"s,                                                             // a message before the greeting
	    "\x10\xFF\xFF\xFF\xFF\x01"s,                                                    // a length of five bytes
	    "\x10\xFF\xFF\xFF\x7F"s,                                                        // 256 MB
	    packet('\x10', field("MQTT") + "\x04\x02\0\0\0\x09x"s),                         // a name longer than the packet
	    packet('\x10', field("HTTP") + "\x04\x02\0\0"s + field("x")),                   // another protocol
	    greeting("x") + greeting("x"),                                                  // two greetings
	    greeting("x") + "\x36\x03\0\x01x"s,                                             // quality 3
	    greeting("x") + packet('\x30', field("a/#")),                                   // a message to a filter
	    greeting("x") + packet('\x82', "\0\x01"s),                                      // a subscription to nothing
	    greeting("x") + packet('\x80', "\0\x01"s + field("a") + '\0'),                  // wrong flags
	    greeting("x") + "\x90\0"s,                                                      // what only a broker sends
	};
	for (auto const &data : wrong)
	{
		CAPTURE(data);
		Peer bad{broker};
		bad.send(data);
		CHECK(bad.receive(64) == (data.starts_with(greeting("x")) ? welcome : ""s));
	}
	// another version is refused by its number, and one with no name and a session to keep
	Peer old{broker};
	old.send(greeting("x", 3));
	CHECK(old.receive(64) == "\x20\x02\0\x01"s);
	Peer nameless{broker};
	nameless.send(packet('\x10', field("MQTT") + "\x04\0\0\0"s + field("")));
	CHECK(nameless.receive(64) == "\x20\x02\0\x02"s);

	good.send("\xC0\0"s);
	CHECK(good.receive(2) == "\xD0\0"s);
}

TEST_CASE("mqtt broker: a silent client is given up, and one connecting anew takes its own place")
{
	MqttBroker broker{0};
	Peer silent{broker};
	silent.send(greeting("silent", 4, 1));
	CHECK(silent.receive(4) == welcome);
	auto const start{std::chrono::steady_clock::now()};
	CHECK(silent.ended());
	auto const waited{std::chrono::steady_clock::now() - start};
	CHECK(waited > 1s);
	CHECK(waited < 4s);

	Peer first{broker, "desk"};
	Peer again{broker, "desk"};
	CHECK(first.ended());
	again.send("\xC0\0"s);
	CHECK(again.receive(2) == "\xD0\0"s);
	CHECK(waitFor(broker, 2).size() == 2);
}

TEST_CASE("mqtt broker: a packet in pieces")
{
	MqttBroker broker{0};
	Peer desk{broker};
	for (auto const byte : greeting("slow") + packet('\x30', field("command/a") + "12"))
	{
		desk.send(std::string(1, byte));
	}
	auto const events{waitFor(broker, 1)};
	REQUIRE(events.size() == 1);
	CHECK(events.front().value == "12");
}

TEST_CASE("mqtt broker: a port in use")
{
	MqttBroker const broker{0};
	CHECK_THROWS_AS(MqttBroker{broker.Port()}, std::system_error);

	// another broker on all the addresses: its clients on this machine would come to this one
	asio::io_context context;
	asio::ip::tcp::acceptor const everywhere{context, {asio::ip::address_v4::any(), 0}, false};
	CHECK_THROWS_AS(MqttBroker{everywhere.local_endpoint().port()}, std::system_error);
}

TEST_CASE("mqtt broker: what the connections of a client gone wrong leave doesn't add up")
{
	MqttBroker const broker{0};
	Peer good{broker, "good"};
	std::string many{greeting("loud")};
	for (int i = 0; i < 10000; ++i)
	{
		many += packet('\x30', field("command/a") + "1234");
	}
	auto const isTaken = [&broker, &many](int) {
		Peer loud{broker};
		asio::error_code ignored;
		asio::write(loud.socket, asio::buffer(many), ignored);
		return loud.receive(4) == welcome;
	};
	CHECK_FALSE(std::ranges::all_of(std::views::iota(0, 200), isTaken));
	good.send("\xC0\0"s);
	CHECK(good.receive(2) == "\xD0\0"s);
}

TEST_CASE("mqtt broker: a client gone wrong ends its own connection only")
{
	MqttBroker broker{0};
	Peer good{broker, "good"};
	// messages nobody takes
	Peer loud{broker, "loud"};
	auto const message{packet('\x30', field("command/a") + "1234")};
	std::string many;
	for (int i = 0; i < 10000; ++i)
	{
		many += message;
	}
	asio::error_code ignored;
	asio::write(loud.socket, asio::buffer(many), ignored);
	CHECK(loud.ended());
	good.send(message + "\xC0\0"s);
	CHECK(good.receive(2) == "\xD0\0"s);
	auto events{broker.Take()};
	CHECK(events.size() > 1000);
	CHECK(events.size() < 5000);
	CHECK(events.back().client == 1);
	CHECK(events.back().topic == "command/a");
	// and once they are taken there's room again
	good.send(message);
	CHECK(waitFor(broker, 1).size() == 1);

	// what's sent isn't read
	broker.Publish({{"long", std::string(10000, 'x')}});
	Peer deaf{broker, "deaf"};
	auto const request{packet('\x82', "\0\x01"s + field("#") + '\0')};
	std::string requests;
	for (int i = 0; i < 2000; ++i)
	{
		requests += request;
	}
	asio::write(deaf.socket, asio::buffer(requests), ignored);
	events = waitFor(broker, 1);
	REQUIRE(events.size() == 1);
	CHECK(events.front().closed);
	good.send("\xC0\0"s);
	CHECK(good.receive(2) == "\xD0\0"s);
}

TEST_CASE("mqtt commands")
{
	CabWithDesk desk;
	CHECK(desk.send("command/trainbrakeset", sent(0.25f)) == std::format("  trainbrakeset 0.25 0 action 1 to {}\n", desk.id));
	CHECK(desk.drive(7.f) == std::format("  mastercontrollerset 7 0 action 1 to {} in {}\n", desk.id, desk.place()));
	CHECK(desk.send("command/genericset3", sent(0.5f)) == std::format("  genericset3 0.5 0 action 1 to {}\n", desk.id));

	// a button is held in the train it was pressed in, and let go once; SimRail's desks send -1 for that
	test::trainId() = 5;
	CHECK(desk.send("command/hornlowactivate", sent(1.f)) == "  hornlowactivate 0 0 action 1 to 5\n");
	test::trainId() = 6;
	CHECK(desk.send("command/hornlowactivate", sent(-1.f)) == "  hornlowactivate 0 0 action 0 to 5\n");
	CHECK(desk.send("command/hornlowactivate", sent(0.f)).empty());
	desk.send("command/hornlowactivate", sent(1.f));
	// said again it isn't pressed again, or a switch would go back
	CHECK(desk.send("command/hornlowactivate", sent(1.f)).empty());
	test::trainId() = 7;
	CHECK(desk.send("command/hornlowactivate", sent(1.f)) == "  hornlowactivate 0 0 action 0 to 6\n  hornlowactivate 0 0 action 1 to 7\n");

	// what can't be done is logged, once for a topic
	CHECK(desk.send("command/nosuchthing", sent(1.f)).find("no such command") != std::string::npos);
	CHECK(desk.send("command/nosuchthing", sent(1.f)).empty());
	CHECK_FALSE(desk.send("state/velocity", sent(1.f)).empty());
	CHECK(desk.send("command/independentbrakeset", sent(1.5f)).find("out of the range") != std::string::npos);
	// text isn't taken for a number, whatever its length, and neither is a float without its kind or of another one
	for (auto const &value : {"0.5"s, "0.50"s, "0.75"s, "TRUE"s, "12345"s, sent(0.5f).substr(1), '\x02' + sent(0.5f).substr(1), sent(0.5f) + '\0', sent(std::numeric_limits<float>::quiet_NaN()), sent(std::numeric_limits<float>::infinity()), sent(3.0e38f), sent(-3.0e38f)})
	{
		CAPTURE(value);
		CHECK(desk.send("command/trainbrakeset", value).find("trainbrakeset 0") == std::string::npos);
	}

	// over its range a controller isn't put at its end, which is full power
	auto const &vehicle{desk.cab.physics()};
	auto const takes = [&desk](std::string const &Name, float const Value) { return desk.send("command/" + Name, sent(Value)).starts_with("  " + Name); };
	CHECK(takes("mastercontrollerset", 10.f));
	CHECK_FALSE(takes("mastercontrollerset", 11.f));
	CHECK_FALSE(takes("mastercontrollerset", 3413.f));
	CHECK_FALSE(takes("mastercontrollerset", -1.f));
	CHECK_FALSE(takes("secondcontrollerset", static_cast<float>(vehicle.ScndCtrlPosNo() + 1)));
	CHECK(takes("jointcontrollerset", 1.f));
	CHECK_FALSE(takes("jointcontrollerset", 1.01f));
	CHECK(takes("radiochannelset", 10.f));
	CHECK_FALSE(takes("radiochannelset", 11.f));
	CHECK_FALSE(takes("radiochannelset", 0.f));
	CHECK(takes("fmradiotuneset", 108.f));
	CHECK_FALSE(takes("fmradiotuneset", 1.f));
	CHECK_FALSE(takes("genericset3", 1.5f));
}

TEST_CASE("mqtt: a client gets the commands which drive the vehicle, and no others")
{
	CabWithDesk desk;
	std::string notOffered;
	std::string withValue;
	for (auto const &command : hardware::command_registry::instance().entries())
	{
		CAPTURE(command.name);
		if (command.command == user_command::none || command.transform != hardware::command_transform::none)
		{
			continue;
		}
		auto const isForVehicle{simulation::Commands_descriptions[static_cast<std::size_t>(command.command)].target == command_target::vehicle};
		desk.send("command/mastercontrollerset", sent(0.f));
		auto const isTuning{command.command == user_command::fmradiotuneset};
		auto const done{desk.send("command/" + command.name, sent(isTuning ? 100.f : 0.25f))};
		// a button is let go by it, which does nothing, and a lever set
		auto const isRefused{done.find("no such command") != std::string::npos || desk.send("command/" + command.name, sent(isTuning ? 100.f : 1.f)).empty()};
		CHECK((isForVehicle || isRefused));
		if (isForVehicle && isRefused)
		{
			notOffered += command.name + ' ';
		}
		if (false == isRefused && done.find("action") != std::string::npos && command.name.starts_with("genericset") == false)
		{
			withValue += command.name + ' ';
		}
		desk.leave();
	}
	// a new command isn't offered by itself: it comes up here, to be put on this list or among those of the interface
	CHECK(notOffered == "aidriverenable aidriverdisable nearestcarcouplingincrease nearestcarcouplingdisconnect nearestcarcoupleradapterattach "
	                    "nearestcarcoupleradapterremove occupiedcarcouplingdisconnect occupiedcarcouplingdisconnectback vehiclemoveforwards vehiclemovebackwards "
	                    "vehicleboost lightsset etcsdmi blindset blindroll controllerpoweroff ");
	CHECK(withValue == "jointcontrollerset mastercontrollerset dynamicbrakecontrollerset secondcontrollerset independentbrakeset trainbrakeset "
	                   "radiovolumeset wiper1handleset wiper2handleset wiper3handleset wiper4handleset wiper1reducerset wiper2reducerset wiper3reducerset "
	                   "wiper4reducerset fmradiovolumeset fmradiotuneset ");
	for (auto const *name : {"quitsimulation", "setweather", "setdatetime", "debugtoggle", "timejump", "snapshotsave", "pausetoggle", "eventkey1", "viewturn", "queueevent"})
	{
		CAPTURE(name);
		CHECK(desk.send("command/"s + name, sent(1.f)).find("action") == std::string::npos);
	}
	// a line of the log isn't made up by a topic
	CabWithDesk other;
	CHECK(other.send("command/x\nfalse line", sent(1.f)).find("command/x?false line") != std::string::npos);
}

TEST_CASE("mqtt interface: open while the player drives")
{
	CabWithDesk desk;
	std::uint16_t port{0};
	{
		asio::io_context context;
		asio::ip::tcp::acceptor const any{context, {asio::ip::address_v4::loopback(), 0}, false};
		port = any.local_endpoint().port();
	}
	hardware::MqttInterface desks{{.enable = true, .port = port}};
	auto const connected = [port] {
		asio::io_context context;
		asio::ip::tcp::socket socket{context};
		asio::error_code error;
		socket.connect({asio::ip::address_v4::loopback(), port}, error);
		return false == static_cast<bool>(error);
	};
	auto *train{std::exchange(simulation::Train, nullptr)};
	desks.Update();
	CHECK_FALSE(connected());
	simulation::Train = train;
	desks.Update();
	CHECK(connected());
	desks.Close();
	CHECK_FALSE(connected());
	desks.Update();
	CHECK(connected());
}

TEST_CASE("mqtt: a client lost lets go of what it held, and its power goes off")
{
	CabWithDesk desk;
	test::trainId() = 5;
	desk.send("command/hornlowactivate", sent(1.f));
	desk.send("command/sandboxactivate", sent(1.f), 2);
	CHECK(desk.leave() == "  hornlowactivate 0 0 action 0 to 5\n");
	CHECK(desk.leave().empty());
	CHECK(desk.leave(2) == "  sandboxactivate 0 0 action 0 to 5\n");

	// the vehicle itself looks whether there's power to take off (crew::gives_power())
	desk.drive(6.f);
	auto const off{"  controllerpoweroff 0 0 action 1 to 5\n  mastercontrollerset 0 0 action 0 to 5\n"s};
	CHECK(desk.leave() == off);
	CHECK(desk.frame().empty());

	// of two clients the one which set it last drives, and holds the lever
	desk.drive(5.f, 1);
	desk.drive(5.f, 2);
	CHECK(desk.leave(1).empty());
	CHECK(desk.leave(2) == off);

	// the buttons of the controller drive too
	desk.send("command/mastercontrollerincrease", sent(1.f));
	CHECK(desk.leave() == "  controllerpoweroff 0 0 action 1 to 5\n  mastercontrollerincrease 0 0 action 0 to 5\n");

	// a lever let go, which an empty message does too
	desk.send("command/trainbrakeset", sent(0.5f));
	CHECK(desk.send("command/trainbrakeset", "") == "  trainbrakeset 0 0 action 0 to 5\n");
	CHECK(desk.send("command/trainbrakeset", "").empty());
	CHECK(desk.leave().empty());

	// all of them let go at once, as the player goes to the editor
	desk.send("command/hornlowactivate", sent(1.f));
	desk.drive(5.f, 2);
	desk.controls.Reset();
	CHECK(test::takeJournal() == "  hornlowactivate 0 0 action 0 to 5\n" + off);

	// the player in another vehicle, under the same number of the train: its power isn't the client's
	desk.drive(5.f);
	test::Cab const other;
	test::takeJournal();
	CHECK(desk.leave() == "  mastercontrollerset 0 0 action 0 to 5\n");
}

TEST_CASE("mqtt: in a pause the commands wait in their order, of a lever the last one")
{
	CabWithDesk desk;
	test::trainId() = 5;
	desk.drive(1.f);
	for (int i = 0; i < 1000; ++i)
	{
		desk.sendInPause("command/mastercontrollerset", sent(static_cast<float>(i % 7)));
		desk.sendInPause("command/trainbrakeset", sent(static_cast<float>(i % 2)));
	}
	CHECK(desk.frame() == "  mastercontrollerset 5 0 action 1 to 5 in " + desk.place() + "\n  trainbrakeset 1 0 action 1 to 5\n");
	// a client gone in it: the power goes off after its last command, however late the train comes to them
	desk.sendInPause("command/mastercontrollerset", sent(6.f));
	CHECK(desk.leave() == "  mastercontrollerset 6 0 action 1 to 5 in " + desk.place() + "\n  controllerpoweroff 0 0 action 1 to 5\n  mastercontrollerset 0 0 action 0 to 5\n  trainbrakeset 0 0 action 0 to 5\n");
	// buttons and levers let go over and over
	for (int i = 0; i < 1000; ++i)
	{
		desk.sendInPause("command/hornlowactivate", sent(static_cast<float>(i % 2)));
		desk.sendInPause("command/trainbrakeset", i % 2 == 0 ? sent(1.f) : ""s);
	}
	auto const waited{desk.frame()};
	CHECK(std::ranges::count(waited, '\n') < 300);
	// what's held now is let go still
	CHECK(desk.leave().find("action 1") == std::string::npos);
}

TEST_CASE("mqtt: a button finds the lever where it was as it was pressed")
{
	CabWithDesk desk;
	test::trainId() = 5;
	desk.drive(5.f);
	// the reverser moves only with the controller at zero, so that has to come first, and the power after it
	desk.sendInPause("command/mastercontrollerset", sent(2.f));
	desk.sendInPause("command/mastercontrollerset", sent(0.f));
	desk.sendInPause("command/reverserneutral", sent(1.f));
	desk.sendInPause("command/reverserbackward", sent(1.f));
	desk.sendInPause("command/mastercontrollerset", sent(1.f));
	desk.sendInPause("command/mastercontrollerset", sent(3.f));
	CHECK(desk.frame() == "  mastercontrollerset 0 0 action 1 to 5\n  reverserneutral 0 0 action 1 to 5\n  reverserbackward 0 0 action 1 to 5\n"
	                      "  mastercontrollerset 3 0 action 1 to 5 in " + desk.place() + "\n");
}

TEST_CASE("mqtt: the power is for the cab it was sent to")
{
	CabWithDesk desk;
	test::trainId() = 5;
	desk.drive(1.f);
	auto const before{desk.place()};
	desk.sendInPause("command/mastercontrollerset", sent(5.f));
	desk.sendInPause("command/mastercontrollerincrease", sent(1.f));
	// the key for the other cab waits in the queue of the train, before what the desk sent
	test::trainState().cab = 2;
	CHECK(desk.frame() == "  mastercontrollerset 5 0 action 1 to 5 in " + before + "\n  mastercontrollerincrease 0 0 action 1 to 5 in " + before + "\n");
	command_data command{};
	CHECK(desk.cab.train().Takes(command));
	command.payload = before;
	CHECK_FALSE(desk.cab.train().Takes(command));
	test::trainState().cab = 1;
	command.payload = desk.place();
	CHECK(desk.cab.train().Takes(command));
}

TEST_CASE("mqtt: who gives no power doesn't take over from who does")
{
	CabWithDesk desk;
	test::trainId() = 5;
	auto const cutsPower = [](std::string_view const Done) { return Done.find("controllerpoweroff") != std::string_view::npos; };
	desk.drive(5.f, 1);
	desk.send("command/secondcontrollerset", sent(0.f), 2);
	desk.send("command/mastercontrollerset", sent(0.f), 2);
	CHECK(cutsPower(desk.leave(1)));
	CHECK_FALSE(cutsPower(desk.leave(2)));
	// the cruise control gives it too, where there is one
	desk.send("command/tempomattoggle", sent(1.f));
	CHECK_FALSE(cutsPower(desk.leave()));
	test::Cab const cruising{"Cntrl. BrakeSystem=Pneumatic MCPN=10 SCPN=5\nSpeedControl: SpeedCtrl=Yes\n"};
	REQUIRE(simulation::Train->Controlled()->SpeedCtrl());
	desk.send("command/tempomattoggle", sent(1.f));
	CHECK(cutsPower(desk.leave()));

	// each of two which give it by something else, whichever goes first
	for (auto const &other : {"command/tempomattoggle"s, "command/secondcontrollerincrease"s})
	{
		for (std::uint64_t const first : {1, 2})
		{
			CAPTURE(other);
			CAPTURE(first);
			desk.drive(5.f, 1);
			desk.send(other, sent(1.f), 2);
			CHECK(cutsPower(desk.leave(first)));
			desk.leave(3 - first);
		}
	}
}

TEST_CASE("mqtt: the value a joint controller is told sets it where it was")
{
	for (int positions = 1; positions <= 64; ++positions)
	{
		CabWithDesk desk;
		desk.cab.physics().MainCtrlPosNo = positions;
		// as jointLever() of vehicle/cab/levers.cpp makes it
		TGauge gauge;
		cab_lever lever;
		lever.gauge = &gauge;
		lever.low = -10.f;
		lever.high = static_cast<float>(positions);
		lever.command = user_command::jointcontrollerset;
		lever.centre = 0.5 + 0.005 / positions;
		lever.above = 0.5 / positions;
		lever.below = 0.05;
		levers() = {lever};
		// from zero, which is without power
		for (int position = 0; position <= positions; ++position)
		{
			CAPTURE(positions);
			CAPTURE(position);
			gauge.UpdateValue(static_cast<float>(position));
			auto const value{CabWithDesk::of(desk.changes(), "lever/jointcontrollerset/value")};
			REQUIRE(value.size() == 5);
			CHECK(desk.send("command/jointcontrollerset", value).find("action 1") != std::string::npos);
			float number{0.f};
			std::memcpy(&number, value.data() + 1, sizeof(number));
			// what OnCommand_jointcontrollerset() and set_master_controller() make of it
			CHECK(static_cast<int>((static_cast<double>(number) * 2 - 1) * positions) == position);
		}
	}
}

TEST_CASE("mqtt: a lever at power gives none before it was without it")
{
	CabWithDesk desk;
	auto const gives = [](std::string_view const Done) { return Done.find("action 1") != std::string::npos; };
	auto const master{"command/mastercontrollerset"s};
	CHECK(desk.send(master, sent(5.f)).find("without power first") != std::string::npos);
	CHECK_FALSE(gives(desk.send("command/jointcontrollerset", sent(0.9f))));
	CHECK_FALSE(gives(desk.send("command/secondcontrollerset", sent(1.f))));
	// the brakes don't wait for it
	CHECK(gives(desk.send("command/trainbrakeset", sent(1.f))));
	CHECK(gives(desk.send("command/jointcontrollerset", sent(0.1f))));
	CHECK(gives(desk.send(master, sent(5.f))));
	CHECK(gives(desk.send("command/secondcontrollerset", sent(1.f))));
	// another cab, told by the simulator or not yet
	test::trainState().cab = 2;
	CHECK_FALSE(gives(desk.send(master, sent(6.f))));
	CHECK(gives(desk.send(master, sent(0.f))));
	CHECK(gives(desk.send(master, sent(6.f))));
	// a new connection
	desk.leave();
	CHECK_FALSE(gives(desk.send(master, sent(6.f))));
	CHECK_FALSE(gives(desk.send(master, sent(6.f), 2)));
	// a controller which brakes below its position without power
	desk.cab.physics().EIMCtrlType = 1;
	CHECK_FALSE(gives(desk.send(master, sent(4.f))));
	CHECK(gives(desk.send(master, sent(3.f))));
	CHECK(gives(desk.send(master, sent(4.f))));
}

TEST_CASE("mqtt: the state, the vehicle and its levers are told as they change")
{
	CabWithDesk desk;
	test::trainState().velocity = 87.5f;
	test::trainState().shp = 1;
	TGauge brake;
	brake.UpdateValue(2.f);
	cab_lever lever;
	lever.gauge = &brake;
	lever.low = -2.f;
	lever.high = 6.f;
	lever.command = user_command::trainbrakeset;
	lever.centre = 0.25;
	lever.above = 0.125;
	TGauge controller;
	controller.UpdateValue(3.f);
	cab_lever master;
	master.gauge = &controller;
	master.high = 10.f;
	master.centre = 0.01;
	master.steps = true;
	master.command = user_command::mastercontrollerset;
	TGauge direction;
	cab_lever reverser;
	reverser.gauge = &direction;
	reverser.low = -1.f;
	reverser.up = user_command::reverserincrease;
	levers() = {lever, master, reverser};

	auto const first{desk.changes()};
	CHECK(CabWithDesk::of(first, "state/velocity") == told(87.5f));
	CHECK(CabWithDesk::of(first, "state/shp") == told(true));
	CHECK(CabWithDesk::of(first, "vehicle/type") == "\x02test");
	CHECK(CabWithDesk::of(first, "lever/trainbrakeset/low") == told(-2.f));
	CHECK(CabWithDesk::of(first, "lever/trainbrakeset/high") == told(6.f));
	CHECK(CabWithDesk::of(first, "lever/trainbrakeset/steps") == told(false));
	CHECK(CabWithDesk::of(first, "lever/trainbrakeset/position") == told(2.f));
	CHECK(CabWithDesk::of(first, "lever/trainbrakeset/value") == told(0.5f));
	CHECK(CabWithDesk::of(first, "lever/trainbrakeset/nopower") == "-");
	CHECK(CabWithDesk::of(first, "lever/mastercontrollerset/steps") == told(true));
	CHECK(CabWithDesk::of(first, "lever/mastercontrollerset/value") == told(3.f));
	CHECK(CabWithDesk::of(first, "lever/mastercontrollerset/nopower") == told(0.f));
	CHECK(CabWithDesk::of(first, "lever/mastercontrollerset/emergency") == "-");
	CHECK(CabWithDesk::of(first, "lever/reverser/low") == told(-1.f));
	CHECK(CabWithDesk::of(first, "lever/reverser/value") == "-");

	// a whole number over 2^24 is told whole
	hardware::state_snapshot late;
	late.time_millisecond_of_day = 86399999.0;
	CHECK(CabWithDesk::of(MqttControls{}.Changes(late), "state/time_millisecond_of_day") == told(86399999));

	// what isn't a number isn't told
	test::trainState().pipe_pressure = std::numeric_limits<float>::quiet_NaN();
	CHECK(CabWithDesk::of(desk.changes(), "state/pipe_pressure").empty());
	CHECK(desk.changes().empty());
	test::trainState().pipe_pressure = 0.f;

	// under a thousandth nothing changed
	test::trainState().velocity = 87.5001f;
	brake.UpdateValue(3.f);
	auto const second{desk.changes()};
	CHECK(CabWithDesk::of(second, "state/velocity") == "-");
	CHECK(CabWithDesk::of(second, "state/shp") == "-");
	CHECK(CabWithDesk::of(second, "lever/trainbrakeset/position") == told(3.f));

	// a lever of the vehicle before is taken back
	levers() = {master};
	CHECK(CabWithDesk::of(desk.changes(), "lever/trainbrakeset/low").empty());
}

TEST_CASE("mqtt: a desk is told where the levers of a modern unit brake, and its cruise control")
{
	// the Elf: an emergency brake position below the four others, and the valve of five positions
	test::Cab const cab{"Cntrl. BrakeSystem=Pneumatic MCPN=5 EIMCtrlType=2 EIMCtrlMainEmergency=Yes\n"};
	auto &vehicle{*simulation::Train->Controlled()};
	REQUIRE(vehicle.EIMCtrlEmergencyPositions() == 1);
	vehicle.brakes.driverValve = std::make_shared<TMHZ_K5P>();
	TGauge const gauge;
	cab_lever master;
	master.gauge = &gauge;
	master.command = user_command::mastercontrollerset;
	cab_lever brake;
	brake.gauge = &gauge;
	brake.command = user_command::trainbrakeset;
	levers() = {master, brake};
	auto &state{test::trainState()};
	state.cruise = true;
	state.cruise_active = true;
	state.cruise_speed = 80.f;

	MqttControls controls;
	hardware::state_snapshot snapshot;
	hardware::state_registry::capture(snapshot);
	auto const changes{controls.Changes(snapshot)};
	CHECK(CabWithDesk::of(changes, "lever/mastercontrollerset/emergency") == told(0.f));
	CHECK(CabWithDesk::of(changes, "lever/mastercontrollerset/nopower") == told(4.f));
	CHECK(CabWithDesk::of(changes, "lever/trainbrakeset/charging") == told(-1.f));
	CHECK(CabWithDesk::of(changes, "lever/trainbrakeset/running") == told(0.f));
	CHECK(CabWithDesk::of(changes, "lever/trainbrakeset/braking") == told(1.f));
	CHECK(CabWithDesk::of(changes, "lever/trainbrakeset/full") == told(2.f));
	CHECK(CabWithDesk::of(changes, "lever/trainbrakeset/emergency") == told(3.f));
	CHECK(CabWithDesk::of(changes, "state/cruise_active") == told(true));
	CHECK(CabWithDesk::of(changes, "state/cruise_speed") == told(80.f));

	state.cruise = false;
	hardware::state_registry::capture(snapshot);
	CHECK(CabWithDesk::of(controls.Changes(snapshot), "state/cruise_speed").empty());
	levers().clear();
	state = {};
}

TEST_CASE("mqtt: the end of the joint controller of a unit is the emergency brake where the vehicle says so")
{
	auto const emergencyOf = [](std::string const &Key, user_command const Command) {
		test::Cab const cab{"Cntrl. BrakeSystem=Pneumatic MCPN=10" + Key + "\n"};
		TGauge const gauge;
		cab_lever lever;
		lever.gauge = &gauge;
		lever.low = -10.f;
		lever.high = 10.f;
		lever.command = Command;
		levers() = {lever};
		MqttControls controls;
		hardware::state_snapshot snapshot;
		hardware::state_registry::capture(snapshot);
		auto value{CabWithDesk::of(controls.Changes(snapshot), std::format("lever/{}/emergency", simulation::Commands_descriptions[static_cast<std::size_t>(Command)].name))};
		levers().clear();
		return value;
	};
	CHECK(emergencyOf(" EIMCtrlEmergency=Yes", user_command::jointcontrollerset) == told(-10.f));
	CHECK(emergencyOf(" EIMCtrlEmergency=Yes", user_command::independentbrakeset) == told(10.f));
	CHECK(emergencyOf("", user_command::jointcontrollerset) == "-");
	CHECK(emergencyOf("", user_command::independentbrakeset) == "-");
}

TEST_CASE("mqtt: another vehicle or cab is a new session, told first")
{
	CabWithDesk desk;
	test::trainId() = 5;
	test::trainState().cab = 1;
	auto const first{desk.changes()};
	REQUIRE_FALSE(first.empty());
	CHECK(first.front() == MqttValue{"vehicle/session", told(1)});

	test::trainState().velocity = 10.f;
	CHECK(CabWithDesk::of(desk.changes(), "vehicle/session") == "-");

	// the same cab of another vehicle, whose train keeps its number
	test::Cab const other;
	test::trainState().velocity = 20.f;
	auto const second{desk.changes()};
	REQUIRE(second.size() >= 2);
	CHECK(second.front() == MqttValue{"vehicle/session", told(2)});
	CHECK(CabWithDesk::of(second, "state/velocity") == told(20.f));

	// the other cab
	test::trainState().cab = 2;
	CHECK(desk.changes().front() == MqttValue{"vehicle/session", told(3)});

	// out of the vehicle and back into it
	auto *train{std::exchange(simulation::Train, nullptr)};
	CHECK(CabWithDesk::of(desk.changes(), "vehicle/session").empty());
	simulation::Train = train;
	CHECK(desk.changes().front() == MqttValue{"vehicle/session", told(4)});
}

TEST_CASE("mqtt: the lights, the pantographs, the wipers and the ETCS")
{
	CabWithDesk desk;
	auto &state{test::trainState()};
	state.lights_front = light::headlight_left | light::redmarker_right;
	state.lights_rear = light::headlight_left | light::headlight_upper;
	state.lights_position = 3;
	state.wiper_positions = {1, 0, 2, 0};
	state.pantograph_rear = 1;
	auto const first{desk.changes()};
	auto const on = [&first](std::string_view const Name) { return CabWithDesk::of(first, "state/" + std::string{Name}) == told(true); };
	CHECK(on("headlight_left"));
	CHECK_FALSE(on("headlight_right"));
	CHECK_FALSE(on("redmarker_left"));
	CHECK(on("redmarker_right"));
	// the left one of the other end is on the right seen from here
	CHECK_FALSE(on("headlight_rear_left"));
	CHECK(on("headlight_rear_right"));
	CHECK(on("headlight_rear_upper"));
	CHECK(CabWithDesk::of(first, "state/lights_position") == told(3));
	CHECK(CabWithDesk::of(first, "state/wiper3_position") == told(2));
	// neither a pantograph nor the ETCS here
	CHECK(CabWithDesk::of(first, "state/pantograph_rear") == "-");
	CHECK(CabWithDesk::of(first, "state/etcs_mode_number") == "-");

	desk.cab.physics().EngineType = TEngineType::ElectricSeriesMotor;
	state.etcs = true;
	state.etcs_level = 2;
	state.etcs_mode = 3;
	state.etcs_acknowledgement = true;
	auto const second{desk.changes()};
	CHECK(CabWithDesk::of(second, "state/pantograph_front") == told(false));
	CHECK(CabWithDesk::of(second, "state/pantograph_rear") == told(true));
	CHECK(CabWithDesk::of(second, "state/etcs_level_number") == told(2));
	CHECK(CabWithDesk::of(second, "state/etcs_mode_number") == told(3));
	CHECK(CabWithDesk::of(second, "state/etcs_ack_wanted") == told(true));

	using physics::EtcsLevelNumber;
	using physics::EtcsModeNumber;
	CHECK(EtcsModeNumber(physics::EtcsMode::fullSupervision) == 0);
	CHECK(EtcsModeNumber(physics::EtcsMode::noPower) == 13);
	CHECK(EtcsModeNumber(physics::EtcsMode::nationalSystem) == 15);
	CHECK(EtcsLevelNumber(physics::EtcsLevel::level2) == 2);
	CHECK(EtcsLevelNumber(physics::EtcsLevel::ntc) == 4);
	CHECK(EtcsLevelNumber(physics::EtcsLevel::unknown) == 5);
}

TEST_CASE("mqtt: a client asks which topics there are")
{
	CabWithDesk desk;
	auto const ask = [&desk](std::string const &Start) {
		desk.send("request_topics", '\x02' + Start);
		auto const answer{desk.controls.Answer()};
		REQUIRE(answer.has_value());
		CHECK(answer->topic == "request_topics_response");
		CHECK(answer->client == 1);
		CHECK(answer->value.front() == '\x02');
		return answer->value.substr(1);
	};
	CHECK(desk.send("request_topics", "all").find("isn't a text") != std::string::npos);
	CHECK_FALSE(desk.controls.Answer().has_value());
	CHECK(ask("nothing") == "[]");
	CHECK(ask("command/trainbrakeset") == R"([{"button":false,"direction":"to","max":1.0,"min":0.0,"topic":"command/trainbrakeset","type":"float"}])");
	CHECK(ask("command/hornlowa") == R"([{"button":true,"direction":"to","topic":"command/hornlowactivate","type":"float"}])");
	CHECK(ask("command/mastercontrollersetpercent") == "[]");
	// the range is the one of this vehicle
	CHECK(ask("command/mastercontrollerset") == R"([{"button":false,"direction":"to","max":10.0,"min":0.0,"topic":"command/mastercontrollerset","type":"float"}])");
	test::trainState().velocity = 87.5f;
	desk.changes();
	CHECK(ask("state/vel") == R"([{"direction":"from","max":400.0,"min":0.0,"topic":"state/velocity","type":"float","unit":"km/h","value":87.5}])");
	CHECK(ask("state/shp") == R"([{"direction":"from","topic":"state/shp","type":"boolean","value":false}])");
	CHECK(ask("vehicle/type") == R"([{"direction":"from","topic":"vehicle/type","type":"string","value":"test"}])");
	auto const all{ask("all")};
	CHECK(all.size() > 20000);
	CHECK(all.size() < 100000);
	CHECK_FALSE(desk.controls.Answer().has_value());

	// a client gone wrong: one answer at a time, one for the same request, and only so many wait
	auto const answers = [&desk] {
		int count{0};
		while (desk.controls.Answer().has_value())
		{
			++count;
		}
		return count;
	};
	for (int i = 0; i < 1000; ++i)
	{
		desk.send("request_topics", "\x02" "all", i % 3);
	}
	CHECK(answers() == 3); // one for each client
	for (int i = 0; i < 1000; ++i)
	{
		desk.send("request_topics", std::format("\x02{}", i));
	}
	CHECK(answers() == 8);
	desk.send("request_topics", "\x02" "all");
	desk.leave();
	CHECK(answers() == 0);
	CHECK(ask("vehicle/type") == R"([{"direction":"from","topic":"vehicle/type","type":"string","value":"test"}])");
}

#endif
