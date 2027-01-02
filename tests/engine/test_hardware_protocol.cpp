// the hardware protocol v2 (hardware/): what a session does for the device at the other end, and how a link treats its port

#include "stdafx.h"
#include "doctest.h"

#ifdef WITH_HARDWARE_PROTOCOL_V2

#include "engine.h"
#include "fake_cab.h"
#include "fake_serial.h"

#include "hardware/hardware_manager.h"
#include "hardware/registry/state_registry.h"
#include "simulation/simulation.h"
#ifdef WITH_UART
#include "hardware/transport/serial_transport.h"
#endif
#include "utilities/Globals.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iterator>
#include <memory>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

namespace {

using hardware::message_type;
using namespace std::chrono_literals;

// what a session sends, and a line which may be busy
class Line : public hardware::session_output
{
  public:
	struct Sent
	{
		hardware::packet_header header;
		std::vector<std::uint8_t> payload;
	};
	std::vector<Sent> sent;
	bool busy{false};

	void send_packet(hardware::packet_header const &Header, std::vector<std::uint8_t> const &Payload) override { sent.emplace_back(Header, Payload); }
	bool congested() const override { return busy; }

	std::vector<Sent> take(message_type const Type)
	{
		std::vector<Sent> found;
		std::ranges::copy_if(sent, std::back_inserter(found), [Type](Sent const &Packet) { return Packet.header.type == Type; });
		sent.clear();
		return found;
	}
};

hardware::decoded_packet packet(message_type const Type, std::uint32_t const Session, hardware::payload_writer const &Payload, std::uint8_t const Flags = hardware::packetflag_none)
{
	hardware::decoded_packet made;
	made.header.type = Type;
	made.header.session_id = Session;
	made.header.flags = Flags;
	made.header.payload_length = static_cast<std::uint16_t>(Payload.size());
	made.payload = Payload.buffer();
	return made;
}

hardware::payload_writer hello(std::uint16_t const FrameSize)
{
	hardware::payload_writer payload;
	payload.write_uint8(2);
	payload.write_uint8(1);
	payload.write_uint16(FrameSize);
	payload.write_uint32(0);
	payload.write_string("desk");
	payload.write_string("test");
	return payload;
}

// a session with a device at the other end, in the cab of a train
class Device
{
  public:
	explicit Device(hardware::config const &Config = {}) : session{line, Config}
	{
		test::trainState() = {};
		test::takeJournal();
	}
	~Device()
	{
		session.reset();
		test::trainState() = {};
		test::takeJournal();
	}
	Device(Device const &) = delete;
	Device &operator=(Device const &) = delete;

	void greet(std::uint16_t const FrameSize = 256)
	{
		session.handle_packet(packet(message_type::hello, 0, hello(FrameSize)));
		auto const welcome{line.take(message_type::welcome)};
		REQUIRE(welcome.size() == 1);
		id = welcome.front().header.session_id;
	}
	void send(message_type const Type, hardware::payload_writer const &Payload, std::uint8_t const Flags = hardware::packetflag_none) { session.handle_packet(packet(Type, id, Payload, Flags)); }
	std::uint16_t resolve(std::string const &Name)
	{
		hardware::payload_writer payload;
		payload.write_uint32(1);
		payload.write_uint8(1);
		payload.write_string(Name);
		send(message_type::resolve_symbols, payload);
		auto const answer{line.take(message_type::symbols_resolved)};
		REQUIRE(answer.size() == 1);
		hardware::payload_reader reader{answer.front().payload};
		reader.read_uint32();
		reader.read_uint8();
		auto const handle{reader.read_uint16()};
		REQUIRE(handle != 0);
		return handle;
	}
	void ready() { send(message_type::device_ready, {}); }
	void command(std::uint32_t const Transaction, std::uint16_t const Handle, std::uint8_t const Action)
	{
		hardware::payload_writer payload;
		payload.write_uint32(Transaction);
		payload.write_uint16(Handle);
		payload.write_uint8(Action);
		payload.write_float32(0.f);
		payload.write_float32(0.f);
		payload.write_uint32(0);
		send(message_type::command_event, payload, hardware::packetflag_ack_required);
	}
	void control(std::uint16_t const Handle, std::uint32_t const Sequence, float const Value)
	{
		hardware::payload_writer payload;
		payload.write_uint16(Handle);
		payload.write_uint32(Sequence);
		payload.write_float32(Value);
		payload.write_uint32(0);
		send(message_type::control_set, payload);
	}
	void subscribe(std::uint16_t const Handle)
	{
		hardware::payload_writer payload;
		payload.write_uint32(2);
		payload.write_uint8(1);
		payload.write_uint16(Handle);
		payload.write_uint8(static_cast<std::uint8_t>(hardware::subscription_mode::on_change));
		payload.write_uint16(100);
		payload.write_float32(0.f);
		send(message_type::subscribe, payload);
	}
	// a frame of the simulation; the device shows it's alive
	void frame(double const Deltatime)
	{
		hardware::state_snapshot snapshot;
		hardware::state_registry::capture(snapshot);
		send(message_type::heartbeat, {});
		session.update(Deltatime, snapshot);
	}

	Line line;
	hardware::protocol_session session;
	std::uint32_t id{0};
	test::Cab cab;
};

// the value of the only item of a state update
float valueOf(Line::Sent const &Update)
{
	hardware::payload_reader reader{Update.payload};
	CHECK(reader.read_uint16() == 1);
	reader.read_uint16();
	reader.read_uint8();
	reader.read_uint8();
	return reader.read_float32();
}

bool has(std::string_view const Text, std::string_view const Part) { return Text.find(Part) != std::string_view::npos; }

constexpr std::string_view hornPressed{"hornlowactivate 0 0 action 1 to 0"};
constexpr std::string_view hornReleased{"hornlowactivate 0 0 action 0 to 0"};

// a port in the hands of the test
struct Port
{
	bool open{false};
	bool broken{false};
	double speed{0.0};
	std::vector<std::uint8_t> incoming;
	std::vector<std::vector<std::uint8_t>> written;
	std::vector<std::string> events;
};

class PortTransport : public hardware::hardware_transport
{
  public:
	explicit PortTransport(Port &Port) : m_port{Port} {}
	bool connected() const override { return m_port.open; }
	bool connect() override
	{
		m_port.open = true;
		m_port.events.emplace_back("opened");
		return true;
	}
	void disconnect() override
	{
		if (m_port.open)
		{
			m_port.events.emplace_back("closed");
		}
		m_port.open = false;
	}
	int read(std::uint8_t *Buffer, std::size_t const Size) override
	{
		if (m_port.broken)
		{
			return -1;
		}
		auto const count{std::min(Size, m_port.incoming.size())};
		std::copy_n(m_port.incoming.begin(), count, Buffer);
		m_port.incoming.erase(m_port.incoming.begin(), m_port.incoming.begin() + static_cast<std::ptrdiff_t>(count));
		return static_cast<int>(count);
	}
	int write(std::uint8_t const *Data, std::size_t const Size) override
	{
		m_port.written.emplace_back(Data, Data + Size);
		return static_cast<int>(Size);
	}
	double bytes_per_second() const override { return m_port.speed; }
	std::string kind() const override { return "Test"; }
	std::string endpoint() const override { return "port"; }
	std::string last_error() const override { return "broken"; }

  private:
	Port &m_port;
};

// a link serviced by the test in place of its thread
class Link
{
  public:
	explicit Link(hardware::config const &Config = {}) : link{std::make_unique<PortTransport>(port), Config} {}

	// a step of the worker and one of the simulation
	void step()
	{
		link.service();
		link.update(0.01, {});
	}
	void receive(hardware::decoded_packet const &Packet)
	{
		std::vector<std::uint8_t> frame;
		hardware::encode_frame(Packet.header, Packet.payload.data(), Packet.payload.size(), frame);
		port.incoming.insert(port.incoming.end(), frame.begin(), frame.end());
	}
	// everything written since the last call, decoded
	std::vector<hardware::decoded_packet> sent()
	{
		std::vector<hardware::decoded_packet> packets;
		hardware::frame_decoder decoder;
		for (auto const &bytes : std::exchange(port.written, {}))
		{
			decoder.feed(bytes, packets);
		}
		return packets;
	}
	void greet()
	{
		step(); // opens the port
		receive(packet(message_type::hello, 0, hello(256)));
		step();
		link.service();
		auto const answer{sent()};
		REQUIRE(answer.size() == 1);
		REQUIRE(answer.front().header.type == message_type::welcome);
	}

	Port port;
	hardware::hardware_link link;
};

} // namespace

TEST_CASE("hardware protocol: the welcome fits the smallest frame a device may ask for")
{
	auto const version{std::exchange(Global.asVersion, std::string(200, 'x'))};
	Device device;
	device.session.handle_packet(packet(message_type::hello, 0, hello(64)));
	Global.asVersion = version;
	auto const welcome{device.line.take(message_type::welcome)};
	REQUIRE(welcome.size() == 1);
	CHECK(welcome.front().payload.size() + hardware::protocol_header_size + hardware::protocol_crc_size == 64);
}

TEST_CASE("hardware protocol: an answer which wouldn't fit the frame of the device is refused")
{
	Device device;
	device.greet(64);
	hardware::payload_writer payload;
	payload.write_uint32(7);
	payload.write_uint8(12);
	for (int symbol = 0; symbol < 12; ++symbol)
	{
		payload.write_string("x");
	}
	device.send(message_type::resolve_symbols, payload);
	CHECK(device.line.take(message_type::nack).size() == 1);
}

TEST_CASE("hardware protocol: what the device held pressed is released when its session ends")
{
	Device device;
	device.greet();
	auto const horn{device.resolve("command.hornlowactivate")};
	auto const brake{device.resolve("command.trainbrakeset")};
	device.ready();
	device.command(1, horn, 0);
	device.control(brake, 1, 0.5f);
	CHECK(has(test::takeJournal(), hornPressed));

	SUBCASE("the port is lost") { device.session.reset(); }
	SUBCASE("the device starts anew") { device.greet(); }
	SUBCASE("the device goes silent")
	{
		for (int second = 0; second < 10; ++second)
		{
			device.session.update(0.5, {});
		}
	}
	auto const journal{test::takeJournal()};
	CHECK(has(journal, hornReleased));
	CHECK_FALSE(has(journal, "trainbrakeset"));
	// and only once
	device.session.reset();
	CHECK_FALSE(has(test::takeJournal(), hornReleased));
}

TEST_CASE("hardware protocol: the power asked for in per cent goes with the session, the position of the controller stays")
{
	Device device;
	auto &vehicle{device.cab.physics()};
	vehicle.MainCtrlPosNo = 15;
	device.greet();
	auto const controller{device.resolve("command.mastercontrollersetpercent")};
	device.ready();
	device.control(controller, 1, 0.4f);
	REQUIRE(vehicle.EimicAnalog() == doctest::Approx(0.4));
	test::takeJournal();

	SUBCASE("the port is lost") { device.session.reset(); }
	SUBCASE("the device starts anew") { device.greet(); }
	SUBCASE("the device goes silent")
	{
		for (int second = 0; second < 10; ++second)
		{
			device.session.update(0.5, {});
		}
	}
	CHECK(vehicle.EimicAnalog() == 0.0);
	CHECK_FALSE(has(test::takeJournal(), "mastercontrollerset"));
	// what was set by something else since then is left alone
	vehicle.SetEimicAnalog(0.7);
	device.session.reset();
	CHECK(vehicle.EimicAnalog() == doctest::Approx(0.7));
}

TEST_CASE("hardware protocol: a device back after a break has its power again, the controller isn't moved meanwhile")
{
	Device device;
	auto &vehicle{device.cab.physics()};
	vehicle.MainCtrlPosNo = 15;
	auto const connect = [&device]() {
		device.greet();
		auto const controller{device.resolve("command.mastercontrollersetpercent")};
		device.ready();
		return controller;
	};
	device.control(connect(), 1, 0.4f);
	test::takeJournal();
	device.session.reset();
	auto const controller{connect()};
	CHECK_FALSE(has(test::takeJournal(), "mastercontrollerset"));
	device.control(controller, 1, 0.4f);
	CHECK(vehicle.EimicAnalog() == doctest::Approx(0.4));
	CHECK(has(test::takeJournal(), "mastercontrollerset"));
}

TEST_CASE("hardware protocol: a command let go by the device isn't released again")
{
	Device device;
	device.greet();
	auto const horn{device.resolve("command.hornlowactivate")};
	device.ready();
	device.command(1, horn, 0);
	device.command(2, horn, 1);
	CHECK(has(test::takeJournal(), hornReleased));
	device.session.reset();
	CHECK_FALSE(has(test::takeJournal(), hornReleased));
}

TEST_CASE("hardware protocol: a command refused for the moment gets its chance when repeated")
{
	hardware::config config;
	config.max_commands_per_second = 1;
	Device device{config};
	device.greet();
	auto const horn{device.resolve("command.hornlowactivate")};
	auto const whistle{device.resolve("command.hornhighactivate")};
	device.ready();
	device.command(1, whistle, 0);
	CHECK(device.line.take(message_type::ack).size() == 1);
	device.command(2, horn, 0);
	CHECK(device.line.take(message_type::nack).size() == 1);
	CHECK_FALSE(has(test::takeJournal(), hornPressed));
	device.frame(1.0);
	device.line.sent.clear();
	device.command(2, horn, 0);
	CHECK(device.line.take(message_type::ack).size() == 1);
	CHECK(has(test::takeJournal(), hornPressed));
	// repeated once more, it's answered and not done again
	device.command(2, horn, 0);
	CHECK(device.line.take(message_type::ack).size() == 1);
	CHECK_FALSE(has(test::takeJournal(), hornPressed));
}

TEST_CASE("hardware protocol: the limits don't keep a held command pressed")
{
	hardware::config config;
	SUBCASE("of the commands") { config.max_commands_per_second = 1; }
	// the greeting, the name, the device ready and the press
	SUBCASE("of the frames") { config.max_frames_per_second = 4; }
	Device device{config};
	device.greet();
	auto const horn{device.resolve("command.hornlowactivate")};
	device.ready();
	device.command(1, horn, 0);
	CHECK(has(test::takeJournal(), hornPressed));
	device.command(2, horn, 1);
	CHECK(has(test::takeJournal(), hornReleased));
	// one with nothing to let go of is refused as any other
	device.command(3, horn, 1);
	CHECK_FALSE(has(test::takeJournal(), hornReleased));
	CHECK(device.session.diagnostics().rate_limited == 1);
}

TEST_CASE("hardware protocol: a held command is released in the vehicle it was pressed in")
{
	Device device;
	device.greet();
	auto const horn{device.resolve("command.hornlowactivate")};
	device.ready();
	test::trainId() = 5;
	device.command(1, horn, 0);
	CHECK(has(test::takeJournal(), "hornlowactivate 0 0 action 1 to 5"));
	// the player moves to another vehicle
	test::trainId() = 6;

	SUBCASE("by the device") { device.command(2, horn, 1); }
	SUBCASE("at the end of the session") { device.session.reset(); }
	SUBCASE("before it's pressed in the other one")
	{
		device.command(2, horn, 0);
		auto const journal{test::takeJournal()};
		CHECK(has(journal, "hornlowactivate 0 0 action 0 to 5"));
		CHECK(has(journal, "hornlowactivate 0 0 action 1 to 6"));
		device.command(3, horn, 1);
		CHECK(has(test::takeJournal(), "hornlowactivate 0 0 action 0 to 6"));
		// for the check common to the cases
		test::trainId() = 5;
		device.command(4, horn, 0);
		device.command(5, horn, 1);
	}
	auto const journal{test::takeJournal()};
	CHECK(has(journal, "hornlowactivate 0 0 action 0 to 5"));
	CHECK_FALSE(has(journal, "to 6"));
	test::trainId() = 0;
}

TEST_CASE("hardware protocol: a long frame of the simulation isn't the silence of the device")
{
	hardware::config config;
	config.heartbeat_interval_ms = 100;
	Device device{config};
	device.greet();
	device.ready();
	device.frame(0.5);
	CHECK(device.session.state() == hardware::session_state::ready);
	device.frame(0.5);
	CHECK(device.session.state() == hardware::session_state::ready);
	// nothing came during this one
	device.session.update(0.5, {});
	CHECK(device.session.state() == hardware::session_state::waiting_for_hello);
}

TEST_CASE("hardware protocol: the last position of a lever moved too fast still arrives")
{
	hardware::config config;
	config.max_commands_per_second = 1;
	Device device{config};
	device.greet();
	auto const brake{device.resolve("command.trainbrakeset")};
	device.ready();
	device.control(brake, 1, 0.25f);
	device.control(brake, 2, 0.5f);
	device.control(brake, 3, 0.75f);
	CHECK(has(test::takeJournal(), "trainbrakeset 0.25 "));
	device.frame(1.0);
	auto const journal{test::takeJournal()};
	CHECK(has(journal, "trainbrakeset 0.75 "));
	CHECK_FALSE(has(journal, "trainbrakeset 0.5 "));
}

TEST_CASE("hardware protocol: a lever takes what is in its range in this vehicle")
{
	Device device;
	device.greet();
	auto const controller{device.resolve("command.mastercontrollerset")};
	auto const wiper{device.resolve("command.wiper1handleset")};
	device.ready();
	test::takeJournal();
	auto const last{static_cast<float>(device.cab.physics().MainCtrlPosNo)};
	device.control(controller, 1, last);
	CHECK(has(test::takeJournal(), "mastercontrollerset"));
	device.control(controller, 2, last + 1.f);
	CHECK(test::takeJournal().empty());
	device.control(wiper, 1, 0.5f);
	CHECK(has(test::takeJournal(), "wiper1handleset 0.5 "));
	device.control(wiper, 2, 1.5f);
	CHECK(test::takeJournal().empty());
}

TEST_CASE("hardware protocol: a device is told that the ranges may be others in another vehicle, the first one too")
{
	Device device;
	auto const toldOfIt = [&device] { return false == device.line.take(message_type::symbol_context_changed).empty(); };
	auto *train{std::exchange(simulation::Train, nullptr)};
	device.greet();
	device.ready();
	device.frame(0.01);
	CHECK_FALSE(toldOfIt());
	simulation::Train = train;
	device.frame(0.01);
	CHECK(toldOfIt());
	device.frame(0.01);
	CHECK_FALSE(toldOfIt());
}

TEST_CASE("hardware protocol: a busy line gets the latest value once it's free, not all of those in between")
{
	Device device;
	device.greet();
	auto const speed{device.resolve("state.velocity")};
	device.subscribe(speed);
	device.line.sent.clear();
	device.line.busy = true;
	for (int velocity = 1; velocity < 20; ++velocity)
	{
		test::trainState().velocity = static_cast<float>(velocity);
		device.frame(0.01);
	}
	CHECK(device.line.take(message_type::state_update).empty());
	device.line.busy = false;
	device.frame(0.01);
	auto const updates{device.line.take(message_type::state_update)};
	REQUIRE(updates.size() == 1);
	CHECK(valueOf(updates.front()) == doctest::Approx(19.f));
}

TEST_CASE("hardware protocol: a value which doesn't change is repeated, as its update may have been lost")
{
	Device device;
	device.greet();
	device.subscribe(device.resolve("state.velocity"));
	device.frame(0.01);
	device.line.sent.clear();
	device.frame(1.0);
	CHECK(device.line.take(message_type::state_update).empty());
	device.frame(1.1);
	CHECK(device.line.take(message_type::state_update).size() == 1);
}

TEST_CASE("hardware link: switched off, it tells the device, closes the port and leaves the device alone")
{
	Link desk;
	desk.greet();
	desk.link.set_enabled(false);
	// a greeting still on its way doesn't start a new session
	desk.receive(packet(message_type::hello, 0, hello(256)));
	desk.step();
	desk.step();
	auto const farewell{desk.sent()};
	REQUIRE(farewell.size() == 1);
	CHECK(farewell.front().header.type == message_type::nack);
	hardware::payload_reader reader{farewell.front().payload};
	reader.read_uint32();
	reader.read_uint16();
	CHECK(reader.read_uint16() == static_cast<std::uint16_t>(hardware::error_code::invalid_session));
	CHECK(desk.port.events == std::vector<std::string>{"opened", "closed"});

	// and back on at once
	desk.link.set_enabled(true);
	desk.greet();
	CHECK(desk.port.events == std::vector<std::string>{"opened", "closed", "opened"});
	test::takeJournal();
}

TEST_CASE("hardware link: a lost port ends the session and is opened again after a pause")
{
	hardware::config config;
	config.reconnect_interval = 0.1f;
	Link desk{config};
	desk.greet();
	desk.port.broken = true;
	desk.step();
	CHECK(desk.link.report().session == hardware::session_state::waiting_for_hello);
	CHECK(desk.link.report().transport.last_error == "broken");
	desk.port.broken = false;
	desk.step();
	CHECK_FALSE(desk.port.open);
	std::this_thread::sleep_for(120ms);
	desk.greet();
	CHECK(desk.link.report().transport.reconnects == 2);
	test::takeJournal();
}

TEST_CASE("hardware link: the frames go out one at a time, at the pace of the line")
{
	Link desk;
	desk.greet();
	desk.port.speed = 1000.0; // a frame of some 40 bytes takes 40 ms
	desk.link.send_packet({}, {});
	desk.link.send_packet({}, {});
	desk.link.service();
	desk.link.service();
	CHECK(desk.port.written.size() == 1);
	std::this_thread::sleep_for(60ms);
	desk.link.service();
	CHECK(desk.port.written.size() == 2);
	test::takeJournal();
}

TEST_CASE("hardware link: the session is kept alive while the simulation is busy")
{
	hardware::config config;
	config.heartbeat_interval_ms = 50;
	Link desk{config};
	desk.greet();
	desk.link.service();
	desk.port.written.clear();
	std::this_thread::sleep_for(100ms);
	desk.link.service(); // no update() in the meantime
	auto const kept{desk.sent()};
	REQUIRE(kept.size() == 1);
	CHECK(kept.front().header.type == message_type::heartbeat);
	CHECK(kept.front().header.session_id == desk.link.report().session_id);
	test::takeJournal();
}

#ifdef WITH_UART

TEST_CASE("hardware serial port: a frame goes to the port in one piece, and a hiccup of the driver doesn't close it")
{
	test::serial() = {};
	test::takeJournal();
	hardware::serial_transport port{"COM3", 115200};
	REQUIRE(port.connect());
	test::takeJournal();
	std::vector<std::uint8_t> const frame{1, 2, 3, 4};
	CHECK(port.write(frame.data(), frame.size()) == 4);
	CHECK(has(test::takeJournal(), "sent 01 02 03 04"));
	CHECK(port.bytes_per_second() == doctest::Approx(11520.0));

	std::vector<std::uint8_t> buffer(16);
	test::serial().failing = {"waiting"};
	CHECK(port.read(buffer.data(), buffer.size()) == 0);
	test::serial().failing.clear();
	test::serial().incoming = {5, 6};
	CHECK(port.read(buffer.data(), buffer.size()) == 2);

	// one gone for good is given up
	test::serial().failing = {"waiting"};
	CHECK(port.read(buffer.data(), buffer.size()) == 0);
	std::this_thread::sleep_for(270ms);
	CHECK(port.read(buffer.data(), buffer.size()) == -1);
	CHECK(port.last_error() == "read failed");
	port.disconnect();
	test::serial() = {};
	test::takeJournal();
}

TEST_CASE("hardware manager: a port slow to open doesn't hold up the exit")
{
	test::serial() = {};
	auto &opening{test::slowOpening()};
	opening.wanted = true;
	hardware::config config;
	config.serial_links.emplace_back("COM3", 115200);
	auto manager{std::make_unique<hardware::hardware_manager>(config)};
	auto const waitFor = [&opening](int const Count) {
		for (int step = 0; step < 2000 && opening.underWay != Count; ++step)
		{
			std::this_thread::sleep_for(1ms);
		}
		return opening.underWay == Count;
	};
	REQUIRE(waitFor(1));
	auto const start{std::chrono::steady_clock::now()};
	manager.reset();
	CHECK(std::chrono::steady_clock::now() - start < 3s);
	CHECK(opening.underWay == 1);
	// the opening ends after the manager, and its worker with it
	opening.wanted = false;
	CHECK(waitFor(0));
	std::this_thread::sleep_for(50ms);
	test::takeJournal();
}

#endif

#endif
