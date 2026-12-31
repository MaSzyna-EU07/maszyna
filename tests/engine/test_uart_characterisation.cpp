// what the uart of the home made cabs takes from its port and sends to it (utilities/uart.cpp), kept as it was before its poll was
// split into functions of its own

#include "stdafx.h"
#include "doctest.h"
#include "fake_serial.h"

#ifdef WITH_UART

#include "engine.h"
#include "fake_cab.h"
#include "kept_text.h"

#include "simulation/simulation.h"
#include "simulation/simulationtime.h"
#include "utilities/Globals.h"
#include "utilities/uart.h"
#include "utilities/utilities.h"

#include <array>
#include <cstdint>
#include <format>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <string_view>

namespace {

using Packet = std::array<std::uint8_t, 16>;

constexpr std::string_view settingsFile{"eu07_input-uart.ini"};
constexpr std::string_view someBindings{"0 toggle mastercontrollerincrease mastercontrollerdecrease\n"
                                        "1 impulse sandboxactivate\n"
                                        "9 value trainbrakeset\r\n"
                                        "10 toggle sandboxactivate\n"
                                        "11 toggle nosuchcommand sandboxactivate\n"
                                        "12 lever sandboxactivate\n"
                                        "\n"
                                        "13\n"
                                        "47 impulse\n"};

uart_input::conf_t someConfiguration()
{
	uart_input::conf_t configuration;
	configuration.enable = true;
	configuration.port = "COM3";
	configuration.baud = 115200;
	configuration.updatetime = 0.f; // every poll does its work
	return configuration;
}

// the uart with its port and its cab
class Uart
{
  public:
	explicit Uart(uart_input::conf_t const &Configuration, std::string_view const Bindings = someBindings) : m_file{settingsFile, Bindings}
	{
		test::serial() = {};
		test::trainState() = {};
		Global.uart_conf = Configuration;
		Global.iPause = 0;
		UartStatus() = {};
		simulation::Time.data() = {};
		m_cab.physics().MainCtrlPosNo = 28;
		test::takeJournal();
		m_input = std::make_unique<uart_input>();
		CHECK(m_input->init());
	}
	~Uart()
	{
		m_input.reset();
		Global.uart_conf = {};
		test::serial() = {};
		test::takeJournal();
	}
	Uart(Uart const &) = delete;
	Uart &operator=(Uart const &) = delete;

	std::string poll(std::string_view const Title)
	{
		m_input->poll();
		auto const &status{UartStatus()};
		return std::format("{}\n{}  = {} connected {} synced {} sent {} received {} baud {} port {} master {}\n", Title, test::takeJournal(), m_input->is_connected() ? "open" : "shut", status.is_connected, status.is_synced,
		                   status.packets_sent, status.packets_received, status.baud, status.port_name, test::number(m_cab.physics().EimicAnalog()));
	}
	std::string receive(std::string_view const Title, Packet const &Bytes)
	{
		auto &incoming{test::serial().incoming};
		incoming.insert(incoming.end(), 4, 0xEF);
		incoming.insert(incoming.end(), Bytes.begin(), Bytes.end());
		return poll(Title);
	}

	double masterController() { return m_cab.physics().EimicAnalog(); }

  private:
	test::UserFile m_file;
	test::Cab m_cab;
	std::unique_ptr<uart_input> m_input;
};

void incoming(std::size_t const Count, std::uint8_t const Byte)
{
	test::serial().incoming.insert(test::serial().incoming.end(), Count, Byte);
}

// a state of the train with every field away from those beside it
TTrain::state_t someState()
{
	TTrain::state_t state{};
	state.velocity = 83.4f;
	state.reservoir_pressure = 7.3f;
	state.pipe_pressure = 4.9f;
	state.brake_pressure = 2.1f;
	state.pantograph_pressure = 4.4f;
	state.hv_voltage = 3305.f;
	state.hv_current = {310.f, 155.f, 77.f};
	state.lv_voltage = 110.f;
	state.distance = 12.3456;
	state.radio_channel = 7;
	state.cab = 2;
	return state;
}

// one of the lamps of the train lit
void lightUp(TTrain::state_t &State, std::size_t const Lamp)
{
	std::array<std::uint8_t *, 32> const lamps{
	    &State.shp, &State.alerter, &State.radio_stop, &State.motor_resistors, &State.line_breaker, &State.ground_relay, &State.motor_overload, &State.motor_connectors, &State.wheelslip,
	    &State.converter_overload, &State.compressor_overload, &State.ventilator_overload, &State.motor_overload_threshold, &State.train_heating, &State.recorder_braking, &State.recorder_power,
	    &State.alerter_sound, &State.coupled_hv_voltage_relays, &State.springbrake_active, &State.epbrake_enabled, &State.dir_forward, &State.dir_backward, &State.doorleftallowed, &State.doorleftopened,
	    &State.doorrightallowed, &State.doorrightopened, &State.doorstepallowed, &State.battery, &State.emergencybrake, &State.lockpipe, &State.converter_off, &State.radio_channel};
	*lamps[Lamp % lamps.size()] = 1;
}

} // namespace

TEST_CASE("uart: the bindings of the pins and the levers")
{
	auto configuration{someConfiguration()};
	configuration.radiochannelenable = true;
	configuration.radiovolumeenable = true;
	configuration.dynamicenable = true;
	Uart uart{configuration};
	auto text{uart.poll("opened")};
	text += uart.receive("nothing pressed", {});
	text += uart.receive("pins of the first bytes", {0x03, 0x1e, 0, 0, 0, 0x80});
	text += uart.receive("still pressed", {0x03, 0x1e, 0, 0, 0, 0x80});
	text += uart.receive("let go", {});
	text += uart.receive("levers", {0, 0, 0, 0, 0, 0, 12, 0xfe, 0x34, 0x12, 0x78, 0x56, 0x5a, 200});
	text += uart.receive("levers at their ends", {0, 0, 0, 0, 0, 0, 255, 0x80, 0xff, 0xff, 0xff, 0xff, 0xff, 255});
	test::checkKept("uart_levers", text);
}

TEST_CASE("uart: the levers with ranges of their own, the master controller by its percentage")
{
	auto configuration{someConfiguration()};
	configuration.mainpercentage = true;
	configuration.mainbrakemin = 100.f;
	configuration.mainbrakemax = 1124.f;
	configuration.localbrakemin = 50.f;
	configuration.localbrakemax = 306.f;
	configuration.dynamicbrakemin = 5.f;
	configuration.dynamicbrakemax = 37.f;
	configuration.dynamicenable = true;
	Uart uart{configuration};
	auto text{uart.poll("opened")};
	for (auto const position : std::array<std::uint8_t, 6>{0, 1, 2, 50, 100, 101})
	{
		text += uart.receive(std::format("master at {}", position), {0, 0, 0, 0, 0, 0, position, 3, 0x20, 0x03, 0x90, 0x00, 0, 21});
	}
	test::checkKept("uart_ranges", text);
}

TEST_CASE("uart: nothing the settings leave out is sent")
{
	auto configuration{someConfiguration()};
	configuration.mainenable = false;
	configuration.scndenable = false;
	configuration.trainenable = false;
	configuration.localenable = false;
	Uart uart{configuration, ""};
	auto text{uart.poll("opened")};
	text += uart.receive("levers", {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14});
	test::checkKept("uart_left_out", text);
}

TEST_CASE("uart: the state of the train sent")
{
	auto configuration{someConfiguration()};
	configuration.debug = true;
	configuration.tachoscale = 1.5f;
	configuration.tankmax = 12.f;
	configuration.tankuart = 4095.f;
	Uart uart{configuration};
	simulation::Time.data() = {2026, 12, 2, 22, 13, 47, 5, 250};
	test::trainState() = someState();
	auto text{uart.poll("opened")};
	text += uart.poll("moving");
	text += uart.poll("not asked for more");
	for (std::size_t lamp = 0; lamp < 32; ++lamp)
	{
		test::trainState() = {};
		lightUp(test::trainState(), lamp);
		text += uart.receive(std::format("lamp {}", lamp), {});
	}
	test::trainState() = someState();
	test::trainState().hv_voltage = 250000.f; // beyond the scales
	test::trainState().cab = 0; // the engine room, the cab before stays
	Global.iPause = 1;
	text += uart.receive("paused", {});
	Global.iPause = 0;
	test::serial().outgoing = 12;
	text += uart.receive("the last packet still going out", {});
	test::checkKept("uart_state", text);
}

TEST_CASE("uart: the packets found again after a loss of their beginning")
{
	auto configuration{someConfiguration()};
	configuration.debug = true;
	Uart uart{configuration};
	auto text{uart.poll("opened")};
	incoming(19, 0x11);
	text += uart.poll("less than a packet");
	incoming(5, 0x11);
	incoming(4, 0xEF);
	incoming(16, 0x22);
	text += uart.poll("a preamble further on");
	text += uart.receive("in step", {0x01});
	incoming(90, 0x33);
	text += uart.poll("no preamble in sight");
	incoming(2, 0xEF);
	text += uart.poll("nor here");
	text += uart.poll("nor after it");
	test::checkKept("uart_lost_sync", text);
}

TEST_CASE("uart: a port which can't be opened or fails while it's used")
{
	std::string text;
	for (std::string_view const call : {"list", "open", "config", "flush", "write", "read", "waiting"})
	{
		Uart uart{someConfiguration()};
		test::serial().failing = {std::string{call}};
		text += uart.poll(std::format("{} fails", call));
		text += uart.poll("again");
		text += uart.receive("with a packet", {0x01});
		text += uart.receive("with another", {0x02});
		incoming(40, 0x44);
		text += uart.poll("out of step");
		test::serial().failing.clear();
		test::serial().incoming.clear();
		text += uart.poll("fails no more");
		text += uart.poll("at work");
	}
	test::checkKept("uart_failures", text);
}

TEST_CASE("uart: the power asked for in per cent goes with the port")
{
	auto configuration{someConfiguration()};
	configuration.mainpercentage = true;
	Uart uart{configuration};
	uart.poll("opened");
	uart.receive("master at 40", {0, 0, 0, 0, 0, 0, 40});
	REQUIRE(uart.masterController() == doctest::Approx(0.4));

	SUBCASE("the port is lost")
	{
		test::serial().failing = {"waiting", "open"};
		uart.poll("lost");
		uart.poll("still lost");
	}
	SUBCASE("the device is turned off in the settings")
	{
		UartStatus().enabled = false;
		uart.poll("turned off");
	}
	CHECK(uart.masterController() == 0.0);
}

TEST_CASE("uart: the power asked for in per cent stays when the port is back at once")
{
	auto configuration{someConfiguration()};
	configuration.mainpercentage = true;
	Uart uart{configuration};
	uart.poll("opened");
	uart.receive("master at 40", {0, 0, 0, 0, 0, 0, 40});
	test::serial().failing = {"waiting"};
	uart.poll("lost and opened again");
	CHECK(uart.masterController() == doctest::Approx(0.4));
	test::serial().failing.clear();
	uart.poll("at work");
	CHECK(uart.masterController() == doctest::Approx(0.4));
}

TEST_CASE("uart: a port lost while the next preamble is looked for")
{
	std::string text;
	for (auto const reads : {1, 4, 13, 14})
	{
		Uart uart{someConfiguration()};
		uart.poll("opened");
		incoming(28, 0x11);
		incoming(4, 0xEF);
		incoming(16, 0x22);
		test::serial().readsLeft = reads;
		text += uart.poll(std::format("lost after {} reads", reads));
		test::serial().readsLeft.reset();
		text += uart.poll("there again");
	}
	test::checkKept("uart_lost_midway", text);
}

TEST_CASE("uart: the port and its speed chosen in the settings of the game")
{
	auto configuration{someConfiguration()};
	configuration.port = "COM7";
	Uart uart{configuration};
	auto text{uart.poll("no such port")};
	text += uart.poll("nor now");
	UartStatus().selected_port_index = 0;
	text += uart.poll("the first port");
	text += uart.poll("at work");
	UartStatus().selected_baud_index = 4;
	text += uart.poll("slower");
	UartStatus().selected_port_index = 1;
	text += uart.poll("the second port");
	UartStatus().enabled = false;
	text += uart.poll("turned off");
	text += uart.poll("still off");
	UartStatus().enabled = true;
	text += uart.poll("turned on");
	simulation::Train = nullptr;
	text += uart.receive("no cab", {0x01});
	test::checkKept("uart_choice", text);
}

TEST_CASE("uart: with a pause between its polls it waits, and looks for the ports again after a second without one")
{
	auto configuration{someConfiguration()};
	configuration.port = "COM7";
	Uart uart{configuration};
	uart.poll("no such port");
	test::serial().ports.emplace_back("COM7");
	CHECK(UartStatus().available_ports.size() == 2);
	std::this_thread::sleep_for(std::chrono::milliseconds{1100});
	uart.poll("the port is there now");
	CHECK(UartStatus().available_ports.size() == 3);
	CHECK(UartStatus().is_connected);

	configuration.updatetime = 3600.f;
	Uart slow{configuration};
	slow.receive("too early", {0x01});
	CHECK(UartStatus().packets_received == 0);
	CHECK(test::serial().incoming.size() == 20);
}

TEST_CASE("uart: a pin no packet has isn't bound, and a command there isn't is never posted")
{
	Uart uart{someConfiguration(), "127 impulse sandboxactivate\n128 impulse sandboxactivate\n4000000000 impulse sandboxactivate\n-1 impulse sandboxactivate\n0 impulse nosuchcommand\n"};
	auto const opened{uart.poll("opened")};
	CHECK(contains(opened, "Uart binding for input pin 128 left out, the pins are 0 to 127"));
	CHECK(contains(opened, "Uart binding for input pin 4000000000 left out"));
	Packet pressed{};
	pressed.fill(0xff);
	auto const text{uart.receive("all pressed", pressed)};
	auto const first{text.find("sandboxactivate")};
	CHECK(first != std::string::npos);
	CHECK(text.find("sandboxactivate", first + 1) == std::string::npos);
	CHECK_FALSE(contains(text, "none"));
}

TEST_CASE("uart: a lever and a meter with no range set, and a value below the meter, give numbers in their ranges")
{
	auto configuration{someConfiguration()};
	configuration.mainbrakemin = 0.f;
	configuration.mainbrakemax = 0.f;
	configuration.localbrakemin = 100.f;
	configuration.localbrakemax = 100.f;
	configuration.pipemax = 0.f;
	Uart uart{configuration};
	test::trainState().hv_current = {-310.f, 0.f, 0.f};
	auto text{uart.poll("opened")};
	// bytes 9-10 and 15-16 after the preamble: the brake pipe and the first current
	CAPTURE(text);
	CHECK(contains(text, "sent ef ef ef ef 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00"));
	text = uart.receive("at zero", {});
	CHECK(contains(text, "trainbrakeset 0 0"));
	CHECK(contains(text, "independentbrakeset 0 0"));
	text = uart.receive("moved", {0, 0, 0, 0, 0, 0, 0, 0, 5, 0, 200, 0});
	CHECK(contains(text, "trainbrakeset 1 0"));
	CHECK(contains(text, "independentbrakeset 1 0"));
}

TEST_CASE("uart: a device which takes nothing doesn't hold the game up, and what it does is still taken")
{
	Uart uart{someConfiguration()};
	test::serial().deaf = true;
	auto const text{uart.poll("opened")};
	CHECK(contains(text, "nothing taken"));
	CHECK(contains(text, "doesn't take the state of the train"));
	CHECK(UartStatus().packets_sent == 0);
	auto const later{uart.receive("a button", {0x01})};
	CHECK(contains(later, "mastercontrollerincrease"));
	CHECK_FALSE(contains(later, "nothing taken"));
	// connected again, it's tried anew
	UartStatus().enabled = false;
	uart.poll("turned off");
	UartStatus().enabled = true;
	test::serial().deaf = false;
	uart.poll("turned on");
	uart.poll("at work");
	CHECK(UartStatus().packets_sent == 1);
}

TEST_CASE("uart: a device busy for a while gets the state of the train again")
{
	auto configuration{someConfiguration()};
	configuration.stallwait = 0.f; // tried at once
	Uart uart{configuration};
	test::serial().deaf = true;
	uart.poll("opened");
	auto const again{uart.poll("still busy")};
	CHECK(contains(again, "nothing taken"));
	CHECK_FALSE(contains(again, "doesn't take the state of the train")); // told once
	CHECK(UartStatus().packets_sent == 0);
	test::serial().deaf = false;
	CHECK(contains(uart.poll("ready"), "takes the state of the train again"));
	CHECK(UartStatus().packets_sent == 1);
}

TEST_CASE("uart: a speed which is no number shows as none")
{
	auto configuration{someConfiguration()};
	configuration.tachoscale = std::numeric_limits<float>::quiet_NaN();
	Uart uart{configuration};
	CHECK(contains(uart.poll("opened"), "sent ef ef ef ef 00 00 "));
}

TEST_CASE("uart: a silence in the middle of a preamble isn't taken for more of it")
{
	auto configuration{someConfiguration()};
	configuration.debug = true;
	Uart uart{configuration};
	uart.poll("opened");
	incoming(24, 0x11);
	incoming(1, 0xEF);
	auto const text{uart.poll("cut short")};
	CHECK(contains(text, "tired of trying"));
	CHECK_FALSE(contains(text, "uart: synced"));
}

TEST_CASE("uart: packets and states at random")
{
	std::mt19937 random{20261222}; // NOSONAR(cpp:S2245) seeded on purpose, the same draws in every run; nothing secret
	std::string text;
	for (auto run{test::runs(6, 1500)}; run > 0; --run)
	{
		auto configuration{someConfiguration()};
		for (auto *enabled : {&configuration.mainenable, &configuration.scndenable, &configuration.trainenable, &configuration.localenable, &configuration.radiovolumeenable, &configuration.radiochannelenable,
		                      &configuration.dynamicenable, &configuration.mainpercentage, &configuration.debug})
		{
			*enabled = random() % 2 == 0;
		}
		Uart uart{configuration};
		text += uart.poll("run");
		for (int step = 0; step < 12; ++step)
		{
			auto state{someState()};
			state.velocity = static_cast<float>(random() % 1000) / 8.f;
			state.hv_voltage = static_cast<float>(random() % 4000) + 0.25f;
			state.cab = static_cast<std::uint8_t>(random() % 3);
			lightUp(state, random());
			lightUp(state, random());
			test::trainState() = state;
			incoming(random() % 6 == 0 ? random() % 7 : 0, 0xEF);
			Packet packet{};
			for (auto &byte : packet)
			{
				byte = static_cast<std::uint8_t>(random());
			}
			text += uart.receive("step", packet);
		}
	}
	test::checkKept("uart_random", text);
}

#endif
