// stand-ins for libserialport: no port of the machine is ever touched

#include "stdafx.h"
#include "fake_serial.h"
#include "engine.h"

#ifdef WITH_UART

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <format>
#include <memory>
#include <span>
#include <string_view>
#include <thread>

struct sp_port
{
	std::string name;
};

struct sp_port_config
{
	int baud{0};
};

namespace {

bool fails(std::string_view const Call)
{
	return std::ranges::find(test::serial().failing, Call) != test::serial().failing.end();
}

sp_return outcome(std::string_view const Call)
{
	return fails(Call) ? SP_ERR_FAIL : SP_OK;
}

// the ports as sp_list_ports() gives them, up to a null one
struct Listed
{
	std::vector<sp_port> ports;
	std::vector<sp_port *> list;
};

Listed &listed()
{
	static Listed list;
	return list;
}

} // namespace

test::Serial &test::serial()
{
	static Serial serial;
	return serial;
}

test::SlowOpening &test::slowOpening()
{
	static SlowOpening opening;
	return opening;
}

sp_return sp_list_ports(sp_port ***list_ptr)
{
	auto &made{listed()};
	made = {};
	for (auto const &name : test::serial().ports)
	{
		made.ports.emplace_back(name);
	}
	for (auto &port : made.ports)
	{
		made.list.push_back(&port);
	}
	made.list.push_back(nullptr);
	*list_ptr = made.list.data();
	return outcome("list");
}
void sp_free_port_list(sp_port **) { listed() = {}; }
char *sp_get_port_name(sp_port const *port) { return const_cast<char *>(port->name.c_str()); } // NOSONAR(cpp:S859) the signature is libserialport's

sp_return sp_get_port_by_name(char const *portname, sp_port **port_ptr)
{
	if (std::ranges::find(test::serial().ports, portname) == test::serial().ports.end())
	{
		return SP_ERR_ARG;
	}
	*port_ptr = std::make_unique<sp_port>(portname).release(); // sp_free_port() takes it back
	return SP_OK;
}
void sp_free_port(sp_port *port) { std::unique_ptr<sp_port>{port}.reset(); }

sp_return sp_open(sp_port *port, sp_mode)
{
	if (auto &opening{test::slowOpening()}; opening.wanted)
	{
		++opening.underWay;
		while (opening.wanted)
		{
			std::this_thread::sleep_for(std::chrono::milliseconds{1});
		}
		--opening.underWay;
		return SP_ERR_FAIL;
	}
	test::note(std::format("port {} opened", port->name));
	return outcome("open");
}
sp_return sp_close(sp_port *port)
{
	test::note(std::format("port {} closed", port->name));
	return SP_OK;
}

sp_return sp_new_config(sp_port_config **config_ptr)
{
	static sp_port_config config;
	*config_ptr = &config;
	return outcome("config");
}
void sp_free_config(sp_port_config *) { /* the one there is stays */ }
sp_return sp_set_config_baudrate(sp_port_config *config, int const baudrate)
{
	config->baud = baudrate;
	return SP_OK;
}
sp_return sp_set_config_flowcontrol(sp_port_config *, sp_flowcontrol) { return SP_OK; }
sp_return sp_set_config_bits(sp_port_config *, int) { return SP_OK; }
sp_return sp_set_config_stopbits(sp_port_config *, int) { return SP_OK; }
sp_return sp_set_config_parity(sp_port_config *, sp_parity) { return SP_OK; }
sp_return sp_set_config_rts(sp_port_config *, sp_rts) { return SP_OK; }
sp_return sp_set_config_dtr(sp_port_config *, sp_dtr) { return SP_OK; }
sp_return sp_set_config(sp_port *port, sp_port_config const *config)
{
	test::note(std::format("port {} at {}", port->name, config->baud));
	return SP_OK;
}
sp_return sp_flush(sp_port *, sp_buffer) { return outcome("flush"); }
sp_return sp_drain(sp_port *) { return SP_OK; }
char *sp_last_error_message() { return nullptr; }
void sp_free_error_message(char *) { /* none is ever given */ }

sp_return sp_input_waiting(sp_port *)
{
	return fails("waiting") ? SP_ERR_FAIL : static_cast<sp_return>(test::serial().incoming.size());
}
sp_return sp_output_waiting(sp_port *) { return static_cast<sp_return>(test::serial().outgoing); }

sp_return sp_blocking_read(sp_port *, void *buf, std::size_t const count, unsigned int) // NOSONAR(cpp:S5008) the signature is libserialport's
{
	auto &incoming{test::serial().incoming};
	auto &readsleft{test::serial().readsLeft};
	if (fails("read"))
	{
		return SP_ERR_FAIL;
	}
	if (readsleft.has_value())
	{
		auto const left{*readsleft};
		--*readsleft;
		if (left <= 0)
		{
			return SP_ERR_FAIL;
		}
	}
	// as many bytes as there are, none once the time to wait for them is over
	auto const read{std::min(count, incoming.size())};
	std::ranges::copy_n(incoming.begin(), static_cast<std::ptrdiff_t>(read), static_cast<std::uint8_t *>(buf));
	incoming.erase(incoming.begin(), incoming.begin() + static_cast<std::ptrdiff_t>(read));
	return static_cast<sp_return>(read);
}

sp_return sp_blocking_write(sp_port *, void const *buf, std::size_t const count, unsigned int const timeout_ms) // NOSONAR(cpp:S5008) the signature is libserialport's
{
	if (test::serial().deaf)
	{
		// with no time given the real one waits for the device, however long that takes
		test::note(timeout_ms == 0 ? "waits for ever" : "nothing taken");
		return static_cast<sp_return>(0);
	}
	std::string text{"sent"};
	for (auto const byte : std::span{static_cast<std::uint8_t const *>(buf), count})
	{
		text += std::format(" {:02x}", byte);
	}
	test::note(text);
	return fails("write") ? SP_ERR_FAIL : static_cast<sp_return>(count);
}

#endif
