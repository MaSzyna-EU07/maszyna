/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/diagnosticserver.h"

#include <asio.hpp>

#include <chrono>
#include <cstddef>
#include <deque>
#include <exception>
#include <format>
#include <mutex>
#include <sstream>
#include <thread>
#include <utility>

namespace
{

// a line longer than this drops the connection, so a tool gone wrong can't fill the memory
std::size_t constexpr longestLine{64 * 1024};

// what the thread of the server shares with the main thread
struct Inbox
{
	asio::io_context &context;
	std::mutex mutex;
	std::vector<DiagnosticRequest> received;
	// numbers the connections, on the thread of the server
	std::uint64_t connections{0};
};

// the request line of http, which a web page sends: such a connection is closed before any line of it is run
bool isHttp(std::string_view const line)
{
	return line.ends_with(" HTTP/1.0") || line.ends_with(" HTTP/1.1");
}

class Connection : public std::enable_shared_from_this<Connection>
{
  public:
	Connection(asio::ip::tcp::socket accepted, Inbox &inbox) : socket{std::move(accepted)}, owner{inbox}, number{++inbox.connections} {}

	void Read()
	{
		asio::async_read_until(socket, incoming, '\n', [self = shared_from_this()](asio::error_code const &error, std::size_t const length) { self->received(error, length); });
	}

  private:
	void received(asio::error_code const &error, std::size_t const length)
	{
		if (error)
		{
			// closed by the tool, or a line too long: the connection ends with the last handler holding it, and the main
			// thread lets go of what the tool held down
			std::scoped_lock const lock{owner.mutex};
			owner.received.emplace_back(std::string{}, [](std::string const &) { /* nobody to answer */ }, true, number);
			return;
		}
		auto const begin{asio::buffers_begin(incoming.data())};
		std::string line(begin, begin + static_cast<std::ptrdiff_t>(length));
		incoming.consume(length);
		while (false == line.empty() && (line.back() == '\n' || line.back() == '\r'))
			line.pop_back();
		// only the first line of a connection: a later one (text a tool types) may end so too
		if (std::exchange(first, false) && isHttp(line))
		{
			asio::error_code ignored;
			socket.close(ignored);
			received(asio::error::connection_aborted, 0);
			return;
		}
		auto answer{[self = shared_from_this()](std::string const &text) {
			asio::post(self->owner.context, [self, reply = text + '\n']() mutable { self->send(std::move(reply)); });
		}};
		{
			std::scoped_lock const lock{owner.mutex};
			owner.received.emplace_back(std::move(line), std::move(answer), false, number);
		}
		Read();
	}

	void send(std::string reply)
	{
		outgoing.push_back(std::move(reply));
		if (outgoing.size() == 1)
			write();
	}

	void write()
	{
		asio::async_write(socket, asio::buffer(outgoing.front()), [self = shared_from_this()](asio::error_code const &error, std::size_t) {
			if (error)
				return;
			self->outgoing.pop_front();
			if (false == self->outgoing.empty())
				self->write();
		});
	}

	asio::ip::tcp::socket socket;
	asio::streambuf incoming{longestLine};
	std::deque<std::string> outgoing;
	Inbox &owner;
	std::uint64_t number;
	bool first{true};
};

} // namespace

struct DiagnosticServer::State
{
	asio::io_context context;
	asio::executor_work_guard<asio::io_context::executor_type> work{asio::make_work_guard(context)};
	asio::ip::tcp::acceptor acceptor{context};
	asio::steady_timer retry{context};
	Inbox inbox{context};
	std::uint16_t port{0};
	// last, so that it's joined before the rest goes
	std::jthread thread;

	void Accept()
	{
		acceptor.async_accept([this](asio::error_code const &error, asio::ip::tcp::socket accepted) {
			if (error == asio::error::operation_aborted)
				return;
			if (false == static_cast<bool>(error))
			{
				std::make_shared<Connection>(std::move(accepted), inbox)->Read();
				Accept();
				return;
			}
			// a failed accept (no file handle left) doesn't end the listening: it's tried again a moment later, not at once
			retry.expires_after(std::chrono::milliseconds(100));
			retry.async_wait([this](asio::error_code const &waited) {
				if (false == static_cast<bool>(waited))
					Accept();
			});
		});
	}
};

DiagnosticServer::DiagnosticServer(std::uint16_t const port) : impl{std::make_unique<State>()}
{
	asio::ip::tcp::endpoint const endpoint{asio::ip::address_v4::loopback(), port};
	impl->acceptor.open(endpoint.protocol());
#ifndef _WIN32
	// a restarted simulator gets its port back at once; on Windows the option would let another program bind the port too
	impl->acceptor.set_option(asio::ip::tcp::acceptor::reuse_address(true));
#endif
	impl->acceptor.bind(endpoint);
	impl->acceptor.listen();
	impl->port = impl->acceptor.local_endpoint().port();
	impl->Accept();
	impl->thread = std::jthread{[context = &impl->context]() { context->run(); }};
}

DiagnosticServer::~DiagnosticServer()
{
	impl->context.stop();
}

std::uint16_t DiagnosticServer::Port() const
{
	return impl->port;
}

std::vector<DiagnosticRequest> DiagnosticServer::Take()
{
	std::scoped_lock const lock{impl->inbox.mutex};
	return std::exchange(impl->inbox.received, {});
}

std::optional<DiagnosticHold> DiagnosticHoldOf(std::string_view const line)
{
	std::istringstream words{std::string{line}};
	std::string name;
	std::string target;
	words >> name >> target;
	if (name == "press" || name == "release")
		return DiagnosticHold{std::format("key {}", target), std::format("release {}", target), name == "press"};
	if (name == "button")
	{
		// as scripted_input reads it: a button without release is pressed
		std::string action;
		words >> action;
		return DiagnosticHold{std::format("button {}", target), std::format("button {} release", target), action != "release"};
	}
	if (name == "command")
	{
		std::string first;
		std::string second;
		std::string action;
		words >> first >> second >> action;
		if (action == "press" || action == "release")
			return DiagnosticHold{std::format("command {}", target), std::format("command {} {} {} release", target, first, second), action == "press"};
	}
	return std::nullopt;
}
