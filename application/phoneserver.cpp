/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/phoneserver.h"

#include "application/lanaddresses.h"

#include <asio.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <chrono>
#include <deque>
#include <exception>
#include <format>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <utility>

namespace
{

// a request with longer headers is dropped
std::size_t constexpr longestRequest{8 * 1024};
// connections held at once; more are refused
int constexpr mostConnections{64};
// messages waiting for a device which doesn't take them, before it is dropped
std::size_t constexpr longestQueue{32};
auto constexpr requestTime{std::chrono::seconds(10)};
auto constexpr pingTime{std::chrono::seconds(10)};

class Session;

// what the sessions share, touched by the thread of the server only (devices is read by others)
struct Hub
{
	std::string page;
	std::string timetable{"{}"};
	std::string state{"{}"};
	std::string screens{"[]"};
	// the last image of a screen as a jpeg, and its number among all of them
	struct Frame
	{
		std::string jpeg;
		std::uint64_t serial{0};
	};
	std::array<Frame, PhoneServer::mostScreens> frames;
	std::uint64_t serial{0};
	PhoneServer::Encoder encoder;
	std::atomic<std::uint64_t> watched{0};
	// a bit for each screen whose image waits for the encoder
	std::atomic<std::uint64_t> waiting{0};
	std::vector<std::weak_ptr<Session>> streams;
	std::atomic<std::size_t> devices{0};
	int connections{0};

	void Count();
	void Broadcast(std::string const &message);
};

std::string eventOf(std::string_view const name, std::string_view const data)
{
	return std::format("event: {}\ndata: {}\n\n", name, data);
}

std::string frameEvent(int const screen, std::uint64_t const serial)
{
	return eventOf("frame", std::format(R"({{"id":{},"v":{}}})", screen, serial));
}

// the number of a screen written in digits alone, -1 for anything else
int screenNumber(std::string_view const text)
{
	int number{-1};
	if (text.empty() || text.size() > 2 || false == std::ranges::all_of(text, [](char const c) { return c >= '0' && c <= '9'; }))
		return -1;
	std::from_chars(text.data(), text.data() + text.size(), number);
	return number < PhoneServer::mostScreens ? number : -1;
}

std::string responseOf(std::string_view const status, std::string_view const type, std::string_view const body)
{
	return std::format("HTTP/1.1 {}\r\nContent-Type: {}\r\nContent-Length: {}\r\nCache-Control: no-store\r\n"
	                   "X-Content-Type-Options: nosniff\r\nConnection: close\r\n\r\n{}",
	                   status, type, body.size(), body);
}

class Session : public std::enable_shared_from_this<Session>
{
  public:
	Session(asio::ip::tcp::socket accepted, Hub &shared, asio::ip::address_v4 peer) : socket{std::move(accepted)}, deadline{socket.get_executor()}, hub{shared}, address{peer} { ++hub.connections; }
	~Session() { --hub.connections; }
	Session(Session const &) = delete;
	Session &operator=(Session const &) = delete;

	void Start()
	{
		deadline.expires_after(requestTime);
		deadline.async_wait([self = shared_from_this()](asio::error_code const &error) {
			if (false == static_cast<bool>(error) && false == self->streaming)
				self->Close();
		});
		asio::async_read_until(socket, incoming, "\r\n\r\n", [self = shared_from_this()](asio::error_code const &error, std::size_t const length) { self->received(error, length); });
	}

	void Send(std::string message)
	{
		if (closed)
			return;
		if (outgoing.size() >= longestQueue)
		{
			Close();
			return;
		}
		outgoing.push_back(std::move(message));
		if (outgoing.size() == 1)
			write();
	}

	void Close()
	{
		if (std::exchange(closed, true))
			return;
		asio::error_code ignored;
		socket.shutdown(asio::ip::tcp::socket::shutdown_both, ignored);
		socket.close(ignored);
		deadline.cancel();
		if (streaming)
			hub.Count();
	}

	bool Watching() const { return streaming && false == closed; }
	asio::ip::address_v4 Peer() const { return address; }
	// the screen the device shows, -1 for none
	int Screen() const { return screen; }

  private:
	void received(asio::error_code const &error, std::size_t const length)
	{
		if (error)
		{
			Close();
			return;
		}
		auto const begin{asio::buffers_begin(incoming.data())};
		std::string const request(begin, begin + static_cast<std::ptrdiff_t>(length));
		auto const line{std::string_view{request}.substr(0, request.find("\r\n"))};
		auto const methodEnd{line.find(' ')};
		auto const targetEnd{line.rfind(' ')};
		if (methodEnd == std::string_view::npos || targetEnd <= methodEnd || false == line.substr(targetEnd + 1).starts_with("HTTP/1."))
		{
			Send(responseOf("400 Bad Request", "text/plain", "bad request"));
			return;
		}
		if (line.substr(0, methodEnd) != "GET")
		{
			Send(responseOf("405 Method Not Allowed", "text/plain", "only GET"));
			return;
		}
		auto const target{line.substr(methodEnd + 1, targetEnd - methodEnd - 1)};
		auto const question{target.find('?')};
		route(target.substr(0, question), question == std::string_view::npos ? std::string_view{} : target.substr(question + 1));
	}

	void route(std::string_view const path, std::string_view const query)
	{
		if (path == "/" || path == "/rozklad" || path == "/ekran")
			Send(responseOf("200 OK", "text/html; charset=utf-8", hub.page));
		else if (path == "/api/timetable.json")
			Send(responseOf("200 OK", "application/json; charset=utf-8", std::format(R"({{"timetable":{},"state":{}}})", hub.timetable, hub.state)));
		else if (path == "/events")
			stream(query.starts_with("screen=") ? screenNumber(query.substr(7)) : -1);
		else if (path.starts_with("/screen/") && path.ends_with(".jpg"))
			image(screenNumber(path.substr(8, path.size() - 12)));
		else
			Send(responseOf("404 Not Found", "text/plain", "not found"));
	}

	void image(int const number)
	{
		if (number < 0 || hub.frames[number].jpeg.empty())
			Send(responseOf("404 Not Found", "text/plain", "not found"));
		else
			Send(responseOf("200 OK", "image/jpeg", hub.frames[number].jpeg));
	}

	void stream(int const watchedScreen)
	{
		screen = watchedScreen;
		streaming = true;
		deadline.cancel();
		hub.streams.push_back(weak_from_this());
		hub.Count();
		Send("HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nCache-Control: no-cache\r\nX-Accel-Buffering: no\r\n"
		     "X-Content-Type-Options: nosniff\r\nConnection: keep-alive\r\n\r\nretry: 2000\n\n");
		Send(eventOf("timetable", hub.timetable));
		Send(eventOf("state", hub.state));
		Send(eventOf("screens", hub.screens));
		if (screen >= 0 && false == hub.frames[screen].jpeg.empty())
			Send(frameEvent(screen, hub.frames[screen].serial));
		watchForClose();
	}

	// a device watching sends nothing more; the read ends when it goes away
	void watchForClose()
	{
		socket.async_read_some(asio::buffer(ignoredInput), [self = shared_from_this()](asio::error_code const &error, std::size_t) {
			if (error)
				self->Close();
			else
				self->watchForClose();
		});
	}

	void write()
	{
		asio::async_write(socket, asio::buffer(outgoing.front()), [self = shared_from_this()](asio::error_code const &error, std::size_t) {
			if (error || self->closed)
			{
				self->Close();
				return;
			}
			self->outgoing.pop_front();
			if (false == self->outgoing.empty())
				self->write();
			else if (false == self->streaming)
				self->Close();
		});
	}

	asio::ip::tcp::socket socket;
	asio::steady_timer deadline;
	asio::streambuf incoming{longestRequest};
	std::array<char, 128> ignoredInput{};
	std::deque<std::string> outgoing;
	Hub &hub;
	asio::ip::address_v4 address;
	bool streaming{false};
	bool closed{false};
	int screen{-1};
};

void Hub::Count()
{
	std::vector<asio::ip::address_v4> machines;
	std::uint64_t screensWatched{0};
	std::erase_if(streams, [&machines, &screensWatched](std::weak_ptr<Session> const &stream) {
		auto const session{stream.lock()};
		if (session == nullptr || false == session->Watching())
			return true;
		if (std::ranges::find(machines, session->Peer()) == machines.end())
			machines.push_back(session->Peer());
		if (session->Screen() >= 0)
			screensWatched |= std::uint64_t{1} << session->Screen();
		return false;
	});
	devices = machines.size();
	watched = screensWatched;
}

void Hub::Broadcast(std::string const &message)
{
	// a copy: a session dropped for not keeping up leaves the list
	auto const watching{streams};
	for (auto const &stream : watching)
		if (auto const session{stream.lock()})
			session->Send(message);
}

// opens the acceptor on the port. returns why it couldn't, empty when it listens
std::string listenOn(asio::ip::tcp::acceptor &acceptor, asio::ip::address_v4 const &address, std::uint16_t const port)
{
	asio::ip::tcp::endpoint const endpoint{address, port};
	asio::error_code error;
	acceptor.open(endpoint.protocol(), error);
#ifdef _WIN32
	// without it another program could bind the same port and take the connections
	if (false == static_cast<bool>(error))
	{
		BOOL const exclusive{TRUE};
		if (setsockopt(acceptor.native_handle(), SOL_SOCKET, SO_EXCLUSIVEADDRUSE, reinterpret_cast<char const *>(&exclusive), sizeof(exclusive)) != 0)
			error.assign(WSAGetLastError(), asio::error::get_system_category());
	}
#else
	// a restarted simulator gets its port back at once
	if (false == static_cast<bool>(error))
		acceptor.set_option(asio::ip::tcp::acceptor::reuse_address(true), error);
#endif
	if (false == static_cast<bool>(error))
		acceptor.bind(endpoint, error);
	if (false == static_cast<bool>(error))
		acceptor.listen(asio::socket_base::max_listen_connections, error);
	if (false == static_cast<bool>(error))
		return {};
	asio::error_code ignored;
	acceptor.close(ignored);
	return std::format("port {}: {}", port, error.message());
}

} // namespace

struct PhoneServer::State
{
	// first, so that it outlives the sessions, which go with the context
	Hub hub;
	asio::io_context context;
	asio::ip::tcp::acceptor acceptor{context};
	asio::steady_timer retry{context};
	asio::steady_timer ping{context};
	std::uint16_t port{0};
	std::vector<std::string> rejected;
	// last, so that it's joined before the rest goes
	std::jthread thread;

	void Accept()
	{
		acceptor.async_accept([this](asio::error_code const &error, asio::ip::tcp::socket accepted) {
			if (error == asio::error::operation_aborted)
				return;
			if (static_cast<bool>(error))
			{
				// a failed accept doesn't end the listening: it's tried again a moment later, not at once
				retry.expires_after(std::chrono::milliseconds(100));
				retry.async_wait([this](asio::error_code const &waited) {
					if (false == static_cast<bool>(waited))
						Accept();
				});
				return;
			}
			admit(std::move(accepted));
			Accept();
		});
	}

	void admit(asio::ip::tcp::socket accepted)
	{
		asio::error_code error;
		auto const peer{accepted.remote_endpoint(error)};
		if (error || false == peer.address().is_v4() || false == lan::IsLocalPeer(peer.address().to_v4().to_uint()) || hub.connections >= mostConnections)
			return; // the socket closes as it goes
		std::make_shared<Session>(std::move(accepted), hub, peer.address().to_v4())->Start();
	}

	// keeps the streams open through quiet times and finds the devices which went without a word
	void Ping()
	{
		ping.expires_after(pingTime);
		ping.async_wait([this](asio::error_code const &error) {
			if (error)
				return;
			hub.Broadcast(": ping\n\n");
			Ping();
		});
	}
};

PhoneServer::PhoneServer(std::uint16_t const port, int const attempts, std::string page, bool const localOnly, Encoder encoder) : impl{std::make_unique<State>()}
{
	impl->hub.encoder = std::move(encoder);
	auto const address{localOnly ? asio::ip::address_v4::loopback() : asio::ip::address_v4::any()};
	impl->hub.page = std::move(page);
	auto listening{false};
	for (auto attempt{0}; attempt < attempts && false == listening && port + attempt <= 0xFFFF; ++attempt)
	{
		auto reason{listenOn(impl->acceptor, address, static_cast<std::uint16_t>(port + attempt))};
		listening = reason.empty();
		if (false == listening)
			impl->rejected.push_back(std::move(reason));
	}
	if (false == listening)
	{
		std::string reasons;
		for (auto const &reason : impl->rejected)
			reasons += (reasons.empty() ? "" : "; ") + reason;
		throw std::runtime_error{reasons};
	}
	impl->port = impl->acceptor.local_endpoint().port();
	impl->Accept();
	impl->Ping();
	impl->thread = std::jthread{[state = impl.get()]() {
		// a failure in one connection doesn't take the server, or the game, down
		while (false == state->context.stopped())
		{
			try
			{
				state->context.run();
			}
			catch (std::exception const &)
			{
				// the handler which threw is gone; the rest goes on
			}
		}
	}};
}

PhoneServer::~PhoneServer()
{
	impl->context.stop();
}

std::uint16_t PhoneServer::Port() const
{
	return impl->port;
}

std::vector<std::string> const &PhoneServer::Rejected() const
{
	return impl->rejected;
}

void PhoneServer::PublishTimetable(std::string json)
{
	asio::post(impl->context, [state = impl.get(), text = std::move(json)]() mutable {
		if (text == state->hub.timetable)
			return;
		state->hub.timetable = std::move(text);
		state->hub.Broadcast(eventOf("timetable", state->hub.timetable));
	});
}

void PhoneServer::PublishState(std::string json)
{
	asio::post(impl->context, [state = impl.get(), text = std::move(json)]() mutable {
		if (text == state->hub.state)
			return;
		state->hub.state = std::move(text);
		state->hub.Broadcast(eventOf("state", state->hub.state));
	});
}

void PhoneServer::PublishScreens(std::string json)
{
	asio::post(impl->context, [state = impl.get(), text = std::move(json)]() mutable {
		if (text == state->hub.screens)
			return;
		state->hub.screens = std::move(text);
		state->hub.frames = {};
		state->hub.Broadcast(eventOf("screens", state->hub.screens));
	});
}

void PhoneServer::PublishFrame(int const screen, ScreenImage image)
{
	if (screen < 0 || screen >= mostScreens)
		return;
	auto const bit{std::uint64_t{1} << screen};
	impl->hub.waiting |= bit;
	asio::post(impl->context, [state = impl.get(), screen, bit, picture = std::move(image)]() {
		auto &hub{state->hub};
		if (false == static_cast<bool>(hub.encoder))
			return;
		hub.frames[screen] = {hub.encoder(picture), ++hub.serial};
		hub.waiting &= ~bit;
		auto const message{frameEvent(screen, hub.serial)};
		auto const watching{hub.streams};
		for (auto const &stream : watching)
			if (auto const session{stream.lock()}; session != nullptr && session->Screen() == screen)
				session->Send(message);
	});
}

bool PhoneServer::Ready(int const screen) const
{
	return screen >= 0 && screen < mostScreens && (impl->hub.waiting & (std::uint64_t{1} << screen)) == 0;
}

std::uint64_t PhoneServer::Watched() const
{
	return impl->hub.watched;
}

std::size_t PhoneServer::Devices() const
{
	return impl->hub.devices;
}
