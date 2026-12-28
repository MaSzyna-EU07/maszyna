/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "network/server/websocketserver.h"

#include <asio.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <deque>
#include <exception>
#include <format>
#include <map>
#include <stdexcept>
#include <utility>
#include <vector>

#include "network/server/serverlimits.h"
#include "network/server/websocketframes.h"

namespace network::mp_server
{

namespace
{

using Tcp = asio::ip::tcp;

constexpr std::size_t mostSockets{1024};
constexpr std::size_t mostSocketsPerAddress{64};
constexpr std::size_t requestBytes{8 * 1024};
constexpr std::chrono::seconds requestTime{10};
constexpr std::chrono::seconds closeTime{2}; // for the client to answer the closing frame, and for all of them at the end
constexpr std::chrono::milliseconds tickTime{100};
// what waits for a client which doesn't read fast enough: past the first the states are left out, past the other it's disconnected
constexpr std::size_t slowBytes{512 * 1024};
constexpr std::size_t lostBytes{8 * 1024 * 1024};
constexpr std::size_t framesPerWrite{64};
constexpr int hashingThreads{2};
constexpr std::size_t mostHashesWaiting{32};

class Session;

bool isOfThisMachine(std::string const &text)
{
	asio::error_code error;
	auto const address{asio::ip::make_address(text, error)};
	if (error)
	{
		return false;
	}
	bool const mapped{address.is_v6() && address.to_v6().is_v4_mapped()};
	return mapped ? asio::ip::make_address_v4(asio::ip::v4_mapped, address.to_v6()).is_loopback() : address.is_loopback();
}

// what the sessions share
struct Hub
{
	std::map<ConnectionId, std::shared_ptr<Session>> sessions;
	std::map<std::string, std::size_t, std::less<>> perAddress;
	GameServer *game{nullptr};
	bool behindProxy{false};

	// whether what a connection from the address tells of its own is believed: it's the proxy, not a player who went around it
	bool IsProxy(std::string const &address) const { return behindProxy && isOfThisMachine(address); }
};

struct Frame
{
	std::string head;
	SharedText payload; // none for one which is whole in the head
	std::size_t Size() const { return head.size() + (payload != nullptr ? payload->size() : 0); }
};

// one connection. everything runs on the thread of the server
class Session : public std::enable_shared_from_this<Session>
{
  public:
	Session(Tcp::socket accepted, Hub &newHub, ConnectionId const newId, std::string const &peer) :
	    socket(std::move(accepted)), timer(socket.get_executor()), hub(newHub), id(newId), address(peer), socketKey(AddressKey(peer))
	{
		++hub.perAddress[socketKey];
	}
	~Session()
	{
		if (auto const count{hub.perAddress.find(socketKey)}; count != hub.perAddress.end() && --count->second == 0)
		{
			hub.perAddress.erase(count);
		}
	}
	Session(Session const &) = delete;
	Session &operator=(Session const &) = delete;

	void Start()
	{
		asio::error_code ignored;
		socket.set_option(Tcp::no_delay(true), ignored);
		endAfter(requestTime);
		asio::async_read_until(socket, asio::dynamic_buffer(request, requestBytes), "\r\n\r\n", [self = shared_from_this()](asio::error_code const &error, std::size_t const bytes) {
			if (error)
			{
				self->End();
				return;
			}
			self->upgrade(bytes);
		});
	}

	void Send(SharedText const &text, bool const droppable)
	{
		if (closing || ended || (droppable && queued > slowBytes))
		{
			return;
		}
		push({FrameHead(Opcode::text, text->size()), text});
	}

	// what waits is sent first
	void Close(std::uint16_t const code, std::string_view const reason)
	{
		if (closing || ended)
		{
			return;
		}
		push({CloseFrame(code, reason), nullptr});
		closing = true;
		endAfter(closeTime);
	}

	void Ping()
	{
		if (false == open || closing)
		{
			return;
		}
		if (missed >= missedAnswers)
		{
			End();
			return;
		}
		++missed;
		push({FrameHead(Opcode::ping, 0), nullptr});
	}

	// the game is told later, not from within what it's doing now
	void End()
	{
		if (std::exchange(ended, true))
		{
			return;
		}
		asio::error_code ignored;
		timer.cancel();
		socket.shutdown(Tcp::socket::shutdown_both, ignored);
		socket.close(ignored);
		asio::post(timer.get_executor(), [self = shared_from_this()]() {
			self->hub.sessions.erase(self->id);
			if (self->open)
			{
				self->hub.game->Closed(self->id);
			}
		});
	}

  private:
	void endAfter(std::chrono::seconds const time)
	{
		timer.expires_after(time);
		timer.async_wait([self = shared_from_this()](asio::error_code const &error) {
			if (false == static_cast<bool>(error))
			{
				self->End();
			}
		});
	}

	void upgrade(std::size_t const headBytes)
	{
		auto const asked{ReadUpgrade(std::string_view{request}.substr(0, headBytes))};
		auto early{request.substr(headBytes)};
		request.clear();
		push({UpgradeAnswer(asked), nullptr});
		if (asked.status != 101)
		{
			closing = true;
			endAfter(closeTime);
			return;
		}
		timer.cancel();
		open = true;
		if (hub.IsProxy(address) && false == asked.forwardedFor.empty())
		{
			asio::error_code error;
			auto const forwarded{asio::ip::make_address(asked.forwardedFor, error)};
			address = error ? address : forwarded.to_string();
		}
		hub.game->Connected(id, address);
		take(early);
		read();
	}

	void read()
	{
		if (ended)
		{
			return;
		}
		socket.async_read_some(asio::buffer(incoming), [self = shared_from_this()](asio::error_code const &error, std::size_t const bytes) {
			if (error)
			{
				self->End();
				return;
			}
			self->take({self->incoming.data(), bytes});
			self->read();
		});
	}

	void take(std::string_view const bytes)
	{
		for (auto const &input : reader.Read(bytes))
		{
			if (ended)
			{
				return;
			}
			handle(input);
		}
		if (reader.Error().has_value())
		{
			Close(*reader.Error(), "Protocol error");
		}
	}

	void handle(FrameReader::Input const &input)
	{
		using enum Opcode;
		// in the budget of the connection as the messages are; past it the game closes the connection
		if ((input.opcode == ping || input.opcode == pong) && false == closing)
		{
			hub.game->ReceivedControl(id, input.text.size());
		}
		switch (input.opcode)
		{
		case text:
			if (false == closing)
			{
				hub.game->Received(id, input.text);
			}
			break;
		case ping:
			if (false == closing)
			{
				push({FrameHead(pong, input.text.size()) + input.text, nullptr});
			}
			break;
		case pong:
			missed = 0;
			break;
		default:
			if (closing)
			{
				End(); // it answered
				return;
			}
			Close(1000, {});
			break;
		}
	}

	void push(Frame frame)
	{
		if (ended)
		{
			return;
		}
		// whatever it is: a client which doesn't read doesn't fill the memory
		if (queued > lostBytes)
		{
			End();
			return;
		}
		queued += frame.Size();
		frames.push_back(std::move(frame));
		if (writing == 0)
		{
			write();
		}
	}

	void write()
	{
		writing = std::min(frames.size(), framesPerWrite);
		std::vector<asio::const_buffer> buffers;
		buffers.reserve(2 * writing);
		for (std::size_t i = 0; i < writing; ++i)
		{
			buffers.push_back(asio::buffer(frames[i].head));
			if (frames[i].payload != nullptr)
			{
				buffers.push_back(asio::buffer(*frames[i].payload));
			}
		}
		asio::async_write(socket, buffers, [self = shared_from_this()](asio::error_code const &error, std::size_t const bytes) { self->written(error, bytes); });
	}

	void written(asio::error_code const &error, std::size_t const bytes)
	{
		if (error)
		{
			End();
			return;
		}
		queued -= bytes;
		frames.erase(frames.begin(), frames.begin() + static_cast<std::ptrdiff_t>(writing));
		writing = 0;
		if (false == frames.empty())
		{
			write();
		}
		else if (closing)
		{
			// the client has the rest, its answer is waited for
			asio::error_code ignored;
			socket.shutdown(Tcp::socket::shutdown_send, ignored);
		}
	}

	Tcp::socket socket;
	asio::steady_timer timer; // of the request and of the closing
	Hub &hub;
	ConnectionId id;
	std::string address;
	std::string socketKey;
	std::string request;
	std::array<char, 16 * 1024> incoming{};
	FrameReader reader;
	std::deque<Frame> frames; // the first ones are being written
	std::size_t writing{0};
	std::size_t queued{0}; // bytes
	int missed{0}; // pings without an answer
	bool open{false}; // the game knows of it
	bool closing{false};
	bool ended{false};
};

} // namespace

struct WebSocketServer::State : Outbox, Worker
{
	Hub hub; // first, so that it outlives the sessions, some of which go with the context
	asio::io_context context;
	Tcp::acceptor acceptor{context};
	asio::steady_timer retry{context};
	asio::steady_timer tick{context};
	asio::steady_timer heartbeat{context};
	asio::steady_timer ending{context};
	asio::signal_set signals{context};
	Log log;
	ConnectionId lastId{0};
	std::size_t hashesWaiting{0};
	bool stopping{false};
	// last, so that it's joined before the rest goes
	asio::thread_pool pool{hashingThreads};

	void Send(ConnectionId const connection, SharedText const &text, bool const droppable) override
	{
		if (auto const session{hub.sessions.find(connection)}; session != hub.sessions.end())
		{
			session->second->Send(text, droppable);
		}
	}

	void Close(ConnectionId const connection, std::uint16_t const code, std::string_view const reason) override
	{
		if (auto const session{hub.sessions.find(connection)}; session != hub.sessions.end())
		{
			session->second->Close(code, reason);
		}
	}

	bool Run(std::function<void()> work, std::function<void(bool)> then) override
	{
		if (hashesWaiting >= mostHashesWaiting)
		{
			return false;
		}
		++hashesWaiting;
		asio::post(pool, [this, work = std::move(work), then = std::move(then)]() mutable {
			bool done{true};
			try
			{
				work();
			}
			catch (std::exception const &)
			{
				done = false;
			}
			asio::post(context, [this, done, then = std::move(then)]() {
				--hashesWaiting;
				then(done);
			});
		});
		return true;
	}

	void Listen(WebSocketServerSettings const &settings)
	{
		asio::error_code error;
		auto const address{asio::ip::make_address(settings.address == "localhost" ? "127.0.0.1" : settings.address, error)};
		if (error)
		{
			throw std::runtime_error(std::format("\"{}\" isn't an address of an interface, such as 127.0.0.1 or 0.0.0.0", settings.address)); // NOSONAR: cpp:S112 - for the user, who has only the text
		}
		Tcp::endpoint const endpoint{address, settings.port};
		acceptor.open(endpoint.protocol(), error);
#ifdef _WIN32
		// without it another program could bind the same port and take the connections
		if (BOOL const exclusive{TRUE};
		    false == static_cast<bool>(error) && setsockopt(acceptor.native_handle(), SOL_SOCKET, SO_EXCLUSIVEADDRUSE, reinterpret_cast<char const *>(&exclusive), sizeof(exclusive)) != 0)
		{
			error.assign(WSAGetLastError(), asio::error::get_system_category());
		}
#else
		// a restarted server gets its port back at once
		if (false == static_cast<bool>(error))
		{
			acceptor.set_option(Tcp::acceptor::reuse_address(true), error);
		}
#endif
		if (false == static_cast<bool>(error) && address.is_v6())
		{
			acceptor.set_option(asio::ip::v6_only(false), error); // :: takes IPv4 too
		}
		if (false == static_cast<bool>(error))
		{
			acceptor.bind(endpoint, error);
		}
		if (false == static_cast<bool>(error))
		{
			acceptor.listen(asio::socket_base::max_listen_connections, error);
		}
		if (error)
		{
			throw std::runtime_error(std::format("can't listen on {} port {}: {}", settings.address, settings.port, error.message())); // NOSONAR: cpp:S112 - as above
		}
	}

	void Accept()
	{
		acceptor.async_accept([this](asio::error_code const &error, Tcp::socket accepted) {
			if (error == asio::error::operation_aborted || stopping)
			{
				return;
			}
			if (error)
			{
				// out of files, say: tried again a moment later, not at once
				retry.expires_after(tickTime);
				retry.async_wait([this](asio::error_code const &waited) {
					if (false == static_cast<bool>(waited))
					{
						Accept();
					}
				});
				return;
			}
			// first: whatever comes of this connection, the next one is waited for
			Accept();
			admit(std::move(accepted));
		});
	}

	void admit(Tcp::socket accepted)
	{
		asio::error_code error;
		auto const peer{accepted.remote_endpoint(error)};
		if (error || hub.sessions.size() >= mostSockets)
		{
			return; // it closes as it goes
		}
		auto const address{peer.address().to_string()};
		auto const held{hub.perAddress.find(AddressKey(address))};
		if (false == hub.IsProxy(address) && held != hub.perAddress.end() && held->second >= mostSocketsPerAddress)
		{
			return;
		}
		++lastId;
		auto const session{std::make_shared<Session>(std::move(accepted), hub, lastId, address)};
		hub.sessions.try_emplace(lastId, session);
		session->Start();
	}

	void Tick()
	{
		tick.expires_after(tickTime);
		tick.async_wait([this](asio::error_code const &error) {
			if (error)
			{
				return;
			}
			Tick();
			hub.game->Tick();
		});
	}

	void Heartbeat()
	{
		heartbeat.expires_after(std::chrono::seconds(static_cast<int>(heartbeatSeconds)));
		heartbeat.async_wait([this](asio::error_code const &error) {
			if (error)
			{
				return;
			}
			Heartbeat();
			for (auto const &[id, session] : hub.sessions)
			{
				session->Ping();
			}
		});
	}

	void BeginEnd()
	{
		if (std::exchange(stopping, true))
		{
			return;
		}
		asio::error_code ignored;
		acceptor.close(ignored);
		hub.game->Stopping();
		for (auto const &[id, session] : hub.sessions)
		{
			session->Close(1001, "The server is stopping");
		}
		ending.expires_after(hub.sessions.empty() ? std::chrono::seconds{0} : closeTime);
		ending.async_wait([this](asio::error_code const &) { context.stop(); });
	}
};

WebSocketServer::WebSocketServer(WebSocketServerSettings settings) : state(std::make_unique<State>())
{
	state->hub.behindProxy = settings.behindProxy;
	state->Listen(settings);
	state->log = std::move(settings.log);
}

WebSocketServer::~WebSocketServer()
{
	// the hashes under way give their results to the context, which has to be there, as it has to for the sockets of the sessions
	state->pool.join();
	state->hub.sessions.clear();
}

Outbox &WebSocketServer::Out()
{
	return *state;
}

Worker &WebSocketServer::Hashing()
{
	return *state;
}

double WebSocketServer::Now()
{
	return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::uint16_t WebSocketServer::Port() const
{
	return state->acceptor.local_endpoint().port();
}

void WebSocketServer::Run(GameServer &game, bool const endOnSignals)
{
	state->hub.game = &game;
	if (endOnSignals)
	{
		state->signals.add(SIGINT);
		state->signals.add(SIGTERM);
		state->signals.async_wait([this](asio::error_code const &error, int) {
			if (false == static_cast<bool>(error))
			{
				state->BeginEnd();
			}
		});
	}
	state->Accept();
	state->Tick();
	state->Heartbeat();
	while (false == state->context.stopped())
	{
		try
		{
			state->context.run();
		}
		catch (std::exception const &error) // NOSONAR: cpp:S1181 - an error in what one player does must not end the server for the others
		{
			state->log(std::format("error: {}", error.what()));
		}
	}
}

void WebSocketServer::Stop()
{
	asio::post(state->context, [this]() { state->BeginEnd(); });
}

} // namespace network::mp_server
