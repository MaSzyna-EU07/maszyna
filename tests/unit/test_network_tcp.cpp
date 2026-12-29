// the server and the clients of the multiplayer through sockets of this machine: joining, commands, a peer gone in the middle
// and another one joining after it

#include "stdafx.h"
#include "doctest.h"

#define ASIO_DISABLE_VISIBILITY
#include <asio.hpp>

#include "network/message.h"
#include "network/network.h"
#include "scene/sn_utils.h"
#include "utilities/Globals.h"
#include "utilities/functionref.h"

#include <array>
#include <chrono>
#include <cstdint>
#include <format>
#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

struct ready_to_load {
	bool before{Global.ready_to_load};
	ready_to_load() { Global.ready_to_load = true; }
	~ready_to_load() { Global.ready_to_load = before; }
	ready_to_load(ready_to_load const &) = delete;
	ready_to_load &operator=(ready_to_load const &) = delete;
};

// a server and the clients which joined it. as in the game, they live until the program ends: what is on the way refers to them
class game_session {
  public:
	static game_session &get() {
		static game_session instance;
		return instance;
	}

	network::client &join() { return *clients.emplace_back(backend().create_client(address)); }

	// one turn of the main loop of both games
	void turn() const {
		backend().update();
		for (auto const &client : clients)
			client->update();
	}

	// turns until the condition holds, 20 s at the most: a computer busy with other work needs more than a moment
	bool until(function_ref<bool()> const Condition) const {
		for (auto const end{std::chrono::steady_clock::now() + std::chrono::seconds(20)}; std::chrono::steady_clock::now() < end;) {
			turn();
			if (Condition())
				return true;
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}
		return false;
	}

	void push_frame() const {
		network::frame_info frame;
		frame.render_dt = 0.02;
		frame.dt = 0.02;
		server->push_delta(frame);
	}

	// whether the client gets the frames of the server
	bool gets_frames(network::client const &Client) const {
		auto const before{Client.get_frame_counter()};
		return until([this, &Client, before] {
			push_frame();
			return Client.get_frame_counter() > before;
		});
	}

	network::server &Server() const { return *server; }
	asio::ip::tcp::endpoint const &Endpoint() const { return endpoint; }

  private:
	game_session() {
		// a port which is free now
		asio::io_context context;
		asio::ip::tcp::acceptor free_port(context, asio::ip::tcp::endpoint(asio::ip::make_address("127.0.0.1"), 0));
		endpoint = free_port.local_endpoint();
		free_port.close();
		address = std::format("127.0.0.1:{}", endpoint.port());
		server = backend().create_server(std::make_shared<std::fstream>(), address);
	}

	static network::backend_manager &backend() { return *network::backend_list().at("tcp"); }

	std::shared_ptr<network::server> server;
	asio::ip::tcp::endpoint endpoint;
	std::string address;
	std::vector<std::shared_ptr<network::client>> clients;
};

command_queue::commands_map one_command() {
	command_queue::commands_map commands;
	command_data command{};
	command.command = user_command::aidriverenable;
	commands[3].push_back(command);
	return commands;
}

// a peer which sends what the test tells it to
class raw_peer {
  public:
	explicit raw_peer(asio::ip::tcp::endpoint const &Endpoint) {
		m_socket.connect(Endpoint);
		m_socket.non_blocking(true);
	}

	void send(network::message const &Message) {
		std::ostringstream body;
		network::serialize_message(Message, body);
		std::ostringstream packet;
		sn_utils::ls_uint32(packet, 0x37305545);
		sn_utils::ls_uint32(packet, static_cast<std::uint32_t>(body.str().size()));
		packet << body.str();
		asio::write(m_socket, asio::buffer(packet.str()));
	}

	// reads what has come. returns whether anything has
	bool receive() {
		std::array<char, 4096> buffer;
		asio::error_code error;
		auto const count{m_socket.read_some(asio::buffer(buffer), error)};
		m_closed = m_closed || (error && error != asio::error::would_block);
		return count > 0;
	}

	// whether the server closed the connection
	bool closed() {
		receive();
		return m_closed;
	}

  private:
	asio::io_context m_context;
	asio::ip::tcp::socket m_socket{m_context};
	bool m_closed{false};
};

network::client_hello hello(std::int32_t const Version = 3) {
	network::client_hello message;
	message.version = Version;
	return message;
}

} // namespace

TEST_CASE("network tcp: a client joins, gets the frames and its commands are taken") {
	ready_to_load const ready;
	auto &session{game_session::get()};
	auto const &client{session.join()};
	REQUIRE(session.gets_frames(client));

	client.send_commands(one_command());
	command_queue::commands_map taken;
	CHECK(session.until([&] {
		taken = session.Server().pop_commands();
		return false == taken.empty();
	}));
	CHECK(taken.contains(3));
}

TEST_CASE("network tcp: the commands of a frame of the server come to the simulation of the client") {
	ready_to_load const ready;
	auto &session{game_session::get()};
	auto &client{session.join()};
	REQUIRE(session.gets_frames(client));

	network::frame_info frame;
	frame.render_dt = 0.02;
	frame.dt = 0.25;
	frame.sync = 7.0;
	for (std::uint32_t recipient{0}; recipient < 20; ++recipient) {
		command_data command{};
		command.command = user_command::aidriverenable;
		command.payload = std::format("a payload long enough to be kept on the heap, of the recipient {}", recipient);
		frame.commands[recipient].push_back(command);
	}
	session.Server().push_delta(frame);

	// the frames come one by one, as the client gets through them
	command_queue::commands_map commands;
	double sync{0.0};
	CHECK(session.until([&] {
		session.push_frame();
		auto const [dt, framesync, framecommands]{client.get_next_delta(1)};
		if (framecommands.empty())
			return false;
		CHECK(dt == doctest::Approx(0.25));
		sync = framesync;
		commands = framecommands;
		return true;
	}));
	CHECK(sync == doctest::Approx(7.0));
	REQUIRE(commands.size() == 20);
	for (auto const &[recipient, sequence] : commands) {
		REQUIRE(sequence.size() == 1);
		CHECK(sequence.front().payload.ends_with(std::format(" {}", recipient)));
	}
}

TEST_CASE("network tcp: a key pressed while the client still connects doesn't cost it the connection") {
	ready_to_load const ready;
	auto &session{game_session::get()};
	auto &client{session.join()};
	// starts connecting, and the command comes before the connection is there
	client.update();
	client.send_commands(one_command());
	// joined at once: a connection dropped would be tried again only after 60 updates
	auto turns{0};
	CHECK(session.until([&] {
		++turns;
		session.push_frame();
		return client.get_frame_counter() > 0;
	}));
	CHECK(turns < 60);
	CHECK(session.Server().pop_commands().empty());
}

TEST_CASE("network tcp: a client gone in the middle leaves the server going, and another one joins") {
	ready_to_load const ready;
	auto &session{game_session::get()};
	{
		raw_peer peer(session.Endpoint());
		peer.send(hello());
		REQUIRE(session.until([&] { return peer.receive(); }));
		network::request_command message;
		message.commands = one_command();
		peer.send(message);
		// gone, with its command and the frames on the way
		session.push_frame();
	}
	for (auto turn{0}; turn < 50; ++turn) {
		session.push_frame();
		session.turn();
	}
	session.Server().pop_commands();
	CHECK(session.gets_frames(session.join()));
}

TEST_CASE("network tcp: the connection of a peer refused is closed") {
	ready_to_load const ready;
	auto &session{game_session::get()};
	SUBCASE("another version of the protocol") {
		raw_peer peer(session.Endpoint());
		peer.send(hello(2));
		CHECK(session.until([&] { return peer.closed(); }));
	}
	SUBCASE("a hello again") {
		raw_peer peer(session.Endpoint());
		peer.send(hello());
		REQUIRE(session.until([&] { return peer.receive(); }));
		peer.send(hello());
		CHECK(session.until([&] { return peer.closed(); }));
	}
	CHECK(session.gets_frames(session.join()));
}

TEST_CASE("network tcp: frames bigger than one write of the socket come whole and in their order") {
	ready_to_load const ready;
	auto &session{game_session::get()};
	auto &client{session.join()};
	REQUIRE(session.gets_frames(client));

	// more than the buffers of the sockets hold, given before any of them is sent
	auto constexpr count{100};
	auto const before{client.get_frame_counter()};
	for (auto number{0}; number < count; ++number) {
		network::frame_info frame;
		frame.render_dt = 0.02;
		frame.dt = 0.02;
		command_data command{};
		command.command = user_command::aidriverenable;
		command.payload = std::string(90000, static_cast<char>('a' + number % 26));
		frame.commands[static_cast<std::uint32_t>(number + 1)].push_back(command);
		session.Server().push_delta(frame);
	}
	CHECK(session.until([&] { return client.get_frame_counter() >= before + count; }));

	// the client is still the one it was, with each frame whole
	auto next{0};
	CHECK(session.until([&] {
		session.push_frame();
		auto const [dt, framesync, framecommands]{client.get_next_delta(1)};
		for (auto const &[recipient, sequence] : framecommands) {
			REQUIRE(sequence.size() == 1);
			CHECK(recipient == static_cast<std::uint32_t>(next + 1));
			CHECK(sequence.front().payload == std::string(90000, static_cast<char>('a' + next % 26)));
			++next;
		}
		return next == count;
	}));
}

TEST_CASE("network tcp: an address the game can't use is told of") {
	auto &backend{*network::backend_list().at("tcp")};
	for (auto const *address : {"", "127.0.0.1", "127.0.0.1:", "127.0.0.1:port", "127.0.0.1:70000", "127.0.0.1:0", "127.0.0.1:7424x", "server:7424"}) {
		CAPTURE(address);
		CHECK_THROWS_AS(backend.create_client(address), std::runtime_error);
	}
	CHECK(backend.create_client("127.0.0.1:7424") != nullptr);
}
