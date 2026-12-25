// the multiplayer server (network.server in eu07.ini) takes the commands of a client only once the client's hello was answered:
// before that they are passed over. a peer refused or saying hello twice is dropped, and nothing it sends afterwards is taken

#include "stdafx.h"
#include "doctest.h"

#include "network/message.h"
#include "network/network.h"
#include "utilities/Globals.h"

#include <cmath>
#include <limits>
#include <memory>
#include <sstream>
#include <vector>

namespace {

// a peer without a socket: what the server sends it is kept
class test_connection : public network::connection {
  public:
	void connected() override {}
	void send_message(network::message const &Message) override { sent.push_back(Message.type); }
	void send_messages(std::vector<std::shared_ptr<network::message>> const &Messages) override {
		for (auto const &message : Messages)
			sent.push_back(message->type);
	}
	void disconnect() override { network::connection::disconnect(); }

	std::vector<network::message::type_e> sent;
};

class test_server : public network::server {
  public:
	test_server() : network::server(std::make_shared<std::istringstream>()) {}
	void receive(std::shared_ptr<network::connection> const &Peer, network::message const &Message) { handle_message(Peer, Message); }
};

network::client_hello hello(std::int32_t const Version = 3) {
	network::client_hello message;
	message.version = Version;
	return message;
}

network::request_command commands() {
	network::request_command message;
	command_data command{};
	command.command = user_command::quitsimulation;
	message.commands[0].push_back(command);
	return message;
}

struct ready_to_load {
	bool before{Global.ready_to_load};
	ready_to_load() { Global.ready_to_load = true; }
	~ready_to_load() { Global.ready_to_load = before; }
	ready_to_load(ready_to_load const &) = delete;
	ready_to_load &operator=(ready_to_load const &) = delete;
};

} // namespace

TEST_CASE("network server: the commands of a client are taken once its hello was answered") {
	ready_to_load const ready;
	test_server server;
	auto const peer{std::make_shared<test_connection>()};
	CHECK_FALSE(peer->accepted());

	server.receive(peer, hello());
	CHECK(peer->state == network::connection::CATCHING_UP);
	CHECK(peer->accepted());
	REQUIRE(peer->sent.size() == 1);
	CHECK(peer->sent.front() == network::message::SERVER_HELLO);

	server.receive(peer, commands());
	auto const taken{server.pop_commands()};
	REQUIRE(taken.contains(0));
	CHECK(taken.at(0).size() == 1);
}

TEST_CASE("network server: the commands a peer sends before its hello aren't taken, and it may still say hello") {
	ready_to_load const ready;
	test_server server;
	auto const peer{std::make_shared<test_connection>()};

	server.receive(peer, commands());
	CHECK(peer->state == network::connection::AWAITING_HELLO);
	CHECK(peer->sent.empty());
	CHECK(server.pop_commands().empty());

	server.receive(peer, hello());
	CHECK(peer->accepted());
	CHECK(server.pop_commands().empty());
	server.receive(peer, commands());
	CHECK(server.pop_commands().size() == 1);
}

TEST_CASE("network server: a command with a parameter which isn't a finite number isn't taken, the others are") {
	ready_to_load const ready;
	test_server server;
	auto const peer{std::make_shared<test_connection>()};
	server.receive(peer, hello());

	auto message{commands()};
	auto &sequence{message.commands[0]};
	auto const good{sequence.front()};
	for (auto const wrong : {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
		auto bad{good};
		bad.param1 = wrong;
		sequence.push_back(bad);
		bad = good;
		bad.param2 = wrong;
		sequence.push_back(bad);
		bad = good;
		bad.location.y = static_cast<float>(wrong);
		sequence.push_back(bad);
		// alone for its recipient
		message.commands[7].push_back(bad);
	}
	sequence.push_back(good);

	server.receive(peer, message);
	CHECK(peer->accepted());
	auto const taken{server.pop_commands()};
	REQUIRE(taken.size() == 1);
	CHECK(taken.at(0).size() == 2);
}

TEST_CASE("network server: a peer refused is heard no more") {
	ready_to_load const ready;
	test_server server;

	// another version of the protocol: that of the builds before the commands got other numbers, and a newer one
	for (auto const version : {2, 4}) {
		CAPTURE(version);
		auto const peer{std::make_shared<test_connection>()};
		server.receive(peer, hello(version));
		CHECK(peer->state == network::connection::DEAD);
		CHECK(peer->sent.empty());
		server.receive(peer, commands());
		CHECK(server.pop_commands().empty());
		CHECK_FALSE(peer->accepted());
	}
}

TEST_CASE("network server: a hello again drops the client") {
	ready_to_load const ready;
	test_server server;
	auto const peer{std::make_shared<test_connection>()};

	server.receive(peer, hello());
	REQUIRE(peer->accepted());
	server.receive(peer, hello());
	CHECK(peer->state == network::connection::DEAD);
	CHECK(peer->sent.size() == 1);
	server.receive(peer, commands());
	CHECK(server.pop_commands().empty());
}

TEST_CASE("network server: no client is accepted before the scenery can be loaded") {
	ready_to_load const ready;
	Global.ready_to_load = false;
	test_server server;
	auto const peer{std::make_shared<test_connection>()};

	server.receive(peer, hello());
	CHECK(peer->state == network::connection::DEAD);
	server.receive(peer, commands());
	CHECK(server.pop_commands().empty());
}
