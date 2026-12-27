// the multiplayer server (network.server in eu07.ini) takes the commands of a client only once the client's hello was answered:
// before that they are passed over. a peer refused or saying hello twice is dropped, and nothing it sends afterwards is taken.
// a client tells a server which keeps refusing it from one which isn't there

#include "stdafx.h"
#include "doctest.h"

#include "network/message.h"
#include "network/network.h"
#include "utilities/Globals.h"

#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <sstream>
#include <vector>

namespace {

// a peer without a socket: what the server sends it is kept
class test_connection : public network::connection {
  public:
	explicit test_connection(bool const Client = false) : network::connection(Client) {}
	void connected() override { network::connection::connected(); }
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

// a client whose connections end as the test wants
class test_client : public network::client {
  public:
	// a try to connect, with the frames before the next one
	void try_once(std::function<void(std::shared_ptr<network::connection> const &)> const &Server) {
		auto const tries{m_tries};
		while (m_tries == tries)
			update();
		Server(conn);
		// the end of the connection is seen in the next frame
		update();
	}
	void receive(network::message const &Message) { handle_message(conn, Message); }

  protected:
	void connect() override {
		conn = std::make_shared<test_connection>(true);
		++m_tries;
	}

  private:
	int m_tries{0};
};

void refuse(std::shared_ptr<network::connection> const &Connection) {
	Connection->connected();
	Connection->disconnect();
}

void not_there(std::shared_ptr<network::connection> const &Connection) { Connection->disconnect(); }

network::client_hello hello(std::int32_t const Version = 3) {
	network::client_hello message;
	message.version = Version;
	return message;
}

network::request_command commands() {
	network::request_command message;
	command_data command{};
	command.command = user_command::hornlowactivate;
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

TEST_CASE("network server: a command which is the host's isn't taken from a client, the others of the message are") {
	ready_to_load const ready;
	test_server server;
	auto const peer{std::make_shared<test_connection>()};
	server.receive(peer, hello());

	auto message{commands()};
	auto const good{message.commands.at(0).front()};
	for (auto const given : {user_command::setweather, user_command::setdatetime, user_command::timejump, user_command::queueevent, user_command::debugtoggle, user_command::quitsimulation, user_command::viewturn}) {
		auto wrong{good};
		wrong.command = given;
		message.commands[0].push_back(wrong);
		// alone for its recipient
		message.commands[7].push_back(wrong);
	}
	for (auto const given : {user_command::pausetoggle, user_command::entervehicle, user_command::trainbrakefullservice}) {
		auto taken{good};
		taken.command = given;
		message.commands[0].push_back(taken);
	}

	server.receive(peer, message);
	// the client stays, also when it asks again
	server.receive(peer, message);
	CHECK(peer->accepted());
	auto const taken{server.pop_commands()};
	REQUIRE(taken.size() == 1);
	REQUIRE(taken.at(0).size() == 8);
	CHECK(taken.at(0)[0].command == user_command::hornlowactivate);
	CHECK(taken.at(0)[1].command == user_command::pausetoggle);
	CHECK(taken.at(0)[2].command == user_command::entervehicle);
	CHECK(taken.at(0)[3].command == user_command::trainbrakefullservice);
}

// commands with a text of the length given, for a recipient of their own
network::request_command long_commands(std::uint32_t const Recipient, std::size_t const Length) {
	network::request_command message;
	command_data command{};
	command.command = user_command::entervehicle;
	command.payload = std::string(Length, 'x');
	message.commands[Recipient].push_back(command);
	return message;
}

TEST_CASE("network server: more commands than a frame can take wait for the next ones, in their order") {
	ready_to_load const ready;
	test_server server;
	auto const peer{std::make_shared<test_connection>()};
	server.receive(peer, hello());
	auto const other{std::make_shared<test_connection>()};
	server.receive(other, hello());

	for (std::uint32_t message{0}; message < 10; ++message)
		server.receive(message % 2 == 0 ? peer : other, long_commands(message, 25'000));

	std::uint32_t next{0};
	for (auto frame{0}; frame < 5; ++frame) {
		network::frame_info sent;
		sent.commands = server.pop_commands();
		CHECK(sent.commands.size() == 2);
		for (auto count{sent.commands.size()}; count > 0; --count)
			CHECK(sent.commands.contains(next++));
		std::ostringstream stream;
		network::serialize_message(sent, stream);
		CHECK(stream.str().size() < 100'000);
	}
	CHECK(server.pop_commands().empty());
	CHECK(peer->accepted());
}

TEST_CASE("network server: commands which no frame can take, or beyond what may wait, are passed over") {
	ready_to_load const ready;
	test_server server;
	auto const peer{std::make_shared<test_connection>()};
	server.receive(peer, hello());

	server.receive(peer, long_commands(1, network::MAX_FRAME_COMMANDS));
	CHECK(server.pop_commands().empty());
	// those after them are taken
	server.receive(peer, commands());
	CHECK(server.pop_commands().size() == 1);

	for (std::uint32_t message{0}; message < 100; ++message)
		server.receive(peer, long_commands(message, 50'000));
	std::size_t taken{0};
	for (auto frame{0}; frame < 200; ++frame)
		taken += server.pop_commands().size();
	CHECK(taken == 19);
	CHECK(peer->accepted());
	// once they are out there is room again
	server.receive(peer, commands());
	CHECK(server.pop_commands().size() == 1);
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

TEST_CASE("network client: a server which keeps ending the connection refuses it, one which isn't there doesn't") {
	test_client client;
	CHECK_FALSE(client.is_refused());

	for (auto tries{0}; tries < 10; ++tries)
		client.try_once(not_there);
	CHECK_FALSE(client.is_refused());

	client.try_once(refuse);
	client.try_once(refuse);
	CHECK_FALSE(client.is_refused());
	client.try_once(refuse);
	CHECK(client.is_refused());
	// it goes on trying, and the server may be gone meanwhile
	client.try_once(refuse);
	CHECK(client.is_refused());
	client.try_once(not_there);
	CHECK_FALSE(client.is_refused());

	// only in a row
	client.try_once(refuse);
	client.try_once(refuse);
	client.try_once(not_there);
	client.try_once(refuse);
	CHECK_FALSE(client.is_refused());
}

TEST_CASE("network client: a server which answers the hello doesn't refuse, nor when it's lost later") {
	ready_to_load const ready;
	test_client client;
	for (auto tries{0}; tries < 3; ++tries)
		client.try_once(refuse);
	REQUIRE(client.is_refused());

	network::server_hello answer;
	answer.seed = Global.random_seed;
	client.try_once([&](std::shared_ptr<network::connection> const &Connection) {
		Connection->connected();
		client.receive(answer);
		CHECK_FALSE(client.is_refused());
		Connection->disconnect();
	});
	CHECK_FALSE(client.is_refused());

	for (auto tries{0}; tries < 5; ++tries)
		client.try_once([&](std::shared_ptr<network::connection> const &Connection) {
			Connection->connected();
			client.receive(answer);
			Connection->disconnect();
		});
	CHECK_FALSE(client.is_refused());
}
