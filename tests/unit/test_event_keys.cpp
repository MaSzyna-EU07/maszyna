#include "stdafx.h"
#include "doctest.h"

#include "input/driverkeyboardinput.h"
#include "input/eventkeys.h"
#include "network/message.h"
#include "network/network.h"
#include "vehicle/Camera.h"

#include <format>
#include <fstream>
#include <string>
#include <string_view>
#include <vector>

// the keys of the events keyctrl00..keyctrl09 of the scenery as commands (eu07/maszyna#622), which stay with the player who gave them,
// and the numbers of the commands, which the network protocol sends

namespace {

using enum user_command;

std::vector<user_command> const &event_commands() {
	static std::vector const list{eventkey0, eventkey1, eventkey2, eventkey3, eventkey4, eventkey5, eventkey6, eventkey7, eventkey8, eventkey9};
	return list;
}

// what a key has the relay post, as a text, in a scenery with the event Has alone
std::string posted(int const Key, int const Action, bool const Paused, std::string const &Has) {
	std::string text;
	input::press_event_key(
	    Key, Action, Paused, [&Has](std::string_view const Name) { return Name == Has ? &Has : nullptr; },
	    [&text](user_command const Command, double const Param1, double const Param2, int const Sent, std::uint16_t const Recipient, glm::vec3 const &Position, std::string const *Payload) {
		    text += std::format("{} {} {} {} {} {} {};", simulation::Commands_descriptions[static_cast<std::size_t>(Command)].name, Param1, Param2, Sent == GLFW_PRESS ? "press" : "other", Recipient,
		                        Position == glm::vec3{0.f} ? "here" : "elsewhere", *Payload);
	    });
	return text;
}

struct default_keyboard : driverkeyboard_input {
	default_keyboard() {
		driverkeyboard_input::default_bindings();
		bind();
	}
};

// the peer of a client, which keeps the version its hello tells
struct client_connection : network::connection {
	client_connection() : network::connection(true, 0) {}
	void connected() override { network::connection::connected(); }
	void disconnect() override { network::connection::disconnect(); }
	void send_message(network::message const &Message) override {
		if (Message.type == network::message::CLIENT_HELLO)
			version = dynamic_cast<network::client_hello const &>(Message).version;
	}
	void send_messages(std::vector<std::shared_ptr<network::message>> const &) override { /* nothing to catch up with */ }

	std::int32_t version{0};
};

} // namespace

TEST_CASE("event keys: a press gives the queueevent of the event, as Shift with the digit did") {
	CHECK(posted(0, GLFW_PRESS, false, "keyctrl00") == "queueevent 0 0 press 0 here keyctrl00;");
	CHECK(posted(7, GLFW_PRESS, false, "keyctrl07") == "queueevent 0 0 press 0 here keyctrl07;");
	// a key held
	CHECK(posted(7, GLFW_REPEAT, false, "keyctrl07") == "queueevent 0 0 press 0 here keyctrl07;");
	CHECK(posted(7, GLFW_RELEASE, false, "keyctrl07").empty());
	CHECK(posted(7, GLFW_PRESS, true, "keyctrl07").empty()); // paused
	CHECK(posted(7, GLFW_PRESS, false, "keyctrl08").empty()); // the scenery has no such event
}

TEST_CASE("event keys: ten commands, on Shift with the digits unless the player binds them otherwise") {
	default_keyboard const keyboard;
	for (int digit{0}; digit < 10; ++digit) {
		auto const command{event_commands()[digit]};
		CHECK(input::event_key(command) == digit);
		CHECK(keyboard.binding(command) == ((GLFW_KEY_0 + digit) | keyboard_input::keymodifier::shift));
	}
	CHECK_FALSE(input::event_key(tempomatdisable).has_value());
	CHECK_FALSE(input::event_key(queueevent).has_value());
	CHECK_FALSE(input::event_key(none).has_value());
}

TEST_CASE("event keys: one which comes from another machine does nothing") {
	// the commands of the network go to the queue past the relay (command_queue::push_commands()), and only the camera takes
	// those of an entity
	TCamera camera;
	camera.Init({}, {}, nullptr);
	for (auto const command : event_commands()) {
		command_data data{};
		data.command = command;
		data.action = GLFW_PRESS;
		CHECK_FALSE(camera.OnCommand(data));
	}
}

TEST_CASE("network: the commands keep the numbers of the version of the protocol") {
	client_connection client;
	client.connected();
	auto const file{std::format("network_commands_{}.txt", client.version)};
	std::ifstream kept{std::format("{}/{}", EU07_UNIT_TESTS_DATA, file)};
	INFO("the protocol sends the numbers of the commands. A new command goes at the end of the list with the target entity and stays on "
	     "the machine of the player; for one which is sent, or for an order changed, raise EU07_NETWORK_VERSION in network/network.cpp "
	     "and add tests/unit/data/network_commands_<version>.txt with the names of all the commands in their order, one in a line");
	CAPTURE(file);
	REQUIRE(kept.is_open());

	auto const &commands{simulation::Commands_descriptions};
	std::size_t number{0};
	std::string name;
	while (std::getline(kept, name)) {
		if (name.ends_with('\r'))
			name.pop_back(); // of the checkout
		CAPTURE(number);
		REQUIRE(number < commands.size());
		REQUIRE(commands[number].name == name);
		++number;
	}
	CHECK(number > 0);
	// the ones added later, which a game of the same version may not know: it drops the connection which sends them
	for (; number < commands.size(); ++number) {
		CAPTURE(commands[number].name);
		CHECK(commands[number].target == command_target::entity);
	}
}
