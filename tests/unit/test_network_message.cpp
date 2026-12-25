#include "stdafx.h"
#include "doctest.h"
#include "network/message.h"
#include "scene/sn_utils.h"

#include <sstream>

// a message comes from another machine: one of an unknown type, cut short, or naming a command the game doesn't have, is
// dropped (deserialize_message() gives none) rather than read past its end or used as an index

namespace {

std::shared_ptr<network::message> read(std::string const &Bytes) {
	std::istringstream stream(Bytes);
	return network::deserialize_message(stream);
}

std::string command_message(std::uint32_t const Commands, std::uint32_t const Sequence, std::uint32_t const Command) {
	std::ostringstream stream;
	sn_utils::ls_uint16(stream, static_cast<std::uint16_t>(network::message::REQUEST_COMMAND));
	sn_utils::ls_uint32(stream, Commands);
	sn_utils::ls_uint32(stream, 0); // recipient
	sn_utils::ls_uint32(stream, Sequence);
	sn_utils::ls_uint32(stream, Command);
	return stream.str();
}

} // namespace

TEST_CASE("network: a message read back is the one sent") {
	network::request_command sent;
	command_data data{};
	data.command = user_command::aidriverenable;
	data.payload = "x";
	sent.commands[7].emplace_back(data);
	std::ostringstream stream;
	network::serialize_message(sent, stream);

	auto const received{read(stream.str())};
	REQUIRE(received != nullptr);
	auto const &commands{dynamic_cast<network::request_command const &>(*received).commands};
	REQUIRE(commands.size() == 1);
	CHECK(commands.at(7).front().payload == "x");
}

TEST_CASE("network: a message of an unknown type is dropped") {
	std::ostringstream stream;
	sn_utils::ls_uint16(stream, 9);
	CHECK(read(stream.str()) == nullptr);
}

TEST_CASE("network: counts past the end of the message don't run on") {
	// four billion commands and four billion entries announced, none there: dropped at once rather than read for ever
	std::ostringstream stream;
	sn_utils::ls_uint16(stream, static_cast<std::uint16_t>(network::message::REQUEST_COMMAND));
	sn_utils::ls_uint32(stream, 0xFFFFFFFF);
	CHECK(read(stream.str()) == nullptr);
	CHECK(read(command_message(1, 0xFFFFFFFF, 0).substr(0, 14)) == nullptr);
}

TEST_CASE("network: a command the game doesn't have is dropped") {
	CHECK(read(command_message(1, 1, 0xFFFFFFFF) + std::string(64, '\0')) == nullptr);
	CHECK(read(command_message(1, 1, static_cast<std::uint32_t>(simulation::Commands_descriptions.size())) + std::string(64, '\0')) == nullptr);
}
