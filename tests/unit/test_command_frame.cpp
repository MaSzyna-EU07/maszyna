#include "stdafx.h"
#include "doctest.h"
#include "input/commandframe.h"

#include <algorithm>
#include <cstring>
#include <memory>
#include <span>
#include <string>

// the messages of the controlling program: the texts of the commands read as they always were, and nothing read beyond the bytes
// which came

namespace {

// the bytes in a block of just their size, so that a read past them is one past the block (for the address sanitizer, too)
class exact_block {
  public:
	explicit exact_block(std::string const &Bytes) : bytes{std::make_unique<char[]>(Bytes.size())}, size{Bytes.size()} {
		std::ranges::copy(Bytes, bytes.get());
	}
	std::span<char const> all() const {
		return {bytes.get(), size};
	}
	std::span<char const> content() const {
		return all().subspan(multiplayer::commandHeaderSize);
	}

  private:
	std::unique_ptr<char[]> bytes; // NOSONAR(cpp:S5945) a block of exactly this size, which std::vector and std::string don't promise
	std::size_t size;
};

std::string number(int const Value) {
	std::string bytes(sizeof(Value), '\0');
	std::memcpy(bytes.data(), &Value, sizeof(Value));
	return bytes;
}

std::string header(int const Command) {
	return "EU07" + number(Command);
}

// a text as it is packed: its length, its characters and a zero
std::string packed(std::string const &Text) {
	return static_cast<char>(Text.size()) + Text + '\0';
}

// a name of a given length
std::string name_of(std::size_t const Length) {
	std::string name;
	while (name.size() < Length)
		name += static_cast<char>('a' + name.size() % 26);
	return name;
}

// the text at Offset as the commands read it before the size of the message was known, from a frame large enough for it
std::string text_before(std::string const &Message, std::size_t const Offset) {
	std::string frame{Message};
	frame.resize(1024);
	auto const *content{frame.data() + multiplayer::commandHeaderSize};
	return {content + Offset + 1, static_cast<unsigned>(content[Offset])};
}

} // namespace

TEST_CASE("command frame: the name in the commands 2, 4, 6 and 10 is read as before") {
	for (auto const command : {2, 4, 6, 10}) {
		for (std::size_t length = 0; length < 128; ++length) {
			CAPTURE(command);
			CAPTURE(length);
			auto const message{header(command) + packed(name_of(length))};
			exact_block const block{message};

			auto const frame{multiplayer::ReadCommandFrame(block.all())};
			REQUIRE(frame.has_value());
			CHECK(frame->iComm == command);
			auto const text{multiplayer::ReadCommandText(block.content(), 0)};
			REQUIRE(text.has_value());
			CHECK(*text == name_of(length));
			CHECK(*text == text_before(message, 0));
		}
	}
}

TEST_CASE("command frame: the order and the vehicle in the command 3 are read as before") {
	for (std::size_t orderLength = 0; orderLength < 128; ++orderLength) {
		for (std::size_t const vehicleLength : {0, 1, 16, 127}) {
			CAPTURE(orderLength);
			CAPTURE(vehicleLength);
			// two numbers, the order, the vehicle
			auto const message{header(3) + number(1) + number(2) + packed(name_of(orderLength)) + packed(name_of(vehicleLength))};
			exact_block const block{message};

			auto const frame{multiplayer::ReadCommandFrame(block.all())};
			REQUIRE(frame.has_value());
			CHECK(frame->iPar[0] == 1);
			CHECK(frame->iPar[1] == 2);
			auto const order{multiplayer::ReadCommandText(block.content(), 8)};
			REQUIRE(order.has_value());
			CHECK(*order == name_of(orderLength));
			CHECK(*order == text_before(message, 8));
			auto const vehicle{multiplayer::ReadCommandText(block.content(), 10 + order->size())};
			REQUIRE(vehicle.has_value());
			CHECK(*vehicle == name_of(vehicleLength));
			CHECK(*vehicle == text_before(message, 10 + orderLength));
		}
	}
}

TEST_CASE("command frame: the vehicle in the command 13 is read as before, after the byte of the flags") {
	for (std::size_t length = 0; length < 128; ++length) {
		CAPTURE(length);
		auto const message{header(13) + '\x05' + packed(name_of(length))};
		exact_block const block{message};

		auto const frame{multiplayer::ReadCommandFrame(block.all())};
		REQUIRE(frame.has_value());
		CHECK(frame->cString[0] == '\x05');
		auto const vehicle{multiplayer::ReadCommandText(block.content(), 1)};
		REQUIRE(vehicle.has_value());
		CHECK(*vehicle == name_of(length));
		CHECK(*vehicle == text_before(message, 1));
	}
}

TEST_CASE("command frame: a text doesn't need the zero after it") {
	exact_block const block{header(2) + '\x04' + "name"};
	CHECK(multiplayer::ReadCommandText(block.content(), 0) == "name");
}

TEST_CASE("command frame: a text longer than what came is turned down") {
	exact_block const byOne{header(2) + '\x05' + "name"};
	CHECK_FALSE(multiplayer::ReadCommandText(byOne.content(), 0).has_value());
	exact_block const lengthOnly{header(2) + '\x01'};
	CHECK_FALSE(multiplayer::ReadCommandText(lengthOnly.content(), 0).has_value());
}

TEST_CASE("command frame: a length with the highest bit set is a length from 128 up, not a negative one") {
	for (auto const length : {'\x80', '\xff'}) {
		exact_block const block{header(2) + length + "name"};
		CHECK_FALSE(multiplayer::ReadCommandText(block.content(), 0).has_value());
	}
	exact_block const whole{header(2) + '\x80' + name_of(128)};
	CHECK(multiplayer::ReadCommandText(whole.content(), 0) == name_of(128));
}

TEST_CASE("command frame: a text which starts beyond what came is turned down") {
	exact_block const empty{header(2)};
	CHECK_FALSE(multiplayer::ReadCommandText(empty.content(), 0).has_value());

	// the command 3 which ends with the order: with its zero and without it
	auto const order{header(3) + number(0) + number(0) + '\x04' + "stop"};
	exact_block const withoutZero{order};
	CHECK(multiplayer::ReadCommandText(withoutZero.content(), 8) == "stop");
	CHECK_FALSE(multiplayer::ReadCommandText(withoutZero.content(), 10 + 4).has_value());
	exact_block const withZero{order + '\0'};
	CHECK_FALSE(multiplayer::ReadCommandText(withZero.content(), 10 + 4).has_value());
}

TEST_CASE("command frame: a message without the whole header is turned down") {
	auto const message{header(0)};
	for (std::size_t size = 0; size < multiplayer::commandHeaderSize; ++size) {
		CAPTURE(size);
		exact_block const block{message.substr(0, size)};
		CHECK_FALSE(multiplayer::ReadCommandFrame(block.all()).has_value());
	}
	CHECK_FALSE(multiplayer::ReadCommandFrame({}).has_value());
}

TEST_CASE("command frame: what a short message doesn't have is zero, what a long one has beyond the frame is left out") {
	exact_block const shortOne{header(5) + number(3)};
	auto const frame{multiplayer::ReadCommandFrame(shortOne.all())};
	REQUIRE(frame.has_value());
	CHECK(frame->iComm == 5);
	CHECK(frame->iPar[0] == 3);
	CHECK(std::ranges::all_of(std::span{frame->iPar}.subspan(1), [](int const Value) { return Value == 0; }));

	exact_block const longOne{header(5) + std::string(2 * sizeof(multiplayer::MessageFrame), '\x01')};
	auto const cut{multiplayer::ReadCommandFrame(longOne.all())};
	REQUIRE(cut.has_value());
	CHECK(std::ranges::all_of(cut->cString, [](char const Value) { return Value == '\x01'; }));
}
