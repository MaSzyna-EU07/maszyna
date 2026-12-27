/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the WebSocket protocol (RFC 6455) at the server's end, on the bytes alone

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace network::mp_server
{

// what a client asks for with its first request
struct Upgrade
{
	int status{101}; // of the answer; another one than 101 refuses it
	std::string key;
	std::string forwardedFor; // the address a proxy came for, empty without one
};

// the request with the empty line at its end
Upgrade ReadUpgrade(std::string_view request);
std::string UpgradeAnswer(Upgrade const &upgrade);

enum class Opcode : std::uint8_t
{
	goesOn = 0x0,
	text = 0x1,
	binary = 0x2,
	close = 0x8,
	ping = 0x9,
	pong = 0xA
};

// the head of a frame with the whole of a message of the size
std::string FrameHead(Opcode opcode, std::size_t size);
// a closing frame, the reason cut to what one holds
std::string CloseFrame(std::uint16_t code, std::string_view reason);

// puts the messages together of the bytes as they come
class FrameReader
{
  public:
	struct Input
	{
		Opcode opcode{Opcode::text}; // text, ping, pong or close
		std::string text;
	};
	// the messages these bytes end. after an error none come any more
	std::vector<Input> Read(std::string_view bytes);
	// the code to close the connection with, once the client broke the protocol
	std::optional<std::uint16_t> Error() const { return error; }

  private:
	struct Head
	{
		Opcode opcode{Opcode::text};
		bool last{true};
		std::size_t length{0};
		std::string_view mask;
		std::size_t bytes{0}; // of the head itself
	};
	std::optional<Head> readHead(std::string_view bytes);
	std::uint16_t mistakeIn(Head const &head) const;
	std::optional<Input> take(Head const &head, std::string payload);

	std::string waiting; // the part of a frame
	std::string message;
	bool inMessage{false};
	std::size_t fragments{0};
	std::optional<std::uint16_t> error;
};

} // namespace network::mp_server
