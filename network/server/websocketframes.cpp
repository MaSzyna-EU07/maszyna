/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "network/server/websocketframes.h"

#include <algorithm>
#include <cctype>
#include <format>
#include <utility>

#include "network/mp_protocol.h"
#include "network/mp_websocket.h"
#include "network/server/serverlimits.h"

namespace network::mp_server
{

namespace
{

constexpr std::size_t mostFragments{256}; // of a message
constexpr std::uint16_t protocolError{1002};
constexpr std::uint16_t wrongKind{1003};
constexpr std::uint16_t tooBig{1009};

std::string lowered(std::string_view const text)
{
	std::string out{text};
	std::ranges::transform(out, out.begin(), [](unsigned char const c) { return static_cast<char>(std::tolower(c)); });
	return out;
}

std::string_view trimmed(std::string_view text)
{
	text.remove_prefix(std::min(text.find_first_not_of(" \t"), text.size()));
	return text.substr(0, text.find_last_not_of(" \t") + 1);
}

std::string_view takeUntil(std::string_view &text, std::string_view const end)
{
	auto const at{text.find(end)};
	auto const part{text.substr(0, at)};
	text.remove_prefix(at == std::string_view::npos ? text.size() : at + end.size());
	return part;
}

struct Headers
{
	std::string upgrade;
	std::string connection;
	std::string version;
	std::string key;
	std::string forwardedFor;
	bool host{false};
	bool origin{false};
};

Headers readHeaders(std::string_view request)
{
	Headers headers;
	while (false == request.empty())
	{
		auto value{takeUntil(request, "\r\n")};
		auto const name{lowered(takeUntil(value, ":"))};
		value = trimmed(value);
		headers.host = headers.host || name == "host";
		headers.origin = headers.origin || name == "origin";
		if (name == "upgrade")
		{
			headers.upgrade = lowered(value);
		}
		else if (name == "connection")
		{
			headers.connection += lowered(value) + ',';
		}
		else if (name == "sec-websocket-version")
		{
			headers.version = value;
		}
		else if (name == "sec-websocket-key")
		{
			headers.key = value;
		}
		else if (name == "x-forwarded-for")
		{
			// the last one is what the proxy itself saw, those before it anyone may write
			headers.forwardedFor = trimmed(value.substr(value.find_last_of(',') + 1));
		}
	}
	return headers;
}

bool isKey(std::string_view const key)
{
	return key.size() == 24 && key.ends_with("==") && std::ranges::all_of(key.substr(0, 22), [](unsigned char const c) { return std::isalnum(c) != 0 || c == '+' || c == '/'; });
}

} // namespace

Upgrade ReadUpgrade(std::string_view request)
{
	auto const line{takeUntil(request, "\r\n")};
	if (false == line.starts_with("GET /") || false == line.ends_with(" HTTP/1.1"))
	{
		return {400, {}, {}};
	}
	auto headers{readHeaders(request)};
	// the game never sends it, and a browser always does: no web page can use the server with the address of its visitor
	if (headers.origin)
	{
		return {403, {}, {}};
	}
	bool const upgrades{headers.connection.find("upgrade") != std::string::npos};
	if (headers.upgrade != "websocket" || false == upgrades || headers.version != "13")
	{
		return {426, {}, {}};
	}
	if (false == headers.host || false == isKey(headers.key))
	{
		return {400, {}, {}};
	}
	return {101, std::move(headers.key), std::move(headers.forwardedFor)};
}

std::string UpgradeAnswer(Upgrade const &upgrade)
{
	switch (upgrade.status)
	{
	case 101:
		return std::format("HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: {}\r\n\r\n", compute_ws_accept_key(upgrade.key));
	case 403:
		return "HTTP/1.1 403 Forbidden\r\nConnection: close\r\nContent-Length: 0\r\n\r\n";
	case 426:
		return "HTTP/1.1 426 Upgrade Required\r\nUpgrade: websocket\r\nSec-WebSocket-Version: 13\r\nConnection: close\r\nContent-Length: 0\r\n\r\n";
	default:
		return "HTTP/1.1 400 Bad Request\r\nConnection: close\r\nContent-Length: 0\r\n\r\n";
	}
}

std::string FrameHead(Opcode const opcode, std::size_t const size)
{
	std::string head(1, static_cast<char>(0x80U | static_cast<unsigned int>(opcode)));
	int lengthBytes{0};
	if (size <= 125)
	{
		head.push_back(static_cast<char>(size));
	}
	else if (size <= 0xFFFF)
	{
		head.push_back(126);
		lengthBytes = 2;
	}
	else
	{
		head.push_back(127);
		lengthBytes = 8;
	}
	for (int i = lengthBytes - 1; i >= 0; --i)
	{
		head.push_back(static_cast<char>((static_cast<std::uint64_t>(size) >> (8 * i)) & 0xFF));
	}
	return head;
}

std::string CloseFrame(std::uint16_t const code, std::string_view const reason)
{
	std::string payload;
	payload.push_back(static_cast<char>(code >> 8));
	payload.push_back(static_cast<char>(code & 0xFF));
	payload += clean_text(reason, 120);
	return FrameHead(Opcode::close, payload.size()) + payload;
}

std::vector<FrameReader::Input> FrameReader::Read(std::string_view const bytes)
{
	std::vector<Input> inputs;
	if (error.has_value())
	{
		return inputs;
	}
	waiting.append(bytes);
	std::string_view rest{waiting};
	auto head{readHead(rest)};
	while (head.has_value() && rest.size() - head->bytes >= head->length)
	{
		std::string payload{rest.substr(head->bytes, head->length)};
		for (std::size_t i = 0; i < payload.size(); ++i)
		{
			payload[i] = static_cast<char>(payload[i] ^ head->mask[i % 4]);
		}
		rest.remove_prefix(head->bytes + head->length);
		if (auto input{take(*head, std::move(payload))}; input.has_value())
		{
			inputs.push_back(std::move(*input));
		}
		head = readHead(rest);
	}
	waiting.erase(0, waiting.size() - rest.size());
	return inputs;
}

// nothing until the whole of it has come, or when it breaks the protocol
std::optional<FrameReader::Head> FrameReader::readHead(std::string_view const bytes)
{
	if (bytes.size() < 2)
	{
		return std::nullopt;
	}
	auto const byte{[bytes](std::size_t const i) { return static_cast<std::uint8_t>(bytes[i]); }};
	Head head;
	head.opcode = static_cast<Opcode>(byte(0) & 0x0FU);
	head.last = (byte(0) & 0x80U) != 0;
	bool const masked{(byte(1) & 0x80U) != 0};
	std::size_t const shortLength{byte(1) & 0x7FU};
	std::size_t lengthBytes{0};
	if (shortLength >= 126)
	{
		lengthBytes = shortLength == 126 ? 2 : 8;
	}
	// a frame of a client is always masked, and no extension was agreed on
	if (false == masked || (byte(0) & 0x70U) != 0)
	{
		error = protocolError;
		return std::nullopt;
	}
	head.bytes = 2 + lengthBytes + 4;
	if (bytes.size() < head.bytes)
	{
		return std::nullopt;
	}
	std::uint64_t length{lengthBytes == 0 ? shortLength : 0};
	for (std::size_t i = 0; i < lengthBytes; ++i)
	{
		length = length * 256 + byte(2 + i);
	}
	if (length > messageBytes)
	{
		error = tooBig;
		return std::nullopt;
	}
	head.length = static_cast<std::size_t>(length);
	head.mask = bytes.substr(2 + lengthBytes, 4);
	if (auto const mistake{mistakeIn(head)}; mistake != 0)
	{
		error = mistake;
		return std::nullopt;
	}
	return head;
}

std::uint16_t FrameReader::mistakeIn(Head const &head) const
{
	using enum Opcode;
	switch (head.opcode)
	{
	case close:
	case ping:
	case pong:
		return head.last && head.length <= 125 ? 0 : protocolError;
	case text:
	case goesOn:
		if ((head.opcode == goesOn) != inMessage)
		{
			return protocolError;
		}
		return message.size() + head.length > messageBytes || fragments >= mostFragments ? tooBig : 0;
	case binary:
		return wrongKind;
	default:
		return protocolError;
	}
}

std::optional<FrameReader::Input> FrameReader::take(Head const &head, std::string payload)
{
	if (head.opcode != Opcode::text && head.opcode != Opcode::goesOn)
	{
		return Input{head.opcode, std::move(payload)};
	}
	message += payload;
	++fragments;
	inMessage = false == head.last;
	if (inMessage)
	{
		return std::nullopt;
	}
	fragments = 0;
	return Input{Opcode::text, std::exchange(message, {})};
}

} // namespace network::mp_server
