#include "stdafx.h"
#include "doctest.h"
#include "network/mp_websocket.h"

#include <asio.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <string>
#include <thread>

// the WebSocket client of the multiplayer (network/mp_websocket.h) without a server: what a build without TLS does with
// wss://, and that disconnect() doesn't wait for a server that never answers

TEST_CASE("mp_websocket: a build without TLS refuses wss:// at once, with a reason" * doctest::skip(network::mp_websocket::TlsSupported()))
{
	network::mp_websocket socket;
	socket.connect("example.invalid", 443, true);
	auto const events{socket.poll_events(1024 * 1024)};
	REQUIRE(events.size() == 1);
	CHECK(events[0].kind == network::ws_event::kind_t::disconnected);
	CHECK(events[0].close_code == 1015);
	CHECK_FALSE(events[0].text.empty());
	CHECK_FALSE(socket.is_connected());
}

TEST_CASE("mp_websocket: disconnect() doesn't wait for a server that never answers")
{
	// a listening socket that never accepts: the system completes the TCP connection, and the opening handshake (the HTTP
	// request, or before it the TLS one) then gets no answer, as from a server that is gone
	asio::io_context context;
	asio::ip::tcp::acceptor silent{context, {asio::ip::address_v4::loopback(), 0}};
	auto const port{silent.local_endpoint().port()};
	for (bool const tls : {false, true})
	{
		CAPTURE(tls);
		network::mp_websocket socket;
		socket.connect("127.0.0.1", port, tls);
		std::this_thread::sleep_for(std::chrono::milliseconds(200));
		auto const start{std::chrono::steady_clock::now()};
		socket.disconnect();
		CHECK(std::chrono::steady_clock::now() - start < std::chrono::seconds(2));
		CHECK_FALSE(socket.is_connected());
	}
}

TEST_CASE("mp_websocket: what a server may not send in a frame")
{
	// text whole, text begun, gone on and ended, a ping, a closing frame
	CHECK(network::ws_frame_error(0x81, 0x05, false) == nullptr);
	CHECK(network::ws_frame_error(0x01, 0x7F, false) == nullptr);
	CHECK(network::ws_frame_error(0x00, 0x05, true) == nullptr);
	CHECK(network::ws_frame_error(0x80, 0x05, true) == nullptr);
	CHECK(network::ws_frame_error(0x89, 0x7D, true) == nullptr);
	CHECK(network::ws_frame_error(0x88, 0x02, false) == nullptr);

	CHECK(network::ws_frame_error(0x81, 0x85, false) != nullptr); // masked
	CHECK(network::ws_frame_error(0xC1, 0x05, false) != nullptr); // a reserved bit
	CHECK(network::ws_frame_error(0x83, 0x05, false) != nullptr); // unknown kinds
	CHECK(network::ws_frame_error(0x8B, 0x05, false) != nullptr);
	CHECK(network::ws_frame_error(0x09, 0x05, false) != nullptr); // a control frame in parts, or a long one
	CHECK(network::ws_frame_error(0x89, 0x7E, false) != nullptr);
	CHECK(network::ws_frame_error(0x80, 0x05, false) != nullptr); // goes on with nothing begun
	CHECK(network::ws_frame_error(0x81, 0x05, true) != nullptr); // begins before the other one ends
}

namespace
{

constexpr std::size_t allBytes{64 * 1024 * 1024};

// a server on this machine for one client: answers its handshake, sends the bytes given with the answer, then those after it
class HostileServer
{
public:
	HostileServer(std::string answer, std::string together, std::string after = {}, int const repeat = 1)
	    : thread([this, answer = std::move(answer), together = std::move(together), after = std::move(after), repeat]() {
		      asio::error_code ec;
		      asio::ip::tcp::socket socket{context};
		      acceptor.accept(socket, ec);
		      asio::streambuf request;
		      asio::read_until(socket, request, "\r\n\r\n", ec);
		      std::string const text{asio::buffers_begin(request.data()), asio::buffers_end(request.data())};
		      std::string const name{"Sec-WebSocket-Key: "};
		      auto const key{text.find(name)};
		      if (ec || key == std::string::npos)
		      {
			      return;
		      }
		      auto const start{key + name.size()};
		      auto const accept{network::compute_ws_accept_key(text.substr(start, text.find("\r\n", start) - start))};
		      auto const header{answer.empty() ? "HTTP/1.1 101 Switching Protocols\r\nSec-WebSocket-Accept: " + accept + "\r\n\r\n" : answer};
		      asio::write(socket, asio::buffer(header + together), ec);
		      for (int i = 0; i < repeat && !ec; ++i)
		      {
			      asio::write(socket, asio::buffer(after), ec);
		      }
		      // until the client goes
		      std::array<char, 1024> rest{};
		      while (!ec)
		      {
			      socket.read_some(asio::buffer(rest), ec);
		      }
	      })
	{
	}
	unsigned short port() const { return acceptor.local_endpoint().port(); }

private:
	asio::io_context context;
	asio::ip::tcp::acceptor acceptor{context, {asio::ip::address_v4::loopback(), 0}};
	std::jthread thread;
};

std::string text_frame(std::string const &payload)
{
	std::string frame{"\x81"};
	if (payload.size() <= 125)
	{
		frame.push_back(static_cast<char>(payload.size()));
	}
	else
	{
		frame.push_back(127);
		for (int shift = 56; shift >= 0; shift -= 8)
		{
			frame.push_back(static_cast<char>((static_cast<std::uint64_t>(payload.size()) >> shift) & 0xFF));
		}
	}
	return frame + payload;
}

// what the client got until it was disconnected, or until so many messages, for 10 s at most
struct Received
{
	std::size_t messages{0};
	std::string last;
	int closeCode{0};
};
Received receive(network::mp_websocket &socket, std::size_t const messages)
{
	Received result;
	for (int i = 0; i < 2000 && result.closeCode == 0 && result.messages < messages; ++i)
	{
		for (auto const &event : socket.poll_events(allBytes))
		{
			if (event.kind == network::ws_event::kind_t::message)
			{
				++result.messages;
				result.last = event.text;
			}
			else if (event.kind == network::ws_event::kind_t::disconnected)
			{
				result.closeCode = event.close_code;
			}
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}
	return result;
}

} // namespace

TEST_CASE("mp_websocket: messages of a server, whole and in parts")
{
	HostileServer server{{}, text_frame("one"), std::string("\x01\x02tw\x89\x00\x80\x01o", 9)};
	network::mp_websocket socket;
	socket.connect("127.0.0.1", server.port(), false);
	auto const received{receive(socket, 2)};
	CHECK(received.messages == 2);
	CHECK(received.last == "two");
	CHECK(received.closeCode == 0);
}

TEST_CASE("mp_websocket: thousands of empty frames sent with the handshake don't fill the stack")
{
	std::string frames;
	for (int i = 0; i < 7000; ++i)
	{
		frames += text_frame({});
	}
	HostileServer server{{}, frames, text_frame("end")};
	network::mp_websocket socket;
	socket.connect("127.0.0.1", server.port(), false);
	auto const received{receive(socket, 7001)};
	CHECK(received.messages == 7001);
	CHECK(received.last == "end");
}

TEST_CASE("mp_websocket: a server which breaks the rules is left")
{
	auto const closed = [](std::string answer, std::string const &together) {
		HostileServer server{std::move(answer), together};
		network::mp_websocket socket;
		socket.connect("127.0.0.1", server.port(), false);
		auto const received{receive(socket, 1)};
		CHECK(received.messages == 0);
		CHECK_FALSE(socket.is_connected());
		return received.closeCode;
	};
	// a masked frame, one said to be of 8 EiB, one a bit over the limit
	CHECK(closed({}, std::string("\x81\x81\x00\x00\x00\x00x", 7)) == 1002);
	CHECK(closed({}, std::string("\x81\x7F\x7F\xFF\xFF\xFF\xFF\xFF\xFF\xFF", 10)) == 1009);
	CHECK(closed({}, std::string("\x81\x7F\x00\x00\x00\x00\x00\x40\x00\x01", 10)) == 1009);
	// another key, another status, and an answer that never ends
	CHECK(closed("HTTP/1.1 101 Switching Protocols\r\nSec-WebSocket-Accept: x\r\n\r\n", {}) == 1002);
	CHECK(closed("HTTP/1.1 302 Found\r\nLocation: http://example.invalid/ 101 \r\n\r\n", {}) == 1002);
	CHECK(closed("HTTP/1.1 101 Switching Protocols\r\nX: " + std::string(100'000, 'x'), {}) == 1006);
}

TEST_CASE("mp_websocket: what waits for the game is limited, then the server is left")
{
	// 40 MiB while the game doesn't read
	HostileServer server{{}, {}, text_frame(std::string(1024 * 1024, 'x')), 40};
	network::mp_websocket socket;
	socket.connect("127.0.0.1", server.port(), false);
	for (int i = 0; i < 2000 && (i < 20 || socket.is_connected()); ++i)
	{
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}
	auto const received{receive(socket, 1)};
	CHECK(received.messages == 0);
	CHECK(received.closeCode == 1008);
}

TEST_CASE("mp_websocket: a flood is handed over in pieces")
{
	HostileServer server{{}, {}, text_frame(std::string(100'000, 'x')), 10};
	network::mp_websocket socket;
	socket.connect("127.0.0.1", server.port(), false);
	std::this_thread::sleep_for(std::chrono::milliseconds(300));
	std::size_t messages{0};
	for (int i = 0; i < 2000 && messages < 10; ++i)
	{
		auto const events{socket.poll_events(150'000)};
		CHECK(events.size() <= 3);
		messages += std::ranges::count(events, network::ws_event::kind_t::message, &network::ws_event::kind);
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}
	CHECK(messages == 10);
}
