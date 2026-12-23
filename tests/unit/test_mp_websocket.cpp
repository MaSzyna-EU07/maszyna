#include "stdafx.h"
#include "doctest.h"
#include "network/mp_websocket.h"

#include <asio.hpp>

#include <chrono>
#include <thread>

// the WebSocket client of the multiplayer (network/mp_websocket.h) without a server: what a build without TLS does with
// wss://, and that disconnect() doesn't wait for a server that never answers

TEST_CASE("mp_websocket: a build without TLS refuses wss:// at once, with a reason" * doctest::skip(network::mp_websocket::TlsSupported()))
{
	network::mp_websocket socket;
	socket.connect("example.invalid", 443, true);
	auto const events{socket.poll_events()};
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
