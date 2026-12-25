#include "stdafx.h"
#include "doctest.h"
#include "application/diagnosticserver.h"

#include <asio.hpp>

#include <chrono>
#include <cstddef>
#include <string>
#include <string_view>
#include <utility>
#include <thread>
#include <vector>

// the server of the diagnostic channel (application/diagnosticserver.h): the lines of a tool reach the main thread in their order
// and each reply goes back to the connection that sent it

namespace
{

// the requests that arrive within a few seconds, as the main thread takes them frame by frame
std::vector<DiagnosticRequest> waitFor(DiagnosticServer &server, std::size_t const count)
{
	std::vector<DiagnosticRequest> received;
	auto const until{std::chrono::steady_clock::now() + std::chrono::seconds(5)};
	while (received.size() < count && std::chrono::steady_clock::now() < until)
	{
		for (auto &request : server.Take())
			received.push_back(std::move(request));
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}
	return received;
}

std::string readLine(asio::ip::tcp::socket &socket)
{
	asio::streambuf buffer;
	asio::read_until(socket, buffer, '\n');
	std::string line{asio::buffers_begin(buffer.data()), asio::buffers_end(buffer.data())};
	return line;
}

} // namespace

TEST_CASE("diagnostic server: lines in order, replies to their sender, on the loopback only")
{
	DiagnosticServer server{0};
	REQUIRE(server.Port() != 0);

	asio::io_context context;
	asio::ip::tcp::socket first{context};
	first.connect({asio::ip::address_v4::loopback(), server.Port()});
	asio::ip::tcp::socket second{context};
	second.connect({asio::ip::address_v4::loopback(), server.Port()});

	asio::write(first, asio::buffer(std::string{"state\r\nmouse 10 20\n"}));
	auto const ofFirst{waitFor(server, 2)};
	REQUIRE(ofFirst.size() == 2);
	CHECK(ofFirst[0].line == "state");
	CHECK(ofFirst[1].line == "mouse 10 20");

	asio::write(second, asio::buffer(std::string{"screenshot\n"}));
	auto const ofSecond{waitFor(server, 1)};
	REQUIRE(ofSecond.size() == 1);
	CHECK(ofSecond[0].line == "screenshot");

	ofSecond[0].answer("two");
	ofFirst[0].answer("one");
	CHECK(readLine(first) == "one\n");
	CHECK(readLine(second) == "two\n");
}

TEST_CASE("diagnostic server: a line too long ends its connection, the server takes the next one")
{
	DiagnosticServer server{0};
	asio::io_context context;
	{
		asio::ip::tcp::socket socket{context};
		socket.connect({asio::ip::address_v4::loopback(), server.Port()});
		asio::error_code ignored;
		asio::write(socket, asio::buffer(std::string(100 * 1024, 'x')), ignored);
	}
	asio::ip::tcp::socket socket{context};
	socket.connect({asio::ip::address_v4::loopback(), server.Port()});
	asio::write(socket, asio::buffer(std::string{"state\n"}));
	auto const received{waitFor(server, 2)};
	REQUIRE(received.size() == 2);
	// the end of the first connection, and the line of the second, in whichever order the thread of the server met them
	auto const closedFirst{received[0].closed};
	auto const &line{closedFirst ? received[1] : received[0]};
	CHECK((closedFirst ? received[0] : received[1]).closed);
	CHECK_FALSE(line.closed);
	CHECK(line.line == "state");
}

TEST_CASE("diagnostic server: a connection closed by its tool is handed out as closed, after its lines")
{
	DiagnosticServer server{0};
	asio::io_context context;
	{
		asio::ip::tcp::socket socket{context};
		socket.connect({asio::ip::address_v4::loopback(), server.Port()});
		asio::write(socket, asio::buffer(std::string{"command independentbrakeincrease 0 0 press\n"}));
	}
	auto const received{waitFor(server, 2)};
	REQUIRE(received.size() == 2);
	CHECK(received[0].line == "command independentbrakeincrease 0 0 press");
	CHECK_FALSE(received[0].closed);
	CHECK(received[1].closed);
}

TEST_CASE("diagnostic server: what a line holds down and the line that lets it go")
{
	auto const key{DiagnosticHoldOf("press shift")};
	REQUIRE(key.has_value());
	CHECK(key->what == "key shift");
	CHECK(key->release == "release shift");
	CHECK(key->pressed);

	auto const button{DiagnosticHoldOf("button left release")};
	REQUIRE(button.has_value());
	CHECK(button->what == "button left");
	CHECK_FALSE(button->pressed);
	// a button without an action is pressed, as scripted_input reads it
	auto const bare{DiagnosticHoldOf("button right")};
	REQUIRE(bare.has_value());
	CHECK(bare->pressed);
	CHECK(bare->release == "button right release");

	auto const command{DiagnosticHoldOf("command trainbrakeset 0.5 0 press")};
	REQUIRE(command.has_value());
	CHECK(command->what == "command trainbrakeset");
	CHECK(command->release == "command trainbrakeset 0.5 0 release");
	CHECK(command->pressed);

	// a tap, a move and a command pressed and released at once hold nothing
	CHECK_FALSE(DiagnosticHoldOf("tap alt").has_value());
	CHECK_FALSE(DiagnosticHoldOf("mouse 10 20").has_value());
	CHECK_FALSE(DiagnosticHoldOf("command batteryenable 0 0 tap").has_value());
	CHECK_FALSE(DiagnosticHoldOf("command batteryenable").has_value());
}

TEST_CASE("diagnostic server: a connection that speaks http is closed before any of its lines")
{
	DiagnosticServer server{0};
	asio::io_context context;
	asio::ip::tcp::socket socket{context};
	socket.connect({asio::ip::address_v4::loopback(), server.Port()});
	asio::error_code ignored;
	asio::write(socket, asio::buffer(std::string{"POST / HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\nquit\n"}), ignored);
	auto const received{waitFor(server, 1)};
	REQUIRE(received.size() == 1);
	CHECK(received[0].closed);
}

TEST_CASE("diagnostic server: each connection has its own number")
{
	DiagnosticServer server{0};
	asio::io_context context;
	asio::ip::tcp::socket first{context};
	first.connect({asio::ip::address_v4::loopback(), server.Port()});
	asio::write(first, asio::buffer(std::string{"state\n"}));
	auto const ofFirst{waitFor(server, 1)};
	asio::ip::tcp::socket second{context};
	second.connect({asio::ip::address_v4::loopback(), server.Port()});
	asio::write(second, asio::buffer(std::string{"state\n"}));
	auto const ofSecond{waitFor(server, 1)};
	REQUIRE(ofFirst.size() == 1);
	REQUIRE(ofSecond.size() == 1);
	CHECK(ofFirst[0].connection != ofSecond[0].connection);
}

TEST_CASE("diagnostic server: a later line that ends as http is an ordinary line")
{
	DiagnosticServer server{0};
	asio::io_context context;
	asio::ip::tcp::socket socket{context};
	socket.connect({asio::ip::address_v4::loopback(), server.Port()});
	asio::write(socket, asio::buffer(std::string{"state\ntext GET / HTTP/1.1\n"}));
	auto const received{waitFor(server, 2)};
	REQUIRE(received.size() == 2);
	CHECK_FALSE(received[1].closed);
	CHECK(received[1].line == "text GET / HTTP/1.1");
}
