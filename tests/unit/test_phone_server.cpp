#include "stdafx.h"
#include "doctest.h"
#include "application/lanaddresses.h"
#include "application/timetabledelay.h"
#include "application/phoneserver.h"

#include <asio.hpp>

#include <chrono>
#include <cstdint>
#include <string>
#include <string_view>
#include <thread>

// the timetable served to phones (application/phoneserver.h): the few addresses it answers, the stream of changes, the
// next port when one is taken; and which addresses of the machine are shown (application/lanaddresses.h)

namespace
{

constexpr std::uint32_t ipv4(int const a, int const b, int const c, int const d)
{
	return (static_cast<std::uint32_t>(a) << 24) | (static_cast<std::uint32_t>(b) << 16) | (static_cast<std::uint32_t>(c) << 8) | static_cast<std::uint32_t>(d);
}

asio::ip::tcp::socket connectTo(asio::io_context &context, std::uint16_t const port)
{
	asio::ip::tcp::socket socket{context};
	socket.connect({asio::ip::address_v4::loopback(), port});
	return socket;
}

// all the server sends before it closes the connection
std::string ask(std::uint16_t const port, std::string const &line)
{
	asio::io_context context;
	auto socket{connectTo(context, port)};
	asio::write(socket, asio::buffer(line + "\r\nHost: test\r\n\r\n"));
	std::string reply;
	asio::error_code error;
	asio::read(socket, asio::dynamic_buffer(reply), error);
	return reply;
}

bool waitForDevices(PhoneServer const &server, std::size_t const count)
{
	auto const until{std::chrono::steady_clock::now() + std::chrono::seconds(20)};
	while (server.Devices() != count && std::chrono::steady_clock::now() < until)
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	return server.Devices() == count;
}

} // namespace

TEST_CASE("phone server: the page and the data, nothing else")
{
	PhoneServer server{0, 1, "<p>page</p>", true};
	REQUIRE(server.Port() != 0);
	server.PublishTimetable(R"({"train":"1"})");
	server.PublishState(R"({"time":"1:00:00"})");

	CHECK(ask(server.Port(), "GET / HTTP/1.1").ends_with("<p>page</p>"));
	CHECK(ask(server.Port(), "GET /rozklad?x=1 HTTP/1.1").ends_with("<p>page</p>"));
	CHECK(ask(server.Port(), "GET /api/timetable.json HTTP/1.1").ends_with(R"({"timetable":{"train":"1"},"state":{"time":"1:00:00"}})"));
	CHECK(ask(server.Port(), "GET /../eu07.ini HTTP/1.1").starts_with("HTTP/1.1 404"));
	CHECK(ask(server.Port(), "GET /rozklad/ HTTP/1.1").starts_with("HTTP/1.1 404"));
	CHECK(ask(server.Port(), "POST / HTTP/1.1").starts_with("HTTP/1.1 405"));
	CHECK(ask(server.Port(), "nonsense").starts_with("HTTP/1.1 400"));
}

TEST_CASE("phone server: a device watching gets the changes and is counted until it goes")
{
	PhoneServer server{0, 1, "", true};
	asio::io_context context;
	{
		auto socket{connectTo(context, server.Port())};
		asio::write(socket, asio::buffer(std::string{"GET /events HTTP/1.1\r\n\r\n"}));
		CHECK(waitForDevices(server, 1));
		server.PublishState(R"({"time":"2:00:00"})");
		std::string received;
		asio::read_until(socket, asio::dynamic_buffer(received), "data: {\"time\":\"2:00:00\"}\n\n");
		CHECK(received.find("Content-Type: text/event-stream") != std::string::npos);
	}
	CHECK(waitForDevices(server, 0));
}

TEST_CASE("phone server: a taken port is skipped, and freed when the server goes")
{
	std::uint16_t first{0};
	{
		PhoneServer one{0, 1, "", true};
		first = one.Port();
		PhoneServer two{first, 10, "", true};
		CHECK(two.Port() != first);
		CHECK_FALSE(two.Rejected().empty());
		CHECK_THROWS(PhoneServer{first, 1, "", true});
	}
	PhoneServer again{first, 1, "", true};
	CHECK(again.Port() == first);
}

TEST_CASE("lan addresses: only private ones, the virtual ones when there is nothing else")
{
	CHECK(lan::IsLocalPeer(ipv4(127, 0, 0, 1)));
	CHECK(lan::IsLocalPeer(ipv4(172, 31, 0, 1)));
	CHECK_FALSE(lan::IsLocalPeer(ipv4(172, 32, 0, 1)));
	CHECK_FALSE(lan::IsLocalPeer(ipv4(8, 8, 8, 8)));

	auto const chosen{lan::Choose({{ipv4(172, 20, 0, 1), "vEthernet (WSL)", "Hyper-V Virtual Ethernet Adapter", false},
	                               {ipv4(192, 168, 56, 1), "Ethernet 2", "VirtualBox Host-Only Ethernet Adapter", false},
	                               {ipv4(192, 168, 1, 20), "Wi-Fi", "", true},
	                               {ipv4(169, 254, 3, 4), "Ethernet", "", false},
	                               {ipv4(100, 100, 0, 1), "Tailscale", "", false}})};
	REQUIRE(chosen.size() == 1);
	CHECK(chosen.front().ip == "192.168.1.20");

	CHECK(lan::Choose({{ipv4(172, 17, 0, 1), "docker0", "", false}}).size() == 1);
}

TEST_CASE("timetable delay: late after the scheduled time, the short way round midnight")
{
	using timetable_snapshot::MinutesAfter;
	CHECK(MinutesAfter(600.0, 603.0) == doctest::Approx(-3.0));
	CHECK(MinutesAfter(605.5, 603.0) == doctest::Approx(2.5));
	CHECK(MinutesAfter(2.0, 1439.0) == doctest::Approx(3.0));
	CHECK(MinutesAfter(1439.0, 2.0) == doctest::Approx(-3.0));
}

TEST_CASE("phone server: a device gets the images of the screen it watches, and only those")
{
	PhoneServer server{0, 1, "", true, [](ScreenImage const &image) { return "jpeg " + std::to_string(image.width); }};
	asio::io_context context;
	auto socket{connectTo(context, server.Port())};
	asio::write(socket, asio::buffer(std::string{"GET /events?screen=1 HTTP/1.1\r\n\r\n"}));
	CHECK(waitForDevices(server, 1));
	CHECK(server.Watched() == 2);
	server.PublishScreens(R"(["a","b"])");
	server.PublishFrame(0, {7, 1, {0, 0, 0, 0}});
	server.PublishFrame(1, {9, 1, {0, 0, 0, 0}});
	std::string received;
	asio::read_until(socket, asio::dynamic_buffer(received), "event: frame\ndata: {\"id\":1,\"v\":2}\n\n");
	CHECK(received.find("\"id\":0") == std::string::npos);
	CHECK(ask(server.Port(), "GET /screen/1.jpg?v=2 HTTP/1.1").ends_with("jpeg 9"));
	CHECK(ask(server.Port(), "GET /screen/5.jpg HTTP/1.1").starts_with("HTTP/1.1 404"));
	CHECK(ask(server.Port(), "GET /screen/-1.jpg HTTP/1.1").starts_with("HTTP/1.1 404"));
	CHECK(ask(server.Port(), "GET /screen/999999.jpg HTTP/1.1").starts_with("HTTP/1.1 404"));
	// another cab: the images of the one before are gone
	server.PublishScreens(R"(["c"])");
	CHECK(ask(server.Port(), "GET /screen/1.jpg HTTP/1.1").starts_with("HTTP/1.1 404"));
}
