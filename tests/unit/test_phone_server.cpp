#include "stdafx.h"
#include "doctest.h"
#include "application/lanaddresses.h"
#include "application/phonecrypto.h"
#include "application/phonepage.h"
#include "application/phoneserver.h"
#include "application/timetablecardjson.h"
#include "audio/wavebytes.h"

#include <asio.hpp>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>
#include <thread>

// the timetable served to phones (application/phoneserver.h): the few addresses it answers, the stream of changes, the
// next port when one is taken; and which addresses of the machine are shown (application/lanaddresses.h)

namespace
{

// an image of a screen couldn't be made
struct ImageNotMade : std::runtime_error
{
	using std::runtime_error::runtime_error;
};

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

// waits for the work given to the context, at most 20 s: a server which doesn't answer fails the test, not hangs the build
void finish(asio::io_context &context, asio::ip::tcp::socket &socket, bool const &done)
{
	context.restart();
	context.run_for(std::chrono::seconds(20));
	if (done)
		return;
	asio::error_code ignored;
	socket.close(ignored);
	context.restart();
	context.run();
	FAIL_CHECK("the server didn't answer in time");
}

// what comes up to the text and with it, maybe more
std::string readUntil(asio::io_context &context, asio::ip::tcp::socket &socket, std::string const &text)
{
	std::string received;
	auto done{false};
	asio::async_read_until(socket, asio::dynamic_buffer(received), text, [&done](asio::error_code const &error, std::size_t) { done = false == static_cast<bool>(error); });
	finish(context, socket, done);
	return received;
}

// all the server sends before it closes the connection
std::string ask(std::uint16_t const port, std::string const &line)
{
	asio::io_context context;
	auto socket{connectTo(context, port)};
	asio::write(socket, asio::buffer(line + "\r\nHost: test\r\n\r\n"));
	std::string reply;
	auto done{false};
	asio::async_read(socket, asio::dynamic_buffer(reply), [&done](asio::error_code const &, std::size_t) { done = true; });
	finish(context, socket, done);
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
	CHECK(ask(server.Port(), "GET /touch HTTP/1.1").starts_with("HTTP/1.1 405"));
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
		auto const received{readUntil(context, socket, "data: {\"time\":\"2:00:00\"}\n\n")};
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
		// the reason of the system is shown in the window: writing it out as json throws on what isn't utf-8
		for (auto const &reason : two.Rejected())
			CHECK_NOTHROW(nlohmann::json(reason).dump());
		CHECK_THROWS(PhoneServer{first, 1, "", true});
	}
	PhoneServer again{first, 1, "", true};
	CHECK(again.Port() == first);
}

TEST_CASE("phone server: a number which isn't a port gives the default one")
{
	CHECK(PhoneServer::PortOf(1) == 1);
	CHECK(PhoneServer::PortOf(8080) == 8080);
	CHECK(PhoneServer::PortOf(65535) == 65535);
	for (auto const asked : {0, -1, 65536})
		CHECK(PhoneServer::PortOf(asked) == 7424);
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

TEST_CASE("timetable card: the json the page draws has the pages, their things and the rows, each in its place")
{
	timetable::CardElement line;
	line.x2 = 5.f;
	line.width = 1.f;
	timetable::CardElement text;
	text.shape = timetable::CardShape::text;
	text.text = "Koluszki";
	text.color = {255, 0, 16};
	timetable::Card card;
	card.pages.push_back({100.f, 200.f, 0.f, {line, text}});
	card.rows = {{}, {10.f, 20.f}};
	CHECK(timetable::CardJson(card) == R"({"pages":[{"elements":[["l",0.0,0.0,5.0,0.0,1.0,"#000000"],["t",0.0,0.0,0.0,"Koluszki",false,"#ff0010"]],"height":200.0,"width":100.0}],"rows":[[0.0,0.0],[10.0,20.0]]})");
}

TEST_CASE("phone server: a device gets the images of the screen it watches, and only those")
{
	PhoneServer server{0, 1, "", true};
	asio::io_context context;
	auto socket{connectTo(context, server.Port())};
	asio::write(socket, asio::buffer(std::string{"GET /events?screen=1 HTTP/1.1\r\n\r\n"}));
	CHECK(waitForDevices(server, 1));
	CHECK(server.Watched() == 2);
	server.PublishScreens({"a", "b"});
	server.PublishFrame(0, [] { return std::string{"jpeg 7"}; });
	server.PublishFrame(1, [] { return std::string{"jpeg 9"}; });
	auto const received{readUntil(context, socket, "event: frame\ndata: {\"id\":1,\"v\":2}\n\n")};
	CHECK(received.find("\"id\":0") == std::string::npos);
	CHECK(ask(server.Port(), "GET /screen/1.jpg?v=2 HTTP/1.1").ends_with("jpeg 9"));
	CHECK(ask(server.Port(), "GET /screen/5.jpg HTTP/1.1").starts_with("HTTP/1.1 404"));
	CHECK(ask(server.Port(), "GET /screen/-1.jpg HTTP/1.1").starts_with("HTTP/1.1 404"));
	CHECK(ask(server.Port(), "GET /screen/999999.jpg HTTP/1.1").starts_with("HTTP/1.1 404"));
	// another cab: the images of the one before are gone
	server.DropFrames();
	CHECK(ask(server.Port(), "GET /screen/1.jpg HTTP/1.1").starts_with("HTTP/1.1 404"));
}

TEST_CASE("phone server: a request without the token of the run is refused")
{
	PhoneServer server{0, 1, "the page", true, {"secret", ""}};
	CHECK(ask(server.Port(), "GET / HTTP/1.1").starts_with("HTTP/1.1 403"));
	CHECK(ask(server.Port(), "GET /?t=secre HTTP/1.1").starts_with("HTTP/1.1 403"));
	CHECK(ask(server.Port(), "GET /events?screen=0 HTTP/1.1").starts_with("HTTP/1.1 403"));
	CHECK(ask(server.Port(), "GET /ekran?n=2&t=secret HTTP/1.1").ends_with("the page"));
}

TEST_CASE("phone server: three watch one screen, the fourth is told it is full")
{
	PhoneServer server{0, 1, "the page", true};
	server.PublishTimetable(R"({"train":"11012"})");
	server.PublishScreens({"a", "b"});
	asio::io_context context;
	std::vector<asio::ip::tcp::socket> watching;
	auto const watch = [&context, &server, &watching](std::string const &target) {
		auto socket{connectTo(context, server.Port())};
		asio::write(socket, asio::buffer("GET " + target + " HTTP/1.1\r\n\r\n"));
		auto const received{readUntil(context, socket, "event: ")};
		watching.push_back(std::move(socket));
		return received.find("retry: 5000") != std::string::npos;
	};
	for (auto i{0}; i < 3; ++i)
		CHECK_FALSE(watch("/events?screen=1"));
	CHECK(watch("/events?screen=1"));
	// what it needs to show the choice of the other screens comes with the refusal
	auto const refusal{ask(server.Port(), "GET /events?screen=1 HTTP/1.1")};
	CHECK(refusal.find("event: timetable\ndata: {\"train\":\"11012\"}\n\n") != std::string::npos);
	CHECK(refusal.find("event: screens\ndata: [\"a\",\"b\"]\n\n") != std::string::npos);
	CHECK(refusal.ends_with("event: full\ndata: \"full\"\n\n"));
	// another screen and the timetable have their own places, and pages are still served
	CHECK_FALSE(watch("/events?screen=0"));
	CHECK_FALSE(watch("/events"));
	CHECK(ask(server.Port(), "GET / HTTP/1.1").ends_with("the page"));
}

TEST_CASE("phone crypto: what is sealed opens with its key alone")
{
	auto const key{phone_crypto::Random(phone_crypto::keyBytes)};
	auto const sealed{phone_crypto::Seal("IC 11012", key, 1)};
	CHECK(sealed.find("11012") == std::string::npos);
	CHECK(phone_crypto::Open(sealed, key) == std::string{"IC 11012"});
	CHECK_FALSE(phone_crypto::Open(sealed, phone_crypto::Random(phone_crypto::keyBytes)).has_value());
	auto changed{sealed};
	changed.back() = changed.back() == 'x' ? 'y' : 'x';
	CHECK_FALSE(phone_crypto::Open(changed, key).has_value());
	// what nacl-fast.min.js of the page makes of the same text, key and nonce
	CHECK(phone_crypto::Hex(phone_crypto::Seal("IC 11012", std::string(phone_crypto::keyBytes, '\x01'), 258)) == "020100000000000000000000000000000000000000000000610488c3a0af588d29e5b43687dcbd3ea750368f0d457b20");
	CHECK_THROWS(phone_crypto::Seal("IC 11012", "short", 1));
	CHECK(phone_crypto::Base64("Ma") == "TWE=");
	CHECK(phone_crypto::Base64("Man!") == "TWFuIQ==");
}

TEST_CASE("phone server: with a key the data and the images leave sealed")
{
	auto const key{phone_crypto::Random(phone_crypto::keyBytes)};
	PhoneServer server{0, 1, "the page", true, {"", key}};
	asio::io_context context;
	auto socket{connectTo(context, server.Port())};
	asio::write(socket, asio::buffer(std::string{"GET /events?screen=0 HTTP/1.1\r\n\r\n"}));
	CHECK(waitForDevices(server, 1));
	server.PublishTimetable(R"({"train":"11012"})");
	server.PublishFrame(0, [] { return std::string{"picture of the cab"}; });
	auto const received{readUntil(context, socket, "event: frame\ndata: ")};
	CHECK(received.find("11012") == std::string::npos);
	auto const image{ask(server.Port(), "GET /screen/0.jpg HTTP/1.1")};
	CHECK(image.find("picture") == std::string::npos);
	CHECK(phone_crypto::Open(image.substr(image.find("\r\n\r\n") + 4), key) == std::string{"picture of the cab"});
}

TEST_CASE("phone crypto: digits back to bytes, nothing for anything else")
{
	std::string const bytes{"\x00\xff\x1a", 3};
	CHECK(phone_crypto::FromHex(phone_crypto::Hex(bytes)) == bytes);
	CHECK(phone_crypto::FromHex("0").empty());
	CHECK(phone_crypto::FromHex("0g").empty());
	CHECK(phone_crypto::FromHex("-1").empty());
}

namespace
{

// the secret of the stream, from the sealed event which brings it
std::string seatOf(std::string_view const received, std::string const &key)
{
	std::string_view constexpr digits{"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/"};
	std::string_view constexpr head{"event: seat\ndata: "};
	auto const begin{received.find(head) + head.size()};
	std::string sealed;
	std::uint32_t bits{0};
	auto count{0};
	for (auto const c : received.substr(begin, received.find('\n', begin) - begin))
	{
		if (c == '=')
			break;
		bits = (bits << 6) | static_cast<std::uint32_t>(digits.find(c));
		count += 6;
		if (count >= 8)
		{
			count -= 8;
			sealed += static_cast<char>((bits >> count) & 255);
		}
	}
	auto const text{phone_crypto::Open(sealed, key).value_or("\"\"")};
	return text.substr(1, text.size() - 2);
}

} // namespace

TEST_CASE("phone server: a touch comes once, from a device which watches the screen")
{
	auto const key{phone_crypto::Random(phone_crypto::keyBytes)};
	PhoneServer server{0, 1, "", true, {"", key}, {.touch = std::chrono::minutes(1)}};
	asio::io_context context;
	auto socket{connectTo(context, server.Port())};
	asio::write(socket, asio::buffer(std::string{"GET /events?screen=1 HTTP/1.1\r\n\r\n"}));
	server.PublishFrame(1, [] { return std::string{"image"}; });
	auto const seat{seatOf(readUntil(context, socket, "event: frame\ndata: "), key)};
	REQUIRE(seat.size() == 16);

	auto number{std::uint64_t{1} << 40};
	auto const line = [&number](std::string const &text, std::string const &with) { return "POST /touch?m=" + phone_crypto::Hex(phone_crypto::Seal(text, with, ++number)) + " HTTP/1.1"; };
	auto const message = [&seat](std::string const &rest) { return R"({"seat":")" + seat + R"(",)" + rest + "}"; };
	auto const taken = [&server](std::string const &request) { return ask(server.Port(), request).starts_with("HTTP/1.1 200"); };

	auto const good{line(message(R"("n":1,"screen":1,"x":0.25,"y":0.5)"), key)};
	CHECK(taken(good));
	// heard on the network and sent again
	CHECK_FALSE(taken(good));
	CHECK_FALSE(taken(line(message(R"("n":1,"screen":1,"x":0.5,"y":0.5)"), key)));
	// another screen, off the image, another key, no number, no such stream, nonsense
	CHECK_FALSE(taken(line(message(R"("n":2,"screen":0,"x":0.5,"y":0.5)"), key)));
	CHECK_FALSE(taken(line(message(R"("n":2,"screen":1,"x":1.5,"y":0.5)"), key)));
	CHECK_FALSE(taken(line(message(R"("n":2,"screen":1,"x":0.5,"y":0.5)"), phone_crypto::Random(phone_crypto::keyBytes))));
	CHECK_FALSE(taken(line(message(R"("screen":1,"x":0.5,"y":0.5)"), key)));
	CHECK_FALSE(taken(line(R"({"seat":"x","n":2,"screen":1,"x":0.5,"y":0.5})", key)));
	CHECK_FALSE(taken(line("[]", key)));
	CHECK_FALSE(taken("POST /touch?m=zz HTTP/1.1"));

	auto const touches{server.TakeTouches()};
	REQUIRE(touches.size() == 1);
	CHECK(touches.front().screen == 1);
	CHECK(touches.front().x == doctest::Approx(0.25f));
	CHECK(touches.front().y == doctest::Approx(0.5f));
	CHECK(server.TakeTouches().empty());

	// no more than the game is left to take
	for (std::size_t i = 0; i < PhoneServer::mostTouches; ++i)
		CHECK(taken(line(message(R"("screen":1,"x":0,"y":1,"n":)" + std::to_string(i + 2)), key)));
	CHECK_FALSE(taken(line(message(R"("screen":1,"x":0,"y":1,"n":99)"), key)));
	CHECK(server.TakeTouches().size() == PhoneServer::mostTouches);

	// another cab: a touch of a screen of the one before is let go, one of an image which isn't there is refused
	CHECK(taken(line(message(R"("n":100,"screen":1,"x":0,"y":1)"), key)));
	server.DropFrames();
	CHECK(server.TakeTouches().empty());
	CHECK_FALSE(taken(line(message(R"("n":101,"screen":1,"x":0,"y":1)"), key)));
}

TEST_CASE("phone server: touches the game doesn't take, as with the editor open, don't wait for it")
{
	auto const key{phone_crypto::Random(phone_crypto::keyBytes)};
	PhoneServer server{0, 1, "", true, {"", key}, {.touch = std::chrono::milliseconds(1)}};
	asio::io_context context;
	auto socket{connectTo(context, server.Port())};
	asio::write(socket, asio::buffer(std::string{"GET /events?screen=1 HTTP/1.1\r\n\r\n"}));
	server.PublishFrame(1, [] { return std::string{"image"}; });
	auto const seat{seatOf(readUntil(context, socket, "event: frame\ndata: "), key)};
	std::this_thread::sleep_for(std::chrono::milliseconds(5));
	auto const box{phone_crypto::Seal(R"({"seat":")" + seat + R"(","n":1,"screen":1,"x":0,"y":0})", key, std::uint64_t{1} << 40)};
	CHECK(ask(server.Port(), "POST /touch?m=" + phone_crypto::Hex(box) + " HTTP/1.1").starts_with("HTTP/1.1 403"));
	CHECK(server.TakeTouches().empty());
}

TEST_CASE("phone page: whole, listening for all the server sends, with a text no translation can break out of")
{
	auto const page{PhonePage("</script><b>\"scan\"")};
	CHECK(page.starts_with("<!DOCTYPE html>"));
	CHECK(page.ends_with("</script>\n</body>\n</html>\n"));
	CHECK(page.find("scanAgain = \"\\u003c/script>\\u003cb>\\\"scan\\\"\"") != std::string::npos);
	for (std::string const name : {"seat", "timetable", "state", "screens", "frame", "full"})
		CHECK_MESSAGE(page.find("addEventListener(\"" + name + "\"") != std::string::npos, name);
	auto const count = [&page](std::string_view const text) {
		auto found{0};
		for (auto at{page.find(text)}; at != std::string::npos; at = page.find(text, at + 1))
			++found;
		return found;
	};
	CHECK(count("<script>") == count("</script>"));
}

TEST_CASE("phone server: a page which comes back takes over from the stream it left")
{
	PhoneServer server{0, 1, "", true};
	asio::io_context context;
	std::vector<asio::ip::tcp::socket> watching;
	for (auto i{0}; i < 5; ++i)
	{
		watching.push_back(connectTo(context, server.Port()));
		asio::write(watching.back(), asio::buffer(std::string{"GET /events?me=abc HTTP/1.1\r\n\r\n"}));
		CHECK(readUntil(context, watching.back(), "event: ").find("retry: 2000") != std::string::npos);
	}
}

TEST_CASE("phone server: an image which can't be made is reported, and the next one goes out")
{
	PhoneServer server{0, 1, "", true};
	server.PublishFrame(0, []() -> std::string { throw ImageNotMade{"no image"}; });
	server.PublishFrame(1, [] { return std::string{"image"}; });
	CHECK(ask(server.Port(), "GET /screen/1.jpg HTTP/1.1").ends_with("image"));
	CHECK(server.Ready(0));
	CHECK(server.TakeFailures() == std::vector<std::string>{"no image"});
}

TEST_CASE("phone server: one address holds no more connections than its share")
{
	PhoneServer server{0, 1, "", true, {}, {.request = std::chrono::milliseconds(1500)}};
	asio::io_context context;
	std::vector<asio::ip::tcp::socket> held;
	for (auto i{0}; i < 12; ++i)
		held.push_back(connectTo(context, server.Port()));
	CHECK_FALSE(ask(server.Port(), "GET / HTTP/1.1").starts_with("HTTP/1.1 200"));
	// connections which ask for nothing are closed after a while
	auto const until{std::chrono::steady_clock::now() + std::chrono::seconds(20)};
	auto served{false};
	while (false == served && std::chrono::steady_clock::now() < until)
	{
		std::this_thread::sleep_for(std::chrono::milliseconds(50));
		served = ask(server.Port(), "GET / HTTP/1.1").starts_with("HTTP/1.1 200");
	}
	CHECK(served);
}

TEST_CASE("phone server: the radio goes to the devices, and those which play it are counted until they go")
{
	PhoneServer server{0, 1, "", true};
	asio::io_context context;
	auto silent{connectTo(context, server.Port())};
	asio::write(silent, asio::buffer(std::string{"GET /events?screen=1 HTTP/1.1\r\n\r\n"}));
	CHECK(waitForDevices(server, 1));
	CHECK(server.Listening() == 0);
	auto made{0};
	auto const wave = [&made] { ++made; return std::string{"wave"}; };
	server.PublishRadio(R"({"play":[1]})", {{3, wave}});
	server.PublishRadio(R"({"play":[2]})", {{3, wave}, {4, []() -> std::string { throw ImageNotMade{"no such file"}; }}});
	// also to one which doesn't play it: the page shows its button by it
	readUntil(context, silent, R"(,"radio":{"play":[2]}})");
	// made once, and the one which couldn't be made is missing without a harm to the other
	CHECK(ask(server.Port(), "GET /sound/3.wav HTTP/1.1").ends_with("wave"));
	CHECK(made == 1);
	CHECK(ask(server.Port(), "GET /sound/4.wav HTTP/1.1").starts_with("HTTP/1.1 404"));
	CHECK(ask(server.Port(), "GET /sound/-3.wav HTTP/1.1").starts_with("HTTP/1.1 404"));
	CHECK(ask(server.Port(), "GET /sound/.wav HTTP/1.1").starts_with("HTTP/1.1 404"));
	CHECK(server.TakeFailures() == std::vector<std::string>{"no such file"});
	{
		// one which comes later is told what plays, and for how long it has been
		auto playing{connectTo(context, server.Port())};
		asio::write(playing, asio::buffer(std::string{"GET /events?screen=1&radio=1 HTTP/1.1\r\n\r\n"}));
		CHECK(readUntil(context, playing, R"(,"radio":{"play":[2]}})").find(R"(event: radio
data: {"age":)") != std::string::npos);
		CHECK(server.Listening() == 1);
	}
	auto const until{std::chrono::steady_clock::now() + std::chrono::seconds(20)};
	while (server.Listening() != 0 && std::chrono::steady_clock::now() < until)
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	CHECK(server.Listening() == 0);
}

TEST_CASE("phone server: the sounds of the radio which ended are kept for a while, not for ever")
{
	PhoneServer server{0, 1, "", true};
	for (auto number{0}; number < 9; ++number)
		server.PublishRadio("{}", {{number, [] { return std::string{"wave"}; }}});
	CHECK(ask(server.Port(), "GET /sound/8.wav HTTP/1.1").ends_with("wave"));
	CHECK(ask(server.Port(), "GET /sound/0.wav HTTP/1.1").starts_with("HTTP/1.1 404"));
}

TEST_CASE("wave bytes: a header of 44 bytes and the samples, the low byte first")
{
	std::vector<std::int16_t> const samples{1, -2};
	auto const bytes{audio::WaveBytes(samples, 22050)};
	CHECK(phone_crypto::Hex(bytes) == "524946462800000057415645666d7420100000000100010022560000"
	                                  "44ac00000200100064617461040000000100feff");
}
