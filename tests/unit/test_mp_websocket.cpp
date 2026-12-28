/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "doctest.h"
#include "network/mp_websocket.h"

#include <asio.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

// the WebSocket client of the multiplayer (network/mp_websocket.h): what a build without TLS does with wss://, that disconnect()
// doesn't wait for a server that never answers, what it takes from a hostile server, and wss:// over the system's libcurl

TEST_CASE("mp_websocket: a build with an implementation of TLS has it at run time")
{
#if defined(_WIN32) || defined(EU07_WITH_CURL)
	// WinHTTP comes with Windows. libcurl isn't linked, it's loaded when first needed: the tests below don't quietly skip one that
	// failed to load
	CHECK(network::WebSocket::TlsSupported());
#else
	CHECK_FALSE(network::WebSocket::TlsSupported());
#endif
}

TEST_CASE("mp_websocket: a build without TLS refuses wss:// at once, with a reason" * doctest::skip(network::WebSocket::TlsSupported()))
{
	network::WebSocket socket;
	socket.Connect("example.invalid", 443, true);
	auto const events{socket.PollEvents(1024 * 1024)};
	REQUIRE(events.size() == 1);
	CHECK(events[0].kind == network::SocketEvent::Kind::disconnected);
	CHECK(events[0].closeCode == 1015);
	CHECK_FALSE(events[0].text.empty());
	CHECK_FALSE(socket.IsConnected());
}

TEST_CASE("mp_websocket: Disconnect() doesn't wait for a server that never answers")
{
	// a listening socket that never accepts: the system completes the TCP connection, and the opening handshake (the HTTP
	// request, or before it the TLS one) then gets no answer, as from a server that is gone
	asio::io_context context;
	asio::ip::tcp::acceptor silent{context, {asio::ip::address_v4::loopback(), 0}};
	auto const port{silent.local_endpoint().port()};
	for (bool const tls : {false, true})
	{
		CAPTURE(tls);
		network::WebSocket socket;
		socket.Connect("127.0.0.1", port, tls);
		std::this_thread::sleep_for(std::chrono::milliseconds(200));
		auto const start{std::chrono::steady_clock::now()};
		socket.Disconnect();
		CHECK(std::chrono::steady_clock::now() - start < std::chrono::seconds(2));
		CHECK_FALSE(socket.IsConnected());
	}
}

TEST_CASE("mp_websocket: what a server may not send in a frame")
{
	// text whole, text begun, gone on and ended, a ping, a closing frame
	CHECK(network::WsFrameError(0x81, 0x05, false) == nullptr);
	CHECK(network::WsFrameError(0x01, 0x7F, false) == nullptr);
	CHECK(network::WsFrameError(0x00, 0x05, true) == nullptr);
	CHECK(network::WsFrameError(0x80, 0x05, true) == nullptr);
	CHECK(network::WsFrameError(0x89, 0x7D, true) == nullptr);
	CHECK(network::WsFrameError(0x88, 0x02, false) == nullptr);

	CHECK(network::WsFrameError(0x81, 0x85, false) != nullptr); // masked
	CHECK(network::WsFrameError(0xC1, 0x05, false) != nullptr); // a reserved bit
	CHECK(network::WsFrameError(0x83, 0x05, false) != nullptr); // unknown kinds
	CHECK(network::WsFrameError(0x8B, 0x05, false) != nullptr);
	CHECK(network::WsFrameError(0x09, 0x05, false) != nullptr); // a control frame in parts, or a long one
	CHECK(network::WsFrameError(0x89, 0x7E, false) != nullptr);
	CHECK(network::WsFrameError(0x80, 0x05, false) != nullptr); // goes on with nothing begun
	CHECK(network::WsFrameError(0x81, 0x05, true) != nullptr); // begins before the other one ends
}

namespace
{

constexpr std::size_t allBytes{64 * 1024 * 1024};

// asks again and again, for 10 s at most
template <typename Condition> bool waitUntil(Condition const &condition)
{
	auto const end{std::chrono::steady_clock::now() + std::chrono::seconds(10)};
	while (false == condition())
	{
		if (std::chrono::steady_clock::now() > end)
		{
			return false;
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}
	return true;
}

// a server on this machine for one client: answers its handshake, sends the bytes given with the answer, then those after it
class HostileServer
{
public:
	HostileServer(std::string answer, std::string together, std::string after = {}, int const repeat = 1)
	    : thread([this, answer = std::move(answer), together = std::move(together), after = std::move(after), repeat]() {
		      serve(answer, together, after, repeat);
	      })
	{
	}
	unsigned short port() const { return acceptor.local_endpoint().port(); }

private:
	void serve(std::string const &answer, std::string const &together, std::string const &after, int const repeat)
	{
		asio::error_code ec;
		asio::ip::tcp::socket socket{context};
		acceptor.accept(socket, ec);
		asio::streambuf request;
		asio::read_until(socket, request, "\r\n\r\n", ec);
		auto const header{answer.empty() ? acceptance({asio::buffers_begin(request.data()), asio::buffers_end(request.data())}) : answer};
		if (ec || header.empty())
		{
			return;
		}
		asio::write(socket, asio::buffer(header + together), ec);
		for (int i = 0; i < repeat; ++i)
		{
			asio::write(socket, asio::buffer(after), ec);
		}
		// until the client goes
		std::array<char, 1024> rest{};
		while (!ec)
		{
			socket.read_some(asio::buffer(rest), ec);
		}
	}
	// the answer which accepts the request of the client, empty without a key in it
	static std::string acceptance(std::string const &request)
	{
		constexpr std::string_view name{"Sec-WebSocket-Key: "};
		auto const key{request.find(name)};
		if (key == std::string::npos)
		{
			return {};
		}
		auto const rest{std::string_view(request).substr(key + name.size())};
		return "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: " + network::ComputeWsAcceptKey(rest.substr(0, rest.find("\r\n"))) + "\r\n\r\n";
	}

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
void note(Received &result, network::SocketEvent const &event)
{
	if (event.kind == network::SocketEvent::Kind::message)
	{
		++result.messages;
		result.last = event.text;
	}
	else if (event.kind == network::SocketEvent::Kind::disconnected)
	{
		result.closeCode = event.closeCode;
	}
}
Received receive(network::WebSocket &socket, std::size_t const messages)
{
	Received result;
	waitUntil([&socket, &result, messages]() {
		for (auto const &event : socket.PollEvents(allBytes))
		{
			note(result, event);
		}
		return result.closeCode != 0 || result.messages >= messages;
	});
	return result;
}

} // namespace

TEST_CASE("mp_websocket: messages of a server, whole and in parts")
{
	HostileServer server{{}, text_frame("one"), std::string("\x01\x02tw\x89\x00\x80\x01o", 9)};
	network::WebSocket socket;
	socket.Connect("127.0.0.1", server.port(), false);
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
	network::WebSocket socket;
	socket.Connect("127.0.0.1", server.port(), false);
	auto const received{receive(socket, 7001)};
	CHECK(received.messages == 7001);
	CHECK(received.last == "end");
}

TEST_CASE("mp_websocket: a server which breaks the rules is left")
{
	auto const closed = [](std::string answer, std::string const &together) {
		HostileServer server{std::move(answer), together};
		network::WebSocket socket;
		socket.Connect("127.0.0.1", server.port(), false);
		auto const received{receive(socket, 1)};
		CHECK(received.messages == 0);
		CHECK_FALSE(socket.IsConnected());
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
	network::WebSocket socket;
	socket.Connect("127.0.0.1", server.port(), false);
	std::this_thread::sleep_for(std::chrono::milliseconds(100));
	waitUntil([&socket]() { return false == socket.IsConnected(); });
	auto const received{receive(socket, 1)};
	CHECK(received.messages == 0);
	CHECK(received.closeCode == 1008);
}

TEST_CASE("mp_websocket: a flood is handed over in pieces")
{
	HostileServer server{{}, {}, text_frame(std::string(100'000, 'x')), 10};
	network::WebSocket socket;
	socket.Connect("127.0.0.1", server.port(), false);
	std::this_thread::sleep_for(std::chrono::milliseconds(300));
	std::size_t messages{0};
	waitUntil([&socket, &messages]() {
		auto const events{socket.PollEvents(150'000)};
		CHECK(events.size() <= 3);
		messages += static_cast<std::size_t>(std::ranges::count(events, network::SocketEvent::Kind::message, &network::SocketEvent::kind));
		return messages >= 10;
	});
	CHECK(messages == 10);
}

namespace
{

// answers whoever connects at once, without TLS, and leaves
class PlainServer
{
public:
	PlainServer() { accept(); }
	~PlainServer() { context.stop(); }
	PlainServer(PlainServer const &) = delete;
	PlainServer &operator=(PlainServer const &) = delete;
	unsigned short port() const { return acceptor.local_endpoint().port(); }

private:
	void accept()
	{
		acceptor.async_accept([this](asio::error_code const &ec, asio::ip::tcp::socket client) {
			if (ec)
			{
				return;
			}
			asio::error_code ignored;
			asio::write(client, asio::buffer(std::string{"HTTP/1.1 400 Bad Request\r\nContent-Length: 0\r\n\r\n"}), ignored);
			accept();
		});
	}

	asio::io_context context;
	asio::executor_work_guard<asio::io_context::executor_type> work{context.get_executor()};
	asio::ip::tcp::acceptor acceptor{context, {asio::ip::address_v4::loopback(), 0}};
	std::jthread thread{[this]() { context.run(); }};
};

} // namespace

TEST_CASE("mp_websocket: wss:// to a server without TLS is refused" * doctest::skip(!network::WebSocket::TlsSupported()))
{
	PlainServer server;
	network::WebSocket socket;
	socket.Connect("127.0.0.1", server.port(), true);
	auto const received{receive(socket, 1)};
	CHECK(received.messages == 0);
	CHECK(received.closeCode == 1006);
	CHECK_FALSE(socket.IsConnected());
}

#if defined(EU07_WITH_CURL)

namespace
{

// sends back what comes, over TLS with the certificate from the folder; writes its port there, ends with its input
constexpr std::string_view echoServer{R"python(
import base64, hashlib, os, socket, ssl, sys, threading

folder = sys.argv[1]
context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
context.load_cert_chain(os.path.join(folder, 'certificate.pem'), os.path.join(folder, 'key.pem'))

def serve(connection):
    with context.wrap_socket(connection, server_side=True) as tls, tls.makefile('rb') as stream:
        key = b''
        while line := stream.readline().strip():
            if line.lower().startswith(b'sec-websocket-key:'):
                key = line.split(b':', 1)[1].strip()
        accept = base64.b64encode(hashlib.sha1(key + b'258EAFA5-E914-47DA-95CA-C5AB0DC85B11').digest())
        tls.sendall(b'HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: ' + accept + b'\r\n\r\n')
        while len(head := stream.read(2)) == 2:
            length = head[1] & 127
            extended = stream.read({126: 2, 127: 8}.get(length, 0))
            length = int.from_bytes(extended, 'big') if extended else length
            mask = stream.read(4)
            data = bytes(byte ^ mask[i & 3] for i, byte in enumerate(stream.read(length)))
            tls.sendall(bytes([head[0], head[1] & 127]) + extended + data)

def quietly(connection):
    try:
        serve(connection)
    except OSError:
        pass

def accept(listener):
    while True:
        threading.Thread(target=quietly, args=(listener.accept()[0],), daemon=True).start()

listener = socket.create_server(('127.0.0.1', 0))
threading.Thread(target=accept, args=(listener,), daemon=True).start()
with open(os.path.join(folder, 'port.new'), 'w') as file:
    file.write(str(listener.getsockname()[1]))
os.rename(os.path.join(folder, 'port.new'), os.path.join(folder, 'port'))
sys.stdin.read()
os._exit(0)
)python"};

// that server with a certificate of its own for "localhost", made with the tools of the system
class TlsEchoServer
{
public:
	TlsEchoServer()
	{
		std::filesystem::create_directories(folder);
		std::ofstream{folder / "server.py"} << echoServer;
		auto const makeCertificate{std::format(
		    "openssl req -x509 -newkey rsa:2048 -nodes -days 2 -subj /CN=localhost -addext subjectAltName=DNS:localhost "
		    "-keyout {0}/key.pem -out {0}/certificate.pem 2> {0}/openssl.txt",
		    folder.generic_string())};
		if (std::system(makeCertificate.c_str()) != 0) // NOSONAR: a fixed command of the test
		{
			return;
		}
		process = ::popen(std::format("python3 {0}/server.py {0} 2> {0}/python.txt", folder.generic_string()).c_str(), "w"); // NOSONAR: as above
		waitUntil([this]() { return std::filesystem::exists(folder / "port"); });
		std::ifstream{folder / "port"} >> port;
	}
	~TlsEchoServer()
	{
		if (process != nullptr)
		{
			::pclose(process);
		}
		std::error_code error;
		std::filesystem::remove_all(folder, error);
	}
	TlsEchoServer(TlsEchoServer const &) = delete;
	TlsEchoServer &operator=(TlsEchoServer const &) = delete;

	std::uint16_t Port() const { return port; } // 0 when it couldn't be started
	std::string Certificate() const { return (folder / "certificate.pem").string(); }

private:
	std::filesystem::path folder{std::filesystem::temp_directory_path() / std::format("eu07_mp_tls_{}", std::chrono::system_clock::now().time_since_epoch().count())};
	std::FILE *process{nullptr};
	std::uint16_t port{0};
};

// the certificates trusted, for the length of a test
class TrustedCertificates
{
public:
	explicit TrustedCertificates(std::string const &file)
	{
		if (char const *const value{std::getenv(name)}; value != nullptr)
		{
			before = value;
		}
		::setenv(name, file.c_str(), 1);
	}
	~TrustedCertificates()
	{
		if (before.empty())
		{
			::unsetenv(name);
		}
		else
		{
			::setenv(name, before.c_str(), 1);
		}
	}
	TrustedCertificates(TrustedCertificates const &) = delete;
	TrustedCertificates &operator=(TrustedCertificates const &) = delete;

private:
	static constexpr char const *name{"SSL_CERT_FILE"};
	std::string before;
};

int refusal(std::string const &host, std::uint16_t const port)
{
	network::WebSocket socket;
	socket.Connect(host, port, true);
	auto const received{receive(socket, 1)};
	CHECK_FALSE(socket.IsConnected());
	return received.closeCode;
}

std::size_t openFiles()
{
	std::error_code error;
	std::filesystem::directory_iterator const files{"/proc/self/fd", error}; // Linux only, elsewhere none
	return static_cast<std::size_t>(std::distance(begin(files), end(files)));
}

} // namespace

TEST_CASE("mp_websocket: wss:// over the system's libcurl" * doctest::skip(!network::WebSocket::TlsSupported()))
{
	TlsEchoServer const server;
	if (server.Port() == 0)
	{
		// the machines of the CI have both, so there it would hide that wss:// isn't tested
		CHECK_MESSAGE(std::getenv("CI") == nullptr, "no TLS server: it needs openssl and python3");
		return;
	}
	// a certificate nobody trusts, then one which is trusted but of another name
	CHECK(refusal("localhost", server.Port()) == 1006);
	TrustedCertificates const trusted{server.Certificate()};
	CHECK(refusal("127.0.0.1", server.Port()) == 1006);

	network::WebSocket socket;
	auto const echoed = [&socket, &server](std::string const &text) {
		socket.Connect("localhost", server.Port(), true);
		waitUntil([&socket]() { return socket.IsConnected(); });
		socket.SendText("first");
		socket.SendText(text);
		auto const received{receive(socket, 2)};
		return received.messages == 2 && received.last == text;
	};
	CHECK(echoed("second"));
	CHECK(echoed(std::string(1024 * 1024, 'x')));
	auto const before{openFiles()};
	int working{0};
	for (int i = 0; i < 20; ++i)
	{
		working += echoed("again") ? 1 : 0;
	}
	CHECK(working == 20);
	CHECK(openFiles() == before);

	auto const start{std::chrono::steady_clock::now()};
	socket.Disconnect();
	CHECK(std::chrono::steady_clock::now() - start < std::chrono::seconds(2));
}

#endif
