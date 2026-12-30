/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/phoneserver.h"

#include "application/lanaddresses.h"
#include "application/phonecrypto.h"

#include <asio.hpp>
#include <nlohmann/json.hpp>

#ifndef _WIN32
#include <netinet/tcp.h>
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <chrono>
#include <deque>
#include <exception>
#include <format>
#include <map>
#include <mutex>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <utility>

namespace
{

// the name a page gives itself is no longer than this
std::size_t constexpr longestName{32};
// a request with longer headers is dropped
std::size_t constexpr longestRequest{8 * 1024};
// connections held at once; more are refused
int constexpr mostConnections{64};
// streams stay open: the rest of the connections is left for the pages and the images
int constexpr mostStreams{48};
// a device needs one for its stream and a few for what it fetches
int constexpr mostPerDevice{12};
// messages waiting for a device which doesn't take them, before it is dropped
std::size_t constexpr longestQueue{32};
// sounds of the radio kept, so that a slow device still gets one which has just ended
std::size_t constexpr mostSounds{8};
auto constexpr replyTime{std::chrono::seconds(10)};
auto constexpr pingTime{std::chrono::seconds(10)};

class Session;

// as utf-8: on Windows the system gives it in the code page of its language
std::string messageOf(asio::error_code const &error)
{
	auto const text{error.message()};
#ifdef _WIN32
	std::wstring wide(text.size(), L'\0');
	wide.resize(static_cast<std::size_t>(MultiByteToWideChar(CP_ACP, 0, text.data(), static_cast<int>(text.size()), wide.data(), static_cast<int>(wide.size()))));
	std::string converted(wide.size() * 3, '\0');
	converted.resize(static_cast<std::size_t>(
	    WideCharToMultiByte(CP_UTF8, 0, wide.data(), static_cast<int>(wide.size()), converted.data(), static_cast<int>(converted.size()), nullptr, nullptr)));
	return converted;
#else
	return text;
#endif
}

// the connection breaks when what was sent isn't confirmed for that long. the systems wait up to a quarter of an hour by
// themselves, and keepalive looks only at a connection with nothing on its way, which a stream hardly ever is
void limitUnconfirmed(asio::ip::tcp::socket &socket, std::chrono::seconds const time)
{
#ifdef _WIN32
	asio::detail::socket_option::integer<IPPROTO_TCP, TCP_MAXRT> const option{static_cast<int>(time.count())};
#elif defined(__APPLE__)
	asio::detail::socket_option::integer<IPPROTO_TCP, TCP_RXT_CONNDROPTIME> const option{static_cast<int>(time.count())};
#else
	asio::detail::socket_option::integer<IPPROTO_TCP, TCP_USER_TIMEOUT> const option{static_cast<int>(std::chrono::milliseconds{time}.count())};
#endif
	// a system without it only frees the place later
	asio::error_code ignored;
	socket.set_option(option, ignored);
}

// what the sessions share. the thread of the server alone touches it, but for the atomics and what handover guards
struct Hub
{
	// what every device is told alike
	struct Texts
	{
		std::string page;
		std::string timetable{"{}"};
		std::string state{"{}"};
		std::string screens{"[]"};
		std::string fullNote{R"("full")"};
	};
	Texts texts;
	// the last image of a screen as a jpeg, and its number among all of them
	struct Frame
	{
		std::string jpeg;
		std::uint64_t serial{0};
	};
	std::array<Frame, PhoneServer::mostScreens> frames;
	std::uint64_t serial{0};
	std::atomic<std::uint64_t> watched{0};
	// the sounds of the radio as wav files, by their numbers, and what of them plays since when
	struct Radio
	{
		std::string playing{"{}"};
		std::chrono::steady_clock::time_point since{};
		std::map<int, std::string> sounds;
	};
	Radio radio;
	std::atomic<std::size_t> listening{0};
	// a bit for each screen whose image waits to be made
	std::atomic<std::uint64_t> waiting{0};
	std::vector<std::weak_ptr<Session>> streams;
	std::atomic<std::size_t> devices{0};
	int connections{0};
	// of this run; without a token every request is answered, without a key nothing is sealed
	PhoneSecrets secrets;
	PhoneTimes times;
	// the number of the next thing sealed
	std::uint64_t sealed{0};
	std::map<std::uint32_t, int> perDevice;

	// as it goes out: sealed when there is a key, then as text for the lines of the stream
	std::string Binary(std::string_view const plain) { return secrets.key.empty() ? std::string{plain} : phone_crypto::Seal(plain, secrets.key, ++sealed); }
	std::string Text(std::string_view const plain) { return secrets.key.empty() ? std::string{plain} : phone_crypto::Base64(Binary(plain)); }
	std::string Event(std::string_view name, std::string_view plain);
	// what the radio plays, with the time since it was told of it, in ms
	std::string RadioEvent();
	void KeepSounds(std::map<int, PhoneServer::Sound> const &wanted);
	void Count();
	void Broadcast(std::string const &message) const;
	// false for a touch which isn't from a device watching the screen, or was taken before
	bool Touch(std::string_view message);
	void Failed(std::string reason);

	// between the thread of the server and the game
	std::mutex handover;
	std::vector<PhoneTouch> touches;
	// when the game last took them
	std::chrono::steady_clock::time_point taken{std::chrono::steady_clock::now()};
	// calls of DropFrames() whose images aren't gone yet: a touch now would be of a screen of the cab before
	int dropping{0};
	std::vector<std::string> failures;
	std::string lastFailure;
};

// clears the bit of the screen when the work on its image ends, by a throw too
class Waiting
{
  public:
	Waiting(std::atomic<std::uint64_t> &bits, std::uint64_t const mask) : all{bits}, bit{mask} {}
	~Waiting() { all &= ~bit; }
	Waiting(Waiting const &) = delete;
	Waiting &operator=(Waiting const &) = delete;

  private:
	std::atomic<std::uint64_t> &all;
	std::uint64_t bit;
};

// the number under the key, -1 when there is none
double numberOf(nlohmann::json const &message, char const *const key)
{
	auto const found{message.find(key)};
	return found != message.end() && found->is_number() ? found->get<double>() : -1.0;
}

std::string eventOf(std::string_view const name, std::string_view const data)
{
	return std::format("event: {}\ndata: {}\n\n", name, data);
}

std::string frameNote(int const screen, std::uint64_t const serial)
{
	return std::format(R"({{"id":{},"v":{}}})", screen, serial);
}

// a number written in digits alone, -1 for anything else
int numberIn(std::string_view const text, std::size_t const longest)
{
	int number{-1};
	if (text.empty() || text.size() > longest || false == std::ranges::all_of(text, [](char const c) { return c >= '0' && c <= '9'; }))
		return -1;
	std::from_chars(text.data(), text.data() + text.size(), number);
	return number;
}

// the number of a screen, -1 for anything else
int screenNumber(std::string_view const text)
{
	auto const number{numberIn(text, 2)};
	return number < PhoneServer::mostScreens ? number : -1;
}

// the value of a key of the query, empty when it isn't there
std::string_view valueOf(std::string_view query, std::string_view const key)
{
	while (false == query.empty())
	{
		auto const end{query.find('&')};
		auto const pair{query.substr(0, end)};
		query = end == std::string_view::npos ? std::string_view{} : query.substr(end + 1);
		if (pair.size() > key.size() && pair.starts_with(key) && pair[key.size()] == '=')
			return pair.substr(key.size() + 1);
	}
	return {};
}

std::string responseOf(std::string_view const status, std::string_view const type, std::string_view const body)
{
	return std::format("HTTP/1.1 {}\r\nContent-Type: {}\r\nContent-Length: {}\r\nCache-Control: no-store\r\n"
	                   "X-Content-Type-Options: nosniff\r\nConnection: close\r\n\r\n{}",
	                   status, type, body.size(), body);
}

class Session : public std::enable_shared_from_this<Session>
{
  public:
	Session(asio::ip::tcp::socket accepted, Hub &shared, asio::ip::address_v4 peer) : socket{std::move(accepted)}, deadline{socket.get_executor()}, hub{shared}, address{peer}
	{
		++hub.connections;
		++hub.perDevice[address.to_uint()];
	}
	~Session()
	{
		--hub.connections;
		if (--hub.perDevice[address.to_uint()] == 0)
			hub.perDevice.erase(address.to_uint());
	}
	Session(Session const &) = delete;
	Session &operator=(Session const &) = delete;

	void Start()
	{
		limit(hub.times.request);
		asio::async_read_until(socket, incoming, "\r\n\r\n", [self = shared_from_this()](asio::error_code const &error, std::size_t const length) { self->received(error, length); });
	}

	void Send(std::string message)
	{
		if (closed)
			return;
		if (outgoing.size() >= longestQueue)
		{
			Close();
			return;
		}
		outgoing.push_back(std::move(message));
		if (outgoing.size() == 1)
			write();
	}

	void Close()
	{
		if (std::exchange(closed, true))
			return;
		asio::error_code ignored;
		socket.shutdown(asio::ip::tcp::socket::shutdown_both, ignored);
		socket.close(ignored);
		deadline.cancel();
		if (streaming)
			hub.Count();
	}

	bool Watching() const { return streaming && false == closed; }
	asio::ip::address_v4 Peer() const { return address; }
	// the screen the device shows, -1 for none
	int Screen() const { return screen; }
	// the device plays the radio of the cab
	bool Listening() const { return listening; }
	// what the page calls itself, to be known when it comes back
	std::string const &Name() const { return name; }
	// the secret of this stream, which its touches carry
	std::string const &Seat() const { return seat; }
	// false for a number not above the one before: a touch heard on the network and sent again
	bool Advance(double const number)
	{
		if (number <= touched)
			return false;
		touched = number;
		return true;
	}

  private:
	void limit(std::chrono::milliseconds const time)
	{
		deadline.expires_after(time);
		deadline.async_wait([self = shared_from_this()](asio::error_code const &error) {
			if (false == static_cast<bool>(error) && false == self->streaming)
				self->Close();
		});
	}

	void received(asio::error_code const &error, std::size_t const length)
	{
		if (error)
		{
			Close();
			return;
		}
		limit(replyTime);
		auto const begin{asio::buffers_begin(incoming.data())};
		std::string const request(begin, begin + static_cast<std::ptrdiff_t>(length));
		auto const line{std::string_view{request}.substr(0, request.find("\r\n"))};
		auto const methodEnd{line.find(' ')};
		auto const targetEnd{line.rfind(' ')};
		if (methodEnd == std::string_view::npos || targetEnd <= methodEnd || false == line.substr(targetEnd + 1).starts_with("HTTP/1."))
		{
			Send(responseOf("400 Bad Request", "text/plain", "bad request"));
			return;
		}
		auto const target{line.substr(methodEnd + 1, targetEnd - methodEnd - 1)};
		auto const question{target.find('?')};
		auto const path{target.substr(0, question)};
		auto const query{question == std::string_view::npos ? std::string_view{} : target.substr(question + 1)};
		// a touch is the one thing sent to the game
		if (line.substr(0, methodEnd) != (path == "/touch" ? "POST" : "GET"))
			Send(responseOf("405 Method Not Allowed", "text/plain", "wrong method"));
		else
			route(path, query);
	}

	void route(std::string_view const path, std::string_view const query)
	{
		if (false == hub.secrets.token.empty() && valueOf(query, "t") != hub.secrets.token)
			Send(responseOf("403 Forbidden", "text/plain; charset=utf-8", "scan the QR code shown by the simulator"));
		else if (path == "/" || path == "/rozklad" || path == "/ekran")
			Send(responseOf("200 OK", "text/html; charset=utf-8", hub.texts.page));
		else if (path == "/api/timetable.json")
			Send(responseOf("200 OK", hub.secrets.key.empty() ? "application/json; charset=utf-8" : "text/plain", hub.Text(std::format(R"({{"timetable":{},"state":{}}})", hub.texts.timetable, hub.texts.state))));
		else if (path == "/events")
			stream(screenNumber(valueOf(query, "screen")), valueOf(query, "me").substr(0, longestName), valueOf(query, "radio") == "1");
		else if (path == "/touch")
			touch(valueOf(query, "m"));
		else if (path.starts_with("/screen/") && path.ends_with(".jpg"))
			image(screenNumber(path.substr(8, path.size() - 12)));
		else if (path.starts_with("/sound/") && path.ends_with(".wav"))
			sound(numberIn(path.substr(7, path.size() - 11), 9));
		else
			Send(responseOf("404 Not Found", "text/plain", "not found"));
	}

	void touch(std::string_view const message)
	{
		auto const taken{hub.Touch(message)};
		Send(responseOf(taken ? "200 OK" : "403 Forbidden", "text/plain", taken ? "ok" : "refused"));
	}

	void image(int const number)
	{
		if (number < 0 || hub.frames[number].jpeg.empty())
			Send(responseOf("404 Not Found", "text/plain", "not found"));
		else
			Send(responseOf("200 OK", hub.secrets.key.empty() ? "image/jpeg" : "application/octet-stream", hub.frames[number].jpeg));
	}

	void sound(int const number)
	{
		if (auto const found{hub.radio.sounds.find(number)}; found == hub.radio.sounds.end())
			Send(responseOf("404 Not Found", "text/plain", "not found"));
		else
			Send(responseOf("200 OK", hub.secrets.key.empty() ? "audio/wav" : "application/octet-stream", found->second));
	}

	// false when the screen, or the timetable (-1), has as many watching as it takes
	bool roomFor(int const watchedScreen) const
	{
		auto streams{0};
		auto same{0};
		for (auto const &stream : hub.streams)
			if (auto const session{stream.lock()}; session != nullptr && session->Watching())
			{
				++streams;
				same += session->Screen() == watchedScreen ? 1 : 0;
			}
		return same < PhoneServer::mostPerScreen && streams < mostStreams;
	}

	// a page which comes back, after a sleep of the phone say, takes over from the stream it left, which may not know yet that
	// nobody listens
	void replace(std::string_view const pageName) const
	{
		if (pageName.empty())
			return;
		auto const watching{hub.streams};
		for (auto const &stream : watching)
			if (auto const session{stream.lock()}; session != nullptr && session->Name() == pageName)
				session->Close();
	}

	void stream(int const watchedScreen, std::string_view const pageName, bool const playsRadio)
	{
		replace(pageName);
		if (false == roomFor(watchedScreen))
		{
			// the page is told, with the texts of its buttons and the screens to pick from, then the connection closes; it asks again
			// after a while
			Send("HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nCache-Control: no-cache\r\nConnection: close\r\n\r\nretry: 5000\n\n" +
			     hub.Event("timetable", hub.texts.timetable) + hub.Event("screens", hub.texts.screens) + hub.Event("full", hub.texts.fullNote));
			return;
		}
		screen = watchedScreen;
		listening = playsRadio;
		name = pageName;
		seat = phone_crypto::Hex(phone_crypto::Random(8));
		streaming = true;
		deadline.cancel();
		limitUnconfirmed(socket, hub.times.lost);
		hub.streams.push_back(weak_from_this());
		hub.Count();
		Send("HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nCache-Control: no-cache\r\nX-Accel-Buffering: no\r\n"
		     "X-Content-Type-Options: nosniff\r\nConnection: keep-alive\r\n\r\nretry: 2000\n\n");
		Send(hub.Event("seat", std::format(R"("{}")", seat)));
		Send(hub.Event("timetable", hub.texts.timetable));
		Send(hub.Event("state", hub.texts.state));
		Send(hub.Event("screens", hub.texts.screens));
		Send(hub.RadioEvent());
		if (screen >= 0 && false == hub.frames[screen].jpeg.empty())
			Send(hub.Event("frame", frameNote(screen, hub.frames[screen].serial)));
		watchForClose();
	}

	// a device watching sends nothing more; the read ends when it goes away
	void watchForClose()
	{
		socket.async_read_some(asio::buffer(ignoredInput), [self = shared_from_this()](asio::error_code const &error, std::size_t) {
			if (error)
				self->Close();
			else
				self->watchForClose();
		});
	}

	void write()
	{
		asio::async_write(socket, asio::buffer(outgoing.front()), [self = shared_from_this()](asio::error_code const &error, std::size_t) {
			if (error || self->closed)
			{
				self->Close();
				return;
			}
			self->outgoing.pop_front();
			if (false == self->outgoing.empty())
				self->write();
			else if (false == self->streaming)
				self->Close();
		});
	}

	asio::ip::tcp::socket socket;
	asio::steady_timer deadline;
	asio::streambuf incoming{longestRequest};
	std::array<char, 128> ignoredInput{};
	std::deque<std::string> outgoing;
	Hub &hub;
	asio::ip::address_v4 address;
	bool streaming{false};
	bool closed{false};
	int screen{-1};
	bool listening{false};
	std::string name;
	std::string seat;
	double touched{0.0};
};

bool Hub::Touch(std::string_view const message)
{
	auto const opened{phone_crypto::Open(phone_crypto::FromHex(message), secrets.key)};
	if (false == opened.has_value())
		return false;
	// = and not braces: a json in braces is an array holding it on GCC (the initializer list constructor), not a copy
	auto const json = nlohmann::json::parse(*opened, nullptr, false);
	if (false == json.is_object() || false == json.contains("seat") || false == json["seat"].is_string())
		return false;
	auto const x{numberOf(json, "x")};
	auto const y{numberOf(json, "y")};
	if (x < 0.0 || x > 1.0 || y < 0.0 || y > 1.0)
		return false;
	auto const seat{json["seat"].get<std::string>()};
	auto const sender{std::ranges::find_if(streams, [&seat](std::weak_ptr<Session> const &stream) {
		auto const session{stream.lock()};
		return session != nullptr && session->Watching() && session->Seat() == seat;
	})};
	auto const session{sender != streams.end() ? sender->lock() : nullptr};
	// without an image of it there is nothing the finger could have aimed at
	if (session == nullptr || session->Screen() < 0 || numberOf(json, "screen") != session->Screen() || frames[session->Screen()].jpeg.empty() || false == session->Advance(numberOf(json, "n")))
		return false;
	std::scoped_lock lock{handover};
	if (dropping > 0 || touches.size() >= PhoneServer::mostTouches || std::chrono::steady_clock::now() - taken > times.touch)
		return false;
	touches.emplace_back(session->Screen(), static_cast<float>(x), static_cast<float>(y));
	return true;
}

void Hub::Failed(std::string reason)
{
	std::scoped_lock lock{handover};
	if (reason == lastFailure || failures.size() >= longestQueue)
		return;
	lastFailure = reason;
	failures.push_back(std::move(reason));
}

std::string Hub::Event(std::string_view const name, std::string_view const plain)
{
	return eventOf(name, Text(plain));
}

std::string Hub::RadioEvent()
{
	auto const age{std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - radio.since)};
	return Event("radio", std::format(R"({{"age":{},"radio":{}}})", age.count(), radio.playing));
}

void Hub::KeepSounds(std::map<int, PhoneServer::Sound> const &wanted)
{
	if (radio.sounds.size() + wanted.size() > mostSounds)
		std::erase_if(radio.sounds, [&wanted](auto const &sound) { return false == wanted.contains(sound.first); });
	for (auto const &[number, make] : wanted)
	{
		if (radio.sounds.contains(number))
			continue;
		try
		{
			radio.sounds.try_emplace(number, Binary(make()));
		}
		catch (std::exception const &error)
		{
			// the device which doesn't get it leaves the radio to the simulator
			Failed(error.what());
		}
	}
}

void Hub::Count()
{
	std::vector<asio::ip::address_v4> machines;
	std::uint64_t screensWatched{0};
	std::size_t radios{0};
	std::erase_if(streams, [&machines, &screensWatched, &radios](std::weak_ptr<Session> const &stream) {
		auto const session{stream.lock()};
		if (session == nullptr || false == session->Watching())
			return true;
		if (std::ranges::find(machines, session->Peer()) == machines.end())
			machines.push_back(session->Peer());
		radios += session->Listening() ? 1 : 0;
		if (session->Screen() >= 0)
			screensWatched |= std::uint64_t{1} << session->Screen();
		return false;
	});
	devices = machines.size();
	watched = screensWatched;
	listening = radios;
}

void Hub::Broadcast(std::string const &message) const
{
	// a copy: a session dropped for not keeping up leaves the list
	auto const watching{streams};
	for (auto const &stream : watching)
		if (auto const session{stream.lock()})
			session->Send(message);
}

// opens the acceptor on the port. returns why it couldn't, empty when it listens
std::string listenOn(asio::ip::tcp::acceptor &acceptor, asio::ip::address_v4 const &address, std::uint16_t const port)
{
	asio::ip::tcp::endpoint const endpoint{address, port};
	asio::error_code error;
	acceptor.open(endpoint.protocol(), error);
#ifdef _WIN32
	// without it another program could bind the same port and take the connections
	if (false == static_cast<bool>(error))
	{
		BOOL const exclusive{TRUE};
		if (setsockopt(acceptor.native_handle(), SOL_SOCKET, SO_EXCLUSIVEADDRUSE, reinterpret_cast<char const *>(&exclusive), sizeof(exclusive)) != 0)
			error.assign(WSAGetLastError(), asio::error::get_system_category());
	}
#else
	// a restarted simulator gets its port back at once
	if (false == static_cast<bool>(error))
		acceptor.set_option(asio::ip::tcp::acceptor::reuse_address(true), error);
#endif
	if (false == static_cast<bool>(error))
		acceptor.bind(endpoint, error);
	if (false == static_cast<bool>(error))
		acceptor.listen(asio::socket_base::max_listen_connections, error);
	if (false == static_cast<bool>(error))
		return {};
	asio::error_code ignored;
	acceptor.close(ignored);
	return std::format("port {}: {}", port, messageOf(error));
}

} // namespace

struct PhoneServer::State
{
	// first, so that it outlives the sessions, which go with the context
	Hub hub;
	asio::io_context context;
	asio::ip::tcp::acceptor acceptor{context};
	asio::steady_timer retry{context};
	asio::steady_timer ping{context};
	std::uint16_t port{0};
	std::vector<std::string> rejected;
	// last, so that it's joined before the rest goes
	std::jthread thread;

	void Accept()
	{
		acceptor.async_accept([this](asio::error_code const &error, asio::ip::tcp::socket accepted) {
			if (error == asio::error::operation_aborted)
				return;
			if (static_cast<bool>(error))
			{
				// a failed accept doesn't end the listening: it's tried again a moment later, not at once
				retry.expires_after(std::chrono::milliseconds(100));
				retry.async_wait([this](asio::error_code const &waited) {
					if (false == static_cast<bool>(waited))
						Accept();
				});
				return;
			}
			// first: whatever comes of this connection, the next one is waited for
			Accept();
			admit(std::move(accepted));
		});
	}

	void admit(asio::ip::tcp::socket accepted)
	{
		asio::error_code error;
		auto const peer{accepted.remote_endpoint(error)};
		if (error || false == peer.address().is_v4() || false == lan::IsLocalPeer(peer.address().to_v4().to_uint()) || hub.connections >= mostConnections)
			return; // the socket closes as it goes
		if (auto const held{hub.perDevice.find(peer.address().to_v4().to_uint())}; held != hub.perDevice.end() && held->second >= mostPerDevice)
			return;
		std::make_shared<Session>(std::move(accepted), hub, peer.address().to_v4())->Start();
	}

	// keeps the streams open through quiet times and finds the devices which went without a word
	void Ping()
	{
		ping.expires_after(pingTime);
		ping.async_wait([this](asio::error_code const &error) {
			if (error)
				return;
			Ping();
			hub.Broadcast(": ping\n\n");
		});
	}
};

PhoneServer::PhoneServer(std::uint16_t const port, int const attempts, std::string page, bool const localOnly, PhoneSecrets secrets, PhoneTimes const times) : impl{std::make_unique<State>()}
{
	impl->hub.secrets = std::move(secrets);
	impl->hub.times = times;
	auto const address{localOnly ? asio::ip::address_v4::loopback() : asio::ip::address_v4::any()};
	impl->hub.texts.page = std::move(page);
	auto listening{false};
	auto attempt{0};
	while (attempt < attempts && false == listening && port + attempt <= 0xFFFF)
	{
		auto reason{listenOn(impl->acceptor, address, static_cast<std::uint16_t>(port + attempt))};
		listening = reason.empty();
		if (false == listening)
			impl->rejected.push_back(std::move(reason));
		++attempt;
	}
	if (false == listening)
	{
		std::string reasons;
		for (auto const &reason : impl->rejected)
			reasons += (reasons.empty() ? "" : "; ") + reason;
		throw NoFreePort{reasons};
	}
	impl->port = impl->acceptor.local_endpoint().port();
	impl->Accept();
	impl->Ping();
	impl->thread = std::jthread{[state = impl.get()]() {
		// a failure in one connection doesn't take the server, or the game, down
		while (false == state->context.stopped())
		{
			try
			{
				state->context.run();
			}
			catch (std::exception const &error)
			{
				// the handler which threw is gone; the rest goes on
				state->hub.Failed(error.what());
			}
		}
	}};
}

PhoneServer::~PhoneServer()
{
	impl->context.stop();
}

std::uint16_t PhoneServer::PortOf(int const asked)
{
	return asked >= 1 && asked <= 0xFFFF ? static_cast<std::uint16_t>(asked) : defaultPort;
}

std::uint16_t PhoneServer::Port() const
{
	return impl->port;
}

std::vector<std::string> const &PhoneServer::Rejected() const
{
	return impl->rejected;
}

void PhoneServer::PublishTimetable(std::string json)
{
	asio::post(impl->context, [state = impl.get(), text = std::move(json)]() mutable {
		if (text == state->hub.texts.timetable)
			return;
		state->hub.texts.timetable = std::move(text);
		state->hub.Broadcast(state->hub.Event("timetable", state->hub.texts.timetable));
	});
}

void PhoneServer::PublishState(std::string json)
{
	asio::post(impl->context, [state = impl.get(), text = std::move(json)]() mutable {
		if (text == state->hub.texts.state)
			return;
		state->hub.texts.state = std::move(text);
		state->hub.Broadcast(state->hub.Event("state", state->hub.texts.state));
	});
}

void PhoneServer::PublishFullNote(std::string json)
{
	asio::post(impl->context, [state = impl.get(), text = std::move(json)]() mutable { state->hub.texts.fullNote = std::move(text); });
}

void PhoneServer::PublishScreens(std::vector<std::string> const &names)
{
	auto list{nlohmann::json(names).dump(-1, ' ', false, nlohmann::json::error_handler_t::replace)};
	asio::post(impl->context, [state = impl.get(), text = std::move(list)]() mutable {
		if (text == state->hub.texts.screens)
			return;
		state->hub.texts.screens = std::move(text);
		state->hub.Broadcast(state->hub.Event("screens", state->hub.texts.screens));
	});
}

void PhoneServer::DropFrames()
{
	{
		std::scoped_lock lock{impl->hub.handover};
		impl->hub.touches.clear();
		++impl->hub.dropping;
	}
	asio::post(impl->context, [state = impl.get()] {
		state->hub.frames = {};
		std::scoped_lock lock{state->hub.handover};
		--state->hub.dropping;
	});
}

void PhoneServer::PublishFrame(int const screen, Picture picture)
{
	if (screen < 0 || screen >= mostScreens || false == static_cast<bool>(picture))
		return;
	auto const bit{std::uint64_t{1} << screen};
	impl->hub.waiting |= bit;
	asio::post(impl->context, [state = impl.get(), screen, bit, make = std::move(picture)]() {
		auto &hub{state->hub};
		Waiting const waiting{hub.waiting, bit};
		hub.frames[screen] = {hub.Binary(make()), ++hub.serial};
		auto const message{hub.Event("frame", frameNote(screen, hub.serial))};
		auto const watching{hub.streams};
		for (auto const &stream : watching)
			if (auto const session{stream.lock()}; session != nullptr && session->Screen() == screen)
				session->Send(message);
	});
}

void PhoneServer::PublishRadio(std::string json, std::map<int, Sound> sounds)
{
	asio::post(impl->context, [state = impl.get(), text = std::move(json), wanted = std::move(sounds), now = std::chrono::steady_clock::now()]() mutable {
		auto &hub{state->hub};
		hub.radio.playing = std::move(text);
		hub.radio.since = now;
		hub.KeepSounds(wanted);
		hub.Broadcast(hub.RadioEvent());
	});
}

bool PhoneServer::Ready(int const screen) const
{
	return screen >= 0 && screen < mostScreens && (impl->hub.waiting & (std::uint64_t{1} << screen)) == 0;
}

std::uint64_t PhoneServer::Watched() const
{
	return impl->hub.watched;
}

std::size_t PhoneServer::Devices() const
{
	return impl->hub.devices;
}

std::size_t PhoneServer::Listening() const
{
	return impl->hub.listening;
}

std::vector<PhoneTouch> PhoneServer::TakeTouches()
{
	auto const now{std::chrono::steady_clock::now()};
	std::scoped_lock lock{impl->hub.handover};
	auto touches{std::exchange(impl->hub.touches, {})};
	if (now - std::exchange(impl->hub.taken, now) > impl->hub.times.touch)
		touches.clear();
	return touches;
}

std::vector<std::string> PhoneServer::TakeFailures()
{
	std::scoped_lock lock{impl->hub.handover};
	return std::exchange(impl->hub.failures, {});
}
