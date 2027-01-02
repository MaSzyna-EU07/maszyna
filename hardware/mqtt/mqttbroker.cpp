/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "hardware/mqtt/mqttbroker.h"

#include <asio.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <deque>
#include <format>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <thread>
#include <utility>

namespace hardware
{

namespace
{

using namespace std::chrono_literals;

// a client gone wrong can't fill the memory: what goes over these ends its connection
constexpr std::size_t longestPacket{16 * 1024};
constexpr std::size_t mostClients{16};
constexpr std::size_t mostSubscriptions{256};
constexpr std::size_t mostWaiting{256 * 1024}; // of the messages of a client the simulator hasn't taken yet
constexpr std::size_t mostWaitingOfAll{1024 * 1024}; // over it no new connection is taken: those of a client connecting anew add up
constexpr std::size_t mostUnsent{1024 * 1024};
constexpr std::size_t mostUnreleased{1024};
// the time a new connection has to introduce itself
constexpr auto greetingTime{5s};

enum class Packet : std::uint8_t
{
	connect = 1,
	connack = 2,
	publish = 3,
	puback = 4,
	pubrec = 5,
	pubrel = 6,
	pubcomp = 7,
	subscribe = 8,
	suback = 9,
	unsubscribe = 10,
	unsuback = 11,
	pingreq = 12,
	pingresp = 13,
	disconnect = 14
};

constexpr std::uint8_t level3{4}; // 3.1.1
constexpr std::uint8_t level5{5};
constexpr std::uint8_t refusedLevel{1};
constexpr std::uint8_t refusedIdentifier{2};
constexpr std::uint8_t refusedSubscription{0x80};
// the properties of the answer to a client of MQTT 5: the session ends with the connection, no shared subscriptions nor identifiers of
// them, the longest packet
constexpr std::string_view sessionEnds{"\x11\0\0\0\0", 5};
constexpr std::string_view noSharing{"\x2a\0", 2};
constexpr std::string_view noNumbering{"\x29\0", 2};
constexpr std::string_view packetLimit{"\x27\0\0\x40\0", 5};
constexpr char assignedIdentifier{0x12};
constexpr std::uint8_t noSubscription{0x11};

// reads the fields of a packet; past its end they are empty and good is false
class Fields
{
  public:
	explicit Fields(std::string_view const Data) : data{Data} {}

	std::uint8_t Byte()
	{
		auto const taken{Take(1)};
		return taken.empty() ? std::uint8_t{0} : static_cast<std::uint8_t>(taken.front());
	}
	std::uint16_t Number()
	{
		auto const high{Byte()};
		auto const low{Byte()};
		return static_cast<std::uint16_t>(high * 256 + low);
	}
	std::string_view Text() { return Take(Number()); }
	// the length of a field which can take up to four bytes
	std::size_t Length()
	{
		std::size_t length{0};
		std::size_t scale{1};
		for (auto i{0}; i < 4; ++i)
		{
			auto const byte{Byte()};
			length += byte % 128 * scale;
			scale *= 128;
			if (byte < 128)
			{
				return length;
			}
		}
		good = false;
		return 0;
	}
	// the properties a client of MQTT 5 puts in most packets: none of them matters here
	void Properties() { Take(Length()); }
	std::string_view Rest() { return Take(data.size()); }
	bool Empty() const { return data.empty(); }
	bool Good() const { return good; }

  private:
	std::string_view Take(std::size_t const Length)
	{
		if (Length > data.size())
		{
			good = false;
			data = {};
			return {};
		}
		auto const taken{data.substr(0, Length)};
		data.remove_prefix(Length);
		return taken;
	}

	std::string_view data;
	bool good{true};
};

std::string number(std::uint16_t const Value)
{
	return {static_cast<char>(Value / 256), static_cast<char>(Value % 256)};
}

std::string withLength(std::string_view const Body)
{
	std::string made;
	auto length{Body.size()};
	do
	{
		auto const more{length >= 128};
		made += static_cast<char>(length % 128 + (more ? 128 : 0));
		length /= 128;
	} while (length > 0);
	made += Body;
	return made;
}

std::string withNumber(std::string_view const Body)
{
	return number(static_cast<std::uint16_t>(Body.size())).append(Body);
}

std::string packet(Packet const Type, std::uint8_t const Flags, std::string_view const Body)
{
	return static_cast<char>(static_cast<std::uint8_t>(Type) * 16 + Flags) + withLength(Body);
}

std::string publication(MqttValue const &Value, std::uint8_t const Level, bool const Retained)
{
	auto body{withNumber(Value.topic)};
	body.append(Level == level5 ? 1 : 0, '\0'); // no properties
	body += Value.value;
	return packet(Packet::publish, Retained ? 1 : 0, body);
}

// where the first packet of the data ends
struct Frame
{
	bool whole{false};
	bool broken{false};
	std::size_t header{0};
	std::size_t length{0};
};

Frame frameOf(std::string_view const Data)
{
	Frame frame;
	std::size_t scale{1};
	for (std::size_t i{1}; i < Data.size() && i <= 4; ++i)
	{
		auto const byte{static_cast<std::uint8_t>(Data[i])};
		frame.length += byte % 128 * scale;
		scale *= 128;
		if (byte < 128)
		{
			frame.header = i + 1;
			frame.broken = frame.length > longestPacket;
			frame.whole = Data.size() >= frame.header + frame.length;
			return frame;
		}
	}
	// the length takes no more than four bytes
	frame.broken = Data.size() > 4;
	return frame;
}

// the part up to the next /, taken off the text; nothing once the text is over
std::optional<std::string_view> nextLevel(std::optional<std::string_view> &Text)
{
	if (false == Text.has_value())
	{
		return std::nullopt;
	}
	auto const end{Text->find('/')};
	auto const level{Text->substr(0, end)};
	Text = end == std::string_view::npos ? std::nullopt : std::optional{Text->substr(end + 1)};
	return level;
}

class Client;

// what the clients share, on the thread of the broker but for the events
struct Hub
{
	explicit Hub(asio::io_context &Context) : context{Context} {}

	asio::io_context &context;
	std::set<std::shared_ptr<Client>> clients;
	std::map<std::string, std::string, std::less<>> kept;
	std::uint64_t accepted{0};

	std::mutex mutex;
	std::vector<MqttEvent> events;
	std::map<std::uint64_t, std::size_t> waiting; // how much of each client is among the events
	std::size_t waitingOfAll{0};

	bool IsFull()
	{
		std::scoped_lock const lock{mutex};
		return waitingOfAll > mostWaitingOfAll;
	}

	// false when too much of the client waits already; what the others send doesn't count
	bool Tell(MqttEvent Event)
	{
		std::scoped_lock const lock{mutex};
		auto const size{sizeof(MqttEvent) + Event.topic.size() + Event.value.size()};
		auto &ofClient{waiting[Event.client]};
		if (false == Event.closed && ofClient + size > mostWaiting)
		{
			return false;
		}
		ofClient += size;
		waitingOfAll += size;
		events.push_back(std::move(Event));
		return true;
	}
};

class Client : public std::enable_shared_from_this<Client>
{
  public:
	Client(asio::ip::tcp::socket Accepted, Hub &Owner) : socket{std::move(Accepted)}, silence{Owner.context}, hub{Owner}, id{++Owner.accepted} {}

	void Start()
	{
		asio::error_code ignored;
		socket.set_option(asio::ip::tcp::no_delay(true), ignored);
		allowance = greetingTime;
		waitForMore();
		read();
	}

	void Close()
	{
		if (std::exchange(closed, true))
		{
			return;
		}
		asio::error_code ignored;
		socket.close(ignored);
		silence.cancel();
		// what it doesn't take any more, but for the one being written
		outgoing.resize(std::min<std::size_t>(outgoing.size(), 1));
		if (greeted)
		{
			hub.Tell({.client = id, .closed = true});
		}
		hub.clients.erase(shared_from_this());
	}

	bool Takes(std::string_view const Topic) const
	{
		return std::ranges::any_of(filters, [Topic](std::string const &Filter) { return MqttMatches(Filter, Topic); });
	}

	void Publish(MqttValue const &Value) { Send(publication(Value, level, false)); }

	std::string const &Name() const { return name; }
	std::uint64_t Id() const { return id; }

  private:
	void Send(std::string Data)
	{
		if (closed)
		{
			return;
		}
		unsent += Data.size();
		if (unsent > mostUnsent)
		{
			Close();
			return;
		}
		outgoing.push_back(std::move(Data));
		if (outgoing.size() == 1)
		{
			write();
		}
	}

	void read()
	{
		socket.async_read_some(asio::buffer(chunk), [self = shared_from_this()](asio::error_code const &Error, std::size_t const Length) {
			if (self->closed)
			{
				return;
			}
			self->incoming.append(self->chunk.data(), Length);
			if (Error || false == self->handleIncoming())
			{
				self->Close();
				return;
			}
			self->read();
		});
	}

	void write()
	{
		asio::async_write(socket, asio::buffer(outgoing.front()), [self = shared_from_this()](asio::error_code const &Error, std::size_t) {
			if (Error)
			{
				self->Close();
				return;
			}
			self->unsent -= self->outgoing.front().size();
			self->outgoing.pop_front();
			if (false == self->outgoing.empty() && false == self->closed)
			{
				self->write();
			}
		});
	}

	// ends the connection when nothing comes for the time it's allowed to be silent
	void waitForMore()
	{
		if (allowance == 0ms)
		{
			silence.cancel();
			return;
		}
		silence.expires_after(allowance);
		silence.async_wait([self = shared_from_this()](asio::error_code const &Error) {
			// one already on its way when the time was moved on doesn't count
			if (false == static_cast<bool>(Error) && self->silence.expiry() <= std::chrono::steady_clock::now())
			{
				self->Close();
			}
		});
	}

	// each of these is false when the connection has to end
	bool handleIncoming()
	{
		std::string_view data{incoming};
		auto good{true};
		auto frame{frameOf(data)};
		while (good && frame.whole && false == frame.broken)
		{
			auto const first{static_cast<std::uint8_t>(data.front())};
			good = handle(static_cast<Packet>(first / 16), first % 16, data.substr(frame.header, frame.length)) && false == closed;
			data.remove_prefix(frame.header + frame.length);
			frame = frameOf(data);
		}
		// a web page, which speaks first too, isn't kept waiting for the rest of what looks like a long packet
		if (false == good || frame.broken || (false == greeted && false == data.empty() && data.front() != '\x10'))
		{
			return false;
		}
		incoming.erase(0, incoming.size() - data.size());
		return true;
	}

	bool handle(Packet const Type, std::uint8_t const Flags, std::string_view const Body)
	{
		if (greeted == (Type == Packet::connect))
		{
			// the greeting comes first, and once
			return false;
		}
		Fields fields{Body};
		auto good{false};
		switch (Type)
		{
		case Packet::connect:
			good = Flags == 0 && greet(fields);
			break;
		case Packet::publish:
			good = receive(Flags, fields);
			break;
		case Packet::pubrel:
			good = Flags == 2 && release(fields);
			break;
		case Packet::subscribe:
			good = Flags == 2 && subscribe(fields);
			break;
		case Packet::unsubscribe:
			good = Flags == 2 && unsubscribe(fields);
			break;
		case Packet::pingreq:
			Send(packet(Packet::pingresp, 0, {}));
			good = true;
			break;
		default:
			// a farewell, or what a client has no reason to send
			break;
		}
		if (good && false == closed)
		{
			waitForMore();
		}
		return good;
	}

	bool refuse(std::uint8_t const Reason)
	{
		// sent at once, as the connection ends with it
		asio::error_code ignored;
		asio::write(socket, asio::buffer(packet(Packet::connack, 0, std::string{'\0', static_cast<char>(Reason)})), ignored);
		return false;
	}

	bool greet(Fields &Greeting)
	{
		auto const protocol{Greeting.Text()};
		level = Greeting.Byte();
		if (protocol != "MQTT" || false == Greeting.Good())
		{
			return false;
		}
		if (level != level3 && level != level5)
		{
			return refuse(refusedLevel);
		}
		auto const flags{std::byte{Greeting.Byte()}};
		auto const has = [flags](std::uint8_t const Flag) { return (flags & std::byte{Flag}) != std::byte{0}; };
		auto const keepAlive{Greeting.Number()};
		skipProperties(Greeting);
		auto const identifier{Greeting.Text()};
		if (has(0x04))
		{
			// the will, its topic and message: there are no other clients to tell
			skipProperties(Greeting);
			Greeting.Text();
			Greeting.Text();
		}
		// the user's name and the password, which nothing asks for on this machine
		for (auto const flag : {std::uint8_t{0x80}, std::uint8_t{0x40}})
		{
			if (has(flag))
			{
				Greeting.Text();
			}
		}
		if (false == Greeting.Good() || false == Greeting.Empty() || has(0x01))
		{
			return false;
		}
		if (identifier.empty() && level == level3 && false == has(0x02))
		{
			return refuse(refusedIdentifier);
		}

		name = identifier;
		// a client connecting anew takes the place of its connection before
		if (auto const before{std::ranges::find_if(hub.clients, [this](auto const &Other) { return Other.get() != this && false == name.empty() && Other->Name() == name; })};
		    before != hub.clients.end())
		{
			auto const other{*before};
			other->Close();
		}
		greeted = true;
		allowance = std::chrono::milliseconds{keepAlive * 1500};
		std::string answer(2, '\0');
		if (level == level5)
		{
			std::string properties{sessionEnds};
			properties += noSharing;
			properties += noNumbering;
			properties += packetLimit;
			if (name.empty())
			{
				properties += assignedIdentifier;
				properties += withNumber(std::format("maszyna-{}", id));
			}
			answer += withLength(properties);
		}
		Send(packet(Packet::connack, 0, answer));
		return true;
	}

	void skipProperties(Fields &Data) const
	{
		if (level == level5)
		{
			Data.Properties();
		}
	}

	bool receive(std::uint8_t const Flags, Fields &Message)
	{
		auto const quality{Flags / 2 % 4};
		auto const topic{Message.Text()};
		auto const identifier{quality > 0 ? Message.Number() : std::uint16_t{0}};
		skipProperties(Message);
		auto const value{Message.Rest()};
		if (false == Message.Good() || quality > 2 || (quality > 0 && identifier == 0) || topic.empty() || topic.find_first_of(std::string_view{"+#\0", 3}) != std::string_view::npos)
		{
			return false;
		}
		// one sent again with QoS 2 is taken once
		if (auto const taken{quality == 2 && unreleased.contains(identifier)}; false == taken && false == hub.Tell({.client = id, .topic = std::string{topic}, .value = std::string{value}}))
		{
			return false;
		}
		if (quality == 1)
		{
			Send(packet(Packet::puback, 0, number(identifier)));
		}
		else if (quality == 2)
		{
			unreleased.insert(identifier);
			Send(packet(Packet::pubrec, 0, number(identifier)));
		}
		return unreleased.size() <= mostUnreleased;
	}

	bool release(Fields &Release)
	{
		auto const identifier{Release.Number()};
		unreleased.erase(identifier);
		Send(packet(Packet::pubcomp, 0, number(identifier)));
		// in MQTT 5 a reason may follow
		return Release.Good() && (Release.Empty() || level == level5);
	}

	bool subscribe(Fields &Request)
	{
		auto const identifier{Request.Number()};
		skipProperties(Request);
		std::string results;
		std::vector<std::string> added; // whose values are to be sent now
		while (Request.Good() && false == Request.Empty())
		{
			std::string filter{Request.Text()};
			// the quality, and in MQTT 5 four bits of options over it: the upper two say when the values kept are wanted, always, only
			// with a subscription which wasn't there, or never
			auto const options{Request.Byte()};
			auto const known{filters.contains(filter)};
			auto const accepted{options % 4 <= 2 && options < (level == level5 ? 48 : 3) && MqttValidFilter(filter) && (known || filters.size() < mostSubscriptions)};
			results += static_cast<char>(accepted ? 0 : refusedSubscription);
			if (false == accepted)
			{
				continue;
			}
			filters.insert(filter);
			if (auto const wanted{options / 16}; wanted == 0 || (wanted == 1 && false == known))
			{
				added.push_back(std::move(filter));
			}
		}
		if (false == Request.Good() || results.empty())
		{
			return false;
		}
		Send(packet(Packet::suback, 0, answerTo(identifier) + results));
		for (auto const &[topic, value] : hub.kept)
		{
			if (false == closed && std::ranges::any_of(added, [&topic](std::string const &Filter) { return MqttMatches(Filter, topic); }))
			{
				Send(publication({topic, value}, level, true));
			}
		}
		return true;
	}

	bool unsubscribe(Fields &Request)
	{
		auto const identifier{Request.Number()};
		skipProperties(Request);
		if (Request.Empty())
		{
			return false;
		}
		std::string results;
		while (Request.Good() && false == Request.Empty())
		{
			auto const erased{filters.erase(std::string{Request.Text()})};
			results += static_cast<char>(erased > 0 ? 0 : noSubscription);
		}
		// only MQTT 5 tells how each went
		Send(packet(Packet::unsuback, 0, answerTo(identifier) + (level == level5 ? results : std::string{})));
		return Request.Good();
	}

	// the start of an answer to a request, with no properties
	std::string answerTo(std::uint16_t const Identifier) const { return number(Identifier) + std::string(level == level5 ? 1 : 0, '\0'); }

	asio::ip::tcp::socket socket;
	asio::steady_timer silence;
	std::chrono::milliseconds allowance{0};
	std::array<char, 4096> chunk{};
	std::string incoming;
	std::deque<std::string> outgoing;
	std::size_t unsent{0};
	Hub &hub;
	std::uint64_t id;
	std::string name;
	std::uint8_t level{0};
	std::set<std::string, std::less<>> filters;
	std::set<std::uint16_t> unreleased;
	bool greeted{false};
	bool closed{false};
};

} // namespace

bool MqttMatches(std::string_view const Filter, std::string_view const Topic)
{
	std::optional filter{Filter};
	std::optional topic{Topic};
	while (true)
	{
		auto const wanted{nextLevel(filter)};
		// it takes the level above it too: state/# takes state
		if (wanted == "#")
		{
			return true;
		}
		auto const level{nextLevel(topic)};
		if (false == wanted.has_value() || false == level.has_value())
		{
			return wanted.has_value() == level.has_value();
		}
		if (*wanted != "+" && *wanted != *level)
		{
			return false;
		}
	}
}

bool MqttValidFilter(std::string_view const Filter)
{
	std::optional rest{Filter};
	while (auto const level{nextLevel(rest)})
	{
		auto const wild{level->find_first_of("+#") != std::string_view::npos};
		if ((wild && level->size() > 1) || (*level == "#" && rest.has_value()))
		{
			return false;
		}
	}
	return false == Filter.empty() && false == Filter.starts_with("$share/") && Filter.find('\0') == std::string_view::npos;
}

struct MqttBroker::State
{
	asio::io_context context;
	asio::executor_work_guard<asio::io_context::executor_type> work{asio::make_work_guard(context)};
	asio::ip::tcp::acceptor acceptor{context};
	asio::steady_timer retry{context};
	Hub hub{context};
	std::uint16_t port{0};
	// last, so that it's joined before the rest goes
	std::jthread thread;

	void Accept()
	{
		acceptor.async_accept([this](asio::error_code const &Error, asio::ip::tcp::socket Accepted) {
			if (Error)
			{
				// one failed (no file handle left) doesn't end the listening: it's tried again a moment later, not at once
				retry.expires_after(100ms);
				retry.async_wait([this](asio::error_code const &) { Accept(); });
				return;
			}
			if (hub.clients.size() < mostClients && false == hub.IsFull())
			{
				(*hub.clients.insert(std::make_shared<Client>(std::move(Accepted), hub)).first)->Start();
			}
			Accept();
		});
	}

	void Spread(std::vector<MqttValue> const &Values)
	{
		for (auto const &value : Values)
		{
			if (value.value.empty())
			{
				hub.kept.erase(value.topic);
			}
			else if (value.client == 0)
			{
				hub.kept.insert_or_assign(value.topic, value.value);
			}
			// a copy, as one which doesn't take what it's sent leaves the set
			for (auto const clients{hub.clients}; auto const &client : clients)
			{
				if ((value.client == 0 || value.client == client->Id()) && client->Takes(value.topic))
				{
					client->Publish(value);
				}
			}
		}
	}
};

namespace
{

void bindTo(asio::ip::tcp::acceptor &Acceptor, asio::ip::tcp::endpoint const &Endpoint)
{
	Acceptor.open(Endpoint.protocol());
#ifndef _WIN32
	// a restarted simulator gets its port back at once; on Windows the option would let another program bind the port too
	Acceptor.set_option(asio::ip::tcp::acceptor::reuse_address(true));
#endif
	Acceptor.bind(Endpoint);
}

} // namespace

MqttBroker::MqttBroker(std::uint16_t const Port) : impl{std::make_unique<State>()}
{
	if (Port != 0)
	{
		// another broker on all the addresses wouldn't stop the one below from taking over its clients on this machine, but it stops
		// this one. it's bound for the moment only and never listens
		{
			asio::ip::tcp::acceptor everywhere{impl->context};
			bindTo(everywhere, {asio::ip::address_v4::any(), Port});
		}
		// one on those of IPv6 may take the ones of IPv4 too. a machine without IPv6 has none
		try
		{
			asio::ip::tcp::acceptor everywhere6{impl->context};
			bindTo(everywhere6, {asio::ip::address_v6::any(), Port});
		}
		catch (std::system_error const &error)
		{
			if (error.code() == asio::error::address_in_use)
			{
				throw;
			}
		}
	}
	bindTo(impl->acceptor, {asio::ip::address_v4::loopback(), Port});
	impl->acceptor.listen();
	impl->port = impl->acceptor.local_endpoint().port();
	impl->Accept();
	impl->thread = std::jthread{[context = &impl->context]() { context->run(); }};
}

MqttBroker::~MqttBroker()
{
	impl->context.stop();
}

std::uint16_t MqttBroker::Port() const
{
	return impl->port;
}

void MqttBroker::Publish(std::vector<MqttValue> Values)
{
	asio::post(impl->context, [state = impl.get(), values = std::move(Values)]() { state->Spread(values); });
}

std::vector<MqttEvent> MqttBroker::Take()
{
	std::scoped_lock const lock{impl->hub.mutex};
	impl->hub.waiting.clear();
	impl->hub.waitingOfAll = 0;
	return std::exchange(impl->hub.events, {});
}

} // namespace hardware
