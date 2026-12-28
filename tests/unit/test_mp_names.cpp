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
#include "network/mp_dispatcher.h"
#include "network/mp_limits.h"
#include "network/mp_names.h"
#include "network/mp_websocket.h"

#include <array>
#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

// the names of the vehicles between the games (network/mp_names.cpp), the order of the changes of the dispatchers
// (network/mp_dispatcher.h) and the lookups of the name of the server (RunLookup())

namespace
{

// only told apart, never looked into
struct Vehicles
{
	TDynamicObject *operator[](std::size_t const Index) { return reinterpret_cast<TDynamicObject *>(&places.at(Index)); } // NOSONAR(cpp:S3630): an address to tell vehicles apart by, as the class isn't whole here
	std::array<std::max_align_t, 8> places{};
};

using network::DispatcherChange;
using network::DispatcherChanges;
using enum network::DispatcherChange::Kind;

} // namespace

TEST_CASE("mp_names: a vehicle of a name found in two trains is told apart from the other in every game")
{
	Vehicles vehicles;
	network::SceneryNames names;
	names.Read({{vehicles[0], "eu07-424", 1}, {vehicles[1], "tme544242", 2}, {vehicles[2], "tme544242", 7}, {vehicles[3], "", 4}, {vehicles[4], "none", 3}});
	CHECK(names.NameOf(vehicles[0]) == "eu07-424");
	CHECK(names.NameOf(vehicles[1]) == "tme544242#1");
	CHECK(names.NameOf(vehicles[2]) == "tme544242#2");
	CHECK(names.NameOf(vehicles[4]) == "none#1");
	CHECK(names.NameOf(vehicles[3]) == "none#2");
	for (std::size_t index = 0; index < 5; ++index)
	{
		CHECK(names.Find(names.NameOf(vehicles[index])) == vehicles[index]);
	}
	// which one is meant isn't known
	CHECK(names.Find("tme544242") == nullptr);
	CHECK(names.NameOf(vehicles[5]).empty());

	// a game which loaded the scenery in another order has the same names
	network::SceneryNames other;
	other.Read({{vehicles[2], "tme544242", 70}, {vehicles[3], "", 40}, {vehicles[4], "none", 30}, {vehicles[1], "tme544242", 20}, {vehicles[0], "eu07-424", 10}});
	for (std::size_t index = 0; index < 5; ++index)
	{
		CHECK(other.NameOf(vehicles[index]) == names.NameOf(vehicles[index]));
	}
}

TEST_CASE("mp_names: a number given doesn't make the name of another vehicle")
{
	Vehicles vehicles;
	network::SceneryNames names;
	names.Read({{vehicles[0], "a", 1}, {vehicles[1], "a", 2}, {vehicles[2], "a#2", 3}});
	CHECK(names.Find("a#2") == vehicles[2]);
	CHECK(names.Find("a#1") == vehicles[0]);
	CHECK(names.NameOf(vehicles[1]) != "a#2");
	CHECK(names.Find(names.NameOf(vehicles[1])) == vehicles[1]);
	names.Clear();
	CHECK(names.Empty());
}

TEST_CASE("mp_dispatcher: two dispatchers who change one switch at once end with the same")
{
	// the server numbers the change of the first one 1 and that of the second one 2
	DispatcherChange const straight{event, "sw1+", 0, 0.f, 0};
	DispatcherChange const diverging{event, "sw1-", 0, 0.f, 0};
	auto const run{[](DispatcherChanges &changes, std::string &last) {
		while (changes.Waiting() > 0)
		{
			if (auto const change{changes.Take()}; change.has_value())
			{
				last = change->name;
			}
		}
	}};

	DispatcherChanges first;
	std::string firstSwitch{"sw1+"};
	first.Sent(straight);
	first.Came({answer, {}, 0, 0.f, 1});
	first.Came({event, "sw1-", 0, 0.f, 2});
	run(first, firstSwitch);

	DispatcherChanges second;
	std::string secondSwitch{"sw1-"};
	second.Sent(diverging);
	second.Came({event, "sw1+", 0, 0.f, 1});
	second.Came({answer, {}, 0, 0.f, 2});
	run(second, secondSwitch);

	CHECK(firstSwitch == "sw1-");
	CHECK(secondSwitch == "sw1-");
	CHECK(first.Last() == 2);
	CHECK(second.Last() == 2);
}

TEST_CASE("mp_dispatcher: an own change isn't run again without a reason")
{
	DispatcherChanges changes;
	changes.Sent({event, "a", 0, 0.f, 0});
	changes.Sent({event, "b", 0, 0.f, 0});
	changes.Came({answer, {}, 0, 0.f, 5});
	CHECK_FALSE(changes.Take().has_value());
	// one refused wasn't done by the others, and isn't here again; the one after it is matched with its own answer
	changes.Sent({event, "c", 0, 0.f, 0});
	changes.Came({light, "signal", 2, 1.f, 6});
	changes.Came({refusal, {}, 0, 0.f, 0});
	changes.Came({answer, {}, 0, 0.f, 7});
	CHECK(changes.Take()->name == "signal");
	CHECK_FALSE(changes.Take().has_value());
	CHECK(changes.Last() == 6);
	CHECK(changes.Take()->name == "c");
	CHECK(changes.Last() == 7);

	// after a lost connection the server sends what is missing, an answer without a change is nothing
	changes.Sent({event, "d", 0, 0.f, 0});
	changes.Drop();
	changes.Came({answer, {}, 0, 0.f, 8});
	CHECK_FALSE(changes.Take().has_value());
	changes.NewRoom();
	CHECK(changes.Last() == 0);
}

TEST_CASE("mp_websocket: only so many lookups of a name run at once, and nobody waits for them")
{
	// not on the stack: a thread may still be on its way out when the test ends
	struct Dns
	{
		std::mutex mutex;
		std::condition_variable cv;
		bool answers{false};
		std::atomic<int> done{0};
	};
	auto const dns{std::make_shared<Dns>()};
	auto const slow{[dns]() {
		std::unique_lock lock{dns->mutex};
		dns->cv.wait(lock, [&dns = *dns]() { return dns.answers; });
		++dns->done;
	}};
	for (int i = 0; i < network::limits::lookups; ++i)
	{
		CHECK(network::RunLookup(slow));
	}
	CHECK_FALSE(network::RunLookup(slow));
	// a connection says so rather than begins another
	network::WebSocket socket;
	socket.Connect("localhost", 1, false);
	std::vector<network::SocketEvent> events;
	for (int tries = 0; tries < 200 && events.empty(); ++tries)
	{
		std::this_thread::sleep_for(std::chrono::milliseconds(10));
		events = socket.PollEvents(1024);
	}
	REQUIRE(events.size() == 1);
	CHECK(events[0].kind == network::SocketEvent::Kind::disconnected);
	{
		std::scoped_lock const lock{dns->mutex};
		dns->answers = true;
	}
	dns->cv.notify_all();
	bool again{false};
	for (int tries = 0; tries < 500 && (false == again || dns->done < network::limits::lookups); ++tries)
	{
		std::this_thread::sleep_for(std::chrono::milliseconds(10));
		again = again || network::RunLookup([]() { /* the place is free again */ });
	}
	CHECK(again);
	CHECK(dns->done == network::limits::lookups);
}
