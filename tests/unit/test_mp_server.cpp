/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the whole server of the multiplayer sessions: its logic with a clock of the test, and the real one through sockets of this machine

#include "stdafx.h"
#include "doctest.h"

#include <asio.hpp>

#include <array>
#include <chrono>
#include <deque>
#include <filesystem>
#include <format>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include "network/mp_admin.h"
#include "network/mp_protocol.h"
#include "network/mp_websocket.h"
#include "network/server/accountstore.h"
#include "network/server/gameserver.h"
#include "network/server/scrypt.h"
#include "network/server/websocketserver.h"

using namespace network;
using namespace network::mp_server;
using Json = nlohmann::json;

namespace
{

constexpr char const *playerPhrase{"semafor-S1/2"};
constexpr char const *adminPhrase{"nastawnia-TD-77"};

// quicker to make and to check than those of HashPassword()
std::string quickHash(std::string_view const password)
{
	std::string const digits{"0123456789abcdef"};
	std::string key;
	for (unsigned char const byte : Scrypt(password, "00ff", {1024, 1, 1}, 64))
	{
		key.push_back(digits[byte / 16]);
		key.push_back(digits[byte % 16]);
	}
	return "scrypt:1024:1:1:00ff:" + key;
}

// the server without sockets, its time standing still but for Pass()
struct TestServer : Outbox, Worker
{
	std::filesystem::path folder{std::filesystem::temp_directory_path() / ("eu07_mp_test_" + NewId())};
	double now{1000.0};
	bool busy{false};
	bool holdWork{false};
	std::map<ConnectionId, std::vector<Json>> messages;
	std::map<ConnectionId, std::string> closed;
	std::deque<std::function<void()>> waiting;
	AccountStore store{folder};
	std::unique_ptr<GameServer> game;
	ConnectionId last{0};

	explicit TestServer(bool const withAdmin = true)
	{
		auto const hash{quickHash(playerPhrase)};
		store.Save(Account{"a-jan", "", "Jan", hash, "", false, false});
		store.Save(Account{"a-ewa", "", "Ewa", hash, "", false, false});
		store.Save(Account{"a-dys", "", "Dyspozytorka", hash, "", false, true});
		if (withAdmin)
		{
			store.Save(Admin{"a-szef", "Szef", quickHash(adminPhrase), ""});
		}
		Restart();
	}
	~TestServer() override
	{
		std::error_code ignored;
		std::filesystem::remove_all(folder, ignored);
	}
	TestServer(TestServer const &) = delete;
	TestServer &operator=(TestServer const &) = delete;

	void Restart() { game = std::make_unique<GameServer>(GameServerParts{store, *this, *this, [this]() { return now; }, [](std::string_view) { /* nobody reads it */ }}); }

	void Send(ConnectionId const connection, SharedText const &text, bool) override { messages[connection].push_back(Json::parse(*text)); }
	void Close(ConnectionId const connection, std::uint16_t, std::string_view const reason) override { closed.try_emplace(connection, reason); }
	bool Run(std::function<void()> work, std::function<void(bool)> then) override
	{
		if (busy)
		{
			return false;
		}
		waiting.emplace_back([work = std::move(work), then = std::move(then)]() {
			work();
			then(true);
		});
		if (false == holdWork)
		{
			Work();
		}
		return true;
	}
	void Work()
	{
		while (false == waiting.empty())
		{
			auto const next{std::move(waiting.front())};
			waiting.pop_front();
			next();
		}
	}

	ConnectionId Connect(std::string const &address = "10.0.0.1")
	{
		++last;
		game->Connected(last, address);
		return last;
	}
	void Say(ConnectionId const connection, Json const &message) { game->Received(connection, message.dump()); }
	void Pass(double const seconds)
	{
		now += seconds;
		game->Tick();
	}
	// the messages of the type sent since the last call, all are taken
	std::vector<Json> Take(ConnectionId const connection, std::string_view const type)
	{
		std::vector<Json> found;
		for (auto const &message : std::exchange(messages[connection], {}))
		{
			if (message["type"].get<std::string>() == type)
			{
				found.push_back(message);
			}
		}
		return found;
	}
	// the code of the refusal, or "ok"
	std::string LogIn(ConnectionId const connection, std::string const &login, Json const &more = Json::object())
	{
		Json message{{"type", "auth"}, {"protocol", protocolVersion}, {"login", login}, {"password", playerPhrase}, {"scenery", "td.scn"}};
		message.update(more);
		messages[connection].clear();
		Say(connection, message);
		auto const &answers{messages[connection]};
		if (answers.empty())
		{
			return "nothing";
		}
		return answers.front()["type"] == "auth_ok" ? "ok" : answers.front().value("code", "?");
	}
	ConnectionId Join(std::string const &login)
	{
		auto const connection{Connect()};
		REQUIRE(LogIn(connection, login) == "ok");
		return connection;
	}
	ConnectionId LogInAdmin()
	{
		auto const connection{Connect()};
		Say(connection, {{"type", "admin_auth"}, {"protocol", protocolVersion}, {"login", "szef"}, {"password", adminPhrase}});
		REQUIRE(Take(connection, "admin_ok").size() == 1);
		return connection;
	}
	Json Ask(ConnectionId const connection, Json request)
	{
		request["type"] = "admin";
		request["request"] = 7;
		Say(connection, request);
		auto const results = Take(connection, "admin_result");
		REQUIRE(results.size() == 1);
		CHECK(results[0]["request"] == 7);
		return results[0];
	}
};

// the server on a thread of its own, ended with the test however that ends
class RunningServer
{
public:
	RunningServer(WebSocketServer &newSockets, GameServer &game) : sockets(newSockets), thread([&newSockets, &game]() { newSockets.Run(game, false); }) {}
	~RunningServer() { sockets.Stop(); }
	RunningServer(RunningServer const &) = delete;
	RunningServer &operator=(RunningServer const &) = delete;

private:
	WebSocketServer &sockets;
	std::jthread thread;
};

Json consist(std::vector<std::string> const &names)
{
	auto vehicles = Json::array();
	for (auto const &name : names)
	{
		vehicles.push_back({{"name", name}, {"basedir", "pkp"}, {"typename", "eu07"}, {"skin", ""}, {"reversed", false}, {"length", 16.0}});
	}
	return {{"type", "consist"}, {"vehicles", vehicles}};
}

Json state(std::string const &name, double const x)
{
	Json const vehicle{{"name", name}, {"pos", {x, 0.0, 0.0}}, {"front", {0.0, 0.0, 1.0}}, {"up", {0.0, 1.0, 0.0}}, {"left", {1.0, 0.0, 0.0}}, {"vel", 0.0}};
	return {{"type", "state"}, {"t", 1}, {"vehicles", Json::array({vehicle})}};
}

} // namespace

TEST_CASE("mp_server: who is let in")
{
	TestServer server;
	CHECK(server.LogIn(server.Connect(), "Jan") == "ok");
	CHECK(server.LogIn(server.Connect(), "Jan", {{"password", "zle-haslo"}}) == "bad_credentials");
	CHECK(server.LogIn(server.Connect(), "Nikt") == "bad_credentials");
	CHECK(server.LogIn(server.Connect(), "Jan", {{"protocol", 1}}) == "protocol_mismatch");
	CHECK(server.LogIn(server.Connect(), "Jan", {{"scenery", ".."}}) == "no_scenery");
	CHECK(server.LogIn(server.Connect(), "Jan", {{"type", "chat"}, {"text", "x"}}) == "auth_required");
	CHECK(server.LogIn(server.Connect(), "Jan", {{"password", std::string(5000, 'x')}}) == "auth_required");
	server.busy = true;
	CHECK(server.LogIn(server.Connect(), "Jan") == "server_busy");
}

TEST_CASE("mp_server: a login twice at once, and a line which drops while the password is checked")
{
	TestServer server;
	server.holdWork = true;
	auto const twice{server.Connect()};
	CHECK(server.LogIn(twice, "Jan") == "nothing");
	CHECK(server.LogIn(twice, "Jan") == "auth_in_progress");
	auto const dropped{server.Connect()};
	CHECK(server.LogIn(dropped, "Ewa") == "nothing");
	server.game->Closed(dropped);
	server.Work();
	CHECK(server.messages[dropped].empty());
	server.holdWork = false;
	CHECK(server.LogIn(server.Connect(), "Ewa") == "ok");
}

TEST_CASE("mp_server: a connection which doesn't log in is closed, one whose password is being checked isn't")
{
	TestServer server;
	auto const silent{server.Connect()};
	server.holdWork = true;
	auto const checking{server.Connect()};
	server.LogIn(checking, "Jan");
	server.Pass(10.5);
	CHECK(server.closed.contains(silent));
	CHECK_FALSE(server.closed.contains(checking));
	for (int i = 0; i < 20; ++i)
	{
		server.Connect("10.9.9.9");
	}
	CHECK(server.closed.contains(server.last));
	CHECK_FALSE(server.closed.contains(server.last - 19));
}

TEST_CASE("mp_server: the players of a room see each other")
{
	TestServer server;
	auto const jan{server.Join("Jan")};
	server.Say(jan, consist({"loco"}));
	server.Say(jan, state("loco", 10.0));

	auto const ewa{server.Connect()};
	REQUIRE(server.LogIn(ewa, "Ewa") == "ok");
	auto const welcome = server.messages[ewa].front();
	CHECK(welcome["scenery"] == "td.scn");
	CHECK(welcome["protocol"] == protocolVersion);
	REQUIRE(welcome["players"].size() == 1);
	CHECK(welcome["players"][0]["consist"][0]["name"] == "loco");
	CHECK(welcome["players"][0]["state"][0]["pos"][0] == 10.0);
	CHECK(server.Take(jan, "player_joined").size() == 1);

	// Ewa has said something, so isn't loading any more
	server.Say(ewa, consist({"loco", "other"}));
	auto const refusal = server.Take(ewa, "consist_rejected");
	REQUIRE(refusal.size() == 1);
	CHECK(refusal[0]["code"] == "vehicles_taken");
	CHECK(refusal[0]["vehicles"] == Json::array({"loco"}));
	auto const seen = server.Take(jan, "player_consist");
	REQUIRE(seen.size() == 1);
	CHECK(seen[0]["vehicles"].size() == 1);

	server.Pass(0.1);
	server.Say(jan, state("loco", 10.0));
	CHECK(server.Take(ewa, "player_state").size() == 1);
	server.Say(jan, state("other", 10.0)); // not Jan's
	CHECK(server.Take(ewa, "player_state").empty());

	server.Say(jan, {{"type", "chat"}, {"text", " cześć\n "}});
	auto const chat = server.Take(ewa, "chat");
	REQUIRE(chat.size() == 1);
	CHECK(chat[0]["text"] == "cześć");
	CHECK(chat[0]["login"] == "Jan");

	server.game->Closed(jan);
	CHECK(server.Take(ewa, "player_left").size() == 1);
	// the vehicle is free again
	server.Pass(5.0);
	server.Say(ewa, consist({"loco", "other"}));
	CHECK(server.Take(ewa, "consist_rejected").empty());
}

TEST_CASE("mp_server: a second login ends the first, and a token takes the place of the password")
{
	TestServer server;
	auto const first{server.Connect()};
	REQUIRE(server.LogIn(first, "Jan") == "ok");
	std::string const token{server.messages[first].front()["token"]};
	auto const second{server.Connect()};
	CHECK(server.LogIn(second, "Jan", {{"token", token}, {"password", ""}}) == "ok");
	CHECK(server.Take(first, "kicked")[0]["code"] == "other_login");
	CHECK(server.closed.contains(first));
	// each is good for once, when the player has the next one
	server.Say(second, {{"type", "ping"}});
	CHECK(server.LogIn(server.Connect(), "Jan", {{"token", token}, {"password", ""}}) == "token_expired");
	CHECK(server.LogIn(server.Connect(), "Ewa", {{"token", token}, {"password", ""}}) == "token_expired");
}

TEST_CASE("mp_server: an answer to the login which is lost doesn't cost the player the token")
{
	TestServer server;
	auto const logInWith{[&server](std::string const &token) {
		auto const connection{server.Connect()};
		REQUIRE(server.LogIn(connection, "Jan", {{"token", token}, {"password", ""}}) == "ok");
		return connection;
	}};
	auto const first{server.Join("Jan")};
	std::string const token{server.messages[first].front()["token"]};
	// the line dropped before the answer came, twice
	server.game->Closed(logInWith(token));
	server.game->Closed(logInWith(token));
	auto const third{logInWith(token)};
	std::string const next{server.messages[third].front()["token"]};
	server.game->Closed(logInWith(next));
	// the one before the last isn't good any more
	CHECK(server.LogIn(server.Connect(), "Jan", {{"token", token}, {"password", ""}}) == "token_expired");
	logInWith(next);
}

TEST_CASE("mp_server: the players come back by themselves after a restart of the server")
{
	TestServer server;
	auto const jan{server.Join("Jan")};
	std::string const token{server.messages[jan].front()["token"]};
	server.Pass(3600.0);
	bool told{true};
	SUBCASE("one it was told of") { server.game->Stopping(); }
	SUBCASE("one it wasn't") { told = false; }
	server.Restart();
	if (told)
	{
		// whoever guesses from other addresses doesn't keep the player out, nor does the address the player had before wait
		for (int i = 0; i < 40; ++i)
		{
			server.LogIn(server.Connect(std::format("9.0.0.{}", i)), "Jan", {{"password", "zle-haslo"}});
		}
		CHECK(server.LogIn(server.Connect("7.7.7.7"), "Jan") == "account_locked");
		CHECK(server.LogIn(server.Connect(), "Jan") == "ok");
		server.Restart();
		return;
	}
	CHECK(server.LogIn(server.Connect("7.7.7.7"), "Jan", {{"token", token}, {"password", ""}}) == "ok");
}

TEST_CASE("mp_server: the token on the disk runs out, and a damaged file is no accident")
{
	TestServer server;
	auto const jan{server.Join("Jan")};
	std::string const token{server.messages[jan].front()["token"]};
	server.game->Stopping();
	auto kept = server.store.ReadSessions();
	CHECK(kept.dump().find(token) == std::string::npos);
	auto const comesBack{[&server, &kept, &token]() {
		server.store.SaveSessions(kept);
		server.Restart();
		return server.LogIn(server.Connect(), "Jan", {{"token", token}, {"password", ""}});
	}};
	CHECK(comesBack() == "ok");
	double const until{kept["tokens"][0]["until"]};
	kept["tokens"][0]["until"] = until - tokenSeconds - 10.0;
	CHECK(comesBack() == "token_expired");
	// a clock set back doesn't make it good for longer
	kept["tokens"][0]["until"] = until + 1e6;
	CHECK(comesBack() == "ok");
	server.Pass(1.0);
	kept = {{"tokens", 5}, {"players", {{"jan", 7}}}, {"administrators", "x"}};
	CHECK(comesBack() == "token_expired");
}

TEST_CASE("mp_server: nobody locks a player or the setup code out by guessing")
{
	TestServer server;
	auto const jan{server.Join("Jan")};
	std::string const token{server.messages[jan].front()["token"]};
	auto const guess{[&server]() {
		static int address{0};
		++address;
		server.LogIn(server.Connect(std::format("9.1.{}.{}", address / 250, address % 250)), "Jan", {{"password", "zle-haslo"}});
	}};
	for (int i = 0; i < 60; ++i)
	{
		guess();
	}
	CHECK(server.LogIn(server.Connect("7.7.7.7"), "Jan") == "account_locked");
	// the guesses go on, each of them would have begun the wait anew
	for (int i = 0; i < 61; ++i)
	{
		server.Pass(1.0);
		guess();
	}
	CHECK(server.LogIn(server.Connect("7.7.7.7"), "Jan") == "ok");

	TestServer fresh{false};
	auto const setUp{[&fresh](std::string const &code) {
		auto const connection{fresh.Connect(std::format("9.2.0.{}", fresh.last))};
		fresh.Say(connection, {{"type", "admin_setup"}, {"protocol", protocolVersion}, {"code", code}, {"login", "Szefowa"}, {"password", adminPhrase}});
		return fresh.messages[connection].front().value("code", "ok");
	}};
	for (int i = 0; i < 40; ++i)
	{
		setUp("0123");
	}
	CHECK(setUp("0123") != "bad_setup_code");
	CHECK(setUp(fresh.game->SetupCode()) == "ok");
}

TEST_CASE("mp_server: a new connection doesn't begin the limits of the account anew")
{
	TestServer server;
	auto const ewa{server.Join("Ewa")};
	std::size_t heard{0};
	std::string refusal{"ok"};
	for (int i = 0; i < 20 && refusal == "ok"; ++i)
	{
		auto const jan{server.Connect()};
		refusal = server.LogIn(jan, "Jan");
		for (int line = 0; line < 5; ++line)
		{
			server.Say(jan, {{"type", "chat"}, {"text", "x"}});
		}
		heard += server.Take(ewa, "chat").size();
	}
	CHECK(heard == 5);
	CHECK(refusal == "too_many_attempts");
	server.Pass(11.0);
	CHECK(server.LogIn(server.Connect(), "Jan") == "ok");
}

TEST_CASE("mp_server: vehicles with new names aren't a way to jump over the map")
{
	TestServer server;
	auto jan{server.Join("Jan")};
	auto const ewa{server.Join("Ewa")};
	server.Say(ewa, {{"type", "ping"}});
	int places{0};
	for (int i = 0; i < 12; ++i)
	{
		auto const name{std::format("x{}", i)};
		server.Pass(5.0);
		if (i == 6)
		{
			// nor is a visit in another scenery
			REQUIRE(server.LogIn(server.Connect(), "Jan", {{"scenery", "inna.scn"}}) == "ok");
			jan = server.Join("Jan");
		}
		server.Say(jan, consist({name}));
		server.Say(jan, state(name, 50'000.0 * i));
		server.Say(jan, {{"type", "radio_stop"}, {"channel", 1}, {"pos", {50'000.0 * i, 0.0, 0.0}}});
		places += static_cast<int>(server.Take(ewa, "radio_stop").size());
	}
	CHECK(places == 4);
	CHECK_FALSE(server.closed.contains(jan));
	// another train beside the last one is no jump
	server.Pass(120.0);
	server.Say(jan, consist({"a"}));
	server.Say(jan, state("a", 0.0));
	server.Take(ewa, "player_state");
	for (int i = 0; i < 6; ++i)
	{
		server.Pass(5.0);
		auto const name{std::format("b{}", i)};
		server.Say(jan, consist({name}));
		server.Say(jan, state(name, 30.0 * (i % 2)));
	}
	CHECK(server.Take(ewa, "player_state").size() == 6);
}

TEST_CASE("mp_server: a train stopped by an administrator stands also after its player came back")
{
	TestServer server;
	auto const admin{server.LogInAdmin()};
	auto jan{server.Join("Jan")};
	auto const setStopped{[&server, admin](bool const active) {
		auto const status = server.Ask(admin, {{"do", "status"}});
		auto const id = status["data"]["rooms"][0]["players"][0]["id"];
		CHECK(server.Ask(admin, {{"do", "stop"}, {"id", id}, {"active", active}})["code"] == "");
	}};
	CHECK(server.Take(jan, "admin_stop").empty());
	setStopped(true);
	server.game->Closed(jan);
	jan = server.Join("Jan");
	auto const told = server.Take(jan, "admin_stop");
	REQUIRE(told.size() == 1);
	CHECK(told[0]["active"] == true);
	CHECK(server.Ask(admin, {{"do", "status"}})["data"]["rooms"][0]["players"][0]["stopped"] == true);
	setStopped(false);
	server.game->Closed(jan);
	jan = server.Join("Jan");
	CHECK(server.Take(jan, "admin_stop").empty());
}

TEST_CASE("mp_server: the vehicle of a state is there once")
{
	TestServer server;
	auto const jan{server.Join("Jan")};
	auto const ewa{server.Join("Ewa")};
	server.Say(ewa, {{"type", "ping"}});
	server.Say(jan, consist({"loco"}));
	auto many = state("loco", 0.0);
	for (int i = 0; i < 63; ++i)
	{
		many["vehicles"].push_back(many["vehicles"][0]);
	}
	server.Say(jan, many);
	auto const seen = server.Take(ewa, "player_state");
	REQUIRE(seen.size() == 1);
	CHECK(seen[0]["vehicles"].size() == 1);
}

TEST_CASE("mp_server: a hash of the server before is made anew with the first good login")
{
	TestServer server;
	auto const before{server.store.FindAccount("a-jan")->passwordHash};
	CHECK(IsWeakHash(before));
	CHECK(server.LogIn(server.Connect(), "Jan", {{"password", "zle-haslo"}}) == "bad_credentials");
	CHECK(server.store.FindAccount("a-jan")->passwordHash == before);
	server.Join("Jan");
	auto const after{server.store.FindAccount("a-jan")->passwordHash};
	CHECK_FALSE(IsWeakHash(after));
	server.Join("Jan");
	CHECK(server.store.FindAccount("a-jan")->passwordHash == after);
	auto const admin{server.LogInAdmin()};
	CHECK_FALSE(IsWeakHash(server.store.FindAdmin("a-szef")->passwordHash));
	CHECK(server.Ask(admin, {{"do", "accounts"}})["code"] == "");
}

TEST_CASE("mp_server: the token of a player who is connected doesn't run out")
{
	TestServer server;
	auto const first{server.Connect()};
	REQUIRE(server.LogIn(first, "Jan") == "ok");
	std::string token{server.messages[first].front()["token"]};
	// after an hour of play the line dropped, and the server hasn't noticed
	server.Pass(3600.0);
	auto const second{server.Connect()};
	REQUIRE(server.LogIn(second, "Jan", {{"token", token}, {"password", ""}}) == "ok");
	token = server.messages[second].front()["token"];
	// it runs from the end of the connection
	server.Pass(3600.0);
	server.game->Closed(second);
	server.Pass(850.0);
	auto const third{server.Connect()};
	REQUIRE(server.LogIn(third, "Jan", {{"token", token}, {"password", ""}}) == "ok");
	token = server.messages[third].front()["token"];
	server.game->Closed(third);
	server.Pass(950.0);
	CHECK(server.LogIn(server.Connect(), "Jan", {{"token", token}, {"password", ""}}) == "token_expired");
}

TEST_CASE("mp_server: a player without a train gets all the states from the first ping on")
{
	TestServer server;
	auto const jan{server.Join("Jan")};
	server.Say(jan, consist({"loco"}));
	auto const ewa{server.Join("Ewa")};
	auto const statesOf{[&server, jan, ewa]() {
		server.Take(ewa, "player_state");
		for (int i = 0; i < 20; ++i)
		{
			server.Pass(0.05);
			server.Say(jan, state("loco", 10.0));
		}
		return server.Take(ewa, "player_state").size();
	}};
	CHECK(statesOf() == 1);
	server.Say(ewa, {{"type", "ping"}});
	CHECK(statesOf() == 20);
}

TEST_CASE("mp_server: a vehicle refused in the middle of a train doesn't stop the train")
{
	TestServer server;
	auto const ewa{server.Join("Ewa")};
	server.Say(ewa, consist({"middle"}));
	auto const jan{server.Join("Jan")};
	auto train = consist({"first", "middle", "last"});
	for (auto &vehicle : train["vehicles"])
	{
		vehicle["length"] = 25.0;
	}
	server.Say(jan, train);
	CHECK(server.Take(jan, "consist_rejected").size() == 1);
	auto both = state("first", 0.0);
	both["vehicles"].push_back(state("last", 51.0)["vehicles"][0]);
	server.Take(ewa, "player_state");
	server.Say(ewa, {{"type", "ping"}});
	for (int i = 0; i < 100; ++i)
	{
		server.Pass(0.2);
		server.Say(jan, both);
	}
	CHECK(server.Take(ewa, "player_state").size() == 100);
	CHECK(server.Take(jan, "rejected").empty());
	CHECK_FALSE(server.closed.contains(jan));
}

TEST_CASE("mp_server: pings and pongs of the WebSocket are in the budget, before the login too")
{
	TestServer server;
	auto const connection{server.Connect()};
	for (int i = 0; i < 1000; ++i)
	{
		server.game->ReceivedControl(connection, 0);
	}
	CHECK_FALSE(server.closed.contains(connection));
	for (int i = 0; i < 300; ++i)
	{
		server.game->ReceivedControl(connection, 0);
	}
	CHECK(server.closed[connection] == "Rate limit exceeded");
}

TEST_CASE("mp_server: what the dispatchers did")
{
	TestServer server;
	auto const dispatcher{server.Join("Dyspozytorka")};
	auto const jan{server.Connect()};
	REQUIRE(server.LogIn(jan, "Jan") == "ok");
	std::string const epoch{server.messages[jan].front()["epoch"]};
	server.messages[jan].clear();

	server.Say(dispatcher, {{"type", "dispatcher_event"}, {"event", "sem_a_s1"}});
	server.Say(dispatcher, {{"type", "dispatcher_event"}, {"event", "sem_a_s2"}});
	server.Say(dispatcher, {{"type", "dispatcher_event"}, {"event", "sem_a_s1"}});
	server.Say(dispatcher, {{"type", "dispatcher_light"}, {"model", "tm1"}, {"index", 2}, {"level", 1.0}});
	auto const acks = server.Take(dispatcher, "dispatcher_ack");
	REQUIRE(acks.size() == 4);
	CHECK(acks[3]["seq"] == 4);
	auto const events = server.Take(jan, "dispatcher_event");
	REQUIRE(events.size() == 3);
	CHECK(events[2]["by"] == "Dyspozytorka");

	server.Say(jan, {{"type", "dispatcher_event"}, {"event", "sem_a_s1"}});
	CHECK(server.Take(jan, "rejected")[0]["reason"] == "role");

	// the last run of each, in their order
	auto const late{server.Connect()};
	REQUIRE(server.LogIn(late, "Ewa") == "ok");
	auto const replayed = server.Take(late, "dispatcher_event");
	REQUIRE(replayed.size() == 2);
	CHECK(replayed[0]["event"] == "sem_a_s2");
	CHECK(replayed[1]["event"] == "sem_a_s1");

	auto const again{[&server](Json const &from) {
		auto const connection{server.Connect()};
		REQUIRE(server.LogIn(connection, "Jan", from) == "ok");
		return server.messages[connection].size();
	}};
	auto const nothingNew{again({{"epoch", epoch}, {"last_seq", 4}})};
	CHECK(again({{"epoch", epoch}, {"last_seq", 3}}) == nothingNew + 1);
	// the numbers of a room which ended mean nothing here
	CHECK(again({{"epoch", "other"}, {"last_seq", 4}}) == nothingNew + 3);
}

TEST_CASE("mp_server: a room is kept for a while without players")
{
	TestServer server;
	auto const epochOf{[&server](std::string const &login) {
		auto const connection{server.Connect()};
		REQUIRE(server.LogIn(connection, login) == "ok");
		std::string epoch{server.messages[connection].front()["epoch"]};
		server.game->Closed(connection);
		return epoch;
	}};
	auto const first{epochOf("Jan")};
	server.Pass(60.0);
	CHECK(epochOf("Ewa") == first);
	server.Pass(roomKeptSeconds + 1.0);
	server.Pass(60.0);
	CHECK(epochOf("Ewa") != first);
}

TEST_CASE("mp_server: the radio is heard where the train is, and a muted player has none")
{
	TestServer server;
	auto const jan{server.Join("Jan")};
	auto const ewa{server.Join("Ewa")};
	auto const admin{server.LogInAdmin()};
	server.Say(jan, consist({"loco"}));
	server.Say(jan, state("loco", 0.0));
	Json stop{{"type", "radio_stop"}, {"channel", 3}, {"pos", {100.0, 0.0, 0.0}}};
	server.Say(jan, stop);
	CHECK(server.Take(ewa, "radio_stop")[0]["channel"] == 3);
	stop["pos"] = {5000.0, 0.0, 0.0};
	server.Say(jan, stop);
	CHECK(server.Take(ewa, "radio_stop").empty());
	CHECK(server.Take(jan, "rejected")[0]["reason"] == "position");

	CHECK(server.Ask(admin, {{"do", "account_update"}, {"id", "a-jan"}, {"muted", true}})["code"] == "");
	CHECK(server.Take(jan, "mute_status")[0]["muted"] == true);
	server.Pass(30.0);
	stop["pos"] = {0.0, 0.0, 0.0};
	server.Say(jan, stop);
	CHECK(server.Take(jan, "rejected")[0]["reason"] == "muted");
	server.Say(jan, {{"type", "chat"}, {"text", "x"}});
	CHECK(server.Take(jan, "chat_error")[0]["code"] == "muted");
	CHECK(server.messages[ewa].empty());
}

TEST_CASE("mp_server: an impossible movement blocks the account for a while, also over its connections")
{
	TestServer server;
	auto jan{server.Join("Jan")};
	double x{0.0};
	server.Say(jan, consist({"loco"}));
	server.Say(jan, state("loco", x));
	for (int jump = 0; jump < 3; ++jump)
	{
		// a new connection doesn't begin the count anew
		server.game->Closed(jan);
		server.Pass(1.0);
		jan = server.Join("Jan");
		server.Say(jan, consist({"loco"}));
		x += 20'000.0;
		server.Say(jan, state("loco", x));
		CHECK(server.Take(jan, "rejected").size() == 1);
		server.Pass(2.5);
		server.Say(jan, state("loco", x));
	}
	server.Pass(1.0);
	server.Say(jan, state("loco", 0.0));
	CHECK(server.Take(jan, "kicked")[0]["code"] == "impossible_movement");
	CHECK(server.LogIn(server.Connect(), "Jan") == "account_blocked");
	server.Pass(blockedSeconds + 1.0);
	CHECK(server.LogIn(server.Connect(), "Jan") == "ok");
}

TEST_CASE("mp_server: too many messages")
{
	TestServer server;
	auto const jan{server.Join("Jan")};
	auto const ewa{server.Join("Ewa")};
	server.messages[jan].clear();
	for (int i = 0; i < 20; ++i)
	{
		server.Say(jan, {{"type", "chat"}, {"text", "x"}});
	}
	CHECK(server.Take(ewa, "chat").size() == 5);
	CHECK(server.Take(jan, "rejected").size() == 1);

	// the last consist isn't lost, it waits
	for (auto const *const name : {"a", "b", "c", "d"})
	{
		server.Say(jan, consist({name}));
	}
	CHECK(server.Take(ewa, "player_consist").size() == 2);
	server.Pass(1.0);
	auto const later = server.Take(ewa, "player_consist");
	REQUIRE(later.size() == 1);
	CHECK(later[0]["vehicles"][0]["name"] == "d");

	for (int i = 0; i < 1300; ++i)
	{
		server.Say(jan, {{"type", "ping"}});
	}
	CHECK(server.closed.contains(jan));
}

TEST_CASE("mp_server: the panel of the administrators")
{
	TestServer server;
	auto const jan{server.Join("Jan")};
	server.Say(jan, consist({"loco"}));
	server.Say(jan, state("loco", 25.0));
	auto const admin{server.LogInAdmin()};

	server.Pass(90.0);
	auto const status = server.Ask(admin, {{"do", "status"}});
	// a whole number, as the panel reads it
	CHECK(status["data"]["uptime"].is_number_integer());
	CHECK(status["data"]["uptime"] >= 90);
	CHECK(status["data"]["players"] == 1);
	auto const &player = status["data"]["rooms"][0]["players"][0];
	CHECK(player["login"] == "Jan");
	CHECK(player["cars"] == Json::array({25.0, 0.0}));

	CHECK(server.Ask(admin, {{"do", "stop"}, {"id", player["id"]}, {"active", true}})["code"] == "");
	CHECK(server.Take(jan, "admin_stop")[0]["active"] == true);

	server.Say(jan, {{"type", "track_map_chunk"}, {"total", 2}, {"chunk", 0}, {"segments", {{0, 0, 10.26, 0}}}});
	CHECK(server.Ask(admin, {{"do", "map"}, {"scenery", "td.scn"}})["data"]["segments"].empty());
	server.Say(jan, {{"type", "track_map_chunk"}, {"total", 2}, {"chunk", 1}, {"segments", {{10, 0, 20, 5}}}});
	CHECK(server.Ask(admin, {{"do", "map"}, {"scenery", "td.scn"}})["data"]["segments"] == Json::array({0.0, 0.0, 10.3, 0.0, 10.0, 0.0, 20.0, 5.0}));
	CHECK(server.Ask(admin, {{"do", "map"}, {"scenery", "nic"}})["code"] == "not_found");

	CHECK(server.Ask(admin, {{"do", "account_create"}, {"login", "Ola"}, {"password", playerPhrase}})["code"] == "");
	CHECK(server.Ask(admin, {{"do", "account_create"}, {"login", "ola"}, {"password", playerPhrase}})["code"] == "login_taken");
	CHECK(server.Ask(admin, {{"do", "account_create"}, {"login", "Iza"}, {"password", "krotkie"}})["code"] == "password_length");
	CHECK(server.LogIn(server.Connect(), "Ola") == "ok");
	auto const accounts = server.Ask(admin, {{"do", "accounts"}});
	CHECK(accounts["data"].size() == 4);
	CHECK(accounts.dump().find("scrypt") == std::string::npos);

	CHECK(server.Ask(admin, {{"do", "account_update"}, {"id", "a-jan"}, {"dispatcher", true}})["code"] == "");
	CHECK(server.Take(jan, "role_status")[0]["role"] == "dispatcher");
	CHECK(server.Ask(admin, {{"do", "account_update"}, {"id", "a-jan"}, {"password", "nowe-haslo-9"}})["code"] == "");
	CHECK(server.Take(jan, "kicked")[0]["code"] == "password_changed");
	CHECK(server.LogIn(server.Connect(), "Jan") == "bad_credentials");

	auto const ewa{server.Join("Ewa")};
	CHECK(server.Ask(admin, {{"do", "account_delete"}, {"id", "a-ewa"}})["code"] == "");
	CHECK(server.Take(ewa, "kicked")[0]["code"] == "account_deleted");
	CHECK(server.LogIn(server.Connect(), "Ewa") == "bad_credentials");

	CHECK(server.Ask(admin, {{"do", "admin_delete"}, {"id", "a-szef"}})["code"] == "own_account");
	CHECK(server.Ask(admin, {{"do", "admin_create"}, {"login", "Zastepca"}, {"password", adminPhrase}})["code"] == "");
	CHECK(server.Ask(admin, {{"do", "admins"}})["data"].size() == 2);
	CHECK(server.Ask(admin, {{"do", "nic"}})["code"] == "unknown_request");

	CHECK(server.Ask(admin, {{"do", "password"}, {"current", "nie to"}, {"password", "inne-haslo-2024"}})["code"] == "bad_credentials");
	CHECK(server.Ask(admin, {{"do", "password"}, {"current", adminPhrase}, {"password", "inne-haslo-2024"}})["code"] == "");
	// the sessions of the old password are over
	server.Say(admin, {{"type", "admin"}, {"do", "accounts"}});
	CHECK(server.Take(admin, "auth_error")[0]["code"] == "session_expired");
}

TEST_CASE("mp_server: a player is no administrator, nor the other way round")
{
	TestServer server;
	auto const jan{server.Join("Jan")};
	server.messages[jan].clear();
	server.Say(jan, {{"type", "admin"}, {"request", 1}, {"do", "accounts"}});
	CHECK(server.messages[jan].empty());
	auto const connection{server.Connect()};
	server.Say(connection, {{"type", "admin_auth"}, {"protocol", protocolVersion}, {"login", "Jan"}, {"password", playerPhrase}});
	CHECK(server.Take(connection, "auth_error")[0]["code"] == "bad_credentials");
	CHECK(server.LogIn(server.Connect(), "Szef", {{"password", adminPhrase}}) == "bad_credentials");
	auto const early{server.Connect()};
	server.Say(early, {{"type", "admin"}, {"request", 1}, {"do", "accounts"}});
	CHECK(server.Take(early, "auth_error")[0]["code"] == "auth_required");
}

TEST_CASE("mp_server: the first administrator is made with the setup code, once")
{
	TestServer server{false};
	auto const code{server.game->SetupCode()};
	REQUIRE(code.size() == 20);
	auto const setUp{[&server](std::string const &with, std::string const &password) {
		auto const connection{server.Connect()};
		server.Say(connection, {{"type", "admin_setup"}, {"protocol", protocolVersion}, {"code", with}, {"login", "Szefowa"}, {"password", password}});
		auto const &answer{server.messages[connection].front()};
		return answer["type"] == "admin_ok" ? std::string{"ok"} : answer.value("code", "?");
	}};
	CHECK(setUp("", adminPhrase) == "bad_setup_code");
	CHECK(setUp(code, "krotkie") == "password_length");
	CHECK(setUp(code, adminPhrase) == "ok");
	CHECK(server.game->SetupCode().empty());
	CHECK(setUp(code, adminPhrase) == "bad_setup_code");
	CHECK(setUp("", adminPhrase) == "bad_setup_code");
	server.Restart();
	CHECK(server.game->SetupCode().empty());
}

TEST_CASE("mp_server: two administrators change an account at once")
{
	TestServer server;
	auto const one{server.LogInAdmin()};
	auto const other{server.LogInAdmin()};
	server.holdWork = true;
	server.Say(one, {{"type", "admin"}, {"request", 1}, {"do", "account_update"}, {"id", "a-jan"}, {"password", "nowe-haslo-9"}});
	CHECK(server.Ask(other, {{"do", "account_update"}, {"id", "a-jan"}, {"muted", true}, {"dispatcher", true}})["code"] == "");
	server.Work();
	CHECK(server.Take(one, "admin_result")[0]["code"] == "");
	auto const *const jan{server.store.FindAccount("a-jan")};
	REQUIRE(jan != nullptr);
	CHECK(jan->muted);
	CHECK(jan->dispatcher);
	CHECK(jan->passwordHash != quickHash(playerPhrase));
}

TEST_CASE("mp_server: the client of the game and the server talk through a socket")
{
	TestServer parts; // for the accounts only
	WebSocketServer sockets{{"127.0.0.1", 0, false, [](std::string_view) { /* nobody reads it */ }}};
	GameServer game{{parts.store, sockets.Out(), sockets.Hashing(), WebSocketServer::Now, [](std::string_view) { /* nobody reads it */ }}};
	RunningServer const running{sockets, game};

	WebSocket client;
	std::string received;
	bool ended{false};
	auto const waitFor{[&client, &received, &ended](std::string_view const text) {
		auto const until{std::chrono::steady_clock::now() + std::chrono::seconds(10)};
		while (std::chrono::steady_clock::now() < until && received.find(text) == std::string::npos && false == ended)
		{
			for (auto const &event : client.PollEvents(1024 * 1024))
			{
				received += event.kind == SocketEvent::Kind::connected ? "<connected>" : event.text;
				ended = ended || event.kind == SocketEvent::Kind::disconnected;
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(5));
		}
		return received.find(text) != std::string::npos;
	}};
	client.Connect("127.0.0.1", sockets.Port(), false);
	CHECK(waitFor("<connected>"));
	client.SendText(Json{{"type", "auth"}, {"protocol", protocolVersion}, {"login", "Jan"}, {"password", playerPhrase}, {"scenery", "td.scn"}}.dump());
	CHECK(waitFor("auth_ok"));
	client.SendText(Json{{"type", "ping"}, {"t", 4242}}.dump());
	CHECK(waitFor("4242"));
	// more than one read of the server takes
	auto many = Json::array();
	for (int i = 0; i < 1500; ++i)
	{
		many.push_back({1000.5 + i, 2000.25, 3000.125, 4000.0});
	}
	client.SendText(Json{{"type", "track_map_chunk"}, {"total", 1}, {"chunk", 0}, {"segments", many}}.dump());
	client.SendText(Json{{"type", "ping"}, {"t", 4343}}.dump());
	CHECK(waitFor("4343"));
	sockets.Stop();
	CHECK_FALSE(waitFor("never"));
	CHECK(ended);
}

TEST_CASE("mp_server: a client which only sends pings and doesn't read is closed")
{
	TestServer parts; // for the accounts only
	WebSocketServer sockets{{"127.0.0.1", 0, false, [](std::string_view) { /* nobody reads it */ }}};
	GameServer game{{parts.store, sockets.Out(), sockets.Hashing(), WebSocketServer::Now, [](std::string_view) { /* nobody reads it */ }}};
	RunningServer const running{sockets, game};

	asio::io_context context;
	asio::ip::tcp::socket client{context};
	client.connect({asio::ip::address_v4::loopback(), sockets.Port()});
	asio::write(client, asio::buffer(std::string{"GET / HTTP/1.1\r\nHost: x\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Version: 13\r\n"
	                                             "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n\r\n"}));
	// an empty ping with its mask
	std::string pings;
	for (int i = 0; i < 1500; ++i)
	{
		pings += std::string{"\x89\x80\x11\x22\x33\x44", 6};
	}
	asio::write(client, asio::buffer(pings));
	// all the server sent until it closed the line
	std::string received;
	asio::error_code error;
	asio::read(client, asio::dynamic_buffer(received), error);
	CHECK(error == asio::error::eof);
	CHECK(received.find("Rate limit exceeded") != std::string::npos);
}

TEST_CASE("mp_server: a player who reads slowly misses states, one who doesn't read is left")
{
	bool droppable{true};
	SUBCASE("states")
	{
		droppable = true;
	}
	SUBCASE("messages which can't be left out")
	{
		droppable = false;
	}
	constexpr int count{1000};
	auto const text{std::make_shared<std::string const>(64 * 1024, 'x')};
	TestServer parts; // for the accounts only
	WebSocketServer sockets{{"127.0.0.1", 0, false, [](std::string_view) { /* nobody reads it */ }}};
	GameServer game{{parts.store, sockets.Out(), sockets.Hashing(), WebSocketServer::Now, [](std::string_view) { /* nobody reads it */ }}};
	// on the thread of the server, once the client is there
	std::promise<void> connected;
	std::promise<void> sent;
	sockets.Hashing().Run([&connected]() { connected.get_future().wait(); },
	                      [&sockets, &sent, &text, droppable](bool) {
		                      for (int i = 0; i < count; ++i)
		                      {
			                      sockets.Out().Send(1, text, droppable);
		                      }
		                      sockets.Out().Send(1, std::make_shared<std::string const>("the last one"), false);
		                      sent.set_value();
	                      });
	RunningServer const running{sockets, game};
	asio::io_context context;
	asio::ip::tcp::socket client{context};
	client.connect({asio::ip::address_v4::loopback(), sockets.Port()});
	asio::write(client, asio::buffer(std::string{"GET / HTTP/1.1\r\nHost: x\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Version: 13\r\n"
	                                             "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n\r\n"}));
	std::string received;
	asio::read_until(client, asio::dynamic_buffer(received), "\r\n\r\n");
	connected.set_value();
	sent.get_future().wait();
	asio::error_code error;
	std::array<char, 64 * 1024> part{};
	while (false == error.operator bool() && received.find("the last one") == std::string::npos)
	{
		received.append(part.data(), client.read_some(asio::buffer(part), error));
	}
	CHECK(received.size() < text->size() * count / 2);
	CHECK(error.operator bool() != droppable);
}

TEST_CASE("mp_server: the address is told by a proxy on this machine only")
{
	auto const addressAt{[](std::string const &server) {
		TestServer parts; // for the accounts only
		std::mutex mutex;
		std::string logged;
		Log const log{[&mutex, &logged](std::string_view const line) {
			std::scoped_lock const lock{mutex};
			logged += line;
		}};
		WebSocketServer sockets{{"0.0.0.0", 0, true, log}};
		GameServer game{{parts.store, sockets.Out(), sockets.Hashing(), WebSocketServer::Now, log}};
		RunningServer const running{sockets, game};
		asio::io_context context;
		asio::ip::tcp::socket client{context};
		client.connect({asio::ip::make_address(server), sockets.Port()});
		asio::write(client, asio::buffer(std::string{"GET / HTTP/1.1\r\nHost: x\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Version: 13\r\n"
		                                             "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nX-Forwarded-For: 203.0.113.9\r\n\r\n"}));
		auto const text{Json{{"type", "auth"}, {"protocol", protocolVersion}, {"login", "Jan"}, {"password", "zle-haslo"}, {"scenery", "td.scn"}}.dump()};
		asio::write(client, asio::buffer(std::string{"\x81\xfe", 2} + static_cast<char>(text.size() / 256) + static_cast<char>(text.size() % 256) + std::string(4, '\0') + text));
		std::string received;
		asio::error_code error;
		asio::read(client, asio::dynamic_buffer(received), error);
		std::scoped_lock const lock{mutex};
		return logged;
	}};
	CHECK(addressAt("127.0.0.1").find("from 203.0.113.9") != std::string::npos);
	// through an address of this machine in its network, as a player there would come
	asio::io_context context;
	asio::ip::udp::socket probe{context};
	asio::error_code error;
	probe.connect({asio::ip::make_address("192.0.2.1"), 9}, error); // sends nothing, only picks the interface
	if (auto const own{probe.local_endpoint(error)}; false == static_cast<bool>(error) && false == own.address().is_loopback())
	{
		CHECK(addressAt(own.address().to_string()).find("203.0.113.9") == std::string::npos);
	}
}

TEST_CASE("mp_server: an address which isn't of this machine")
{
	Log const silent{[](std::string_view) { /* nobody reads it */ }};
	CHECK_THROWS_AS((WebSocketServer{{"example.com", 0, false, silent}}), std::runtime_error);
	CHECK_THROWS_AS((WebSocketServer{{"203.0.113.7", 0, false, silent}}), std::runtime_error);
	WebSocketServer const first{{"127.0.0.1", 0, false, silent}};
	CHECK_THROWS_AS((WebSocketServer{{"127.0.0.1", first.Port(), false, silent}}), std::runtime_error);
}

TEST_CASE("mp_admin: the panel makes the first administrator, an account, and sees what became of its requests")
{
	TestServer parts{false}; // for the accounts only
	WebSocketServer sockets{{"127.0.0.1", 0, false, [](std::string_view) { /* nobody reads it */ }}};
	GameServer game{{parts.store, sockets.Out(), sockets.Hashing(), WebSocketServer::Now, [](std::string_view) { /* nobody reads it */ }}};
	RunningServer const running{sockets, game};

	AdminClient panel;
	auto const waitFor{[&panel](auto const &happened) {
		auto const until{std::chrono::steady_clock::now() + std::chrono::seconds(20)};
		while (std::chrono::steady_clock::now() < until)
		{
			panel.Update(0.005);
			if (happened())
			{
				return true;
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(5));
		}
		return false;
	}};
	auto const isOffline{[&panel]() { return panel.Current() == AdminClient::State::offline; }};
	auto const isOnline{[&panel]() { return panel.Current() == AdminClient::State::online; }};
	AdminClient::Server const server{"127.0.0.1", sockets.Port(), false};

	panel.SetUp(server, "00000000000000000000", "Szef", adminPhrase);
	CHECK(waitFor(isOffline));
	CHECK(panel.Code() == "bad_setup_code");

	panel.SetUp(server, game.SetupCode(), "Szef", adminPhrase);
	CHECK(waitFor(isOnline));
	CHECK(waitFor([&panel]() { return panel.Accounts().size() == 3 && panel.Admins().size() == 1 && panel.Status().accounts == 3; }));
	CHECK(panel.Admins().front().id == panel.OwnId());

	std::optional<AdminOutcome> outcome;
	auto const answered{[&panel, &outcome]() {
		outcome = panel.TakeOutcome();
		return outcome.has_value();
	}};
	panel.Do("account_create", {{"login", "Ola"}, {"password", playerPhrase}, {"dispatcher", true}});
	REQUIRE(waitFor(answered));
	CHECK(outcome->code.empty());
	CHECK(waitFor([&panel]() { return panel.Accounts().size() == 4; }));
	CHECK(panel.Accounts().back().dispatcher);
	panel.Do("kick", {{"id", "nobody"}});
	REQUIRE(waitFor(answered));
	CHECK(outcome->what == "kick");
	CHECK(outcome->code == "not_found");

	panel.LogOut();
	CHECK(panel.Accounts().empty());
	panel.LogIn(server, "Szef", "zle-haslo-zle-haslo");
	CHECK(waitFor(isOffline));
	CHECK(panel.Code() == "bad_credentials");
	panel.LogIn(server, "Szef", adminPhrase);
	CHECK(waitFor(isOnline));
	sockets.Stop();
	CHECK(waitFor(isOffline));
	CHECK(panel.Code() == "server_stopping");
}
