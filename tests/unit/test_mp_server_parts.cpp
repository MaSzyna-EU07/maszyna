/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the parts of the server of the multiplayer sessions: the passwords, the accounts, the limits, the frames and the messages

#include "stdafx.h"
#include "doctest.h"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <filesystem>
#include <format>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <vector>

#include "application/phonecrypto.h"
#include "network/mp_json.h"
#include "network/mp_options.h"
#include "network/server/accountstore.h"
#include "network/server/clientmessage.h"
#include "network/server/credentials.h"
#include "network/server/logwriter.h"
#include "network/server/movementguard.h"
#include "network/server/scrypt.h"
#include "network/server/serverlimits.h"
#include "network/server/websocketframes.h"

using namespace network;
using namespace network::mp_server;

namespace
{

std::string hex(Digest const &digest)
{
	return phone_crypto::Hex(std::string{digest.begin(), digest.end()});
}

// a folder of the test, gone with it
struct TestFolder
{
	std::filesystem::path path{std::filesystem::temp_directory_path() / ("eu07_mp_test_" + NewId())};
	TestFolder() = default;
	TestFolder(TestFolder const &) = delete;
	TestFolder &operator=(TestFolder const &) = delete;
	~TestFolder()
	{
		std::error_code ignored;
		std::filesystem::remove_all(path, ignored);
	}
};

std::string masked(std::string head, std::string payload)
{
	// the length of a client's frame carries the bit of the mask
	head[1] = static_cast<char>(head[1] | '\x80');
	std::string const mask{"\x11\x22\x33\x44"};
	for (std::size_t i = 0; i < payload.size(); ++i)
	{
		payload[i] = static_cast<char>(payload[i] ^ mask[i % 4]);
	}
	return head + mask + payload;
}

RemoteVehicleState at(std::string const &name, double const x, double const speed)
{
	RemoteVehicleState state;
	state.name = name;
	state.pos = {x, 0.0, 0.0};
	state.vel = speed;
	return state;
}

std::vector<RemoteVehicleDescription> const oneLoco{{"loco", "pkp", "", "eu07", false, 16.0}};

} // namespace

TEST_CASE("mp_server: SHA-256, HMAC and scrypt give the values of their standards")
{
	CHECK(hex(Sha256("")) == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
	CHECK(hex(Sha256("abc")) == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
	CHECK(hex(Sha256("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq")) == "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
	// RFC 4231, cases 2 and 6
	CHECK(hex(HmacSha256("Jefe", "what do ya want for nothing?")) == "5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843");
	CHECK(hex(HmacSha256(std::string(131, '\xaa'), "Test Using Larger Than Block-Size Key - Hash Key First")) == "60e431591ee0b67f0d8a26aacbf5b77f8e0bc6213728c5140546040f0ee37f54");
	// RFC 7914, 11 and 12
	CHECK(phone_crypto::Hex(Pbkdf2("passwd", "salt", 1, 64)) ==
	      "55ac046e56e3089fec1691c22544b605f94185216dde0465e68b9d57c20dacbc49ca9cccf179b645991664b39d77ef317c71b845b1e30bd509112041d3a19783");
	CHECK(phone_crypto::Hex(Scrypt("", "", {16, 1, 1}, 64)) ==
	      "77d6576238657b203b19ca42c18a0497f16b4844e3074ae8dfdffa3fede21442fcd0069ded0948f8326a753a0fc81f17e8d3e0fb2e0d3628cf35e20c38d18906");
	CHECK(phone_crypto::Hex(Scrypt("password", "NaCl", {1024, 8, 16}, 64)) ==
	      "fdbabe1c9d3472007856e7190d01e9fe7c6ad7cbc8237830e77376634b3731622eaf30d92e22a3886ff109279d9830dac727afb94a83ee6d8360cbdfa2cc0640");
}

TEST_CASE("mp_server: a password is checked against the hashes of now and of the server before")
{
	auto const hash{HashPassword("tajne haslo 1")};
	CHECK(hash.starts_with("scrypt:16384:8:5:"));
	CHECK(IsPasswordHash(hash));
	CHECK(VerifyPassword("tajne haslo 1", hash));
	CHECK_FALSE(VerifyPassword("tajne haslo 2", hash));
	// made by the scryptSync() of Node.js, N = 16384, r = 8, p = 1
	std::string const old{"000102030405060708090a0b0c0d0e0f:e1b00320a3da4014bde5710a01f0a193e5be4827d3827eb50cddd9af3ff1e4def65e1924e32e44d52fbc4c91c17a79f172715641e2d2496edf155d3ff11169fb"};
	CHECK(VerifyPassword("dyspozytor-2024", old));
	CHECK_FALSE(VerifyPassword("dyspozytor-2025", old));
	for (auto const *const wrong : {"", ":", "aa:bb", "scrypt:16384:8:5:aa:bb", "scrypt:1000000000:8:5:aa:bb", "scrypt:16383:8:1:aa:bb"})
	{
		CHECK_FALSE(IsPasswordHash(wrong));
		CHECK_FALSE(VerifyPassword("", wrong));
	}
}

TEST_CASE("mp_server: the rules of the logins and the passwords")
{
	CHECK(CheckPlayerLogin("Jan Kowalski_1.2-3").empty());
	CHECK(CheckPlayerLogin("Żółw").empty());
	CHECK(CheckPlayerLogin("ab") == "login_length");
	CHECK(CheckPlayerLogin("abc").empty());
	CHECK(CheckPlayerLogin(std::string(65, 'a')) == "login_length");
	CHECK(CheckPlayerLogin("jan ") == "login_letters");
	CHECK(CheckPlayerLogin("ja<n") == "login_letters");
	CHECK(CheckPlayerLogin("Иван") == "login_letters");
	CHECK(CheckPlayerLogin("Serwer") == "login_reserved");
	CHECK(CheckPlayerLogin("adm1n") == "login_reserved");
	CHECK(CheckPlayerLogin("Dyżurny Ruchu") == "login_reserved");
	CHECK(LoginKey(" ŻÓŁW ") == LoginKey("żółw"));
	CHECK(LoginKey("ŽÝ") == LoginKey("žý"));
	CHECK(LoginLook("Żó_łw 1O") == LoginLook("zolw-l0"));
	CHECK(LoginLook("jan") != LoginLook("jon"));

	CHECK(CheckPassword("krótkie", "jan", 8) == "password_length");
	CHECK(CheckPassword("aaaabbbb", "jan", 8) == "password_simple");
	CHECK(CheckPassword("Kowalski2024", "kowalski", 8) == "password_simple");
	CHECK(CheckPassword("semafor-S1/2", "jan", 12).empty());
	CHECK(CheckEmail("").empty());
	CHECK(CheckEmail("jan@example.com").empty());
	CHECK(CheckEmail("jan@example") == "email");
	CHECK(CheckEmail("a@b@example.com") == "email");
}

TEST_CASE("mp_server: the accounts are kept in the files and a damaged file isn't written over")
{
	TestFolder const folder;
	auto const hash{"000102030405060708090a0b0c0d0e0f:" + std::string(128, 'a')};
	{
		AccountStore store{folder.path};
		CHECK(store.Accounts().empty());
		store.Save(Account{"1", "jan@example.com", "Jan", hash, "2026", true, true});
		store.Save(Account{"2", "", "Ewa", hash, "2026", false, false});
		store.Save(Admin{"3", "Szef", hash, "2026"});
		store.RemoveAccount("2");
		CHECK(store.CheckAccount(Account{"9", "", "JAN", hash, "", false, false}) == "login_taken");
		CHECK(store.CheckAccount(Account{"9", "JAN@example.com", "Ola", hash, "", false, false}) == "email_taken");
		CHECK(store.CheckAccount(*store.FindAccount("1")).empty());
		CHECK(store.CheckAdmin("szef") == "login_taken");
	}
	{
		AccountStore const store{folder.path};
		REQUIRE(store.Accounts().size() == 1);
		CHECK(store.FindLogin("jan")->muted);
		CHECK(store.FindLogin("jan")->dispatcher);
		CHECK(store.FindAdminLogin("SZEF")->id == "3");
	}
	std::ofstream{folder.path / "accounts.json"} << "[{\"id\":";
	CHECK_THROWS_AS(AccountStore{folder.path}, std::runtime_error);
	std::ofstream{folder.path / "accounts.json"} << R"([{"id":"1","login":"Jan"}])";
	CHECK_THROWS_AS(AccountStore{folder.path}, std::runtime_error);
}

TEST_CASE("mp_server: a change which can't be written isn't made")
{
	TestFolder const folder;
	AccountStore store{folder.path};
	// a folder in the place of the temporary file: also the user root can't write it
	std::filesystem::create_directories(folder.path / "accounts.json.tmp");
	CHECK_THROWS_AS(store.Save(Account{"1", "", "Jan", "", "", false, false}), std::runtime_error);
	CHECK(store.Accounts().empty());
}

TEST_CASE("mp_server: the wrong passwords make the logins wait, and nobody else")
{
	LoginGuard guard;
	double now{100.0};
	for (int i = 0; i < 4; ++i)
	{
		CHECK_FALSE(guard.Begin("jan", "1.1.1.1", now).has_value());
	}
	auto const wait{guard.Begin("Jan", "1.1.1.1", now)};
	REQUIRE(wait.has_value());
	CHECK(wait->code == "account_locked");
	CHECK(wait->seconds <= 60.0);
	// from another address the same account isn't held up yet
	CHECK_FALSE(guard.Begin("jan", "2.2.2.2", now).has_value());
	guard.Succeeded("jan", "2.2.2.2", now);
	now += wait->seconds + 0.1;
	CHECK_FALSE(guard.Begin("jan", "1.1.1.1", now).has_value());

	// guesses from many addresses hold up the unknown ones only
	for (int i = 0; i < 40; ++i)
	{
		static_cast<void>(guard.Begin("jan", "9.0.0." + std::to_string(i), now));
	}
	CHECK(guard.Begin("jan", "3.3.3.3", now).has_value());
	CHECK_FALSE(guard.Begin("jan", "2.2.2.2", now).has_value());

	// one address can't try the accounts one by one
	LoginGuard other;
	for (int i = 0; i < 30; ++i)
	{
		CHECK_FALSE(other.Begin("gracz" + std::to_string(i), "1.1.1.1", now).has_value());
	}
	CHECK(other.Begin("ktos", "1.1.1.1", now)->code == "too_many_attempts");
	CHECK_FALSE(other.Begin("ktos", "1.1.1.1", now + 61.0).has_value());
}

TEST_CASE("mp_server: an address is counted whole, an IPv6 one by its network")
{
	CHECK(AddressKey("10.0.0.1") == "10.0.0.1");
	CHECK(AddressKey("::ffff:10.0.0.1") == "10.0.0.1");
	CHECK(AddressKey("2001:db8:1:2:3:4:5:6") == AddressKey("2001:db8:1:2:ffff::1"));
	CHECK(AddressKey("2001:db8:1:2::1") != AddressKey("2001:db8:1:3::1"));
	CHECK(AddressKey("2001:db8::1") == AddressKey("2001:db8:0:0:5::"));
}

TEST_CASE("mp_server: a lost connection is made again with its token, once the account has one")
{
	LoginTokens tokens;
	auto const token{tokens.Issue("1", 0.0)};
	CHECK(tokens.Use("1", token, 10.0));
	CHECK_FALSE(tokens.Use("2", token, 10.0));
	CHECK_FALSE(tokens.Use("1", token + "0", 10.0));
	CHECK_FALSE(tokens.Use("1", "", 10.0));
	auto const next{tokens.Issue("1", 10.0)};
	CHECK(tokens.Use("1", token, 11.0));
	tokens.Confirm("1");
	CHECK_FALSE(tokens.Use("1", token, 11.0));
	CHECK_FALSE(tokens.Use("1", next, 10.0 + tokenSeconds + 1.0));
	tokens.Extend("1", 1000.0);
	CHECK(tokens.Use("1", next, 1001.0));
	tokens.Forget("1");
	CHECK_FALSE(tokens.Use("1", next, 1001.0));
}

TEST_CASE("mp_server: an account shows only so many new vehicles in a time")
{
	VehicleLoads loads;
	std::vector<RemoteVehicleDescription> consist;
	for (int i = 0; i < 64; ++i)
	{
		consist.emplace_back("w" + std::to_string(i), "pkp", "skin" + std::to_string(i), "wagon", false, 14.0);
	}
	auto const variant{[&consist](std::string const &skin) {
		auto other{consist};
		for (auto &vehicle : other)
		{
			vehicle.skin += skin;
		}
		return other;
	}};
	for (auto const *const skin : {"a", "b", "c", "d"})
	{
		CHECK(loads.Take("1", variant(skin), 0.0) == 0.0);
	}
	CHECK(loads.Take("1", variant("e"), 0.0) > 0.0);
	CHECK(loads.Take("1", variant("a"), 0.0) == 0.0); // shown already
	CHECK(loads.Take("2", variant("e"), 0.0) == 0.0);
	CHECK(loads.Take("1", variant("e"), 600.0) == 0.0);
}

TEST_CASE("mp_server: the movement of a train")
{
	using enum MovementGuard::Verdict;
	MovementGuard guard;
	guard.SetConsist(oneLoco, 0.0);

	SUBCASE("one which goes as fast as it says passes")
	{
		for (int i = 0; i < 200; ++i)
		{
			double const now{0.05 * i};
			CHECK(guard.Check(std::vector{at("loco", now * 100.0 / 3.6, 100.0)}, now) == good);
		}
	}
	SUBCASE("a jump is refused, then taken as a new place, and the fourth one ends the session")
	{
		double now{1.0};
		CHECK(guard.Check(std::vector{at("loco", 0.0, 0.0)}, now) == good);
		for (int jump = 1; jump <= 3; ++jump)
		{
			auto const there{std::vector{at("loco", 5000.0 * jump, 0.0)}};
			CHECK(guard.Check(there, now += 1.0) == refused);
			CHECK(guard.Check(there, now += 1.0) == refused);
			CHECK(guard.Check(there, now += 1.5) == good);
		}
		CHECK(guard.Check(std::vector{at("loco", 0.0, 0.0)}, now += 1.0) == banned);
	}
	SUBCASE("letting go of the train doesn't let it jump")
	{
		CHECK(guard.Check(std::vector{at("loco", 0.0, 0.0)}, 1.0) == good);
		guard.SetConsist({}, 2.0);
		guard.SetConsist(oneLoco, 3.0);
		CHECK(guard.Check(std::vector{at("loco", 9000.0, 0.0)}, 3.1) == refused);
	}
	SUBCASE("a train comes back after its player was away, as far as it could have gone")
	{
		CHECK(guard.Check(std::vector{at("loco", 0.0, 0.0)}, 1.0) == good);
		guard.SetConsist({}, 2.0);
		guard.SetConsist(oneLoco, 62.0);
		CHECK(guard.Check(std::vector{at("loco", 900.0, 60.0)}, 62.1) == good);
	}
	SUBCASE("the states of a stall come at once")
	{
		CHECK(guard.Check(std::vector{at("loco", 0.0, 100.0)}, 0.0) == good);
		CHECK(guard.Check(std::vector{at("loco", 30.0 * 100.0 / 3.6, 100.0)}, 30.0) == good);
	}
	SUBCASE("vehicles which aren't of one train")
	{
		std::vector<RemoteVehicleDescription> const two{{"loco", "pkp", "", "eu07", false, 16.0}, {"wagon", "pkp", "", "a", false, 20.0}};
		guard.SetConsist(two, 0.0);
		CHECK(guard.Check(std::vector{at("loco", 0.0, 0.0), at("wagon", 18.0, 0.0)}, 1.0) == good);
		CHECK(guard.Check(std::vector{at("loco", 0.0, 0.0), at("wagon", 90.0, 0.0)}, 1.1) == refused);
	}
	SUBCASE("a vehicle the player was refused holds the others of the train apart")
	{
		std::vector<RemoteVehicleDescription> const train{{"loco", "pkp", "", "eu07", false, 16.0}, {"taken", "pkp", "", "a", false, 40.0}, {"wagon", "pkp", "", "a", false, 20.0}};
		std::vector<RemoteVehicleDescription> const own{train[0], train[2]};
		guard.SetConsist(own, 0.0, train);
		for (int i = 0; i < 100; ++i)
		{
			CHECK(guard.Check(std::vector{at("loco", 0.0, 0.0), at("wagon", 58.0, 0.0)}, 0.5 * i) == good);
		}
		CHECK(guard.Check(std::vector{at("loco", 0.0, 0.0), at("wagon", 140.0, 0.0)}, 51.0) == refused);
	}
	SUBCASE("only the vehicles of the player count")
	{
		CHECK(guard.Own({at("loco", 0.0, 0.0), at("other", 0.0, 0.0)}).size() == 1);
	}
}

TEST_CASE("mp_server: vehicles which aren't there don't hold those of a train far apart")
{
	std::string vehicles{R"({"name":"first","basedir":"pkp","typename":"eu07","length":200})"};
	for (int i = 0; i < 62; ++i)
	{
		vehicles += R"(,{"name":"x","basedir":"../x","typename":"x","length":200})";
	}
	vehicles += R"(,{"name":"last","basedir":"pkp","typename":"eu07","length":200})";
	auto const consist{ParseClientMessage(std::format(R"({{"type":"consist","vehicles":[{}]}})", vehicles))};
	REQUIRE(consist.has_value());
	REQUIRE(consist->consist.size() == 2);
	using enum MovementGuard::Verdict;
	MovementGuard guard;
	guard.SetConsist(consist->consist, 0.0, consist->consistRest.train);
	CHECK(guard.Check(std::vector{at("first", 0.0, 0.0), at("last", 400.0, 0.0)}, 1.0) == good);
	CHECK(guard.Check(std::vector{at("first", 0.0, 0.0), at("last", 450.0, 0.0)}, 1.1) == refused);
}

TEST_CASE("mp_server: a console which has stopped doesn't stop the server")
{
	struct Console
	{
		std::mutex mutex;
		std::condition_variable changed;
		bool stands{true};
		std::vector<std::string> lines;
	};
	auto const console{std::make_shared<Console>()};
	LogWriter writer{[console](std::string const &line) {
		std::unique_lock lock{console->mutex};
		console->changed.wait(lock, [&console]() { return false == console->stands; });
		console->lines.push_back(line);
	}};
	for (std::size_t i = 0; i < LogWriter::linesKept + 100; ++i)
	{
		writer.Write(std::format("{}", i));
	}
	CHECK_FALSE(writer.Finish(std::chrono::milliseconds(20)));
	{
		std::scoped_lock const lock{console->mutex};
		console->stands = false;
		console->changed.notify_all();
	}
	REQUIRE(writer.Finish(std::chrono::seconds(10)));
	std::scoped_lock const lock{console->mutex};
	CHECK(console->lines.front() == "0");
	CHECK(console->lines.size() <= LogWriter::linesKept + 2);
	CHECK(std::ranges::any_of(console->lines, [](std::string const &line) { return line.find("left out") != std::string::npos; }));
}

TEST_CASE("mp_server: the request for a WebSocket")
{
	std::string const good{"GET / HTTP/1.1\r\nHost: x:1\r\nUpgrade: WebSocket\r\nConnection: keep-alive, Upgrade\r\nSec-WebSocket-Version: 13\r\n"
	                       "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nX-Forwarded-For: 6.6.6.6, 10.0.0.7\r\n"};
	auto const upgrade{ReadUpgrade(good + "\r\n")};
	CHECK(upgrade.status == 101);
	CHECK(upgrade.forwardedFor == "10.0.0.7");
	CHECK(UpgradeAnswer(upgrade).find("Sec-WebSocket-Accept: s3pPLMBiTxaQ9kYGzzhZRbK+xOo=\r\n") != std::string::npos);
	CHECK(ReadUpgrade(good + "Origin: https://example.com\r\n\r\n").status == 403);
	CHECK(ReadUpgrade("GET / HTTP/1.1\r\nHost: x\r\n\r\n").status == 426);
	CHECK(ReadUpgrade("POST / HTTP/1.1\r\nHost: x\r\n\r\n").status == 400);
	CHECK(ReadUpgrade("\r\n\r\n").status == 400);
}

TEST_CASE("mp_server: the frames of a client")
{
	FrameReader reader;
	std::string const text(70'000, 'x');
	auto const bytes{masked(FrameHead(Opcode::text, 5), "hello") + masked(FrameHead(Opcode::text, 300), std::string(300, 'y')) + masked(FrameHead(Opcode::text, text.size()), text) +
	                 masked(FrameHead(Opcode::ping, 2), "hi")};
	std::vector<FrameReader::Input> inputs;
	for (std::size_t i = 0; i < bytes.size(); i += 7)
	{
		for (auto &input : reader.Read(std::string_view{bytes}.substr(i, 7)))
		{
			inputs.push_back(std::move(input));
		}
	}
	REQUIRE(inputs.size() == 4);
	CHECK(inputs[0].text == "hello");
	CHECK(inputs[1].text == std::string(300, 'y'));
	CHECK(inputs[2].text == text);
	CHECK(inputs[3].opcode == Opcode::ping);
	CHECK_FALSE(reader.Error().has_value());

	SUBCASE("a message in pieces, with a ping between them")
	{
		auto first{masked(FrameHead(Opcode::text, 2), "ab")};
		first[0] = 0x01;
		auto const found{reader.Read(first + masked(FrameHead(Opcode::ping, 0), "") + masked(FrameHead(Opcode::goesOn, 2), "cd"))};
		REQUIRE(found.size() == 2);
		CHECK(found[1].text == "abcd");
	}
	SUBCASE("what breaks the protocol")
	{
		std::string const unmasked{FrameHead(Opcode::text, 2) + "ab"};
		CHECK(reader.Read(unmasked).empty());
		CHECK(reader.Error() == 1002);
		CHECK(reader.Read(masked(FrameHead(Opcode::text, 2), "ab")).empty());
	}
	SUBCASE("too long, before its bytes come")
	{
		static_cast<void>(reader.Read(masked(FrameHead(Opcode::text, messageBytes + 1), "")));
		CHECK(reader.Error() == 1009);
	}
	SUBCASE("a binary message, a piece of nothing, a long ping")
	{
		static_cast<void>(reader.Read(masked(FrameHead(Opcode::binary, 1), "a")));
		CHECK(reader.Error() == 1003);
		FrameReader second;
		static_cast<void>(second.Read(masked(FrameHead(Opcode::goesOn, 1), "a")));
		CHECK(second.Error() == 1002);
		FrameReader third;
		static_cast<void>(third.Read(masked(FrameHead(Opcode::ping, 126), std::string(126, 'a'))));
		CHECK(third.Error() == 1002);
	}
}

TEST_CASE("mp_server: the messages of a game are read with their limits")
{
	CHECK_FALSE(ParseClientMessage("[]").has_value());
	CHECK_FALSE(ParseClientMessage("{\"type\":\"nic\"}").has_value());
	CHECK_FALSE(ParseClientMessage("{\"type\":5}").has_value());
	CHECK_FALSE(ParseClientMessage(std::string(100'000, '[')).has_value());
	CHECK_FALSE(ParseClientMessage(R"({"type":"dispatcher_event","event":"a%b"})").has_value());
	CHECK_FALSE(ParseClientMessage(R"({"type":"dispatcher_light","model":"s","index":8,"level":1})").has_value());
	CHECK_FALSE(ParseClientMessage(R"({"type":"radio_msg","sound":"../a.wav","pos":[0,0,0]})").has_value());
	CHECK_FALSE(ParseClientMessage(R"({"type":"radio_stop","pos":[0,0,1e9]})").has_value());
	CHECK(ParseClientMessage(R"({"type":"track_map_chunk","total":2,"chunk":1,"segments":[[1,2,3,4],[1,2],"x",[1,2,3,1e300]]})")->segments.size() == 1);

	auto const consist{ParseClientMessage(R"({"type":"consist","vehicles":[
		{"name":"a","basedir":"pkp","typename":"eu07"},
		{"name":"a","basedir":"pkp","typename":"eu07"},
		{"name":"","basedir":"pkp","typename":"eu08"},
		{"name":"b","basedir":"../pkp","typename":"eu07"}]})")};
	REQUIRE(consist.has_value());
	CHECK(consist->consist.size() == 1);
	CHECK(consist->consistRest.refused == std::vector<std::string>{"a", "eu08", "b"});
	CHECK(consist->consistRest.train.size() == 4);

	CHECK(RoomName("Sceneries\\TD.scn") == "td.scn");
	CHECK(RoomName("td.scn") == "td.scn");
	CHECK(RoomName("..").empty());
	CHECK(RoomName("").empty());
}

TEST_CASE("mp_json: what is written of a consist and its states is read back")
{
	RemoteVehicleState state{at("lok \u017b", 12.345, -40.5)};
	state.track = "tor_1";
	state.axles = {{"tor_1", 1, 12.5, 1.0}, {"tor_1", 1, 2.5, -1.0}};
	state.pantFront = true;
	state.brVent = true;
	state.lightsFront = 21;
	state.cabActive = -1;
	state.doorLeft = 0.5F;
	auto const states{wire::ReadStates(wire::StatesJson(std::vector{state}))};
	REQUIRE(states.size() == 1);
	CHECK(states[0].name == state.name);
	CHECK(states[0].axles == state.axles);
	CHECK(states[0].vel == state.vel);
	CHECK(states[0].pos == state.pos);
	CHECK(states[0].pantFront);
	CHECK(states[0].brVent);
	CHECK_FALSE(states[0].pantRear);
	CHECK(states[0].lightsFront == 21);
	CHECK(states[0].cabActive == -1);
	CHECK(states[0].doorLeft == 0.5F);
	CHECK(wire::ReadConsist(wire::ConsistJson(oneLoco)) == oneLoco);
	// a vehicle turned to nowhere isn't put facing north
	auto broken = wire::StatesJson(std::vector{state});
	broken[0]["front"] = {0.0, 0.0, 0.0};
	CHECK(wire::ReadStates(broken).empty());
}

TEST_CASE("mp_options: the command line of the server and of the client")
{
	using Arguments = std::vector<std::string>;
	CHECK(WantsServer(Arguments{"--host", "127.0.0.1"}));
	CHECK_FALSE(WantsServer(Arguments{"--ip", "127.0.0.1"}));

	auto const server{ParseServerOptions(Arguments{"--host", "0.0.0.0", "--port", "5000", "--data", "x", "--player-collisions"})};
	REQUIRE(server.options.has_value());
	CHECK(server.options->interfaceAddress == "0.0.0.0");
	CHECK(server.options->port == 5000);
	CHECK(server.options->playerCollisions);
	CHECK_FALSE(server.options->behindProxy);
	CHECK(ParseServerOptions(Arguments{"--host", "127.0.0.1"}).options->port == defaultPort);
	for (auto const &wrong : {Arguments{"--host"}, Arguments{"--host", "--port"}, Arguments{"--host", "::", "--port", "70000"}, Arguments{"--host", "::", "--port", "80x"},
	                          Arguments{"--host", "::", "--port", "0"}, Arguments{"--host", "::", "--login", "jan"}, Arguments{"--host", "::", "--ip", "::1"}})
	{
		auto const parsed{ParseServerOptions(wrong)};
		CHECK_FALSE(parsed.options.has_value());
		CHECK_FALSE(parsed.error.empty());
	}

	auto const client{ParseClientOptions(Arguments{"-s", "td.scn", "--ip", "127.0.0.1", "--port", "5000", "--admin"})};
	REQUIRE(client.options.has_value());
	CHECK(client.options->server.host == "127.0.0.1");
	CHECK(client.options->port == 5000);
	CHECK(client.options->admin);
	CHECK(ParseClientOptions(Arguments{"--ip", "wss://example.com:443"}).options->port == 443);
	// a server in the local network or a VPN, without a certificate; an address which asks for one keeps it
	CHECK_FALSE(network::IsEncrypted(ParseClientOptions(Arguments{"--insecure-ws", "--ip", "192.168.0.10"}).options->server));
	CHECK(network::IsEncrypted(ParseClientOptions(Arguments{"--ip", "192.168.0.10"}).options->server));
	CHECK(network::IsEncrypted(ParseClientOptions(Arguments{"--ip", "wss://example.com", "--insecure-ws"}).options->server));
	auto const none{ParseClientOptions(Arguments{"-s", "td.scn"})};
	CHECK_FALSE(none.options.has_value());
	CHECK(none.error.empty());
	for (auto const &wrong : {Arguments{"--login", "jan"}, Arguments{"--port", "1"}, Arguments{"--admin"}, Arguments{"--ip"}, Arguments{"--ip", ""},
	                          Arguments{"--ip", "127.0.0.1:1", "--port", "2"}, Arguments{"--ip", "::1", "--port", "-1"}})
	{
		auto const parsed{ParseClientOptions(wrong)};
		CHECK_FALSE(parsed.options.has_value());
		CHECK_FALSE(parsed.error.empty());
	}
	CHECK(ClientOptionValues("--ip") == 1);
	CHECK(ClientOptionValues("--admin") == 0);
	CHECK_FALSE(ClientOptionValues("-s").has_value());
}
