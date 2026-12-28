#include "stdafx.h"
#include "doctest.h"
#include <nlohmann/json.hpp>
#include <cmath>
#include <limits>
#include <string>
#include "network/mp_limits.h"
#include "network/mp_protocol.h"
#include "network/mp_websocket.h"

TEST_CASE("mp_protocol: ensure_utf8 produces json-safe UTF-8")
{
	CHECK(network::ensure_utf8("Zażółć gęślą jaźń") == "Zażółć gęślą jaźń");
	std::string const raw_invalid = "Maszynista_\xB3\xBF\xFF";
	std::string const clean = network::ensure_utf8(raw_invalid);
	CHECK(!clean.empty());
	nlohmann::json j{{"login", clean}};
	CHECK_NOTHROW(j.dump());
}

TEST_CASE("mp_protocol: is_safe_relative_path validates paths")
{
	CHECK(network::is_safe_relative_path("pkp/eu07"));
	CHECK(network::is_safe_relative_path("radio/zapowiedz.wav"));
	CHECK_FALSE(network::is_safe_relative_path(""));
	CHECK_FALSE(network::is_safe_relative_path("/etc/passwd"));
	CHECK_FALSE(network::is_safe_relative_path("\\windows\\system32"));
	CHECK_FALSE(network::is_safe_relative_path("C:\\maszyna\\dynamic"));
	CHECK_FALSE(network::is_safe_relative_path("../secret"));
	CHECK_FALSE(network::is_safe_relative_path("pkp/../../secret"));
	CHECK_FALSE(network::is_safe_relative_path("pkp//eu07"));
	// ':' anywhere (a drive, an alternate data stream) and the device names of Windows, with an extension or without
	CHECK_FALSE(network::is_safe_relative_path("pkp/eu07:stream"));
	CHECK_FALSE(network::is_safe_relative_path("CON"));
	CHECK_FALSE(network::is_safe_relative_path("pkp/nul.txt"));
	CHECK_FALSE(network::is_safe_relative_path("com1"));
	CHECK_FALSE(network::is_safe_relative_path("radio/LPT9.wav"));
	CHECK(network::is_safe_relative_path("pkp/console"));
	CHECK(network::is_safe_relative_path("com10/eu07"));
	CHECK_FALSE(network::is_safe_relative_path("pkp/com0"));
}

TEST_CASE("mp_protocol: orthonormalize_basis handles degenerate and valid axes")
{
	glm::dvec3 f(0.0, 0.0, 2.0);
	glm::dvec3 u(0.0, 1.0, 0.5);
	glm::dvec3 l(0.0, 0.0, 0.0);
	CHECK(network::orthonormalize_basis(f, u, l));
	CHECK(glm::length(f) == doctest::Approx(1.0));
	CHECK(glm::length(u) == doctest::Approx(1.0));
	CHECK(glm::length(l) == doctest::Approx(1.0));
	CHECK(glm::dot(f, u) == doctest::Approx(0.0).epsilon(1e-9));
	CHECK(glm::dot(f, l) == doctest::Approx(0.0).epsilon(1e-9));

	// Parallel axes recover cleanly without NaN
	glm::dvec3 pf(1.0, 0.0, 0.0);
	glm::dvec3 pu(1.0, 0.0, 0.0);
	glm::dvec3 pl(0.0, 0.0, 0.0);
	CHECK(network::orthonormalize_basis(pf, pu, pl));
	CHECK(network::is_finite_vec3(pf));
	CHECK(network::is_finite_vec3(pu));
	CHECK(network::is_finite_vec3(pl));

	// Non-finite axes are rejected
	glm::dvec3 nf(std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0);
	glm::dvec3 nu(0.0, 1.0, 0.0);
	glm::dvec3 nl(1.0, 0.0, 0.0);
	CHECK_FALSE(network::orthonormalize_basis(nf, nu, nl));
}

TEST_CASE("mp_protocol: extrapolate_position respects signed velocity")
{
	glm::dvec3 const pos(0.0, 0.0, 0.0);
	glm::dvec3 const front(0.0, 0.0, 1.0);

	glm::dvec3 const fwd = network::extrapolate_position(pos, front, 36.0, 1.0);
	CHECK(fwd.z == doctest::Approx(10.0));

	glm::dvec3 const rev = network::extrapolate_position(pos, front, -36.0, 1.0);
	CHECK(rev.z == doctest::Approx(-10.0));
}

TEST_CASE("mp_protocol: parse_server_message drops malformed and unsafe messages")
{
	CHECK_FALSE(network::parse_server_message("not-json").has_value());
	CHECK_FALSE(network::parse_server_message("{}").has_value());
	CHECK_FALSE(network::parse_server_message(R"({"type":123})").has_value());
	CHECK_FALSE(network::parse_server_message(R"({"type":"dispatcher_light","model":"s1","index":"bad","level":1.0})").has_value());
	CHECK_FALSE(network::parse_server_message(R"({"type":"radio_msg","channel":1,"pos":[0,0,0],"sound":"../../secret.wav"})").has_value());

	auto const ok_state = network::parse_server_message(
	    R"({"type":"player_state","playerId":"p1","vehicles":[{"name":"EU07-1","track":"t10","pos":[1,2,3],"front":[0,0,1],"up":[0,1,0],"left":[1,0,0],"vel":-45.5}]})");
	REQUIRE(ok_state.has_value());
	REQUIRE(ok_state->states.size() == 1);
	CHECK(ok_state->states[0].name == "EU07-1");
	CHECK(ok_state->states[0].track == "t10");
	CHECK(ok_state->states[0].vel == doctest::Approx(-45.5));

	auto const ok_consist = network::parse_server_message(
	    R"({"type":"player_consist","playerId":"p1","vehicles":[{"name":"EU07-1","basedir":"../bad","typename":"eu07"},{"name":"EU07-2","basedir":"pkp/eu07","typename":"eu07"}]})");
	REQUIRE(ok_consist.has_value());
	REQUIRE(ok_consist->consist.size() == 1);
	CHECK(ok_consist->consist[0].name == "EU07-2");

	auto const rejected = network::parse_server_message(
	    R"({"type":"consist_rejected","vehicles":["EU07-1"],"reason":"Taken"})");
	REQUIRE(rejected.has_value());
	REQUIRE(rejected->rejected_vehicles.size() == 1);
	CHECK(rejected->rejected_vehicles[0] == "EU07-1");
	CHECK(rejected->reason == "Taken");
}

TEST_CASE("mp_protocol: a dispatcher's light only of the lights a model has")
{
	CHECK_FALSE(network::parse_server_message(R"({"type":"dispatcher_light","model":"s1","index":-20,"level":1.0})").has_value());
	CHECK_FALSE(network::parse_server_message(R"({"type":"dispatcher_light","model":"s1","index":-1,"level":1.0})").has_value());
	CHECK_FALSE(network::parse_server_message(R"({"type":"dispatcher_light","model":"s1","index":8,"level":1.0})").has_value());
	auto const light = network::parse_server_message(R"({"type":"dispatcher_light","model":"s1","index":7,"level":1e300,"seq":12})");
	REQUIRE(light.has_value());
	CHECK(light->index == 7);
	CHECK(light->level == doctest::Approx(10.0));
	CHECK(light->seq == 12);
}

TEST_CASE("mp_protocol: a dispatcher's event names no activator")
{
	CHECK_FALSE(network::parse_server_message(R"({"type":"dispatcher_event","event":"sw1_plus%EU07-424"})").has_value());
	auto const event = network::parse_server_message(R"({"type":"dispatcher_event","event":"sw1_plus","seq":3})");
	REQUIRE(event.has_value());
	CHECK(event->event_name == "sw1_plus");
	CHECK(event->seq == 3);
	auto const unnumbered = network::parse_server_message(R"({"type":"dispatcher_event","event":"sw1_plus","seq":-4})");
	REQUIRE(unnumbered.has_value());
	CHECK(unnumbered->seq == 0);
}

TEST_CASE("mp_protocol: the axles of a vehicle, both or none")
{
	auto const placed = network::parse_server_message(
	    R"({"type":"player_state","playerId":"p1","vehicles":[{"pos":[1,2,3],"front":[0,0,1],"up":[0,1,0],"left":[1,0,0],)"
	    R"("axles":[{"track":"t1","path":1,"dist":12.5,"dir":-1},{"track":"t0","path":0,"dist":3,"dir":1}]}]})");
	REQUIRE(placed.has_value());
	REQUIRE(placed->states.size() == 1);
	auto const &axles = placed->states[0].axles;
	REQUIRE(axles.size() == 2);
	CHECK(axles[0].track == "t1");
	CHECK(axles[0].path == 1);
	CHECK(axles[0].distance == doctest::Approx(12.5));
	CHECK(axles[0].direction == doctest::Approx(-1.0));
	CHECK(axles[1].track == "t0");

	// malformed: the vehicle stays, without its axles
	for (char const *axles_json : {R"([{"track":"t1","path":0,"dist":1,"dir":1}])",
	                                R"([{"track":"t1","path":8,"dist":1,"dir":1},{"track":"t0","path":0,"dist":1,"dir":1}])",
	                                R"([{"track":"t1","path":0,"dist":-1,"dir":1},{"track":"t0","path":0,"dist":1,"dir":1}])",
	                                R"([{"track":"t1","path":0,"dist":1,"dir":0},{"track":"t0","path":0,"dist":1,"dir":1}])",
	                                R"([{"track":"t1","path":-8,"dist":1,"dir":1},{"track":"t0","path":0,"dist":1,"dir":1}])",
	                                R"([{"path":0,"dist":1,"dir":1},{"track":"t0","path":0,"dist":1,"dir":1}])",
	                                R"([{"track":7,"path":0,"dist":1,"dir":1},{"track":"t0","path":0,"dist":1,"dir":1}])"})
	{
		auto const text = std::string(R"({"type":"player_state","playerId":"p1","vehicles":[{"pos":[1,2,3],"front":[0,0,1],"up":[0,1,0],"left":[1,0,0],"axles":)") +
		                  axles_json + "}]}";
		auto const parsed = network::parse_server_message(text);
		REQUIRE(parsed.has_value());
		REQUIRE(parsed->states.size() == 1);
		CHECK(parsed->states[0].axles.empty());
	}
}

TEST_CASE("mp_protocol: an axle on a track without a name, and one going the other way over a crossing")
{
	auto const placed = network::parse_server_message(
	    R"({"type":"player_state","playerId":"p1","vehicles":[{"pos":[1,2,3],"front":[0,0,1],"up":[0,1,0],"left":[1,0,0],)"
	    R"("axles":[{"track":"","path":-7,"dist":12.5,"dir":-1},{"track":"","path":7,"dist":3,"dir":1}]}]})");
	REQUIRE(placed.has_value());
	REQUIRE(placed->states.size() == 1);
	auto const &axles = placed->states[0].axles;
	REQUIRE(axles.size() == 2);
	CHECK(axles[0].track.empty());
	CHECK(axles[0].path == -7);
	CHECK(axles[1].path == 7);
}

TEST_CASE("mp_protocol: the trains of the players collide only when the server says so")
{
	auto const collide = [](std::string const &field) {
		auto const parsed = network::parse_server_message(R"({"type":"auth_ok","playerId":"p1")" + field + "}");
		REQUIRE(parsed.has_value());
		return parsed->playerCollisions;
	};
	CHECK(collide(R"(,"playerCollisions":true)"));
	CHECK_FALSE(collide(R"(,"playerCollisions":false)"));
	CHECK_FALSE(collide(""));
	CHECK_FALSE(collide(R"(,"playerCollisions":1)"));
	CHECK_FALSE(collide(R"(,"playerCollisions":"true")"));
}

TEST_CASE("mp_protocol: the radio tells who sent it, for the players muted here")
{
	for (char const *fields : {R"("type":"radio_call","call":3)", R"("type":"radio_stop")", R"("type":"radio_msg","sound":"radio/a.wav")"})
	{
		auto const parsed = network::parse_server_message("{" + std::string(fields) + R"(,"playerId":"p1","login":"Jan","channel":3,"pos":[1,2,3]})");
		REQUIRE(parsed.has_value());
		CHECK(parsed->login == "Jan");
	}
}

TEST_CASE("mp_protocol: what the server leaves out of a state is off or 0")
{
	auto const text = [](std::string const &fields) {
		return R"({"type":"player_state","playerId":"p1","vehicles":[{"name":"v","pos":[1,2,3],"front":[0,0,1],"up":[0,1,0],"left":[1,0,0],"vel":0)" + fields + "}]}";
	};
	// one with all of it, then the next without: nothing is kept from the one before
	auto const full = network::parse_server_message(
	    text(R"(,"track":"t","pant_front":true,"lights_front":7,"high_beam":true,"cab_active":1,"interior_light":1,"door_left":2,"door_locked":true,"horn":1,"converter":true)"));
	REQUIRE(full.has_value());
	REQUIRE(full->states.size() == 1);
	CHECK(full->states[0].lights_front == 7);
	auto const bare = network::parse_server_message(text(""));
	REQUIRE(bare.has_value());
	REQUIRE(bare->states.size() == 1);
	auto const &st = bare->states[0];
	CHECK(st.name == "v");
	CHECK(st.track.empty());
	CHECK(st.axles.empty());
	for (bool const flag : {st.pant_front, st.pant_rear, st.high_beam, st.dim_headlights, st.headlights_a_off, st.headlights_b_off, st.compartment_lights, st.door_left_opening,
	                        st.door_left_closing, st.door_right_opening, st.door_right_closing, st.door_locked, st.converter, st.compressor, st.pant_comp, st.br_vent})
	{
		CHECK_FALSE(flag);
	}
	for (int const number : {st.lights_front, st.lights_rear, st.cab_active, st.horn})
	{
		CHECK(number == 0);
	}
	for (float const number : {st.interior_light, st.door_left, st.door_right})
	{
		CHECK(number == doctest::Approx(0.0f));
	}
}

TEST_CASE("mp_protocol: the codes of what the server tells the player")
{
	for (std::string const type : {"auth_error", "kicked", "consist_rejected", "chat_error"})
	{
		auto const parsed = network::parse_server_message(R"({"type":")" + type + R"(","code":"some_code","reason":"words"})");
		REQUIRE(parsed.has_value());
		CHECK(parsed->code == "some_code");
		CHECK(parsed->reason == "words");
		// from an older server, or not a text
		CHECK(network::parse_server_message(R"({"type":")" + type + R"(","reason":"words"})")->code.empty());
		CHECK(network::parse_server_message(R"({"type":")" + type + R"(","code":7,"reason":"words"})")->code.empty());
	}
	CHECK(network::IsPassingRefusal("room_full"));
	CHECK(network::IsPassingRefusal("server_full"));
	CHECK(network::IsPassingRefusal("too_many_attempts"));
	CHECK_FALSE(network::IsPassingRefusal("bad_credentials"));
	CHECK(network::IsPassingRefusal("account_locked"));
	CHECK_FALSE(network::IsPassingRefusal(""));
}

TEST_CASE("mp_protocol: the values of a vehicle are clamped to the ranges of the server")
{
	auto const state = network::parse_server_message(
	    R"({"type":"player_state","playerId":"p1","vehicles":[{"pos":[1,2,3],"front":[0,0,1],"up":[0,1,0],"left":[1,0,0],)"
	    R"("door_left":1e30,"door_right":-5,"interior_light":1e300,"lights_front":70000,"lights_rear":-3,"cab_active":9,"horn":99,"vel":1e9}]})");
	REQUIRE(state.has_value());
	REQUIRE(state->states.size() == 1);
	auto const &st = state->states[0];
	CHECK(st.door_left == doctest::Approx(1000.0f));
	CHECK(st.door_right == doctest::Approx(0.0f));
	CHECK(st.interior_light == doctest::Approx(10.0f));
	CHECK(st.lights_front == 65535);
	CHECK(st.lights_rear == 0);
	CHECK(st.cab_active == 2);
	CHECK(st.horn == 10);
	CHECK(st.vel == doctest::Approx(500.0));
}

TEST_CASE("mp_protocol: a message the server refused")
{
	auto const rejected = network::parse_server_message(R"({"type":"rejected","what":"dispatcher_event","reason":"rate"})");
	REQUIRE(rejected.has_value());
	CHECK(rejected->what == "dispatcher_event");
	CHECK(rejected->reason == "rate");
}

TEST_CASE("mp_websocket: RFC 6455 Sec-WebSocket-Accept verification")
{
	std::string const accept = network::compute_ws_accept_key("dGhlIHNhbXBsZSBub25jZQ==");
	CHECK(accept == "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=");

	std::string const valid_hdr =
	    "HTTP/1.1 101 Switching Protocols\r\n"
	    "Upgrade: websocket\r\n"
	    "Connection: Upgrade\r\n"
	    "sec-websocket-accept: s3pPLMBiTxaQ9kYGzzhZRbK+xOo=\r\n\r\n";
	CHECK(network::verify_ws_handshake_response(valid_hdr, accept));

	std::string const bad_hdr =
	    "HTTP/1.1 101 Switching Protocols\r\n"
	    "Sec-WebSocket-Accept: wrong==\r\n\r\n";
	CHECK_FALSE(network::verify_ws_handshake_response(bad_hdr, accept));

	// all three headers are needed
	auto const answers = [&accept](std::string_view const headers) {
		return network::verify_ws_handshake_response("HTTP/1.1 101 Switching Protocols\r\nSec-WebSocket-Accept: " + accept + "\r\n" + std::string{headers} + "\r\n", accept);
	};
	CHECK(answers("UPGRADE: WebSocket\r\nconnection: keep-alive, Upgrade\r\n"));
	CHECK_FALSE(answers("Upgrade: websocket\r\n"));
	CHECK_FALSE(answers("Connection: Upgrade\r\n"));
	CHECK_FALSE(answers("Upgrade: h2c\r\nConnection: Upgrade\r\n"));
	CHECK_FALSE(answers("Upgrade: websocket\r\nConnection: close\r\n"));
}

TEST_CASE("mp_websocket: the accept key over the lengths SHA-1 pads in one block and in two")
{
	// computed with hashlib of Python; the keys of 19 and 20 bytes make 55 and 56 with the suffix of the RFC
	for (auto const &[key, accept] : {
	    std::pair{"x3JJHMbDL1EzLkh9GBhXDw==", "HSmrc0sMlYUkAGmm5OPpG2HaGWk="},
	    std::pair{"", "Kfh9QIsMVZcl6xEPYxPHzW8SZ8w="},
	    std::pair{"aaaaaaaaaaaaaaaaaaa", "yzaGyu0mcUukN7CdsSwa30tnCpc="},
	    std::pair{"aaaaaaaaaaaaaaaaaaaa", "dUYRM7bOMwDmbriNIPr11x+r3E0="},
	    std::pair{"aaaaaaaaaaaaaaaaaaaaaaaaaaaa", "xMWmCBqYJY4uXzUs8PNU1t+Pzro="},
	})
	{
		CAPTURE(key);
		CHECK(network::compute_ws_accept_key(key) == accept);
	}
}

TEST_CASE("mp_protocol: a path says nothing else to the file system or to the parser of the data files")
{
	// a space, a comma or a bracket would start another word in the line the .mmd is read by: an include of any file
	for (char const *path : {"skin end include x/secret.txt end", "skin\tend", "a,b", "a;b", "{a}", "(p3)", "a\nb", "a%s", "$HOME/a", "a`b", "end include .. /x"})
	{
		CAPTURE(path);
		CHECK_FALSE(network::is_safe_relative_path(path));
	}
	// other computers and web pages: opening a UNC path sends the hash of the user's Windows password there
	for (char const *path : {"\\\\server\\share\\x", "//server/share/x", "a\\\\server\\x", "http://server/x", "file:///c:/x", "\\\\?\\C:\\x", "x/", "x\\"}) // NOSONAR(cpp:S5332) the bad paths and addresses the parser has to refuse
	{
		CAPTURE(path);
		CHECK_FALSE(network::is_safe_relative_path(path));
	}
	// Windows drops the dots and the spaces at the end of a name
	for (char const *path : {"a/.. /b", "a/..", "a/...", "a./b", ".", "a/./b", "a.", "CONIN$", "con.wav", "a/aux"})
	{
		CAPTURE(path);
		CHECK_FALSE(network::is_safe_relative_path(path));
	}
	// bytes no name of the game data has, and the conversion of the names on Windows can fail on
	CHECK_FALSE(network::is_safe_relative_path("a\xC2\x81"));
	CHECK_FALSE(network::is_safe_relative_path(std::string("a\0b", 3)));
	CHECK_FALSE(network::is_safe_relative_path(std::string(257, 'a')));
	// names there are in the data
	for (char const *path : {"EP09-023'12", "pkp/303e_v1", "[1007]36wea_f1000.wav", "20786_203e_reverser_+0_1.wav", "!hamulce-su46.wav", "436w_m&l", "sounds\\radio\\x.ogg", "104E.v2/x"})
	{
		CAPTURE(path);
		CHECK(network::is_safe_relative_path(path));
	}
}

TEST_CASE("mp_protocol: a text for the player is one line with nothing hidden in it")
{
	CHECK(network::clean_text("a\nb\r\n\tc", 100) == "a b c");
	CHECK(network::clean_text(std::string("a\0b\x1B[31mc\x7F", 9), 100) == "ab[31mc");
	// the direction turned over, a zero width space, a line separator, a no-break space
	CHECK(network::clean_text("a\xE2\x80\xAE"
	                          "b\xE2\x80\x8B"
	                          "c\xE2\x80\xA8"
	                          "d\xC2\xA0"
	                          "e",
	                          100) == "abc d e");
	CHECK(network::clean_text("   a                                   b   ", 100) == "a b");
	CHECK(network::clean_text("Za\xC5\xBC\xC3\xB3\xC5\x82\xC4\x87", 100) == "Za\xC5\xBC\xC3\xB3\xC5\x82\xC4\x87");
	// never cut in the middle of a letter
	CHECK(network::clean_text("a\xC5\xBC", 2) == "a");
	CHECK(network::clean_text("a\xC5\xBC", 3) == "a\xC5\xBC");
	CHECK_NOTHROW(nlohmann::json(network::clean_text("\xF0\x9F", 100)).dump());
	CHECK_NOTHROW(nlohmann::json(network::clean_text("\xFF\xFE", 100)).dump());
}

TEST_CASE("mp_protocol: a login can't pass for the system or a dispatcher in the chat")
{
	CHECK(network::clean_login("[SYSTEM] ") == "(SYSTEM)");
	CHECK(network::clean_login("[Dyzurny] Jan") == "(Dyzurny) Jan");
	CHECK(network::clean_login(std::string(500, 'x')).size() == network::limits::loginBytes);
	auto const chat = network::parse_server_message(R"({"type":"chat","login":"Jan\n[SYSTEM]","text":"a\n[SYSTEM] b","role":"driver"})");
	REQUIRE(chat.has_value());
	CHECK(chat->login == "Jan (SYSTEM)");
	CHECK(chat->text == "a [SYSTEM] b");
	CHECK_FALSE(network::parse_server_message(R"({"type":"chat","login":"Jan","text":"\u200b\n"})").has_value());
}

TEST_CASE("mp_protocol: what a message holds is limited before it's kept")
{
	// deep and wide ones, below the limit of the size
	CHECK_FALSE(network::parse_server_message(std::string(1'000'000, '[')).has_value());
	auto const nested = [](int const depth) { return R"({"type":"pong","x":)" + std::string(depth, '[') + std::string(depth, ']') + "}"; };
	CHECK(network::parse_server_message(nested(5)).has_value());
	CHECK_FALSE(network::parse_server_message(nested(100)).has_value());
	std::string wide = R"({"type":"pong","x":[0)";
	for (std::size_t i = 0; i < network::limits::jsonValues; ++i)
	{
		wide += ",0";
	}
	CHECK_FALSE(network::parse_server_message(wide + "]}").has_value());

	auto const many = [](std::string const &item, int const count) {
		std::string items;
		for (int i = 0; i < count; ++i)
		{
			items += (i > 0 ? "," : "") + item;
		}
		return "[" + items + "]";
	};
	std::string vehicles;
	for (int i = 0; i < 200; ++i)
	{
		vehicles += (i > 0 ? "," : "") + (R"({"name":"v)" + std::to_string(i) + R"(","basedir":"a","typename":"b"})");
	}
	auto const consist = network::parse_server_message(R"({"type":"player_consist","playerId":"p1","vehicles":[)" + vehicles + "]}");
	REQUIRE(consist.has_value());
	CHECK(consist->consist.size() == network::limits::vehiclesPerConsist);
	// a state is found by the name of its vehicle: one without a name, or with that of another, can't be shown
	auto const nameless = network::parse_server_message(R"({"type":"player_consist","playerId":"p1","vehicles":)" + many(R"({"basedir":"a","typename":"b"})", 3) + "}");
	REQUIRE(nameless.has_value());
	CHECK(nameless->consist.empty());
	auto const same = network::parse_server_message(R"({"type":"player_consist","playerId":"p1","vehicles":)" + many(R"({"name":"v","basedir":"a","typename":"b"})", 3) + "}");
	REQUIRE(same.has_value());
	CHECK(same->consist.size() == 1);
	auto const players = network::parse_server_message(R"({"type":"auth_ok","players":)" + many(R"({"playerId":"p1"})", 200) + "}");
	REQUIRE(players.has_value());
	CHECK(players->players.size() == network::limits::players);
	auto const refused = network::parse_server_message(R"({"type":"consist_rejected","vehicles":)" + many(R"("a\nb")", 200) + "}");
	REQUIRE(refused.has_value());
	CHECK(refused->rejected_vehicles.size() == network::limits::vehiclesPerConsist);
	CHECK(refused->rejected_vehicles[0] == "a b");
}

TEST_CASE("mp_protocol: whole numbers beyond the signed 64 bits don't turn negative")
{
	auto const event = network::parse_server_message(R"({"type":"dispatcher_event","event":"e","seq":18446744073709551615})");
	REQUIRE(event.has_value());
	CHECK(event->seq == 0);
	auto const large = network::parse_server_message(R"({"type":"dispatcher_event","event":"e","seq":9223372036854775807})");
	REQUIRE(large.has_value());
	CHECK(large->seq == 0);
	auto const count = network::parse_server_message(R"({"type":"dispatcher_presence","count":-5})");
	REQUIRE(count.has_value());
	CHECK(count->dispatcher_count == 0);
	// cut to 32 bits this would be the light 1
	CHECK_FALSE(network::parse_server_message(R"({"type":"dispatcher_light","model":"m","index":4294967297,"level":1})").has_value());
	CHECK_FALSE(network::parse_server_message(R"({"type":"dispatcher_light","model":"m","index":18446744073709551615,"level":1})").has_value());
}

TEST_CASE("mp_protocol: places and axes out of reach are dropped")
{
	auto const state = [](std::string const &pos, std::string const &front) {
		return network::parse_server_message(R"({"type":"player_state","playerId":"p1","vehicles":[{"pos":)" + pos + R"(,"front":)" + front + R"(,"up":[0,1,0],"left":[1,0,0]}]})");
	};
	auto const kept = [&state](std::string const &pos, std::string const &front) {
		auto const message = state(pos, front);
		return message.has_value() && message->states.size() == 1;
	};
	CHECK(kept("[1,2,3]", "[0,0,1]"));
	CHECK_FALSE(kept("[1e300,2,3]", "[0,0,1]"));
	CHECK_FALSE(kept("[1,2,-1000001]", "[0,0,1]"));
	CHECK_FALSE(kept("[1,2,3]", "[0,0,1e200]"));
	CHECK_FALSE(kept("[1,null,3]", "[0,0,1]"));
	CHECK_FALSE(kept("[1,2]", "[0,0,1]"));
	// JSON has no NaN and no infinity
	CHECK_FALSE(state("[1e999,2,3]", "[0,0,1]").has_value());
	CHECK_FALSE(state("[NaN,2,3]", "[0,0,1]").has_value());
	// facing nowhere
	CHECK_FALSE(kept("[1,2,3]", "[0,0,0]"));
}

TEST_CASE("mp_protocol: ids, names and radio messages of a strange form")
{
	CHECK(network::parse_server_message(R"({"type":"player_left","playerId":"3f2a-B_1"})").has_value());
	CHECK_FALSE(network::parse_server_message(R"({"type":"player_left","playerId":"x end include y"})").has_value());
	CHECK_FALSE(network::parse_server_message(R"({"type":"player_left","playerId":""})").has_value());
	CHECK_FALSE(network::parse_server_message(R"({"type":"dispatcher_event","event":"a\nb"})").has_value());
	CHECK_FALSE(network::parse_server_message(R"({"type":"radio_stop","channel":3})").has_value());
	CHECK_FALSE(network::parse_server_message(R"({"type":"radio_call","channel":3,"call":7,"pos":[0,0,0]})").has_value());
	CHECK_FALSE(network::parse_server_message(R"({"type":"radio_msg","channel":3,"sound":"\\\\server\\share\\a.wav","pos":[0,0,0]})").has_value());
	CHECK_FALSE(network::parse_server_message(R"({"type":"radio_msg","channel":3,"sound":"a { soundmain b }","pos":[0,0,0]})").has_value());
	// not UTF-8
	CHECK_FALSE(network::parse_server_message("{\"type\":\"chat\",\"login\":\"a\",\"text\":\"\xFF\"}").has_value());
	auto const consist = network::parse_server_message(R"({"type":"player_consist","playerId":"p1","vehicles":[{"name":"v","basedir":"a","typename":"b","skin":"x end include ../../y end"}]})");
	REQUIRE(consist.has_value());
	REQUIRE(consist->consist.size() == 1);
	CHECK(consist->consist[0].skin.empty());
}

TEST_CASE("mp_protocol: the server given with --ip")
{
	using network::ServerScheme;
	auto const full = network::parse_server_address("wss://example.com:443/path");
	REQUIRE(full.has_value());
	CHECK(full->scheme == ServerScheme::wss);
	CHECK(full->host == "example.com");
	CHECK(full->port.value_or(0) == 443);
	auto const bare = network::parse_server_address("example.com");
	REQUIRE(bare.has_value());
	CHECK(bare->scheme == ServerScheme::none);
	CHECK_FALSE(bare->port.has_value());
	auto const six = network::parse_server_address("ws://[::1]:42400");
	REQUIRE(six.has_value());
	CHECK(six->host == "::1");
	CHECK(six->port.value_or(0) == 42400);
	CHECK(network::parse_server_address("::1").has_value());
	for (char const *text : {"", "ws://", "a:0", "a:70000", "a:", "a:12x", "[::1", "a\r\nX-Header: b", "a b", "wss://a@b"}) // NOSONAR(cpp:S5332) the bad addresses the parser has to refuse
	{
		CAPTURE(text);
		CHECK_FALSE(network::parse_server_address(text).has_value());
	}
}

TEST_CASE("mp_protocol: only the address says whether the connection is encrypted")
{
	auto const encrypted = [](char const *text) { return network::IsEncrypted(network::parse_server_address(text).value()); };
	CHECK(encrypted("example.com"));
	CHECK(encrypted("wss://example.com"));
	CHECK(encrypted("wss://localhost"));
	CHECK_FALSE(encrypted("localhost"));
	CHECK_FALSE(encrypted("ws://127.0.0.1:42400"));
	CHECK_FALSE(encrypted("ws://[::1]"));
	CHECK_FALSE(encrypted("ws://example.com")); // NOSONAR(cpp:S5332) only read here
	CHECK(encrypted("127.0.0.1.example.com"));
}

TEST_CASE("mp_protocol: a vehicle which faces nowhere has no axes")
{
	glm::dvec3 front(0.0);
	glm::dvec3 up(0.0, 1.0, 0.0);
	glm::dvec3 left(1.0, 0.0, 0.0);
	CHECK_FALSE(network::orthonormalize_basis(front, up, left));
	// upright when only that is missing
	front = {0.0, 0.0, 1.0};
	up = glm::dvec3(0.0);
	CHECK(network::orthonormalize_basis(front, up, left));
	CHECK(up.y == doctest::Approx(1.0));
}
