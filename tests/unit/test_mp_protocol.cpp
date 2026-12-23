#include "stdafx.h"
#include "doctest.h"
#include <nlohmann/json.hpp>
#include <cmath>
#include <limits>
#include <string>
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
	CHECK(network::is_safe_relative_path("pkp/com0"));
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
	                                R"([{"track":"","path":0,"dist":1,"dir":1},{"track":"t0","path":0,"dist":1,"dir":1}])"})
	{
		auto const text = std::string(R"({"type":"player_state","playerId":"p1","vehicles":[{"pos":[1,2,3],"front":[0,0,1],"up":[0,1,0],"left":[1,0,0],"axles":)") +
		                  axles_json + "}]}";
		auto const parsed = network::parse_server_message(text);
		REQUIRE(parsed.has_value());
		REQUIRE(parsed->states.size() == 1);
		CHECK(parsed->states[0].axles.empty());
	}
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
}
