#include "stdafx.h"
#include "doctest.h"
#include <nlohmann/json.hpp>
#include <cmath>
#include <limits>
#include "network/mp_asset_cache.h"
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
	    R"({"type":"player_state","playerId":"p1","vehicles":[{"name":"EU07-1","pos":[1,2,3],"front":[0,0,1],"up":[0,1,0],"left":[1,0,0],"vel":-45.5}]})");
	REQUIRE(ok_state.has_value());
	REQUIRE(ok_state->states.size() == 1);
	CHECK(ok_state->states[0].name == "EU07-1");
	CHECK(ok_state->states[0].vel == doctest::Approx(-45.5));

	auto const ok_consist = network::parse_server_message(
	    R"({"type":"player_consist","playerId":"p1","vehicles":[{"name":"EU07-1","basedir":"../bad","typename":"eu07"},{"name":"EU07-2","basedir":"pkp/eu07","typename":"eu07"}]})");
	REQUIRE(ok_consist.has_value());
	REQUIRE(ok_consist->consist.size() == 1);
	CHECK(ok_consist->consist[0].name == "EU07-2");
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

TEST_CASE("mp_asset_cache: stores in memory and round-trips base64")
{
	auto &cache = network::mp_asset_cache::instance();
	cache.clear();
	std::string const payload = "node 0 0 0 test\n";
	std::string const b64 = network::mp_asset_cache::base64_encode(payload);
	auto const decoded = network::mp_asset_cache::base64_decode(b64);
	REQUIRE(decoded.has_value());
	CHECK(*decoded == payload);

	cache.store("scenery/Test.scn", payload);
	CHECK(cache.has("scenery/test.scn"));
	CHECK(cache.get("scenery/TEST.SCN") == payload);
	cache.clear();
	CHECK_FALSE(cache.has("scenery/test.scn"));
}
