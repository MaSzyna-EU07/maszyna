#include "stdafx.h"
#include "doctest.h"

#include "world/catenary_cantilever.h"
#include "world/catenary_disconnector_set.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

// the supports and the drive of a disconnector on a mast ("disconnector_mounting", "disconnector_drive" of traction_supports.txt): what
// holds them follows the channel section and the thickness of the mast, which tapers

namespace {

catenary::cantilever_catalog parsed(std::string_view const text, std::vector<std::string> &errors) {
	std::istringstream stream{std::string{text}};
	std::vector<std::string> tokens;
	std::string token;
	while (stream >> token) {
		tokens.push_back(token);
	}
	catenary::cantilever_catalog catalog;
	catalog.parse(tokens, "test.txt", errors);
	return catalog;
}

std::string_view constexpr kCatalog{
    "pole Phooks top 8 length 8 depth 0.2 0.4 width 0.12 disconnector hooks endpole "
    "pole Prods top 8 length 8 depth 0.2 0.3 width 0.16 disconnector rods endpole "
    "pole Pbare top 8 length 8 depth 0.2 0.3 width 0.16 endpole "
    "disconnector_mounting bracket front br back brt skin t/odl row 0.09 row -0.09 seat 0.25 0.05 enddisconnector_mounting "
    "disconnector_mounting guide front gd back gdt skin t/odl row 0.03 enddisconnector_mounting "
    "disconnector_mounting hand front hd back hdt skin t/odl row 0.03 seat 0.17 0 shift -0.04 enddisconnector_mounting "
    "disconnector_mounting motor front mt back mtt skin t/odl row 0.03 seat 0.28 0 enddisconnector_mounting "
    "disconnector_mounting screws skin t/odl hooks 0.12 h120 hooks 0.16 h160 clamp cl nut nt rod 0.3 r300 rod 0.19 r190 enddisconnector_mounting "
    "disconnector_drive 7460 body box lever lev pivot 0.05 -0.12 0.17 angles -30 30 rod 0.04 0 0.41 foot 0.03 foot 0.25 enddisconnector_drive "
    "disconnector_drive 7470 body mbox rod -0.04 0 0.35 foot 0.05 motor enddisconnector_drive "};

std::vector<catenary::disconnector_piece> pieces(catenary::disconnector_set const &set, std::string_view const part) {
	std::vector<catenary::disconnector_piece> found;
	std::ranges::copy_if(set.pieces, std::back_inserter(found), [part](catenary::disconnector_piece const &piece) { return piece.part == part; });
	return found;
}

} // namespace

TEST_CASE("disconnector set: hooks behind a mast of channels, clamps on its side") {
	std::vector<std::string> errors;
	auto const catalog{parsed(kCatalog, errors)};
	REQUIRE(errors.empty());
	auto const &pole{*catalog.pole("Phooks")};
	auto const behind{catenary::assemble_disconnector(catalog, {.pole = pole, .parallel = true, .height = 7.05, .drive_height = 1.2})};
	REQUIRE(behind.has_value());
	// the bracket at 7.0 m, where the mast is 0.225 m thick
	CHECK(behind->seat == doctest::Approx(0.1125 + 0.25));
	CHECK(pieces(*behind, "h120").size() == 5);
	CHECK(pieces(*behind, "cl").empty());
	CHECK(pieces(*behind, "brt").empty());
	CHECK(pieces(*behind, "hd").size() == 2);
	auto const beside{catenary::assemble_disconnector(catalog, {.pole = pole, .height = 7.05, .drive_height = 1.2})};
	REQUIRE(beside.has_value());
	CHECK(beside->seat == doctest::Approx(0.06 + 0.25));
	auto const clamps{pieces(*beside, "cl")};
	REQUIRE(clamps.size() == 10);
	// inside the flange of 55 mm of each channel, further apart lower down
	CHECK(std::abs(clamps.front().at[1]) == doctest::Approx(0.5 * pole.depth(7.0) - 0.055 - 0.012));
	CHECK(std::abs(clamps.back().at[1]) > std::abs(clamps.front().at[1]));
}

TEST_CASE("disconnector set: rods round the mast, the shortest long enough") {
	std::vector<std::string> errors;
	auto const catalog{parsed(kCatalog, errors)};
	auto const &pole{*catalog.pole("Prods")};
	auto const beside{catenary::assemble_disconnector(catalog, {.pole = pole, .height = 7.05, .drive_height = 1.2})};
	REQUIRE(beside.has_value());
	CHECK(pieces(*beside, "r190").size() == 10);
	CHECK(pieces(*beside, "nt").size() == 10);
	REQUIRE(pieces(*beside, "brt").size() == 1);
	CHECK(pieces(*beside, "brt").front().at[0] == doctest::Approx(-0.08));
	auto const behind{catenary::assemble_disconnector(catalog, {.pole = pole, .parallel = true, .height = 7.05, .drive_height = 1.2})};
	REQUIRE(behind.has_value());
	CHECK(pieces(*behind, "r190").empty());
	CHECK(pieces(*behind, "r300").size() >= 6);
}

TEST_CASE("disconnector set: the lever goes with the state, the box chosen or the usual one") {
	std::vector<std::string> errors;
	auto const catalog{parsed(kCatalog, errors)};
	auto const &pole{*catalog.pole("Prods")};
	auto const lever = [&catalog, &pole](double const shown) {
		auto const set{catenary::assemble_disconnector(catalog, {.pole = pole, .height = 7.05, .drive_height = 1.2, .shown = shown})};
		return pieces(*set, "lev").front().angle;
	};
	CHECK(lever(0.0) == doctest::Approx(-30.0));
	CHECK(lever(0.5) == doctest::Approx(0.0));
	CHECK(lever(1.0) == doctest::Approx(30.0));
	auto const motor{catenary::assemble_disconnector(catalog, {.pole = pole, .motor = true, .height = 7.05, .drive_height = 1.2})};
	REQUIRE(motor.has_value());
	CHECK(pieces(*motor, "mbox").size() == 1);
	CHECK(pieces(*motor, "mt").size() == 1);
	CHECK(pieces(*motor, "lev").empty());
	CHECK(motor->rod[2] == doctest::Approx(1.2));
	auto const chosen{catenary::assemble_disconnector(catalog, {.pole = pole, .motor = true, .height = 7.05, .drive_height = 1.2, .drive = "7460"})};
	CHECK(pieces(*chosen, "box").size() == 1);
}

TEST_CASE("disconnector set: none on a mast without its word or without the entries") {
	std::vector<std::string> errors;
	auto const catalog{parsed(kCatalog, errors)};
	CHECK_FALSE(catenary::assemble_disconnector(catalog, {.pole = *catalog.pole("Pbare"), .height = 7.05, .drive_height = 1.2}).has_value());
	auto const bare{parsed("pole P top 8 length 8 depth 0.2 0.3 width 0.16 disconnector rods endpole", errors)};
	CHECK(errors.empty());
	CHECK_FALSE(catenary::assemble_disconnector(bare, {.pole = *bare.pole("P"), .height = 7.05, .drive_height = 1.2}).has_value());
}
