#include "stdafx.h"
#include "doctest.h"

#include "catenary_catalog_text.h"
#include "world/catenary_cantilever.h"

#include <algorithm>
#include <string>
#include <string_view>
#include <vector>

// beams of the gantries put together from parts ("girder" of traction_supports.txt): one beam for each number of bays, the places of
// the parts, the masts they go on; the beams with a model of their own stay as they were

namespace {

using test::parsed;

std::string_view constexpr kCatalog{
    "mast new model m/new mount 7 8 offset 0.12 through endmast "
    "mast old model m/old mount 7.43 7.43 offset 0.1 through beams G,Side socket 2 skins t/old_* used_a,new_b endmast "
    "beam E101 model d/10.1m span 10.1 drop 4850 endbeam "
    "beam Side-4 model d/side span 4.4 gap 0.061 single named turn 180 endbeam "
    "girder G start d\\end-* finish d\\end-* bay d/bay middle d/mid brace d/x 4 cell 0.8 ends 0.8 0.8 bays 11 12 drop a,b endgirder"};

} // namespace

TEST_CASE("skin set: the name without the wear, the colour and the number") {
	CHECK(catenary::skin_set("siec_trakcyjna/siec_slupy_used_ral7001") == "siec_slupy");
	CHECK(catenary::skin_set("siec_trakcyjna/siec_new") == "siec");
	CHECK(catenary::skin_set("siec_trakcyjna/bramki_old3") == "bramki");
	CHECK(catenary::skin_set("siec_trakcyjna/161x_old_gray") == "161x");
	CHECK(catenary::skin_set("siec_trakcyjna/stz_zk_1") == "stz_zk");
	CHECK(catenary::skin_set("izolatory_1_extreme") == "izolatory_1");
	CHECK(catenary::skin_set("siec_trakcyjna/siec_konstrukcje_21_22xx_used") == "siec_konstrukcje_21_22xx");
	CHECK(catenary::skin_set("siec_trakcyjna/etg_dwuteo_pal") == "etg_dwuteo_pal");
	CHECK(catenary::skin_set("").empty());
}

TEST_CASE("gantry girder: a beam for each number of bays, the masts it goes on") {
	std::vector<std::string> errors;
	auto const catalog{parsed(kCatalog, errors)};
	REQUIRE(errors.empty());
	CHECK(catalog.beams().size() == 4);
	auto const *girder{catalog.beam("G-11")};
	REQUIRE(girder != nullptr);
	REQUIRE(girder->girder.has_value());
	CHECK(girder->span == doctest::Approx(10.4));
	CHECK(girder->model.empty());
	CHECK(catenary::cantilever_catalog::drop_fits(*girder, "b"));
	auto const &old{*catalog.mast("old")};
	auto const &fresh{*catalog.mast("new")};
	auto const &usual{*catalog.beam("E101")};
	// the span of a girder is between the axes of the masts, that of the others 0.20 m less and the offsets more
	CHECK(catenary::gantry_spacing(*girder, old, old) == doctest::Approx(10.4));
	CHECK(catenary::gantry_spacing(usual, fresh, fresh) == doctest::Approx(10.14));
	CHECK(gantry_takes(old, *girder));
	CHECK(gantry_takes(old, *catalog.beam("Side-4")));
	CHECK_FALSE(gantry_takes(old, usual));
	CHECK(gantry_takes(fresh, usual));
	CHECK_FALSE(gantry_takes(fresh, *girder));
	CHECK_FALSE(gantry_takes(fresh, *catalog.beam("Side-4")));
	CHECK(catalog.beam("Side-4")->gap == doctest::Approx(0.061));
}

TEST_CASE("gantry girder: the parts fill the beam from both ends") {
	std::vector<std::string> errors;
	auto const catalog{parsed(kCatalog, errors)};
	for (auto const *name : {"G-11", "G-12"}) {
		auto const &beam{*catalog.beam(name)};
		auto const pieces{catenary::gantry_pieces(*beam.girder, "2", "SP")};
		CHECK(pieces.front().model == "d/end-2");
		CHECK(pieces[1].model == "d/end-SP");
		CHECK(pieces[1].reversed);
		CHECK(pieces[1].position == doctest::Approx(beam.span));
		// the bays with the middle one: each of the places taken once, without a gap
		std::vector<double> places;
		for (auto const &piece : pieces) {
			if (piece.model == "d/bay" || piece.model == "d/mid") {
				places.push_back(piece.reversed ? piece.position - 0.8 : piece.position);
			}
		}
		std::ranges::sort(places);
		REQUIRE(static_cast<int>(places.size()) == beam.girder->bays);
		for (std::size_t i = 0; i < places.size(); ++i) {
			CHECK(places[i] == doctest::Approx(0.8 * static_cast<double>(i + 1)));
		}
		CHECK(std::ranges::count(pieces, std::string{"d/x"}, &catenary::gantry_piece::model) == (beam.girder->bays == 12 ? 4 : 3));
	}
}

TEST_CASE("gantry girder: the textures of a mast") {
	std::vector<std::string> errors;
	auto const catalog{parsed(kCatalog, errors)};
	auto const &old{*catalog.mast("old")};
	CHECK(old.skins == std::vector<std::string>{"t/old_used_a", "t/old_new_b"});
	CHECK(old.skin_for("t/old_new_b") == "t/old_new_b");
	CHECK(old.skin_for("t/other") == "t/old_used_a");
	CHECK(catalog.mast("new")->skin_for("t/other") == "t/other");
}

TEST_CASE("gantry girder: bad entries are reported and make no beams") {
	for (auto const *text : {"girder", "girder G start a finish a bay b middle c cell 0.8 bays 5 4 endgirder", "girder G start a finish a bay b cell 0.8 bays 4 5 endgirder",
	                         "girder G start a finish a bay b middle c cell x bays 4 5 endgirder", "girder G start a finish a bay b middle c cell 0.8 bays 4 5",
	                         "mast m model a mount 7 7 skins nostar a,b endmast"}) {
		std::vector<std::string> errors;
		auto const catalog{parsed(text, errors)};
		CHECK_FALSE(errors.empty());
		CHECK(catalog.beams().empty());
		CHECK(catalog.masts().empty());
	}
}

TEST_CASE("gantry girder: one with a bad value doesn't take the next one with it") {
	std::vector<std::string> errors;
	auto const catalog{parsed("girder B start a finish a bay b middle m cell x ends 0.8 0.8 bays 11 12 endgirder "
	                          "girder G start a finish a bay b middle m cell 0.8 ends 0.8 0.8 bays 11 12 endgirder",
	                          errors)};
	CHECK(errors.size() == 1);
	CHECK(catalog.beam("B-11") == nullptr);
	CHECK(catalog.beam("G-11") != nullptr);
	CHECK(catalog.beam("G-12") != nullptr);
}
