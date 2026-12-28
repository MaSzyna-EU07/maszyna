// the cards of the tension overlaps (data/traction_overlaps.txt): how each network hangs on each pole of a card (user, 2026-12-27)
#include "stdafx.h"

#include "doctest.h"
#include "world/catenary_overlap.h"

#include <string>
#include <vector>

namespace {

struct reading {
	std::vector<catenary::overlap_card> cards;
	std::vector<std::string> errors;
};

reading read(std::vector<std::string> const &lines) {
	reading result;
	catenary::parse_overlaps(lines, "test", result.cards, result.errors);
	return result;
}

std::vector<std::string> const fourPoles{
    "overlap 33-0068-3 networks 3 10 : four poles",
    "    z 0.21 lift 0.15 common 1.2 hk 1.70 anchor 6.70 6.70",
    "    pole A0 0.0 work anchor A network 10 hk 1.30 toward curve 1500=0.40 2000=0.33",
    "    pole K1 22.0 - lift B family 120x hk 1.70 hk_inside 1.20 family_inside 106x away",
    "    pole K2 35.0 lift - A family 120x hk 1.30 toward",
    "    pole A3 20.0 anchor work B network 3 hk 1.70 away rope_anchor",
    "endoverlap",
};

} // namespace

TEST_CASE("catenary overlap card: how each network hangs on a pole") {
	auto const result{read(fourPoles)};
	CHECK(result.errors.empty());
	REQUIRE(result.cards.size() == 1);
	auto const &card{result.cards.front()};
	REQUIRE(card.poles.size() == 4);
	auto const &crossing{card.poles[1].hold[1]};
	CHECK(crossing.family == "120x");
	CHECK(crossing.family_inside == "106x");
	CHECK(crossing.height == 1.70);
	CHECK(crossing.height_inside == 1.20);
	CHECK(crossing.toward == false);
	CHECK_FALSE(crossing.stagger.has_value());
	CHECK_FALSE(crossing.rope_anchor);
	// nothing written for the network which isn't held there
	CHECK_FALSE(card.poles[1].hold[0].height.has_value());
	CHECK(card.poles[3].hold[1].rope_anchor);
	CHECK(card.network(0) == 10);
	CHECK(card.network(1) == 3);
}

TEST_CASE("catenary overlap card: the click is at the first pole between the anchors") {
	auto const card{read(fourPoles).cards.front()};
	// A0 holds a cantilever of the other network, but it's an anchor pole
	CHECK(card.first_crossing() == 1);
	CHECK(card.offset(0) == doctest::Approx(-22.0));
	CHECK(card.offset(3) == doctest::Approx(55.0));
}

TEST_CASE("catenary overlap card: the stagger on a bend is of the nearest radius of the table") {
	auto const card{read(fourPoles).cards.front()};
	auto const &hold{card.poles.front().hold[0]};
	CHECK(hold.stagger_at(0.0, card.stagger) == 0.21);
	CHECK(hold.stagger_at(1000.0, card.stagger) == 0.40);
	CHECK(hold.stagger_at(1800.0, card.stagger) == 0.33);
	CHECK(card.poles[1].hold[1].stagger_at(1800.0, card.stagger) == 0.21);
}

TEST_CASE("catenary overlap card: the other way round the networks and the distances change places") {
	auto const card{read(fourPoles).cards.front()};
	auto const mirrored{card.mirrored()};
	CHECK(mirrored.poles.front().name == "A3");
	CHECK(mirrored.poles.front().net[0] == catenary::overlap_role::work);
	CHECK(mirrored.network(0) == 3);
	CHECK(mirrored.poles[1].distance == doctest::Approx(20.0));
	CHECK(mirrored.poles[3].distance == doctest::Approx(22.0));
	CHECK(mirrored.length() == doctest::Approx(card.length()));
	CHECK(mirrored.mirrored().poles.front().name == "A0");
}

TEST_CASE("catenary overlap card: a pole with no settings of its networks reads as before, a wrong setting drops the card") {
	auto const plain{read({"overlap old networks 3", "pole A0 0 - anchor", "pole K1 22 work lift", "pole K2 0 lift - same", "endoverlap"})};
	CHECK(plain.errors.empty());
	REQUIRE(plain.cards.size() == 1);
	CHECK(plain.cards.front().poles[2].same);
	CHECK(plain.cards.front().first_crossing() == 1);
	auto const wrong{read({"overlap bad networks 3", "pole A0 0 - anchor", "pole K1 22 work - A hk high", "endoverlap"})};
	CHECK(wrong.cards.empty());
	CHECK_FALSE(wrong.errors.empty());
}

TEST_CASE("catenary overlap card: one pair of the wires anchored on a pole of its own") {
	auto lines{fourPoles};
	lines[3] += " pair_anchor";
	auto const result{read(lines)};
	CHECK(result.errors.empty());
	REQUIRE(result.cards.size() == 1);
	CHECK(result.cards.front().poles[1].hold[1].pair_anchor);
	CHECK_FALSE(result.cards.front().poles[1].hold[0].pair_anchor);
	CHECK(result.cards.front().mirrored().poles[2].hold[0].pair_anchor);
}

TEST_CASE("catenary overlap card: a section break has two poles, each lifting the wires of one network") {
	auto const result{read({"overlap 13-0073-3 networks 3", "break 22.0 z 0.15 lift 0.30 common 0.6 hk 1.70", "pole P1 0.0 work lift A family 0136 away", "pole P2 35.0 lift work B family 0135 toward", "endoverlap"})};
	CHECK(result.errors.empty());
	REQUIRE(result.cards.size() == 1);
	auto const &card{result.cards.front()};
	CHECK(card.section_break());
	CHECK(card.merge == doctest::Approx(22.0));
	CHECK(card.mirrored().section_break());
	CHECK(card.mirrored().poles.front().net[0] == catenary::overlap_role::work);
	auto const anchored{read({"overlap bad networks 3", "break 22.0", "pole A0 0 work anchor A", "pole K1 22 - lift B", "pole K2 35 lift - A", "pole A3 22 anchor work B", "endoverlap"})};
	CHECK(anchored.cards.empty());
	CHECK_FALSE(anchored.errors.empty());
	auto const plain{read({"overlap plain networks 3", "pole K1 0 work lift", "pole K2 22 lift work", "endoverlap"})};
	REQUIRE(plain.cards.size() == 1);
	CHECK_FALSE(plain.cards.front().section_break());
}
