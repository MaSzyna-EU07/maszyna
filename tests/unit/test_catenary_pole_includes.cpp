#include "stdafx.h"
#include "doctest.h"

#include "world/catenary_conversion_include.h"

#include <array>
#include <optional>
#include <string>
#include <string_view>

// what the conversion of the old catenary takes of its pole includes (world/catenary_conversion_include.cpp), as it works today: by the
// name of the include and by its text, its place and turn, its support, the part it plays and the look of what is put in its place

namespace {

namespace old = catenary::conversion;

void check_look(old::Look const &Look, old::Look const &Expected) {
	CHECK(Look.steelSize == Expected.steelSize);
	CHECK(Look.steelSkin == Expected.steelSkin);
	CHECK(Look.concreteSkin == Expected.concreteSkin);
	CHECK(Look.dropSkin == Expected.dropSkin);
	CHECK(Look.gantrySkin == Expected.gantrySkin);
	CHECK(Look.cantileverSkin == Expected.cantileverSkin);
}

// the text of an include with a model of a support
std::string text_with(std::string const &Model) {
	return "// origin (p7) (p8) (p9)\nOrigin (p1) (p2) (p3)\nrotate 0 (p4) 0\nnode -1 0 none Model 2.7 -0.5 0 0 " + Model + " none endmodel\nendorigin\n";
}

old::Template described(std::string const &Name, std::string const &Text = {}) {
	CAPTURE(Name);
	return old::Describe(Name, Text);
}

} // namespace

TEST_CASE("catenary pole includes: the numbers and the names") {
	CHECK(old::number("2.5") == std::optional{2.5});
	CHECK(old::number("+2.5") == std::optional{2.5});
	CHECK(old::number("-0.4") == std::optional{-0.4});
	CHECK_FALSE(old::number("2.5m").has_value());
	CHECK_FALSE(old::number("").has_value());
	CHECK_FALSE(old::number("(p1)").has_value());
	CHECK(old::lower("Slupy/STS1.T3D") == "slupy/sts1.t3d");

	CHECK(old::IsPoleInclude("tr/l-sts-3k.inc"));
	CHECK(old::IsPoleInclude("tra/l-sts-3k.inc"));
	CHECK(old::IsPoleInclude("siec_trakcyjna_ph/sts2+27_2k.inc"));
	CHECK_FALSE(old::IsPoleInclude("tr/l-sts-3k.scm"));
	CHECK_FALSE(old::IsPoleInclude("tory/l-sts-3k.inc"));

	CHECK(old::MirrorName("tr/l-sts-3k.inc") == "tr/p-sts-3k.inc");
	CHECK(old::MirrorName("tr/p-sts-3k.inc") == "tr/l-sts-3k.inc");
	CHECK(old::MirrorName("tra/l+kotwa.inc") == "tra/p+kotwa.inc");
	CHECK(old::MirrorName("tra/p+kotwa.inc") == "tra/l+kotwa.inc");
	CHECK(old::MirrorName("tr/sts.inc").empty());
	// only the start of the name after the first folder is looked at
	CHECK(old::MirrorName("tr/old/l-sts.inc").empty());
	CHECK(old::MirrorName("l-sts.inc").empty());
}

TEST_CASE("catenary pole includes: the look by the kind of the cantilever") {
	check_look(old::LookOf(true), {"11", "siec_trakcyjna/161x_new_gray", "", "siec_trakcyjna/bramki_old2", "siec_trakcyjna/bramki_new1", "siec_trakcyjna/siec_new"});
	check_look(old::LookOf(false), {"15", "siec_trakcyjna/161x_old_gray", "", "siec_trakcyjna/bramki_old2", "siec_trakcyjna/bramki_new1", "siec_trakcyjna/siec_old"});
}

TEST_CASE("catenary pole includes: a pole with a cantilever of tr/") {
	auto const pole{described("tr/l-sts160-2k.inc", text_with("Slupy/STS1.t3d"))};
	CHECK(pole.name == "tr/l-sts160-2k.inc");
	// the origin of the comment is passed over
	CHECK(pole.origin == std::optional{std::array{1, 2, 3}});
	CHECK(pole.turn == std::optional{4});
	REQUIRE(pole.support.has_value());
	CHECK(pole.support->dx == doctest::Approx(2.7));
	CHECK(pole.support->dy == doctest::Approx(-0.5));
	CHECK(pole.support->model == "slupy/sts1.t3d");
	CHECK(pole.role == old::Role::pole);
	CHECK(pole.steel);
	CHECK(pole.tube);
	CHECK(pole.toward == std::optional{true});
	CHECK_FALSE(pole.lifted);
	CHECK_FALSE(pole.single);
	CHECK_FALSE(pole.wire.has_value());
	check_look(pole.look, old::LookOf(true));

	// the pole on the other side, the rest as it was
	auto const other{old::Mirrored(pole, "tr/p-sts160-2k.inc")};
	CHECK(other.name == "tr/p-sts160-2k.inc");
	REQUIRE(other.support.has_value());
	CHECK(other.support->dx == doctest::Approx(-2.7));
	CHECK(other.support->dy == doctest::Approx(-0.5));
	CHECK(other.role == old::Role::pole);

	// led off to an anchor, away from the pole, on a concrete one
	auto const lifted{described("tr/l-stb-okd.inc", text_with("slupy/stb1.t3d"))};
	CHECK(lifted.lifted);
	CHECK(lifted.toward == std::optional{false});
	CHECK_FALSE(lifted.steel);
	CHECK_FALSE(lifted.tube);
	check_look(lifted.look, old::LookOf(false));

	CHECK(described("tr/l-sts-3d-p.inc", text_with("slupy/sts1.t3d")).single);
	// a model which is no support, and a text without a place
	auto const lamp{described("tr/lamp.inc", "node -1 0 none model 1 2 3 0 lampy/lamp.t3d none endmodel")};
	CHECK_FALSE(lamp.support.has_value());
	CHECK_FALSE(lamp.origin.has_value());
	CHECK_FALSE(lamp.turn.has_value());
	CHECK_FALSE(lamp.toward.has_value());
	CHECK(lamp.role == old::Role::none);
}

TEST_CASE("catenary pole includes: the part played by an include of tr/") {
	CHECK(described("tr/zwis-3k.inc", text_with("siec/zwis.t3d")).role == old::Role::drop);
	// a cantilever alone
	CHECK(described("tr/-l-160-3d.inc").role == old::Role::second);
	CHECK(described("tr/-p-160-3d.inc").role == old::Role::second);

	auto const anchor{described("tr/stb12-kotwa.inc", text_with("siec/kotwa.t3d"))};
	CHECK(anchor.role == old::Role::anchor);
	CHECK(anchor.ownPole);
	CHECK(anchor.guyed);
	CHECK(anchor.device == "0461");
	auto const hung{described("tr/kotwa-bezodciagu.inc", text_with("siec/kotwa.t3d"))};
	CHECK(hung.role == old::Role::anchor);
	CHECK_FALSE(hung.ownPole);
	CHECK_FALSE(hung.guyed);
	// without the weights
	CHECK(described("tr/sts-kotwak.inc").device == "0403");
	CHECK(described("tr/sts-kotwap1.inc").device == "0403");
}

TEST_CASE("catenary pole includes: the gantries of tr/") {
	// the parameter of the width and the height of the beam are those of a corner of its triangles
	auto const beam{described("tr/l-bramka770.inc", "origin (p1) (p2) (p3) rotate 0 (p4) 0\nnode -1 0 none triangles beam\n(p5) 8.2 -0.3 0 1 0 0 0 end\nendtri")};
	CHECK(beam.role == old::Role::gantry);
	CHECK(beam.width == std::optional{5});
	CHECK(beam.beamHeight == doctest::Approx(8.2));
	CHECK(beam.look.gantrySkin == "siec_trakcyjna/bramki_old2");

	// the width of a model placed at it goes first
	auto const placed{described("tr/bramka.inc", "node -1 0 none model (p6) 0 0 0 siec/leg.t3d none endmodel\nnode -1 0 none triangles beam\n(p5) 7.9 -0.3 0 1 0 0 0 end\nendtri")};
	CHECK(placed.width == std::optional{6});
	CHECK(placed.beamHeight == doctest::Approx(7.9));
	CHECK(placed.look.gantrySkin == "siec_trakcyjna/bramki_new1");

	auto const half{described("tr/polbramka.inc")};
	CHECK(half.role == old::Role::halfGantry);
	CHECK_FALSE(half.width.has_value());
	CHECK(half.beamHeight == doctest::Approx(8.1));
	CHECK(half.beamSide == doctest::Approx(-1.0));
	CHECK(half.beamArms == 1);
}

TEST_CASE("catenary pole includes: the cantilevers of siec_trakcyjna_ph") {
	std::string const header{"//rainsted,h0=-2.4,v0=0,t0=-0.3\norigin (p1) (p2) (p3)\nrotate 0 (p4) 0\n"};
	auto const pole{described("siec_trakcyjna_ph/stb1+27_2k.inc", header)};
	CHECK(pole.origin == std::optional{std::array{1, 2, 3}});
	CHECK(pole.role == old::Role::pole);
	CHECK_FALSE(pole.steel);
	CHECK(pole.ownPole);
	CHECK(pole.toward == std::optional{true});
	CHECK(pole.single);
	CHECK_FALSE(pole.lifted);
	CHECK(pole.beamSide == doctest::Approx(1.0));
	// the pole a bit behind the origin, the wire where the header says
	REQUIRE(pole.support.has_value());
	CHECK(pole.support->dx == doctest::Approx(-0.2));
	CHECK(pole.support->model == "stb1");
	REQUIRE(pole.wire.has_value());
	CHECK(pole.wire->first == doctest::Approx(2.4));
	CHECK(pole.wire->second == doctest::Approx(0.3));
	check_look(pole.look, {"11", "siec_trakcyjna/161x_new_gray", "siec_trakcyjna/stz_zk_3", "siec_trakcyjna/bramki_new2", "siec_trakcyjna/bramki_new1", "siec_trakcyjna/siec_old"});

	auto const steel{described("siec_trakcyjna_ph/sts1+27_3dn.inc", header)};
	CHECK(steel.steel);
	CHECK(steel.toward == std::optional{false});
	CHECK_FALSE(steel.single);
	CHECK(steel.look.steelSize == "15");
	CHECK(steel.look.steelSkin == "siec_trakcyjna/161x_used_gray");
	CHECK(steel.look.concreteSkin.empty());
	CHECK(described("siec_trakcyjna_ph/stb2+27_3d.inc", header).look.concreteSkin == "siec_trakcyjna/stz_zk_2");

	auto const drop{described("siec_trakcyjna_ph/zw+30_dn.inc", header)};
	CHECK(drop.role == old::Role::drop);
	REQUIRE(drop.support.has_value());
	CHECK(drop.support->dx == doctest::Approx(-0.06));
	CHECK(drop.support->model == "zwis");

	// a cantilever for a pole which is there, and its arms alone
	auto const second{described("siec_trakcyjna_ph/35_2k.inc", header)};
	CHECK(second.role == old::Role::second);
	CHECK_FALSE(second.ownPole);
	auto const arms{described("siec_trakcyjna_ph/_3z.inc", header)};
	CHECK(arms.role == old::Role::arms);
	CHECK(arms.lifted);
	CHECK(arms.wire.has_value());
}

TEST_CASE("catenary pole includes: the other includes of siec_trakcyjna_ph") {
	auto const bare{described("siec_trakcyjna_ph/sts1.inc")};
	CHECK(bare.role == old::Role::bare);
	CHECK_FALSE(bare.toward.has_value());
	// without a header the wire is over the origin
	REQUIRE(bare.wire.has_value());
	CHECK(bare.wire->first == doctest::Approx(0.0));
	CHECK(bare.wire->second == doctest::Approx(0.0));
	CHECK(described("siec_trakcyjna_ph/zw_w.inc").role == old::Role::bare);

	auto const anchor{described("siec_trakcyjna_ph/kotwak.inc")};
	CHECK(anchor.role == old::Role::anchor);
	CHECK(anchor.device == "0403");
	CHECK(anchor.wire.has_value());

	auto const gantry_skin = [](std::string const &Name) {
		auto const gantry{described("siec_trakcyjna_ph/" + Name + ".inc")};
		CHECK(gantry.role == old::Role::gantry);
		CHECK_FALSE(gantry.wire.has_value());
		return gantry.look.gantrySkin;
	};
	CHECK(gantry_skin("est-bramka770") == "siec_trakcyjna/bramki_new1");
	CHECK(gantry_skin("est-bramka770_new2") == "siec_trakcyjna/bramki_new2");
	CHECK(gantry_skin("est-bramka770_old1") == "siec_trakcyjna/bramki_old2");
	CHECK(gantry_skin("est-bramka770_old2") == "siec_trakcyjna/bramki_old1");
	// one with one leg is a gantry of two too
	CHECK(gantry_skin("est-polbramka770") == "siec_trakcyjna/bramki_new1");

	auto const half{described("siec_trakcyjna_ph/bramka-2t.inc")};
	CHECK(half.role == old::Role::halfGantry);
	CHECK(half.beamArms == 1);
	CHECK_FALSE(half.wire.has_value());
	CHECK(described("siec_trakcyjna_ph/bramka-2t-bramka.inc").beamArms == 2);

	auto const unknown{described("siec_trakcyjna_ph/budka.inc")};
	CHECK(unknown.role == old::Role::none);
	CHECK_FALSE(unknown.wire.has_value());
}
