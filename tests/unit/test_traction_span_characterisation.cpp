#include "stdafx.h"
#include "doctest.h"
#include "logcapture.h"

#include "utilities/parser.h"
#include "world/Traction.h"
#include "world/TractionPower.h"

#include <algorithm>
#include <format>
#include <memory>
#include <sstream>
#include <string>
#include <string_view>
#include <unordered_set>
#include <vector>

// a span of the old catenary (world/Traction.cpp) as it works today: read from the scenery and written back, its wires as lines, joined
// to the next spans, and the ring of the spans of a common running line. on the plane, with no wind on the wires

namespace {

void check_point(glm::dvec3 const &Point, glm::dvec3 const &Expected) {
	CAPTURE(Point.x);
	CAPTURE(Point.y);
	CAPTURE(Point.z);
	CAPTURE(Expected.x);
	CAPTURE(Expected.y);
	CAPTURE(Expected.z);
	CHECK(glm::length(Point - Expected) < 1e-4);
}

std::unique_ptr<TTraction> loaded(std::string const &Definition, glm::dvec3 const &Origin = glm::dvec3{0.0}) {
	auto span{std::make_unique<TTraction>(scene::node_data{})};
	cParser parser{Definition};
	span->Load(&parser, Origin);
	span->origin(glm::dvec3{0.0});
	return span;
}

// a span of 60 m along z in four sections, the carrier wire hung 1.5 m over the contact ones and 1 m lower in the middle
std::unique_ptr<TTraction> wires(int const Count) {
	return loaded(std::format("none 3000 800 0.01 cu 1.5 0 0 5.5 0 0 5.5 60 0 7 0 0 7 60 0.5 15 {} 0.02 vis endtraction", Count));
}

gfx::vertex_array lines_of(TTraction &Span) {
	gfx::vertex_array lines;
	Span.line_vertices(lines);
	return lines;
}

std::unique_ptr<TTraction> named(std::string_view const Name) {
	scene::node_data data;
	data.name = Name;
	auto span{std::make_unique<TTraction>(data)};
	// no power source is looked for, and none is made up
	span->asPowerSupplyName = "none";
	return span;
}

// the spans of the names joined into a closed loop, so the table looks for none in the region
std::vector<TTraction *> insert_loop(traction_table &Table, std::vector<std::string> const &Names) {
	std::vector<TTraction *> spans;
	for (auto const &name : Names) {
		auto span{named(name)};
		spans.push_back(span.get());
		Table.insert(span.release());
	}
	for (std::size_t index{0}; index < spans.size(); ++index) {
		spans[index]->Connect(1, spans[(index + 1) % spans.size()], 0);
	}
	return spans;
}

bool logged(std::vector<std::string> const &Lines, std::string_view const Text) {
	return std::ranges::any_of(Lines, [Text](std::string_view const Line) { return Line.find(Text) != std::string_view::npos; });
}

} // namespace

TEST_CASE("traction span: read from the scenery") {
	auto const span{loaded("Source 3000 800 0.02 al 1.5 4 0 5.5 0 0 5.5 60 0 7 0 0 7 60 0.5 5 3 0.2 unvis parallel other endtraction", {100.0, 0.0, -50.0})};
	// the words are read in lower case
	CHECK(span->asPowerSupplyName == "source");
	CHECK(span->NominalVoltage == doctest::Approx(3000.f));
	CHECK(span->MaxCurrent == doctest::Approx(800.f));
	// from ohms per kilometre to ohms per metre
	CHECK(span->fResistivity * 1e6f == doctest::Approx(20.f));
	CHECK(span->Material == 2);
	CHECK(span->WireThickness == doctest::Approx(1.5f));
	CHECK(span->DamageFlag == 4);
	check_point(span->pPoint1, {100.0, 5.5, -50.0});
	check_point(span->pPoint2, {100.0, 5.5, 10.0});
	check_point(span->pPoint3, {100.0, 7.0, -50.0});
	check_point(span->pPoint4, {100.0, 7.0, 10.0});
	check_point(span->vParametric, {0.0, 0.0, 60.0});
	check_point(span->location(), {100.0, 5.5, -20.0});
	// how far the carrier wire hangs down: its height over the contact wire less the least one
	CHECK(span->fHeightDifference == doctest::Approx(1.0));
	CHECK(span->iNumSections == 12);
	CHECK(span->Wires == 3);
	CHECK(span->WireOffset == doctest::Approx(0.2f));
	CHECK_FALSE(span->visible());
	CHECK(span->asParallel == "other");
	CHECK(span->endpoints().size() == 2);
}

TEST_CASE("traction span: the material, the resistivity of the old sceneries and a span of no sections") {
	auto const span = [](std::string const &Resistivity, std::string const &Material, std::string const &Section) {
		return loaded("none 3000 800 " + Resistivity + " " + Material + " 1.5 0 0 5.5 0 0 5.5 60 0 7 0 0 7 60 0.5 " + Section + " 2 0 vis endtraction");
	};
	CHECK(span("0.02", "none", "5")->Material == 0);
	CHECK(span("0.02", "cu", "5")->Material == 1);
	CHECK(span("0.02", "al", "5")->Material == 2);
	// anything else is copper
	CHECK(span("0.02", "steel", "5")->Material == 1);
	// 0.01, which the sceneries have everywhere, stands for 0.075
	CHECK(span("0.01", "cu", "5")->fResistivity * 1e6f == doctest::Approx(75.f));
	CHECK(span("0.02", "cu", "0")->iNumSections == 0);
	CHECK(span("0.02", "cu", "7")->iNumSections == 8);
	CHECK(span("0.02", "cu", "100")->iNumSections == 0);
}

TEST_CASE("traction span: written back, it reads the same") {
	for (std::string const definition : {"source 3000 800 0.02 al 1.5 4 0 5.5 0 0 5.5 60 0 7 0 0 7 60 0.5 5 3 0.2 unvis parallel other endtraction",
	                                     "none 25000 400 0.01 cu 1 0 -10 5.25 2 30.5 5.5 2.25 -10 6.5 2 30.5 7 2.25 0.25 10 1 0 vis endtraction", "* 3000 800 0.05 none 1 2 0 5.5 0 0 5.5 60 0 7 0 0 7 60 0.5 0 2 0 vis endtraction"}) {
		CAPTURE(definition);
		auto const first{loaded(definition)};
		std::ostringstream text;
		first->export_as_text(text);
		CAPTURE(text.str());
		cParser parser{text.str()};
		// node, its ranges, its name and its kind, which the scenery reads itself
		parser.getTokens(5);
		TTraction second{scene::node_data{}};
		second.Load(&parser, glm::dvec3{0.0});
		CHECK(second.asPowerSupplyName == first->asPowerSupplyName);
		CHECK(second.NominalVoltage == doctest::Approx(first->NominalVoltage));
		CHECK(second.MaxCurrent == doctest::Approx(first->MaxCurrent));
		CHECK(second.fResistivity * 1e6f == doctest::Approx(first->fResistivity * 1e6f));
		CHECK(second.Material == first->Material);
		CHECK(second.WireThickness == doctest::Approx(first->WireThickness));
		CHECK(second.DamageFlag == first->DamageFlag);
		check_point(second.pPoint1, first->pPoint1);
		check_point(second.pPoint2, first->pPoint2);
		check_point(second.pPoint3, first->pPoint3);
		check_point(second.pPoint4, first->pPoint4);
		CHECK(second.fHeightDifference == doctest::Approx(first->fHeightDifference));
		CHECK(second.iNumSections == first->iNumSections);
		CHECK(second.Wires == first->Wires);
		CHECK(second.WireOffset == doctest::Approx(first->WireOffset));
		CHECK(second.visible() == first->visible());
		CHECK(second.asParallel == first->asParallel);
	}
}

TEST_CASE("traction span: the lines of the wires by their count") {
	// a contact wire alone, then with a carrier wire of four pieces and three droppers, a second contact wire, a second carrier wire
	// with the short droppers between the two
	for (auto const &[count, ends] : {std::pair{1, 2}, std::pair{2, 16}, std::pair{3, 18}, std::pair{4, 24}}) {
		CAPTURE(count);
		CHECK(lines_of(*wires(count)).size() == static_cast<std::size_t>(ends));
	}
}

TEST_CASE("traction span: the carrier wire hangs from its ends, the droppers go down to the contact wire") {
	auto const span{wires(2)};
	auto const lines{lines_of(*span)};
	REQUIRE(lines.size() == 16);
	// one contact wire is in the middle whatever its offset says
	CHECK(span->WireOffset == 0.f);
	auto const at = [&lines](std::size_t const Index) { return glm::dvec3{lines[Index].position}; };
	check_point(at(0), {0.0, 5.5, 0.0});
	check_point(at(1), {0.0, 5.5, 60.0});
	// the sag goes with the square root of the distance to the nearer end
	auto const quarter{7.0 - std::sqrt(0.5)};
	check_point(at(2), {0.0, 7.0, 0.0});
	check_point(at(3), {0.0, quarter, 15.0});
	check_point(at(5), {0.0, 6.0, 30.0});
	check_point(at(7), {0.0, quarter, 45.0});
	check_point(at(9), {0.0, 7.0, 60.0});
	for (std::size_t piece{2}; piece < 8; piece += 2) {
		check_point(at(piece + 2), at(piece + 1));
	}
	check_point(at(10), {0.0, quarter, 15.0});
	check_point(at(11), {0.0, 5.5, 15.0});
	check_point(at(12), {0.0, 6.0, 30.0});
	check_point(at(13), {0.0, 5.5, 30.0});
}

TEST_CASE("traction span: two contact wires lie on both sides, the droppers go to them in turn") {
	auto const span{wires(3)};
	auto const lines{lines_of(*span)};
	REQUIRE(lines.size() == 18);
	auto const at = [&lines](std::size_t const Index) { return glm::dvec3{lines[Index].position}; };
	check_point(at(0), {-0.02, 5.5, 0.0});
	check_point(at(1), {-0.02, 5.5, 60.0});
	check_point(at(10), {0.02, 5.5, 0.0});
	check_point(at(11), {0.02, 5.5, 60.0});
	check_point(at(13), {-0.02, 5.5, 15.0});
	check_point(at(15), {0.02, 5.5, 30.0});
	check_point(at(17), {-0.02, 5.5, 45.0});
	// from the origin of the span
	span->origin({0.0, 5.0, 10.0});
	check_point(glm::dvec3{lines_of(*span).front().position}, {-0.02, 0.5, -10.0});
}

TEST_CASE("traction span: an end free within 2.5 cm of a point can be joined there") {
	auto const span{wires(2)};
	auto const other{wires(2)};
	CHECK(span->TestPoint({0.02, 5.5, 0.0}) == 0);
	CHECK(span->TestPoint({0.0, 5.48, 60.02}) == 1);
	CHECK(span->TestPoint({0.03, 5.5, 0.0}) == -1);
	CHECK(span->TestPoint({0.0, 5.5, 30.0}) == -1);
	span->Connect(0, other.get(), 1);
	CHECK(span->TestPoint({0.0, 5.5, 0.0}) == -1);
	CHECK(span->TestPoint({0.0, 5.5, 60.0}) == 1);
	CHECK(other->TestPoint({0.0, 5.5, 60.0}) == -1);
}

TEST_CASE("traction span: joined spans know each other, the last ones and the ones before them are told") {
	std::vector<std::unique_ptr<TTraction>> spans;
	for (auto count{0}; count < 5; ++count) {
		spans.push_back(std::make_unique<TTraction>(scene::node_data{}));
	}
	// the third one is laid the other way round
	spans[0]->Connect(1, spans[1].get(), 0);
	spans[1]->Connect(1, spans[2].get(), 1);
	spans[2]->Connect(0, spans[3].get(), 0);
	spans[3]->Connect(1, spans[4].get(), 0);
	CHECK(spans[2]->hvNext[1] == spans[1].get());
	CHECK(spans[2]->iNext[1] == 1);
	CHECK(spans[2]->hvNext[0] == spans[3].get());
	CHECK(spans[2]->iNext[0] == 0);
	CHECK(spans[3]->hvNext[0] == spans[2].get());
	CHECK(spans[3]->iNext[0] == 0);

	std::vector const places{1, 2, 0, 2, 1};
	for (std::size_t index{0}; index < spans.size(); ++index) {
		CAPTURE(index);
		CHECK(spans[index]->WhereIs() == (places[index] == 1));
		CHECK(spans[index]->iLast == places[index]);
	}
	// two spans alone: each is the last one, and the one before the last
	auto const first{std::make_unique<TTraction>(scene::node_data{})};
	auto const second{std::make_unique<TTraction>(scene::node_data{})};
	first->Connect(1, second.get(), 0);
	CHECK(first->WhereIs());
	CHECK(first->iLast == 3);
	// the ends joined to each other aren't the last ones any more
	spans[4]->Connect(1, spans[0].get(), 0);
	CHECK(spans[4]->iLast == 0);
	CHECK(spans[0]->iLast == 0);
	CHECK_FALSE(spans[0]->WhereIs());
}

TEST_CASE("traction span: put to a power source, and to a section") {
	TTractionPowerSource source{scene::node_data{}};
	TTraction span{scene::node_data{}};
	span.NominalVoltage = 3000.f;
	// without a source the voltage is the one the span gives
	CHECK(span.VoltageGet(3000.0, 100.0) == doctest::Approx(3000.0));
	source.bSection = true;
	span.PowerSet(&source);
	CHECK(span.psSection == &source);
	CHECK(span.psPowered == nullptr);
	CHECK(span.fResistance[0] == doctest::Approx(-1.f));
	source.bSection = false;
	span.PowerSet(&source);
	CHECK(span.psPowered == &source);
	CHECK(span.psPower[0] == &source);
	CHECK(span.psPower[1] == &source);
	CHECK(span.fResistance[0] == 0.f);
	CHECK(span.fResistance[1] == 0.f);
}

TEST_CASE("traction table: the spans of a common running line make a ring") {
	traction_table table;
	auto const spans{insert_loop(table, {"a", "b", "c", "d", "e", "f"})};
	spans[0]->asParallel = "b";
	spans[2]->asParallel = "b";
	spans[3]->asParallel = "none";
	spans[4]->asParallel = "nowhere";
	test::log_capture const log;
	table.InitTraction();
	// the second one put in goes between the span it names and the one before it
	CHECK(spans[1]->hvParallel == spans[2]);
	CHECK(spans[2]->hvParallel == spans[0]);
	CHECK(spans[0]->hvParallel == spans[1]);
	// none: marked as if it were the one before the last
	CHECK(spans[3]->hvParallel == nullptr);
	CHECK(spans[3]->iLast == 2);
	CHECK(spans[4]->hvParallel == nullptr);
	CHECK(spans[5]->iLast == 0);
	auto const lines{log.lines()};
	CHECK(logged(lines, "Missed overhead: nowhere"));
	CHECK_FALSE(logged(lines, "Missed overhead: b"));
}

TEST_CASE("traction table: the spans left lose their joins to the ones let go of") {
	traction_table table;
	auto const spans{insert_loop(table, {"a", "b", "c", "d"})};
	auto const released{table.release({spans[1]})};
	REQUIRE(released.size() == 1);
	std::unique_ptr<TTraction> const gone{released.front()};
	CHECK(gone.get() == spans[1]);
	CHECK(spans[0]->hvNext[1] == nullptr);
	CHECK(spans[0]->hvNext[0] == spans[3]);
	CHECK(spans[2]->hvNext[0] == nullptr);
	CHECK(spans[2]->hvNext[1] == spans[3]);
	CHECK(table.find("b") == nullptr);
	CHECK(table.find("c") == spans[2]);
	CHECK(table.sequence().size() == 3);
}
