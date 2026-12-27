#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

#include "world/catenary_layout.h"

#include <array>
#include <string>
#include <vector>

// the rules the supports of the catenary are spaced and their cards chosen by (world/catenary_layout.cpp), as they work today: how long
// a span can be on a curve, the radius of a curve through three supports, the numbers of the cards, and the table of the lines

namespace {

catenary::layout_tables tables_of(std::vector<std::string> const &Tokens) {
	catenary::layout_tables tables;
	std::vector<std::string> errors;
	tables.parse(Tokens, "layout.txt", errors);
	CHECK(errors.empty());
	return tables;
}

} // namespace

TEST_CASE("catenary layout: how long a span can be") {
	// 2 * sqrt(2 * radius * stagger)
	CHECK(catenary::curve_span(800.0, 0.4) == doctest::Approx(50.5964).epsilon(1e-5));
	CHECK(catenary::curve_span(200.0, 0.4) == doctest::Approx(25.2982).epsilon(1e-5));
	CHECK(catenary::curve_span(0.0, 0.4) == 0.0);
	CHECK(catenary::curve_span(-800.0, 0.4) == 0.0);
	CHECK(catenary::curve_span(800.0, 0.0) == 0.0);

	auto const tables{tables_of({"span", "YC120-2C", "70", "63"})};
	// on a straight track the nominal length of the wind zone, any other zone than the second taken for the first
	CHECK(catenary::span_limit(tables, "YC120-2C", 1, 0.0, 0.4) == doctest::Approx(70.0));
	CHECK(catenary::span_limit(tables, "YC120-2C", 2, 0.0, 0.4) == doctest::Approx(63.0));
	CHECK(catenary::span_limit(tables, "YC120-2C", 3, 0.0, 0.4) == doctest::Approx(70.0));
	// on a curve no more than the curve lets
	CHECK(catenary::span_limit(tables, "YC120-2C", 1, 800.0, 0.4) == doctest::Approx(50.5964).epsilon(1e-5));
	CHECK(catenary::span_limit(tables, "YC120-2C", 1, 5000.0, 0.4) == doctest::Approx(70.0));
	CHECK(catenary::span_limit(tables, "YC120-2C", 1, 800.0, 0.0) == 0.0);
	// a network the table hasn't
	CHECK(catenary::span_limit(tables, "C95-C", 1, 0.0, 0.4) == 0.0);
}

TEST_CASE("catenary layout: the radius of a curve through three supports") {
	std::array<double, 2> const east{500.0, 0.0};
	std::array<double, 2> const north{0.0, 500.0};
	std::array<double, 2> const west{-500.0, 0.0};
	CHECK(catenary::plan_radius(east.data(), north.data(), west.data()) == doctest::Approx(500.0));
	// the same whichever way the curve is gone along
	CHECK(catenary::plan_radius(west.data(), north.data(), east.data()) == doctest::Approx(500.0));

	std::array<double, 2> const first{0.0, 0.0};
	std::array<double, 2> const last{200.0, 0.0};
	auto const radius_with = [&first, &last](double const Aside) {
		std::array<double, 2> const middle{100.0, Aside};
		return catenary::plan_radius(first.data(), middle.data(), last.data());
	};
	CHECK(radius_with(0.5) == doctest::Approx(10000.25));
	// over 20 km it's taken for a straight track, as three points on a line are
	CHECK(radius_with(0.2) == 0.0);
	CHECK(radius_with(0.0) == 0.0);
	// two supports in one place make no curve
	CHECK(catenary::plan_radius(first.data(), first.data(), last.data()) == 0.0);
}

TEST_CASE("catenary layout: the numbers of the cards") {
	// the last digit: 30 cm of the reach each, from 1.45 m
	CHECK(catenary::reach_digit(1.44) == -1);
	CHECK(catenary::reach_digit(1.45) == 0);
	CHECK(catenary::reach_digit(1.6) == 0);
	CHECK(catenary::reach_digit(1.8) == 1);
	CHECK(catenary::reach_digit(3.1) == 5);
	CHECK(catenary::reach_digit(4.4) == 9);
	CHECK(catenary::reach_digit(4.45) == -1);

	// the ten: the kind of the cantilever, a straight track or a curve, towards the pole or away from it
	CHECK(catenary::family_decade({}) == 1110);
	CHECK(catenary::family_decade({true, false, false}) == 1120);
	CHECK(catenary::family_decade({true, true, true}) == 1130);
	CHECK(catenary::family_decade({true, true, false}) == 1140);
	CHECK(catenary::family_decade({false, false, true}) == 1210);
	CHECK(catenary::family_decade({false, false, false}) == 1220);
	CHECK(catenary::family_decade({false, true, true}) == 1230);
	CHECK(catenary::family_decade({false, true, false}) == 1240);
}

TEST_CASE("catenary layout: the table of the lines") {
	test::scratch_folder const folder{"catenary_layout_rules"};
	auto const path{folder.write("traction_lines.txt", "// the lines\r\n"
	                                                    "\n"
	                                                    "span N 0 1 YC120-2C 160\n" // of no line
	                                                    "type YC120-2C one messenger wire, two contact ones\r\n"
	                                                    "line 1 Warszawa Zachodnia - Katowice\r\n"
	                                                    "span N 0 10.5 YC120-2C 160\n"
	                                                    "span N 10.5 20 none 0\n"
	                                                    "span P 10.5 0 C95-C 100\n" // from its end
	                                                    "span X 0 1 C95-C 100\n" // of no track
	                                                    "span N 20 21 C95-C\n" // without its speed
	                                                    "line\n"
	                                                    "what is it\n")};
	catenary::line_tables tables;
	std::vector<std::string> errors;
	CHECK(tables.empty());
	REQUIRE(tables.load(path, errors));
	CHECK_FALSE(tables.empty());

	auto const *line{tables.line("1")};
	REQUIRE(line != nullptr);
	CHECK(line->number == "1");
	CHECK(line->name == "Warszawa Zachodnia - Katowice");
	CHECK(line->spans.size() == 3);
	CHECK(tables.line("2") == nullptr);
	CHECK(tables.description("YC120-2C") == "one messenger wire, two contact ones");
	CHECK(tables.description("C95-C").empty());

	auto const network_at = [&tables](char const Track, double const Km) {
		auto const *span{tables.find("1", Track, Km)};
		return span != nullptr ? span->network : std::string{"no span"};
	};
	CHECK(network_at('N', 0.0) == "YC120-2C");
	// where two spans meet the first one written
	CHECK(network_at('N', 10.5) == "YC120-2C");
	CHECK(network_at('N', 15.0).empty());
	CHECK(network_at('N', 20.5) == "no span");
	CHECK(network_at('P', 5.0) == "C95-C");
	CHECK(network_at('P', 11.0) == "no span");
	CHECK(tables.find("2", 'N', 5.0) == nullptr);

	auto const wrong = [&path](std::string const &Row) { return "Bad file of the lines \"" + path + "\", row " + Row; };
	std::vector<std::string> const expected{wrong(R"(3: "span N 0 1 YC120-2C 160")"), wrong(R"(9: "span X 0 1 C95-C 100")"), wrong(R"(10: "span N 20 21 C95-C")"),
	                                        wrong(R"(11: "line")"), wrong(R"(12: "what is it")")};
	CHECK(errors == expected);

	CHECK_FALSE(tables.load(folder.path("missing.txt"), errors));
	CHECK(errors.size() == expected.size());
}
