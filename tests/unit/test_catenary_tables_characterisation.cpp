#include "stdafx.h"
#include "doctest.h"

#include <format>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#include "world/catenary_layout.h"
#include "world/catenary_overlap.h"

// the cards of the overlaps (world/catenary_overlap.cpp) and the lengths of the spans (world/catenary_layout.cpp) read from
// their files, with everything that is wrong with the lines. Compared as text, so that the parsers can be restructured
// without changing what they read

namespace {

std::vector<std::string> linesOf(std::string_view const text) {
	std::vector<std::string> lines;
	std::istringstream stream{std::string{text}};
	for (std::string line; std::getline(stream, line);) {
		lines.push_back(line);
	}
	return lines;
}

std::string dumpErrors(std::vector<std::string> const &errors) {
	std::string text;
	for (auto const &error : errors) {
		text += "error " + error + "\n";
	}
	return text;
}

std::string dumpOverlaps(std::string_view const file) {
	std::vector<catenary::overlap_card> cards;
	std::vector<std::string> errors;
	catenary::parse_overlaps(linesOf(file), "overlaps.txt", cards, errors);
	std::string text;
	for (auto const &card : cards) {
		text += std::format("{} [{}] curve={} z={} lift={} common={} hk={} anchor={}/{} networks", card.name, card.title, card.curve, card.stagger, card.lift, card.common, card.height,
			card.anchor_rope, card.anchor_wire);
		for (auto const network : card.networks) {
			text += std::format(" {}", network);
		}
		text += "\n";
		for (auto const &pole : card.poles) {
			text += std::format("  {} {} {}{}{}\n", pole.name, pole.distance, static_cast<int>(pole.net[0]), static_cast<int>(pole.net[1]), (pole.same ? " same" : ""));
		}
	}
	return text + dumpErrors(errors);
}

std::string_view constexpr overlaps{R"(// the cards
pole K1 0 anchor -
overlap 33-0060-3 networks 1 2 7 : four spans, 33-0060  // a comment
	z 0.3 lift 0.2
	common 12 hk 1.4
	anchor 6.5 6.1 z 0.25
	pole A0 0 anchor -
	pole P1 54.5 work lift
	pole P2 1.2 lift work same
	pole K2 50 - anchor other
endoverlap
overlap 33-0078 curve networks 3
pole A 0 work -
pole B 50 - work
endoverlap
overlap
pole A 0 work -
pole B 50 - work
endoverlap
overlap bad-header networks x 4
pole A 0 work -
pole B 50 - work
endoverlap
overlap one-pole
pole A 0 work -
endoverlap
overlap no-crossing
pole A 0 anchor -
pole B 50 - anchor
endoverlap
overlap bad-poles
pole A 0 work
pole A far work -
pole A 0 hold -
pole A 0 work hold
pole A 0 work -
pole B 50 - work
endoverlap
overlap bad-values
anchor 6.5
anchor 6.5 high z 0.1
z
hk 1.5 z wide lift 0.1
length 5 z 0.1
z 0.1 length
pole A 0 work -
pole B 50 - work
endoverlap
endoverlap
overlap twice
overlap after-it : the one before wasn't closed
pole A 0 work -
pole B 50 - work
endoverlap
overlap never-closed
pole A 0 work -
)"};

std::string_view constexpr overlapsExpected{R"#(33-0060-3 [four spans, 33-0060] curve=false z=0.25 lift=0.2 common=12 hk=1.4 anchor=6.5/6.1 networks 1 2 7
  A0 0 10
  P1 54.5 23
  P2 1.2 32 same
  K2 50 01
33-0078 [] curve=true z=0.2 lift=0.15 common=0 hk=1.7 anchor=6.7/6.7 networks 3
  A 0 20
  B 50 02
after-it [the one before wasn't closed] curve=false z=0.2 lift=0.15 common=0 hk=1.7 anchor=6.7/6.7 networks
  A 0 20
  B 50 02
error Bad overlap file "overlaps.txt" (line 2): "pole" outside of an overlap
error Bad overlap file "overlaps.txt" (line 16): "overlap" needs a card number
error Bad overlap file "overlaps.txt" (line 20): unexpected "x" in the header of bad-header
error Bad overlap file "overlaps.txt" (line 26): one-pole has fewer than two poles
error Bad overlap file "overlaps.txt" (line 30): no-crossing has no crossing pole
error Bad overlap file "overlaps.txt" (line 32): "pole" needs a name, a distance and the roles of both networks (anchor, work, lift, -)
error Bad overlap file "overlaps.txt" (line 33): "pole" needs a name, a distance and the roles of both networks (anchor, work, lift, -)
error Bad overlap file "overlaps.txt" (line 34): "pole" needs a name, a distance and the roles of both networks (anchor, work, lift, -)
error Bad overlap file "overlaps.txt" (line 35): "pole" needs a name, a distance and the roles of both networks (anchor, work, lift, -)
error Bad overlap file "overlaps.txt" (line 40): "anchor" needs two heights
error Bad overlap file "overlaps.txt" (line 41): "anchor" needs two heights
error Bad overlap file "overlaps.txt" (line 42): "z" needs a number
error Bad overlap file "overlaps.txt" (line 43): "z" needs a number
error Bad overlap file "overlaps.txt" (line 44): unexpected "length"
error Bad overlap file "overlaps.txt" (line 45): "length" needs a number
error Bad overlap file "overlaps.txt" (line 49): "endoverlap" outside of an overlap
error Bad overlap file "overlaps.txt" (line 51): "overlap" without "endoverlap" before it
error Bad overlap file "overlaps.txt" (line 56): the file ends inside overlap never-closed
)#"};

std::string dumpLayout(std::string_view const file) {
	catenary::layout_tables tables;
	std::vector<std::string> tokens;
	std::istringstream stream{std::string{file}};
	for (std::string token; stream >> token;) {
		tokens.push_back(token);
	}
	std::vector<std::string> errors;
	tables.parse(tokens, "layout.txt", errors);
	std::string text{std::format("stagger={} outward", tables.curve_stagger())};
	for (auto const radius : {200.0, 300.0, 450.0, 500.0, 800.0, 1500.0, 3000.0, 5000.0}) {
		text += std::format(" {:.5f}", tables.messenger_outward(radius));
	}
	text += "\n";
	for (auto const &symbol : tables.symbols()) {
		text += std::format("  {} {} {}\n", symbol, tables.nominal_span(symbol, 1), tables.nominal_span(symbol, 2));
	}
	return text + dumpErrors(errors);
}

std::string dumpLayouts() {
	std::string text;
	for (std::string_view const file : {
	         "",
	         "span A 60 55 span B 65 60 span A 70 65 curve_stagger 0.3",
	         "curve_messenger 1000 0.04 curve_messenger 400 0.12",
	         "span A 60 wide span B 65 60 curve_stagger none curve_stagger 0 curve_stagger -1 span C 50 45",
	         "curve_messenger 0 0.1 curve_messenger 500 x what curve_messenger 600 0.08",
	         "span A 60",
	         "curve_messenger 600",
	         "curve_stagger",
	     }) {
		text += std::format("== {}\n{}", (file.empty() ? "nothing" : file), dumpLayout(file));
	}
	return text;
}

std::string_view constexpr layoutsExpected{R"#(== nothing
stagger=0.4 outward 0.10000 0.10000 0.08500 0.08000 0.06000 0.03500 0.01000 0.00000
== span A 60 55 span B 65 60 span A 70 65 curve_stagger 0.3
stagger=0.3 outward 0.10000 0.10000 0.08500 0.08000 0.06000 0.03500 0.01000 0.00000
  A 70 65
  B 65 60
== curve_messenger 1000 0.04 curve_messenger 400 0.12
stagger=0.4 outward 0.12000 0.12000 0.11333 0.10667 0.06667 0.00000 0.00000 0.00000
== span A 60 wide span B 65 60 curve_stagger none curve_stagger 0 curve_stagger -1 span C 50 45
stagger=0.4 outward 0.10000 0.10000 0.08500 0.08000 0.06000 0.03500 0.01000 0.00000
  B 65 60
  C 50 45
error Bad layout file "layout.txt": "span" needs a network symbol and two lengths
error Bad layout file "layout.txt": "curve_stagger" needs a positive number
error Bad layout file "layout.txt": "curve_stagger" needs a positive number
error Bad layout file "layout.txt": "curve_stagger" needs a positive number
== curve_messenger 0 0.1 curve_messenger 500 x what curve_messenger 600 0.08
stagger=0.4 outward 0.08000 0.08000 0.08000 0.08000 0.00000 0.00000 0.00000 0.00000
error Bad layout file "layout.txt": "curve_messenger" needs a radius and a shift
error Bad layout file "layout.txt": "curve_messenger" needs a radius and a shift
error Bad layout file "layout.txt": unexpected token "what"
== span A 60
stagger=0.4 outward 0.10000 0.10000 0.08500 0.08000 0.06000 0.03500 0.01000 0.00000
error Bad layout file "layout.txt": "span" needs a network symbol and two lengths
== curve_messenger 600
stagger=0.4 outward 0.10000 0.10000 0.08500 0.08000 0.06000 0.03500 0.01000 0.00000
error Bad layout file "layout.txt": "curve_messenger" needs a radius and a shift
== curve_stagger
stagger=0.4 outward 0.10000 0.10000 0.08500 0.08000 0.06000 0.03500 0.01000 0.00000
error Bad layout file "layout.txt": "curve_stagger" needs a positive number
)#"};

void checkLines(std::string const &actual, std::string_view const expected) {
	auto const actualLines{linesOf(actual)};
	auto const expectedLines{linesOf(expected)};
	REQUIRE(actualLines.size() == expectedLines.size());
	for (std::size_t line{0}; line < actualLines.size(); ++line) {
		CAPTURE(line);
		CHECK(actualLines[line] == expectedLines[line]);
	}
}

} // namespace

TEST_CASE("catenary tables: the cards of the overlaps and what is wrong with their lines") {
	checkLines(dumpOverlaps(overlaps), overlapsExpected);
}

TEST_CASE("catenary tables: the lengths of the spans and what is wrong with them") {
	checkLines(dumpLayouts(), layoutsExpected);
}
