#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

#include <array>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include "world/catenary_network.h"

// what the network types and the spans are made of (world/catenary_network.cpp): the type read from its file with everything
// that is wrong with it, the elements and the fittings of a solved span, and the crossings of the wires of two spans.
// All of it is compared as text, so that the functions can be restructured without changing what they give.
// The numbers are compared to a tenth of a millimetre: the compilers may differ in the last bits of the sums

namespace {

// a folder of data files in the build folder, removed when the test is through with it
class TypeFolder {
  public:
	explicit TypeFolder(std::string const &name) : path(test::scratch_path(name)) {
		std::error_code ignored;
		std::filesystem::remove_all(path, ignored);
		std::filesystem::create_directories(path);
	}
	TypeFolder(TypeFolder const &) = delete;
	TypeFolder &operator=(TypeFolder const &) = delete;
	~TypeFolder() {
		std::error_code ignored;
		std::filesystem::remove_all(path, ignored);
	}
	void write(std::string const &name, std::string const &text) const {
		std::ofstream file{path / name, std::ios::binary};
		file << text;
	}
	std::string directory() const {
		return path.generic_string();
	}

  private:
	std::filesystem::path path;
};

std::string numberOf(double const value) {
	auto rounded{std::round(value * 1e4) / 1e4};
	if (rounded == 0.0) {
		rounded = 0.0; // no minus zero
	}
	auto text{std::format("{:.4f}", rounded)};
	text.erase(text.find_last_not_of('0') + 1);
	if (text.back() == '.') {
		text.pop_back();
	}
	return text;
}

std::string pointOf(catenary::vec3 const &point) {
	return std::format("({} {} {})", numberOf(point.x), numberOf(point.y), numberOf(point.z));
}

std::string wireOf(catenary::wire_data const &wire) {
	return std::format("{}/{}/{}/{}", numberOf(wire.mass), numberOf(wire.diameter * 1e3), numberOf(wire.area * 1e6), numberOf(wire.modulus * 1e-9));
}

std::string dumpType(catenary::network_definition const &definition) {
	auto const &type{definition.type};
	auto text{std::format("  {} code={} contact {}x{} tension={} spacing={} messenger {}x{} tension={} stack={} metal={}\n", type.symbol, type.code, type.contact_count,
		numberOf(type.contact_mass), numberOf(type.contact_tension), numberOf(definition.contact_spacing), type.messenger_count, numberOf(type.messenger_mass),
		numberOf(type.messenger_tension), numberOf(type.messenger_stack), static_cast<int>(definition.messenger_metal))};
	text += std::format("  height={} hanger_mass={} y tension={} mass={} junction={} drop={} offset={} lengths", numberOf(type.structure_height), numberOf(type.hanger_mass),
		numberOf(type.y_tension), numberOf(type.y_mass), numberOf(type.y_junction_drop), numberOf(type.y_hanger_drop), numberOf(definition.y_plan_offset));
	for (auto const &[span, length] : type.y_length_by_span) {
		text += std::format(" {}:{}", numberOf(span), numberOf(length));
	}
	text += std::format("\n  wires {} {} {} {} table={}\n", wireOf(definition.contact_wire), wireOf(definition.messenger_wire), wireOf(definition.y_wire), wireOf(definition.hanger_wire),
		definition.hanger_table);
	return text;
}

std::string const tables{"// the wires and the spacing of the hangers\n"
                         "wire Djp100 0.89 12.0 100 120\n"
                         "wire C120 1.06 14.0 117 // without a modulus\n"
                         "wire L10 0.09 4.1\n"
                         "wire Bz35 0.31 7.5 -1 -1\n"
                         "wire light 0 3\n"
                         "wire half 0.5\n"
                         "# a note\n"
                         "length T1 50 1 2 3\n"
                         "spacing T1 50 5 10 10 10 10 5\n"
                         "spacing T1 60 5 10 10 10 10 10 5\n"
                         "spacing T1 40 5 10 10 5\n"
                         "spacing T2 0 5 5\n"
                         "spacing T2 5 5\n"};

// the smallest type the simulator takes, without the line of the given entry
std::string least(std::string_view const without = {}) {
	std::string text;
	for (std::string_view const line : {"contact_wire_num: 1\n", "catenary_wire_num: 1\n", "contact_wire: Djp100\n", "catenary_wire: C120\n", "catenary_tension: 1590\n", "height: 1.4\n",
		     "hanger_table: T1\n"}) {
		if (without.empty() || false == line.starts_with(std::string{without} + ":")) {
			text += line;
		}
	}
	return text;
}

struct TypeFile {
	std::string_view symbol;
	std::string text;
};

std::string dumpTypes() {
	std::vector<TypeFile> const files{
	    {"least", least()},
	    {"full", "{\n  traction_code: 7\n contact_wire_num: 2 // two of them\n catenary_wire_num: 2\n contact_wire: Djp100\n catenary_wire: C120\n catenary_wire_metal: steel\n"
	             " catenary_tension: 3180\n contact_tension: 1900\n contact_wire_spacing: 0.04\n catenary_stack: 0.3\n hanger_mass: 0.35\n height: 1.7\n y_hanger_correction: 0.02\n"
	             " y_junction_drop: 0.25\n y_plan_offset: 0.4\n hanger_wire: Bz35\n y_tension: 210\n y_wire: Bz35\n y_length: 55 14 65 18 0 12\n hanger_table: T1\n}\n"},
	    {"bronze", least() + "catenary_wire_metal: bronze\ny_tension: 0\ny_wire: nowhere\n"},
	    {"copper", least() + "catenary_wire_metal: copper\nhanger_wire:\ntraction_code:\n"},
	    {"gold", least() + "catenary_wire_metal: gold\n"},
	    {"empty", ""},
	    {"letters", "contact_wire_num: one\ncatenary_wire_num: two\ncontact_wire: nowhere\ncatenary_wire:\ncatenary_tension: much\nheight: high\nhanger_table: T9\ntraction_code: x\n"
	                "contact_tension: y\ny_tension: z\ny_length: 1 2\n"},
	    {"no_table", least("hanger_table")},
	    {"counts", least("contact_wire_num").substr(least("contact_wire_num").find('\n') + 1) + "contact_wire_num: 3\ncatenary_wire_num: 0\n"},
	    {"slack", least("catenary_tension") + "catenary_tension: 0\n"},
	    {"y_odd", least() + "y_tension: 210\ny_wire: Bz35\ny_length: 55 14 65\n"},
	    {"y_bare", least() + "y_tension: 210\n"},
	    {"y_tight", least() + "y_tension: 1590\ny_wire: Bz35\ny_length: 55 14\n"},
	    {"hanger", least() + "hanger_wire: nowhere\n"},
	};
	TypeFolder const folder{"eu07_catenary_network_types"};
	folder.write("traction_tables.txt", tables);
	for (auto const &file : files) {
		folder.write(std::format("traction_{}.txt", file.symbol), file.text);
	}
	catenary::type_registry registry;
	std::vector<std::string> errors;
	registry.on_error = [&errors](std::string const &message) { errors.push_back(message); };
	registry.directory(folder.directory());
	std::string text;
	auto const dump = [&](std::string const &symbol) {
		auto const *definition{registry.find(symbol)};
		text += std::format("== {}\n{}", symbol, definition != nullptr ? dumpType(*definition) : "  none\n");
		for (auto error : errors) {
			auto at{error.find(folder.directory())};
			while (at != std::string::npos) {
				error.replace(at, folder.directory().size(), "<folder>");
				at = error.find(folder.directory());
			}
			text += "  error " + error + "\n";
		}
		errors.clear();
	};
	for (auto const &file : files) {
		dump(std::string{file.symbol});
	}
	dump("missing");
	dump("missing");
	for (auto const length : {50.0, 50.4, 38.0, 44.0, 56.0, 72.0, 9.0}) {
		text += std::format("gaps {}:", numberOf(length));
		for (auto const gap : registry.hanger_gaps("T1", length)) {
			text += " " + numberOf(gap);
		}
		text += "\n";
	}
	return text;
}

std::string dumpGeometry(catenary::span_geometry const &geometry) {
	std::string text;
	for (auto const &element : geometry.elements) {
		text += std::format("  {} {} {}\n", static_cast<int>(element.kind), pointOf(element.from), pointOf(element.to));
	}
	for (auto const &fitting : geometry.fittings) {
		text += std::format("  fitting {} {} {} {}{}\n", static_cast<int>(fitting.kind), pointOf(fitting.position), pointOf(fitting.along), numberOf(fitting.spread),
			(fitting.on_y ? " y" : ""));
	}
	return text;
}

// a net with one contact wire and one messenger wire
catenary::network_definition plainNet() {
	catenary::network_definition definition;
	definition.type.contact_count = 1;
	definition.type.messenger_tension = 15900.0;
	definition.type.structure_height = 1.4;
	return definition;
}

// a net with two contact wires and a Y rope at the supports
catenary::network_definition netWithY() {
	auto definition{plainNet()};
	definition.type.contact_count = 2;
	definition.type.y_tension = 2100.0;
	definition.type.y_mass = 0.31;
	definition.type.y_hanger_drop = 0.02;
	definition.type.y_length_by_span = {{30.0, 12.0}};
	definition.contact_spacing = 0.04;
	return definition;
}

// a net with two messenger wires, the lower one clamped under the upper one
catenary::network_definition netWithTwoRopes() {
	auto definition{netWithY()};
	definition.contact_spacing = 0.0;
	definition.type.messenger_count = 2;
	definition.type.messenger_tension = 31800.0;
	definition.type.y_tension = 15900.0;
	definition.type.y_mass = 1.06;
	definition.type.messenger_stack = 0.3;
	definition.type.y_junction_drop = 0.25;
	definition.type.contact_tension = 19000.0;
	return definition;
}

// a span along x, turned a little in plan and going up
catenary::span_points pointsOf(double const length) {
	catenary::span_points points;
	points.contact_start = {10.0, 5.6, 20.0};
	points.contact_end = {10.0 + 0.8 * length, 5.7, 20.0 + 0.6 * length};
	points.messenger_start = {10.1, 7.0, 19.9};
	points.messenger_end = {10.0 + 0.8 * length, 7.2, 20.2 + 0.6 * length};
	return points;
}

struct SpanCase {
	std::string_view name;
	catenary::network_definition definition;
	double length;
	std::vector<double> gaps;
	void (*arrange)(catenary::span_points &);
	bool planned{false}; // the Y ropes in plan next to other spans
};

// the end of the Y rope in the next span
catenary::y_side beside(catenary::y_side const &side, double const turn) {
	auto other{side};
	other.reach = 5.0;
	other.junction = {2.0 * side.axis.x - side.junction.x + turn, side.junction.y, 2.0 * side.axis.z - side.junction.z - turn};
	return other;
}

std::string dumpSpans(std::vector<SpanCase> const &cases) {
	std::string text;
	for (auto const &item : cases) {
		auto points{pointsOf(item.length)};
		item.arrange(points);
		catenary::span_solution solution;
		std::string error;
		auto const solved{catenary::solve_span_points(item.definition, item.gaps, points, true, true, solution, error)};
		text += std::format("== {} solved={}{}\n", item.name, solved, (error.empty() ? "" : " " + error));
		if (false == solved) {
			continue;
		}
		catenary::y_plan start;
		catenary::y_plan end;
		if (item.planned) {
			auto const mine{catenary::make_y_side(solution, points, false)};
			start = catenary::solve_y_plan(item.definition, mine, beside(mine, 0.6));
			auto const mineend{catenary::make_y_side(solution, points, true)};
			end = catenary::solve_y_plan(item.definition, mineend, beside(mineend, -0.4));
		}
		catenary::span_geometry geometry;
		catenary::build_geometry(item.definition, solution, points, 0.05, geometry, start, end);
		text += dumpGeometry(geometry);
	}
	return text;
}

std::vector<SpanCase> plainSpans() {
	return {
	    {"one wire", plainNet(), 20.0, {5.0, 10.0, 5.0}, [](catenary::span_points &) { /* as they are */ }},
	    {"two wires of another spread at the ends", netWithY(), 28.0, {4.0, 10.0, 10.0, 4.0},
	        [](catenary::span_points &points) {
		        points.contact_spread[0] = 0.1;
		        points.contact_spread[1] = 0.08;
	        }},
	    {"two wires of another spread without hangers", netWithY(), 25.0, {}, [](catenary::span_points &points) { points.contact_spread[1] = 0.1; }},
	    {"the messenger wire at the contact wire", plainNet(), 40.0, {5.0, 10.0, 10.0, 10.0, 5.0},
	        [](catenary::span_points &points) {
		        points.messenger_start.y = 5.7;
		        points.messenger_end.y = 5.75;
	        }},
	    {"too short", plainNet(), 0.04, {}, [](catenary::span_points &) { /* as they are */ }},
	};
}

std::vector<SpanCase> ropeSpans() {
	return {
	    {"Y ropes", netWithY(), 40.0, {5.0, 10.0, 10.0, 10.0, 5.0}, [](catenary::span_points &) { /* as they are */ }},
	    {"Y ropes in plan", netWithY(), 55.0, {3.0, 12.0, 12.5, 12.5, 12.0, 3.0}, [](catenary::span_points &) { /* as they are */ }, true},
	};
}

std::vector<SpanCase> twoRopeSpans() {
	return {
	    {"two messenger wires", netWithTwoRopes(), 40.0, {5.0, 10.0, 10.0, 10.0, 5.0}, [](catenary::span_points &) { /* as they are */ }},
	    {"two messenger wires to an anchor", netWithTwoRopes(), 30.0, {},
	        [](catenary::span_points &points) {
		        points.messenger2_start_set = true;
		        points.messenger2_start = {10.2, 6.6, 19.8};
		        points.messenger2_end_set = true;
		        points.messenger2_end = {34.0, 6.5, 38.3};
	        }},
	    {"two messenger wires, the lower one anchored at the end", netWithTwoRopes(), 30.0, {},
	        [](catenary::span_points &points) {
		        points.messenger2_end_set = true;
		        points.messenger2_end = {34.0, 6.5, 38.3};
	        }},
	};
}

// wires along the given lines, from and to of each
catenary::span_geometry wiresOf(std::vector<std::array<catenary::vec3, 2>> const &lines) {
	catenary::span_geometry geometry;
	geometry.elements.push_back({{0.0, 5.6, -5.0}, {0.0, 5.6, 5.0}, catenary::element_kind::messenger});
	for (auto const &[from, to] : lines) {
		geometry.elements.emplace_back( from, to, catenary::element_kind::contact );
	}
	return geometry;
}

std::string dumpCrossing(std::string_view const name, catenary::span_geometry const &mine, catenary::span_geometry const &other) {
	auto text{std::format("== {}\n", name)};
	auto const dump = [&text](std::string_view const what, std::vector<catenary::crossing_point> const &crossings) {
		for (auto const &crossing : crossings) {
			text += std::format("  {} {} {} gap={} spread={} last={}\n", what, pointOf(crossing.position), pointOf(crossing.along), numberOf(crossing.gap), crossing.spread,
				pointOf(crossing.last));
		}
	};
	std::vector<catenary::crossing_point> crossings;
	catenary::find_crossings(mine, other, crossings);
	dump("found", crossings);
	std::vector<catenary::crossing_raw> points;
	catenary::crossing_points(mine, other, 0.03, points);
	for (auto const &point : points) {
		text += std::format("  point {} {} gap={}\n", pointOf(point.position), pointOf(point.along), numberOf(point.gap));
	}
	crossings.clear();
	catenary::group_crossings(points, crossings);
	dump("group", crossings);
	return text;
}

std::string dumpCrossings() {
	// two lower wires 8 cm apart, the first one in two pieces
	auto const lower{wiresOf({{{{0.0, 5.6, 0.0}, {20.0, 5.6, 0.0}}}, {{{20.0, 5.6, 0.0}, {60.0, 5.6, 0.0}}}, {{{0.0, 5.6, 0.08}, {60.0, 5.6, 0.08}}}, {{{3.0, 5.6, 1.0}, {3.0, 5.7, 1.0}}}})};
	auto const pair{wiresOf({{{{0.0, 5.61, -1.0}, {18.0, 5.62, 1.0}}}, {{{0.7, 5.61, -1.0}, {18.7, 5.62, 1.0}}}})};
	auto text{dumpCrossing("two wires over two", lower, pair)};
	text += dumpCrossing("the two wires under", pair, lower);
	text += dumpCrossing("a wire over and back", lower, wiresOf({{{{10.0, 5.605, -0.5}, {15.0, 5.615, 0.5}}}, {{{15.0, 5.615, 0.5}, {25.0, 5.59, -0.5}}}}));
	text += dumpCrossing("over the joint of two pieces", lower, wiresOf({{{{20.0, 5.61, -1.0}, {20.0, 5.61, 1.0}}}}));
	text += dumpCrossing("two wires far from each other", lower, wiresOf({{{{10.0, 5.61, -1.0}, {12.0, 5.61, 1.0}}}, {{{50.0, 5.61, -1.0}, {52.0, 5.61, 1.0}}}}));
	text += dumpCrossing("too high, beside and level", lower,
	    wiresOf({{{{10.0, 5.7, -1.0}, {12.0, 5.7, 1.0}}}, {{{70.0, 5.61, -1.0}, {72.0, 5.61, 1.0}}}, {{{0.0, 5.61, 0.04}, {60.0, 5.61, 0.04}}}}));
	return text;
}

std::string_view constexpr typesExpected{R"#(== least
  least code=0 contact 1x0.89 tension=0 spacing=0 messenger 1x1.06 tension=15900 stack=0 metal=0
  height=1.4 hanger_mass=0 y tension=0 mass=0 junction=0 drop=0 offset=0.5 lengths
  wires 0.89/12/100/120 1.06/14/117/0 0/0/0/0 0.09/4.1/0/0 table=T1
  error Catenary: bad wire entry in "<folder>/traction_tables.txt" (line 6)
  error Catenary: bad wire entry in "<folder>/traction_tables.txt" (line 7)
  error Catenary: bad spacing entry in "<folder>/traction_tables.txt" (line 12), gaps don't add up to the span length
  error Catenary: bad spacing entry in "<folder>/traction_tables.txt" (line 13), gaps don't add up to the span length
  error Catenary: bad spacing entry in "<folder>/traction_tables.txt" (line 14), gaps don't add up to the span length
== full
  full code=7 contact 2x0.89 tension=19000 spacing=0.04 messenger 2x1.06 tension=31800 stack=0.3 metal=1
  height=1.7 hanger_mass=0.35 y tension=2100 mass=0.31 junction=0.25 drop=0.02 offset=0.4 lengths 65:18 55:14 0:12
  wires 0.89/12/100/120 1.06/14/117/0 0.31/7.5/0/0 0.31/7.5/0/0 table=T1
== bronze
  bronze code=0 contact 1x0.89 tension=0 spacing=0 messenger 1x1.06 tension=15900 stack=0 metal=2
  height=1.4 hanger_mass=0 y tension=0 mass=0 junction=0 drop=0 offset=0.5 lengths
  wires 0.89/12/100/120 1.06/14/117/0 0/0/0/0 0.09/4.1/0/0 table=T1
== copper
  copper code=0 contact 1x0.89 tension=0 spacing=0 messenger 1x1.06 tension=15900 stack=0 metal=0
  height=1.4 hanger_mass=0 y tension=0 mass=0 junction=0 drop=0 offset=0.5 lengths
  wires 0.89/12/100/120 1.06/14/117/0 0/0/0/0 0.09/4.1/0/0 table=T1
== gold
  none
  error Catenary: network type "gold" (file "<folder>/traction_gold.txt"): entry "catenary_wire_metal" has to be copper, steel or bronze
== empty
  none
  error Catenary: network type "empty" (file "<folder>/traction_empty.txt"): missing entry "contact_wire_num"
  error Catenary: network type "empty" (file "<folder>/traction_empty.txt"): missing entry "catenary_wire_num"
  error Catenary: network type "empty" (file "<folder>/traction_empty.txt"): missing entry "contact_wire"
  error Catenary: network type "empty" (file "<folder>/traction_empty.txt"): missing entry "catenary_wire"
  error Catenary: network type "empty" (file "<folder>/traction_empty.txt"): missing entry "catenary_tension"
  error Catenary: network type "empty" (file "<folder>/traction_empty.txt"): missing entry "height"
  error Catenary: network type "empty" (file "<folder>/traction_empty.txt"): missing entry "hanger_table"
== letters
  none
  error Catenary: network type "letters" (file "<folder>/traction_letters.txt"): entry "traction_code" is not a number, it is left out
  error Catenary: network type "letters" (file "<folder>/traction_letters.txt"): entry "contact_wire_num" is not a number
  error Catenary: network type "letters" (file "<folder>/traction_letters.txt"): entry "catenary_wire_num" is not a number
  error Catenary: network type "letters" (file "<folder>/traction_letters.txt"): wire "nowhere" isn't listed in traction_tables.txt
  error Catenary: network type "letters" (file "<folder>/traction_letters.txt"): missing entry "catenary_wire"
  error Catenary: network type "letters" (file "<folder>/traction_letters.txt"): entry "catenary_tension" is not a number
  error Catenary: network type "letters" (file "<folder>/traction_letters.txt"): entry "height" is not a number
  error Catenary: network type "letters" (file "<folder>/traction_letters.txt"): entry "contact_tension" is not a number, it is left out
  error Catenary: network type "letters" (file "<folder>/traction_letters.txt"): entry "y_tension" is not a number, it is left out
  error Catenary: network type "letters" (file "<folder>/traction_letters.txt"): hanger table "T9" isn't listed in traction_tables.txt
== no_table
  none
  error Catenary: network type "no_table" (file "<folder>/traction_no_table.txt"): missing entry "hanger_table"
== counts
  none
  error Catenary: network type "counts" (file "<folder>/traction_counts.txt"): "contact_wire_num" has to be 1 or 2
  error Catenary: network type "counts" (file "<folder>/traction_counts.txt"): "catenary_wire_num" has to be 1 or 2
== slack
  none
  error Catenary: network type "slack" (file "<folder>/traction_slack.txt"): "catenary_tension" has to be greater than zero
== y_odd
  none
  error Catenary: network type "y_odd" (file "<folder>/traction_y_odd.txt"): entry "y_length" needs pairs of numbers: minimum span and Y length
== y_bare
  none
  error Catenary: network type "y_bare" (file "<folder>/traction_y_bare.txt"): missing entry "y_wire"
  error Catenary: network type "y_bare" (file "<folder>/traction_y_bare.txt"): entry "y_length" needs pairs of numbers: minimum span and Y length
== y_tight
  none
  error Catenary: network type "y_tight" (file "<folder>/traction_y_tight.txt"): "y_tension" has to be lower than "catenary_tension"
== hanger
  hanger code=0 contact 1x0.89 tension=0 spacing=0 messenger 1x1.06 tension=15900 stack=0 metal=0
  height=1.4 hanger_mass=0 y tension=0 mass=0 junction=0 drop=0 offset=0.5 lengths
  wires 0.89/12/100/120 1.06/14/117/0 0/0/0/0 0.09/4.1/0/0 table=T1
  error Catenary: network type "hanger" (file "<folder>/traction_hanger.txt"): hanger wire "nowhere" isn't listed in traction_tables.txt, L10 is used
== missing
  none
  error Catenary: unknown network type "missing", can't open file "<folder>/traction_missing.txt"
== missing
  none
gaps 50: 5 10 10 10 10 5
gaps 50.4: 5 10.1 10.1 10.1 10.1 5
gaps 38: 5 9.3333 9.3333 9.3333 5
gaps 44: 5 8.5 8.5 8.5 8.5 5
gaps 56: 5 9.2 9.2 9.2 9.2 9.2 5
gaps 72: 5 8.8571 8.8571 8.8571 8.8571 8.8571 8.8571 8.8571 5
gaps 9: 4.5 4.5
)#"};

std::string_view constexpr plainExpected{R"#(== one wire solved=true
  0 (10 5.6 20) (26 5.7 32)
  1 (10.1 7 19.9) (13.28 6.9971 22.36)
  1 (13.28 6.9971 22.36) (14.075 6.998 22.975)
  1 (14.075 6.998 22.975) (16.46 7.0212 24.82)
  1 (16.46 7.0212 24.82) (19.64 7.0612 27.28)
  1 (19.64 7.0612 27.28) (22.025 7.098 29.125)
  1 (22.025 7.098 29.125) (22.82 7.1171 29.74)
  1 (22.82 7.1171 29.74) (26 7.2 32.2)
  3 (14.075 6.998 22.975) (14 5.625 23)
  3 (22.025 7.098 29.125) (22 5.675 29)
  fitting 0 (14.075 6.998 22.975) (0.8 0 0.6) 0
  fitting 1 (14 5.625 23) (0.8 0 0.6) 0
  fitting 0 (22.025 7.098 29.125) (0.8 0 0.6) 0
  fitting 1 (22 5.675 29) (0.8 0 0.6) 0
== two wires of another spread at the ends solved=true
  0 (9.97 5.6 20.04) (32.376 5.7 36.832)
  0 (10.03 5.6 19.96) (32.424 5.7 36.768)
  1 (10.1 7 19.9) (13.2857 6.9357 22.3429)
  1 (13.2857 6.9357 22.3429) (16.4714 6.9214 24.7857)
  1 (16.4714 6.9214 24.7857) (19.6571 6.9176 27.2286)
  1 (19.6571 6.9176 27.2286) (21.25 6.9196 28.45)
  1 (21.25 6.9196 28.45) (22.8429 6.9461 29.6714)
  1 (22.8429 6.9461 29.6714) (26.0286 7.0071 32.1143)
  1 (26.0286 7.0071 32.1143) (29.2143 7.0786 34.5571)
  1 (29.2143 7.0786 34.5571) (32.4 7.2 37)
  3 (13.2857 6.9357 22.3429) (13.188 5.6143 22.416)
  3 (21.25 6.9196 28.45) (21.212 5.65 28.384)
  3 (29.2143 7.0786 34.5571) (29.188 5.6857 34.416)
  fitting 4 (25.2 5.6679 31.4) (0.8 0 0.6) 0.04
  fitting 0 (13.2857 6.9357 22.3429) (0.8 0 0.6) 0
  fitting 1 (13.188 5.6143 22.416) (0.8 0 0.6) 0
  fitting 0 (21.25 6.9196 28.45) (0.8 0 0.6) 0
  fitting 1 (21.212 5.65 28.384) (0.8 0 0.6) 0
  fitting 0 (29.2143 7.0786 34.5571) (0.8 0 0.6) 0
  fitting 1 (29.188 5.6857 34.416) (0.8 0 0.6) 0
== two wires of another spread without hangers solved=true
  0 (9.988 5.6 20.016) (29.988 5.7 35.016)
  0 (10.012 5.6 19.984) (30.012 5.7 34.984)
  1 (10.1 7 19.9) (11.6308 7.0009 21.0769)
  1 (11.6308 7.0009 21.0769) (13.1615 7.0042 22.2538)
  1 (13.1615 7.0042 22.2538) (14.6923 7.0099 23.4308)
  1 (14.6923 7.0099 23.4308) (16.2231 7.018 24.6077)
  1 (16.2231 7.018 24.6077) (17.7538 7.0286 25.7846)
  1 (17.7538 7.0286 25.7846) (19.2846 7.0415 26.9615)
  1 (19.2846 7.0415 26.9615) (20.8154 7.0569 28.1385)
  1 (20.8154 7.0569 28.1385) (22.3462 7.0747 29.3154)
  1 (22.3462 7.0747 29.3154) (23.8769 7.0949 30.4923)
  1 (23.8769 7.0949 30.4923) (25.4077 7.1176 31.6692)
  1 (25.4077 7.1176 31.6692) (26.9385 7.1426 32.8462)
  1 (26.9385 7.1426 32.8462) (28.4692 7.1701 34.0231)
  1 (28.4692 7.1701 34.0231) (30 7.2 35.2)
== the messenger wire at the contact wire solved=true
  0 (10 5.6 20) (42 5.7 44)
  1 (10.1 5.7 19.9) (13.29 5.6879 22.33)
  1 (13.29 5.6879 22.33) (14.0875 5.6851 22.9375)
  1 (14.0875 5.6851 22.9375) (16.48 5.6808 24.76)
  1 (16.48 5.6808 24.76) (19.67 5.6768 27.19)
  1 (19.67 5.6768 27.19) (22.0625 5.675 29.0125)
  1 (22.0625 5.675 29.0125) (22.86 5.6757 29.62)
  1 (22.86 5.6757 29.62) (26.05 5.6797 32.05)
  1 (26.05 5.6797 32.05) (29.24 5.6857 34.48)
  1 (29.24 5.6857 34.48) (30.0375 5.6875 35.0875)
  1 (30.0375 5.6875 35.0875) (32.43 5.6968 36.91)
  1 (32.43 5.6968 36.91) (35.62 5.7108 39.34)
  1 (35.62 5.7108 39.34) (38.0125 5.7226 41.1625)
  1 (38.0125 5.7226 41.1625) (38.81 5.7279 41.77)
  1 (38.81 5.7279 41.77) (42 5.75 44.2)
  3 (14.0875 5.6851 22.9375) (14 5.6125 23)
  3 (22.0625 5.675 29.0125) (22 5.6375 29)
  3 (30.0375 5.6875 35.0875) (30 5.6625 35)
  3 (38.0125 5.7226 41.1625) (38 5.6875 41)
  fitting 0 (14.0875 5.6851 22.9375) (0.8 0 0.6) 0
  fitting 1 (14 5.6125 23) (0.8 0 0.6) 0
  fitting 0 (22.0625 5.675 29.0125) (0.8 0 0.6) 0
  fitting 1 (22 5.6375 29) (0.8 0 0.6) 0
  fitting 0 (30.0375 5.6875 35.0875) (0.8 0 0.6) 0
  fitting 1 (30 5.6625 35) (0.8 0 0.6) 0
  fitting 0 (38.0125 5.7226 41.1625) (0.8 0 0.6) 0
  fitting 1 (38 5.6875 41) (0.8 0 0.6) 0
== too short solved=false span shorter than 5 cm
)#"};

std::string_view constexpr ropeExpected{R"#(== Y ropes solved=true
  0 (9.988 5.6 20.016) (41.988 5.7 44.016)
  0 (10.012 5.6 19.984) (42.012 5.7 43.984)
  1 (10.1 7 19.9) (13.29 6.8603 22.33)
  1 (13.29 6.8603 22.33) (14.885 6.795 23.545)
  1 (14.885 6.795 23.545) (16.48 6.7658 24.76)
  1 (16.48 6.7658 24.76) (19.67 6.7153 27.19)
  1 (19.67 6.7153 27.19) (22.0625 6.6843 29.0125)
  1 (22.0625 6.6843 29.0125) (22.86 6.6862 29.62)
  1 (22.86 6.6862 29.62) (26.05 6.7006 32.05)
  1 (26.05 6.7006 32.05) (29.24 6.7254 34.48)
  1 (29.24 6.7254 34.48) (30.0375 6.7332 35.0875)
  1 (30.0375 6.7332 35.0875) (32.43 6.7936 36.91)
  1 (32.43 6.7936 36.91) (35.62 6.8832 39.34)
  1 (35.62 6.8832 39.34) (37.215 6.9319 40.555)
  1 (37.215 6.9319 40.555) (38.81 7.0183 41.77)
  1 (38.81 7.0183 41.77) (42 7.2 44.2)
  2 (10.1 6.6708 19.9) (14.0875 6.7014 22.9375)
  2 (14.0875 6.7014 22.9375) (14.885 6.795 23.545)
  2 (37.215 6.9319 40.555) (38.0125 6.8433 41.1625)
  2 (38.0125 6.8433 41.1625) (42 6.8377 44.2)
  3 (14.0875 6.7014 22.9375) (13.988 5.6125 23.016)
  3 (22.0625 6.6843 29.0125) (22.012 5.6375 28.984)
  3 (30.0375 6.7332 35.0875) (29.988 5.6625 35.016)
  3 (38.0125 6.8433 41.1625) (38.012 5.6875 40.984)
  fitting 2 (14.885 6.795 23.545) (0.8 0 0.6) 0
  fitting 2 (37.215 6.9319 40.555) (0.8 0 0.6) 0
  fitting 4 (26 5.65 32) (0.8 0 0.6) 0.04
  fitting 0 (14.0875 6.7014 22.9375) (0.8 0 0.6) 0 y
  fitting 1 (13.988 5.6125 23.016) (0.8 0 0.6) 0
  fitting 0 (22.0625 6.6843 29.0125) (0.8 0 0.6) 0
  fitting 1 (22.012 5.6375 28.984) (0.8 0 0.6) 0
  fitting 0 (30.0375 6.7332 35.0875) (0.8 0 0.6) 0
  fitting 1 (29.988 5.6625 35.016) (0.8 0 0.6) 0
  fitting 0 (38.0125 6.8433 41.1625) (0.8 0 0.6) 0 y
  fitting 1 (38.012 5.6875 40.984) (0.8 0 0.6) 0
== Y ropes in plan solved=true
  0 (9.988 5.6 20.016) (53.988 5.7 53.016)
  0 (10.012 5.6 19.984) (54.012 5.7 52.984)
  1 (10.1 7 19.9) (13.2927 6.7941 22.3218)
  1 (13.2927 6.7941 22.3218) (14.8891 6.6957 23.5327)
  1 (14.8891 6.6957 23.5327) (16.4855 6.6354 24.7436)
  1 (16.4855 6.6354 24.7436) (19.6782 6.5227 27.1655)
  1 (19.6782 6.5227 27.1655) (22.0727 6.4451 28.9818)
  1 (22.0727 6.4451 28.9818) (22.8709 6.434 29.5873)
  1 (22.8709 6.434 29.5873) (26.0636 6.396 32.0091)
  1 (26.0636 6.396 32.0091) (29.2564 6.3685 34.4309)
  1 (29.2564 6.3685 34.4309) (32.05 6.353 36.55)
  1 (32.05 6.353 36.55) (32.4491 6.3583 36.8527)
  1 (32.4491 6.3583 36.8527) (35.6418 6.4066 39.2745)
  1 (35.6418 6.4066 39.2745) (38.8345 6.4653 41.6964)
  1 (38.8345 6.4653 41.6964) (42.0273 6.5345 44.1182)
  1 (42.0273 6.5345 44.1182) (45.22 6.668 46.54)
  1 (45.22 6.668 46.54) (48.4127 6.8119 48.9618)
  1 (48.4127 6.8119 48.9618) (49.2109 6.8496 49.5673)
  1 (49.2109 6.8496 49.5673) (51.6055 7.0214 51.3836)
  1 (51.6055 7.0214 51.3836) (54 7.2 53.2)
  2 (9.8431 6.4343 19.3912) (10.6593 6.4383 20.1063)
  2 (10.6593 6.4383 20.1063) (11.4855 6.4423 20.8114)
  2 (11.4855 6.4423 20.8114) (12.3215 6.4463 21.5066)
  2 (12.3215 6.4463 21.5066) (13.1674 6.5294 22.1919)
  2 (13.1674 6.5294 22.1919) (14.0233 6.6126 22.8673)
  2 (14.0233 6.6126 22.8673) (14.8891 6.6957 23.5327)
  2 (49.2109 6.8496 49.5673) (50.0783 6.77 50.2311)
  2 (50.0783 6.77 50.2311) (50.9392 6.6905 50.9015)
  2 (50.9392 6.6905 50.9015) (51.7934 6.611 51.5785)
  2 (51.7934 6.611 51.5785) (52.641 6.6107 52.2621)
  2 (52.641 6.6107 52.2621) (53.482 6.6103 52.9524)
  2 (53.482 6.6103 52.9524) (54.3164 6.61 53.6493)
  3 (12.3215 6.4463 21.5066) (12.388 5.6055 21.816)
  3 (22.0727 6.4451 28.9818) (22.012 5.6273 28.984)
  3 (32.05 6.353 36.55) (31.988 5.65 36.516)
  3 (42.0273 6.5345 44.1182) (42.012 5.6727 43.984)
  3 (51.7934 6.611 51.5785) (51.588 5.6945 51.216)
  fitting 2 (14.8891 6.6957 23.5327) (0.8 0 0.6) 0
  fitting 2 (49.2109 6.8496 49.5673) (0.8 0 0.6) 0
  fitting 4 (27 5.6386 32.75) (0.8 0 0.6) 0.04
  fitting 4 (37 5.6614 40.25) (0.8 0 0.6) 0.04
  fitting 0 (12.3215 6.4463 21.5066) (0.8 0 0.6) 0 y
  fitting 1 (12.388 5.6055 21.816) (0.8 0 0.6) 0
  fitting 0 (22.0727 6.4451 28.9818) (0.8 0 0.6) 0
  fitting 1 (22.012 5.6273 28.984) (0.8 0 0.6) 0
  fitting 0 (32.05 6.353 36.55) (0.8 0 0.6) 0
  fitting 1 (31.988 5.65 36.516) (0.8 0 0.6) 0
  fitting 0 (42.0273 6.5345 44.1182) (0.8 0 0.6) 0
  fitting 1 (42.012 5.6727 43.984) (0.8 0 0.6) 0
  fitting 0 (51.7934 6.611 51.5785) (0.8 0 0.6) 0 y
  fitting 1 (51.588 5.6945 51.216) (0.8 0 0.6) 0
)#"};

std::string_view constexpr twoRopeExpected{R"#(== two messenger wires solved=true
  0 (9.97 5.6 20.04) (41.97 5.7 44.04)
  0 (10.03 5.6 19.96) (42.03 5.7 43.96)
  1 (10.1 7 19.9) (13.29 6.8382 22.33)
  1 (13.29 6.8382 22.33) (14.885 6.7612 23.545)
  1 (14.885 6.7612 23.545) (16.48 6.7421 24.76)
  1 (16.48 6.7421 24.76) (19.67 6.7116 27.19)
  1 (19.67 6.7116 27.19) (22.0625 6.6957 29.0125)
  1 (22.0625 6.6957 29.0125) (22.86 6.6972 29.62)
  1 (22.86 6.6972 29.62) (26.05 6.7096 32.05)
  1 (26.05 6.7096 32.05) (29.24 6.7326 34.48)
  1 (29.24 6.7326 34.48) (30.0375 6.7399 35.0875)
  1 (30.0375 6.7399 35.0875) (32.43 6.7824 36.91)
  1 (32.43 6.7824 36.91) (35.62 6.8482 39.34)
  1 (35.62 6.8482 39.34) (37.215 6.885 40.555)
  1 (37.215 6.885 40.555) (38.81 6.9874 41.77)
  1 (38.81 6.9874 41.77) (42 7.2 44.2)
  2 (10.1 6.4734 19.9) (14.0875 6.4941 22.9375)
  2 (14.0875 6.4941 22.9375) (14.885 6.5112 23.545)
  1 (14.885 6.5112 23.545) (16.48 6.4421 24.76)
  1 (16.48 6.4421 24.76) (19.67 6.4116 27.19)
  1 (19.67 6.4116 27.19) (22.0625 6.3957 29.0125)
  1 (22.0625 6.3957 29.0125) (22.86 6.3972 29.62)
  1 (22.86 6.3972 29.62) (26.05 6.4096 32.05)
  1 (26.05 6.4096 32.05) (29.24 6.4326 34.48)
  1 (29.24 6.4326 34.48) (30.0375 6.4399 35.0875)
  1 (30.0375 6.4399 35.0875) (32.43 6.4824 36.91)
  1 (32.43 6.4824 36.91) (35.62 6.5482 39.34)
  1 (35.62 6.5482 39.34) (37.215 6.635 40.555)
  2 (37.215 6.635 40.555) (38.0125 6.623 41.1625)
  2 (38.0125 6.623 41.1625) (42 6.6273 44.2)
  3 (14.0875 6.4941 22.9375) (13.97 5.6125 23.04)
  3 (22.0625 6.3957 29.0125) (22.03 5.6375 28.96)
  4 (22.0625 6.3957 29.0125) (22.0625 6.6957 29.0125)
  3 (30.0375 6.4399 35.0875) (29.97 5.6625 35.04)
  4 (30.0375 6.4399 35.0875) (30.0375 6.7399 35.0875)
  3 (38.0125 6.623 41.1625) (38.03 5.6875 40.96)
  fitting 2 (14.885 6.5112 23.545) (0.8 0 0.6) 0
  fitting 2 (37.215 6.635 40.555) (0.8 0 0.6) 0
  fitting 4 (26 5.65 32) (0.8 0 0.6) 0.1
  fitting 0 (14.0875 6.4941 22.9375) (0.8 0 0.6) 0 y
  fitting 1 (13.97 5.6125 23.04) (0.8 0 0.6) 0
  fitting 0 (22.0625 6.3957 29.0125) (0.8 0 0.6) 0
  fitting 1 (22.03 5.6375 28.96) (0.8 0 0.6) 0
  fitting 3 (22.0625 6.5457 29.0125) (0.8 0 0.6) 0
  fitting 0 (30.0375 6.4399 35.0875) (0.8 0 0.6) 0
  fitting 1 (29.97 5.6625 35.04) (0.8 0 0.6) 0
  fitting 3 (30.0375 6.5899 35.0875) (0.8 0 0.6) 0
  fitting 0 (38.0125 6.623 41.1625) (0.8 0 0.6) 0 y
  fitting 1 (38.03 5.6875 40.96) (0.8 0 0.6) 0
== two messenger wires to an anchor solved=true
  0 (9.97 5.6 20.04) (11.57 5.5809 21.24)
  0 (11.57 5.5809 21.24) (13.17 5.5656 22.44)
  0 (13.17 5.5656 22.44) (14.77 5.5539 23.64)
  0 (14.77 5.5539 23.64) (16.37 5.5458 24.84)
  0 (16.37 5.5458 24.84) (17.97 5.5415 26.04)
  0 (17.97 5.5415 26.04) (19.57 5.5408 27.24)
  0 (19.57 5.5408 27.24) (21.17 5.5438 28.44)
  0 (21.17 5.5438 28.44) (22.77 5.5504 29.64)
  0 (22.77 5.5504 29.64) (24.37 5.5608 30.84)
  0 (24.37 5.5608 30.84) (25.97 5.5748 32.04)
  0 (25.97 5.5748 32.04) (27.57 5.5925 33.24)
  0 (27.57 5.5925 33.24) (29.17 5.6139 34.44)
  0 (29.17 5.6139 34.44) (30.77 5.6389 35.64)
  0 (30.77 5.6389 35.64) (32.37 5.6676 36.84)
  0 (32.37 5.6676 36.84) (33.97 5.7 38.04)
  0 (10.03 5.6 19.96) (11.63 5.5809 21.16)
  0 (11.63 5.5809 21.16) (13.23 5.5656 22.36)
  0 (13.23 5.5656 22.36) (14.83 5.5539 23.56)
  0 (14.83 5.5539 23.56) (16.43 5.5458 24.76)
  0 (16.43 5.5458 24.76) (18.03 5.5415 25.96)
  0 (18.03 5.5415 25.96) (19.63 5.5408 27.16)
  0 (19.63 5.5408 27.16) (21.23 5.5438 28.36)
  0 (21.23 5.5438 28.36) (22.83 5.5504 29.56)
  0 (22.83 5.5504 29.56) (24.43 5.5608 30.76)
  0 (24.43 5.5608 30.76) (26.03 5.5748 31.96)
  0 (26.03 5.5748 31.96) (27.63 5.5925 33.16)
  0 (27.63 5.5925 33.16) (29.23 5.6139 34.36)
  0 (29.23 5.6139 34.36) (30.83 5.6389 35.56)
  0 (30.83 5.6389 35.56) (32.43 5.6676 36.76)
  0 (32.43 5.6676 36.76) (34.03 5.7 37.96)
  1 (10.1 7 19.9) (11.6933 6.995 21.12)
  1 (11.6933 6.995 21.12) (13.2867 6.9927 22.34)
  1 (13.2867 6.9927 22.34) (14.88 6.9929 23.56)
  1 (14.88 6.9929 23.56) (16.4733 6.9958 24.78)
  1 (16.4733 6.9958 24.78) (18.0667 7.0013 26)
  1 (18.0667 7.0013 26) (19.66 7.0094 27.22)
  1 (19.66 7.0094 27.22) (21.2533 7.0201 28.44)
  1 (21.2533 7.0201 28.44) (22.8467 7.0334 29.66)
  1 (22.8467 7.0334 29.66) (24.44 7.0494 30.88)
  1 (24.44 7.0494 30.88) (26.0333 7.068 32.1)
  1 (26.0333 7.068 32.1) (27.6267 7.0891 33.32)
  1 (27.6267 7.0891 33.32) (29.22 7.1129 34.54)
  1 (29.22 7.1129 34.54) (30.8133 7.1393 35.76)
  1 (30.8133 7.1393 35.76) (32.4067 7.1684 36.98)
  1 (32.4067 7.1684 36.98) (34 7.2 38.2)
  1 (10.2 6.6 19.8) (11.7867 6.575 21.0333)
  1 (11.7867 6.575 21.0333) (13.3733 6.5527 22.2667)
  1 (13.3733 6.5527 22.2667) (14.96 6.5329 23.5)
  1 (14.96 6.5329 23.5) (16.5467 6.5158 24.7333)
  1 (16.5467 6.5158 24.7333) (18.1333 6.5013 25.9667)
  1 (18.1333 6.5013 25.9667) (19.72 6.4894 27.2)
  1 (19.72 6.4894 27.2) (21.3067 6.4801 28.4333)
  1 (21.3067 6.4801 28.4333) (22.8933 6.4734 29.6667)
  1 (22.8933 6.4734 29.6667) (24.48 6.4694 30.9)
  1 (24.48 6.4694 30.9) (26.0667 6.468 32.1333)
  1 (26.0667 6.468 32.1333) (27.6533 6.4691 33.3667)
  1 (27.6533 6.4691 33.3667) (29.24 6.4729 34.6)
  1 (29.24 6.4729 34.6) (30.8267 6.4793 35.8333)
  1 (30.8267 6.4793 35.8333) (32.4133 6.4884 37.0667)
  1 (32.4133 6.4884 37.0667) (34 6.5 38.3)
== two messenger wires, the lower one anchored at the end solved=true
  0 (9.97 5.6 20.04) (11.57 5.5809 21.24)
  0 (11.57 5.5809 21.24) (13.17 5.5656 22.44)
  0 (13.17 5.5656 22.44) (14.77 5.5539 23.64)
  0 (14.77 5.5539 23.64) (16.37 5.5458 24.84)
  0 (16.37 5.5458 24.84) (17.97 5.5415 26.04)
  0 (17.97 5.5415 26.04) (19.57 5.5408 27.24)
  0 (19.57 5.5408 27.24) (21.17 5.5438 28.44)
  0 (21.17 5.5438 28.44) (22.77 5.5504 29.64)
  0 (22.77 5.5504 29.64) (24.37 5.5608 30.84)
  0 (24.37 5.5608 30.84) (25.97 5.5748 32.04)
  0 (25.97 5.5748 32.04) (27.57 5.5925 33.24)
  0 (27.57 5.5925 33.24) (29.17 5.6139 34.44)
  0 (29.17 5.6139 34.44) (30.77 5.6389 35.64)
  0 (30.77 5.6389 35.64) (32.37 5.6676 36.84)
  0 (32.37 5.6676 36.84) (33.97 5.7 38.04)
  0 (10.03 5.6 19.96) (11.63 5.5809 21.16)
  0 (11.63 5.5809 21.16) (13.23 5.5656 22.36)
  0 (13.23 5.5656 22.36) (14.83 5.5539 23.56)
  0 (14.83 5.5539 23.56) (16.43 5.5458 24.76)
  0 (16.43 5.5458 24.76) (18.03 5.5415 25.96)
  0 (18.03 5.5415 25.96) (19.63 5.5408 27.16)
  0 (19.63 5.5408 27.16) (21.23 5.5438 28.36)
  0 (21.23 5.5438 28.36) (22.83 5.5504 29.56)
  0 (22.83 5.5504 29.56) (24.43 5.5608 30.76)
  0 (24.43 5.5608 30.76) (26.03 5.5748 31.96)
  0 (26.03 5.5748 31.96) (27.63 5.5925 33.16)
  0 (27.63 5.5925 33.16) (29.23 5.6139 34.36)
  0 (29.23 5.6139 34.36) (30.83 5.6389 35.56)
  0 (30.83 5.6389 35.56) (32.43 5.6676 36.76)
  0 (32.43 5.6676 36.76) (34.03 5.7 37.96)
  1 (10.1 7 19.9) (11.6933 6.995 21.12)
  1 (11.6933 6.995 21.12) (13.2867 6.9927 22.34)
  1 (13.2867 6.9927 22.34) (14.88 6.9929 23.56)
  1 (14.88 6.9929 23.56) (16.4733 6.9958 24.78)
  1 (16.4733 6.9958 24.78) (18.0667 7.0013 26)
  1 (18.0667 7.0013 26) (19.66 7.0094 27.22)
  1 (19.66 7.0094 27.22) (21.2533 7.0201 28.44)
  1 (21.2533 7.0201 28.44) (22.8467 7.0334 29.66)
  1 (22.8467 7.0334 29.66) (24.44 7.0494 30.88)
  1 (24.44 7.0494 30.88) (26.0333 7.068 32.1)
  1 (26.0333 7.068 32.1) (27.6267 7.0891 33.32)
  1 (27.6267 7.0891 33.32) (29.22 7.1129 34.54)
  1 (29.22 7.1129 34.54) (30.8133 7.1393 35.76)
  1 (30.8133 7.1393 35.76) (32.4067 7.1684 36.98)
  1 (32.4067 7.1684 36.98) (34 7.2 38.2)
  1 (10.1 6.7 19.9) (11.6933 6.6684 21.1267)
  1 (11.6933 6.6684 21.1267) (13.2867 6.6393 22.3533)
  1 (13.2867 6.6393 22.3533) (14.88 6.6129 23.58)
  1 (14.88 6.6129 23.58) (16.4733 6.5891 24.8067)
  1 (16.4733 6.5891 24.8067) (18.0667 6.568 26.0333)
  1 (18.0667 6.568 26.0333) (19.66 6.5494 27.26)
  1 (19.66 6.5494 27.26) (21.2533 6.5334 28.4867)
  1 (21.2533 6.5334 28.4867) (22.8467 6.5201 29.7133)
  1 (22.8467 6.5201 29.7133) (24.44 6.5094 30.94)
  1 (24.44 6.5094 30.94) (26.0333 6.5013 32.1667)
  1 (26.0333 6.5013 32.1667) (27.6267 6.4958 33.3933)
  1 (27.6267 6.4958 33.3933) (29.22 6.4929 34.62)
  1 (29.22 6.4929 34.62) (30.8133 6.4927 35.8467)
  1 (30.8133 6.4927 35.8467) (32.4067 6.495 37.0733)
  1 (32.4067 6.495 37.0733) (34 6.5 38.3)
)#"};

std::string_view constexpr crossingsExpected{R"#(== two wires over two
  found (9.35 5.6 0) (1 0 0) gap=0.015 spread=false last=(0 0 0)
  found (10.07 5.6 0.08) (1 0 0) gap=0.0154 spread=false last=(0 0 0)
  point (9 5.6 0) (1 0 0) gap=0.015
  point (9.7 5.6 0) (1 0 0) gap=0.015
  point (9.72 5.6 0.08) (1 0 0) gap=0.0154
  point (10.42 5.6 0.08) (1 0 0) gap=0.0154
  group (9.35 5.6 0) (1 0 0) gap=0.015 spread=false last=(0 0 0)
  group (10.07 5.6 0.08) (1 0 0) gap=0.0154 spread=false last=(0 0 0)
== the two wires under
  point (9 5.615 0) (0.9939 0 0.1104) gap=-0.015
  point (9.72 5.6154 0.08) (0.9939 0 0.1104) gap=-0.0154
  point (9.7 5.615 0) (0.9939 0 0.1104) gap=-0.015
  point (10.42 5.6154 0.08) (0.9939 0 0.1104) gap=-0.0154
  group (9.36 5.6152 0.04) (0.9939 0 0.1104) gap=0.0154 spread=false last=(0 0 0)
  group (10.06 5.6152 0.04) (0.9939 0 0.1104) gap=0.0154 spread=false last=(0 0 0)
== a wire over and back
  found (12.5 5.6 0) (1 0 0) gap=0.01 spread=false last=(0 0 0)
  found (20 5.6 0) (1 0 0) gap=0.0025 spread=false last=(0 0 0)
  found (12.9 5.6 0.08) (1 0 0) gap=0.0108 spread=false last=(0 0 0)
  found (19.2 5.6 0.08) (1 0 0) gap=0.0045 spread=false last=(0 0 0)
  point (12.5 5.6 0) (1 0 0) gap=0.01
  point (20 5.6 0) (1 0 0) gap=0.0025
  point (12.9 5.6 0.08) (1 0 0) gap=0.0108
  point (19.2 5.6 0.08) (1 0 0) gap=0.0045
  group (12.5 5.6 0) (1 0 0) gap=0.01 spread=true last=(20 5.6 0)
  group (12.9 5.6 0.08) (1 0 0) gap=0.0108 spread=true last=(19.2 5.6 0.08)
== over the joint of two pieces
  found (20 5.6 0) (1 0 0) gap=0.01 spread=false last=(0 0 0)
  found (20 5.6 0.08) (1 0 0) gap=0.01 spread=false last=(0 0 0)
  point (20 5.6 0) (1 0 0) gap=0.01
  point (20 5.6 0.08) (1 0 0) gap=0.01
  group (20 5.6 0) (1 0 0) gap=0.01 spread=false last=(0 0 0)
  group (20 5.6 0.08) (1 0 0) gap=0.01 spread=false last=(0 0 0)
== two wires far from each other
  found (11 5.6 0) (1 0 0) gap=0.01 spread=false last=(0 0 0)
  found (51 5.6 0) (1 0 0) gap=0.01 spread=false last=(0 0 0)
  found (11.08 5.6 0.08) (1 0 0) gap=0.01 spread=false last=(0 0 0)
  found (51.08 5.6 0.08) (1 0 0) gap=0.01 spread=false last=(0 0 0)
  point (11 5.6 0) (1 0 0) gap=0.01
  point (51 5.6 0) (1 0 0) gap=0.01
  point (11.08 5.6 0.08) (1 0 0) gap=0.01
  point (51.08 5.6 0.08) (1 0 0) gap=0.01
  group (11 5.6 0) (1 0 0) gap=0.01 spread=false last=(0 0 0)
  group (51 5.6 0) (1 0 0) gap=0.01 spread=false last=(0 0 0)
  group (11.08 5.6 0.08) (1 0 0) gap=0.01 spread=false last=(0 0 0)
  group (51.08 5.6 0.08) (1 0 0) gap=0.01 spread=false last=(0 0 0)
== too high, beside and level
)#"};

void checkLines(std::string const &actual, std::string_view const expected) {
	std::istringstream actualStream{actual};
	std::istringstream expectedStream{std::string{expected}};
	std::string actualLine;
	std::string expectedLine;
	int number{0};
	while (std::getline(expectedStream, expectedLine)) {
		++number;
		CAPTURE(number);
		REQUIRE(static_cast<bool>(std::getline(actualStream, actualLine)));
		CHECK(actualLine == expectedLine);
	}
	CHECK_FALSE(static_cast<bool>(std::getline(actualStream, actualLine)));
}

} // namespace

TEST_CASE("catenary network: the types read from their files and what is wrong with them") {
	checkLines(dumpTypes(), typesExpected);
}

TEST_CASE("catenary network: the elements of spans without Y ropes") {
	checkLines(dumpSpans(plainSpans()), plainExpected);
}

TEST_CASE("catenary network: the elements of spans with Y ropes") {
	checkLines(dumpSpans(ropeSpans()), ropeExpected);
}

TEST_CASE("catenary network: the elements of spans with two messenger wires") {
	checkLines(dumpSpans(twoRopeSpans()), twoRopeExpected);
}

TEST_CASE("catenary network: the crossings of the wires of two spans") {
	checkLines(dumpCrossings(), crossingsExpected);
}
