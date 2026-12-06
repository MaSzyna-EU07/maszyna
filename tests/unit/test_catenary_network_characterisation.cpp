#include "stdafx.h"
#include "doctest.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <format>
#include <fstream>
#include <sstream>
#include <string>
#include <system_error>
#include <vector>

#include "world/catenary_network.h"

// what the catalogue of the types of the catenary reads from a type file (type_registry::find, data/traction_<symbol>.txt)
// with everything it reports about one, and the wires, ropes, hangers and fittings build_geometry puts into a span
// (world/catenary_network.cpp). Both are compared as text, so that the two can be restructured without changing them.
// The points of the geometry are compared to a micrometre: the compilers may differ in the last bits of the sums

namespace {

// a folder of data files in the build folder, removed when the test is through with it
class DataFolder {
  public:
	explicit DataFolder(std::string const &Name) : path(std::filesystem::path{EU07_UNIT_TESTS_SCRATCH} / Name) {
		std::error_code ignored;
		std::filesystem::remove_all(path, ignored);
		std::filesystem::create_directories(path);
	}
	DataFolder(DataFolder const &) = delete;
	DataFolder &operator=(DataFolder const &) = delete;
	~DataFolder() {
		std::error_code ignored;
		std::filesystem::remove_all(path, ignored);
	}
	void write(std::string const &Name, std::string const &Text) const {
		std::ofstream file{path / Name, std::ios::binary};
		file << Text;
	}
	std::string directory() const {
		return path.generic_string();
	}

  private:
	std::filesystem::path path;
};

std::string wire(catenary::wire_data const &Wire) {
	return std::format("{} {} {} {}", Wire.mass, Wire.diameter, Wire.area, Wire.modulus);
}

std::string dump(catenary::network_definition const &Definition) {
	auto const &type{Definition.type};
	auto text{std::format("  type [{}] code={} contact={}x{} tension={} messenger={}x{} tension={} y_tension={} y_mass={}\n", type.symbol, type.code, type.contact_count, type.contact_mass,
	                      type.contact_tension, type.messenger_count, type.messenger_mass, type.messenger_tension, type.y_tension, type.y_mass)};
	text += std::format("  height={} hanger_mass={} stack={} y_junction_drop={} y_hanger_drop={} y_length=", type.structure_height, type.hanger_mass, type.messenger_stack, type.y_junction_drop,
	                    type.y_hanger_drop);
	for (auto const &[span, length] : type.y_length_by_span) {
		text += std::format("[{} {}]", span, length);
	}
	text += std::format("\n  hanger_table=[{}] contact_spacing={} y_plan_offset={}\n", Definition.hanger_table, Definition.contact_spacing, Definition.y_plan_offset);
	text += std::format("  wires: contact=[{}] messenger=[{}] y=[{}] hanger=[{}]\n", wire(Definition.contact_wire), wire(Definition.messenger_wire), wire(Definition.y_wire),
	                    wire(Definition.hanger_wire));
	return text;
}

struct TypeFile {
	std::string symbol;
	std::string text;
};

// the types asked for one after another from a folder with the files given; an empty Tables leaves the folder without its tables
std::string loaded(std::string const &Folder, std::string const &Tables, std::vector<TypeFile> const &Files, std::vector<std::string> const &Asked) {
	DataFolder const folder{Folder};
	if (false == Tables.empty()) {
		folder.write("traction_tables.txt", Tables);
	}
	for (auto const &file : Files) {
		folder.write("traction_" + file.symbol + ".txt", file.text);
	}
	catenary::type_registry registry;
	std::vector<std::string> errors;
	registry.on_error = [&errors](std::string const &Message) { errors.push_back(Message); };
	registry.directory(folder.directory());
	auto const prefix{folder.directory() + "/"};
	std::string text;
	for (auto const &symbol : Asked) {
		errors.clear();
		auto const *definition{registry.find(symbol)};
		text += "== " + symbol + "\n" + (definition != nullptr ? dump(*definition) : "  none\n");
		for (auto error : errors) {
			for (auto at{error.find(prefix)}; at != std::string::npos; at = error.find(prefix, at)) {
				error.replace(at, prefix.size(), "<data>/");
			}
			text += "  error " + error + "\n";
		}
	}
	return text;
}

std::string const tables{"// the wires and the tables of the hangers\n"
                         "wire Djp100 0.89 12.0 100 120\n"
                         "wire C120 1.06 14.0 117\n"
                         "wire L10 0.09 4.1\n"
                         "wire Bz35 0.31 7.5\n"
                         "spacing T1 60 5 10 10 10 10 10 5\n"
                         "spacing T1 50 5 10 10 10 10 5\n"
                         "length T1 60 1.2 1.1 1.0\n"};

std::string const complete{"{\n"
                           "traction_code: 21\n"
                           "contact_wire_num: 2\n"
                           "catenary_wire_num: 1\n"
                           "contact_wire: Djp100\n"
                           "catenary_wire: C120\n"
                           "catenary_tension: 1590 // daN\n"
                           "contact_wire_spacing: 0.1\n"
                           "catenary_stack: 0.3\n"
                           "hanger_mass: 0.35\n"
                           "height: 1.7\n"
                           "y_hanger_correction: 0.02\n"
                           "y_junction_drop: 0.25\n"
                           "y_plan_offset: 0.3\n"
                           "contact_tension: 2000\n"
                           "hanger_wire: Bz35\n"
                           "y_tension: 210\n"
                           "y_wire: Bz35\n"
                           "y_length: 55 14 65 18\n"
                           "hanger_table: T1\n"
                           "}\n"};

std::string const least{"contact_wire_num: 1\n"
                        "catenary_wire_num: 1\n"
                        "contact_wire: Djp100\n"
                        "catenary_wire: C120\n"
                        "catenary_tension: 1590\n"
                        "height: 1.4\n"
                        "hanger_table: T1\n"};

// Text with the line of the entry Key replaced by Line (added when there is none, taken out when Line is empty)
std::string changed(std::string const &Text, std::string const &Key, std::string const &Line) {
	std::string result;
	auto found{false};
	std::istringstream stream{Text};
	for (std::string line; std::getline(stream, line);) {
		if (false == line.starts_with(Key + ":")) {
			result += line + "\n";
			continue;
		}
		found = true;
		if (false == Line.empty()) {
			result += Line + "\n";
		}
	}
	if (false == found && false == Line.empty()) {
		result += Line + "\n";
	}
	return result;
}

std::vector<TypeFile> goodTypes() {
	std::vector<TypeFile> files;
	files.emplace_back("complete", complete);
	files.emplace_back("least", least);
	files.emplace_back("spaced", "  contact_wire_num  :  1  \n\tcatenary_wire_num\t:\t2\t\ncontact_wire:Djp100\ncatenary_wire : C120 // the rope\n// height: 9\ncatenary_tension: 3180\nheight: 1.4\r\nhanger_table: T1\n");
	files.emplace_back("twice", least + "height: 2.5\ncontact_wire_num: 2\n");
	files.emplace_back("fractions", changed(changed(changed(least, "contact_wire_num", "contact_wire_num: 1.9"), "catenary_wire_num", "catenary_wire_num: 2.2"), "traction_code", "traction_code: 7.8"));
	files.emplace_back("tails", changed(changed(least, "height", "height: 1.5m"), "catenary_tension", "catenary_tension: 1590 daN"));
	files.emplace_back("emptyoptional", least + "traction_code:\ncatenary_stack:\ncontact_tension:\ny_tension:\nhanger_wire:\n");
	files.emplace_back("hangerwire", least + "hanger_wire: C120\n");
	files.emplace_back("nohangerwire", least + "hanger_wire: Unknown\n");
	files.emplace_back("noy", changed(complete, "y_tension", "y_tension: 0"));
	files.emplace_back("negativey", changed(changed(changed(complete, "y_tension", "y_tension: -5"), "y_wire", ""), "y_length", ""));
	files.emplace_back("unsorted", changed(complete, "y_length", "y_length: 45 12 65 18 55 14 0 0"));
	files.emplace_back("ystops", changed(complete, "y_length", "y_length: 55 14 x 65 18"));
	return files;
}

std::vector<TypeFile> badTypes() {
	std::vector<TypeFile> files;
	files.emplace_back("empty", "");
	files.emplace_back("nocolons", "contact_wire_num 1\nheight = 1.4\n");
	files.emplace_back("notnumbers", changed(changed(changed(changed(least, "contact_wire_num", "contact_wire_num: two"), "height", "height: x"), "catenary_stack", "catenary_stack: abc"), "traction_code",
	                                         "traction_code: -"));
	files.emplace_back("emptyrequired", changed(changed(changed(least, "height", "height:"), "contact_wire", "contact_wire:"), "hanger_table", "hanger_table:   "));
	files.emplace_back("wires", changed(changed(least, "contact_wire", "contact_wire: Nope"), "catenary_wire", ""));
	files.emplace_back("ynotnumber", changed(complete, "y_tension", "y_tension: tight"));
	files.emplace_back("ynowire", changed(complete, "y_wire", ""));
	files.emplace_back("ybadwire", changed(complete, "y_wire", "y_wire: Nope"));
	files.emplace_back("ynolength", changed(complete, "y_length", ""));
	files.emplace_back("yemptylength", changed(complete, "y_length", "y_length:"));
	files.emplace_back("yoddlength", changed(complete, "y_length", "y_length: 55 14 65"));
	files.emplace_back("ytight", changed(complete, "y_tension", "y_tension: 1590"));
	files.emplace_back("ytighter", changed(changed(changed(complete, "y_tension", "y_tension: 2000"), "y_wire", ""), "y_length", "y_length: 1"));
	files.emplace_back("notable", changed(least, "hanger_table", ""));
	files.emplace_back("badtable", changed(least, "hanger_table", "hanger_table: T2"));
	files.emplace_back("tablecolon", changed(least, "hanger_table", "hanger_table: T1: the first"));
	files.emplace_back("counts", changed(changed(changed(least, "contact_wire_num", "contact_wire_num: 3"), "catenary_wire_num", "catenary_wire_num: 0"), "catenary_tension", "catenary_tension: 0"));
	files.emplace_back("counts2", changed(changed(changed(least, "contact_wire_num", "contact_wire_num: 0"), "catenary_wire_num", "catenary_wire_num: 3"), "catenary_tension", "catenary_tension: -1"));
	files.emplace_back("countsafter", changed(changed(least, "contact_wire_num", "contact_wire_num: 3"), "height", ""));
	return files;
}

std::vector<std::string> symbols(std::vector<TypeFile> const &Files) {
	std::vector<std::string> names;
	for (auto const &file : Files) {
		names.push_back(file.symbol);
	}
	return names;
}

std::string number(double const Value) {
	auto rounded{std::round(Value * 1e6) / 1e6};
	if (rounded == 0.0) {
		rounded = 0.0; // no minus zero
	}
	auto text{std::format("{:.6f}", rounded)};
	text.erase(text.find_last_not_of('0') + 1);
	if (text.back() == '.') {
		text.pop_back();
	}
	return text;
}

std::string point(catenary::vec3 const &Point) {
	return std::format("{},{},{}", number(Point.x), number(Point.y), number(Point.z));
}

std::string dump(catenary::span_geometry const &Geometry) {
	std::array<std::string, 5> const elements{"contact", "messenger", "y_rope", "hanger", "link"};
	std::array<std::string, 4> const fittings{"rope_clamp", "wire_clamp", "y_clamp", "link_clamp"};
	std::string text;
	for (auto const &element : Geometry.elements) {
		text += std::format("  {} {} -> {}\n", elements[static_cast<std::size_t>(element.kind)], point(element.from), point(element.to));
	}
	for (auto const &fitting : Geometry.fittings) {
		text += std::format("  at {} {} along {}\n", fittings[static_cast<std::size_t>(fitting.kind)], point(fitting.position), point(fitting.along));
	}
	return text;
}

// a net with one contact wire under one messenger wire
catenary::network_definition plainNet() {
	catenary::network_definition definition;
	definition.type.symbol = "plain";
	definition.type.contact_count = 1;
	definition.type.messenger_tension = 15900.0;
	definition.type.hanger_mass = 0.35;
	return definition;
}

// a net with two contact wires and a Y rope at the supports of the spans from 55 m
catenary::network_definition yNet() {
	auto definition{plainNet()};
	definition.type.symbol = "withY";
	definition.type.contact_count = 2;
	definition.type.y_tension = 2100.0;
	definition.type.y_mass = 0.31;
	definition.type.y_hanger_drop = 0.02;
	definition.type.y_length_by_span = {{65.0, 18.0}, {55.0, 14.0}};
	definition.contact_spacing = 0.1;
	return definition;
}

// a net with two messenger wires, the lower one clamped under the upper one
catenary::network_definition twoRopeNet() {
	auto definition{yNet()};
	definition.type.symbol = "twoRopes";
	definition.type.messenger_count = 2;
	definition.type.messenger_tension = 31800.0;
	definition.type.y_tension = 15900.0;
	definition.type.y_mass = 1.06;
	definition.type.structure_height = 1.4;
	definition.type.messenger_stack = 0.3;
	definition.type.y_junction_drop = 0.25;
	return definition;
}

catenary::span_points between(catenary::vec3 const &From, catenary::vec3 const &To, double const HeightStart, double const HeightEnd) {
	catenary::span_points points{};
	points.contact_start = From;
	points.contact_end = To;
	points.messenger_start = {From.x, From.y + HeightStart, From.z};
	points.messenger_end = {To.x, To.y + HeightEnd, To.z};
	return points;
}

struct Drawing {
	std::string name;
	catenary::network_definition definition;
	std::vector<double> gaps;
	catenary::span_points points;
	bool yStart{true};
	bool yEnd{true};
	double fallback{0.05};
};

std::string drawn(std::vector<Drawing> const &Cases) {
	std::string text;
	for (auto const &item : Cases) {
		text += "== " + item.name + "\n";
		catenary::span_solution solution;
		std::string error;
		if (false == catenary::solve_span_points(item.definition, item.gaps, item.points, item.yStart, item.yEnd, solution, error)) {
			text += "  not solved: " + error + "\n";
			continue;
		}
		catenary::span_geometry geometry;
		catenary::build_geometry(item.definition, solution, item.points, item.fallback, geometry);
		text += dump(geometry);
	}
	return text;
}

std::vector<double> const gaps60{3.0, 3.0, 8.0, 8.0, 8.0, 8.0, 8.0, 8.0, 3.0, 3.0};

std::vector<Drawing> wireCases() {
	std::vector<Drawing> cases;
	cases.push_back({"one contact wire along the x axis", plainNet(), {5.0, 10.0, 10.0, 10.0, 10.0, 10.0, 5.0}, between({0.0, 5.0, 0.0}, {60.0, 5.3, 0.0}, 1.7, 1.7)});
	auto skew{between({10.0, 5.0, -20.0}, {46.0, 5.4, 28.0}, 1.5, 1.9)};
	skew.messenger_start.x += 0.2;
	skew.messenger_start.z -= 0.1;
	skew.messenger_end.x -= 0.15;
	cases.emplace_back("two contact wires askew, the messenger wire off their axis", yNet(), gaps60, skew, false, false);
	auto narrow{yNet()};
	narrow.contact_spacing = 0.0;
	cases.push_back({"two contact wires as far apart as the scenery says", narrow, {5.0, 10.0, 10.0, 10.0, 5.0}, between({0.0, 5.0, 0.0}, {0.0, 5.0, -40.0}, 1.7, 1.7), true, true, 0.04});
	auto sagging{yNet()};
	sagging.type.contact_tension = 20000.0;
	cases.push_back({"a span without hangers, the contact wires sagging", sagging, {}, between({0.0, 5.0, 0.0}, {30.0, 5.6, 0.0}, 1.7, 0.9)});
	cases.push_back({"a span without hangers, the tension of the contact wires not known", plainNet(), {}, between({0.0, 5.0, 0.0}, {20.0, 5.0, 5.0}, 1.2, 0.3)});
	cases.push_back({"the messenger wire down at the contact wire at one end", plainNet(), {5.0, 10.0, 10.0, 10.0, 10.0, 10.0, 5.0}, between({0.0, 5.0, 0.0}, {60.0, 5.0, 0.0}, 0.0, 1.7)});
	cases.push_back({"a span shorter than a metre", plainNet(), {0.4, 0.4}, between({0.0, 5.0, 0.0}, {0.6, 5.0, 0.5}, 1.7, 1.7)});
	return cases;
}

std::vector<Drawing> yCases() {
	std::vector<Drawing> cases;
	auto const straight{between({0.0, 5.0, 0.0}, {60.0, 5.0, 0.0}, 1.7, 1.7)};
	cases.emplace_back("Y ropes at both supports", yNet(), gaps60, straight);
	cases.emplace_back("a Y rope at the second support only, the span askew", yNet(), gaps60, between({5.0, 6.0, 5.0}, {53.0, 6.5, 41.0}, 1.6, 1.8), false, true);
	auto one{yNet()};
	one.type.contact_count = 1;
	one.type.y_hanger_drop = 0.0;
	cases.emplace_back("a Y rope at the first support only, over one contact wire", one, gaps60, straight, true, false);
	return cases;
}

std::vector<Drawing> ropeCases() {
	std::vector<Drawing> cases;
	std::vector<double> const gaps{2.5, 3.0, 3.0, 9.0, 9.0, 9.0, 9.0, 9.0, 9.0, 3.0, 2.0, 2.5};
	auto const straight{between({0.0, 5.0, 0.0}, {70.0, 5.2, 0.0}, 1.4, 1.4)};
	cases.emplace_back("two messenger wires", twoRopeNet(), gaps, straight);
	cases.emplace_back("two messenger wires, the lower one let go at the first support", twoRopeNet(), gaps, straight, false, true);
	auto anchored{straight};
	anchored.messenger2_start_set = true;
	anchored.messenger2_start = {0.0, 6.3, 0.4};
	anchored.messenger2_end_set = true;
	anchored.messenger2_end = {70.0, 6.0, -0.3};
	cases.emplace_back("two messenger wires, the lower one ending apart from the upper one", twoRopeNet(), gaps, anchored, false, false);
	anchored.messenger2_end_set = false;
	cases.emplace_back("two messenger wires, the lower one ending apart at the first support, a Y rope at the second", twoRopeNet(), gaps, anchored, false, true);
	auto touching{twoRopeNet()};
	touching.type.messenger_stack = 0.0;
	touching.type.y_junction_drop = 0.0;
	cases.emplace_back("two messenger wires with no gap between them", touching, gaps, straight);
	cases.push_back({"two messenger wires in a span without hangers, the lower one ending apart", twoRopeNet(), {}, anchored});
	return cases;
}

// two spans meeting at a support at an angle, the Y rope led round the bend of the messenger wire
std::string drawnRound(catenary::network_definition const &Definition) {
	auto const first{between({0.0, 5.0, 0.0}, {60.0, 5.0, 0.0}, 1.7, 1.7)};
	auto const second{between({60.0, 5.0, 0.0}, {108.0, 5.2, 36.0}, 1.7, 1.6)};
	std::vector<double> const gaps{3.0, 3.5, 7.5, 7.5, 7.5, 7.5, 7.5, 7.5, 5.5, 3.0};
	catenary::span_solution firstSolution;
	catenary::span_solution secondSolution;
	std::string error;
	if (false == catenary::solve_span_points(Definition, gaps60, first, true, true, firstSolution, error) ||
	    false == catenary::solve_span_points(Definition, gaps, second, true, false, secondSolution, error)) {
		return "not solved: " + error + "\n";
	}
	auto const firstSide{catenary::make_y_side(firstSolution, first, true)};
	auto const secondSide{catenary::make_y_side(secondSolution, second, false)};
	auto const firstPlan{catenary::solve_y_plan(Definition, firstSide, secondSide)};
	auto const secondPlan{catenary::solve_y_plan(Definition, secondSide, firstSide)};
	catenary::span_geometry firstGeometry;
	catenary::span_geometry secondGeometry;
	catenary::build_geometry(Definition, firstSolution, first, 0.05, firstGeometry, {}, firstPlan);
	catenary::build_geometry(Definition, secondSolution, second, 0.05, secondGeometry, secondPlan);
	return "== the span before the support\n" + dump(firstGeometry) + "== the span after the support\n" + dump(secondGeometry);
}

// what the registry read and build_geometry drew before they were restructured
std::string const expectedTypes{R"==(== complete
  type [complete] code=21 contact=2x0.89 tension=20000 messenger=1x1.06 tension=15900 y_tension=2100 y_mass=0.31
  height=1.7 hanger_mass=0.35 stack=0.3 y_junction_drop=0.25 y_hanger_drop=0.02 y_length=[65 18][55 14]
  hanger_table=[T1] contact_spacing=0.1 y_plan_offset=0.3
  wires: contact=[0.89 0.012 9.999999999999999e-05 1.2e+11] messenger=[1.06 0.014 0.000117 0] y=[0.31 0.0075 0 0] hanger=[0.31 0.0075 0 0]
== least
  type [least] code=0 contact=1x0.89 tension=0 messenger=1x1.06 tension=15900 y_tension=0 y_mass=0
  height=1.4 hanger_mass=0 stack=0 y_junction_drop=0 y_hanger_drop=0 y_length=
  hanger_table=[T1] contact_spacing=0 y_plan_offset=0.5
  wires: contact=[0.89 0.012 9.999999999999999e-05 1.2e+11] messenger=[1.06 0.014 0.000117 0] y=[0 0 0 0] hanger=[0.09 0.0040999999999999995 0 0]
== spaced
  type [spaced] code=0 contact=1x0.89 tension=0 messenger=2x1.06 tension=31800 y_tension=0 y_mass=0
  height=1.4 hanger_mass=0 stack=0 y_junction_drop=0 y_hanger_drop=0 y_length=
  hanger_table=[T1] contact_spacing=0 y_plan_offset=0.5
  wires: contact=[0.89 0.012 9.999999999999999e-05 1.2e+11] messenger=[1.06 0.014 0.000117 0] y=[0 0 0 0] hanger=[0.09 0.0040999999999999995 0 0]
== twice
  type [twice] code=0 contact=2x0.89 tension=0 messenger=1x1.06 tension=15900 y_tension=0 y_mass=0
  height=2.5 hanger_mass=0 stack=0 y_junction_drop=0 y_hanger_drop=0 y_length=
  hanger_table=[T1] contact_spacing=0 y_plan_offset=0.5
  wires: contact=[0.89 0.012 9.999999999999999e-05 1.2e+11] messenger=[1.06 0.014 0.000117 0] y=[0 0 0 0] hanger=[0.09 0.0040999999999999995 0 0]
== fractions
  type [fractions] code=7 contact=1x0.89 tension=0 messenger=2x1.06 tension=15900 y_tension=0 y_mass=0
  height=1.4 hanger_mass=0 stack=0 y_junction_drop=0 y_hanger_drop=0 y_length=
  hanger_table=[T1] contact_spacing=0 y_plan_offset=0.5
  wires: contact=[0.89 0.012 9.999999999999999e-05 1.2e+11] messenger=[1.06 0.014 0.000117 0] y=[0 0 0 0] hanger=[0.09 0.0040999999999999995 0 0]
== tails
  type [tails] code=0 contact=1x0.89 tension=0 messenger=1x1.06 tension=15900 y_tension=0 y_mass=0
  height=1.5 hanger_mass=0 stack=0 y_junction_drop=0 y_hanger_drop=0 y_length=
  hanger_table=[T1] contact_spacing=0 y_plan_offset=0.5
  wires: contact=[0.89 0.012 9.999999999999999e-05 1.2e+11] messenger=[1.06 0.014 0.000117 0] y=[0 0 0 0] hanger=[0.09 0.0040999999999999995 0 0]
== emptyoptional
  type [emptyoptional] code=0 contact=1x0.89 tension=0 messenger=1x1.06 tension=15900 y_tension=0 y_mass=0
  height=1.4 hanger_mass=0 stack=0 y_junction_drop=0 y_hanger_drop=0 y_length=
  hanger_table=[T1] contact_spacing=0 y_plan_offset=0.5
  wires: contact=[0.89 0.012 9.999999999999999e-05 1.2e+11] messenger=[1.06 0.014 0.000117 0] y=[0 0 0 0] hanger=[0.09 0.0040999999999999995 0 0]
== hangerwire
  type [hangerwire] code=0 contact=1x0.89 tension=0 messenger=1x1.06 tension=15900 y_tension=0 y_mass=0
  height=1.4 hanger_mass=0 stack=0 y_junction_drop=0 y_hanger_drop=0 y_length=
  hanger_table=[T1] contact_spacing=0 y_plan_offset=0.5
  wires: contact=[0.89 0.012 9.999999999999999e-05 1.2e+11] messenger=[1.06 0.014 0.000117 0] y=[0 0 0 0] hanger=[1.06 0.014 0.000117 0]
== nohangerwire
  type [nohangerwire] code=0 contact=1x0.89 tension=0 messenger=1x1.06 tension=15900 y_tension=0 y_mass=0
  height=1.4 hanger_mass=0 stack=0 y_junction_drop=0 y_hanger_drop=0 y_length=
  hanger_table=[T1] contact_spacing=0 y_plan_offset=0.5
  wires: contact=[0.89 0.012 9.999999999999999e-05 1.2e+11] messenger=[1.06 0.014 0.000117 0] y=[0 0 0 0] hanger=[0 0 0 0]
== noy
  type [noy] code=21 contact=2x0.89 tension=20000 messenger=1x1.06 tension=15900 y_tension=0 y_mass=0
  height=1.7 hanger_mass=0.35 stack=0.3 y_junction_drop=0.25 y_hanger_drop=0.02 y_length=
  hanger_table=[T1] contact_spacing=0.1 y_plan_offset=0.3
  wires: contact=[0.89 0.012 9.999999999999999e-05 1.2e+11] messenger=[1.06 0.014 0.000117 0] y=[0 0 0 0] hanger=[0.31 0.0075 0 0]
== negativey
  type [negativey] code=21 contact=2x0.89 tension=20000 messenger=1x1.06 tension=15900 y_tension=0 y_mass=0
  height=1.7 hanger_mass=0.35 stack=0.3 y_junction_drop=0.25 y_hanger_drop=0.02 y_length=
  hanger_table=[T1] contact_spacing=0.1 y_plan_offset=0.3
  wires: contact=[0.89 0.012 9.999999999999999e-05 1.2e+11] messenger=[1.06 0.014 0.000117 0] y=[0 0 0 0] hanger=[0.31 0.0075 0 0]
== unsorted
  type [unsorted] code=21 contact=2x0.89 tension=20000 messenger=1x1.06 tension=15900 y_tension=2100 y_mass=0.31
  height=1.7 hanger_mass=0.35 stack=0.3 y_junction_drop=0.25 y_hanger_drop=0.02 y_length=[65 18][55 14][45 12][0 0]
  hanger_table=[T1] contact_spacing=0.1 y_plan_offset=0.3
  wires: contact=[0.89 0.012 9.999999999999999e-05 1.2e+11] messenger=[1.06 0.014 0.000117 0] y=[0.31 0.0075 0 0] hanger=[0.31 0.0075 0 0]
== ystops
  type [ystops] code=21 contact=2x0.89 tension=20000 messenger=1x1.06 tension=15900 y_tension=2100 y_mass=0.31
  height=1.7 hanger_mass=0.35 stack=0.3 y_junction_drop=0.25 y_hanger_drop=0.02 y_length=[55 14]
  hanger_table=[T1] contact_spacing=0.1 y_plan_offset=0.3
  wires: contact=[0.89 0.012 9.999999999999999e-05 1.2e+11] messenger=[1.06 0.014 0.000117 0] y=[0.31 0.0075 0 0] hanger=[0.31 0.0075 0 0]
== complete
  type [complete] code=21 contact=2x0.89 tension=20000 messenger=1x1.06 tension=15900 y_tension=2100 y_mass=0.31
  height=1.7 hanger_mass=0.35 stack=0.3 y_junction_drop=0.25 y_hanger_drop=0.02 y_length=[65 18][55 14]
  hanger_table=[T1] contact_spacing=0.1 y_plan_offset=0.3
  wires: contact=[0.89 0.012 9.999999999999999e-05 1.2e+11] messenger=[1.06 0.014 0.000117 0] y=[0.31 0.0075 0 0] hanger=[0.31 0.0075 0 0]
)=="};
std::string const expectedRefused{R"==(== empty
  none
  error Catenary: bad wire entry in "<data>/traction_tables.txt" (line 9)
  error Catenary: bad wire entry in "<data>/traction_tables.txt" (line 10)
  error Catenary: bad spacing entry in "<data>/traction_tables.txt" (line 11), gaps don't add up to the span length
  error Catenary: bad spacing entry in "<data>/traction_tables.txt" (line 12), gaps don't add up to the span length
  error Catenary: network type "empty" (file "<data>/traction_empty.txt"): missing entry "contact_wire_num"
  error Catenary: network type "empty" (file "<data>/traction_empty.txt"): missing entry "catenary_wire_num"
  error Catenary: network type "empty" (file "<data>/traction_empty.txt"): missing entry "contact_wire"
  error Catenary: network type "empty" (file "<data>/traction_empty.txt"): missing entry "catenary_wire"
  error Catenary: network type "empty" (file "<data>/traction_empty.txt"): missing entry "catenary_tension"
  error Catenary: network type "empty" (file "<data>/traction_empty.txt"): missing entry "height"
  error Catenary: network type "empty" (file "<data>/traction_empty.txt"): missing entry "hanger_table"
== nocolons
  none
  error Catenary: network type "nocolons" (file "<data>/traction_nocolons.txt"): missing entry "contact_wire_num"
  error Catenary: network type "nocolons" (file "<data>/traction_nocolons.txt"): missing entry "catenary_wire_num"
  error Catenary: network type "nocolons" (file "<data>/traction_nocolons.txt"): missing entry "contact_wire"
  error Catenary: network type "nocolons" (file "<data>/traction_nocolons.txt"): missing entry "catenary_wire"
  error Catenary: network type "nocolons" (file "<data>/traction_nocolons.txt"): missing entry "catenary_tension"
  error Catenary: network type "nocolons" (file "<data>/traction_nocolons.txt"): missing entry "height"
  error Catenary: network type "nocolons" (file "<data>/traction_nocolons.txt"): missing entry "hanger_table"
== notnumbers
  none
  error Catenary: network type "notnumbers" (file "<data>/traction_notnumbers.txt"): entry "traction_code" is not a number
  error Catenary: network type "notnumbers" (file "<data>/traction_notnumbers.txt"): entry "contact_wire_num" is not a number
  error Catenary: network type "notnumbers" (file "<data>/traction_notnumbers.txt"): entry "catenary_stack" is not a number
  error Catenary: network type "notnumbers" (file "<data>/traction_notnumbers.txt"): entry "height" is not a number
== emptyrequired
  none
  error Catenary: network type "emptyrequired" (file "<data>/traction_emptyrequired.txt"): missing entry "contact_wire"
  error Catenary: network type "emptyrequired" (file "<data>/traction_emptyrequired.txt"): missing entry "height"
  error Catenary: network type "emptyrequired" (file "<data>/traction_emptyrequired.txt"): missing entry "hanger_table"
== wires
  none
  error Catenary: network type "wires" (file "<data>/traction_wires.txt"): wire "Nope" isn't listed in traction_tables.txt
  error Catenary: network type "wires" (file "<data>/traction_wires.txt"): missing entry "catenary_wire"
== ynotnumber
  none
  error Catenary: network type "ynotnumber" (file "<data>/traction_ynotnumber.txt"): entry "y_tension" is not a number
== ynowire
  none
  error Catenary: network type "ynowire" (file "<data>/traction_ynowire.txt"): missing entry "y_wire"
== ybadwire
  none
  error Catenary: network type "ybadwire" (file "<data>/traction_ybadwire.txt"): wire "Nope" isn't listed in traction_tables.txt
== ynolength
  none
  error Catenary: network type "ynolength" (file "<data>/traction_ynolength.txt"): entry "y_length" needs pairs of numbers: minimum span and Y length
== yemptylength
  none
  error Catenary: network type "yemptylength" (file "<data>/traction_yemptylength.txt"): entry "y_length" needs pairs of numbers: minimum span and Y length
== yoddlength
  none
  error Catenary: network type "yoddlength" (file "<data>/traction_yoddlength.txt"): entry "y_length" needs pairs of numbers: minimum span and Y length
== ytight
  none
  error Catenary: network type "ytight" (file "<data>/traction_ytight.txt"): "y_tension" has to be lower than "catenary_tension"
== ytighter
  none
  error Catenary: network type "ytighter" (file "<data>/traction_ytighter.txt"): missing entry "y_wire"
  error Catenary: network type "ytighter" (file "<data>/traction_ytighter.txt"): entry "y_length" needs pairs of numbers: minimum span and Y length
  error Catenary: network type "ytighter" (file "<data>/traction_ytighter.txt"): "y_tension" has to be lower than "catenary_tension"
== notable
  none
  error Catenary: network type "notable" (file "<data>/traction_notable.txt"): missing entry "hanger_table"
== badtable
  none
  error Catenary: network type "badtable" (file "<data>/traction_badtable.txt"): hanger table "T2" isn't listed in traction_tables.txt
== tablecolon
  none
  error Catenary: network type "tablecolon" (file "<data>/traction_tablecolon.txt"): hanger table "T1: the first" isn't listed in traction_tables.txt
== counts
  none
  error Catenary: network type "counts" (file "<data>/traction_counts.txt"): "contact_wire_num" has to be 1 or 2
  error Catenary: network type "counts" (file "<data>/traction_counts.txt"): "catenary_wire_num" has to be 1 or 2
  error Catenary: network type "counts" (file "<data>/traction_counts.txt"): "catenary_tension" has to be greater than zero
== counts2
  none
  error Catenary: network type "counts2" (file "<data>/traction_counts2.txt"): "contact_wire_num" has to be 1 or 2
  error Catenary: network type "counts2" (file "<data>/traction_counts2.txt"): "catenary_wire_num" has to be 1 or 2
  error Catenary: network type "counts2" (file "<data>/traction_counts2.txt"): "catenary_tension" has to be greater than zero
== countsafter
  none
  error Catenary: network type "countsafter" (file "<data>/traction_countsafter.txt"): missing entry "height"
== nofile
  none
  error Catenary: unknown network type "nofile", can't open file "<data>/traction_nofile.txt"
== empty
  none
)=="
                              R"==(== nofile
  none
)=="};
std::string const expectedBare{R"==(== complete
  none
  error Catenary: can't open file "<data>/traction_tables.txt", hanger spacing and wire data unavailable
  error Catenary: network type "complete" (file "<data>/traction_complete.txt"): wire "Djp100" isn't listed in traction_tables.txt
  error Catenary: network type "complete" (file "<data>/traction_complete.txt"): wire "C120" isn't listed in traction_tables.txt
  error Catenary: network type "complete" (file "<data>/traction_complete.txt"): wire "Bz35" isn't listed in traction_tables.txt
  error Catenary: network type "complete" (file "<data>/traction_complete.txt"): hanger table "T1" isn't listed in traction_tables.txt
== least
  none
  error Catenary: network type "least" (file "<data>/traction_least.txt"): wire "Djp100" isn't listed in traction_tables.txt
  error Catenary: network type "least" (file "<data>/traction_least.txt"): wire "C120" isn't listed in traction_tables.txt
  error Catenary: network type "least" (file "<data>/traction_least.txt"): hanger table "T1" isn't listed in traction_tables.txt
)=="};
std::string const expectedWires{R"==(== one contact wire along the x axis
  contact 0,5,0 -> 60,5.3,0
  messenger 0,6.7,0 -> 4,6.578315,0
  messenger 4,6.578315,0 -> 5,6.549529,0
  messenger 5,6.549529,0 -> 8,6.484207,0
  messenger 8,6.484207,0 -> 12,6.406264,0
  messenger 12,6.406264,0 -> 15,6.354671,0
  messenger 15,6.354671,0 -> 16,6.344486,0
  messenger 16,6.344486,0 -> 20,6.310284,0
  messenger 20,6.310284,0 -> 24,6.286543,0
  messenger 24,6.286543,0 -> 25,6.282242,0
  messenger 25,6.282242,0 -> 28,6.290377,0
  messenger 28,6.290377,0 -> 32,6.310377,0
  messenger 32,6.310377,0 -> 35,6.332242,0
  messenger 35,6.332242,0 -> 36,6.346543,0
  messenger 36,6.346543,0 -> 40,6.410284,0
  messenger 40,6.410284,0 -> 44,6.484486,0
  messenger 44,6.484486,0 -> 45,6.504671,0
  messenger 45,6.504671,0 -> 48,6.586264,0
  messenger 48,6.586264,0 -> 52,6.704207,0
  messenger 52,6.704207,0 -> 55,6.799529,0
  messenger 55,6.799529,0 -> 56,6.838315,0
  messenger 56,6.838315,0 -> 60,7,0
  hanger 5,6.549529,0 -> 5,5.025,0
  hanger 15,6.354671,0 -> 15,5.075,0
  hanger 25,6.282242,0 -> 25,5.125,0
  hanger 35,6.332242,0 -> 35,5.175,0
  hanger 45,6.504671,0 -> 45,5.225,0
  hanger 55,6.799529,0 -> 55,5.275,0
  at rope_clamp 5,6.549529,0 along 1,0,0
  at wire_clamp 5,5.025,0 along 1,0,0
  at rope_clamp 15,6.354671,0 along 1,0,0
  at wire_clamp 15,5.075,0 along 1,0,0
  at rope_clamp 25,6.282242,0 along 1,0,0
  at wire_clamp 25,5.125,0 along 1,0,0
  at rope_clamp 35,6.332242,0 along 1,0,0
  at wire_clamp 35,5.175,0 along 1,0,0
  at rope_clamp 45,6.504671,0 along 1,0,0
  at wire_clamp 45,5.225,0 along 1,0,0
  at rope_clamp 55,6.799529,0 along 1,0,0
  at wire_clamp 55,5.275,0 along 1,0,0
== two contact wires askew, the messenger wire off their axis
  contact 9.96,5,-19.97 -> 45.96,5.4,28.03
  contact 10.04,5,-20.03 -> 46.04,5.4,27.97
  messenger 10.2,6.5,-20.1 -> 11.9825,6.382381,-17.695
  messenger 11.9825,6.382381,-17.695 -> 12.576667,6.349639,-16.893333
  messenger 12.576667,6.349639,-16.893333 -> 13.765,6.286115,-15.29
  messenger 13.765,6.286115,-15.29 -> 14.953333,6.237715,-13.686667
  messenger 14.953333,6.237715,-13.686667 -> 17.33,6.148759,-10.48
  messenger 17.33,6.148759,-10.48 -> 18.518333,6.108204,-8.876667
  messenger 18.518333,6.108204,-8.876667 -> 19.706667,6.088261,-7.273333
  messenger 19.706667,6.088261,-7.273333 -> 22.083333,6.056221,-4.066667
  messenger 22.083333,6.056221,-4.066667 -> 23.271667,6.044124,-2.463333
  messenger 23.271667,6.044124,-2.463333 -> 24.46,6.052639,-0.86
  messenger 24.46,6.052639,-0.86 -> 26.836667,6.077514,2.346667
  messenger 26.836667,6.077514,2.346667 -> 28.025,6.093875,3.95
  messenger 28.025,6.093875,3.95 -> 29.213333,6.130848,5.553333
  messenger 29.213333,6.130848,5.553333 -> 31.59,6.212639,8.76
  messenger 31.59,6.212639,8.76 -> 32.778333,6.257457,10.363333
  messenger 32.778333,6.257457,10.363333 -> 33.966667,6.322888,11.966667
  messenger 33.966667,6.322888,11.966667 -> 36.343333,6.461594,15.173333
  messenger 36.343333,6.461594,15.173333 -> 37.531667,6.534871,16.776667
  messenger 37.531667,6.534871,16.776667 -> 38.72,6.628759,18.38
  messenger 38.72,6.628759,18.38 -> 41.096667,6.824381,21.586667
  messenger 41.096667,6.824381,21.586667 -> 42.285,6.926115,23.19
  messenger 42.285,6.926115,23.19 -> 43.473333,7.042972,24.793333
  messenger 43.473333,7.042972,24.793333 -> 44.0675,7.102381,25.595
  messenger 44.0675,7.102381,25.595 -> 45.85,7.3,28
  hanger 11.9825,6.382381,-17.695 -> 11.76,5.02,-17.57
  hanger 13.765,6.286115,-15.29 -> 13.64,5.04,-15.23
  hanger 18.518333,6.108204,-8.876667 -> 18.36,5.093333,-8.77
  hanger 23.271667,6.044124,-2.463333 -> 23.24,5.146667,-2.43
  hanger 28.025,6.093875,3.95 -> 27.96,5.2,4.03
  hanger 32.778333,6.257457,10.363333 -> 32.84,5.253333,10.37
  hanger 37.531667,6.534871,16.776667 -> 37.56,5.306667,16.83
  hanger 42.285,6.926115,23.19 -> 42.44,5.36,23.17
  hanger 44.0675,7.102381,25.595 -> 44.16,5.38,25.63
  at rope_clamp 11.9825,6.382381,-17.695 along 0.6,0,0.8
  at wire_clamp 11.76,5.02,-17.57 along 0.6,0,0.8
  at rope_clamp 13.765,6.286115,-15.29 along 0.6,0,0.8
  at wire_clamp 13.64,5.04,-15.23 along 0.6,0,0.8
  at rope_clamp 18.518333,6.108204,-8.876667 along 0.6,0,0.8
  at wire_clamp 18.36,5.093333,-8.77 along 0.6,0,0.8
  at rope_clamp 23.271667,6.044124,-2.463333 along 0.6,0,0.8
  at wire_clamp 23.24,5.146667,-2.43 along 0.6,0,0.8
  at rope_clamp 28.025,6.093875,3.95 along 0.6,0,0.8
  at wire_clamp 27.96,5.2,4.03 along 0.6,0,0.8
  at rope_clamp 32.778333,6.257457,10.363333 along 0.6,0,0.8
  at wire_clamp 32.84,5.253333,10.37 along 0.6,0,0.8
  at rope_clamp 37.531667,6.534871,16.776667 along 0.6,0,0.8
  at wire_clamp 37.56,5.306667,16.83 along 0.6,0,0.8
  at rope_clamp 42.285,6.926115,23.19 along 0.6,0,0.8
  at wire_clamp 42.44,5.36,23.17 along 0.6,0,0.8
  at rope_clamp 44.0675,7.102381,25.595 along 0.6,0,0.8
  at wire_clamp 44.16,5.38,25.63 along 0.6,0,0.8
== two contact wires as far apart as the scenery says
  contact 0.04,5,0 -> 0.04,5,-40
  contact -0.04,5,0 -> -0.04,5,-40
  messenger 0,6.7,0 -> 0,6.563373,-4
  messenger 0,6.563373,-4 -> 0,6.530851,-5
  messenger 0,6.530851,-5 -> 0,6.47079,-8
  messenger 0,6.47079,-8 -> 0,6.399861,-12
  messenger 0,6.399861,-12 -> 0,6.353529,-15
  messenger 0,6.353529,-15 -> 0,6.350587,-16
  messenger 0,6.350587,-16 -> 0,6.345357,-20
  messenger 0,6.345357,-20 -> 0,6.350587,-24
  messenger 0,6.350587,-24 -> 0,6.353529,-25
  messenger 0,6.353529,-25 -> 0,6.399861,-28
  messenger 0,6.399861,-28 -> 0,6.47079,-32
  messenger 0,6.47079,-32 -> 0,6.530851,-35
  messenger 0,6.530851,-35 -> 0,6.563373,-36
  messenger 0,6.563373,-36 -> 0,6.7,-40
  hanger 0,6.530851,-5 -> 0.04,5,-5
  hanger 0,6.353529,-15 -> -0.04,5,-15
  hanger 0,6.353529,-25 -> 0.04,5,-25
  hanger 0,6.530851,-35 -> -0.04,5,-35
  at rope_clamp 0,6.530851,-5 along 0,0,-1
  at wire_clamp 0.04,5,-5 along 0,0,-1
  at rope_clamp 0,6.353529,-15 along 0,0,-1
  at wire_clamp -0.04,5,-15 along 0,0,-1
  at rope_clamp 0,6.353529,-25 along 0,0,-1
)=="
                              R"==(  at wire_clamp 0.04,5,-25 along 0,0,-1
  at rope_clamp 0,6.530851,-35 along 0,0,-1
  at wire_clamp -0.04,5,-35 along 0,0,-1
== a span without hangers, the contact wires sagging
  contact 0,5,0.05 -> 2,5.015562,0.05
  contact 2,5.015562,0.05 -> 4,5.034615,0.05
  contact 4,5.034615,0.05 -> 6,5.057159,0.05
  contact 6,5.057159,0.05 -> 8,5.083194,0.05
  contact 8,5.083194,0.05 -> 10,5.112721,0.05
  contact 10,5.112721,0.05 -> 12,5.145738,0.05
  contact 12,5.145738,0.05 -> 14,5.182247,0.05
  contact 14,5.182247,0.05 -> 16,5.222247,0.05
  contact 16,5.222247,0.05 -> 18,5.265738,0.05
  contact 18,5.265738,0.05 -> 20,5.312721,0.05
  contact 20,5.312721,0.05 -> 22,5.363194,0.05
  contact 22,5.363194,0.05 -> 24,5.417159,0.05
  contact 24,5.417159,0.05 -> 26,5.474615,0.05
  contact 26,5.474615,0.05 -> 28,5.535562,0.05
  contact 28,5.535562,0.05 -> 30,5.6,0.05
  contact 0,5,-0.05 -> 2,5.015562,-0.05
  contact 2,5.015562,-0.05 -> 4,5.034615,-0.05
  contact 4,5.034615,-0.05 -> 6,5.057159,-0.05
  contact 6,5.057159,-0.05 -> 8,5.083194,-0.05
  contact 8,5.083194,-0.05 -> 10,5.112721,-0.05
  contact 10,5.112721,-0.05 -> 12,5.145738,-0.05
  contact 12,5.145738,-0.05 -> 14,5.182247,-0.05
  contact 14,5.182247,-0.05 -> 16,5.222247,-0.05
  contact 16,5.222247,-0.05 -> 18,5.265738,-0.05
  contact 18,5.265738,-0.05 -> 20,5.312721,-0.05
  contact 20,5.312721,-0.05 -> 22,5.363194,-0.05
  contact 22,5.363194,-0.05 -> 24,5.417159,-0.05
  contact 24,5.417159,-0.05 -> 26,5.474615,-0.05
  contact 26,5.474615,-0.05 -> 28,5.535562,-0.05
  contact 28,5.535562,-0.05 -> 30,5.6,-0.05
  messenger 0,6.7,0 -> 2,6.668361,0
  messenger 2,6.668361,0 -> 4,6.639337,0
  messenger 4,6.639337,0 -> 6,6.612928,0
  messenger 6,6.612928,0 -> 8,6.589134,0
  messenger 8,6.589134,0 -> 10,6.567956,0
  messenger 10,6.567956,0 -> 12,6.549392,0
  messenger 12,6.549392,0 -> 14,6.533444,0
  messenger 14,6.533444,0 -> 16,6.52011,0
  messenger 16,6.52011,0 -> 18,6.509392,0
  messenger 18,6.509392,0 -> 20,6.501289,0
  messenger 20,6.501289,0 -> 22,6.495801,0
  messenger 22,6.495801,0 -> 24,6.492928,0
  messenger 24,6.492928,0 -> 26,6.49267,0
  messenger 26,6.49267,0 -> 28,6.495028,0
  messenger 28,6.495028,0 -> 30,6.5,0
== a span without hangers, the tension of the contact wires not known
  contact 0,5,0 -> 20,5,5
  messenger 0,6.2,0 -> 1.818182,6.1067,0.454545
  messenger 1.818182,6.1067,0.454545 -> 3.636364,6.015697,0.909091
  messenger 3.636364,6.015697,0.909091 -> 5.454545,5.92699,1.363636
  messenger 5.454545,5.92699,1.363636 -> 7.272727,5.840579,1.818182
  messenger 7.272727,5.840579,1.818182 -> 9.090909,5.756464,2.272727
  messenger 9.090909,5.756464,2.272727 -> 10.909091,5.674646,2.727273
  messenger 10.909091,5.674646,2.727273 -> 12.727273,5.595124,3.181818
  messenger 12.727273,5.595124,3.181818 -> 14.545455,5.517899,3.636364
  messenger 14.545455,5.517899,3.636364 -> 16.363636,5.442969,4.090909
  messenger 16.363636,5.442969,4.090909 -> 18.181818,5.370337,4.545455
  messenger 18.181818,5.370337,4.545455 -> 20,5.3,5
== the messenger wire down at the contact wire at one end
  contact 0,5,0 -> 60,5,0
  messenger 0,5,0 -> 4,5.02,0
  messenger 4,5.02,0 -> 5,5.02,0
  messenger 5,5.02,0 -> 8,5.02,0
  messenger 8,5.02,0 -> 12,5.02,0
  messenger 12,5.02,0 -> 15,5.02,0
  messenger 15,5.02,0 -> 16,5.02,0
  messenger 16,5.02,0 -> 20,5.076951,0
  messenger 20,5.076951,0 -> 24,5.146543,0
  messenger 24,5.146543,0 -> 25,5.165575,0
  messenger 25,5.165575,0 -> 28,5.243711,0
  messenger 28,5.243711,0 -> 32,5.357044,0
  messenger 32,5.357044,0 -> 35,5.448909,0
  messenger 35,5.448909,0 -> 36,5.486543,0
  messenger 36,5.486543,0 -> 40,5.643618,0
  messenger 40,5.643618,0 -> 44,5.811153,0
  messenger 44,5.811153,0 -> 45,5.854671,0
  messenger 45,5.854671,0 -> 48,6.006264,0
  messenger 48,6.006264,0 -> 52,6.21754,0
  messenger 52,6.21754,0 -> 55,6.382862,0
  messenger 55,6.382862,0 -> 56,6.444982,0
  messenger 56,6.444982,0 -> 60,6.7,0
  hanger 25,5.165575,0 -> 25,5,0
  hanger 35,5.448909,0 -> 35,5,0
  hanger 45,5.854671,0 -> 45,5,0
  hanger 55,6.382862,0 -> 55,5,0
  at rope_clamp 25,5.165575,0 along 1,0,0
  at wire_clamp 25,5,0 along 1,0,0
  at rope_clamp 35,5.448909,0 along 1,0,0
  at wire_clamp 35,5,0 along 1,0,0
  at rope_clamp 45,5.854671,0 along 1,0,0
  at wire_clamp 45,5,0 along 1,0,0
  at rope_clamp 55,6.382862,0 along 1,0,0
  at wire_clamp 55,5,0 along 1,0,0
== a span shorter than a metre
  not solved: span shorter than 1 m
)=="};
std::string const expectedYRopes{R"==(== Y ropes at both supports
  contact 0,5,0.05 -> 60,5,0.05
  contact 0,5,-0.05 -> 60,5,-0.05
  messenger 0,6.7,0 -> 4,6.453199,0
  messenger 4,6.453199,0 -> 7,6.276008,0
  messenger 7,6.276008,0 -> 8,6.238801,0
  messenger 8,6.238801,0 -> 12,6.096512,0
  messenger 12,6.096512,0 -> 14,6.029291,0
  messenger 14,6.029291,0 -> 16,5.982681,0
  messenger 16,5.982681,0 -> 20,5.897308,0
  messenger 20,5.897308,0 -> 22,5.858544,0
  messenger 22,5.858544,0 -> 24,5.840392,0
  messenger 24,5.840392,0 -> 28,5.811935,0
  messenger 28,5.811935,0 -> 30,5.801628,0
  messenger 30,5.801628,0 -> 32,5.811935,0
  messenger 32,5.811935,0 -> 36,5.840392,0
  messenger 36,5.840392,0 -> 38,5.858544,0
  messenger 38,5.858544,0 -> 40,5.897308,0
  messenger 40,5.897308,0 -> 44,5.982681,0
  messenger 44,5.982681,0 -> 46,6.029291,0
  messenger 46,6.029291,0 -> 48,6.096512,0
  messenger 48,6.096512,0 -> 52,6.238801,0
  messenger 52,6.238801,0 -> 53,6.276008,0
  messenger 53,6.276008,0 -> 56,6.453199,0
  messenger 56,6.453199,0 -> 60,6.7,0
  y_rope 0,6.037029,0 -> 3,6.043544,0
  y_rope 3,6.043544,0 -> 6,6.180206,0
  y_rope 6,6.180206,0 -> 7,6.276008,0
  y_rope 53,6.276008,0 -> 54,6.180206,0
  y_rope 54,6.180206,0 -> 57,6.043544,0
  y_rope 57,6.043544,0 -> 60,6.037029,0
  hanger 3,6.043544,0 -> 3,5,0.05
  hanger 6,6.180206,0 -> 6,5,-0.05
  hanger 14,6.029291,0 -> 14,5,0.05
  hanger 22,5.858544,0 -> 22,5,-0.05
  hanger 30,5.801628,0 -> 30,5,0.05
  hanger 38,5.858544,0 -> 38,5,-0.05
  hanger 46,6.029291,0 -> 46,5,0.05
  hanger 54,6.180206,0 -> 54,5,-0.05
  hanger 57,6.043544,0 -> 57,5,0.05
  at y_clamp 7,6.276008,0 along 1,0,0
  at y_clamp 53,6.276008,0 along 1,0,0
  at rope_clamp 3,6.043544,0 along 1,0,0
  at wire_clamp 3,5,0.05 along 1,0,0
  at rope_clamp 6,6.180206,0 along 1,0,0
  at wire_clamp 6,5,-0.05 along 1,0,0
  at rope_clamp 14,6.029291,0 along 1,0,0
  at wire_clamp 14,5,0.05 along 1,0,0
  at rope_clamp 22,5.858544,0 along 1,0,0
  at wire_clamp 22,5,-0.05 along 1,0,0
  at rope_clamp 30,5.801628,0 along 1,0,0
  at wire_clamp 30,5,0.05 along 1,0,0
  at rope_clamp 38,5.858544,0 along 1,0,0
  at wire_clamp 38,5,-0.05 along 1,0,0
  at rope_clamp 46,6.029291,0 along 1,0,0
  at wire_clamp 46,5,0.05 along 1,0,0
  at rope_clamp 54,6.180206,0 along 1,0,0
  at wire_clamp 54,5,-0.05 along 1,0,0
  at rope_clamp 57,6.043544,0 along 1,0,0
  at wire_clamp 57,5,0.05 along 1,0,0
== a Y rope at the second support only, the span askew
  contact 4.97,6,5.04 -> 52.97,6.5,41.04
  contact 5.03,6,4.96 -> 53.03,6.5,40.96
  messenger 5,7.6,5 -> 7.4,7.472675,6.8
  messenger 7.4,7.472675,6.8 -> 8.2,7.436697,7.4
  messenger 8.2,7.436697,7.4 -> 9.8,7.366702,8.6
  messenger 9.8,7.366702,8.6 -> 11.4,7.311831,9.8
  messenger 11.4,7.311831,9.8 -> 14.6,7.209934,12.2
  messenger 14.6,7.209934,12.2 -> 16.2,7.162908,13.4
  messenger 16.2,7.162908,13.4 -> 17.8,7.136494,14.6
  messenger 17.8,7.136494,14.6 -> 21,7.091512,17
  messenger 21,7.091512,17 -> 22.6,7.072944,18.2
  messenger 22.6,7.072944,18.2 -> 24.2,7.074988,19.4
  messenger 24.2,7.074988,19.4 -> 27.4,7.086922,21.8
  messenger 27.4,7.086922,21.8 -> 29,7.096812,23
  messenger 29,7.096812,23 -> 30.6,7.127314,24.2
  messenger 30.6,7.127314,24.2 -> 33.8,7.196163,26.6
  messenger 33.8,7.196163,26.6 -> 35.4,7.234511,27.8
  messenger 35.4,7.234511,27.8 -> 37,7.29347,29
  messenger 37,7.29347,29 -> 40.2,7.419235,31.4
  messenger 40.2,7.419235,31.4 -> 41.8,7.48604,32.6
  messenger 41.8,7.48604,32.6 -> 43.4,7.573458,33.8
  messenger 43.4,7.573458,33.8 -> 46.6,7.756139,36.2
  messenger 46.6,7.756139,36.2 -> 47.4,7.803443,36.8
  messenger 47.4,7.803443,36.8 -> 49.8,8.011734,38.6
  messenger 49.8,8.011734,38.6 -> 53,8.3,41
  y_rope 47.4,7.803443,36.8 -> 48.2,7.715975,37.4
  y_rope 48.2,7.715975,37.4 -> 50.6,7.604312,39.2
  y_rope 50.6,7.604312,39.2 -> 53,7.622798,41
  hanger 7.4,7.472675,6.8 -> 7.37,6.025,6.84
  hanger 9.8,7.366702,8.6 -> 9.83,6.05,8.56
  hanger 16.2,7.162908,13.4 -> 16.17,6.116667,13.44
  hanger 22.6,7.072944,18.2 -> 22.63,6.183333,18.16
  hanger 29,7.096812,23 -> 28.97,6.25,23.04
  hanger 35.4,7.234511,27.8 -> 35.43,6.316667,27.76
  hanger 41.8,7.48604,32.6 -> 41.77,6.383333,32.64
  hanger 48.2,7.715975,37.4 -> 48.23,6.45,37.36
  hanger 50.6,7.604312,39.2 -> 50.57,6.475,39.24
  at y_clamp 47.4,7.803443,36.8 along 0.8,0,0.6
  at rope_clamp 7.4,7.472675,6.8 along 0.8,0,0.6
  at wire_clamp 7.37,6.025,6.84 along 0.8,0,0.6
  at rope_clamp 9.8,7.366702,8.6 along 0.8,0,0.6
  at wire_clamp 9.83,6.05,8.56 along 0.8,0,0.6
  at rope_clamp 16.2,7.162908,13.4 along 0.8,0,0.6
  at wire_clamp 16.17,6.116667,13.44 along 0.8,0,0.6
  at rope_clamp 22.6,7.072944,18.2 along 0.8,0,0.6
  at wire_clamp 22.63,6.183333,18.16 along 0.8,0,0.6
  at rope_clamp 29,7.096812,23 along 0.8,0,0.6
  at wire_clamp 28.97,6.25,23.04 along 0.8,0,0.6
  at rope_clamp 35.4,7.234511,27.8 along 0.8,0,0.6
  at wire_clamp 35.43,6.316667,27.76 along 0.8,0,0.6
  at rope_clamp 41.8,7.48604,32.6 along 0.8,0,0.6
  at wire_clamp 41.77,6.383333,32.64 along 0.8,0,0.6
  at rope_clamp 48.2,7.715975,37.4 along 0.8,0,0.6
  at wire_clamp 48.23,6.45,37.36 along 0.8,0,0.6
  at rope_clamp 50.6,7.604312,39.2 along 0.8,0,0.6
  at wire_clamp 50.57,6.475,39.24 along 0.8,0,0.6
== a Y rope at the first support only, over one contact wire
  contact 0,5,0 -> 60,5,0
  messenger 0,6.7,0 -> 4,6.533759,0
  messenger 4,6.533759,0 -> 7,6.416987,0
  messenger 7,6.416987,0 -> 8,6.391771,0
  messenger 8,6.391771,0 -> 12,6.297445,0
  messenger 12,6.297445,0 -> 14,6.254204,0
  messenger 14,6.254204,0 -> 16,6.222793,0
  messenger 16,6.222793,0 -> 20,6.167817,0
  messenger 20,6.167817,0 -> 22,6.144251,0
  messenger 22,6.144251,0 -> 24,6.132515,0
  messenger 24,6.132515,0 -> 28,6.116889,0
  messenger 28,6.116889,0 -> 30,6.112998,0
  messenger 30,6.112998,0 -> 32,6.120937,0
  messenger 32,6.120937,0 -> 36,6.144661,0
  messenger 36,6.144661,0 -> 38,6.160445,0
  messenger 38,6.160445,0 -> 40,6.188059,0
  messenger 40,6.188059,0 -> 44,6.251132,0
)=="
                              R"==(  messenger 44,6.251132,0 -> 46,6.286592,0
  messenger 46,6.286592,0 -> 48,6.333881,0
  messenger 48,6.333881,0 -> 52,6.436304,0
  messenger 52,6.436304,0 -> 54,6.491438,0
  messenger 54,6.491438,0 -> 56,6.555658,0
  messenger 56,6.555658,0 -> 57,6.588748,0
  messenger 57,6.588748,0 -> 60,6.7,0
  y_rope 0,6.275678,0 -> 3,6.282192,0
  y_rope 3,6.282192,0 -> 6,6.362747,0
  y_rope 6,6.362747,0 -> 7,6.416987,0
  hanger 3,6.282192,0 -> 3,5,0
  hanger 6,6.362747,0 -> 6,5,0
  hanger 14,6.254204,0 -> 14,5,0
  hanger 22,6.144251,0 -> 22,5,0
  hanger 30,6.112998,0 -> 30,5,0
  hanger 38,6.160445,0 -> 38,5,0
  hanger 46,6.286592,0 -> 46,5,0
  hanger 54,6.491438,0 -> 54,5,0
  hanger 57,6.588748,0 -> 57,5,0
  at y_clamp 7,6.416987,0 along 1,0,0
  at rope_clamp 3,6.282192,0 along 1,0,0
  at wire_clamp 3,5,0 along 1,0,0
  at rope_clamp 6,6.362747,0 along 1,0,0
  at wire_clamp 6,5,0 along 1,0,0
  at rope_clamp 14,6.254204,0 along 1,0,0
  at wire_clamp 14,5,0 along 1,0,0
  at rope_clamp 22,6.144251,0 along 1,0,0
  at wire_clamp 22,5,0 along 1,0,0
  at rope_clamp 30,6.112998,0 along 1,0,0
  at wire_clamp 30,5,0 along 1,0,0
  at rope_clamp 38,6.160445,0 along 1,0,0
  at wire_clamp 38,5,0 along 1,0,0
  at rope_clamp 46,6.286592,0 along 1,0,0
  at wire_clamp 46,5,0 along 1,0,0
  at rope_clamp 54,6.491438,0 along 1,0,0
  at wire_clamp 54,5,0 along 1,0,0
  at rope_clamp 57,6.588748,0 along 1,0,0
  at wire_clamp 57,5,0 along 1,0,0
)=="};
std::string const expectedRopes{R"==(== two messenger wires
  contact 0,5,0.05 -> 70,5.2,0.05
  contact 0,5,-0.05 -> 70,5.2,-0.05
  messenger 0,6.4,0 -> 4,6.075003,0
  messenger 4,6.075003,0 -> 8,5.760466,0
  messenger 8,5.760466,0 -> 9,5.683466,0
  messenger 9,5.683466,0 -> 12,5.60689,0
  messenger 12,5.60689,0 -> 16,5.513942,0
  messenger 16,5.513942,0 -> 17.5,5.481783,0
  messenger 17.5,5.481783,0 -> 20,5.444074,0
  messenger 20,5.444074,0 -> 24,5.39224,0
  messenger 24,5.39224,0 -> 26.5,5.395714,0
  messenger 26.5,5.395714,0 -> 28,5.4,0
  messenger 28,5.4,0 -> 32,5.411429,0
  messenger 32,5.411429,0 -> 35.5,5.421429,0
  messenger 35.5,5.421429,0 -> 36,5.422857,0
  messenger 36,5.422857,0 -> 40,5.434286,0
  messenger 40,5.434286,0 -> 44,5.445714,0
  messenger 44,5.445714,0 -> 44.5,5.447143,0
  messenger 44.5,5.447143,0 -> 48,5.490211,0
  messenger 48,5.490211,0 -> 52,5.572178,0
  messenger 52,5.572178,0 -> 53.5,5.605613,0
  messenger 53.5,5.605613,0 -> 56,5.677227,0
  messenger 56,5.677227,0 -> 60,5.800309,0
  messenger 60,5.800309,0 -> 61,5.832713,0
  messenger 61,5.832713,0 -> 64,6.082592,0
  messenger 64,6.082592,0 -> 68,6.424915,0
  messenger 68,6.424915,0 -> 70,6.6,0
  y_rope 0,5.335642,0 -> 2.5,5.344828,0
  y_rope 2.5,5.344828,0 -> 5.5,5.375067,0
  y_rope 5.5,5.375067,0 -> 8.5,5.421718,0
  y_rope 8.5,5.421718,0 -> 9,5.433466,0
  messenger 9,5.433466,0 -> 12,5.30689,0
  messenger 12,5.30689,0 -> 16,5.213942,0
  messenger 16,5.213942,0 -> 17.5,5.181783,0
  messenger 17.5,5.181783,0 -> 20,5.144074,0
  messenger 20,5.144074,0 -> 24,5.09224,0
  messenger 24,5.09224,0 -> 26.5,5.095714,0
  messenger 26.5,5.095714,0 -> 28,5.1,0
  messenger 28,5.1,0 -> 32,5.111429,0
  messenger 32,5.111429,0 -> 35.5,5.121429,0
  messenger 35.5,5.121429,0 -> 36,5.122857,0
  messenger 36,5.122857,0 -> 40,5.134286,0
  messenger 40,5.134286,0 -> 44,5.145714,0
  messenger 44,5.145714,0 -> 44.5,5.147143,0
  messenger 44.5,5.147143,0 -> 48,5.190211,0
  messenger 48,5.190211,0 -> 52,5.272178,0
  messenger 52,5.272178,0 -> 53.5,5.305613,0
  messenger 53.5,5.305613,0 -> 56,5.377227,0
  messenger 56,5.377227,0 -> 60,5.500309,0
  messenger 60,5.500309,0 -> 61,5.582713,0
  y_rope 61,5.582713,0 -> 62.5,5.558176,0
  y_rope 62.5,5.558176,0 -> 65.5,5.533923,0
  y_rope 65.5,5.533923,0 -> 67.5,5.526944,0
  y_rope 67.5,5.526944,0 -> 70,5.532044,0
  hanger 2.5,5.344828,0 -> 2.5,5.007143,0.05
  hanger 5.5,5.375067,0 -> 5.5,5.015714,-0.05
  hanger 8.5,5.421718,0 -> 8.5,5.024286,0.05
  hanger 17.5,5.181783,0 -> 17.5,5.05,-0.05
  link 17.5,5.181783,0 -> 17.5,5.481783,0
  hanger 53.5,5.305613,0 -> 53.5,5.152857,-0.05
  link 53.5,5.305613,0 -> 53.5,5.605613,0
  hanger 62.5,5.558176,0 -> 62.5,5.178571,0.05
  hanger 65.5,5.533923,0 -> 65.5,5.187143,-0.05
  hanger 67.5,5.526944,0 -> 67.5,5.192857,0.05
  at y_clamp 9,5.433466,0 along 1,0,0
  at y_clamp 61,5.582713,0 along 1,0,0
  at rope_clamp 2.5,5.344828,0 along 1,0,0
  at wire_clamp 2.5,5.007143,0.05 along 1,0,0
  at rope_clamp 5.5,5.375067,0 along 1,0,0
  at wire_clamp 5.5,5.015714,-0.05 along 1,0,0
  at rope_clamp 8.5,5.421718,0 along 1,0,0
  at wire_clamp 8.5,5.024286,0.05 along 1,0,0
  at rope_clamp 17.5,5.181783,0 along 1,0,0
  at wire_clamp 17.5,5.05,-0.05 along 1,0,0
  at link_clamp 17.5,5.331783,0 along 1,0,0
  at rope_clamp 53.5,5.305613,0 along 1,0,0
  at wire_clamp 53.5,5.152857,-0.05 along 1,0,0
  at link_clamp 53.5,5.455613,0 along 1,0,0
  at rope_clamp 62.5,5.558176,0 along 1,0,0
  at wire_clamp 62.5,5.178571,0.05 along 1,0,0
  at rope_clamp 65.5,5.533923,0 along 1,0,0
  at wire_clamp 65.5,5.187143,-0.05 along 1,0,0
  at rope_clamp 67.5,5.526944,0 along 1,0,0
  at wire_clamp 67.5,5.192857,0.05 along 1,0,0
== two messenger wires, the lower one let go at the first support
  contact 0,5,0.05 -> 70,5.2,0.05
  contact 0,5,-0.05 -> 70,5.2,-0.05
  messenger 0,6.4,0 -> 2.5,6.289533,0
  messenger 2.5,6.289533,0 -> 4,6.22867,0
  messenger 4,6.22867,0 -> 5.5,6.169277,0
  messenger 5.5,6.169277,0 -> 8,6.077946,0
  messenger 8,6.077946,0 -> 8.5,6.06017,0
  messenger 8.5,6.06017,0 -> 12,5.952219,0
  messenger 12,5.952219,0 -> 16,5.838654,0
  messenger 16,5.838654,0 -> 17.5,5.798764,0
  messenger 17.5,5.798764,0 -> 20,5.74817,0
  messenger 20,5.74817,0 -> 24,5.675719,0
  messenger 24,5.675719,0 -> 26.5,5.635749,0
  messenger 26.5,5.635749,0 -> 28,5.6213,0
  messenger 28,5.6213,0 -> 32,5.589963,0
  messenger 32,5.589963,0 -> 35.5,5.571123,0
  messenger 35.5,5.571123,0 -> 36,5.57161,0
  messenger 36,5.57161,0 -> 40,5.581387,0
  messenger 40,5.581387,0 -> 44,5.601624,0
  messenger 44,5.601624,0 -> 44.5,5.604889,0
  messenger 44.5,5.604889,0 -> 48,5.64999,0
  messenger 48,5.64999,0 -> 52,5.711341,0
  messenger 52,5.711341,0 -> 53.5,5.737044,0
  messenger 53.5,5.737044,0 -> 56,5.795773,0
  messenger 56,5.795773,0 -> 60,5.898238,0
  messenger 60,5.898238,0 -> 61,5.925488,0
  messenger 61,5.925488,0 -> 64,6.144442,0
  messenger 64,6.144442,0 -> 68,6.445532,0
  messenger 68,6.445532,0 -> 70,6.6,0
  messenger 0,6.1,0 -> 2.5,5.989533,0
  messenger 2.5,5.989533,0 -> 4,5.92867,0
  messenger 4,5.92867,0 -> 5.5,5.869277,0
  messenger 5.5,5.869277,0 -> 8,5.777946,0
  messenger 8,5.777946,0 -> 8.5,5.76017,0
  messenger 8.5,5.76017,0 -> 12,5.652219,0
  messenger 12,5.652219,0 -> 16,5.538654,0
  messenger 16,5.538654,0 -> 17.5,5.498764,0
  messenger 17.5,5.498764,0 -> 20,5.44817,0
  messenger 20,5.44817,0 -> 24,5.375719,0
  messenger 24,5.375719,0 -> 26.5,5.335749,0
  messenger 26.5,5.335749,0 -> 28,5.3213,0
  messenger 28,5.3213,0 -> 32,5.289963,0
  messenger 32,5.289963,0 -> 35.5,5.271123,0
  messenger 35.5,5.271123,0 -> 36,5.27161,0
  messenger 36,5.27161,0 -> 40,5.281387,0
  messenger 40,5.281387,0 -> 44,5.301624,0
  messenger 44,5.301624,0 -> 44.5,5.304889,0
  messenger 44.5,5.304889,0 -> 48,5.34999,0
  messenger 48,5.34999,0 -> 52,5.411341,0
  messenger 52,5.411341,0 -> 53.5,5.437044,0
  messenger 53.5,5.437044,0 -> 56,5.495773,0
  messenger 56,5.495773,0 -> 60,5.598238,0
  messenger 60,5.598238,0 -> 61,5.675488,0
)=="
                              R"==(  y_rope 61,5.675488,0 -> 62.5,5.650951,0
  y_rope 62.5,5.650951,0 -> 65.5,5.626698,0
  y_rope 65.5,5.626698,0 -> 67.5,5.619719,0
  y_rope 67.5,5.619719,0 -> 70,5.624819,0
  hanger 2.5,5.989533,0 -> 2.5,5.007143,0.05
  link 2.5,5.989533,0 -> 2.5,6.289533,0
  hanger 5.5,5.869277,0 -> 5.5,5.015714,-0.05
  link 5.5,5.869277,0 -> 5.5,6.169277,0
  hanger 8.5,5.76017,0 -> 8.5,5.024286,0.05
  link 8.5,5.76017,0 -> 8.5,6.06017,0
  hanger 17.5,5.498764,0 -> 17.5,5.05,-0.05
  link 17.5,5.498764,0 -> 17.5,5.798764,0
  hanger 26.5,5.335749,0 -> 26.5,5.075714,0.05
  link 26.5,5.335749,0 -> 26.5,5.635749,0
  hanger 35.5,5.271123,0 -> 35.5,5.101429,-0.05
  link 35.5,5.271123,0 -> 35.5,5.571123,0
  hanger 44.5,5.304889,0 -> 44.5,5.127143,0.05
  link 44.5,5.304889,0 -> 44.5,5.604889,0
  hanger 53.5,5.437044,0 -> 53.5,5.152857,-0.05
  link 53.5,5.437044,0 -> 53.5,5.737044,0
  hanger 62.5,5.650951,0 -> 62.5,5.178571,0.05
  hanger 65.5,5.626698,0 -> 65.5,5.187143,-0.05
  hanger 67.5,5.619719,0 -> 67.5,5.192857,0.05
  at y_clamp 61,5.675488,0 along 1,0,0
  at rope_clamp 2.5,5.989533,0 along 1,0,0
  at wire_clamp 2.5,5.007143,0.05 along 1,0,0
  at link_clamp 2.5,6.139533,0 along 1,0,0
  at rope_clamp 5.5,5.869277,0 along 1,0,0
  at wire_clamp 5.5,5.015714,-0.05 along 1,0,0
  at link_clamp 5.5,6.019277,0 along 1,0,0
  at rope_clamp 8.5,5.76017,0 along 1,0,0
  at wire_clamp 8.5,5.024286,0.05 along 1,0,0
  at link_clamp 8.5,5.91017,0 along 1,0,0
  at rope_clamp 17.5,5.498764,0 along 1,0,0
  at wire_clamp 17.5,5.05,-0.05 along 1,0,0
  at link_clamp 17.5,5.648764,0 along 1,0,0
  at rope_clamp 26.5,5.335749,0 along 1,0,0
  at wire_clamp 26.5,5.075714,0.05 along 1,0,0
  at link_clamp 26.5,5.485749,0 along 1,0,0
  at rope_clamp 35.5,5.271123,0 along 1,0,0
  at wire_clamp 35.5,5.101429,-0.05 along 1,0,0
  at link_clamp 35.5,5.421123,0 along 1,0,0
  at rope_clamp 44.5,5.304889,0 along 1,0,0
  at wire_clamp 44.5,5.127143,0.05 along 1,0,0
  at link_clamp 44.5,5.454889,0 along 1,0,0
  at rope_clamp 53.5,5.437044,0 along 1,0,0
  at wire_clamp 53.5,5.152857,-0.05 along 1,0,0
  at link_clamp 53.5,5.587044,0 along 1,0,0
  at rope_clamp 62.5,5.650951,0 along 1,0,0
  at wire_clamp 62.5,5.178571,0.05 along 1,0,0
  at rope_clamp 65.5,5.626698,0 along 1,0,0
  at wire_clamp 65.5,5.187143,-0.05 along 1,0,0
  at rope_clamp 67.5,5.619719,0 along 1,0,0
  at wire_clamp 67.5,5.192857,0.05 along 1,0,0
== two messenger wires, the lower one ending apart from the upper one
  contact 0,5,0.05 -> 70,5.2,0.05
  contact 0,5,-0.05 -> 70,5.2,-0.05
  messenger 0,6.4,0 -> 2.5,6.302483,0
  messenger 2.5,6.302483,0 -> 4,6.249389,0
  messenger 4,6.249389,0 -> 5.5,6.197767,0
  messenger 5.5,6.197767,0 -> 8,6.119384,0
  messenger 8,6.119384,0 -> 8.5,6.104198,0
  messenger 8.5,6.104198,0 -> 12,6.014378,0
  messenger 12,6.014378,0 -> 16,5.921532,0
  messenger 16,5.921532,0 -> 17.5,5.889412,0
  messenger 17.5,5.889412,0 -> 20,5.851767,0
  messenger 20,5.851767,0 -> 24,5.800035,0
  messenger 24,5.800035,0 -> 26.5,5.773015,0
  messenger 26.5,5.773015,0 -> 28,5.766336,0
  messenger 28,5.766336,0 -> 32,5.755719,0
  messenger 32,5.755719,0 -> 35.5,5.755009,0
  messenger 35.5,5.755009,0 -> 36,5.758085,0
  messenger 36,5.758085,0 -> 40,5.788581,0
  messenger 40,5.788581,0 -> 44,5.829538,0
  messenger 44,5.829538,0 -> 44.5,5.835393,0
  messenger 44.5,5.835393,0 -> 48,5.898624,0
  messenger 48,5.898624,0 -> 52,5.980694,0
  messenger 52,5.980694,0 -> 53.5,6.014167,0
  messenger 53.5,6.014167,0 -> 56,6.085845,0
  messenger 56,6.085845,0 -> 60,6.20903,0
  messenger 60,6.20903,0 -> 62.5,6.291332,0
  messenger 62.5,6.291332,0 -> 64,6.347777,0
  messenger 64,6.347777,0 -> 65.5,6.405692,0
  messenger 65.5,6.405692,0 -> 67.5,6.488162,0
  messenger 67.5,6.488162,0 -> 68,6.510203,0
  messenger 68,6.510203,0 -> 70,6.6,0
  messenger 0,6.3,0.4 -> 2.5,6.184626,0.375
  messenger 2.5,6.184626,0.375 -> 4,6.120818,0.36
  messenger 4,6.120818,0.36 -> 5.5,6.058481,0.345
  messenger 5.5,6.058481,0.345 -> 8,5.962242,0.32
  messenger 8,5.962242,0.32 -> 8.5,5.943484,0.315
  messenger 8.5,5.943484,0.315 -> 12,5.828663,0.28
  messenger 12,5.828663,0.28 -> 16,5.707246,0.24
  messenger 16,5.707246,0.24 -> 17.5,5.664412,0.225
  messenger 17.5,5.664412,0.225 -> 20,5.60891,0.2
  messenger 20,5.60891,0.2 -> 24,5.528607,0.16
  messenger 24,5.528607,0.16 -> 26.5,5.483729,0.135
  messenger 26.5,5.483729,0.135 -> 28,5.466336,0.12
  messenger 28,5.466336,0.12 -> 32,5.427147,0.08
  messenger 32,5.427147,0.08 -> 35.5,5.401437,0.045
  messenger 35.5,5.401437,0.045 -> 36,5.400942,0.04
  messenger 36,5.400942,0.04 -> 40,5.402867,0
  messenger 40,5.402867,0 -> 44,5.415252,-0.04
  messenger 44,5.415252,-0.04 -> 44.5,5.417536,-0.045
  messenger 44.5,5.417536,-0.045 -> 48,5.455766,-0.08
  messenger 48,5.455766,-0.08 -> 52,5.509265,-0.12
  messenger 52,5.509265,-0.12 -> 53.5,5.532024,-0.135
  messenger 53.5,5.532024,-0.135 -> 56,5.585845,-0.16
  messenger 56,5.585845,-0.16 -> 60,5.680458,-0.2
  messenger 60,5.680458,-0.2 -> 62.5,5.744903,-0.225
  messenger 62.5,5.744903,-0.225 -> 64,5.790634,-0.24
  messenger 64,5.790634,-0.24 -> 65.5,5.837835,-0.255
  messenger 65.5,5.837835,-0.255 -> 67.5,5.906019,-0.275
  messenger 67.5,5.906019,-0.275 -> 68,5.924489,-0.28
  messenger 68,5.924489,-0.28 -> 70,6,-0.3
  hanger 2.5,6.002483,0 -> 2.5,5.007143,0.05
  link 2.5,6.002483,0 -> 2.5,6.302483,0
  hanger 5.5,5.897767,0 -> 5.5,5.015714,-0.05
  link 5.5,5.897767,0 -> 5.5,6.197767,0
  hanger 8.5,5.804198,0 -> 8.5,5.024286,0.05
  link 8.5,5.804198,0 -> 8.5,6.104198,0
  hanger 17.5,5.589412,0 -> 17.5,5.05,-0.05
  link 17.5,5.589412,0 -> 17.5,5.889412,0
  hanger 26.5,5.473015,0 -> 26.5,5.075714,0.05
  link 26.5,5.473015,0 -> 26.5,5.773015,0
  hanger 35.5,5.455009,0 -> 35.5,5.101429,-0.05
  link 35.5,5.455009,0 -> 35.5,5.755009,0
  hanger 44.5,5.535393,0 -> 44.5,5.127143,0.05
  link 44.5,5.535393,0 -> 44.5,5.835393,0
  hanger 53.5,5.714167,0 -> 53.5,5.152857,-0.05
  link 53.5,5.714167,0 -> 53.5,6.014167,0
)=="
                              R"==(  hanger 62.5,5.991332,0 -> 62.5,5.178571,0.05
  link 62.5,5.991332,0 -> 62.5,6.291332,0
  hanger 65.5,6.105692,0 -> 65.5,5.187143,-0.05
  link 65.5,6.105692,0 -> 65.5,6.405692,0
  hanger 67.5,6.188162,0 -> 67.5,5.192857,0.05
  link 67.5,6.188162,0 -> 67.5,6.488162,0
  at rope_clamp 2.5,6.002483,0 along 1,0,0
  at wire_clamp 2.5,5.007143,0.05 along 1,0,0
  at link_clamp 2.5,6.152483,0 along 1,0,0
  at rope_clamp 5.5,5.897767,0 along 1,0,0
  at wire_clamp 5.5,5.015714,-0.05 along 1,0,0
  at link_clamp 5.5,6.047767,0 along 1,0,0
  at rope_clamp 8.5,5.804198,0 along 1,0,0
  at wire_clamp 8.5,5.024286,0.05 along 1,0,0
  at link_clamp 8.5,5.954198,0 along 1,0,0
  at rope_clamp 17.5,5.589412,0 along 1,0,0
  at wire_clamp 17.5,5.05,-0.05 along 1,0,0
  at link_clamp 17.5,5.739412,0 along 1,0,0
  at rope_clamp 26.5,5.473015,0 along 1,0,0
  at wire_clamp 26.5,5.075714,0.05 along 1,0,0
  at link_clamp 26.5,5.623015,0 along 1,0,0
  at rope_clamp 35.5,5.455009,0 along 1,0,0
  at wire_clamp 35.5,5.101429,-0.05 along 1,0,0
  at link_clamp 35.5,5.605009,0 along 1,0,0
  at rope_clamp 44.5,5.535393,0 along 1,0,0
  at wire_clamp 44.5,5.127143,0.05 along 1,0,0
  at link_clamp 44.5,5.685393,0 along 1,0,0
  at rope_clamp 53.5,5.714167,0 along 1,0,0
  at wire_clamp 53.5,5.152857,-0.05 along 1,0,0
  at link_clamp 53.5,5.864167,0 along 1,0,0
  at rope_clamp 62.5,5.991332,0 along 1,0,0
  at wire_clamp 62.5,5.178571,0.05 along 1,0,0
  at link_clamp 62.5,6.141332,0 along 1,0,0
  at rope_clamp 65.5,6.105692,0 along 1,0,0
  at wire_clamp 65.5,5.187143,-0.05 along 1,0,0
  at link_clamp 65.5,6.255692,0 along 1,0,0
  at rope_clamp 67.5,6.188162,0 along 1,0,0
  at wire_clamp 67.5,5.192857,0.05 along 1,0,0
  at link_clamp 67.5,6.338162,0 along 1,0,0
== two messenger wires, the lower one ending apart at the first support, a Y rope at the second
  contact 0,5,0.05 -> 70,5.2,0.05
  contact 0,5,-0.05 -> 70,5.2,-0.05
  messenger 0,6.4,0 -> 2.5,6.289533,0
  messenger 2.5,6.289533,0 -> 4,6.22867,0
  messenger 4,6.22867,0 -> 5.5,6.169277,0
  messenger 5.5,6.169277,0 -> 8,6.077946,0
  messenger 8,6.077946,0 -> 8.5,6.06017,0
  messenger 8.5,6.06017,0 -> 12,5.952219,0
  messenger 12,5.952219,0 -> 16,5.838654,0
  messenger 16,5.838654,0 -> 17.5,5.798764,0
  messenger 17.5,5.798764,0 -> 20,5.74817,0
  messenger 20,5.74817,0 -> 24,5.675719,0
  messenger 24,5.675719,0 -> 26.5,5.635749,0
  messenger 26.5,5.635749,0 -> 28,5.6213,0
  messenger 28,5.6213,0 -> 32,5.589963,0
  messenger 32,5.589963,0 -> 35.5,5.571123,0
  messenger 35.5,5.571123,0 -> 36,5.57161,0
  messenger 36,5.57161,0 -> 40,5.581387,0
  messenger 40,5.581387,0 -> 44,5.601624,0
  messenger 44,5.601624,0 -> 44.5,5.604889,0
  messenger 44.5,5.604889,0 -> 48,5.64999,0
  messenger 48,5.64999,0 -> 52,5.711341,0
  messenger 52,5.711341,0 -> 53.5,5.737044,0
  messenger 53.5,5.737044,0 -> 56,5.795773,0
  messenger 56,5.795773,0 -> 60,5.898238,0
  messenger 60,5.898238,0 -> 61,5.925488,0
  messenger 61,5.925488,0 -> 64,6.144442,0
  messenger 64,6.144442,0 -> 68,6.445532,0
  messenger 68,6.445532,0 -> 70,6.6,0
  messenger 0,6.3,0.4 -> 2.5,6.18239,0.385714
  messenger 2.5,6.18239,0.385714 -> 4,6.117241,0.377143
  messenger 4,6.117241,0.377143 -> 5.5,6.053563,0.368571
  messenger 5.5,6.053563,0.368571 -> 8,5.955088,0.354286
  messenger 8,5.955088,0.354286 -> 8.5,5.935884,0.351429
  messenger 8.5,5.935884,0.351429 -> 12,5.817933,0.331429
  messenger 12,5.817933,0.331429 -> 16,5.69294,0.308571
  messenger 16,5.69294,0.308571 -> 17.5,5.648764,0.3
  messenger 17.5,5.648764,0.3 -> 20,5.591027,0.285714
  messenger 20,5.591027,0.285714 -> 24,5.507147,0.262857
  messenger 24,5.507147,0.262857 -> 26.5,5.460034,0.248571
  messenger 26.5,5.460034,0.248571 -> 28,5.4413,0.24
  messenger 28,5.4413,0.24 -> 32,5.398534,0.217143
  messenger 32,5.398534,0.217143 -> 35.5,5.369695,0.197143
  messenger 35.5,5.369695,0.197143 -> 36,5.368753,0.194286
  messenger 36,5.368753,0.194286 -> 40,5.367101,0.171429
  messenger 40,5.367101,0.171429 -> 44,5.375909,0.148571
  messenger 44,5.375909,0.148571 -> 44.5,5.377746,0.145714
  messenger 44.5,5.377746,0.145714 -> 48,5.412847,0.125714
  messenger 48,5.412847,0.125714 -> 52,5.462769,0.102857
  messenger 52,5.462769,0.102857 -> 53.5,5.484187,0.094286
  messenger 53.5,5.484187,0.094286 -> 56,5.535773,0.08
  messenger 56,5.535773,0.08 -> 60,5.626809,0.057143
  messenger 60,5.626809,0.057143 -> 61,5.675488,0
  y_rope 61,5.675488,0 -> 62.5,5.650951,0
  y_rope 62.5,5.650951,0 -> 65.5,5.626698,0
  y_rope 65.5,5.626698,0 -> 67.5,5.619719,0
  y_rope 67.5,5.619719,0 -> 70,5.624819,0
  hanger 2.5,5.989533,0 -> 2.5,5.007143,0.05
  link 2.5,5.989533,0 -> 2.5,6.289533,0
  hanger 5.5,5.869277,0 -> 5.5,5.015714,-0.05
  link 5.5,5.869277,0 -> 5.5,6.169277,0
  hanger 8.5,5.76017,0 -> 8.5,5.024286,0.05
  link 8.5,5.76017,0 -> 8.5,6.06017,0
  hanger 17.5,5.498764,0 -> 17.5,5.05,-0.05
  link 17.5,5.498764,0 -> 17.5,5.798764,0
  hanger 26.5,5.335749,0 -> 26.5,5.075714,0.05
  link 26.5,5.335749,0 -> 26.5,5.635749,0
  hanger 35.5,5.271123,0 -> 35.5,5.101429,-0.05
  link 35.5,5.271123,0 -> 35.5,5.571123,0
  hanger 44.5,5.304889,0 -> 44.5,5.127143,0.05
  link 44.5,5.304889,0 -> 44.5,5.604889,0
  hanger 53.5,5.437044,0 -> 53.5,5.152857,-0.05
  link 53.5,5.437044,0 -> 53.5,5.737044,0
  hanger 62.5,5.650951,0 -> 62.5,5.178571,0.05
  hanger 65.5,5.626698,0 -> 65.5,5.187143,-0.05
  hanger 67.5,5.619719,0 -> 67.5,5.192857,0.05
  at y_clamp 61,5.675488,0 along 1,0,0
  at rope_clamp 2.5,5.989533,0 along 1,0,0
  at wire_clamp 2.5,5.007143,0.05 along 1,0,0
  at link_clamp 2.5,6.139533,0 along 1,0,0
  at rope_clamp 5.5,5.869277,0 along 1,0,0
  at wire_clamp 5.5,5.015714,-0.05 along 1,0,0
  at link_clamp 5.5,6.019277,0 along 1,0,0
  at rope_clamp 8.5,5.76017,0 along 1,0,0
  at wire_clamp 8.5,5.024286,0.05 along 1,0,0
  at link_clamp 8.5,5.91017,0 along 1,0,0
  at rope_clamp 17.5,5.498764,0 along 1,0,0
  at wire_clamp 17.5,5.05,-0.05 along 1,0,0
  at link_clamp 17.5,5.648764,0 along 1,0,0
)=="
                              R"==(  at rope_clamp 26.5,5.335749,0 along 1,0,0
  at wire_clamp 26.5,5.075714,0.05 along 1,0,0
  at link_clamp 26.5,5.485749,0 along 1,0,0
  at rope_clamp 35.5,5.271123,0 along 1,0,0
  at wire_clamp 35.5,5.101429,-0.05 along 1,0,0
  at link_clamp 35.5,5.421123,0 along 1,0,0
  at rope_clamp 44.5,5.304889,0 along 1,0,0
  at wire_clamp 44.5,5.127143,0.05 along 1,0,0
  at link_clamp 44.5,5.454889,0 along 1,0,0
  at rope_clamp 53.5,5.437044,0 along 1,0,0
  at wire_clamp 53.5,5.152857,-0.05 along 1,0,0
  at link_clamp 53.5,5.587044,0 along 1,0,0
  at rope_clamp 62.5,5.650951,0 along 1,0,0
  at wire_clamp 62.5,5.178571,0.05 along 1,0,0
  at rope_clamp 65.5,5.626698,0 along 1,0,0
  at wire_clamp 65.5,5.187143,-0.05 along 1,0,0
  at rope_clamp 67.5,5.619719,0 along 1,0,0
  at wire_clamp 67.5,5.192857,0.05 along 1,0,0
== two messenger wires with no gap between them
  contact 0,5,0.05 -> 70,5.2,0.05
  contact 0,5,-0.05 -> 70,5.2,-0.05
  messenger 0,6.4,0 -> 4,6.075003,0
  messenger 4,6.075003,0 -> 8,5.760466,0
  messenger 8,5.760466,0 -> 9,5.683466,0
  messenger 9,5.683466,0 -> 12,5.60689,0
  messenger 12,5.60689,0 -> 16,5.513942,0
  messenger 16,5.513942,0 -> 17.5,5.481783,0
  messenger 17.5,5.481783,0 -> 20,5.444074,0
  messenger 20,5.444074,0 -> 24,5.39224,0
  messenger 24,5.39224,0 -> 26.5,5.365155,0
  messenger 26.5,5.365155,0 -> 28,5.358438,0
  messenger 28,5.358438,0 -> 32,5.347717,0
  messenger 32,5.347717,0 -> 35.5,5.346917,0
  messenger 35.5,5.346917,0 -> 36,5.349981,0
  messenger 36,5.349981,0 -> 40,5.380374,0
  messenger 40,5.380374,0 -> 44,5.421228,0
  messenger 44,5.421228,0 -> 44.5,5.42707,0
  messenger 44.5,5.42707,0 -> 48,5.490211,0
  messenger 48,5.490211,0 -> 52,5.572178,0
  messenger 52,5.572178,0 -> 53.5,5.605613,0
  messenger 53.5,5.605613,0 -> 56,5.677227,0
  messenger 56,5.677227,0 -> 60,5.800309,0
  messenger 60,5.800309,0 -> 61,5.832713,0
  messenger 61,5.832713,0 -> 64,6.082592,0
  messenger 64,6.082592,0 -> 68,6.424915,0
  messenger 68,6.424915,0 -> 70,6.6,0
  y_rope 0,5.585642,0 -> 2.5,5.594828,0
  y_rope 2.5,5.594828,0 -> 5.5,5.625067,0
  y_rope 5.5,5.625067,0 -> 8.5,5.671718,0
  y_rope 8.5,5.671718,0 -> 9,5.683466,0
  messenger 9,5.683466,0 -> 12,5.60689,0
  messenger 12,5.60689,0 -> 16,5.513942,0
  messenger 16,5.513942,0 -> 17.5,5.481783,0
  messenger 17.5,5.481783,0 -> 20,5.444074,0
  messenger 20,5.444074,0 -> 24,5.39224,0
  messenger 24,5.39224,0 -> 26.5,5.365155,0
  messenger 26.5,5.365155,0 -> 28,5.358438,0
  messenger 28,5.358438,0 -> 32,5.347717,0
  messenger 32,5.347717,0 -> 35.5,5.346917,0
  messenger 35.5,5.346917,0 -> 36,5.349981,0
  messenger 36,5.349981,0 -> 40,5.380374,0
  messenger 40,5.380374,0 -> 44,5.421228,0
  messenger 44,5.421228,0 -> 44.5,5.42707,0
  messenger 44.5,5.42707,0 -> 48,5.490211,0
  messenger 48,5.490211,0 -> 52,5.572178,0
  messenger 52,5.572178,0 -> 53.5,5.605613,0
  messenger 53.5,5.605613,0 -> 56,5.677227,0
  messenger 56,5.677227,0 -> 60,5.800309,0
  messenger 60,5.800309,0 -> 61,5.832713,0
  y_rope 61,5.832713,0 -> 62.5,5.808176,0
  y_rope 62.5,5.808176,0 -> 65.5,5.783923,0
  y_rope 65.5,5.783923,0 -> 67.5,5.776944,0
  y_rope 67.5,5.776944,0 -> 70,5.782044,0
  hanger 2.5,5.594828,0 -> 2.5,5.007143,0.05
  hanger 5.5,5.625067,0 -> 5.5,5.015714,-0.05
  hanger 8.5,5.671718,0 -> 8.5,5.024286,0.05
  hanger 17.5,5.481783,0 -> 17.5,5.05,-0.05
  hanger 26.5,5.365155,0 -> 26.5,5.075714,0.05
  hanger 35.5,5.346917,0 -> 35.5,5.101429,-0.05
  hanger 44.5,5.42707,0 -> 44.5,5.127143,0.05
  hanger 53.5,5.605613,0 -> 53.5,5.152857,-0.05
  hanger 62.5,5.808176,0 -> 62.5,5.178571,0.05
  hanger 65.5,5.783923,0 -> 65.5,5.187143,-0.05
  hanger 67.5,5.776944,0 -> 67.5,5.192857,0.05
  at y_clamp 9,5.683466,0 along 1,0,0
  at y_clamp 61,5.832713,0 along 1,0,0
  at rope_clamp 2.5,5.594828,0 along 1,0,0
  at wire_clamp 2.5,5.007143,0.05 along 1,0,0
  at rope_clamp 5.5,5.625067,0 along 1,0,0
  at wire_clamp 5.5,5.015714,-0.05 along 1,0,0
  at rope_clamp 8.5,5.671718,0 along 1,0,0
  at wire_clamp 8.5,5.024286,0.05 along 1,0,0
  at rope_clamp 17.5,5.481783,0 along 1,0,0
  at wire_clamp 17.5,5.05,-0.05 along 1,0,0
  at rope_clamp 26.5,5.365155,0 along 1,0,0
  at wire_clamp 26.5,5.075714,0.05 along 1,0,0
  at rope_clamp 35.5,5.346917,0 along 1,0,0
  at wire_clamp 35.5,5.101429,-0.05 along 1,0,0
  at rope_clamp 44.5,5.42707,0 along 1,0,0
  at wire_clamp 44.5,5.127143,0.05 along 1,0,0
  at rope_clamp 53.5,5.605613,0 along 1,0,0
  at wire_clamp 53.5,5.152857,-0.05 along 1,0,0
  at rope_clamp 62.5,5.808176,0 along 1,0,0
  at wire_clamp 62.5,5.178571,0.05 along 1,0,0
  at rope_clamp 65.5,5.783923,0 along 1,0,0
  at wire_clamp 65.5,5.187143,-0.05 along 1,0,0
  at rope_clamp 67.5,5.776944,0 along 1,0,0
  at wire_clamp 67.5,5.192857,0.05 along 1,0,0
== two messenger wires in a span without hangers, the lower one ending apart
  contact 0,5,0.05 -> 70,5.2,0.05
  contact 0,5,-0.05 -> 70,5.2,-0.05
  messenger 0,6.4,0 -> 2,6.361257,0
  messenger 2,6.361257,0 -> 4,6.32513,0
  messenger 4,6.32513,0 -> 6,6.291618,0
  messenger 6,6.291618,0 -> 8,6.260721,0
  messenger 8,6.260721,0 -> 10,6.232438,0
  messenger 10,6.232438,0 -> 12,6.206771,0
  messenger 12,6.206771,0 -> 14,6.18372,0
  messenger 14,6.18372,0 -> 16,6.163283,0
  messenger 16,6.163283,0 -> 18,6.145461,0
  messenger 18,6.145461,0 -> 20,6.130255,0
  messenger 20,6.130255,0 -> 22,6.117663,0
  messenger 22,6.117663,0 -> 24,6.107687,0
  messenger 24,6.107687,0 -> 26,6.100325,0
  messenger 26,6.100325,0 -> 28,6.095579,0
  messenger 28,6.095579,0 -> 30,6.093448,0
  messenger 30,6.093448,0 -> 32,6.093932,0
  messenger 32,6.093932,0 -> 34,6.097032,0
  messenger 34,6.097032,0 -> 36,6.102746,0
  messenger 36,6.102746,0 -> 38,6.111075,0
  messenger 38,6.111075,0 -> 40,6.12202,0
  messenger 40,6.12202,0 -> 42,6.135579,0
  messenger 42,6.135579,0 -> 44,6.151754,0
  messenger 44,6.151754,0 -> 46,6.170544,0
  messenger 46,6.170544,0 -> 48,6.191949,0
  messenger 48,6.191949,0 -> 50,6.215969,0
  messenger 50,6.215969,0 -> 52,6.242604,0
)=="
                              R"==(  messenger 52,6.242604,0 -> 54,6.271854,0
  messenger 54,6.271854,0 -> 56,6.30372,0
  messenger 56,6.30372,0 -> 58,6.3382,0
  messenger 58,6.3382,0 -> 60,6.375296,0
  messenger 60,6.375296,0 -> 62,6.415006,0
  messenger 62,6.415006,0 -> 64,6.457332,0
  messenger 64,6.457332,0 -> 66,6.502273,0
  messenger 66,6.502273,0 -> 68,6.549829,0
  messenger 68,6.549829,0 -> 70,6.6,0
  messenger 0,6.3,0.4 -> 2,6.255543,0.388571
  messenger 2,6.255543,0.388571 -> 4,6.213701,0.377143
  messenger 4,6.213701,0.377143 -> 6,6.174475,0.365714
  messenger 6,6.174475,0.365714 -> 8,6.137863,0.354286
  messenger 8,6.137863,0.354286 -> 10,6.103867,0.342857
  messenger 10,6.103867,0.342857 -> 12,6.072486,0.331429
  messenger 12,6.072486,0.331429 -> 14,6.04372,0.32
  messenger 14,6.04372,0.32 -> 16,6.017568,0.308571
  messenger 16,6.017568,0.308571 -> 18,5.994033,0.297143
  messenger 18,5.994033,0.297143 -> 20,5.973112,0.285714
  messenger 20,5.973112,0.285714 -> 22,5.954806,0.274286
  messenger 22,5.954806,0.274286 -> 24,5.939115,0.262857
  messenger 24,5.939115,0.262857 -> 26,5.92604,0.251429
  messenger 26,5.92604,0.251429 -> 28,5.915579,0.24
  messenger 28,5.915579,0.24 -> 30,5.907734,0.228571
  messenger 30,5.907734,0.228571 -> 32,5.902504,0.217143
  messenger 32,5.902504,0.217143 -> 34,5.899889,0.205714
  messenger 34,5.899889,0.205714 -> 36,5.899889,0.194286
  messenger 36,5.899889,0.194286 -> 38,5.902504,0.182857
  messenger 38,5.902504,0.182857 -> 40,5.907734,0.171429
  messenger 40,5.907734,0.171429 -> 42,5.915579,0.16
  messenger 42,5.915579,0.16 -> 44,5.92604,0.148571
  messenger 44,5.92604,0.148571 -> 46,5.939115,0.137143
  messenger 46,5.939115,0.137143 -> 48,5.954806,0.125714
  messenger 48,5.954806,0.125714 -> 50,5.973112,0.114286
  messenger 50,5.973112,0.114286 -> 52,5.994033,0.102857
  messenger 52,5.994033,0.102857 -> 54,6.017568,0.091429
  messenger 54,6.017568,0.091429 -> 56,6.04372,0.08
  messenger 56,6.04372,0.08 -> 58,6.072486,0.068571
  messenger 58,6.072486,0.068571 -> 60,6.103867,0.057143
  messenger 60,6.103867,0.057143 -> 62,6.137863,0.045714
  messenger 62,6.137863,0.045714 -> 64,6.174475,0.034286
  messenger 64,6.174475,0.034286 -> 66,6.213701,0.022857
  messenger 66,6.213701,0.022857 -> 68,6.255543,0.011429
  messenger 68,6.255543,0.011429 -> 70,6.3,0
)=="};
std::string const expectedRoundY{R"==(== the span before the support
  contact 0,5,0.05 -> 60,5,0.05
  contact 0,5,-0.05 -> 60,5,-0.05
  messenger 0,6.7,0 -> 4,6.453199,0
  messenger 4,6.453199,0 -> 7,6.276008,0
  messenger 7,6.276008,0 -> 8,6.238801,0
  messenger 8,6.238801,0 -> 12,6.096512,0
  messenger 12,6.096512,0 -> 14,6.029291,0
  messenger 14,6.029291,0 -> 16,5.982681,0
  messenger 16,5.982681,0 -> 20,5.897308,0
  messenger 20,5.897308,0 -> 22,5.858544,0
  messenger 22,5.858544,0 -> 24,5.840392,0
  messenger 24,5.840392,0 -> 28,5.811935,0
  messenger 28,5.811935,0 -> 30,5.801628,0
  messenger 30,5.801628,0 -> 32,5.811935,0
  messenger 32,5.811935,0 -> 36,5.840392,0
  messenger 36,5.840392,0 -> 38,5.858544,0
  messenger 38,5.858544,0 -> 40,5.897308,0
  messenger 40,5.897308,0 -> 44,5.982681,0
  messenger 44,5.982681,0 -> 46,6.029291,0
  messenger 46,6.029291,0 -> 48,6.096512,0
  messenger 48,6.096512,0 -> 52,6.238801,0
  messenger 52,6.238801,0 -> 53,6.276008,0
  messenger 53,6.276008,0 -> 56,6.453199,0
  messenger 56,6.453199,0 -> 60,6.7,0
  y_rope 0,6.037029,0 -> 3,6.043544,0
  y_rope 3,6.043544,0 -> 6,6.180206,0
  y_rope 6,6.180206,0 -> 7,6.276008,0
  y_rope 53,6.276008,0 -> 53.992857,6.180206,0.021429
  y_rope 53.992857,6.180206,0.021429 -> 54.971429,6.134652,0.085714
  y_rope 54.971429,6.134652,0.085714 -> 55.935714,6.089098,0.192857
  y_rope 55.935714,6.089098,0.192857 -> 56.885714,6.043544,0.342857
  y_rope 56.885714,6.043544,0.342857 -> 57.821429,6.041372,0.535714
  y_rope 57.821429,6.041372,0.535714 -> 58.742857,6.039201,0.771429
  y_rope 58.742857,6.039201,0.771429 -> 59.65,6.037029,1.05
  hanger 3,6.043544,0 -> 3,5,0.05
  hanger 6,6.180206,0 -> 6,5,-0.05
  hanger 14,6.029291,0 -> 14,5,0.05
  hanger 22,5.858544,0 -> 22,5,-0.05
  hanger 30,5.801628,0 -> 30,5,0.05
  hanger 38,5.858544,0 -> 38,5,-0.05
  hanger 46,6.029291,0 -> 46,5,0.05
  hanger 53.992857,6.180206,0.021429 -> 54,5,-0.05
  hanger 56.885714,6.043544,0.342857 -> 57,5,0.05
  at y_clamp 7,6.276008,0 along 1,0,0
  at y_clamp 53,6.276008,0 along 1,0,0
  at rope_clamp 3,6.043544,0 along 1,0,0
  at wire_clamp 3,5,0.05 along 1,0,0
  at rope_clamp 6,6.180206,0 along 1,0,0
  at wire_clamp 6,5,-0.05 along 1,0,0
  at rope_clamp 14,6.029291,0 along 1,0,0
  at wire_clamp 14,5,0.05 along 1,0,0
  at rope_clamp 22,5.858544,0 along 1,0,0
  at wire_clamp 22,5,-0.05 along 1,0,0
  at rope_clamp 30,5.801628,0 along 1,0,0
  at wire_clamp 30,5,0.05 along 1,0,0
  at rope_clamp 38,5.858544,0 along 1,0,0
  at wire_clamp 38,5,-0.05 along 1,0,0
  at rope_clamp 46,6.029291,0 along 1,0,0
  at wire_clamp 46,5,0.05 along 1,0,0
  at rope_clamp 53.992857,6.180206,0.021429 along 1,0,0
  at wire_clamp 54,5,-0.05 along 1,0,0
  at rope_clamp 56.885714,6.043544,0.342857 along 1,0,0
  at wire_clamp 57,5,0.05 along 1,0,0
== the span after the support
  contact 59.97,5,0.04 -> 107.97,5.2,36.04
  contact 60.03,5,-0.04 -> 108.03,5.2,35.96
  messenger 60,6.7,0 -> 63.2,6.46568,2.4
  messenger 63.2,6.46568,2.4 -> 65.6,6.29785,4.2
  messenger 65.6,6.29785,4.2 -> 66.4,6.264066,4.8
  messenger 66.4,6.264066,4.8 -> 69.6,6.135468,7.2
  messenger 69.6,6.135468,7.2 -> 71.2,6.075092,8.4
  messenger 71.2,6.075092,8.4 -> 72.8,6.034231,9.6
  messenger 72.8,6.034231,9.6 -> 76,5.960353,12
  messenger 76,5.960353,12 -> 77.2,5.935346,12.9
  messenger 77.2,5.935346,12.9 -> 79.2,5.91806,14.4
  messenger 79.2,5.91806,14.4 -> 82.4,5.898903,16.8
  messenger 82.4,5.898903,16.8 -> 83.2,5.895748,17.4
  messenger 83.2,5.895748,17.4 -> 85.6,5.915554,19.2
  messenger 85.6,5.915554,19.2 -> 88.8,5.951116,21.6
  messenger 88.8,5.951116,21.6 -> 89.2,5.956297,21.9
  messenger 89.2,5.956297,21.9 -> 92,6.026713,24
  messenger 92,6.026713,24 -> 95.2,6.116995,26.4
  messenger 95.2,6.116995,26.4 -> 98.4,6.251537,28.8
  messenger 98.4,6.251537,28.8 -> 101.2,6.377841,30.9
  messenger 101.2,6.377841,30.9 -> 101.6,6.400214,31.2
  messenger 101.6,6.400214,31.2 -> 104.8,6.585084,33.6
  messenger 104.8,6.585084,33.6 -> 105.6,6.632936,34.2
  messenger 105.6,6.632936,34.2 -> 108,6.8,36
  y_rope 59.65,6.050901,1.05 -> 60.542857,6.056406,1.371429
  y_rope 60.542857,6.056406,1.371429 -> 61.421429,6.061911,1.735714
  y_rope 61.421429,6.061911,1.735714 -> 62.285714,6.067416,2.142857
  y_rope 62.285714,6.067416,2.142857 -> 63.030246,6.112327,2.534263
  y_rope 63.030246,6.112327,2.534263 -> 63.763839,6.157239,2.958482
  y_rope 63.763839,6.157239,2.958482 -> 64.486496,6.202151,3.415513
  y_rope 64.486496,6.202151,3.415513 -> 65.198214,6.247062,3.905357
  y_rope 65.198214,6.247062,3.905357 -> 65.6,6.29785,4.2
  hanger 62.285714,6.067416,2.142857 -> 62.37,5.01,1.84
  hanger 65.198214,6.247062,3.905357 -> 65.23,5.021667,3.86
  hanger 71.2,6.075092,8.4 -> 71.17,5.046667,8.44
  hanger 77.2,5.935346,12.9 -> 77.23,5.071667,12.86
  hanger 83.2,5.895748,17.4 -> 83.17,5.096667,17.44
  hanger 89.2,5.956297,21.9 -> 89.23,5.121667,21.86
  hanger 95.2,6.116995,26.4 -> 95.17,5.146667,26.44
  hanger 101.2,6.377841,30.9 -> 101.23,5.171667,30.86
  hanger 105.6,6.632936,34.2 -> 105.57,5.19,34.24
  at y_clamp 65.6,6.29785,4.2 along 0.8,0,0.6
  at rope_clamp 62.285714,6.067416,2.142857 along 0.8,0,0.6
  at wire_clamp 62.37,5.01,1.84 along 0.8,0,0.6
  at rope_clamp 65.198214,6.247062,3.905357 along 0.8,0,0.6
  at wire_clamp 65.23,5.021667,3.86 along 0.8,0,0.6
  at rope_clamp 71.2,6.075092,8.4 along 0.8,0,0.6
  at wire_clamp 71.17,5.046667,8.44 along 0.8,0,0.6
  at rope_clamp 77.2,5.935346,12.9 along 0.8,0,0.6
  at wire_clamp 77.23,5.071667,12.86 along 0.8,0,0.6
  at rope_clamp 83.2,5.895748,17.4 along 0.8,0,0.6
  at wire_clamp 83.17,5.096667,17.44 along 0.8,0,0.6
  at rope_clamp 89.2,5.956297,21.9 along 0.8,0,0.6
  at wire_clamp 89.23,5.121667,21.86 along 0.8,0,0.6
  at rope_clamp 95.2,6.116995,26.4 along 0.8,0,0.6
  at wire_clamp 95.17,5.146667,26.44 along 0.8,0,0.6
  at rope_clamp 101.2,6.377841,30.9 along 0.8,0,0.6
  at wire_clamp 101.23,5.171667,30.86 along 0.8,0,0.6
  at rope_clamp 105.6,6.632936,34.2 along 0.8,0,0.6
)=="
                              R"==(  at wire_clamp 105.57,5.19,34.24 along 0.8,0,0.6
)=="};
std::string const expectedRoundRopes{R"==(== the span before the support
  contact 0,5,0.05 -> 60,5,0.05
  contact 0,5,-0.05 -> 60,5,-0.05
  messenger 0,6.7,0 -> 4,6.412696,0
  messenger 4,6.412696,0 -> 7,6.204083,0
  messenger 7,6.204083,0 -> 8,6.178124,0
  messenger 8,6.178124,0 -> 12,6.080829,0
  messenger 12,6.080829,0 -> 14,6.036104,0
  messenger 14,6.036104,0 -> 16,6.002992,0
  messenger 16,6.002992,0 -> 20,5.944615,0
  messenger 20,5.944615,0 -> 22,5.919349,0
  messenger 22,5.919349,0 -> 24,5.905697,0
  messenger 24,5.905697,0 -> 28,5.886238,0
  messenger 28,5.886238,0 -> 30,5.880431,0
  messenger 30,5.880431,0 -> 32,5.886238,0
  messenger 32,5.886238,0 -> 36,5.905697,0
  messenger 36,5.905697,0 -> 38,5.919349,0
  messenger 38,5.919349,0 -> 40,5.944615,0
  messenger 40,5.944615,0 -> 44,6.002992,0
  messenger 44,6.002992,0 -> 46,6.036104,0
  messenger 46,6.036104,0 -> 48,6.080829,0
  messenger 48,6.080829,0 -> 52,6.178124,0
  messenger 52,6.178124,0 -> 53,6.204083,0
  messenger 53,6.204083,0 -> 56,6.412696,0
  messenger 56,6.412696,0 -> 60,6.7,0
  y_rope 0,5.911186,0 -> 3,5.914128,0
  y_rope 3,5.914128,0 -> 6,5.938423,0
  y_rope 6,5.938423,0 -> 7,5.954083,0
  messenger 7,5.954083,0 -> 8,5.878124,0
  messenger 8,5.878124,0 -> 12,5.780829,0
  messenger 12,5.780829,0 -> 14,5.736104,0
  messenger 14,5.736104,0 -> 16,5.702992,0
  messenger 16,5.702992,0 -> 20,5.644615,0
  messenger 20,5.644615,0 -> 22,5.619349,0
  messenger 22,5.619349,0 -> 24,5.605697,0
  messenger 24,5.605697,0 -> 28,5.586238,0
  messenger 28,5.586238,0 -> 30,5.580431,0
  messenger 30,5.580431,0 -> 32,5.586238,0
  messenger 32,5.586238,0 -> 36,5.605697,0
  messenger 36,5.605697,0 -> 38,5.619349,0
  messenger 38,5.619349,0 -> 40,5.644615,0
  messenger 40,5.644615,0 -> 44,5.702992,0
  messenger 44,5.702992,0 -> 46,5.736104,0
  messenger 46,5.736104,0 -> 48,5.780829,0
  messenger 48,5.780829,0 -> 52,5.878124,0
  messenger 52,5.878124,0 -> 53,5.954083,0
  y_rope 53,5.954083,0 -> 53.992857,5.938423,0.021429
  y_rope 53.992857,5.938423,0.021429 -> 54.971429,5.930325,0.085714
  y_rope 54.971429,5.930325,0.085714 -> 55.935714,5.922226,0.192857
  y_rope 55.935714,5.922226,0.192857 -> 56.885714,5.914128,0.342857
  y_rope 56.885714,5.914128,0.342857 -> 57.821429,5.913148,0.535714
  y_rope 57.821429,5.913148,0.535714 -> 58.742857,5.912167,0.771429
  y_rope 58.742857,5.912167,0.771429 -> 59.65,5.911186,1.05
  hanger 3,5.914128,0 -> 3,5,0.05
  hanger 6,5.938423,0 -> 6,5,-0.05
  hanger 14,5.736104,0 -> 14,5,0.05
  link 14,5.736104,0 -> 14,6.036104,0
  hanger 22,5.619349,0 -> 22,5,-0.05
  link 22,5.619349,0 -> 22,5.919349,0
  hanger 30,5.580431,0 -> 30,5,0.05
  link 30,5.580431,0 -> 30,5.880431,0
  hanger 38,5.619349,0 -> 38,5,-0.05
  link 38,5.619349,0 -> 38,5.919349,0
  hanger 46,5.736104,0 -> 46,5,0.05
  link 46,5.736104,0 -> 46,6.036104,0
  hanger 53.992857,5.938423,0.021429 -> 54,5,-0.05
  hanger 56.885714,5.914128,0.342857 -> 57,5,0.05
  at y_clamp 7,5.954083,0 along 1,0,0
  at y_clamp 53,5.954083,0 along 1,0,0
  at rope_clamp 3,5.914128,0 along 1,0,0
  at wire_clamp 3,5,0.05 along 1,0,0
  at rope_clamp 6,5.938423,0 along 1,0,0
  at wire_clamp 6,5,-0.05 along 1,0,0
  at rope_clamp 14,5.736104,0 along 1,0,0
  at wire_clamp 14,5,0.05 along 1,0,0
  at link_clamp 14,5.886104,0 along 1,0,0
  at rope_clamp 22,5.619349,0 along 1,0,0
  at wire_clamp 22,5,-0.05 along 1,0,0
  at link_clamp 22,5.769349,0 along 1,0,0
  at rope_clamp 30,5.580431,0 along 1,0,0
  at wire_clamp 30,5,0.05 along 1,0,0
  at link_clamp 30,5.730431,0 along 1,0,0
  at rope_clamp 38,5.619349,0 along 1,0,0
  at wire_clamp 38,5,-0.05 along 1,0,0
  at link_clamp 38,5.769349,0 along 1,0,0
  at rope_clamp 46,5.736104,0 along 1,0,0
  at wire_clamp 46,5,0.05 along 1,0,0
  at link_clamp 46,5.886104,0 along 1,0,0
  at rope_clamp 53.992857,5.938423,0.021429 along 1,0,0
  at wire_clamp 54,5,-0.05 along 1,0,0
  at rope_clamp 56.885714,5.914128,0.342857 along 1,0,0
  at wire_clamp 57,5,0.05 along 1,0,0
== the span after the support
  contact 59.97,5,0.04 -> 107.97,5.2,36.04
  contact 60.03,5,-0.04 -> 108.03,5.2,35.96
  messenger 60,6.7,0 -> 63.2,6.446046,2.4
  messenger 63.2,6.446046,2.4 -> 65.6,6.262445,4.2
  messenger 65.6,6.262445,4.2 -> 66.4,6.242459,4.8
  messenger 66.4,6.242459,4.8 -> 69.6,6.169054,7.2
  messenger 69.6,6.169054,7.2 -> 71.2,6.136274,8.4
  messenger 71.2,6.136274,8.4 -> 72.8,6.114559,9.6
  messenger 72.8,6.114559,9.6 -> 76,6.078974,12
  messenger 76,6.078974,12 -> 77.2,6.068327,12.9
  messenger 77.2,6.068327,12.9 -> 79.2,6.064412,14.4
  messenger 79.2,6.064412,14.4 -> 82.4,6.066648,16.8
  messenger 82.4,6.066648,16.8 -> 83.2,6.068841,17.4
  messenger 83.2,6.068841,17.4 -> 85.6,6.092018,19.2
  messenger 85.6,6.092018,19.2 -> 88.8,6.132074,21.6
  messenger 88.8,6.132074,21.6 -> 89.2,6.137817,21.9
  messenger 89.2,6.137817,21.9 -> 92,6.197378,24
  messenger 92,6.197378,24 -> 95.2,6.275254,26.4
  messenger 95.2,6.275254,26.4 -> 98.4,6.38049,28.8
  messenger 98.4,6.38049,28.8 -> 101.2,6.481153,30.9
  messenger 101.2,6.481153,30.9 -> 101.6,6.498025,31.2
  messenger 101.6,6.498025,31.2 -> 104.8,6.638886,33.6
  messenger 104.8,6.638886,33.6 -> 105.6,6.675736,34.2
  messenger 105.6,6.675736,34.2 -> 108,6.8,36
  y_rope 59.65,5.948244,1.05 -> 60.542857,5.952558,1.371429
  y_rope 60.542857,5.952558,1.371429 -> 61.421429,5.956872,1.735714
  y_rope 61.421429,5.956872,1.735714 -> 62.285714,5.961186,2.142857
  y_rope 62.285714,5.961186,2.142857 -> 63.030246,5.971572,2.534263
  y_rope 63.030246,5.971572,2.534263 -> 63.763839,5.981958,2.958482
  y_rope 63.763839,5.981958,2.958482 -> 64.486496,5.992343,3.415513
  y_rope 64.486496,5.992343,3.415513 -> 65.198214,6.002729,3.905357
  y_rope 65.198214,6.002729,3.905357 -> 65.6,6.012445,4.2
  messenger 65.6,6.012445,4.2 -> 66.4,5.942459,4.8
  messenger 66.4,5.942459,4.8 -> 69.6,5.869054,7.2
  messenger 69.6,5.869054,7.2 -> 71.2,5.836274,8.4
  messenger 71.2,5.836274,8.4 -> 72.8,5.814559,9.6
  messenger 72.8,5.814559,9.6 -> 76,5.778974,12
)=="
                              R"==(  messenger 76,5.778974,12 -> 77.2,5.768327,12.9
  messenger 77.2,5.768327,12.9 -> 79.2,5.764412,14.4
  messenger 79.2,5.764412,14.4 -> 82.4,5.766648,16.8
  messenger 82.4,5.766648,16.8 -> 83.2,5.768841,17.4
  messenger 83.2,5.768841,17.4 -> 85.6,5.792018,19.2
  messenger 85.6,5.792018,19.2 -> 88.8,5.832074,21.6
  messenger 88.8,5.832074,21.6 -> 89.2,5.837817,21.9
  messenger 89.2,5.837817,21.9 -> 92,5.897378,24
  messenger 92,5.897378,24 -> 95.2,5.975254,26.4
  messenger 95.2,5.975254,26.4 -> 98.4,6.08049,28.8
  messenger 98.4,6.08049,28.8 -> 101.2,6.181153,30.9
  messenger 101.2,6.181153,30.9 -> 101.6,6.198025,31.2
  messenger 101.6,6.198025,31.2 -> 104.8,6.338886,33.6
  messenger 104.8,6.338886,33.6 -> 105.6,6.375736,34.2
  messenger 105.6,6.375736,34.2 -> 108,6.5,36
  hanger 62.285714,5.961186,2.142857 -> 62.37,5.01,1.84
  hanger 65.198214,6.002729,3.905357 -> 65.23,5.021667,3.86
  hanger 71.2,5.836274,8.4 -> 71.17,5.046667,8.44
  link 71.2,5.836274,8.4 -> 71.2,6.136274,8.4
  hanger 77.2,5.768327,12.9 -> 77.23,5.071667,12.86
  link 77.2,5.768327,12.9 -> 77.2,6.068327,12.9
  hanger 83.2,5.768841,17.4 -> 83.17,5.096667,17.44
  link 83.2,5.768841,17.4 -> 83.2,6.068841,17.4
  hanger 89.2,5.837817,21.9 -> 89.23,5.121667,21.86
  link 89.2,5.837817,21.9 -> 89.2,6.137817,21.9
  hanger 95.2,5.975254,26.4 -> 95.17,5.146667,26.44
  link 95.2,5.975254,26.4 -> 95.2,6.275254,26.4
  hanger 101.2,6.181153,30.9 -> 101.23,5.171667,30.86
  link 101.2,6.181153,30.9 -> 101.2,6.481153,30.9
  hanger 105.6,6.375736,34.2 -> 105.57,5.19,34.24
  link 105.6,6.375736,34.2 -> 105.6,6.675736,34.2
  at y_clamp 65.6,6.012445,4.2 along 0.8,0,0.6
  at rope_clamp 62.285714,5.961186,2.142857 along 0.8,0,0.6
  at wire_clamp 62.37,5.01,1.84 along 0.8,0,0.6
  at rope_clamp 65.198214,6.002729,3.905357 along 0.8,0,0.6
  at wire_clamp 65.23,5.021667,3.86 along 0.8,0,0.6
  at rope_clamp 71.2,5.836274,8.4 along 0.8,0,0.6
  at wire_clamp 71.17,5.046667,8.44 along 0.8,0,0.6
  at link_clamp 71.2,5.986274,8.4 along 0.8,0,0.6
  at rope_clamp 77.2,5.768327,12.9 along 0.8,0,0.6
  at wire_clamp 77.23,5.071667,12.86 along 0.8,0,0.6
  at link_clamp 77.2,5.918327,12.9 along 0.8,0,0.6
  at rope_clamp 83.2,5.768841,17.4 along 0.8,0,0.6
  at wire_clamp 83.17,5.096667,17.44 along 0.8,0,0.6
  at link_clamp 83.2,5.918841,17.4 along 0.8,0,0.6
  at rope_clamp 89.2,5.837817,21.9 along 0.8,0,0.6
  at wire_clamp 89.23,5.121667,21.86 along 0.8,0,0.6
  at link_clamp 89.2,5.987817,21.9 along 0.8,0,0.6
  at rope_clamp 95.2,5.975254,26.4 along 0.8,0,0.6
  at wire_clamp 95.17,5.146667,26.44 along 0.8,0,0.6
  at link_clamp 95.2,6.125254,26.4 along 0.8,0,0.6
  at rope_clamp 101.2,6.181153,30.9 along 0.8,0,0.6
  at wire_clamp 101.23,5.171667,30.86 along 0.8,0,0.6
  at link_clamp 101.2,6.331153,30.9 along 0.8,0,0.6
  at rope_clamp 105.6,6.375736,34.2 along 0.8,0,0.6
  at wire_clamp 105.57,5.19,34.24 along 0.8,0,0.6
  at link_clamp 105.6,6.525736,34.2 along 0.8,0,0.6
)=="};

} // namespace

TEST_CASE("catenary network: the types read from their files") {
	auto files{goodTypes()};
	auto asked{symbols(files)};
	asked.emplace_back("complete");
	CHECK(loaded("catenary_network_good", tables, files, asked) == expectedTypes);
}

TEST_CASE("catenary network: the types refused, each fault reported once") {
	auto files{badTypes()};
	auto asked{symbols(files)};
	asked.emplace_back("nofile");
	asked.emplace_back("empty");
	asked.emplace_back("nofile");
	CHECK(loaded("catenary_network_bad", tables + "wire light 0 1\nwire short\nspacing T3 60 5 10\nspacing T4 0 5 5\n", files, asked) == expectedRefused);
}

TEST_CASE("catenary network: the types of a folder without the tables of wires and hangers") {
	std::vector<TypeFile> const files{{"complete", complete}, {"least", least}};
	CHECK(loaded("catenary_network_bare", "", files, symbols(files)) == expectedBare);
}

TEST_CASE("catenary network: the wires of spans with and without hangers") {
	CHECK(drawn(wireCases()) == expectedWires);
}

TEST_CASE("catenary network: the Y ropes with their hangers and clamps") {
	CHECK(drawn(yCases()) == expectedYRopes);
}

TEST_CASE("catenary network: the lower one of two messenger wires and its links to the upper one") {
	CHECK(drawn(ropeCases()) == expectedRopes);
}

TEST_CASE("catenary network: the Y ropes led round a support at a bend of the line") {
	CHECK(drawnRound(yNet()) == expectedRoundY);
	CHECK(drawnRound(twoRopeNet()) == expectedRoundRopes);
}
