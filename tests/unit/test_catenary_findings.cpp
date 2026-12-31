#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include "world/catenary_cantilever.h"
#include "world/catenary_catalog.h"
#include "world/catenary_network.h"
#include "world/catenary_tensioner.h"

// the probable bugs the complexity campaign found in the catenary code (cx-findings, 2026-12-06), each with what is true now:
// the tensioners, the cantilevers and their catalogue, the catalogue of the structures and the types of the catenary

namespace {

std::vector<std::string> linesOf(std::string const &Text) {
	std::vector<std::string> lines;
	std::istringstream stream{Text};
	for (std::string line; std::getline(stream, line);) {
		lines.push_back(line);
	}
	return lines;
}

std::vector<std::string> wordsOf(std::string const &Text) {
	std::vector<std::string> words;
	std::istringstream stream{Text};
	for (std::string word; stream >> word;) {
		words.push_back(word);
	}
	return words;
}

bool mentions(std::vector<std::string> const &Errors, std::string_view const Text) {
	return std::ranges::any_of(Errors, [Text](std::string_view const Error) { return Error.find(Text) != std::string_view::npos; });
}

// the tensioners: a device with a lever and a fixed anchor, both with a type of the catenary that has its own messenger clamp;
// the length of that clamp is given after the devices
std::string const tensionerText{"weight 6321 height 0.056 mass 25 model 6321\n"
                                "pulley 4460-1 diameter 0.22 width 0.08 grooves 2\n"
                                "lever 6406 hole I 0 0 hole II 0.1 0.02 hole III 0.3 0.02\n"
                                "table 0011-1 height 6.7 rod 2\n"
                                "temperatures -30 -10 10 40\n"
                                "row 0 b 1.75 1.75 1.75 1.75 s 2.25 2.25 2.25 2.25\n"
                                "row 1000 b 2.43 2.09 1.75 1.24 s 4.97 3.61 2.25 0.21\n"
                                "endtable\n"
                                "device 0461 table 0011-1 pulley 4460-1 lever 6406 rod 6401 rope 4490\n"
                                "mount 4450 0.12 4440 0.48\n"
                                "holder 4440 0.48\n"
                                "hanger 4420 0.1\n"
                                "messenger 7150 0.5\n"
                                "contact 7150 0.5\n"
                                "messenger_clamp 5100 0.3\n"
                                "contact_clamp 5120 0.25\n"
                                "equalizer 4410 0.15 spread 0.09\n"
                                "type 3 stack 6321 10 lever III I II\n"
                                "type 4 stack 6321 10 lever III I II clamp 5101\n"
                                "enddevice\n"
                                "device 0453 kind fixed\n"
                                "mount 4430 0.2\n"
                                "messenger 7150 0.5\n"
                                "contact 7150 0.5\n"
                                "messenger_each 4425 0.2\n"
                                "contact_each 4426 0.25\n"
                                "messenger_equalizer 4410 0.2 spread 0.1\n"
                                "equalizer 4410 0.15 spread 0.09\n"
                                "messenger_clamp 5100 0.3\n"
                                "contact_clamp 5120 0.25\n"
                                "type 3\n"
                                "type 4 clamp 5101\n"
                                "enddevice\n"
                                "part 5101 length 0.45\n"};

catenary::tensioner_result tensioned(std::string const &Device, int const Type, int const Messengers) {
	catenary::tensioner_catalog catalog;
	std::vector<std::string> errors;
	catalog.parse(linesOf(tensionerText), "tensioners.txt", errors);
	CHECK(errors.empty());
	catenary::tensioner_result result;
	auto const *device{catalog.device(Device)};
	REQUIRE(device != nullptr);
	catenary::tensioner_input input;
	input.type = Type;
	input.messengers = Messengers;
	CHECK(catenary::solve_tensioner(catalog, *device, input, result));
	return result;
}

} // namespace

TEST_CASE("catenary tensioner: a messenger clamp of the type ends the messenger wire with its own length") {
	// the clamp 5101 of type 4 is 0.15 m longer than the clamp 5100 of the devices; the wires are pulled level along +X
	auto const lever3{tensioned("0461", 3, 1)};
	auto const lever4{tensioned("0461", 4, 1)};
	CHECK(lever4.messenger_end[0] - lever3.messenger_end[0] == doctest::Approx(0.15));
	auto const fixed3{tensioned("0453", 3, 1)};
	auto const fixed4{tensioned("0453", 4, 1)};
	CHECK(fixed4.messenger_end[0] - fixed3.messenger_end[0] == doctest::Approx(0.15));
	// the contact wires don't change
	CHECK(fixed4.contact_ends == fixed3.contact_ends);
}

TEST_CASE("catenary tensioner: two messenger wires of a fixed anchor are as far apart as the messenger equalizer spreads them") {
	// spread 0.1 of messenger_equalizer, not spread 0.09 of the equalizer of the contact wires
	auto const result{tensioned("0453", 3, 2)};
	CHECK(result.messenger_end[2] - result.messenger2_end[2] == doctest::Approx(0.1));
	CHECK(result.contact_ends.size() == 2);
	CHECK(std::abs(result.contact_ends[0][1] - result.contact_ends[1][1]) == doctest::Approx(0.09));
}

TEST_CASE("catenary tensioner: a row of a table with a wrong number of values is reported and left out") {
	catenary::tensioner_catalog catalog;
	std::vector<std::string> errors;
	// the rows 500 (s too short), 700 (no b at all), 800 (b too long) are bad; the last table has no endtable either
	catalog.parse(linesOf("table T height 6.7 rod 2\n"
	                      "temperatures -30 10 40\n"
	                      "row 0 b 1 2 3 s 4 5 6\n"
	                      "row 500 b 9 9 9 s 9 9\n"
	                      "row 700 s 9 9 9\n"
	                      "row 800 b 9 9 9 9 s 9 9 9\n"
	                      "row 1000 b 2 3 4 s 5 6 7\n"
	                      "endtable\n"
	                      "table Empty height 6.7 rod 2\n"
	                      "temperatures -30 10 40\n"
	                      "row 0 s 1 2 3\n"
	                      "endtable\n"
	                      "table Open height 6.7 rod 2\n"
	                      "temperatures -30 10 40\n"
	                      "row 0 s 1 2 3\n"
	                      "row 1000 b 2 3 4 s 5 6 7\n"),
	              "tensioners.txt", errors);
	CHECK(mentions(errors, "table T: a row of b has a wrong number of values"));
	CHECK(mentions(errors, "table T: a row of s has a wrong number of values"));
	CHECK(mentions(errors, "table Empty: a row of b has a wrong number of values"));
	CHECK(mentions(errors, "table Open without endtable"));
	CHECK(mentions(errors, "table Open: a row of b has a wrong number of values"));

	auto const *table{catalog.table("T")};
	REQUIRE(table != nullptr);
	CHECK(table->distances == std::vector<double>{0.0, 1000.0});
	// the value between the good rows comes from them alone, at the last temperature too
	double b{0.0};
	double s{0.0};
	CHECK(table->lookup(40.0, 500.0, b, s));
	CHECK(b == doctest::Approx(3.5));
	CHECK(s == doctest::Approx(6.5));

	// no row left: no value, and nothing read
	table = catalog.table("Empty");
	REQUIRE(table != nullptr);
	CHECK(table->distances.empty());
	CHECK_FALSE(table->lookup(10.0, 0.0, b, s));

	table = catalog.table("Open");
	REQUIRE(table != nullptr);
	CHECK(table->distances == std::vector<double>{1000.0});
	CHECK_FALSE(table->lookup(40.0, 0.0, b, s));
	CHECK(b == doctest::Approx(4.0));
	CHECK(s == doctest::Approx(7.0));
}

TEST_CASE("catenary tensioner: the old guide, its ring brackets and the beam fitting of a device are read") {
	catenary::tensioner_catalog catalog;
	std::vector<std::string> errors;
	catalog.parse(linesOf("device Good kind weights\n"
	                      "old_guide 5060 0.21 rings 1.5 3.25 rod 5050 -0.18 0.01 0.03 count 3 turn 30\n"
	                      "ring_brackets 1611-11 1611-12 hole 0.05 0.03 low 4550-1 - high 4550-2 4550-3\n"
	                      "ring_brackets 1612 low 4550-4 4550-5\n"
	                      "beam 4590-03 0.4 4720-02 0.12\n"
	                      "enddevice\n"),
	              "tensioners.txt", errors);
	CHECK(errors.empty());
	auto const *device{catalog.device("Good")};
	REQUIRE(device != nullptr);
	CHECK(device->old_guide.ring == "5060");
	CHECK(device->old_guide.ring_mount == 0.21);
	CHECK(device->old_guide.rings == std::vector<double>{1.5, 3.25});
	CHECK(device->old_guide.rod == "5050");
	CHECK(device->old_guide.rod_at[0] == -0.18);
	CHECK(device->old_guide.rod_at[1] == 0.01);
	CHECK(device->old_guide.rod_at[2] == 0.03);
	CHECK(device->old_guide.rods == 3);
	CHECK(device->old_guide.rod_turn == 30.0);
	REQUIRE(device->old_guide.brackets.size() == 2);
	auto const &first{device->old_guide.brackets[0]};
	CHECK(first.poles == std::vector<std::string>{"1611-11", "1611-12"});
	CHECK(first.hole_out == 0.05);
	CHECK(first.hole_drop == 0.03);
	CHECK(first.low_front == "4550-1");
	CHECK(first.low_back.empty()); // "-": no back part
	CHECK(first.high_front == "4550-2");
	CHECK(first.high_back == "4550-3");
	auto const &second{device->old_guide.brackets[1]};
	CHECK(second.poles == std::vector<std::string>{"1612"});
	CHECK(second.low_back == "4550-5");
	CHECK(second.high_front.empty());
	CHECK(device->beam.clamp == "4590-03");
	CHECK(device->beam.reach == 0.4);
	CHECK(device->beam.shackle.name == "4720-02");
	CHECK(device->beam.shackle.length == 0.12);

	// bad forms are reported, what follows an unknown word isn't read
	catalog.parse(linesOf("device Bad kind weights\n"
	                      "old_guide 5060 x rod 5050 y 0 0 colour red turn 30\n"
	                      "ring_brackets 1611-11 low 4550-1 4550-2 colour high 4550-3 4550-4\n"
	                      "beam 4590-03 x 4720-02 0.12\n"
	                      "enddevice\n"),
	              "tensioners.txt", errors);
	CHECK(mentions(errors, "old_guide: bad ring mount \"x\""));
	CHECK(mentions(errors, "old_guide: bad rod position"));
	CHECK(mentions(errors, "unknown old_guide keyword \"colour\""));
	CHECK(mentions(errors, "old_guide: no ring heights"));
	CHECK(mentions(errors, "unknown ring_brackets keyword \"colour\""));
	CHECK(mentions(errors, "bad beam fitting"));
	device = catalog.device("Bad");
	REQUIRE(device != nullptr);
	CHECK(device->old_guide.rod_turn == 45.0);
	REQUIRE(device->old_guide.brackets.size() == 1);
	CHECK(device->old_guide.brackets[0].high_front.empty());
}

namespace {

// the cantilevers: made-up parts, a tapered pole and its mounts (as the solver characterisation of #700 had them)
std::string const cantileverParts{"models siec/czesci "
                                  "rules stay_gap 0.11 0.16 0.31 clamp_margin 0.04 cord_clamp_inset 0.02 endrules "
                                  "part tube kind strut length 3.1 pin 0.05 radius 0.03 clearance 0.01 eye 0.02 point top -2.9 0.04 endpart "
                                  "part ends kind stay_end length 0.3 holes 0.10 0.17 0.24 0.31 endpart "
                                  "pole P model slupy\\p foundation slupy\\f top 8.5 length 8 depth 0.3 0.6 mount_max 7.9 strut M1 stay M2 endpole "
                                  "mount M1 back M1b hinge H -0.05 -0.02 axis -0.1 0.03 endmount "
                                  "mount M2 back M2b rod R eye -0.12 0.04 endmount "};

// the scheme of a card with its roles (pairs of words: role and part) and the steps of its assembly
std::string schemeText(int const Card, std::string const &Roles, std::string const &Steps) {
	std::string roles;
	auto const names{wordsOf(Roles)};
	for (std::size_t index = 0; index + 1 < names.size(); index += 2) {
		roles += " role " + names[index] + " " + names[index + 1];
	}
	return std::format("assembly A{0} {1} endassembly scheme {0} 1 reach 2.5 3.5 height 1.4 mount stay 1.9 mount strut 0.3 assembly A{0} {2} endscheme ", Card, Steps, roles);
}

struct Solved {
	bool good{false};
	catenary::cantilever_result result;
	std::vector<std::string> errors;
};

Solved solvedCantilever(std::string const &Roles, std::string const &Steps) {
	Solved solved;
	catenary::cantilever_catalog catalog;
	catalog.parse(wordsOf(cantileverParts + schemeText(1001, Roles, Steps)), "test", solved.errors);
	auto const *scheme{catalog.scheme(1001, 1)};
	REQUIRE(scheme != nullptr);
	solved.good = catenary::solve_cantilever(catalog, *scheme, catenary::cantilever_nominal_input(*scheme, 3.0), solved.result);
	return solved;
}

double valueOf(catenary::cantilever_result const &Result, std::string const &Name) {
	auto const found{Result.values.find(Name)};
	REQUIRE(found != Result.values.end());
	return found->second;
}

} // namespace

TEST_CASE("catenary cantilever: a broken mast or beam entry no longer swallows the entries after it") {
	catenary::cantilever_catalog catalog;
	std::vector<std::string> errors;
	catalog.parse(wordsOf("mast MB model m mount 6 7 width x endmast "
	                      "mast MG model m mount 6 7 endmast "
	                      "beam BB model b span x endbeam "
	                      "beam BG model b span 10 endbeam "
	                      "part after kind clamp endpart"),
	              "supports.txt", errors);
	CHECK(catalog.mast("MB") == nullptr);
	CHECK(catalog.mast("MG") != nullptr);
	CHECK(catalog.beam("BB") == nullptr);
	CHECK(catalog.beam("BG") != nullptr);
	CHECK(catalog.part("after") != nullptr);
	CHECK(errors.size() == 2);
}

TEST_CASE("catenary cantilever: \"-\" leaves a limit of a chain open") {
	std::string const line{"line strut strut_mount toward messenger project strut top wire 2.5 0.03 "};
	auto const open{solvedCantilever("strut tube stay_end ends", line + "chain strut stay_clamp stay_mount 0.05 2.0 stay_end top - 0.16 -")};
	auto const wide{solvedCantilever("strut tube stay_end ends", line + "chain strut stay_clamp stay_mount 0.05 2.0 stay_end top -10 0.16 10")};
	CHECK(open.errors.empty());
	CHECK(open.good);
	CHECK(open.result.warnings.empty());
	CHECK(valueOf(open.result, "stay_clamp.hole") == valueOf(wide.result, "stay_clamp.hole"));
	CHECK(valueOf(open.result, "stay_clamp.gap") == doctest::Approx(valueOf(wide.result, "stay_clamp.gap")));
	// an open upper limit with no hole above the lower one: the warning names the limit it has
	auto const above{solvedCantilever("strut tube stay_end ends", line + "chain strut stay_clamp stay_mount 0.05 2.0 stay_end top 5 6 -")};
	CHECK(above.good);
	REQUIRE(above.result.warnings.size() == 1);
	CHECK(above.result.warnings.front().find("at least 5.00 m from the top") != std::string::npos);
	// the nominal gap has to be there
	auto const nominal{solvedCantilever("strut tube stay_end ends", line + "chain strut stay_clamp stay_mount 0.05 2.0 stay_end top 0.11 - 0.31")};
	CHECK(mentions(nominal.errors, "bad argument \"-\""));
}

TEST_CASE("catenary cantilever: the stay mount on a tapered pole follows the anchor all the way") {
	catenary::cantilever_catalog catalog;
	std::vector<std::string> errors;
	catalog.parse(wordsOf(cantileverParts + schemeText(1002, "strut tube stay_end ends", "shift a wire 1.0 1.5 anchor stay_mount a 1.8 stay_end export stay_mount")), "test", errors);
	auto const *scheme{catalog.scheme(1002, 1)};
	auto const *pole{catalog.pole("P")};
	REQUIRE(scheme != nullptr);
	REQUIRE(pole != nullptr);
	catenary::cantilever_result result;
	REQUIRE(catenary::solve_cantilever_on_pole({catalog, *scheme, *pole, 3.2, -5.6, {}}, {0.0, 1.4}, {}, result));
	// before, the mount moved once and stayed 6 mm under the anchor of the stay
	CHECK(std::abs(valueOf(result, "stay_mount.shift")) <= 1e-4);
	auto const *rod{result.find("stay_rod")};
	REQUIRE(rod != nullptr);
	CHECK(rod->position[1] == doctest::Approx(valueOf(result, "stay_mount.y")).epsilon(1e-6));
	CHECK(rod->position[2] == doctest::Approx(valueOf(result, "stay_mount.z")).epsilon(1e-4));
}

TEST_CASE("catenary catalogue: the lines given to parse lose their carriage returns too") {
	catenary::structure_catalog catalog;
	std::vector<std::string> errors;
	catalog.parse({"category C1 : Title of the category\r", "text the text\r", "group G1 C1 : Group\r"}, "catalog.txt", errors);
	CHECK(errors.empty());
	REQUIRE(catalog.categories().size() == 1);
	CHECK(catalog.categories().front().title == "Title of the category");
	CHECK(catalog.categories().front().text == "the text");
	REQUIRE(catalog.groups().size() == 1);
	CHECK(catalog.groups().front().title == "Group");
}

TEST_CASE("catenary catalogue: a family stops reading its cards at the first bad one") {
	catenary::structure_catalog catalog;
	std::vector<std::string> errors;
	catalog.parse({"category C1 : C", "group G1 C1 : G", "family F1 G1 cards 5-1 9-2 0111 : F"}, "catalog.txt", errors);
	CHECK(catalog.families().empty());
	REQUIRE(errors.size() == 1);
	CHECK(errors.front().find("bad card \"5-1\"") != std::string::npos);
}

namespace {

// a folder of data files in the build folder, removed when the test is through with it
class DataFolder {
  public:
	explicit DataFolder(std::string const &Name) : path(test::scratch_path(Name)) {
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

std::string const tables{"wire Djp100 0.89 12.0 100 120\n"
                         "wire C120 1.06 14.0 117\n"
                         "wire L10 0.09 4.1\n"
                         "wire Bz35 0.31 7.5\n"
                         "spacing T1 50 5 10 10 10 10 5\n"};

std::string const least{"contact_wire_num: 1\n"
                        "catenary_wire_num: 1\n"
                        "contact_wire: Djp100\n"
                        "catenary_wire: C120\n"
                        "catenary_tension: 1590\n"
                        "height: 1.4\n"
                        "hanger_table: T1\n"};

} // namespace

TEST_CASE("catenary type: a wrong optional entry is reported and the type is still read") {
	DataFolder const folder{"eu07_catenary_findings_types"};
	folder.write("traction_tables.txt", tables);
	folder.write("traction_A.txt", least + "contact_wire_spacing: wide\ncatenary_stack: 0.3\n");
	folder.write("traction_B.txt", least + "hanger_wire: Nowhere\n");
	folder.write("traction_C.txt", least + "hanger_wire: Bz35\n");
	catenary::type_registry registry;
	std::vector<std::string> errors;
	registry.report_to([&errors](std::string const &Message) { errors.push_back(Message); });
	registry.directory(folder.directory());

	auto const *a{registry.find("A")};
	REQUIRE(a != nullptr);
	CHECK(a->contact_spacing == catenary::network_definition{}.contact_spacing);
	CHECK(a->type.messenger_stack == doctest::Approx(0.3));
	CHECK(mentions(errors, "entry \"contact_wire_spacing\" is not a number"));

	errors.clear();
	auto const *b{registry.find("B")};
	REQUIRE(b != nullptr);
	CHECK(b->hanger_wire.mass == doctest::Approx(0.09)); // L10
	CHECK(b->hanger_wire.diameter == doctest::Approx(0.0041));
	CHECK(mentions(errors, "hanger wire \"Nowhere\" isn't listed"));

	errors.clear();
	auto const *c{registry.find("C")};
	REQUIRE(c != nullptr);
	CHECK(c->hanger_wire.mass == doctest::Approx(0.31));
	CHECK(errors.empty());
}

TEST_CASE("catenary span: hanger gaps chosen for another length are fitted to the span instead of dropping the hangers") {
	DataFolder const folder{"eu07_catenary_findings_span"};
	folder.write("traction_tables.txt", tables);
	folder.write("traction_A.txt", least);
	catenary::type_registry registry;
	registry.directory(folder.directory());
	auto const *definition{registry.find("A")};
	REQUIRE(definition != nullptr);
	auto const gaps{registry.hanger_gaps("T1", 50.0)};
	REQUIRE(gaps.size() == 6);
	catenary::span_points points;
	points.contact_start = {0.0, 0.0, 0.0};
	points.contact_end = {52.0, 0.0, 0.0};
	points.messenger_start = {0.0, 1.4, 0.0};
	points.messenger_end = {52.0, 1.4, 0.0};
	catenary::span_solution solution;
	std::string error;
	REQUIRE(catenary::solve_span_points(*definition, gaps, points, false, false, solution, error));
	REQUIRE(solution.result.hangers.size() == 5);
	// the gaps stretched in the same proportion: the first hanger 5.2 m from the suspension
	CHECK(solution.result.hangers.front().x == doctest::Approx(5.2));
	CHECK(solution.result.hangers.back().x == doctest::Approx(46.8));
}
