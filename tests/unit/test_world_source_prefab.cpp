#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "utilities/parser.h"
#include "world/worldsource.h"
#include "world/worldsourcebinary.h"
#include "world/worldsourceprefab.h"
#include "world/worldsourcerecord.h"

#include <algorithm>
#include <cstdint>
#include <format>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

// the prefabs of the source packages (world/worldsourceprefab.h): the include directives of templates in the text of a run as instance
// records, which give their directives back byte for byte, and the templates as definitions named by the hash of their bytes and of
// the definitions they include (docs/world-format-eu07.md, section 13, "Prefabs in the packages")

namespace {

// the templates the makers of the tests know, by the name their directives give
std::map<std::string, std::string, std::less<>> &templates() {
	static std::map<std::string, std::string, std::less<>> known;
	return known;
}

std::optional<std::uint64_t> make_known(std::string const &File) {
	auto const found{templates().find(File)};
	if (found == templates().end())
		return std::nullopt;
	world_source_prefab::Definition definition;
	if (false == world_source_prefab::MakeDefinition(found->second, &make_known, definition).empty())
		return std::nullopt;
	return world_source_prefab::Name(definition);
}

std::vector<world_source_prefab::Instance> instances_of(std::vector<world_source_prefab::Piece> const &Pieces) {
	std::vector<world_source_prefab::Instance> result;
	for (auto const &piece : Pieces) {
		if (piece.instance.has_value())
			result.push_back(*piece.instance);
	}
	return result;
}

} // namespace

TEST_CASE("the include directives of templates in a run become instance records, which give the text back byte for byte") {
	templates() = {{"tpl/pole.inc", "node 300 0 (p1) model (p2) 0 0 Pole.dds 1 (p3)\n"}, {"tr/mast.inc", "node 300 0 (p1) model 0 0 0 Mast.dds 1 endmodel\n"}};
	static_cast<void>(world_source_prefab::TakeCensus());
	std::string const text{
	    "rotate 0 90 0\n"
	    "origin 10 0 -5.5\n"
	    "// a comment ahead of the node\n"
	    "node 900 0 A1 model 1 2 3 none 3 endmodel\n"
	    "//$c 1 2 3 0 0\n"
	    "//$o a mark of the editor\n"
	    "include tpl/pole.inc Pole_1 12.5 endmodel end\n"
	    "include\ttpl/pole.inc  Pole_2 20 endmodel\r\nend // after it\n"
	    "include tr/mast.inc M1 end\n"
	    "include;tpl/pole.inc;Pole_4;2;endmodel;end\n"
	    "include [ tpl/pole.inc tpl/other.inc ] P end\n"
	    "include tpl/pole.inc /* a comment */ Pole_3 1 endmodel end\n"
	    "include tpl/none.inc X end\n"
	    "node 900 0 L1 eventlauncher 0 0 0 5 none 0 include tpl/pole.inc Inner 1 end end\n"
	    "endorigin\n"};
	world_source_prefab::Forget();
	world_source_prefab::MakeDefinitions(&make_known);
	auto const pieces{world_source_prefab::Pieces(text)};
	CHECK(world_source_prefab::Text(pieces) == text);
	auto const instances{instances_of(pieces)};
	REQUIRE(instances.size() == 4);

	auto const &first{instances[0]};
	CHECK(first.file == "tpl/pole.inc");
	CHECK(first.parameters == std::vector<std::string>{"Pole_1", "12.5", "endmodel"});
	CHECK(first.marks == "//$c 1 2 3 0 0\n//$o a mark of the editor\n");
	CHECK(first.separators.empty());
	CHECK(first.definition == world_source_prefab::Hash(templates()["tpl/pole.inc"]));
	CHECK_FALSE(first.traction);
	// other white space between the words is kept as it is
	CHECK(instances[1].marks.empty());
	CHECK(instances[1].separators == std::vector<std::string>{"\t", "  ", " ", " ", "\r\n"});
	CHECK(world_source_prefab::Directive(instances[1]) == "include\ttpl/pole.inc  Pole_2 20 endmodel\r\nend");
	// a template of the traction is marked, as the parser leaves it out with loadtraction off
	CHECK(instances[2].traction);
	// the parser takes a semicolon for a separator too
	CHECK(instances[3].separators == std::vector<std::string>{";", ";", ";", ";", ";"});
	CHECK(world_source_prefab::Directive(instances[3]) == "include;tpl/pole.inc;Pole_4;2;endmodel;end");

	// what stays text: a random set, a comment inside the directive, a template that isn't there, and an include inside a statement
	auto const census{world_source_prefab::TakeCensus()};
	CHECK(census.instances == 4);
	CHECK(census.uses.size() == 2);
	CHECK(census.parameterSets.at(first.definition).size() == 3);
	CHECK(census.kept.at("a random set") == 1);
	CHECK(census.kept.at("a directive of another form") == 1);
	CHECK(census.kept.at("a template with no definition (not there, or including one by a parameter)") == 1);
	CHECK(std::ranges::none_of(instances, [](world_source_prefab::Instance const &Instance) { return Instance.parameters.front() == "Inner"; }));

	// a text with no directive, or without a maker, one piece of text
	CHECK(world_source_prefab::Pieces("node 900 0 A1 model 1 2 3 none 3 endmodel\n").size() == 1);
	world_source_prefab::MakeDefinitions(nullptr);
	CHECK(world_source_prefab::Pieces(text).size() == 1);
	static_cast<void>(world_source_prefab::TakeCensus());
}

TEST_CASE("an instance record reads back as it was written, and a broken one doesn't") {
	world_source_prefab::Instance instance;
	instance.definition = 0x0123456789ABCDEFULL;
	instance.file = "tpl/Pole.inc";
	instance.parameters = {"P1", "2.5"};
	instance.marks = "//$c 1\n";
	instance.separators = {" ", "\t", " ", "\n"};
	instance.traction = true;
	world_source_binary::FieldWriter writer;
	world_source_prefab::Write(writer, instance);
	world_source_binary::FieldReader reader{writer.Bytes()};
	world_source_prefab::Instance read;
	REQUIRE(world_source_prefab::Read(reader, read));
	CHECK(reader.Done());
	CHECK(read == instance);

	auto const cut{writer.Bytes().substr(0, writer.Bytes().size() - 1)};
	world_source_binary::FieldReader shorter{cut};
	world_source_prefab::Instance broken;
	CHECK_FALSE(world_source_prefab::Read(shorter, broken));
}

TEST_CASE("a definition holds the template, the places of its parameters and what it is made of, and reads back only by its own name") {
	templates() = {{"tpl/base.inc", "node 300 0 (p1) model 0 0 0 Base.dds 1 endmodel\n"}};
	std::string const bytes{
	    "rotate 0 (p4) 0\n"
	    "node 300 0 (p1) model (p2) 0 0 Pole.dds 1 (p3) endmodel\n"
	    "node -1 0 none triangles grass.dds 0 0 0 0 1 0 0 0 end endtri\n"
	    "event (p1)_open multiple 0 none (p1)_mem endevent\n"
	    "node 0 0 (p1)_mem memcell 0 0 0 0 0 none endmemcell\n"
	    "include tpl/base.inc (p1)_base end\n"};
	world_source_prefab::Definition definition;
	REQUIRE(world_source_prefab::MakeDefinition(bytes, &make_known, definition).empty());
	CHECK(definition.bytes == bytes);
	CHECK(definition.parameters == 4);
	CHECK(definition.places.size() == 8);
	CHECK(definition.places.front().offset == bytes.find("(p4)"));
	CHECK(definition.places.front().parameter == 4);
	using enum world_source_prefab::StatementKind;
	CHECK(definition.statements == std::vector<world_source_prefab::Statement>{{transformation, "rotate", ""},
	                                                                            {geometry, "model", "(p1)"},
	                                                                            {geometry, "triangles", "none"},
	                                                                            {logic, "event", "(p1)_open"},
	                                                                            {logic, "memcell", "(p1)_mem"},
	                                                                            {include, "include", "tpl/base.inc"}});
	CHECK(definition.nested == std::vector<world_source_prefab::Nested>{{"tpl/base.inc", world_source_prefab::Hash(templates()["tpl/base.inc"])}});
	// rotate 0 (p4) 0 isn't 0 0 0 as the template is read: its rotation carries over
	CHECK(definition.leavesRotation);
	// a template whose node ends by a parameter: its statements as far as the scan knows them, but every template it includes
	world_source_prefab::Definition ended;
	REQUIRE(world_source_prefab::MakeDefinition("node 300 0 (p1) model 0 0 0 Pole.dds 1 (p2)\ninclude tpl/base.inc (p1)_base end\n", &make_known, ended).empty());
	CHECK(ended.nested == definition.nested);
	CHECK(ended.statements.size() == 1);

	auto const packed{world_source_prefab::Pack(definition)};
	CHECK(world_source_binary::IsBinary(packed));
	CHECK(packed == world_source_prefab::Pack(definition));
	world_source_prefab::Definition read;
	// named by its bytes and by the definitions it includes: the same bytes including another definition are another definition
	auto const name{world_source_prefab::Name(definition)};
	CHECK(name != world_source_prefab::Hash(bytes));
	REQUIRE(world_source_prefab::Unpack(packed, name, read).empty());
	CHECK(read == definition);
	CHECK(world_source_prefab::Unpack(packed, name + 1, read) == "its bytes aren't those of its name");
	auto changed{definition};
	changed.nested.front().definition ^= 1;
	CHECK(world_source_prefab::Name(changed) != name);
	CHECK(world_source_prefab::Unpack(world_source_prefab::Pack(changed), name, read) == "its bytes aren't those of its name");
	CHECK(world_source_prefab::StoreName("scenery/", 0xABCull) == "scenery/source/prefabs/0000000000000abc.eu07");

	// a template that includes another by a parameter, one whose nested template isn't there, and one which includes itself
	world_source_prefab::Definition refused;
	CHECK_FALSE(world_source_prefab::MakeDefinition("include (p1).inc end\n", &make_known, refused).empty());
	CHECK_FALSE(world_source_prefab::MakeDefinition("include tpl/none.inc end\n", &make_known, refused).empty());
	templates()["tpl/self.inc"] = "include tpl/self.inc end\n";
	CHECK_FALSE(make_known("tpl/self.inc").has_value());
	// a rotation reset at its end doesn't carry over
	REQUIRE(world_source_prefab::MakeDefinition("rotate 0 90 0\nnode 1 0 a model 0 0 0 a 1 endmodel\nrotate 0 0 0\n", nullptr, refused).empty());
	CHECK_FALSE(refused.leavesRotation);
}

namespace {

// the templates of templates() made into definitions in the store of the folder. returns their names, by the name of the template
std::map<std::string, std::uint64_t, std::less<>> store_known(std::string const &Folder) {
	std::map<std::string, std::uint64_t, std::less<>> names;
	for (auto const &[file, bytes] : templates()) {
		world_source_prefab::Definition definition;
		REQUIRE(world_source_prefab::MakeDefinition(bytes, &make_known, definition).empty());
		world_source::write_counts counts;
		REQUIRE(world_source::StorePacked(world_source_prefab::StoreName(Folder, world_source_prefab::Name(definition)), world_source_prefab::Pack(definition), counts).empty());
		names[file] = world_source_prefab::Name(definition);
	}
	return names;
}

} // namespace

TEST_CASE("a template whose record a package read names is read from its definition, its nested templates too") {
	test::scratch_folder const folder{"world_source_prefab_noted"};
	templates() = {{"tpl/base.inc", "node 300 0 (p1) model 0 0 0 Base.dds 1 endmodel\n"}, {"tpl/pole.inc", "include tpl/base.inc (p1)_base end\n"}};
	auto const names{store_known(folder.path())};
	auto const path{[](std::string const &Path) { return Path; }};
	world_source_prefab::Forget();
	std::string bytes;
	CHECK_FALSE(world_source_prefab::ReadNoted(folder.path(), folder.path() + "tpl/pole.inc", path, bytes));
	CHECK_FALSE(world_source_prefab::Noted("tpl/pole.inc").has_value());
	world_source_prefab::Note("TPL\\Pole.inc", names.at("tpl/pole.inc"));
	CHECK(world_source_prefab::Noted("tpl/pole.inc") == names.at("tpl/pole.inc"));
	REQUIRE(world_source_prefab::ReadNoted(folder.path(), folder.path() + "tpl/pole.inc", path, bytes));
	CHECK(bytes == templates()["tpl/pole.inc"]);
	// the template it includes is noted as it is read
	REQUIRE(world_source_prefab::ReadNoted(folder.path(), folder.path() + "tpl/base.inc", path, bytes));
	CHECK(bytes == templates()["tpl/base.inc"]);
	world_source_prefab::Forget();
	CHECK_FALSE(world_source_prefab::ReadNoted(folder.path(), folder.path() + "tpl/base.inc", path, bytes));
}

TEST_CASE("records naming two definitions of one template: the first one read is used, the second noted again changes nothing") {
	test::scratch_folder const folder{"world_source_prefab_two"};
	templates() = {{"tpl/old.inc", "node 300 0 (p1) model 0 0 0 Old.dds 1 endmodel\n"}, {"tpl/new.inc", "node 300 0 (p1) model 0 0 0 New.dds 1 endmodel\n"}};
	auto const names{store_known(folder.path())};
	auto const path{[](std::string const &Path) { return Path; }};
	world_source_prefab::Forget();
	world_source_prefab::Note("tpl/pole.inc", names.at("tpl/old.inc"));
	world_source_prefab::Note("tpl/pole.inc", names.at("tpl/new.inc"));
	world_source_prefab::Note("tpl/pole.inc", names.at("tpl/old.inc"));
	CHECK(world_source_prefab::Noted("tpl/pole.inc") == names.at("tpl/old.inc"));
	std::string bytes;
	REQUIRE(world_source_prefab::ReadNoted(folder.path(), folder.path() + "tpl/pole.inc", path, bytes));
	CHECK(bytes == templates()["tpl/old.inc"]);
	world_source_prefab::Forget();
}

TEST_CASE("the definition of a template is made once for all the packages of a load, until the maker is set again") {
	static std::size_t asked{0};
	templates() = {{"tpl/pole.inc", "node 300 0 (p1) model 0 0 0 Pole.dds 1 endmodel\n"}};
	asked = 0;
	world_source_prefab::Forget();
	world_source_prefab::MakeDefinitions([](std::string const &File) {
		++asked;
		return make_known(File);
	});
	CHECK(world_source_prefab::Made("tpl/pole.inc") == make_known("tpl/pole.inc"));
	CHECK(world_source_prefab::Made("tpl/pole.inc") == make_known("tpl/pole.inc"));
	CHECK_FALSE(world_source_prefab::Made("tpl/none.inc").has_value());
	CHECK_FALSE(world_source_prefab::Made("tpl/none.inc").has_value());
	CHECK(asked == 2);
	world_source_prefab::MakeDefinitions(nullptr);
	CHECK_FALSE(world_source_prefab::Made("tpl/pole.inc").has_value());
}

TEST_CASE("a region file of version 8 holds the same fields on any machine, and a reader of version 5 refuses its package") {
	test::scratch_folder const folder{"world_source_prefab_fields"};
	templates() = {{"tpl/pole.inc", "node 300 0 (p1) model (p2) 0 0 Pole.dds 1 (p3)\n"}};
	world_source::package package;
	package.file = "map/a.scm";
	package.stands_for = "include map/a.scm end";
	package.runs.emplace_back(0, "rotate 0 90 0\n//$o a pole\ninclude tpl/pole.inc Pole_1 12.5 endmodel end\nnode 900 0 A1 model 1 2 3 none 3 endmodel\n", false, "map/a.scm");
	package.binary = true;
	world_source_prefab::Forget();
	world_source_prefab::MakeDefinitions(&make_known);
	auto const written{world_source::write(folder.path("package"), package)};
	world_source_prefab::MakeDefinitions(nullptr);
	auto const census{world_source_prefab::TakeCensus()};
	REQUIRE(written.empty());
	// 12.5 is a number, the name and the end word texts
	CHECK(census.numbers == 1);
	CHECK(census.texts == 2);
	std::string packed;
	REQUIRE(world_source::ReadBytes(folder.path("package/logic/package.eu07"), packed));
	std::string fields;
	std::uint32_t version{0};
	REQUIRE(world_source_binary::Unpack(packed, world_source_binary::region_type, fields, &version).empty());
	CHECK(version == world_source_binary::prefab_record_version);
	// integers little-endian, floats by their bits, whatever the compiler and the system
	CHECK(world_source_prefab::Hash(fields) == 0xF1C1'B4B5'A6B4'C5FEull);
	std::string text;
	REQUIRE(world_source::read(folder.path("package"), text).empty());
	CHECK(text == package.runs.front().text);

	// a newer version than this build reads is refused, with the line of the log saying so
	auto newer{packed};
	newer[8] = static_cast<char>(world_source_binary::version + 1);
	CHECK(world_source_binary::Unpack(newer, world_source_binary::region_type, fields).find(std::format("newer than this build reads ({})", world_source_binary::version)) != std::string::npos);
}

TEST_CASE("the values of the parameters of an instance are numbers only where their shortest form gives their spelling back") {
	world_source_prefab::Instance instance;
	instance.definition = 0x1234;
	instance.file = "tpl/cell.inc";
	instance.parameters = {"Cell_7", "7", "12.5", "-3", "260.50", "+5", "1e3", "007", "0.1", "x"};
	static_cast<void>(world_source_prefab::TakeCensus());
	for (auto const typed : {false, true}) {
		world_source_binary::FieldWriter fields;
		world_source_prefab::Write(fields, instance, typed);
		world_source_prefab::Instance read;
		world_source_binary::FieldReader reader{fields.Bytes()};
		REQUIRE(world_source_prefab::Read(reader, read, typed));
		CHECK(reader.Done());
		CHECK(read == instance);
	}
	auto const census{world_source_prefab::TakeCensus()};
	CHECK(census.numbers == 4);
	CHECK(census.texts == 6);
}

TEST_CASE("a parameter used as a number and in a name keeps its spelling in a region file of version 8") {
	test::scratch_folder const folder{"world_source_prefab_typed"};
	templates() = {{"tpl/cell.inc", "node -1 0 c_(p1) memcell 0 0 0 (p1) (p1) 0 none endmemcell\n"}};
	world_source::package package;
	package.file = "map/a.scm";
	package.stands_for = "include map/a.scm end";
	static_cast<void>(world_source_prefab::TakeCensus());
	package.runs.emplace_back(0, "include tpl/cell.inc 260.50 end\ninclude tpl/cell.inc 7 end\ninclude tpl/cell.inc +5 end\n", false, "map/a.scm");
	package.binary = true;
	world_source_prefab::Forget();
	world_source_prefab::MakeDefinitions(&make_known);
	auto const written{world_source::write(folder.path("package"), package)};
	world_source_prefab::MakeDefinitions(nullptr);
	auto const census{world_source_prefab::TakeCensus()};
	REQUIRE(written.empty());
	CHECK(census.numbers == 1);
	CHECK(census.texts == 2);
	std::string text;
	REQUIRE(world_source::read(folder.path("package"), text).empty());
	CHECK(text == package.runs.front().text);
	// the parser gets the names and the values as written
	CHECK(text.find("include tpl/cell.inc 260.50 end") != std::string::npos);
	CHECK(text.find("include tpl/cell.inc +5 end") != std::string::npos);
}

TEST_CASE("the newest version is told by the kind of the file") {
	CHECK(world_source_binary::NewestVersion(world_source_binary::package_type) == 8);
	CHECK(world_source_binary::NewestVersion(world_source_binary::region_type) == 8);
	CHECK(world_source_binary::NewestVersion(world_source_prefab::definition_type) == 8);
	CHECK(world_source_binary::NewestVersion(world_source_binary::scenario_type) == 8);
	CHECK(world_source_binary::NewestVersion(world_source_binary::file_type) == 8);
	CHECK(world_source_binary::NewestVersion(world_source_binary::index_type) == 5);
	CHECK(world_source_binary::NewestVersion(world_source_binary::version) == 5);
}

TEST_CASE("the templates of directives which stay text are counted as text uses, which dropRecordTemplates() keeps the files of") {
	world_source_prefab::Forget();
	static_cast<void>(world_source_prefab::TakeCensus());
	// after a word the scan of the statements gives up on: the rest of the run stays text, its directives read the files
	auto const pieces{world_source_prefab::Pieces("oddword 1 2\ninclude tpl/pole.inc Pole_1 end\n")};
	CHECK(pieces.size() == 1);
	auto const census{world_source_prefab::TakeCensus()};
	CHECK(census.textUses.contains(world_source_prefab::TextUseName("tpl/pole.inc")));
	CHECK_FALSE(census.unnamedTextUse);
	// the text of a stored file or of a template whose definition is refused: each template named, and one named by a parameter as a
	// use the census can't tell
	world_source_prefab::Census counted;
	world_source_prefab::CountTextUses("node -1 0 a memcell 0 0 0 t 1 2 none endmemcell\nINCLUDE TPL\\Base.inc end\n", counted);
	CHECK(counted.textUses == std::set<std::string, std::less<>>{world_source_prefab::TextUseName("tpl/base.inc")});
	CHECK_FALSE(counted.unnamedTextUse);
	world_source_prefab::CountTextUses("include tpl/(p2).inc end\n", counted);
	CHECK(counted.unnamedTextUse);
	// no directive: nothing
	world_source_prefab::Census none;
	world_source_prefab::CountTextUses("node -1 0 a memcell 0 0 0 t 1 2 none endmemcell\n", none);
	CHECK(none.textUses.empty());
	CHECK_FALSE(none.unnamedTextUse);
}

TEST_CASE("an editor's save of a package of records with no maker keeps the instances of the templates the records read name") {
	test::scratch_folder const folder{"world_source_prefab_noted_save"};
	templates() = {{"tpl/pole.inc", "node 300 0 (p1) model 0 0 0 Pole.dds 1 endmodel\n"}};
	world_source::package package;
	package.file = "map/a.scm";
	package.stands_for = "include map/a.scm end";
	package.runs.emplace_back(0, "include tpl/pole.inc Pole_1 end\ninclude tpl/other.inc x end\n", false, "map/a.scm");
	package.binary = true;
	// as the editor saves a package of records with world.binary.standalone off: in the newest version, with no maker
	package.newest = true;
	world_source_prefab::Forget();
	static_cast<void>(world_source_prefab::TakeCensus());
	auto const pole{make_known("tpl/pole.inc")};
	REQUIRE(pole.has_value());
	world_source_prefab::Note("tpl/pole.inc", *pole); // NOSONAR: REQUIRE above ends the case where it is empty
	auto const written{world_source::write(folder.path("package"), package)};
	world_source_prefab::Forget();
	REQUIRE(written.empty());
	// the template the records read name is an instance record, the other stays text
	CHECK(world_source_prefab::TakeCensus().instances == 1);
	static_cast<void>(world_source_record::TakeCensus());
	std::string text;
	REQUIRE(world_source::read(folder.path("package"), text).empty());
	CHECK(text == package.runs.front().text);
}
