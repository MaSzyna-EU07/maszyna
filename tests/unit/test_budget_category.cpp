#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "utilities/parser.h"
#include "world/budgetcategory.h"
#include "world/worldsource.h"
#include "world/worldsourcebinary.h"
#include "world/worldsourcechecks.h"
#include "world/worldsourceprefab.h"
#include "world/worldsourceprefabrecords.h"
#include "world/worldsourcerecord.h"
#include "world/worldsourcescenery.h"

#include <cstdint>
#include <initializer_list>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

// the budget categories (world/budgetcategory.h): told from the names, held by the packages and the definitions of the prefabs, with the
// bytes as they were where there are none (docs/world-format-eu07.md, section 13, "The budget categories")

namespace {

using budget_category::Category;

constexpr std::string_view grass_template{"origin (p2) (p3) (p4)\nnode 300 0 none model 0 0 0 (p5) grass.t3d (p1) endmodel\nendorigin\n"};

std::optional<std::uint64_t> grassMaker(std::string const &file) {
	if (file != "grass.inc")
		return std::nullopt;
	world_source_prefab::Definition definition;
	if (false == world_source_prefab::MakeDefinition(std::string{grass_template}, nullptr, definition).empty())
		return std::nullopt;
	return world_source_prefab::Name(definition);
}

world_source_prefab::Definition definitionOf(std::string_view const text) {
	world_source_prefab::Definition definition;
	REQUIRE(world_source_prefab::MakeDefinition(std::string{text}, nullptr, definition).empty());
	return definition;
}

world_source::package packageOf(std::string text) {
	world_source::package package;
	package.file = "map/a.scm";
	package.stands_for = "include map/a.scm end";
	package.runs.emplace_back(0, std::move(text), false, "map/a.scm");
	package.binary = true;
	return package;
}

// written as a compile writes it, its statements as records and its templates as instances
void writeRecords(std::string const &folder, world_source::package const &package) {
	world_source_checks::Register();
	world_source_prefab::Forget();
	world_source_prefab::MakeDefinitions(&grassMaker);
	world_source_record::MakeRecords(true);
	auto const failure{world_source::write(folder, package)};
	world_source_record::MakeRecords(false);
	world_source_prefab::MakeDefinitions(nullptr);
	static_cast<void>(world_source_record::TakeCensus());
	static_cast<void>(world_source_prefab::TakeCensus());
	REQUIRE(failure == "");
}

std::string bytesOf(std::string const &file) {
	std::string bytes;
	REQUIRE(world_source::ReadBytes(file, bytes));
	return bytes;
}

std::uint32_t versionOf(std::string const &file, std::uint32_t const type) {
	return world_source_binary::HeaderVersion(bytesOf(file), type).value_or(0);
}

world_source_record::Record modelRecord(std::string_view const statement) {
	world_source_checks::Register();
	world_source_record::Record record;
	REQUIRE(world_source_record::Make(world_source_scenery::ModelType(), statement, "", record) == "");
	return record;
}

std::string recordBytes(world_source_record::Record const &record) {
	world_source_binary::FieldWriter fields;
	world_source_record::Write(fields, record);
	return fields.Bytes();
}

// how many pieces of the first region of the package are marked to be kept
std::size_t keptPieces(std::string const &folder) {
	world_source::StoredRegion region;
	REQUIRE(world_source::ReadStoredRegion(bytesOf(folder + "/logic/package.eu07"), region) == "");
	std::size_t kept{0};
	for (auto const &run : region.runs) {
		for (auto const &[piece, begin, end] : run.pieces) {
			if ((piece.instance.has_value() && piece.instance->keep) || (piece.record.has_value() && world_source_scenery::Kept(*piece.record)))
				++kept;
		}
	}
	return kept;
}

} // namespace

TEST_CASE("the budget category is told from the names the sceneries use") {
	using enum Category;
	std::vector<std::pair<std::string_view, Category>> const known{
	    {"grass.t3d", grass},
	    {"grass", grass},
	    {"GRASS.INC", grass},
	    {"grass_l61/1.inc", grass},
	    {"grass_l61\\20.t3d", grass},
	    {"models/grass_l61/sitowie.e3d", grass},
	    {"plants/grass_98x51.t3d", grass},
	    {"grass~0123456789abcdef.inc", grass},
	    {"krzak.t3d", bush},
	    {"krzak.inc", bush},
	    {"/plants/krzaki_kepa.t3d", bush},
	    {"tree_small.t3d", smallTree},
	    {"treesmall.inc", smallTree},
	    {"tree.t3d", tree},
	    {"tree.inc", tree},
	    {"treebig.inc", tree},
	    {"plants/zywoplot_10m.inc", hedge},
	    {"posers/casual02_st.t3d", person},
	    {"animals/krowa_stoi_je_trawe.t3d", animal},
	    {"ogrodzenia/plot_50m.t3d", fence},
	    {"peronowe/lawka02.inc", furniture},
	    {"pojazdy/fiat126p73a.inc", vehicle},
	    {"pojazdy/octavia_mk1/octavia_mk1b.t3d", vehicle},
	    {"pm/jelcz315.t3d", vehicle},
	    {"treegenx/dab_szypulkowy_h14_o_v2", tree},
	    {"treegenx/dab_szypulkowy_h6_o_v2.t3d", smallTree},
	    {"treegenx/tarnina_h3_o_v1", bush},
	    {"models/treegenx/winter_40_g14/dab_szypulkowy_h14_o_v2", tree},
	};
	for (auto const &[name, category] : known) {
		INFO(name);
		CHECK(budget_category::CategoryOf(name) == category);
	}
	for (std::string_view const name : {"", ".t3d", "peronowe/kosz.t3d", "peronowe/megafon.t3d", "wiejskie/pole1.t3d", "forest/logs.t3d", "calkowo_v2/v2_trawa_01_jan.scm", "grass_l61/lista.scm", "linia61/grass.t3d", "grass2.t3d",
	                                    "street.t3d", "posers/camera_on_tripod.t3d", "treegenx/nothing", "none", "mlody/wiata.t3d"}) {
		INFO(name);
		CHECK(budget_category::CategoryOf(name) == none);
	}
}

TEST_CASE("the category the files give wins over the name, and is forgotten with a new load") {
	using enum Category;
	budget_category::Forget();
	CHECK(budget_category::OfModel("grass.t3d") == grass);
	budget_category::NoteModel("grass", none);
	budget_category::NoteModel("a/shed", bush);
	budget_category::NoteTemplate("tpl/Cell.inc", tree);
	budget_category::NoteTemplate("tpl/later.inc", static_cast<Category>(200));
	CHECK(budget_category::OfModel("models/Grass.t3d") == none);
	CHECK(budget_category::OfModel("a\\Shed.e3d") == bush);
	CHECK(budget_category::OfTemplate("TPL\\cell.inc") == tree);
	// of a newer build: none
	CHECK(budget_category::OfTemplate("tpl/later.inc") == none);
	world_source_prefab::Forget();
	CHECK(budget_category::OfModel("grass.t3d") == grass);
	CHECK(budget_category::OfTemplate("tpl/cell.inc") == none);
}

TEST_CASE("a definition holds its category in version 9 and in its name, and without one it is as before") {
	auto const plain{definitionOf(grass_template)};
	for (auto const records : {false, true}) {
		for (auto const declared : {false, true}) {
			CAPTURE(records);
			CAPTURE(declared);
			auto definition{plain};
			if (declared)
				definition.declared.emplace_back(1u, "texture", world_source_prefab::ParameterType::texture, "trawa");
			if (records) {
				world_source_checks::Register();
				REQUIRE(world_source_prefab_records::ToRecords(definition));
				static_cast<void>(world_source_prefab_records::TakeTemplateCensus());
			}
			auto const before{world_source_prefab::Pack(definition)};
			auto const version{declared ? world_source_binary::record_version : world_source_binary::prefab_version};
			CHECK(world_source_binary::HeaderVersion(before, world_source_prefab::definition_type) == (records ? world_source_binary::prefab_record_version : version));
			auto const name{world_source_prefab::Name(definition)};
			world_source_prefab::Definition read;
			REQUIRE(world_source_prefab::Unpack(before, name, read) == "");
			CHECK(read == definition);
			CHECK_FALSE(read.category.has_value());

			// 200: a category of a newer build is kept as it is
			for (auto const category : {Category::none, Category::grass, static_cast<Category>(200)}) {
				definition.category = category;
				auto const categorised{world_source_prefab::Name(definition)};
				CHECK(categorised != name);
				auto const packed{world_source_prefab::Pack(definition)};
				CHECK(world_source_binary::HeaderVersion(packed, world_source_prefab::definition_type) == world_source_binary::category_version);
				REQUIRE(world_source_prefab::Unpack(packed, categorised, read) == "");
				CHECK(read == definition);
				CHECK(world_source_prefab_records::TextOf(read) == world_source_prefab_records::TextOf(definition));
				CHECK(world_source_prefab::Unpack(packed, name, read) == "its bytes aren't those of its name");
			}
		}
	}
	// an edited body keeps it
	auto definition{plain};
	definition.category = Category::grass;
	world_source_prefab::Definition edited;
	REQUIRE(world_source_prefab_records::MakeEdited(world_source_prefab_records::MakeBody(definition), nullptr, edited) == "");
	static_cast<void>(world_source_record::TakeCensus());
	CHECK(edited.category == Category::grass);
}

TEST_CASE("a template read from its definition is of the category the definition holds") {
	test::scratch_folder const folder{"budget_category_noted"};
	auto definition{definitionOf(grass_template)};
	definition.category = Category::bush;
	auto const name{world_source_prefab::Name(definition)};
	auto const root{folder.path("scenery/")};
	world_source::write_counts counts;
	REQUIRE(world_source::StorePacked(world_source_prefab::StoreName(root, name), world_source_prefab::Pack(definition), counts) == "");
	world_source_prefab::Forget();
	world_source_prefab::Note("grass.inc", name);
	std::string bytes;
	REQUIRE(world_source_prefab::ReadNoted(root, root + "grass.inc", [](std::string const &path) { return path; }, bytes));
	CHECK(bytes == grass_template);
	CHECK(budget_category::OfTemplate("grass.inc") == Category::bush);
	world_source_prefab::Forget();
}

TEST_CASE("a record of a model without the mark has the bytes of layout 1, and with it the statement is the same") {
	constexpr std::string_view statement{"node 300 0 none model 1 2 3 0 grass.t3d none endmodel"};
	auto record{modelRecord(statement)};
	// written by hand as the builds before the field wrote it
	world_source_binary::FieldWriter values;
	// a number of one digit: that twice, then the exponent
	auto const whole{[&values](std::uint8_t const digits) {
		values.U8(0);
		values.U8(static_cast<std::uint8_t>(digits * 2));
		values.U8(0);
	}};
	auto const word{[&values](std::string_view const text) {
		values.U8(0);
		values.Text(text);
	}};
	auto const bytes{recordBytes(record)};
	world_source_binary::FieldReader reader{bytes};
	CHECK(reader.U32() == world_source_scenery::model_tag);
	CHECK(reader.U32() == 1);
	CHECK(reader.U32() == 0);
	CHECK(reader.Text().empty());
	auto const written{reader.Text()};
	CHECK(reader.Done());
	// 300: the digit 3 twice, and the exponent 2 as 4
	for (std::uint8_t const byte : std::initializer_list<std::uint8_t>{0, 6, 4})
		values.U8(byte);
	whole(0);
	word("none");
	for (std::uint8_t const number : std::initializer_list<std::uint8_t>{1, 2, 3, 0})
		whole(number);
	word("grass.t3d");
	word("none");
	// no lights, colours, angles nor scale, and no notransition
	for (auto option = 0; option < 4; ++option)
		values.U8(0);
	values.U8(0);
	values.U8(0);
	CHECK(written == values.Bytes());
	world_source_record::Record read;
	world_source_binary::FieldReader again{bytes};
	REQUIRE(world_source_record::Read(again, read) == "");
	CHECK(read == record);
	CHECK_FALSE(world_source_scenery::Kept(read));

	world_source_scenery::Keep(record);
	auto const marked{recordBytes(record)};
	world_source_binary::FieldReader layout{marked};
	static_cast<void>(layout.U32());
	CHECK(layout.U32() == 2);
	world_source_binary::FieldReader kept{marked};
	REQUIRE(world_source_record::Read(kept, read) == "");
	CHECK(kept.Done());
	CHECK(world_source_scenery::Kept(read));
	CHECK(world_source_record::Statement(read) == statement);
}

TEST_CASE("the mark of an instance is a bit of its flags, not in its directive") {
	world_source_prefab::Instance instance;
	instance.definition = 7;
	instance.file = "grass.inc";
	instance.parameters = {"trawa", "1", "2", "3", "0"};
	auto const directive{world_source_prefab::Directive(instance)};
	world_source_binary::FieldWriter plain;
	world_source_prefab::Write(plain, instance, true);
	CHECK(plain.Bytes().back() == 0);
	instance.keep = true;
	world_source_binary::FieldWriter marked;
	world_source_prefab::Write(marked, instance, true);
	static_cast<void>(world_source_prefab::TakeCensus());
	CHECK(marked.Bytes().back() == 4);
	CHECK(marked.Bytes().substr(0, marked.Bytes().size() - 1) == plain.Bytes().substr(0, plain.Bytes().size() - 1));
	CHECK(world_source_prefab::Directive(instance) == directive);
	world_source_prefab::Instance read;
	world_source_binary::FieldReader reader{marked.Bytes()};
	REQUIRE(world_source_prefab::Read(reader, read, true));
	CHECK(read == instance);
}

TEST_CASE("a package holds the category of each of its models once, and one without them keeps its version") {
	test::scratch_folder const folder{"budget_category_package"};
	auto const shed{packageOf("node 900 0 none model 1 2 3 0 bud/shed.t3d none endmodel\n")};
	writeRecords(folder.path("shed"), shed);
	CHECK(versionOf(folder.path("shed/package.eu07"), world_source_binary::package_type) == world_source_binary::record_version);

	auto const plants{packageOf("node 300 0 none model 1 2 3 0 Grass.t3d none endmodel\nnode 300 0 none model 4 2 3 0 grass.t3d none endmodel\n"
	                            "node 900 0 none model 1 2 3 0 bud/shed.t3d none endmodel\nnode 900 0 none model 1 2 3 0 tree_small.t3d none endmodel\n")};
	writeRecords(folder.path("plants"), plants);
	CHECK(versionOf(folder.path("plants/package.eu07"), world_source_binary::package_type) == world_source_binary::category_version);
	CHECK(versionOf(folder.path("plants/logic/package.eu07"), world_source_binary::region_type) == world_source_binary::record_version);
	world_source::package read;
	REQUIRE(world_source::ReadPackage(folder.path("plants"), read) == "");
	CHECK(read.stands_for == plants.stands_for);
	CHECK(read.runs.front().text == plants.runs.front().text);
	REQUIRE(read.categories.size() == 2);
	CHECK(read.categories.at("grass") == Category::grass);
	CHECK(read.categories.at("tree_small") == Category::smallTree);

	// what the package holds wins over the names in a save, an unknown number of a newer build stays
	read.categories["grass"] = Category::none;
	read.categories["bud/shed"] = static_cast<Category>(200);
	writeRecords(folder.path("again"), read);
	world_source::package again;
	REQUIRE(world_source::ReadPackage(folder.path("again"), again) == "");
	CHECK(again.categories == read.categories);

	// the text it stands for kept as text (no records made): the count of its records is there, 0
	REQUIRE(world_source::write(folder.path("text"), read) == "");
	CHECK(versionOf(folder.path("text/package.eu07"), world_source_binary::package_type) == world_source_binary::category_version);
	REQUIRE(world_source::ReadPackage(folder.path("text"), again) == "");
	CHECK(again.stands_for == plants.stands_for);
	CHECK(again.categories == read.categories);
}

TEST_CASE("a package file holds the categories and the model of its tracks together") {
	test::scratch_folder const folder{"budget_category_model"};
	auto package{packageOf("node 300 0 none model 1 2 3 0 grass.t3d none endmodel\n")};
	package.model = "the model";
	writeRecords(folder.path("both"), package);
	CHECK(versionOf(folder.path("both/package.eu07"), world_source_binary::package_type) == world_source_binary::model_version);
	world_source::package read;
	REQUIRE(world_source::ReadPackage(folder.path("both"), read) == "");
	CHECK(read.model == "the model");
	REQUIRE(read.categories.size() == 1);
	CHECK(read.categories.at("grass") == Category::grass);
	CHECK(read.stands_for == package.stands_for);
	// without the model the fields are of the version of the categories
	read.model.clear();
	writeRecords(folder.path("plain"), read);
	CHECK(versionOf(folder.path("plain/package.eu07"), world_source_binary::package_type) == world_source_binary::category_version);
}

TEST_CASE("the categories of a package are noted whether the load takes it from its text or from its records") {
	test::scratch_folder const folder{"budget_category_load"};
	auto package{packageOf("node 300 0 none model 1 2 3 0 bud/shed.t3d none endmodel\n")};
	package.file = folder.write("map/a.scm", package.runs.front().text);
	package.categories["bud/shed"] = Category::furniture;
	package.files.push_back(package.file);
	package.stamps = world_logic_cache::stamp_files(package.files);
	package.source = world_logic_cache::source_hash(package.files, package.stamps, {});
	writeRecords(world_source::folder_name(folder.path(), package.file), package);
	for (auto const records : {false, true}) {
		budget_category::Forget();
		REQUIRE(budget_category::OfModel("bud/shed") == Category::none);
		REQUIRE(world_source::substitute(folder.path(), package.file, "include map/a.scm end\n", {}, {}, false, [records](std::string const &) { return records; }).has_value());
		CHECK(budget_category::OfModel("bud/shed") == Category::furniture);
	}
	budget_category::Forget();
}

TEST_CASE("a save of the editor keeps the marks of the statements it didn't change") {
	test::scratch_folder const folder{"budget_category_kept"};
	auto package{packageOf("node 300 0 none model 1 2 3 0 grass.t3d none endmodel\nnode 300 0 none model 4 2 3 0 grass.t3d none endmodel\n"
	                       "include grass.inc trawa 1 2 3 0 end\ninclude grass.inc trawa 5 2 3 0 end\n")};
	auto const text{package.runs.front().text};
	// the statements as the pieces hold them, with what is ahead of each
	writeRecords(folder.path("plain"), packageOf(text));
	CHECK(keptPieces(folder.path("plain")) == 0);
	world_source::StoredRegion region;
	REQUIRE(world_source::ReadStoredRegion(bytesOf(folder.path("plain/logic/package.eu07")), region) == "");
	std::vector<std::string> statements;
	for (auto const &[piece, begin, end] : region.runs.front().pieces) {
		if (piece.instance.has_value() || piece.record.has_value())
			statements.push_back(world_source_record::Text({piece}));
	}
	REQUIRE(statements.size() == 4);
	package.runs.front().kept = {statements[1], statements[2]};
	writeRecords(folder.path("marked"), package);
	CHECK(keptPieces(folder.path("marked")) == 2);

	world_source::package read;
	REQUIRE(world_source::ReadPackage(folder.path("marked"), read) == "");
	CHECK(read.runs.front().text == text);
	CHECK(read.runs.front().kept == std::vector{statements[1], statements[2]});
	// a statement added keeps the marks of the others, one changed loses its own
	read.runs.front().text += "include grass.inc trawa 9 2 3 0 end\n";
	writeRecords(folder.path("added"), read);
	CHECK(keptPieces(folder.path("added")) == 2);
	auto &edited{read.runs.front().text};
	edited.replace(edited.find("trawa 1 2 3"), 7, "trawa 8");
	writeRecords(folder.path("edited"), read);
	CHECK(keptPieces(folder.path("edited")) == 1);
	world_source_prefab::Forget();
}
