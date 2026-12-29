#include "stdafx.h"
#include "doctest.h"

#include <algorithm>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <iterator>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "imgui/imgui.h"
#include "imgui/imgui_internal.h"
#include "tools/package/packagecommands.h"
#include "tools/package/packagedocument.h"
#include "tools/package/packagegui.h"
#include "tools/package/packageprefabs.h"
#include "tools/package/packagerecords.h"
#include "tools/package/packagetexts.h"
#include "utilities/functionref.h"
#include "world/worldsource.h"
#include "world/worldsourcechecks.h"
#include "world/worldsourceevents.h"
#include "world/worldsourcepatch.h"
#include "world/worldsourceprefab.h"
#include "world/worldsourceprefabrecords.h"
#include "world/worldsourcerecord.h"

// the records of a package in eu07-package (tools/package/packagerecords.h): listed by their types, edited in a form of the fields of
// their schemas, added and deleted as edits of their runs, each the bytes of its statement alone; and the instances of the templates
// with the parameters of their templates and the records the templates make (tools/package/packageprefabs.h)

namespace {

namespace fs = std::filesystem;
using world_source_record::Record;

constexpr std::uint64_t recordsRegion{0x0123456789abcdefULL};

struct RecordsScratch {
	fs::path path;
	explicit RecordsScratch(std::string const &name) : path(fs::path{EU07_UNIT_TESTS_SCRATCH} / "package_records" / name) {
		fs::remove_all(path);
		fs::create_directories(path);
	}
	RecordsScratch(RecordsScratch const &) = delete;
	RecordsScratch &operator=(RecordsScratch const &) = delete;
	~RecordsScratch() {
		std::error_code error;
		fs::remove_all(path, error);
	}
};

std::string const logicRun{"// the logic\n"
                           "event ev_open multiple 0 none ev_set ev_log endevent\n"
                           "event ev_set updatevalues 1.5 cell_a text 1 2 endevent\n"
                           "  event ev_log logvalues 0 cell_a endevent  \n"
                           "event ev_copy copyvalues 0 cell_a cell_b endevent\n"};
std::string const regionRun{"node -1 0 cell_a memcell 10 0 20 text 1 2 none endmemcell\n"
                            "node 1000 0 track_a track normal 100 1.435 0.2 20 10 0 1.5 vis\nevent1 ev_open\nendtrack\n"};

// a package of a run of events and a run of a cell and a track; with records, of version 7, as a load which makes them writes it
fs::path writeRecordsPackage(fs::path const &folder, bool const records) {
	world_source::package package;
	package.file = "scenery/sample/map.scm";
	package.stands_for = "include sample/map.scm end\n";
	package.runs.emplace_back(0, logicRun, false, "scenery/sample/map.scm");
	package.runs.emplace_back(recordsRegion, regionRun, false, "scenery/sample/map.scm");
	package.files = {"scenery/sample/map.scm"};
	package.stamps = {{100, 0x1d000000, 0x1111}};
	package.binary = true;
	auto const path{folder / "map.0a0b0c0d.eu07"};
	world_source_checks::Register();
	world_source_record::MakeRecords(records);
	auto const written{world_source::write(path.string(), package)};
	world_source_record::MakeRecords(false);
	static_cast<void>(world_source_record::TakeCensus());
	REQUIRE(written.empty());
	return path;
}

std::size_t recordNamed(package_tool::Document const &document, std::string const &name) {
	auto const &records{document.Records().Records()};
	auto const found{std::ranges::find_if(records, [&name](package_tool::RecordEntry const &entry) { return entry.name == name; })};
	REQUIRE(found != records.end());
	return static_cast<std::size_t>(found - records.begin());
}

std::size_t fieldNamed(Record const &record, std::string_view const name) {
	auto const *form{world_source_record::FormOf(record)};
	REQUIRE(form != nullptr);
	auto const found{std::ranges::find_if(form->fields, [name](world_source_record::Field const &field) { return field.name == name; })};
	REQUIRE(found != form->fields.end());
	return static_cast<std::size_t>(found - form->fields.begin());
}

std::vector<std::string> namesOf(package_tool::Document const &document, std::vector<std::size_t> const &records) {
	std::vector<std::string> names;
	for (auto const record : records)
		names.push_back(document.Records().Records()[record].name);
	return names;
}

// the template a package of the tests names, by the name of its file
std::string &templateText() {
	static std::string text;
	return text;
}

std::optional<std::uint64_t> templateMade(std::string const &file) {
	if (file != "tpl/cell.inc")
		return std::nullopt;
	world_source_prefab::Definition definition;
	if (false == world_source_prefab::MakeDefinition(templateText(), nullptr, definition).empty())
		return std::nullopt;
	return world_source_prefab::Name(definition);
}

// a package of a run with an instance record of tpl/cell.inc in the scenery folder, the template given, its definition in the store
fs::path writePrefabPackage(fs::path const &scenery, std::string const &bytes) {
	fs::create_directories(scenery / "tpl");
	std::ofstream{scenery / "tpl" / "cell.inc", std::ios::binary} << bytes;
	world_source_prefab::Definition definition;
	REQUIRE(world_source_prefab::MakeDefinition(bytes, nullptr, definition).empty());
	auto const store{fs::path{world_source_prefab::StoreName((scenery / "").generic_string(), world_source_prefab::Name(definition))}};
	fs::create_directories(store.parent_path());
	std::ofstream{store, std::ios::binary} << world_source_prefab::Pack(definition);
	world_source::package package;
	package.file = "scenery/sample/map.scm";
	package.stands_for = "include sample/map.scm end\n";
	package.runs.emplace_back(0, std::string{"include tpl/cell.inc cell_x hello end\nevent ev_a multiple 0 none endevent\n"}, false, "scenery/sample/map.scm");
	package.files = {"scenery/sample/map.scm"};
	package.stamps = {{100, 0x1d000000, 0x1111}};
	package.binary = true;
	auto const path{scenery / "source" / "map.0a0b0c0d.eu07"};
	templateText() = bytes;
	world_source_prefab::MakeDefinitions(&templateMade);
	auto const written{world_source::write(path.string(), package)};
	world_source_prefab::MakeDefinitions(nullptr);
	static_cast<void>(world_source_prefab::TakeCensus());
	REQUIRE(written.empty());
	return path;
}

char regionVersion(fs::path const &package) {
	std::ifstream file{package / world_source::region_file_name(recordsRegion, true), std::ios::binary};
	std::string bytes(9, '\0');
	file.read(bytes.data(), 9);
	return bytes[8];
}

} // namespace

TEST_CASE("the records of a package are listed by their types, each with the bytes of its statement, what it names and who names it") {
	RecordsScratch folder{"list"};
	auto const path{writeRecordsPackage(folder.path, false)};
	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07") == "");
	auto const &index{document.Records()};
	CHECK(index.Unplaced().empty());
	REQUIRE(index.Records().size() == 5);
	CHECK(namesOf(document, index.Filter(0, "")) == std::vector<std::string>{"ev_open", "ev_set", "ev_log", "ev_copy", "cell_a"});
	CHECK(namesOf(document, index.Filter(world_source_events::memory_cell_tag, "")) == std::vector<std::string>{"cell_a"});
	CHECK(namesOf(document, index.Filter(0, "CELL_B")) == std::vector<std::string>{"ev_copy"});
	CHECK(namesOf(document, index.Filter(0, "updatevalues")) == std::vector<std::string>{"ev_set"});
	// the bytes of each: its lead (from the end of the statement ahead) and its statement
	auto const &log{index.Records()[recordNamed(document, "ev_log")]};
	CHECK(logicRun.substr(log.begin, log.end - log.begin) == "\n  event ev_log logvalues 0 cell_a endevent");
	auto const &cell{index.Records()[recordNamed(document, "cell_a")]};
	CHECK(cell.source == 1);
	CHECK(regionRun.substr(cell.begin, cell.end - cell.begin) == "node -1 0 cell_a memcell 10 0 20 text 1 2 none endmemcell");
	CHECK(package_tool::RecordKind(cell.record) == "memory cell");
	CHECK(package_tool::RecordKind(log.record) == "event logvalues");
	// who names it: the events by their fields, the track among the nodes of the texts
	CHECK(namesOf(document, index.Referrers(recordNamed(document, "cell_a"))) == std::vector<std::string>{"ev_set", "ev_log", "ev_copy"});
	CHECK(namesOf(document, index.Referrers(recordNamed(document, "ev_set"))) == std::vector<std::string>{"ev_open"});
	CHECK(document.Events().Callers("ev_open").size() == 1);
	// the events which are records are listed once, among the records; the track naming ev_open among its words is one of the others
	CHECK(document.Events().Callers("cell_a").size() == 3);
	CHECK(document.OtherCallers(recordNamed(document, "cell_a")).empty());
	auto const others{document.OtherCallers(recordNamed(document, "ev_open"))};
	REQUIRE(others.size() == 1);
	CHECK(others[0].kind == "node track");
	CHECK(others[0].name == "track_a");
	CHECK(document.UnknownReferences(index.Records()[recordNamed(document, "ev_copy")].record).size() == 1);
}

TEST_CASE("records edited, added and deleted change the bytes of their statements alone, and the game reads them so") {
	RecordsScratch folder{"edit"};
	auto const path{writeRecordsPackage(folder.path, false)};
	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07") == "");
	std::vector<std::string> warnings;

	// refused, by the schema and by the game's reading: nothing changes
	auto set{document.ShownRecord(recordNamed(document, "ev_set"))};
	auto const delay{fieldNamed(set, "delay")};
	auto wrong{set};
	wrong.values[delay] = world_source_record::TextValue("soon");
	CHECK(document.EditRecord(recordNamed(document, "ev_set"), wrong, warnings).find("isn't as its form has it") != std::string::npos);
	wrong = set;
	wrong.lead = "\n//$x 4\n";
	CHECK(document.EditRecord(recordNamed(document, "ev_set"), wrong, warnings).find("mark of the runs") != std::string::npos);
	CHECK_FALSE(document.Dirty());

	// a field changed: the statement of the fields in place of its bytes, the rest of the run as it was
	set.values[delay] = world_source_record::RealValue(3.0);
	REQUIRE(document.EditRecord(recordNamed(document, "ev_set"), set, warnings) == "");
	CHECK(warnings.empty());
	// a name the package hasn't: a warning, as it may be in another package
	auto open{document.ShownRecord(recordNamed(document, "ev_open"))};
	open.values[fieldNamed(open, "events")].groups.push_back({world_source_record::TextValue("ev_elsewhere"), world_source_record::WholeValue(0)});
	REQUIRE(document.EditRecord(recordNamed(document, "ev_open"), open, warnings) == "");
	REQUIRE(warnings.size() == 1);
	CHECK(warnings[0].find("\"ev_elsewhere\"") != std::string::npos);

	// a new record goes into the last run of the logic; one of a name there is a warning
	auto cell{document.ShownRecord(recordNamed(document, "cell_a"))};
	cell.values[fieldNamed(cell, "name")] = world_source_record::TextValue("cell_c");
	cell.lead.clear();
	std::size_t added{0};
	warnings.clear();
	REQUIRE(document.AddRecord(cell, warnings, added) == "");
	CHECK(warnings.empty());
	CHECK(added == recordNamed(document, "cell_c"));
	REQUIRE(document.AddRecord(cell, warnings, added) == "");
	CHECK(warnings.back().find("is there already") != std::string::npos);
	REQUIRE(document.DeleteRecord(added) == "");
	REQUIRE(document.DeleteRecord(recordNamed(document, "ev_log")) == "");
	REQUIRE(document.Save() == "");

	world_source::package read;
	REQUIRE(world_source::ReadPackage(path.string(), read).empty());
	CHECK(read.runs[0].text
	      == "// the logic\n"
	         "event ev_open multiple 0 none ev_set ev_log ev_elsewhere endevent\n"
	         "event ev_set updatevalues 3 cell_a text 1 2 endevent\n"
	         "event ev_copy copyvalues 0 cell_a cell_b endevent\n");
	CHECK(read.runs[1].text == regionRun + "node -1 0 cell_c memcell 10 0 20 text 1 2 none endmemcell\n");
}

TEST_CASE("a package of records is edited and saved with its records") {
	RecordsScratch folder{"version7"};
	auto const path{writeRecordsPackage(folder.path, true)};
	REQUIRE(regionVersion(path) == static_cast<char>(world_source_record::record_version));
	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07") == "");
	CHECK(document.ReadOnly() == "");
	auto cell{document.ShownRecord(recordNamed(document, "cell_a"))};
	cell.values[fieldNamed(cell, "value 1")] = world_source_record::RealValue(7.25);
	std::vector<std::string> warnings;
	REQUIRE(document.EditRecord(recordNamed(document, "cell_a"), cell, warnings) == "");
	REQUIRE(document.Save() == "");
	CHECK(regionVersion(path) == static_cast<char>(world_source_binary::NewestVersion(world_source_binary::region_type)));
	world_source::package read;
	REQUIRE(world_source::ReadPackage(path.string(), read).empty());
	CHECK(read.runs[1].text.starts_with("node -1 0 cell_a memcell 10 0 20 text 7.25 2 none endmemcell\n"));
	CHECK_FALSE(world_source_record::Making());
}

TEST_CASE("a slot of a prefab is a parameter or a text of words and parameters") {
	using world_source_record::Parameter;
	using world_source_record::TextTemplate;
	CHECK_FALSE(package_tool::SlotOf("track_a").has_value());
	CHECK_FALSE(package_tool::SlotOf("(px)").has_value());
	REQUIRE(package_tool::SlotOf("(p3)").has_value());
	CHECK(*package_tool::SlotOf("(p3)") == world_source_record::Scalar{Parameter{3}});
	auto const made{package_tool::SlotOf("track_(p1)_(p12)")};
	REQUIRE(made.has_value());
	CHECK(*made == world_source_record::Scalar{TextTemplate{{std::string{"track_"}, Parameter{1}, std::string{"_"}, Parameter{12}}}});
	CHECK(package_tool::SlotText(*made) == "track_(p1)_(p12)");
}

TEST_CASE("the instances of the templates of a package are listed with the parameters of their templates and the records they make") {
	RecordsScratch folder{"prefabs"};
	auto const scenery{folder.path / "scenery"};
	fs::create_directories(scenery / "tpl");
	std::ofstream{scenery / "tpl" / "cell.inc", std::ios::binary} << "// a cell\nnode -1 0 (p1) memcell 0 0 0 (p2) 1 2 none endmemcell\nevent (p1)_log logvalues 0 (p1) endevent\n";
	world_source::package package;
	package.file = "scenery/sample/map.scm";
	package.stands_for = "include sample/map.scm end\n";
	package.runs.emplace_back(0, std::string{"include tpl/cell.inc cell_x hello end\nevent ev_a multiple 0 none endevent\n"}, false, "scenery/sample/map.scm");
	package.files = {"scenery/sample/map.scm"};
	package.stamps = {{100, 0x1d000000, 0x1111}};
	package.binary = true;
	auto const path{scenery / "source" / "map.0a0b0c0d.eu07"};
	auto const written{world_source::write(path.string(), package)};
	static_cast<void>(world_source_prefab::TakeCensus());
	REQUIRE(written.empty());

	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07") == "");
	auto const &prefabs{document.Prefabs()};
	REQUIRE(prefabs.Instances().size() == 1);
	auto const &instance{prefabs.Instances()[0]};
	CHECK(instance.file == "tpl/cell.inc");
	CHECK(instance.parameters == std::vector<std::string>{"cell_x", "hello"});
	CHECK(package.runs[0].text.substr(instance.begin, instance.end - instance.begin) == "include tpl/cell.inc cell_x hello end");
	auto const &info{prefabs.Template("tpl/cell.inc")};
	REQUIRE(info.definition.has_value());
	CHECK(info.from == "file");
	REQUIRE(info.parameters.size() == 2);
	CHECK(info.parameters[0].uses.size() == 2);
	CHECK(info.parameters[1].uses == std::vector<std::string>{"node -1 0 (p1) memcell 0 0 0 (p2) 1 2 none endmemcell"});
	auto const expanded{package_tool::Expanded(*info.definition, {"cell_y", "bye"})};
	CHECK(expanded == "// a cell\nnode -1 0 cell_y memcell 0 0 0 bye 1 2 none endmemcell\nevent cell_y_log logvalues 0 cell_y endevent\n");
	auto const pieces{world_source_record::RecordPieces(expanded)};
	CHECK(std::ranges::count_if(pieces, [](world_source_record::Piece const &piece) { return piece.record.has_value(); }) == 2);

	CHECK(package_tool::DirectiveText("tpl/cell.inc", {"a b"}).empty());
	CHECK(document.EditInstance(0, {"cell_z", "two words"}) != "");
	REQUIRE(document.EditInstance(0, {"cell_z", "bye"}) == "");
	REQUIRE(document.Save() == "");
	world_source::package read;
	REQUIRE(world_source::ReadPackage(path.string(), read).empty());
	CHECK(read.runs[0].text == "include tpl/cell.inc cell_z bye end\nevent ev_a multiple 0 none endevent\n");
}

TEST_CASE("an edited definition of a template is stored under its own name, and the instances chosen are pointed to it") {
	CHECK(package_tool::VariantFile("tpl/cell.inc", 0x0123456789abcdefULL) == "tpl/cell~0123456789abcdef.inc");
	CHECK(package_tool::VariantFile("tpl/cell~00000000000000ff.inc", 0x0123456789abcdefULL) == "tpl/cell~0123456789abcdef.inc");
	CHECK(package_tool::VariantFile("cell", 1) == "cell~0000000000000001");
	CHECK(package_tool::TemplateBase("tpl/cell~0123456789abcdef.inc") == "tpl/cell.inc");
	CHECK(package_tool::TemplateBase("tpl/a~b.inc") == "tpl/a~b.inc");

	RecordsScratch folder{"definitions"};
	auto const scenery{folder.path / "scenery"};
	fs::create_directories(scenery / "tpl");
	std::string const cell{"node -1 0 (p1) memcell 0 0 0 (p2) 1 2 none endmemcell\nevent (p1)_log logvalues 0 (p1) endevent\n"};
	std::ofstream{scenery / "tpl" / "cell.inc", std::ios::binary} << cell;
	world_source::package package;
	package.file = "scenery/sample/map.scm";
	package.stands_for = "include sample/map.scm end\n";
	package.runs.emplace_back(0, std::string{"include tpl/cell.inc cell_x hello end\ninclude tpl/cell.inc cell_y bye end\n"}, false, "scenery/sample/map.scm");
	package.files = {"scenery/sample/map.scm"};
	package.stamps = {{100, 0x1d000000, 0x1111}};
	package.binary = true;
	auto const path{scenery / "source" / "map.0a0b0c0d.eu07"};
	auto const maker{[](std::string const &file) -> std::optional<std::uint64_t> {
		world_source_prefab::Definition definition;
		if (file != "tpl/cell.inc" || false == world_source_prefab::MakeDefinition("node -1 0 (p1) memcell 0 0 0 (p2) 1 2 none endmemcell\nevent (p1)_log logvalues 0 (p1) endevent\n", nullptr, definition).empty())
			return std::nullopt;
		return world_source_prefab::Name(definition);
	}};
	world_source_prefab::MakeDefinitions(maker);
	auto const written{world_source::write(path.string(), package)};
	world_source_prefab::MakeDefinitions(nullptr);
	static_cast<void>(world_source_prefab::TakeCensus());
	REQUIRE(written.empty());

	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07") == "");
	REQUIRE(document.ReadOnly() == "");
	REQUIRE(document.Prefabs().Instances().size() == 2);
	auto const &info{document.Prefabs().Template("tpl/cell.inc")};
	REQUIRE(info.definition.has_value());
	auto body{world_source_prefab_records::MakeBody(*info.definition)};
	REQUIRE(body.parameters.size() == 2);
	body.parameters[0].name = "cell";
	body.parameters[1].fallback = "empty";
	std::uint64_t name{0};
	REQUIRE(document.StoreDefinition(body, name) == "");
	auto const store{fs::path{world_source_prefab::StoreName((scenery / "").generic_string(), name)}};
	REQUIRE(fs::exists(store));
	world_source_prefab::Definition stored;
	std::ifstream input{store, std::ios::binary};
	std::string const packed{std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{}};
	REQUIRE(world_source_prefab::Unpack(packed, name, stored) == "");
	REQUIRE(stored.declared.size() == 2);
	CHECK(stored.declared[0].name == "cell");
	CHECK(stored.declared[1].fallback == std::optional<std::string>{"empty"});
	CHECK(name != info.name);

	// a template it includes which this package doesn't name is refused, also once the search for the uses read a package naming it
	auto others{package};
	others.runs.clear();
	others.runs.emplace_back(0, std::string{"include tpl/other.inc other_x end\n"}, false, "scenery/sample/map.scm");
	world_source_prefab::MakeDefinitions([](std::string const &) -> std::optional<std::uint64_t> { return 0x1234; });
	auto const othersWritten{world_source::write((scenery / "source" / "other.0a0b0c0f.eu07").string(), others)};
	world_source_prefab::MakeDefinitions(nullptr);
	static_cast<void>(world_source_prefab::TakeCensus());
	REQUIRE(othersWritten.empty());
	auto const including{[&body](std::string const &directive) {
		auto changed{body};
		std::ranges::move(world_source_record::RecordPieces("\n" + directive), std::back_inserter(changed.pieces));
		return changed;
	}};
	std::uint64_t nested{0};
	auto const refused{document.StoreDefinition(including("include tpl/other.inc other_y end\n"), nested)};
	CHECK(refused.find("has no definition") != std::string::npos);
	REQUIRE(package_tool::FindUses(scenery, "tpl/cell.inc").size() == 2);
	REQUIRE(world_source_prefab::Noted("tpl/other.inc") == 0x1234);
	// by what is noted now it would be taken
	REQUIRE(package_tool::StoreDefinition(scenery, including("include tpl/other.inc other_y end\n"), nested) == "");
	CHECK(document.StoreDefinition(including("include tpl/other.inc other_y end\n"), nested) == refused);
	// by its own definitions, not by forgetting the others: a thread reading packages may note them at any moment of the save
	CHECK(world_source_prefab::Noted("tpl/other.inc") == 0x1234);
	world_source_prefab::Forget();
	world_source_prefab::Note("tpl/cell.inc", 0x5678);
	REQUIRE(document.StoreDefinition(including("include tpl/cell.inc cell_z hello end\n"), nested) == "");
	std::ifstream nestedInput{fs::path{world_source_prefab::StoreName((scenery / "").generic_string(), nested)}, std::ios::binary};
	std::string const nestedPacked{std::istreambuf_iterator<char>{nestedInput}, std::istreambuf_iterator<char>{}};
	REQUIRE(world_source_prefab::Unpack(nestedPacked, nested, stored) == "");
	REQUIRE(stored.nested.size() == 1);
	CHECK(stored.nested.front().definition == info.name);

	REQUIRE(document.RepointInstance(1, name) == "");
	// the save reads the package again first (forgetting what was noted): the definition pointed to stays named
	REQUIRE(document.Save() == "");
	world_source_prefab::Forget();
	world_source::package read;
	REQUIRE(world_source::ReadPackage(path.string(), read).empty());
	CHECK(read.runs[0].text == std::format("include tpl/cell.inc cell_x hello end\ninclude tpl/cell~{:016x}.inc cell_y bye end\n", name));
	CHECK(world_source_prefab::Noted(std::format("tpl/cell~{:016x}.inc", name)) == name);
	auto const uses{package_tool::FindUses(scenery, "tpl/cell.inc")};
	REQUIRE(uses.size() == 2);
	CHECK(uses[1].file == std::format("tpl/cell~{:016x}.inc", name));
	CHECK(uses[1].parameters == std::vector<std::string>{"cell_y", "bye"});
	package_tool::Document again;
	REQUIRE(again.Open(path / "package.eu07") == "");
	REQUIRE(again.Prefabs().Instances().size() == 2);
	CHECK(again.Prefabs().Template(again.Prefabs().Instances()[1].file).name == name);
	world_source_prefab::Forget();

	world_source::package text;
	text.file = package.file;
	text.stands_for = package.stands_for;
	text.runs = package.runs;
	text.files = package.files;
	text.stamps = package.stamps;
	auto const textPath{scenery / "source" / "text.0a0b0c0e.eu07"};
	REQUIRE(world_source::write(textPath.string(), text).empty());
	package_tool::Document plain;
	REQUIRE(plain.Open(textPath / "package.eu07") == "");
	CHECK(plain.RepointInstance(0, name) != "");
}

TEST_CASE("the views of the records and of the prefabs are drawn, and edit through their forms") {
	RecordsScratch folder{"view"};
	auto const path{writeRecordsPackage(folder.path, false)};
	ImGui::CreateContext();
	auto &io{ImGui::GetIO()};
	io.IniFilename = nullptr;
	io.DisplaySize = ImVec2{1280.f, 800.f};
	io.DeltaTime = 1.f / 60.f;
	unsigned char *pixels{nullptr};
	auto width{0};
	auto height{0};
	io.Fonts->GetTexDataAsRGBA32(&pixels, &width, &height);
	auto const frame{[](package_tool::Window &window) {
		ImGui::NewFrame();
		window.Draw();
		ImGui::Render();
		return ImGui::GetDrawData()->TotalVtxCount;
	}};
	package_tool::Window window;
	window.Open(path / "package.eu07");
	window.ShowRecords(true);
	CHECK(frame(window) > 0);
	auto &view{window.Records()};
	view.SetType("memory cell");
	CHECK(frame(window) > 0);
	view.SetType("");
	view.Select(window.CurrentDocument(), "ev_set");
	view.ShowStatement(true);
	CHECK(frame(window) > 0);
	CHECK_FALSE(view.Pending());
	auto document{window.CurrentDocument()};
	auto &edited{view.Edited()};
	edited.values[fieldNamed(edited, "delay")] = world_source_record::RealValue(4.0);
	CHECK(view.Pending());
	auto const applied{view.Apply(document)};
	REQUIRE(applied.has_value());
	CHECK_FALSE(applied->error);
	CHECK(document.Records().Records()[recordNamed(document, "ev_set")].record.values[fieldNamed(edited, "delay")] == world_source_record::RealValue(4.0));
	view.BeginNew();
	CHECK(frame(window) > 0);
	auto const deleted{[&view, &document]() {
		view.Select(document, "ev_copy");
		return view.Delete(document);
	}()};
	REQUIRE(deleted.has_value());
	CHECK_FALSE(deleted->error);
	window.ShowPrefabs(true);
	CHECK(frame(window) > 0);
	ImGui::DestroyContext();
}

TEST_CASE("the texts of a template of Windows-1250 are shown in UTF-8 and written back as they were") {
	world_source_prefab::Definition definition;
	definition.bytes = "// zawieraj\xb9" "cego\nevent (p1)_a multiple 0 none endevent\n";
	definition.parameters = 1;
	auto const body{world_source_prefab_records::MakeBody(definition)};
	auto shown{body};
	REQUIRE(package_tool::ShowBody(shown));
	CHECK(world_source_prefab_records::TemplateBytes(shown).find("zawieraj\xC4\x85" "cego") != std::string::npos);
	auto written{shown};
	REQUIRE(package_tool::Cp1250Body(written));
	CHECK(written == body);
	// a letter the encoding hasn't is told, not lost
	shown.pieces.front().text += "\xCE\xA9";
	CHECK_FALSE(package_tool::Cp1250Body(shown));
}

TEST_CASE("the lead of a record goes into its run only as white space and closed comments, apart from the statement before it") {
	RecordsScratch folder{"lead"};
	auto const path{writeRecordsPackage(folder.path, false)};
	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07") == "");
	std::vector<std::string> warnings;
	auto const set{document.ShownRecord(recordNamed(document, "ev_set"))};

	// text which isn't a comment, a comment not closed, a value which ends the statement: refused, nothing changes
	for (auto const *lead : {"\nnot a comment\n", "\n/* open\n"}) {
		auto wrong{set};
		wrong.lead = lead;
		CHECK(document.EditRecord(recordNamed(document, "ev_set"), wrong, warnings) != "");
	}
	auto wrong{set};
	wrong.values[fieldNamed(wrong, "text")] = world_source_record::TextValue("endevent");
	CHECK(document.EditRecord(recordNamed(document, "ev_set"), wrong, warnings) != "");
	CHECK_FALSE(document.Dirty());

	// a comment typed without its line end gets one; a lead taken away leaves a line end between the statements
	auto noted{set};
	noted.lead = "\n// my note";
	REQUIRE(document.EditRecord(recordNamed(document, "ev_set"), noted, warnings) == "");
	auto copy{document.ShownRecord(recordNamed(document, "ev_copy"))};
	copy.lead.clear();
	REQUIRE(document.EditRecord(recordNamed(document, "ev_copy"), copy, warnings) == "");
	// a comment on the line of the statement before it stays there when the record is deleted
	auto log{document.ShownRecord(recordNamed(document, "ev_log"))};
	log.lead = " // about ev_set\n";
	REQUIRE(document.EditRecord(recordNamed(document, "ev_log"), log, warnings) == "");
	REQUIRE(document.DeleteRecord(recordNamed(document, "ev_log")) == "");
	REQUIRE(document.Save() == "");
	world_source::package read;
	REQUIRE(world_source::ReadPackage(path.string(), read).empty());
	CHECK(read.runs[0].text
	      == "// the logic\n"
	         "event ev_open multiple 0 none ev_set ev_log endevent\n"
	         "// my note\n"
	         "event ev_set updatevalues 1.5 cell_a text 1 2 endevent // about ev_set\n"
	         "event ev_copy copyvalues 0 cell_a cell_b endevent\n");
}

TEST_CASE("a record deleted takes no part of a comment or of a statement on the line of the statement before it") {
	RecordsScratch folder{"deleted"};
	auto const path{writeRecordsPackage(folder.path, false)};
	// an event over several lines which starts on the line of the event before it
	world_source::package package;
	REQUIRE(world_source::ReadPackage(path.string(), package).empty());
	package.runs[0].text = "// the logic\n"
	                       "event ev_open multiple 0 none ev_set ev_log endevent\n"
	                       "event ev_set updatevalues 1.5 cell_a text 1 2 endevent\n"
	                       "event ev_log logvalues 0 cell_a endevent event ev_copy copyvalues\n0 cell_a cell_b\nendevent\n";
	REQUIRE(world_source::write(path.string(), package).empty());
	static_cast<void>(world_source_record::TakeCensus());

	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07") == "");
	std::vector<std::string> warnings;
	// a comment over two lines glued to the end word before it, which the form leaves glued (apart())
	auto log{document.ShownRecord(recordNamed(document, "ev_log"))};
	log.lead = "/* section\nheading */\n";
	REQUIRE(document.EditRecord(recordNamed(document, "ev_log"), log, warnings) == "");
	REQUIRE(document.DeleteRecord(recordNamed(document, "ev_copy")) == "");
	REQUIRE(document.DeleteRecord(recordNamed(document, "ev_log")) == "");
	REQUIRE(document.Save() == "");
	world_source::package read;
	REQUIRE(world_source::ReadPackage(path.string(), read).empty());
	CHECK(read.runs[0].text
	      == "// the logic\n"
	         "event ev_open multiple 0 none ev_set ev_log endevent\n"
	         "event ev_set updatevalues 1.5 cell_a text 1 2 endevent/* section\nheading */\n");
}

TEST_CASE("a record without an end word (rotate 0 0 0) ends where the scan ended it, so that an edit after it leaves it whole") {
	RecordsScratch folder{"rotate"};
	auto const path{writeRecordsPackage(folder.path, false)};
	world_source::package package;
	REQUIRE(world_source::ReadPackage(path.string(), package).empty());
	package.runs[0].text = "rotate 0 0 0\nevent ev_a multiple 0 none endevent\n";
	REQUIRE(world_source::write(path.string(), package).empty());
	static_cast<void>(world_source_record::TakeCensus());

	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07") == "");
	auto const &records{document.Records().Records()};
	auto const ev{recordNamed(document, "ev_a")};
	REQUIRE(ev > 0);
	CHECK(records[ev - 1].end == std::string_view{"rotate 0 0 0"}.size());
	std::vector<std::string> warnings;
	auto a{document.ShownRecord(ev)};
	a.values[fieldNamed(a, "delay")] = world_source_record::RealValue(2.0);
	REQUIRE(document.EditRecord(ev, a, warnings) == "");
	REQUIRE(document.Save() == "");
	world_source::package read;
	REQUIRE(world_source::ReadPackage(path.string(), read).empty());
	CHECK(read.runs[0].text == "rotate 0 0 0\nevent ev_a multiple 2 none endevent\n");
	static_cast<void>(world_source_record::TakeCensus());
}

TEST_CASE("a comment glued to the end word of a record or of an include stays with the statement after it") {
	RecordsScratch folder{"glued"};
	auto const scenery{folder.path / "scenery"};
	auto const path{writePrefabPackage(scenery, "node -1 0 (p1) memcell 0 0 0 (p2) 1 2 none endmemcell\n")};
	// the run with comments glued to the end words, as the parser reads them
	world_source::package package;
	REQUIRE(world_source::ReadPackage(path.string(), package).empty());
	package.runs[0].text = "include tpl/cell.inc cell_x hello end// the cell\nevent ev_a multiple 0 none endevent// note\nevent ev_b multiple 0 none endevent\n";
	world_source_prefab::MakeDefinitions(&templateMade);
	REQUIRE(world_source::write(path.string(), package).empty());
	world_source_prefab::MakeDefinitions(nullptr);
	static_cast<void>(world_source_prefab::TakeCensus());

	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07") == "");
	std::vector<std::string> warnings;
	auto a{document.ShownRecord(recordNamed(document, "ev_a"))};
	a.values[fieldNamed(a, "delay")] = world_source_record::RealValue(3.0);
	REQUIRE(document.EditRecord(recordNamed(document, "ev_a"), a, warnings) == "");
	REQUIRE(document.EditInstance(0, {"cell_z", "bye"}) == "");
	REQUIRE(document.Save() == "");
	world_source::package read;
	REQUIRE(world_source::ReadPackage(path.string(), read).empty());
	CHECK(read.runs[0].text == "include tpl/cell.inc cell_z bye end// the cell\nevent ev_a multiple 3 none endevent// note\nevent ev_b multiple 0 none endevent\n");
}

TEST_CASE("a package saved names the definitions its own records named, not those of a package opened before") {
	RecordsScratch folder{"two"};
	auto const first{writePrefabPackage(folder.path / "one" / "scenery", "node -1 0 (p1) memcell 0 0 0 (p2) 1 2 none endmemcell\n")};
	auto const second{writePrefabPackage(folder.path / "two" / "scenery", "node -1 0 (p1) memcell 1 1 1 (p2) 3 4 none endmemcell\n")};
	auto const named{templateMade("tpl/cell.inc")};
	package_tool::Document one;
	REQUIRE(one.Open(first / "package.eu07") == "");
	package_tool::Document two;
	REQUIRE(two.Open(second / "package.eu07") == "");
	std::vector<std::string> warnings;
	auto a{two.ShownRecord(recordNamed(two, "ev_a"))};
	a.values[fieldNamed(a, "delay")] = world_source_record::RealValue(2.0);
	REQUIRE(two.EditRecord(recordNamed(two, "ev_a"), a, warnings) == "");
	// the first package read again (a check of the disk) in between
	REQUIRE(one.Open(first / "package.eu07") == "");
	REQUIRE(two.Save() == "");
	world_source_prefab::Forget();
	world_source::package read;
	REQUIRE(world_source::ReadPackage(second.string(), read).empty());
	CHECK(world_source_prefab::Noted("tpl/cell.inc") == named);
	world_source_prefab::Forget();
}

TEST_CASE("a directive refuses a value with a comment anywhere in it or the word end, and a template's parameters are limited") {
	CHECK(package_tool::DirectiveText("tpl/cell.inc", {"a//b"}).empty());
	CHECK(package_tool::DirectiveText("tpl/cell.inc", {"a/*b"}).empty());
	CHECK(package_tool::DirectiveText("tpl/cell.inc", {"End"}).empty());
	CHECK(package_tool::DirectiveText("tpl/cell.inc", {"Include"}).empty());
	CHECK(package_tool::DirectiveText("tpl/cell.inc", {"ending"}) == "include tpl/cell.inc ending end");
	world_source_prefab::Definition definition;
	REQUIRE(world_source_prefab::MakeDefinition("node -1 0 (p100000) memcell 0 0 0 x 1 2 none endmemcell\n", nullptr, definition).empty());
	RecordsScratch folder{"many"};
	fs::create_directories(folder.path / "tpl");
	std::ofstream{folder.path / "tpl" / "many.inc", std::ios::binary} << "node -1 0 (p100000) memcell 0 0 0 x 1 2 none endmemcell\n";
	auto const info{package_tool::FindTemplate(folder.path, "tpl/many.inc")};
	CHECK(info.parameters.size() <= 999);
}

namespace {

// the window drawn without a screen, its buttons and rows pressed as a click presses them
struct ClickedWindow {
	package_tool::Window window;

	ClickedWindow() {
		ImGui::CreateContext();
		auto &io{ImGui::GetIO()};
		io.IniFilename = nullptr;
		io.DisplaySize = ImVec2{1600.f, 1000.f};
		io.DeltaTime = 1.f / 60.f;
		unsigned char *pixels{nullptr};
		auto width{0};
		auto height{0};
		io.Fonts->GetTexDataAsRGBA32(&pixels, &width, &height);
	}
	~ClickedWindow() { ImGui::DestroyContext(); }
	ClickedWindow(ClickedWindow const &) = delete;
	ClickedWindow &operator=(ClickedWindow const &) = delete;

	void Frames(int const count = 3) {
		for (auto frame = 0; frame < count; ++frame) {
			ImGui::NewFrame();
			window.Draw();
			ImGui::Render();
		}
	}
	// the part of the window whose name holds the text, drawn in the last frame; nullptr for none
	static ImGuiWindow *Part(std::string_view const name) {
		for (auto *part : ImGui::GetCurrentContext()->Windows) {
			if (part->Active && std::string_view{part->Name}.find(name) != std::string_view::npos)
				return part;
		}
		return nullptr;
	}
	void Press(std::string_view const part, function_ref<ImGuiID(ImGuiWindow &)> const item) {
		CAPTURE(part);
		auto *const found{Part(part)};
		REQUIRE(found != nullptr);
		ImGui::ActivateItemByID(item(*found));
		Frames();
	}
	void Button(std::string_view const part, std::string const &label) {
		CAPTURE(label);
		Press(part, [&label](ImGuiWindow &found) { return found.GetID(("###" + label).c_str()); });
	}
	// a row of the list of an island
	void Row(std::string const &island, std::size_t const row) {
		Frames();
		auto *const list{Part(island)};
		REQUIRE(list != nullptr);
		Press(std::string{list->Name} + "/rows", [row](ImGuiWindow &rows) { return ImHashStr("##row", 0, rows.GetID(static_cast<int>(row))); });
	}
	// a view of the capsule
	void View(std::string const &name) {
		Press("/capsule", [&name](ImGuiWindow &capsule) { return capsule.GetID(name.c_str()); });
	}
	static bool Asked() { return Part("###leave") != nullptr; }
};

// a view with a form: how it is changed, what of its list is selected, and the island of the list
struct FormOfView {
	std::string name;
	std::string list;
	std::size_t first{0};
	std::size_t other{0};
	std::function<void()> change;
	std::function<bool()> pending;
	std::function<std::optional<std::size_t>()> selected;
	// whether the document has the change
	std::function<bool()> taken;
};

void answerQuestions(ClickedWindow &clicked, FormOfView const &form) {
	auto &window{clicked.window};
	CAPTURE(form.name);
	clicked.Row(form.list, form.first);
	REQUIRE(form.selected() == form.first);
	// nothing changed: no question
	clicked.Row(form.list, form.other);
	CHECK_FALSE(ClickedWindow::Asked());
	CHECK(form.selected() == form.other);
	clicked.Row(form.list, form.first);
	REQUIRE(form.selected() == form.first);

	// another one of the list: Cancel keeps the form as it is
	form.change();
	REQUIRE(form.pending());
	clicked.Row(form.list, form.other);
	REQUIRE(ClickedWindow::Asked());
	CHECK(form.selected() == form.first);
	clicked.Button("###leave", "Cancel");
	CHECK_FALSE(ClickedWindow::Asked());
	CHECK(form.selected() == form.first);
	CHECK(form.pending());
	// another view, and Cancel again
	auto const elsewhere{form.name == "Objects" ? std::string{"Events"} : std::string{"Objects"}};
	clicked.View(elsewhere);
	clicked.Frames(20);
	REQUIRE(ClickedWindow::Asked());
	clicked.Button("###leave", "Cancel");
	CHECK_FALSE(ClickedWindow::Asked());
	CHECK(ClickedWindow::Part(form.list) != nullptr);
	CHECK(form.pending());
	// closing and another file ask too
	CHECK_FALSE(window.RequestClose());
	clicked.Frames();
	REQUIRE(ClickedWindow::Part("###notsaved") != nullptr);
	clicked.Button("###notsaved", "Cancel");
	CHECK_FALSE(window.CloseConfirmed());
	CHECK(form.pending());
	window.RequestOpen(window.CurrentDocument().Path());
	clicked.Frames();
	REQUIRE(ClickedWindow::Part("###notsaved") != nullptr);
	clicked.Button("###notsaved", "Cancel");
	CHECK(form.pending());
	// Save there leaves the form out, so neither the window closes nor the form is lost
	CHECK_FALSE(window.RequestClose());
	clicked.Frames();
	clicked.Button("###notsaved", "Save");
	CHECK_FALSE(window.CloseConfirmed());
	CHECK(form.selected() == form.first);
	CHECK(form.pending());

	// dropped: the other one is open, and the document is as it was
	clicked.Row(form.list, form.other);
	clicked.Button("###leave", "Drop the changes");
	CHECK_FALSE(ClickedWindow::Asked());
	CHECK(form.selected() == form.other);
	CHECK_FALSE(form.pending());
	CHECK_FALSE(form.taken());
	CHECK_FALSE(window.CurrentDocument().Dirty());

	// applied: the document has the change, and the other one is open
	clicked.Row(form.list, form.first);
	form.change();
	clicked.Row(form.list, form.other);
	clicked.Button("###leave", "Apply");
	CHECK_FALSE(ClickedWindow::Asked());
	CHECK(form.selected() == form.other);
	CHECK_FALSE(form.pending());
	CHECK(form.taken());
	CHECK(window.CurrentDocument().Dirty());

	// the same on the way to another view: dropped, then applied
	window.Open(window.CurrentDocument().Path());
	clicked.Frames();
	if (form.name != "Objects")
		clicked.View(form.name);
	clicked.Row(form.list, form.first);
	form.change();
	clicked.View(elsewhere);
	REQUIRE(ClickedWindow::Asked());
	clicked.Button("###leave", "Drop the changes");
	CHECK(ClickedWindow::Part(form.list) == nullptr);
	CHECK_FALSE(window.CurrentDocument().Dirty());
	clicked.View(form.name);
	clicked.Row(form.list, form.first);
	form.change();
	clicked.View(elsewhere);
	clicked.Button("###leave", "Apply");
	CHECK(ClickedWindow::Part(form.list) == nullptr);
	CHECK(form.taken());
	CHECK(window.CurrentDocument().Dirty());
}

// a package of version 6 with the instances given of the templates given, whose files are in the folder of the sceneries
fs::path writeTemplatesPackage(fs::path const &scenery, std::vector<std::pair<std::string, std::string>> const &templates, std::string const &text) {
	static std::vector<std::pair<std::string, std::string>> known;
	known = templates;
	for (auto const &[file, bytes] : templates) {
		fs::create_directories((scenery / file).parent_path());
		std::ofstream{scenery / file, std::ios::binary} << bytes;
	}
	world_source::package package;
	package.file = "scenery/sample/map.scm";
	package.stands_for = "include sample/map.scm end\n";
	package.runs.emplace_back(0, text, false, "scenery/sample/map.scm");
	package.files = {"scenery/sample/map.scm"};
	package.stamps = {{100, 0x1d000000, 0x1111}};
	package.binary = true;
	auto const maker{[](std::string const &file) -> std::optional<std::uint64_t> {
		auto const found{std::ranges::find(known, file, &std::pair<std::string, std::string>::first)};
		world_source_prefab::Definition definition;
		if (found == known.end() || false == world_source_prefab::MakeDefinition(found->second, nullptr, definition).empty())
			return std::nullopt;
		return world_source_prefab::Name(definition);
	}};
	auto const path{scenery / "source" / "map.0a0b0c0d.eu07"};
	world_source_prefab::MakeDefinitions(maker);
	auto const written{world_source::write(path.string(), package)};
	world_source_prefab::MakeDefinitions(nullptr);
	static_cast<void>(world_source_prefab::TakeCensus());
	REQUIRE(written.empty());
	return path;
}

std::string const twoEvents{"event (p1)_a logvalues 0 (p1) endevent\nevent (p1)_b logvalues 0 (p1) endevent\n"};

// the definition stored under the name
world_source_prefab::Definition storedDefinition(fs::path const &scenery, std::uint64_t const name) {
	std::ifstream input{fs::path{world_source_prefab::StoreName((scenery / "").generic_string(), name)}, std::ios::binary};
	std::string const packed{std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{}};
	world_source_prefab::Definition definition;
	REQUIRE(world_source_prefab::Unpack(packed, name, definition) == "");
	return definition;
}

std::size_t recordCount(world_source_prefab_records::Body const &body) {
	return static_cast<std::size_t>(std::ranges::count_if(body.pieces, [](world_source_record::Piece const &piece) { return piece.record.has_value(); }));
}

} // namespace

TEST_CASE("leaving a form with changes not applied asks, and Apply, Drop the changes and Cancel each do what they say") {
	for (auto const records : {false, true}) {
		CAPTURE(records);
		RecordsScratch folder{records ? "leave_records" : "leave_text"};
		auto const path{writeRecordsPackage(folder.path, records)};
		ClickedWindow clicked;
		auto &window{clicked.window};
		window.Open(path / "package.eu07");
		REQUIRE(window.HasDocument());
		clicked.Frames();
		auto const delayOf{[&window](std::string const &name) {
			auto const &document{window.CurrentDocument()};
			auto const &record{document.Records().Records()[recordNamed(document, name)].record};
			return record.values[fieldNamed(record, "delay")];
		}};
		auto const four{world_source_record::RealValue(4.0)};
		auto const taken{[&delayOf, &four]() { return delayOf("ev_set") == four; }};
		auto const delayed{[&four](package_tool::RecordView &view) { view.Edited().values[fieldNamed(view.Edited(), "delay")] = four; }};
		auto const set{recordNamed(window.CurrentDocument(), "ev_set")};
		auto const copy{recordNamed(window.CurrentDocument(), "ev_copy")};
		answerQuestions(clicked, {.name = "Objects",
		                          .list = "/recordlist",
		                          .first = set,
		                          .other = copy,
		                          .change = [&window, &delayed]() { delayed(window.Records()); },
		                          .pending = [&window]() { return window.Records().Pending(); },
		                          .selected = [&window]() { return window.Records().Selected(); },
		                          .taken = taken});
		// a click on an object among the links, and a new object, ask as well
		window.Open(path / "package.eu07");
		clicked.Row("/recordlist", set);
		delayed(window.Records());
		auto const open{recordNamed(window.CurrentDocument(), "ev_open")};
		clicked.Row("/links", open);
		REQUIRE(ClickedWindow::Asked());
		CHECK(window.Records().Selected() == set);
		clicked.Button("###leave", "Cancel");
		clicked.Button("/recordlist", "Add an object");
		REQUIRE(ClickedWindow::Asked());
		CHECK_FALSE(window.Records().Adding());
		clicked.Button("###leave", "Drop the changes");
		CHECK(window.Records().Adding());
		clicked.Row("/recordlist", set);
		delayed(window.Records());
		clicked.Row("/links", open);
		clicked.Button("###leave", "Apply");
		CHECK(window.Records().Selected() == recordNamed(window.CurrentDocument(), "ev_open"));
		CHECK(taken());
		// the events, in their form and as text: ev_set is the second of them, ev_copy the last
		auto const event{[&window](std::string const &name) {
			auto const &events{window.CurrentDocument().Events().Events()};
			return static_cast<std::size_t>(std::ranges::find_if(events, [&name](package_tool::EventEntry const &entry) { return entry.statement.name == name; }) - events.begin());
		}};
		auto const pending{[&window]() { return window.Events().Pending(window.CurrentDocument()); }};
		auto const selected{[&window]() { return window.Events().Selected(); }};
		window.Open(path / "package.eu07");
		window.ShowEvents(true);
		answerQuestions(clicked, {.name = "Events",
		                          .list = "/eventlist",
		                          .first = event("ev_set"),
		                          .other = event("ev_copy"),
		                          .change = [&window, &delayed]() { delayed(window.Events().Form()); },
		                          .pending = pending,
		                          .selected = selected,
		                          .taken = taken});
		window.Open(path / "package.eu07");
		window.ShowEvents(true);
		answerQuestions(clicked, {.name = "Events",
		                          .list = "/eventlist",
		                          .first = event("ev_set"),
		                          .other = event("ev_copy"),
		                          .change = [&window]() { window.Events().SetText("event ev_set updatevalues 4 cell_a text 1 2 endevent"); },
		                          .pending = pending,
		                          .selected = selected,
		                          .taken = taken});
	}
}

TEST_CASE("leaving the values of a prefab or a template edited asks too, and a refused form stays open") {
	RecordsScratch folder{"leave_prefabs"};
	auto const path{writePrefabPackage(folder.path / "scenery", "node -1 0 (p1) memcell 0 0 0 (p2) 1 2 none endmemcell\n")};
	world_source::package package;
	REQUIRE(world_source::ReadPackage(path.string(), package).empty());
	package.runs[0].text = "include tpl/cell.inc cell_x hello end\ninclude tpl/cell.inc cell_y bye end\nevent ev_a multiple 0 none endevent\n";
	world_source_prefab::MakeDefinitions(&templateMade);
	REQUIRE(world_source::write(path.string(), package).empty());
	world_source_prefab::MakeDefinitions(nullptr);
	static_cast<void>(world_source_prefab::TakeCensus());
	ClickedWindow clicked;
	auto &window{clicked.window};
	window.Open(path / "package.eu07");
	window.ShowPrefabs(true);
	auto const taken{[&window]() { return window.CurrentDocument().Prefabs().Instances()[0].parameters[1] == "changed"; }};
	answerQuestions(clicked, {.name = "Prefabs",
	                          .list = "/instancelist",
	                          .first = 0,
	                          .other = 1,
	                          .change = [&window]() { window.Prefabs().SetValue(2, "changed"); },
	                          .pending = [&window]() { return window.Prefabs().Pending(); },
	                          .selected = [&window]() { return window.Prefabs().Selected(); },
	                          .taken = taken});

	// a value the directive can't hold: Apply is refused, and the form stays with it
	window.Open(path / "package.eu07");
	window.ShowPrefabs(true);
	clicked.Row("/instancelist", 0);
	window.Prefabs().SetValue(2, "two words");
	clicked.Row("/instancelist", 1);
	REQUIRE(ClickedWindow::Asked());
	clicked.Button("###leave", "Apply");
	CHECK(window.Prefabs().Selected() == 0);
	CHECK(window.Prefabs().Pending());
	CHECK(window.StatusIsError());

	// a template edited: only dropped or kept, as a new one is made with its own button
	window.Open(path / "package.eu07");
	window.ShowPrefabs(true);
	window.Prefabs().ShowDefinitions(true);
	window.Prefabs().SelectTemplate(window.CurrentDocument(), "tpl/cell.inc");
	REQUIRE(window.Prefabs().EditedBody() != nullptr);
	window.Prefabs().EditedBody()->parameters[0].name = "cell";
	CHECK(window.Prefabs().TemplateEdited());
	clicked.Frames();
	clicked.View("Objects");
	REQUIRE(ClickedWindow::Asked());
	clicked.Button("###leave", "Apply");
	CHECK(ClickedWindow::Asked());
	clicked.Button("###leave", "Cancel");
	CHECK(window.Prefabs().TemplateEdited());
	clicked.View("Objects");
	clicked.Button("###leave", "Drop the changes");
	CHECK(ClickedWindow::Part("/recordlist") != nullptr);
	CHECK_FALSE(window.CurrentDocument().Dirty());
	world_source_prefab::Forget();
}

TEST_CASE("a record deleted takes its statement whole, and leaves whole the comments on the line of the statement before it") {
	struct Case {
		std::string text;
		std::string left;
	};
	std::string const a{"event ev_a logvalues 0 cell_a endevent"};
	std::string const b{"event ev_b logvalues 0 cell_a endevent"};
	std::string const c{"event ev_c logvalues 0 cell_a endevent\n"};
	std::vector<Case> const cases{
	    // a comment over two lines glued to the end word before it
	    {a + "/* section\nheading */\n" + b + "\n" + c, a + "/* section\nheading */\n" + c},
	    // two comments on the line, and one of the statement's own
	    {a + " /* one */ // two\n// of b\n" + b + "\n" + c, a + " /* one */ // two\n" + c},
	    // a statement over several lines which starts on the line of the one before it, or at the start of the run
	    {a + " event ev_b\nlogvalues 0 cell_a\nendevent\n" + c, a + "\n" + c},
	    {"event ev_b\nlogvalues 0 cell_a\nendevent\n" + c, c}};
	for (auto const records : {false, true}) {
		for (auto const &[text, left] : cases) {
			CAPTURE(records);
			CAPTURE(text);
			RecordsScratch folder{"delete"};
			auto const path{writeRecordsPackage(folder.path, false)};
			world_source::package package;
			REQUIRE(world_source::ReadPackage(path.string(), package).empty());
			package.runs[0].text = text;
			REQUIRE(world_source::write(path.string(), package).empty());
			package_tool::Document document;
			REQUIRE(document.Open(path / "package.eu07") == "");
			if (records)
				REQUIRE(document.SaveNewest() == "");
			REQUIRE(document.DeleteRecord(recordNamed(document, "ev_b")) == "");
			REQUIRE(document.Save() == "");
			world_source::package read;
			REQUIRE(world_source::ReadPackage(path.string(), read).empty());
			// the same but for the blank lines
			auto const packed{[](std::string whole) {
				std::erase(whole, '\r');
				auto at{whole.find("\n\n")};
				while (at != std::string::npos) {
					whole.erase(at, 1);
					at = whole.find("\n\n");
				}
				if (whole.starts_with('\n'))
					whole.erase(0, 1);
				return whole;
			}};
			CHECK(packed(read.runs[0].text) == packed(left));
			CHECK(document.Records().Find("ev_c").has_value());
			CHECK_FALSE(document.Records().Find("ev_b").has_value());
		}
	}
}

TEST_CASE("a record named none has no name: nothing refers to it, and it is there twice without a warning") {
	RecordsScratch folder{"nameless"};
	auto const path{writeRecordsPackage(folder.path, false)};
	world_source::package package;
	REQUIRE(world_source::ReadPackage(path.string(), package).empty());
	package.runs[0].text = "node -1 0 none memcell 1 2 3 a 1 2 none endmemcell\nevent ev_a multiple 0 none endevent\ninclude some.inc none end\n";
	REQUIRE(world_source::write(path.string(), package).empty());
	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07") == "");
	auto const none{recordNamed(document, "")};
	REQUIRE(document.Records().Records()[none].record.type == world_source_events::memory_cell_tag);
	CHECK(document.Records().Referrers(none).empty());
	CHECK(document.OtherCallers(none).empty());
	std::vector<std::string> warnings;
	std::size_t added{0};
	auto const another{document.Records().Records()[none].record};
	REQUIRE(document.AddRecord(another, warnings, added) == "");
	CHECK(warnings == std::vector<std::string>{});
}

TEST_CASE("an origin or a scale deleted without its pair is told of, until the other one is deleted too") {
	for (auto const records : {false, true}) {
		CAPTURE(records);
		RecordsScratch folder{"pairs"};
		auto const path{writeRecordsPackage(folder.path, false)};
		world_source::package package;
		REQUIRE(world_source::ReadPackage(path.string(), package).empty());
		package.runs[0].text = "origin 1 2 3\nscale 2 2 2\nevent ev_a logvalues 0 cell_a endevent\nendscale\nendorigin\n";
		REQUIRE(world_source::write(path.string(), package).empty());
		package_tool::Document document;
		REQUIRE(document.Open(path / "package.eu07") == "");
		if (records)
			REQUIRE(document.SaveNewest() == "");
		package_tool::RecordView view;
		auto const deleteOne{[&view, &document](std::string_view const keyword) {
			auto const &all{document.Records().Records()};
			auto const found{std::ranges::find_if(all, [keyword](package_tool::RecordEntry const &entry) { return entry.source == 0 && package_tool::KeywordOf(entry.record) == keyword; })};
			REQUIRE(found != all.end());
			view.SelectRecord(document, static_cast<std::size_t>(found - all.begin()));
			auto const status{view.Delete(document)};
			REQUIRE(status.has_value());
			return status->error;
		}};
		CHECK(document.Records().PlacementsPaired(0));
		CHECK(deleteOne("endorigin"));
		CHECK_FALSE(deleteOne("origin"));
		CHECK(deleteOne("scale"));
		CHECK_FALSE(deleteOne("endscale"));
		CHECK_FALSE(deleteOne("logvalues"));
	}
}

TEST_CASE("another type chosen for a new record asks about what was written, and the same one changes nothing") {
	world_source_checks::Register();
	package_tool::RecordView view;
	view.SetType("event");
	view.BeginNew();
	auto const *const event{world_source_record::FindType(view.Edited().type)};
	REQUIRE(event != nullptr);
	auto const types{world_source_record::Types()};
	auto const other{std::ranges::find_if(types, [event](auto const *const type) { return type != event; })};
	REQUIRE(other != types.end());
	// nothing written yet: changed at once, and the new one has nothing written either
	view.ChooseType(**other);
	CHECK(view.Edited().type == (*other)->tag);
	CHECK_FALSE(view.Pending());
	view.ChooseType(*event);
	view.Edited().lead = "// mine\n";
	auto const written{view.Edited()};
	view.ChooseType(*event);
	CHECK(view.Edited() == written);
	view.ChooseType(**other);
	CHECK(view.Edited() == written);
	CHECK(view.Pending());
}

TEST_CASE("a definition is stored only as the game reads its records: the comments closed, the statements apart, one word for none") {
	world_source_checks::Register();
	RecordsScratch folder{"definitionchecks"};
	auto const scenery{folder.path / "scenery"};
	fs::create_directories(scenery);
	world_source_prefab::Definition definition;
	REQUIRE(world_source_prefab::MakeDefinition(twoEvents, nullptr, definition).empty());
	auto const original{world_source_prefab_records::MakeBody(definition)};
	REQUIRE(recordCount(original) == 2);
	auto const second{[](world_source_prefab_records::Body &body) -> Record & {
		auto const found{std::ranges::find_if(body.pieces.rbegin(), body.pieces.rend(), [](world_source_record::Piece const &piece) { return piece.record.has_value(); })};
		REQUIRE(found != body.pieces.rend());
		return *found->record;
	}};
	std::uint64_t name{0};
	// a comment without a line end, and none at all: both events are there, whatever is typed
	for (std::string const lead : {"// note", "", " /* a */", "\n// note"}) {
		CAPTURE(lead);
		auto body{original};
		second(body).lead = lead;
		REQUIRE(package_tool::StoreDefinition(scenery, body, name) == "");
		// stored as records (version 8), read back as the load reads them
		CHECK(recordCount(world_source_prefab_records::BodyOf(storedDefinition(scenery, name))) == 2);
	}
	auto const stored{std::distance(fs::directory_iterator{scenery / "source" / "prefabs"}, fs::directory_iterator{})};
	auto const refused{[&scenery, &name](world_source_prefab_records::Body const &body) { return false == package_tool::StoreDefinition(scenery, body, name).empty(); }};
	for (std::string const lead : {"note", "/* open"}) {
		CAPTURE(lead);
		auto body{original};
		second(body).lead = lead;
		CHECK(refused(body));
	}
	for (std::string const word : {"", "two words", "a;b", "end", "a//b"}) {
		CAPTURE(word);
		auto body{original};
		body.parameters.front().fallback = word;
		CHECK(refused(body));
	}
	auto faulty{original};
	second(faulty).values.clear();
	CHECK(refused(faulty));
	auto past{original};
	past.parameters.push_back({world_source_prefab::parameter_limit + 1, {}, world_source_prefab::ParameterType::any, std::nullopt});
	CHECK(refused(past));
	CHECK(std::distance(fs::directory_iterator{scenery / "source" / "prefabs"}, fs::directory_iterator{}) == stored);
	static_cast<void>(world_source_record::TakeCensus());
}

TEST_CASE("the very template named is opened and pointed away, not one whose name holds it, and an edited one isn't dropped") {
	world_source_checks::Register();
	RecordsScratch folder{"definitionview"};
	auto const scenery{folder.path / "scenery"};
	auto const path{writeTemplatesPackage(scenery, {{"a/cell.inc", twoEvents}, {"cell.inc", "event (p1)_c logvalues 0 (p1) endevent\n"}},
	                                      "include a/cell.inc x end\ninclude cell.inc y end\ninclude cell.inc z end\n")};
	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07") == "");
	package_tool::PrefabView view;
	view.SelectTemplate(document, "cell.inc");
	auto *const edited{view.EditedBody()};
	REQUIRE(edited != nullptr);
	CHECK(recordCount(*edited) == 1);
	CHECK_FALSE(view.TemplateEdited());
	edited->parameters.front().name = "cell";
	CHECK(view.TemplateEdited());
	// an instance selected leaves the definition as edited
	view.Select(document, "a/cell.inc");
	CHECK(view.TemplateEdited());
	auto const saved{view.SaveDefinition(document)};
	REQUIRE(saved.has_value());
	CHECK_FALSE(saved->error);
	CHECK_FALSE(view.TemplateEdited());
	// edited again, it isn't what would be pointed to
	auto *const again{view.EditedBody()};
	REQUIRE(again != nullptr);
	again->parameters.front().name = "other";
	auto const other{view.Repoint(document)};
	REQUIRE(other.has_value());
	CHECK(other->error);
	again->parameters.front().name = "cell";
	auto const pointed{view.Repoint(document)};
	REQUIRE(pointed.has_value());
	CHECK_FALSE(pointed->error);
	auto const &instances{document.Prefabs().Instances()};
	REQUIRE(instances.size() == 3);
	CHECK(instances[0].file == "a/cell.inc");
	CHECK(instances[1].file == "cell-2.inc");
	CHECK(instances[1].parameters == std::vector<std::string>{"y"});
	CHECK(instances[2].file == instances[1].file);
	CHECK(instances[2].parameters == std::vector<std::string>{"z"});
	// none is left with it: pressed again it does nothing, to the other template neither
	CHECK(view.EditedBody() == nullptr);
	auto const none{view.Repoint(document)};
	REQUIRE(none.has_value());
	CHECK(none->error);
	CHECK(document.Prefabs().Instances()[0].file == "a/cell.inc");
	static_cast<void>(world_source_record::TakeCensus());
	world_source_prefab::Forget();
}

TEST_CASE("a Polish letter typed into a definition is written as its package has its letters") {
	world_source_checks::Register();
	std::string const typed{"\xC5\xBC" "aba"}; // z with a dot above, in UTF-8
	struct Case {
		std::string bytes;
		std::string run;
		std::string written;
	};
	std::string const plain{"event (p1)_a logvalues 0 cell endevent\n"};
	for (auto const &[bytes, run, written] : {Case{"// \xB9\n" + plain, "include cell.inc x end\n", "\xBF" "aba"}, Case{plain, "// \xB9\ninclude cell.inc x end\n", "\xBF" "aba"}, Case{"// \xC4\x85\n" + plain, "include cell.inc x end\n", typed}}) {
		CAPTURE(bytes);
		RecordsScratch folder{"definitionletters"};
		auto const scenery{folder.path / "scenery"};
		package_tool::Document document;
		REQUIRE(document.Open(writeTemplatesPackage(scenery, {{"cell.inc", bytes}}, run) / "package.eu07") == "");
		package_tool::PrefabView view;
		view.SelectTemplate(document, "cell.inc");
		auto *const edited{view.EditedBody()};
		REQUIRE(edited != nullptr);
		auto &body{*edited}; // NOSONAR: REQUIRE above ends the case where it is null
		body.parameters.front().fallback = typed;
		body.parameters.front().name = typed;
		auto const status{view.SaveDefinition(document)};
		REQUIRE(status.has_value());
		REQUIRE_FALSE(status->error);
		auto const prefabs{scenery / "source" / "prefabs"};
		auto found{0};
		for (auto const &entry : fs::directory_iterator{prefabs}) {
			auto const definition{storedDefinition(scenery, std::stoull(entry.path().stem().string(), nullptr, 16))};
			if (definition.declared.empty())
				continue;
			++found;
			CHECK(definition.declared.front().fallback == std::optional{written});
			// stored as records (version 8): the text of its records is that of the template
			CHECK(world_source_prefab_records::TextOf(definition) == bytes);
			auto shown{world_source_prefab_records::BodyOf(definition)};
			static_cast<void>(package_tool::ShowBody(shown));
			CHECK(shown.parameters.front().name == typed);
			CHECK(shown.parameters.front().fallback == std::optional{typed});
		}
		CHECK(found == 1);
		static_cast<void>(world_source_record::TakeCensus());
		world_source_prefab::Forget();
	}
}

TEST_CASE("a save in the newest format waits for the form, and an export for the save") {
	RecordsScratch folder{"newestform"};
	auto const scenery{folder.path / "scenery"};
	fs::create_directories(scenery / "source");
	auto const path{writeRecordsPackage(scenery / "source", false)};
	ClickedWindow clicked;
	auto &window{clicked.window};
	window.Open(path / "package.eu07");
	REQUIRE(window.CurrentDocument().Outdated());
	auto &view{window.Records()};
	view.Select(window.CurrentDocument(), "ev_set");
	view.Edited().values[fieldNamed(view.Edited(), "delay")] = world_source_record::RealValue(4.0);
	REQUIRE(view.Pending());
	window.SaveNewest(true);
	CHECK(window.StatusIsError());
	CHECK(view.Pending());
	CHECK(window.CurrentDocument().Outdated());
	// the same with the question about the format answered later: the answer of before isn't kept
	window.SaveNewest(false);
	CHECK(view.Pending());
	window.Export();
	CHECK(window.StatusIsError());
	auto document{window.CurrentDocument()};
	view.Reset();
	window.SaveNewest(true);
	CHECK_FALSE(window.StatusIsError());
	CHECK_FALSE(window.CurrentDocument().Outdated());

	// the export is no second package of the scenery
	window.Export();
	CHECK_FALSE(window.StatusIsError());
	std::string error;
	CHECK(world_source_patch::ScenarioPackages((scenery / "").generic_string(), "include sample/map.scm end\n", error).size() == 1);
	CHECK(error == "");
	auto const exported{package_tool::ExportFolder(path)};
	CHECK(exported == scenery / "exported" / "map.0a0b0c0d.eu07.scm");
	CHECK(fs::exists(exported / "package.eu07"));
	CHECK(package_tool::ExportFolder(folder.path / "alone.eu07") == folder.path / "alone.eu07.scm");
}

TEST_CASE("a prefab chosen in the list leaves the template edited, and a new template isn't used while it has later changes") {
	world_source_checks::Register();
	RecordsScratch folder{"templatekept"};
	auto const path{writeTemplatesPackage(folder.path / "scenery", {{"cell.inc", twoEvents}}, "include cell.inc x end\ninclude cell.inc y end\n")};
	ClickedWindow clicked;
	auto &window{clicked.window};
	window.Open(path / "package.eu07");
	window.ShowPrefabs(true);
	auto &view{window.Prefabs()};
	view.SelectTemplate(window.CurrentDocument(), "cell.inc");
	auto *const chosen{view.EditedBody()};
	REQUIRE(chosen != nullptr);
	chosen->parameters.front().name = "first";
	clicked.Row("/instancelist", 1);
	CHECK(view.Selected() == 1);
	CHECK(view.TemplateEdited());
	auto *const kept{view.EditedBody()};
	REQUIRE(kept != nullptr);
	CHECK(kept->parameters.front().name == "first");
	auto const saved{view.SaveDefinition(window.CurrentDocument())};
	REQUIRE(saved.has_value());
	REQUIRE_FALSE(saved->error);
	kept->parameters.front().name = "second";
	auto document{window.CurrentDocument()};
	auto const refused{view.Repoint(document)};
	REQUIRE(refused.has_value());
	CHECK(refused->error);
	auto const *const still{view.EditedBody()};
	REQUIRE(still != nullptr);
	CHECK(still->parameters.front().name == "second");
	CHECK_FALSE(document.Dirty());
	static_cast<void>(world_source_record::TakeCensus());
	world_source_prefab::Forget();
}

TEST_CASE("what is typed and not saved is kept beside the package when the program has to end") {
	RecordsScratch folder{"rescue"};
	auto const path{writeRecordsPackage(folder.path, false)};
	package_tool::Window window;
	window.Open(path / "package.eu07");
	auto const other{folder.path / "other" / "MaSzyna"};
	CHECK_FALSE(window.Rescue(other).has_value());
	auto &view{window.Records()};
	view.Select(window.CurrentDocument(), "ev_set");
	view.Edited().values[fieldNamed(view.Edited(), "delay")] = world_source_record::RealValue(4.5);
	auto const kept{window.Rescue(other)};
	REQUIRE(kept.has_value());
	CHECK(kept->parent_path() == folder.path);
	std::ifstream input{*kept, std::ios::binary};
	std::string const text{std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{}};
	CHECK(text.find("event ev_set updatevalues 4.5 cell_a") != std::string::npos);
	// another one keeps the first
	auto const second{window.Rescue(other)};
	REQUIRE(second.has_value());
	CHECK(second != kept);
	// a change taken by the document, not saved
	window.ShowRecords(false);
	window.Select(window.FindNode("run 0"));
	window.EditText("// typed\nevent ev_new multiple 0 none endevent\n");
	auto const third{window.Rescue(other)};
	REQUIRE(third.has_value());
	std::ifstream run{*third, std::ios::binary};
	std::string const written{std::istreambuf_iterator<char>{run}, std::istreambuf_iterator<char>{}};
	CHECK(written.find("event ev_new multiple 0 none endevent") != std::string::npos);
	CHECK_FALSE(fs::exists(other));
}

TEST_CASE("what is typed goes into the folder of the user's own where the one of the package is gone") {
	RecordsScratch folder{"rescuegone"};
	auto const path{writeRecordsPackage(folder.path / "map", false)};
	package_tool::Window window;
	window.Open(path / "package.eu07");
	window.ShowRecords(false);
	window.Select(window.FindNode("run 0"));
	window.EditText("// typed\nevent ev_new multiple 0 none endevent\n");
	fs::remove_all(folder.path / "map");
	CHECK_FALSE(window.Rescue({}).has_value());
	auto const other{folder.path / "other" / "MaSzyna"};
	auto const kept{window.Rescue(other)};
	REQUIRE(kept.has_value());
	CHECK(kept->parent_path() == other);
	std::ifstream input{*kept, std::ios::binary};
	std::string const text{std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{}};
	CHECK(text.find("event ev_new multiple 0 none endevent") != std::string::npos);
}
