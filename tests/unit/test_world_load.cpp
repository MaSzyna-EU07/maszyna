#include "stdafx.h"
#include "doctest.h"
#include "model/modelwords.h"
#include "world_source_records.h"
#include "world/worldload.h"
#include "utilities/Globals.h"
#include "utilities/parser.h"
#include "world/worldsourceevents.h"
#include "world/worldsourceprefab.h"
#include "world/worldsourceprefabrecords.h"
#include "world/worldsourcerecord.h"
#include "world/worldsourcescenario.h"
#include "world/worldsourcescenery.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <format>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

namespace {

using world_source_record::Field;
using world_source_record::FieldKind;
using world_source_record::Record;
using world_source_record::Scalar;
using world_source_record::Value;

// the bytes of the values of the record, as a region file holds them after its type, form and lead
std::string valuesOf(Record const &record) {
	world_source_binary::FieldWriter fields;
	world_source_record::Write(fields, record);
	auto const &bytes{fields.Bytes()};
	world_source_binary::FieldReader reader{bytes};
	static_cast<void>(reader.U32());
	static_cast<void>(reader.U32());
	static_cast<void>(reader.U32());
	static_cast<void>(reader.Text());
	return std::string{reader.Text()};
}

Value readValue(world_load::Fields &fields, Field const &field);

// a value of a group or a scalar field read through world_load::Fields, by the kind of its field, into the form of a Record's value
Scalar readScalar(world_load::Fields &fields, Field const &field) {
	switch (field.kind) {
	case FieldKind::real:
		return fields.Real();
	case FieldKind::integer:
	case FieldKind::choice:
		return fields.Integer();
	case FieldKind::flag:
		return std::int64_t{fields.Flag() ? 1 : 0};
	default:
		return std::string{fields.Text()};
	}
}

Value readValue(world_load::Fields &fields, Field const &field) {
	Value value{true, {}, {}, {}};
	if (field.optional && false == fields.Present())
		return world_source_record::AbsentValue();
	if (field.kind == FieldKind::vertices) {
		auto const components{std::max<std::size_t>(field.Group().size(), 1)};
		auto const points{fields.Vertices(components)};
		for (std::size_t number = 0; number < points * components; ++number)
			value.numbers.push_back(fields.Real());
		return value;
	}
	auto const count{field.list ? fields.Count() : 1};
	for (std::size_t item = 0; item < count; ++item) {
		if (field.kind != FieldKind::group) {
			value.items.push_back(readScalar(fields, field));
			continue;
		}
		auto &group{value.groups.emplace_back()};
		for (auto const &member : field.Group())
			group.push_back(readValue(fields, member));
	}
	return value;
}

// the values of the record read through world_load::Fields by the fields of its form
std::vector<Value> readAll(Record const &record, std::span<std::string const> const parameters = {}) {
	auto const bytes{valuesOf(record)};
	world_load::Fields fields{bytes, parameters};
	// a field of a newer layout than the record is written in isn't in its bytes
	world_source_binary::FieldWriter written;
	world_source_record::Write(written, record);
	auto const &head{written.Bytes()};
	world_source_binary::FieldReader reader{head};
	static_cast<void>(reader.U32());
	auto const layout{reader.U32()};
	std::vector<Value> values;
	for (auto const &field : world_source_record::FormOf(record)->fields)
		values.push_back(field.since > layout ? world_source_record::AbsentValue() : readValue(fields, field));
	CHECK_FALSE(fields.Failed());
	return values;
}

} // namespace

TEST_CASE("the fields of a record are read straight from its bytes, in the order of its form, the same as its record holds them") {
	using namespace world_source_scenery;
	for (auto const *statement : {"node 1000 0 Tree1 model 10.5 2 -3.25 45 Tree.t3d none lights 1 0.5 lightcolors ff0000 -1 angles 1 2 3 scale 2 2 2 notransition endmodel",
	                              "node -1 0 none model 0.1 0.2 0.3 0 drzewa/sosna.t3d #sosna endmodel"})
		CHECK(readAll(test::made(ModelType(), statement)) == test::made(ModelType(), statement).values);
	for (auto const *statement : {"origin 1.5 -2 3e2", "rotate 0 90.25 0", "scale 2 2 2", "endorigin", "group", "endgroup"})
		CHECK(readAll(test::made(PlacementType(), statement)) == test::made(PlacementType(), statement).values);
	auto const shape{"node -1 0 none triangles grass.dds 1 2 3 0 1 0 0.5 0.5 end 4 5 6 0 1 0 0.25 0.75 end 7 8 9 0 1 0 1 1 endtri"};
	CHECK(readAll(test::made(ShapeType(), shape)) == test::made(ShapeType(), shape).values);
	auto const event{"event Ev1 updatevalues 2.5 Cell1 Hello 1 2 endevent"};
	CHECK(readAll(test::made(world_source_events::EventType(), event)) == test::made(world_source_events::EventType(), event).values);
}

TEST_CASE("a slot of a prefab reads the word the instance gives it, a number as the parser reads that word") {
	using namespace world_source_scenery;
	auto record{test::made(ModelType(), "node 1000 0 Tree1 model 10.5 2 -3.25 45 tree.t3d none endmodel")};
	// x is (p1), the name tree_(p2)
	record.values[3].items.front() = world_source_record::Parameter{1};
	world_source_record::TextTemplate name;
	name.parts.emplace_back(std::string{"tree_"});
	name.parts.emplace_back(world_source_record::Parameter{2});
	record.values[2].items.front() = name;
	std::vector<std::string> const parameters{"7.25", "Oak"};
	auto const values{readAll(record, parameters)};
	CHECK(std::get<double>(values[3].items.front()) == 7.25);
	CHECK(std::get<std::string>(values[2].items.front()) == "tree_Oak");
	// a parameter the instance doesn't give reads as the template has it
	auto const without{readAll(record)};
	CHECK(std::get<std::string>(without[2].items.front()) == "tree_(p2)");
}

TEST_CASE("a slot among the numbers of a list of vertices reads the word of the instance in its place") {
	using namespace world_source_scenery;
	auto record{test::made(LinesType(), "node -1 0 none lines 255 0 0 2 1 2 3 4 5 6 endline")};
	auto &points{record.values.back()};
	points.numbers[1] = 0.;
	points.numberSlots.emplace_back(1, world_source_record::Parameter{1});
	std::vector<std::string> const parameters{"-8.5"};
	auto const values{readAll(record, parameters)};
	REQUIRE(values.back().numbers.size() == 6);
	CHECK(values.back().numbers[0] == 1.);
	CHECK(values.back().numbers[1] == -8.5);
	CHECK(values.back().numbers[5] == 6.);
}

TEST_CASE("a number read as a float is the float the parser reads of its word, also where the double is right between two floats") {
	// 1 + 2^-24 is right between the floats 1 and 1 + 2^-23: the nearest by the rule of the processor is 1, the word reads as that too
	for (auto const value : {0.1, 1. / 3., 1. + std::ldexp(1., -24), 16777217., -2.5e-8, 123456.789}) {
		float read{0.f};
		world_load::ReadNumber(world_source_record::Word(value), read);
		CHECK(world_load::FloatOf(value) == read);
	}
}

TEST_CASE("a word is lowered as the parser lowers it: its ascii letters alone") {
	CHECK(world_load::Lower("Tree_\xd3" "Ak.T3D") == "tree_\xd3" "ak.t3d");
}

namespace {

// the token of the text as the parser gives it, with the words of the parameters of an instance: in its case, and lowered
std::string parsedWord(std::string const &Text, std::vector<std::string> const &Parameters, bool const Lowering) {
	cParser parser{Text, cParser::buffer_TEXT, "", true, Parameters};
	return parser.getToken<std::string>(Lowering);
}

// the skin of a model record (its field after the model), read through world_load::Fields as the reader of the models reads it
std::string skinRead(Record const &record, std::span<std::string const> const parameters, bool const lowering) {
	auto const bytes{valuesOf(record)};
	world_load::Fields fields{bytes, parameters};
	auto const &form{*world_source_record::FormOf(record)};
	for (std::size_t field = 0; field < 8; ++field)
		static_cast<void>(readValue(fields, form.fields[field]));
	std::string skin{lowering ? fields.Lowered() : fields.Text()};
	CHECK_FALSE(fields.Failed());
	return skin;
}

} // namespace

TEST_CASE("a word with quotes and a parameter inside reads from its record as the text way reads it: the quotes out, the case kept") {
	using namespace world_source_scenery;
	// the board of a station: make:scripts/gablotka_nazwastacji_nowe?nazwa_stacji="(p1)", the name of the station given by the instance
	auto record{test::made(ModelType(), "node 1000 0 none model 0 0 0 0 gablotka.t3d none endmodel")};
	world_source_record::TextTemplate skin;
	skin.parts.emplace_back(std::string{"make:scripts/gablotka_nazwastacji_nowe?nazwa_stacji=\""});
	skin.parts.emplace_back(world_source_record::Parameter{1});
	skin.parts.emplace_back(std::string{"\""});
	record.values[8].items.front() = skin;
	std::string const text{"make:scripts/gablotka_nazwastacji_nowe?nazwa_stacji=\"(p1)\""};
	// a name in capitals, one with Polish letters (cp1250), none, one of two words (quoted in the directive), one with a quote of its own
	for (std::string const value : {"BARANOWICZE", "M\xb3yn\xf3w", "", "Nowa Wies", "Kale\"tnik"}) {
		CAPTURE(value);
		std::vector<std::string> const parameters{value};
		CHECK(skinRead(record, parameters, false) == parsedWord(text, parameters, false));
		CHECK(skinRead(record, parameters, true) == parsedWord(text, parameters, true));
	}
	CHECK(skinRead(record, std::vector<std::string>{"BARANOWICZE"}, false) == "make:scripts/gablotka_nazwastacji_nowe?nazwa_stacji=BARANOWICZE");
}

TEST_CASE("a word with quotes inside, as the record keeps it, reads as the text way reads it: the quotes out, what they hold in its case") {
	using namespace world_source_scenery;
	std::string const skin{R"(make:scripts/tablica_kierunek?kierunek_lewy="KALETNIK"&kierunek_prawy="Nowa Wies")"};
	auto const record{test::made(ModelType(), std::format("node 1000 0 none model 0 0 0 0 tablica.t3d {} endmodel", skin))};
	CHECK(skinRead(record, {}, false) == parsedWord(skin, {}, false));
	CHECK(skinRead(record, {}, false) == "make:scripts/tablica_kierunek?kierunek_lewy=KALETNIK&kierunek_prawy=Nowa Wies");
	CHECK(skinRead(record, {}, true) == parsedWord(skin, {}, true));
	// the parameters of an include directive, one quoted inside, as the parser reads them
	auto const include{test::made(world_source_scenario::IncludeType(), "include tpl/a.inc x a\"B c\"d end")};
	auto const bytes{valuesOf(include)};
	world_load::Fields fields{bytes};
	CHECK(fields.Lowered() == "tpl/a.inc");
	REQUIRE(fields.Count() == 2);
	CHECK(fields.Text() == "x");
	CHECK(fields.Text() == parsedWord("a\"B c\"d", {}, false));
	CHECK_FALSE(fields.Failed());
}

TEST_CASE("a package is read into the statements of its runs, each where the text of its region file has it") {
	test::scratch_folder const folder{"world_load_package"};
	test::written_region(folder, "origin 1 2 3\nnode -1 0 none model 0 0 0 0 a.t3d none endmodel\n// a note\nendorigin\n");
	world_load::PackageLoad load{folder.path("package")};
	REQUIRE(load.Failure().empty());
	REQUIRE(load.Regions().size() == 1);
	auto const &region{*load.Regions().front()};
	REQUIRE(region.runs.size() == 1);
	auto const &statements{region.runs.front().statements};
	REQUIRE(statements.size() >= 3);
	// the mark of the run on line 1, its text from line 2 on
	CHECK(statements.front()->Where().line == 2);
	CHECK(statements.front()->Where().file == "map/a.scm");
	CHECK(statements.back()->Where().line == 5);
	// with no reader (the unit tests have none), each record goes the text way
	CHECK(std::ranges::all_of(statements, [](auto const &statement) { return statement->Text(); }));
	CHECK(statements.front()->Where().Text() == std::format(R"(file "map/a.scm" in "{}/{}" (line 2))", folder.path("package"), region.file));
}

TEST_CASE("the names of the models the streaming makes later are known till the next load sets others") {
	world_load::StreamNames({"semafor_b", "semafor_a"});
	CHECK(world_load::Streamed("semafor_a"));
	CHECK(world_load::Streamed("semafor_b"));
	CHECK_FALSE(world_load::Streamed("semafor_c"));
	CHECK_FALSE(world_load::Streamed(""));
	world_load::StreamNames({});
	CHECK_FALSE(world_load::Streamed("semafor_a"));
}

namespace {

// a model of the name (none: of no name), or a statement which places those after it
class named_statement final : public world_load::Statement {
public:
	explicit named_statement(std::string Name, bool const Placing = false) : Statement{{}}, name{std::move(Name)}, placing{Placing} {}

	void Make(world_load::Context &) override { /* only what it tells of itself counts here */ }
	bool Shows() const override { return false == placing && (name.empty() || world_load::Streamed(name)); }
	bool Places() const override { return placing; }
	std::string_view ModelName() const override { return placing ? std::string_view{} : std::string_view{name}; }
	std::string const &Label() const { return name; }

private:
	std::string name;
	bool placing;
};

// a region of a run for each list of names; a name beginning with '*' places
std::unique_ptr<world_load::ReadRegion> regionOf(std::vector<std::vector<std::string>> const &runs) {
	auto region{std::make_unique<world_load::ReadRegion>()};
	for (auto const &names : runs) {
		auto &run{region->runs.emplace_back()};
		for (auto const &name : names)
			run.statements.push_back(std::make_unique<named_statement>(name, name.starts_with('*')));
	}
	return region;
}

} // namespace

TEST_CASE("a model left to the streaming which more refers to than the index knew is made at the start, with what places it") {
	world_load::StreamNames({"lampa_a", "lampa_b", "lampa_c", "gone"});
	std::vector<std::unique_ptr<world_load::ReadRegion>> regions;
	regions.push_back(regionOf({{"*origin", "lampa_a", "", "logic", "*endorigin"}, {"*rotate", "lampa_b", "lampa_c"}, {"*scale", "lampa_c"}}));
	regions.push_back(regionOf({{"*origin", "lampa_b", ""}}));

	auto const left{world_load::ModelsLeft(regions)};
	CHECK(left.names == std::set<std::string, std::less<>>{"lampa_a", "lampa_b", "lampa_c"});
	CHECK(left.repeated == std::set<std::string, std::less<>>{"lampa_b", "lampa_c"});

	std::vector<std::string> const referred{"lampa_a", "lampa_c"};
	world_load::KeepFromStreaming(referred);
	CHECK_FALSE(world_load::Streamed("lampa_a"));
	CHECK(world_load::Streamed("lampa_b"));
	CHECK_FALSE(world_load::Streamed("lampa_c"));
	// the streaming leaves out what the start made
	CHECK_FALSE(regions.front()->runs.front().statements[1]->Shows());

	std::string made;
	auto const begin{[&made]() { made += "| "; }};
	auto const make{[&made](world_load::Statement const &statement) { made += dynamic_cast<named_statement const &>(statement).Label() + ' '; }};
	for (auto const &region : regions)
		world_load::VisitStatements(
		    *region, [&referred](world_load::Statement const &statement) { return std::ranges::binary_search(referred, statement.ModelName(), std::less<>{}); }, begin, make);
	CHECK(made == "| *origin lampa_a *endorigin | *rotate lampa_c | *scale lampa_c ");
	static_cast<void>(world_load::TakeCensus());
	world_load::StreamNames({});
}

namespace test {
// the readers of the types for the unit tests (engine_stubs.cpp): none unless a test gives its own
extern world_load::Reader (*readerOf)(std::uint32_t);
} // namespace test

namespace {

// the values the reader of the memory cells of the test read, with the line of the template each is on
struct cells_read {
	std::mutex lock;
	std::vector<std::pair<std::vector<Value>, std::size_t>> cells;
};

cells_read &cellsRead() {
	static cells_read read;
	return read;
}

class kept_statement final : public world_load::Statement {
public:
	using Statement::Statement;
	void Make(world_load::Context &) override { /* the test looks at what was read, nothing is made */ }
};

// a reader of the memory cells which keeps the values of each, read by the fields of its form
std::unique_ptr<world_load::Statement> keepCell(std::uint32_t const Form, std::uint32_t, world_load::Fields &Values, world_load::Origin const &Where) {
	std::vector<Value> values;
	for (auto const &field : world_source_events::MemoryCellType().forms[Form].fields)
		values.push_back(readValue(Values, field));
	std::scoped_lock const lock{cellsRead().lock};
	cellsRead().cells.emplace_back(std::move(values), Where.templateLine);
	return std::make_unique<kept_statement>(Where);
}

// a reader of the models which takes those the game takes (readModel() of world/worldloadreaders.cpp)
std::unique_ptr<world_load::Statement> takeModel(std::uint32_t, std::uint32_t const Version, world_load::Fields &Values, world_load::Origin const &Where) {
	static_cast<void>(Values.Real());
	static_cast<void>(Values.Real());
	static_cast<void>(Values.Lowered());
	// the place and the turn
	for (auto number = 0; number < 4; ++number)
		static_cast<void>(Values.Real());
	model_words::record_values model;
	if (false == world_source_scenery::ReadModelSource(Values, Version, model))
		return nullptr;
	return std::make_unique<kept_statement>(Where);
}

world_load::Reader cellReader(std::uint32_t const Tag) {
	if (Tag == world_source_scenery::ModelType().tag)
		return &takeModel;
	if (Tag == world_source_scenario::IncludeType().tag)
		return &world_load::ReadIncludeRecord;
	return Tag == world_source_events::MemoryCellType().tag ? &keepCell : nullptr;
}

// the definitions the tests made, by the files of their templates as the directives name them
std::map<std::string, std::uint64_t, std::less<>> &definitionsMade() {
	static std::map<std::string, std::uint64_t, std::less<>> made;
	return made;
}

std::optional<std::uint64_t> definitionMade(std::string const &file) {
	auto const found{definitionsMade().find(file)};
	return found != definitionsMade().end() ? std::optional{found->second} : std::nullopt;
}

// the template on the disk of the scenery folder, and its definition of records in the store, the templates it includes made before
void storeDefinition(test::scratch_folder const &Folder, std::string const &File, std::string const &Template,
                     std::vector<world_source_prefab::Declaration> const &Declared = {}) {
	world_source_checks::Register();
	static_cast<void>(Folder.write("scenery/" + File, Template));
	world_source_prefab::Definition definition;
	REQUIRE(world_source_prefab::MakeDefinition(Template, &definitionMade, definition).empty());
	REQUIRE(world_source_prefab_records::ToRecords(definition));
	if (false == Declared.empty())
		definition.declared = Declared;
	static_cast<void>(world_source_prefab_records::TakeTemplateCensus());
	static_cast<void>(world_source_record::TakeCensus());
	auto const name{world_source_prefab::Name(definition)};
	auto const store{world_source_prefab::StoreName(Folder.path("scenery/"), name)};
	static_cast<void>(Folder.write(store.substr(Folder.path().size()), world_source_prefab::Pack(definition)));
	definitionsMade()[File] = name;
}

// a scenery folder with the template tpl/cell.inc on its disk, its definition of records in the store, and a package of a run with an
// instance of it: the folder of the package
std::string writeInstancePackage(test::scratch_folder const &Folder, std::string const &Template, std::string const &Run,
                                 std::vector<world_source_prefab::Declaration> const &Declared = {}, std::string const &File = "tpl/cell.inc") {
	storeDefinition(Folder, File, Template, Declared);
	world_source::package package;
	package.file = "map/a.scm";
	package.stands_for = "include map/a.scm end";
	package.runs.emplace_back(0, Run, false, "map/a.scm");
	package.binary = true;
	world_source_prefab::MakeDefinitions(&definitionMade);
	world_source_record::MakeRecords(true);
	auto const written{world_source::write(Folder.path("package"), package)};
	world_source_record::MakeRecords(false);
	world_source_prefab::MakeDefinitions(nullptr);
	static_cast<void>(world_source_prefab::TakeCensus());
	static_cast<void>(world_source_record::TakeCensus());
	REQUIRE(written.empty());
	return Folder.path("package");
}

// what Of gives of each statement of the run of the package, read with the reader of the memory cells, the scenery folder the scratch
// folder's
template <typename Of>
auto readStatements(test::scratch_folder const &Folder, std::string const &Package, Of const &of) {
	auto const scenery{Global.asCurrentSceneryPath};
	Global.asCurrentSceneryPath = Folder.path("scenery/");
	test::readerOf = &cellReader;
	world_load::ForgetTemplates();
	cellsRead().cells.clear();
	std::vector<std::invoke_result_t<Of const &, world_load::Statement const &>> read;
	{
		world_load::PackageLoad load{Package};
		CHECK(load.Failure().empty());
		for (auto const &region : load.Regions()) {
			for (auto const &run : region->runs) {
				for (auto const &statement : run.statements)
					read.push_back(of(*statement));
			}
		}
	}
	test::readerOf = nullptr;
	world_load::ForgetTemplates();
	Global.asCurrentSceneryPath = scenery;
	return read;
}

// whether each statement of the run of the package goes the text way
std::vector<bool> readInstances(test::scratch_folder const &Folder, std::string const &Package) {
	return readStatements(Folder, Package, [](world_load::Statement const &statement) { return statement.Text(); });
}

std::string const cellTemplate{"// a cell and its pair\nnode -1 0 (p1) memcell 0 0 0 (p2) 1 2 none endmemcell\n\nnode -1 0 (p1)_b memcell 0 0 0 text 1 2 none endmemcell\n"};

} // namespace

namespace {

// a reader of the models which keeps their names, and whether they were read only to be searched
std::atomic<bool> searchedOnly{true}; // NOSONAR(cpp:S5421) written by the threads which read the test's files

std::unique_ptr<world_load::Statement> nameModel(std::uint32_t, std::uint32_t, world_load::Fields &Values, world_load::Origin const &) {
	static_cast<void>(Values.Real());
	static_cast<void>(Values.Real());
	if (false == world_load::OnlySearching())
		searchedOnly = false;
	return std::make_unique<named_statement>(std::string{Values.Lowered()});
}

world_load::Reader modelReader(std::uint32_t const Tag) {
	return Tag == world_source_scenery::ModelType().tag ? &nameModel : nullptr;
}

} // namespace

TEST_CASE("a model of the surroundings the scenery refers to since the compile is found in its tile, which leaves it out then") {
	world_source_checks::Register();
	test::scratch_folder const records{"find_models"};
	test::written_region(records, "node -1 0 Lampa3 model 0 0 0 0 a.t3d none endmodel\nnode -1 0 drzewo model 1 0 0 0 a.t3d none endmodel\n");
	auto const folder{records.path("package")};
	std::string file;
	{
		world_load::PackageLoad load{folder};
		REQUIRE(load.Failure().empty());
		file = load.Regions().front()->file;
	}
	std::vector<std::pair<std::string, std::string>> const files{{folder, "surroundings/missing.eu07"}, {folder, file}};
	auto const lamp{[](std::string_view const name) { return name == "lampa3"; }};

	test::readerOf = &modelReader;
	searchedOnly = true;
	auto const found{world_load::FindModels(files, lamp)};
	auto const none{world_load::FindModels(files, [](std::string_view const name) { return name == "lampa4"; })};
	CHECK(searchedOnly);
	CHECK_FALSE(world_load::OnlySearching());
	test::readerOf = nullptr;
	CHECK(none.empty());
	REQUIRE(found.size() == 1);
	CHECK(found.front().file == 1);
	CHECK_FALSE(found.front().text);
	std::vector<std::string> made;
	world_load::VisitStatements(
	    *found.front().region, [&lamp](world_load::Statement const &statement) { return world_load::MakesModel(statement, lamp); }, []() { /* one run */ },
	    [&made](world_load::Statement const &statement) { made.emplace_back(statement.ModelName()); });
	CHECK(made == std::vector<std::string>{"lampa3"});

	auto const &statements{found.front().region->runs.front().statements};
	auto const leftOut{[&statements]() { return std::ranges::count_if(statements, [](auto const &statement) { return world_load::MadeAtStart(*statement); }); }};
	CHECK(leftOut() == 0);
	world_load::MakeAtStart({"lampa3"});
	CHECK(leftOut() == 1);
	// a new load
	world_load::StreamNames({});
	CHECK(leftOut() == 0);

	// with no reader the records go the text way: the name is found among the words
	auto const words{world_load::FindModels(files, lamp)};
	REQUIRE(words.size() == 1);
	CHECK(words.front().text);
	static_cast<void>(world_load::TakeCensus());
}

TEST_CASE("an instance of a prefab whose definition is of records is made of them, its parameters in their slots") {
	test::scratch_folder const folder{"world_load_instance"};
	auto const package{writeInstancePackage(folder, cellTemplate, "include tpl/cell.inc cell_x Hello end\n")};
	auto const text{readInstances(folder, package)};
	REQUIRE(text.size() == 1);
	CHECK_FALSE(text.front());
	auto const &cells{cellsRead().cells};
	REQUIRE(cells.size() == 2);
	// the values of the statements the parser reads of the template with the values of the instance put in
	CHECK(cells[0].first == test::made(world_source_events::MemoryCellType(), "node -1 0 cell_x memcell 0 0 0 Hello 1 2 none endmemcell").values);
	CHECK(cells[1].first == test::made(world_source_events::MemoryCellType(), "node -1 0 cell_x_b memcell 0 0 0 text 1 2 none endmemcell").values);
	// on the lines of the template
	CHECK(cells[0].second == 2);
	CHECK(cells[1].second == 4);
}

TEST_CASE("a model marked to be kept is made of its record as the others are, in a package and in the definition of a prefab") {
	test::scratch_folder const folder{"world_load_kept"};
	std::string const lamp{"node 300 0 none model 1 2 3 0 lampa.t3d none endmodel\n"};
	auto const package{writeInstancePackage(folder, "node 300 0 none model 0 0 0 (p1) grass.t3d (p2) endmodel\n", lamp + "include tpl/cell.inc 90 trawa end\n")};
	CHECK(readInstances(folder, package) == std::vector<bool>{false, false});

	// the mark put on the model of the prefab
	auto const name{definitionsMade().at("tpl/cell.inc")};
	auto const store{world_source_prefab::StoreName(folder.path("scenery/"), name)};
	std::string packed;
	world_source_prefab::Definition definition;
	REQUIRE(world_source::ReadBytes(store, packed));
	REQUIRE(world_source_prefab::Unpack(packed, name, definition).empty());
	auto body{world_source_prefab_records::BodyOf(definition)};
	auto const model{std::ranges::find_if(body.pieces, [](world_source_record::Piece const &piece) { return piece.record.has_value(); })};
	REQUIRE(model != body.pieces.end());
	world_source_scenery::Keep(*model->record);
	definition.body = world_source_prefab_records::PackBody(body);
	static_cast<void>(folder.write(store.substr(folder.path().size()), world_source_prefab::Pack(definition)));
	CHECK(readInstances(folder, package) == std::vector<bool>{false, false});

	// and on the model of the package
	world_source::package marked;
	REQUIRE(world_source::ReadPackage(package, marked).empty());
	marked.runs.front().kept = {lamp.substr(0, lamp.size() - 1)};
	world_source_prefab::MakeDefinitions(&definitionMade);
	world_source_record::MakeRecords(true);
	auto const failure{world_source::write(package, marked)};
	world_source_record::MakeRecords(false);
	world_source_prefab::MakeDefinitions(nullptr);
	static_cast<void>(world_source_prefab::TakeCensus());
	static_cast<void>(world_source_record::TakeCensus());
	REQUIRE(failure.empty());
	world_source::package kept;
	REQUIRE(world_source::ReadPackage(package, kept).empty());
	REQUIRE(kept.runs.front().kept.size() == 1);
	CHECK(readInstances(folder, package) == std::vector<bool>{false, false});
	world_source_prefab::Forget();
}

TEST_CASE("an instance of a prefab goes the text way where the parser reads another template, or a statement of it has no reader") {
	test::scratch_folder const folder{"world_load_instance_text"};
	auto const package{writeInstancePackage(folder, cellTemplate, "include tpl/cell.inc cell_x Hello end\n")};
	// the template on the disk changed since its definition was made
	static_cast<void>(folder.write("scenery/tpl/cell.inc", cellTemplate + "// changed\n"));
	CHECK(readInstances(folder, package) == std::vector<bool>{true});
	// a statement no reader takes
	static_cast<void>(folder.write("scenery/tpl/cell.inc", cellTemplate));
	auto const events{writeInstancePackage(folder, cellTemplate + "event (p1)_log logvalues 0 (p1) endevent\n", "include tpl/cell.inc cell_x Hello end\n")};
	CHECK(readInstances(folder, events) == std::vector<bool>{true});
}

TEST_CASE("a parameter an instance leaves out is the value its definition declares for none, as the text way puts it in") {
	test::scratch_folder const folder{"world_load_instance_declared"};
	std::vector<world_source_prefab::Declaration> const declared{{1, "name", world_source_prefab::ParameterType::name, std::nullopt},
	                                                            {2, "text", world_source_prefab::ParameterType::text, std::string{"Declared"}}};
	auto const package{writeInstancePackage(folder, cellTemplate, "include tpl/cell.inc cell_x end\n", declared)};
	auto const text{readInstances(folder, package)};
	REQUIRE(text.size() == 1);
	CHECK_FALSE(text.front());
	auto const &cells{cellsRead().cells};
	REQUIRE(cells.size() == 2);
	CHECK(cells[0].first == test::made(world_source_events::MemoryCellType(), "node -1 0 cell_x memcell 0 0 0 Declared 1 2 none endmemcell").values);
}

TEST_CASE("an instance of a classic tree goes the text way with treegenx.classic, which rewrites it there") {
	test::scratch_folder const folder{"world_load_instance_tree"};
	auto const package{writeInstancePackage(folder, cellTemplate, "include tree.inc cell_x Hello end\n", {}, "tree.inc")};
	CHECK(readInstances(folder, package) == std::vector<bool>{false});
	auto const classic{Global.treegenx_classic};
	Global.treegenx_classic = true;
	CHECK(readInstances(folder, package) == std::vector<bool>{true});
	Global.treegenx_classic = classic;
}

TEST_CASE("an include made into text keeps a parameter with a space as one word, quoted") {
	std::vector<std::string> const parameters{"none", "Baltyk Glowny", "a;b", R"(do="Wejherowo"&x)", "0"};
	CHECK(world_load::IncludeDirective("peronowe/tablica_kierunek.inc", parameters) ==
	      R"(include peronowe/tablica_kierunek.inc none "Baltyk Glowny" "a;b" do="Wejherowo"&x 0 end)");
	CHECK(world_load::IncludeDirective("sample/cells.scm", {}) == "include sample/cells.scm end");
}

TEST_CASE("an instance of a template named in capitals is compared lowered, as the parser lowers it: Tra/ is left out with loadtraction off") {
	test::scratch_folder const folder{"world_load_instance_capitals"};
	auto const package{writeInstancePackage(folder, cellTemplate, "include Tra/Wires.inc cell_x Hello end\n", {}, "Tra/Wires.inc")};
	auto const kinds{[](world_load::Statement const &statement) { return std::string{statement.Kind()}; }};
	CHECK(readStatements(folder, package, kinds) == std::vector<std::string>{"instance of a prefab"});
	auto const traction{Global.bLoadTraction};
	Global.bLoadTraction = false;
	CHECK(readStatements(folder, package, kinds) == std::vector<std::string>{"left out"});
	Global.bLoadTraction = traction;
}

namespace {

// the statement of the include directive made by its reader, the scenery folder the scratch folder's, with the reader of the memory
// cells; Refusal: why it goes the text way, where it does
std::unique_ptr<world_load::Statement> readInclude(test::scratch_folder const &Folder, std::string const &Directive, std::string &Refusal) {
	auto const scenery{Global.asCurrentSceneryPath};
	Global.asCurrentSceneryPath = Folder.path("scenery/");
	test::readerOf = &cellReader;
	world_load::ForgetTemplates();
	cellsRead().cells.clear();
	auto const bytes{valuesOf(test::made(world_source_scenario::IncludeType(), Directive))};
	world_load::Fields fields{bytes};
	auto made{world_load::ReadIncludeRecord(0, 1, fields, world_load::Origin{})};
	Refusal = fields.Refusal();
	test::readerOf = nullptr;
	world_load::ForgetTemplates();
	Global.asCurrentSceneryPath = scenery;
	return made;
}

// the file stored, as a compile in the binary form stores a file of the scenery which isn't on the disk
void storeFile(test::scratch_folder const &Folder, std::string const &Name, std::string const &Bytes) {
	world_source_checks::Register();
	world_source::write_counts counts;
	auto const scenery{Folder.path("scenery/")};
	auto const stored{world_source::StoredFileName(scenery, scenery + Name)};
	std::filesystem::create_directories(std::filesystem::path{stored}.parent_path());
	REQUIRE(world_source::StoreFile(stored, Name, Bytes, counts, world_source::StoredRecords::made).empty());
	static_cast<void>(world_source_record::TakeCensus());
}

} // namespace

TEST_CASE("an include of a file which isn't on the disk is made of the records of its stored file, its parameters in their slots") {
	test::scratch_folder const folder{"world_load_include"};
	storeFile(folder, "sample/cells.scm", "node -1 0 c1 memcell 0 0 0 t 1 2 none endmemcell\n");
	storeFile(folder, "sample/cell.inc", "node -1 0 (p1) memcell 0 0 0 (p2) 1 2 none endmemcell\n");
	std::string refusal;
	auto const plain{readInclude(folder, "include sample/cells.scm end", refusal)};
	REQUIRE(plain != nullptr);
	CHECK_FALSE(plain->Text());
	REQUIRE(cellsRead().cells.size() == 1);
	CHECK(cellsRead().cells[0].first == test::made(world_source_events::MemoryCellType(), "node -1 0 c1 memcell 0 0 0 t 1 2 none endmemcell").values);
	auto const templated{readInclude(folder, "include sample/cell.inc x Hello end", refusal)};
	REQUIRE(templated != nullptr);
	REQUIRE(cellsRead().cells.size() == 1);
	CHECK(cellsRead().cells[0].first == test::made(world_source_events::MemoryCellType(), "node -1 0 x memcell 0 0 0 Hello 1 2 none endmemcell").values);
}

TEST_CASE("an include goes the text way, with the reason, where its file is on the disk; the traction is left out with loadtraction off") {
	test::scratch_folder const folder{"world_load_include_text"};
	storeFile(folder, "sample/cells.scm", "node -1 0 c1 memcell 0 0 0 t 1 2 none endmemcell\n");
	static_cast<void>(folder.write("scenery/sample/cells.scm", "node -1 0 c1 memcell 0 0 0 t 1 2 none endmemcell\n"));
	std::string refusal;
	CHECK(readInclude(folder, "include sample/cells.scm end", refusal) == nullptr);
	CHECK(refusal == "its file is on the disk, as text");
	CHECK(readInclude(folder, "include sample/none.scm end", refusal) == nullptr);
	CHECK(refusal == "its stored file isn't there");
	auto const traction{Global.bLoadTraction};
	Global.bLoadTraction = false;
	auto const left{readInclude(folder, "include tr/wires.scm end", refusal)};
	Global.bLoadTraction = traction;
	REQUIRE(left != nullptr);
	CHECK(left->Kind() == "left out");
}

TEST_CASE("an include of a classic tree goes the text way with treegenx.classic, which rewrites it there") {
	test::scratch_folder const folder{"world_load_include_tree"};
	storeFile(folder, "tree.inc", "node -1 0 (p1) memcell 0 0 0 (p2) 1 2 none endmemcell\n");
	std::string refusal;
	CHECK(readInclude(folder, "include tree.inc x Hello end", refusal) != nullptr);
	auto const classic{Global.treegenx_classic};
	Global.treegenx_classic = true;
	CHECK(readInclude(folder, "include tree.inc x Hello end", refusal) == nullptr);
	Global.treegenx_classic = classic;
	CHECK(refusal == "a classic tree, which treegenx.classic rewrites");
}

TEST_CASE("an instance of a template which includes another is made of the records of both definitions") {
	test::scratch_folder const folder{"world_load_instance_nested"};
	definitionsMade().clear();
	storeDefinition(folder, "tpl/inner.inc", "node -1 0 (p1) memcell 0 0 0 inner 1 2 none endmemcell\n");
	auto const package{writeInstancePackage(folder, "include tpl/inner.inc (p1)_in end\nnode -1 0 (p1) memcell 0 0 0 outer 1 2 none endmemcell\n",
	                                         "include tpl/cell.inc x end\n")};
	CHECK(readInstances(folder, package) == std::vector<bool>{false});
	auto const &cells{cellsRead().cells};
	REQUIRE(cells.size() == 2);
	CHECK(cells[0].first == test::made(world_source_events::MemoryCellType(), "node -1 0 x_in memcell 0 0 0 inner 1 2 none endmemcell").values);
	CHECK(cells[1].first == test::made(world_source_events::MemoryCellType(), "node -1 0 x memcell 0 0 0 outer 1 2 none endmemcell").values);
}
