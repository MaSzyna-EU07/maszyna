#include "stdafx.h"
#include "doctest.h"
#include "world_source_records.h"
#include "world/worldload.h"
#include "world/worldsourceevents.h"
#include "world/worldsourcerecord.h"
#include "world/worldsourcescenery.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <format>
#include <limits>
#include <span>
#include <string>
#include <string_view>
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
	auto const bytes{fields.Bytes()};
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
	std::vector<Value> values;
	for (auto const &field : world_source_record::FormOf(record)->fields)
		values.push_back(readValue(fields, field));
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
	points.numberSlots.push_back({1, world_source_record::Parameter{1}});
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
