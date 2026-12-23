#include "stdafx.h"
#include "doctest.h"
#include "utilities/parser.h"
#include "world/worldsourcebinary.h"
#include "world/worldsourcechecks.h"
#include "world/worldsourcerecord.h"
#include "world/worldsourcesignal.h"

#include <string>
#include <string_view>
#include <vector>

// a signal of a scenery as a statement and as a record of the source packages (world/worldsourcesignal.h)

namespace {

using world_source_signal::PlacedSignal;
using world_source_signal::SignalType;

std::string make(std::string_view const Statement, world_source_record::Record &Record) {
	world_source_checks::Register();
	return world_source_record::Make(SignalType(), Statement, "", Record);
}

// the statement as a record, written and read back, gives itself again
void checkRoundTrip(std::string const &Statement) {
	INFO(Statement);
	world_source_record::Record record;
	auto const fault{make(Statement, record)};
	INFO(fault);
	REQUIRE(fault.empty());
	CHECK(world_source_record::Check(record).empty());
	CHECK(world_source_record::Statement(record) == Statement);
	world_source_binary::FieldWriter fields;
	world_source_record::Write(fields, record);
	world_source_binary::FieldReader reader{fields.Bytes()};
	world_source_record::Record read;
	REQUIRE(world_source_record::Read(reader, read).empty());
	CHECK(reader.Done());
	CHECK(read == record);
}

// the words after the word signal, as the loader reads them
std::string load(std::string const &Words, PlacedSignal &Signal) {
	cParser parser{Words, cParser::buffer_TEXT};
	return world_source_signal::ReadSignal(parser, "a", Signal);
}

} // namespace

TEST_CASE("a signal becomes a record, which gives back its statement") {
	std::vector<std::string> const statements{
	    "node -1 0 A signal 10.5 0 -3 90 kind main endsignal",
	    "node -1 0 A signal 10.5 0 -3 90 kind main place entry lamps zpcpb stripes z traits shunting speeds 40 60 100 refersto B model lamps A model stripes As model lefttrack Aw24 endsignal",
	    "node -1 0 ToA signal 0 0 0 0 kind distant lamps zp distance 700 refersto A endsignal",
	    "node -1 0 A signal 0 0 0 0 kind main lamps zc tells ToA tells RepA model lamps A endsignal",
	    "node -1 0 A signal 0 0 0 0 kind main system pl.ie1 arms 2 speedplate 60 endsignal",
	    "node -1 0 1 signal 0 0 0 0 kind block lamps zcp aspect Sz cell SetVelocity 20 0 lights 0 0 0 0 2 aspect dark cell SetVelocity 0 19 aspect S1 lights 1 -1 endsignal"};
	for (auto const &statement : statements)
		checkRoundTrip(statement);
}

TEST_CASE("a record of the first layout of a signal, whose values mean something else, is refused") {
	world_source_record::Record record;
	REQUIRE(make("node -1 0 A signal 0 0 0 0 kind main traits shunting endsignal", record).empty());
	world_source_binary::FieldWriter fields;
	world_source_record::Write(fields, record);
	// the tag of the type, then its layout
	std::string bytes{fields.Bytes()};
	REQUIRE(bytes[4] == 2);
	bytes[4] = 1;
	world_source_binary::FieldReader reader{bytes};
	world_source_record::Record read;
	CHECK(world_source_record::Read(reader, read).find("older") != std::string::npos);
}

TEST_CASE("the reference to another signal is there only where the statement has it") {
	world_source_record::Record record;
	REQUIRE(make("node -1 0 A signal 0 0 0 0 kind main lamps zc endsignal", record).empty());
	CHECK(world_source_record::References(record).empty());
	REQUIRE(make("node -1 0 A signal 0 0 0 0 kind main lamps zc refersto B endsignal", record).empty());
	auto const references{world_source_record::References(record)};
	REQUIRE(references.size() == 1);
	CHECK(references.front().first == "signal");
	CHECK(references.front().second == "B");
}

TEST_CASE("the loader reads a signal, its properties in any order") {
	PlacedSignal signal;
	REQUIRE(load("1 2 3 45 refersto B Traits independent lefttrack speeds 40 60 tells ToA lamps ZPCPB kind main tells RepA speedplate 80 "
	             "aspect Sz cell SetVelocity 20 0 lights 0 0 0 0 2 aspect dark lights 0 endsignal",
	             signal)
	            .empty());
	CHECK(signal.position == glm::dvec3{1.0, 2.0, 3.0});
	CHECK(signal.heading == 45.0);
	CHECK(signal.system == "pl.ie1");
	auto const &definition{signal.definition};
	CHECK(definition.name == "a");
	CHECK(definition.refersTo == "b");
	CHECK(signal.tells == std::vector<std::string>{"toa", "repa"});
	CHECK(definition.distance == 500.0);
	CHECK(definition.head.kind == signalling::SignalKind::main);
	CHECK(definition.head.lamps == "zpcpb");
	CHECK(definition.head.leftTrackIndicator);
	CHECK_FALSE(definition.head.dependentOnNext);
	CHECK_FALSE(definition.head.entry);
	CHECK(definition.head.speedIndicators == std::vector<int>{40, 60});
	CHECK(definition.head.speedPlate == 80);
	REQUIRE(definition.overrides.size() == 2);
	CHECK(definition.overrides.at("Sz").cell == signalling::SignalCell{"SetVelocity", 20.0, 0.0});
	CHECK(definition.overrides.at("Sz").lights == std::vector<int>{0, 0, 0, 0, 2});
	CHECK_FALSE(definition.overrides.at("").cell.has_value());
}

TEST_CASE("a signal the loader can't read is refused, with its reason, and stays text") {
	std::vector<std::string> const faults{
	    "0 0 0 0 lamps zc endsignal", // no kind
	    "0 0 0 0 kind mast endsignal", // no such kind
	    "0 0 0 0 kind endsignal",
	    "0 0 0 kind main endsignal", // no heading
	    "0 0 0 0 kind main kind main endsignal",
	    "0 0 0 0 kind main arms 1.5 endsignal",
	    "0 0 0 0 kind main speeds endsignal",
	    "0 0 0 0 kind main speeds 3000000000 endsignal",
	    "0 0 0 0 kind main speedplate (p3) endsignal",
	    "0 0 0 0 kind main traits (p3) endsignal",
	    "0 0 0 0 kind main refersto endsignal",
	    "0 0 0 0 kind main place endsignal",
	    "0 0 0 0 kind main tells endsignal",
	    "0 0 0 0 kind main next B endsignal", // no such property
	    "0 0 0 0 kind main system xx endsignal",
	    "0 0 0 0 kind main aspect Sz endsignal",
	    "0 0 0 0 kind main model A endsignal", // which part of the signal it shows
	    "0 0 0 0 kind main model lamps endsignal",
	    "0 0 0 0 kind main aspect Sz cell SetVelocity 20 endsignal",
	    "0 0 0 0 kind main aspect Sz lights 1 aspect Sz lights 2 endsignal",
	    "0 0 0 0 kind main"};
	for (auto const &words : faults) {
		INFO(words);
		PlacedSignal signal;
		signal.heading = 7.0;
		CHECK_FALSE(load(words, signal).empty());
		// nothing of it is taken
		CHECK(signal.heading == 7.0);
		world_source_record::Record record;
		CHECK_FALSE(make("node -1 0 A signal " + words, record).empty());
	}
}

TEST_CASE("a signal tells whether it's an entry or an exit one") {
	PlacedSignal signal;
	REQUIRE(load("0 0 0 0 kind main place Entry endsignal", signal).empty());
	CHECK(signal.definition.head.entry);
	CHECK_FALSE(signal.definition.head.exit);
	REQUIRE(load("0 0 0 0 kind main place exit endsignal", signal).empty());
	CHECK_FALSE(signal.definition.head.entry);
	CHECK(signal.definition.head.exit);
	// a parameter left out where the template is placed
	REQUIRE(load("0 0 0 0 kind main place none endsignal", signal).empty());
	CHECK_FALSE(signal.definition.head.entry);
	CHECK_FALSE(signal.definition.head.exit);
	CHECK_FALSE(load("0 0 0 0 kind main place platform endsignal", signal).empty());
	// the number which stands for (p9) in the definition of a prefab
	checkRoundTrip("node -1 0 A signal 0 0 0 0 kind main place -987600009 lamps zc endsignal");
}

TEST_CASE("a signal of a template becomes a record with the numbers which stand for its parameters") {
	// the numbers the definitions of the prefabs put in place of (p2) to (p9) while the statement is read
	checkRoundTrip("node -1 0 A signal -987600002 -987600003 -987600004 -987600005 kind main arms -987600006 speeds -987600007 "
	               "speedplate -987600008 distance -987600009 refersto B endsignal");
	auto const &fields{SignalType().forms.front().fields};
	for (auto const &field : fields) {
		INFO(field.name);
		auto const words{field.kind == world_source_record::FieldKind::choice || field.kind == world_source_record::FieldKind::group};
		CHECK(field.slots != words);
	}
}

TEST_CASE("the loader stands past a signal it refuses") {
	cParser parser{"0 0 0 0 kind mast endsignal event", cParser::buffer_TEXT};
	PlacedSignal signal;
	CHECK_FALSE(world_source_signal::ReadSignal(parser, "a", signal).empty());
	CHECK(parser.getToken<std::string>() == "event");
}
