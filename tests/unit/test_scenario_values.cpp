#include "stdafx.h"
#include "doctest.h"
#include "world_source_records.h"
#include "simulation/scenariovalues.h"
#include "simulation/simulationtime.h"
#include "utilities/Globals.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "world/worldload.h"
#include "world/worldsourcescenario.h"

#include <array>
#include <cstdint>
#include <random>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

// the values of the statements of a scenario (simulation/scenariovalues.h) are the same whether the loader takes them from the text or
// from the fields of the record of the statement (world/worldload.h), and applied, they make the same state
namespace {

// the bytes of the values of the record, as a region file holds them after its type, form and lead
std::string valuesOf(world_source_record::Record const &Record) {
	world_source_binary::FieldWriter fields;
	world_source_record::Write(fields, Record);
	auto const &bytes{fields.Bytes()};
	world_source_binary::FieldReader reader{bytes};
	static_cast<void>(reader.U32());
	static_cast<void>(reader.U32());
	static_cast<void>(reader.U32());
	static_cast<void>(reader.Text());
	return std::string{reader.Text()};
}

// the values the reader of the type makes of the fields of the record of the statement; all of the fields are read
template <typename Read_> auto fromRecord(world_source_record::Type const &Type, std::string const &Statement, Read_ const &Read) {
	auto const bytes{valuesOf(test::made(Type, Statement))};
	world_load::Fields fields{bytes};
	auto values{Read(fields)};
	CHECK_FALSE(fields.Failed());
	return values;
}

// a parser of the statement, past its keyword (or the header of its node, Skipped words), as the loader hands it to the reader of the
// statement
struct statement_text {
	cParser parser;
	explicit statement_text(std::string const &Statement, unsigned const Skipped = 1) : parser{Statement, cParser::buffer_TEXT, "", false} { parser.getTokens(Skipped); }
};

// what the statements of the scenario set
struct scenario_state {
	float fogEnd{0.f};
	float overcast{0.f};
	std::string sky;
	int cameraLast{0};
	std::array<glm::dvec3, 10> cameras{};
	std::array<glm::vec3, 10> cameraAngles{};
	int hour{0};
	int minute{0};
	friend bool operator==(scenario_state const &, scenario_state const &) = default;

	static scenario_state now() {
		auto const &time{simulation::Time.data()};
		return {Global.fFogEnd, Global.Overcast, Global.asSky, Global.iCameraLast, Global.FreeCameraInit, Global.FreeCameraInitAngle, time.wHour, time.wMinute};
	}
	void restore() const {
		Global.fFogEnd = fogEnd;
		Global.Overcast = overcast;
		Global.asSky = sky;
		Global.iCameraLast = cameraLast;
		Global.FreeCameraInit = cameras;
		Global.FreeCameraInitAngle = cameraAngles;
		auto &time{simulation::Time.data()};
		time.wHour = static_cast<decltype(time.wHour)>(hour);
		time.wMinute = static_cast<decltype(time.wMinute)>(minute);
	}
};

// the state the Apply makes, its draws of Random() from a fresh engine of the same seed; the state before it is put back
template <typename Apply_> scenario_state applied(Apply_ const &Apply) {
	auto const before{scenario_state::now()};
	std::mt19937 engine{12345}; // NOSONAR: the draws of a test
	set_thread_random_engine(&engine);
	Apply();
	set_thread_random_engine(nullptr);
	auto const after{scenario_state::now()};
	before.restore();
	return after;
}

std::string nowhere() {
	return "nowhere";
}

} // namespace

TEST_CASE("atmo gives the same fog and overcast from its text and from its record") {
	using namespace scenario_values;
	for (std::string const statement : {"atmo 0 0 0 400 600 0.5 0.5 0.5 0.7 endatmo", "atmo 0 0 0 900 300 0.5 0.5 0.5 endatmo", "atmo 0 0 0 400 600 0 0 0 -1.5 endatmo",
	                                    "atmo 0 0 0 400 600 0 0 0 0.3 rain endatmo"}) {
		INFO(statement);
		statement_text text{statement};
		std::string where;
		auto const fromText{ReadAtmo(text.parser, where)};
		auto const record{fromRecord(world_source_scenario::AtmoType(), statement, [](world_load::Fields &fields) { return AtmoOf(fields); })};
		CHECK(fromText == record);
		CHECK(applied([&fromText] { ApplyAtmo(fromText, &nowhere); }) == applied([&record] { ApplyAtmo(record, &nowhere); }));
	}
	// a word which isn't a number stays as the parser gives it, for the message
	statement_text text{"atmo 0 0 0 400 600 0 0 0 ABC endatmo"};
	std::string where;
	auto const values{ReadAtmo(text.parser, where)};
	REQUIRE(values.overcast.has_value());
	CHECK(std::get<std::string>(*values.overcast) == "abc");
	CHECK_FALSE(where.empty());
}

TEST_CASE("camera gives the same place, turn and number from its text and from its record") {
	using namespace scenario_values;
	for (std::string const statement : {"camera 1 2 3 10 20 30 2 endcamera", "camera -5.5 2 300 0 90 0 endcamera", "camera 1 2 3 4 5 6 -1 endcamera"}) {
		INFO(statement);
		statement_text text{statement};
		auto const fromText{ReadCamera(text.parser)};
		auto const record{fromRecord(world_source_scenario::CameraType(), statement, [](world_load::Fields &fields) { return CameraOf(fields); })};
		CHECK(fromText == record);
		CHECK(applied([&fromText] { ApplyCamera(fromText); }) == applied([&record] { ApplyCamera(record); }));
	}
	// a camera without a number of its own is the next one
	statement_text unnumbered{"camera -5.5 2 300 0 90 0 endcamera"};
	CHECK(ReadCamera(unnumbered.parser).number == -1);
	// one which isn't closed ends with the file, with the values it has
	statement_text unclosed{"camera 1 2 3 4 5 6"};
	auto const values{ReadCamera(unclosed.parser)};
	CHECK(values.position == glm::dvec3{1.0, 2.0, 3.0});
	CHECK(values.angles == glm::dvec3{4.0, 5.0, 6.0});
	CHECK(values.number == -1);
}

TEST_CASE("sky, time and lua give the same values from their text and from their records") {
	using namespace scenario_values;
	{
		std::string const statement{"sky Cumulus.T3D endsky"};
		statement_text text{statement};
		auto const fromText{ReadSky(text.parser)};
		CHECK(fromText.model == "cumulus.t3d");
		auto const record{fromRecord(world_source_scenario::SkyType(), statement, [](world_load::Fields &fields) { return SkyOf(fields); })};
		CHECK(fromText == record);
		CHECK(applied([&fromText] { ApplySky(fromText); }) == applied([&record] { ApplySky(record); }));
	}
	for (std::string const statement : {"time 8:05 6:00 20:00 endtime", "time 23:59 endtime"}) {
		INFO(statement);
		statement_text text{statement};
		auto const fromText{ReadTime(text.parser)};
		auto const record{fromRecord(world_source_scenario::TimeType(), statement, [](world_load::Fields &fields) { return TimeOf(fields); })};
		CHECK(fromText == record);
		CHECK(applied([&fromText] { ApplyTime(fromText); }) == applied([&record] { ApplyTime(record); }));
	}
	{
		std::string const statement{"lua Scripts/Signals.lua"};
		statement_text text{statement};
		auto const fromText{ReadLua(text.parser)};
		// the file keeps its case
		CHECK(fromText.file == "Scripts/Signals.lua");
		CHECK(fromText == fromRecord(world_source_scenario::LuaType(), statement, [](world_load::Fields &fields) { return LuaOf(fields); }));
	}
	// the sections of old are read whole
	static_cast<void>(fromRecord(world_source_scenario::LightType(), "light 1 2 3 endlight", [](world_load::Fields &fields) {
		PassOldOf(fields);
		return 0;
	}));
}

TEST_CASE("a vehicle alone gives the same values from its text and from its record") {
	using namespace scenario_values;
	for (std::string const statement : {"node -1 0 V1 dynamic PKP/EU07 EU07-424 EU07-424 Tor2 5.5 Headdriver 40 0 enddynamic",
	                                    "node 500 10 v2 dynamic PKP/A b c tor -1 nobody 0 2 Wegiel enddynamic",
	                                    "node -1 0 none dynamic a b c tor 0 nobody 0.1 1 coal destination Krakow enddynamic"}) {
		INFO(statement);
		statement_text text{statement};
		PlacedVehicle fromText;
		text.parser.getTokens(3);
		text.parser >> fromText.node.rangeMax >> fromText.node.rangeMin >> fromText.node.name;
		static_cast<void>(text.parser.getToken<std::string>());
		auto ended{false};
		fromText.vehicle = ReadVehicle(text.parser, false, ended);
		if (false == ended && text.parser.getToken<std::string>() != "enddynamic")
			fromText.vehicle.destination = text.parser.getToken<std::string>();
		CHECK(fromText == fromRecord(world_source_scenario::VehicleType(), statement, [](world_load::Fields &fields) { return VehicleOf(fields); }));
	}
	// a count of the load with enddynamic in place of its type is no load
	statement_text text{"a b c tor 0 nobody 0 3 enddynamic", 0};
	auto ended{false};
	auto const unloaded{ReadVehicle(text.parser, false, ended)};
	CHECK(ended);
	CHECK(unloaded.loadCount == 0);
	CHECK(unloaded.loadType.empty());
}

TEST_CASE("a trainset gives the same header, vehicles and assignment from its text and from its record") {
	using namespace scenario_values;
	std::string const statement{"trainset Rozklad Tor1 10.5 60\n"
	                            "reversed\n"
	                            "node -1 0 EU07-1 dynamic PKP/EU07 EU07-424 EU07-424 0 Headdriver 3 0 enddynamic\n"
	                            "node -1 0 wagon dynamic PKP/A b c -1 nobody 3.B 2 Wegiel destination Krakow enddynamic\n"
	                            "node -1 0 last dynamic PKP/A b c 0.2 nobody -2 0 enddynamic\n"
	                            "assignment pl \"Jedz do Krakowa\" en \"Go\" endassignment\n"
	                            "endtrainset"};
	auto const record{fromRecord(world_source_scenario::TrainsetType(), statement, [](world_load::Fields &fields) { return TrainsetOf(fields); })};

	statement_text text{statement};
	auto &parser{text.parser};
	TrainsetRecord fromText;
	fromText.header = ReadTrainset(parser);
	auto token{parser.getToken<std::string>()};
	while (token != "endtrainset") {
		REQUIRE_FALSE(token.empty());
		if (token == "reversed") {
			fromText.reversed = true;
		}
		else if (token == "assignment") {
			fromText.assignment = ReadAssignment(parser);
		}
		else {
			auto &placed{fromText.vehicles.emplace_back()};
			parser.getTokens(3);
			parser >> placed.node.rangeMax >> placed.node.rangeMin >> placed.node.name;
			static_cast<void>(parser.getToken<std::string>());
			auto ended{false};
			placed.vehicle = ReadVehicle(parser, true, ended);
			if (false == ended && parser.getToken<std::string>() != "enddynamic") {
				// read by the loader once the vehicle is made: the word ahead of it, then the destination, then on to enddynamic
				placed.vehicle.destination = parser.getToken<std::string>();
				CHECK(parser.getToken<std::string>() == "enddynamic");
			}
		}
		token = parser.getToken<std::string>();
	}
	// each vehicle on its line, from that of the trainset
	fromText.lines = {2, 3, 4};
	CHECK(fromText == record);
	REQUIRE(record.vehicles.size() == 3);
	CHECK(record.reversed);
	CHECK(record.vehicles[1].vehicle.parameters == "b");
	CHECK(record.vehicles[1].vehicle.destination == "krakow");
	CHECK(record.vehicles[2].vehicle.coupling == -2);
	REQUIRE(record.assignment.has_value());
	REQUIRE(record.assignment->texts.size() == 2);
	// the assignment keeps its letters
	CHECK(record.assignment->texts[0].second == "Jedz do Krakowa");
}

TEST_CASE("a config block gives the parser of eu07.ini the same words from its text and from its record") {
	// the values quoted in the block: one with a space, one with ';' and one with '//', which unquoted the parser would split, end or take
	// for a comment
	std::string const statement{R"(config sound.hrtf.profile "Default HRTF" sound.resampler "Cubic;x" sound.openal.renderer "OpenAL//Soft" endconfig)"};
	// the words global_settings::ConfigParse() reads of the block, to its end word
	std::vector<std::string> fromText;
	statement_text text{statement};
	for (auto word{text.parser.getToken<std::string>(false)}; false == word.empty() && word != "endconfig"; word = text.parser.getToken<std::string>(false))
		fromText.push_back(word);
	CHECK(fromText == std::vector<std::string>{"sound.hrtf.profile", "Default HRTF", "sound.resampler", "Cubic;x", "sound.openal.renderer", "OpenAL//Soft"});
	// the settings as world_load::ReadConfigRecord() reads them from the fields of the record, and the words
	// global_settings::ConfigParseScenery() gives the same parser of them
	auto const settings{fromRecord(world_source_scenario::ConfigType(), statement, [](world_load::Fields &fields) {
		std::vector<config_setting> read;
		for (auto count{fields.Count()}; count > 0 && false == fields.Failed(); --count) {
			auto &setting{read.emplace_back()};
			setting.key = fields.Text();
			for (auto values{fields.Count()}; values > 0 && false == fields.Failed(); --values)
				setting.values.emplace_back(fields.Text());
		}
		return read;
	})};
	cParser parser{scenario_values::ConfigText(settings), cParser::buffer_TEXT};
	std::vector<std::string> fromRecordWords;
	for (auto word{parser.getToken<std::string>(false)}; false == word.empty(); word = parser.getToken<std::string>(false))
		fromRecordWords.push_back(word);
	CHECK(fromRecordWords == fromText);
}

TEST_CASE("a count of a scenario record past its bytes ends where the bytes do") {
	using namespace scenario_values;
	constexpr std::uint32_t counted{0xFFFFFFFF};
	{
		// time 8:05, then sunrise and sunset words counted past the end
		world_source_binary::FieldWriter writer;
		writer.U8(0);
		writer.U64(8);
		writer.U8(0);
		writer.U64(5);
		writer.U32(counted);
		auto const &bytes{writer.Bytes()};
		world_load::Fields fields{bytes};
		auto const values{TimeOf(fields)};
		CHECK(fields.Failed());
		CHECK(values.hour == 8);
	}
	{
		world_source_binary::FieldWriter writer;
		writer.U32(counted);
		auto const &bytes{writer.Bytes()};
		world_load::Fields fields{bytes};
		PassOldOf(fields);
		CHECK(fields.Failed());
	}
	{
		// a trainset's header, then its vehicles counted past the end
		world_source_binary::FieldWriter writer;
		for (std::string_view const word : {"train", "t1"}) {
			writer.U8(0);
			writer.Text(word);
		}
		for (auto number{0}; number < 2; ++number) {
			writer.U8(0); // a number: its digits and exponent as varints of 0
			writer.U8(0);
			writer.U8(0);
		}
		writer.U8(0); // not reversed
		writer.U8(0);
		writer.U8(0); // no lead
		writer.U32(counted);
		auto const &bytes{writer.Bytes()};
		world_load::Fields fields{bytes};
		auto const record{TrainsetOf(fields)};
		CHECK(fields.Failed());
		CHECK(record.vehicles.size() <= 1);
	}
}
