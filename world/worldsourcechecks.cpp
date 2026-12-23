/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldsourcechecks.h"

#include <memory>
#include <string>
#include <string_view>

#include "scene/scene.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "world/Event.h"
#include "world/RailProfileFile.h"
#include "world/TrackReading.h"
#include "world/TractionReading.h"
#include "world/MemCellReading.h"
#include "world/worldsourceevents.h"
#include "world/worldsourcetracks.h"
#include "world/worldsourcerecord.h"
#include "world/worldsourcescenario.h"

namespace world_source_checks {

namespace {

// the log of this thread quiet while a statement is read again: what it says was said when the statement was read first, at the load
class QuietLog {
public:
	QuietLog() { SetLogMuted(true); }
	~QuietLog() { SetLogMuted(false); }
	QuietLog(QuietLog const &) = delete;
	QuietLog &operator=(QuietLog const &) = delete;
};

// the keyword of the statement, read as the loop of the loader reads it (state_serializer::deserialize_continue())
void readKeyword(cParser &parser) {
	parser.getTokens();
	std::string keyword;
	parser >> keyword;
}

// an event as state_serializer::deserialize_event() reads it; the parser stands on endevent after it, which ends the statement
bool readEvent(cParser &parser) {
	QuietLog const quiet;
	readKeyword(parser);
	scene::scratch_data scratchpad;
	std::unique_ptr<basic_event> const event{make_event(parser, scratchpad)};
	if (event == nullptr)
		return false;
	event->deserialize(parser, scratchpad);
	if (parser.peek() != "endevent")
		return false;
	parser.getTokens();
	return parser.peek().empty();
}

// a memory cell as state_serializer::deserialize_node() and deserialize_memorycell() read it: the header as written, its four words,
// then the words of the cell as TMemCell::Load() reads them (ReadMemCellWords(); the cell itself isn't made: its file reaches into the
// whole of the simulation, which eu07-package and the unit tests don't link). a cell whose last word isn't endmemcell isn't one the
// loader reads to its end
bool readCell(cParser &parser) {
	QuietLog const quiet;
	readKeyword(parser);
	static_cast<void>(parser.headerText(4));
	scene::node_data nodedata;
	parser.getTokens(4);
	parser >> nodedata.range_max >> nodedata.range_min >> nodedata.name >> nodedata.type;
	if (nodedata.type != "memcell")
		return false;
	return ReadMemCellWords(parser).ended && parser.getToken<std::string>().empty();
}

// nothing left of the statement after what was read
bool atEnd(cParser &parser) {
	return parser.getToken<std::string>().empty();
}

// the parser past the end word, token by token as skip_until() reads them; false where it isn't there
bool skipPast(cParser &parser, std::string_view const end) {
	for (auto token{parser.getToken<std::string>()}; false == token.empty(); token = parser.getToken<std::string>()) {
		if (token == end)
			return true;
	}
	return false;
}

// the same, ending the statement
bool endsAt(cParser &parser, std::string_view const end) {
	return skipPast(parser, end) && atEnd(parser);
}

// the sections read up to their end word, the values of each taken as the loader takes them: config by global_settings::ConfigParse(),
// which reads each key and its values up to endconfig (a record gives back the same words in their order), light, description and test
// by skip_until()
template <std::string_view const &End> bool readSection(cParser &parser) {
	readKeyword(parser);
	return endsAt(parser, End);
}

constexpr std::string_view config_end{"endconfig"};
constexpr std::string_view light_end{"endlight"};
constexpr std::string_view description_end{"enddescription"};
constexpr std::string_view test_end{"endtest"};

// as state_serializer::deserialize_atmo() reads it: the colour of old, the range of the fog, its colour (read where the fog has an end,
// which it always has), and the overcast up to endatmo
bool readAtmo(cParser &parser) {
	readKeyword(parser);
	parser.getTokens(3);
	parser.getTokens(2);
	parser.getTokens(3);
	return endsAt(parser, "endatmo");
}

// as state_serializer::deserialize_time() and deserialize_sky() read them: the time or the model, then up to the end word
bool readTime(cParser &parser) {
	readKeyword(parser);
	static_cast<void>(parser.getToken<std::string>());
	return endsAt(parser, "endtime");
}

bool readSky(cParser &parser) {
	readKeyword(parser);
	parser.getTokens(1);
	return endsAt(parser, "endsky");
}

bool readFirstInit(cParser &parser) {
	readKeyword(parser);
	return atEnd(parser);
}

// as state_serializer::deserialize_endtrainset() reads it alone: the word, and nothing after it
bool readTrainsetEnd(cParser &parser) {
	readKeyword(parser);
	return atEnd(parser);
}

// as state_serializer::deserialize_lua() reads it: the file in its case
bool readLua(cParser &parser) {
	readKeyword(parser);
	parser.getTokens(1, false);
	std::string file;
	parser >> file;
	return false == file.empty() && atEnd(parser);
}

// as state_serializer::deserialize_camera() reads it: the values up to endcamera
bool readCamera(cParser &parser) {
	readKeyword(parser);
	return endsAt(parser, "endcamera");
}

// as the parser reads an include directive (cParser::handleIncludeIfPresent(), readParameters()): the file, then the parameters in their
// case up to the word end as written
bool readInclude(cParser &parser) {
	readKeyword(parser);
	if (parser.getToken<std::string>().empty())
		return false;
	for (auto parameter{parser.getToken<std::string>(false)}; false == parameter.empty(); parameter = parser.getToken<std::string>(false)) {
		if (parameter == "end")
			return atEnd(parser);
	}
	return false;
}

// a vehicle as state_serializer::deserialize_node() and deserialize_dynamic() read it, from its folder on, up to its enddynamic: alone
// its track and its speed, in a trainset its couplings; the load, and a destination after the word ahead of it. the vehicle itself isn't
// made: its track and its files aren't there to read the statement again, and the words are what the check compares
bool readVehicleWords(cParser &parser, bool const inTrainset) {
	static_cast<void>(parser.headerText(4));
	parser.getTokens(4);
	scene::node_data nodedata;
	parser >> nodedata.range_max >> nodedata.range_min >> nodedata.name >> nodedata.type;
	if (nodedata.type != "dynamic")
		return false;
	for (auto count = 0; count < 3; ++count)
		static_cast<void>(parser.getToken<std::string>());
	if (false == inTrainset)
		static_cast<void>(parser.getToken<std::string>());
	static_cast<void>(parser.getToken<double>(false));
	static_cast<void>(parser.getToken<std::string>());
	if (inTrainset)
		static_cast<void>(parser.getToken<std::string>());
	else
		static_cast<void>(parser.getToken<float>(false));
	auto const loadcount{parser.getToken<int>(false)};
	if (loadcount != 0 && parser.getToken<std::string>() == "enddynamic")
		return true;
	if (parser.getToken<std::string>() == "enddynamic")
		return true;
	static_cast<void>(parser.getToken<std::string>());
	for (auto token{parser.getToken<std::string>()}; false == token.empty(); token = parser.getToken<std::string>()) {
		if (token == "enddynamic")
			return true;
	}
	return false;
}

bool readVehicle(cParser &parser) {
	QuietLog const quiet;
	readKeyword(parser);
	return readVehicleWords(parser, false) && atEnd(parser);
}

// as state_serializer::deserialize_trainset() reads it and the loop of the loader the statements it holds: its header, reversed, its
// vehicles and its assignment (deserialize_assignment()), up to endtrainset
bool readTrainset(cParser &parser) {
	QuietLog const quiet;
	readKeyword(parser);
	parser.getTokens(4);
	std::string name;
	std::string track;
	double offset{0.};
	float velocity{0.f};
	parser >> name >> track >> offset >> velocity;
	for (auto token{parser.getToken<std::string>()}; false == token.empty(); token = parser.getToken<std::string>()) {
		if (token == "endtrainset")
			return atEnd(parser);
		auto const read{(token == "node" && readVehicleWords(parser, true)) || (token == "assignment" && skipPast(parser, "endassignment")) || token == "reversed"};
		if (false == read)
			return false;
	}
	return false;
}

// the header of a node as state_serializer::deserialize_node() reads it: the text of its four words, then the words; false where the
// node isn't of the type
bool readNodeHeader(cParser &parser, std::string_view const type) {
	readKeyword(parser);
	static_cast<void>(parser.headerText(4));
	scene::node_data nodedata;
	parser.getTokens(4);
	parser >> nodedata.range_max >> nodedata.range_min >> nodedata.name >> nodedata.type;
	return nodedata.type == type;
}

// a track as TTrack::Load() reads it, up to its endtrack
bool readTrack(cParser &parser) {
	QuietLog const quiet;
	if (false == readNodeHeader(parser, "track"))
		return false;
	track_reading::Statement statement;
	return track_reading::Read(parser, statement) && parser.getToken<std::string>().empty();
}

// a span of the catenary as TTraction::Load() reads it, up to its endtraction
bool readTraction(cParser &parser) {
	QuietLog const quiet;
	if (false == readNodeHeader(parser, "traction"))
		return false;
	traction_reading::Statement statement;
	return traction_reading::Read(parser, glm::dvec3{0.0}, statement) && parser.getToken<std::string>().empty();
}

// a power source as TTractionPowerSource::Load() reads it, up to its end
bool readPowerSource(cParser &parser) {
	QuietLog const quiet;
	if (false == readNodeHeader(parser, "tractionpowersource"))
		return false;
	traction_reading::PowerSource source;
	return traction_reading::ReadPowerSource(parser, source) && parser.getToken<std::string>().empty();
}

// a profile of the rails as TTrack::deserialize_profile() reads its text, to its end
bool readRailProfile(cParser &parser) {
	static_cast<void>(rail_profile::ReadText(parser));
	return true;
}

} // namespace

void Register() {
	world_source_record::SetChecker(world_source_events::event_tag, &readEvent);
	world_source_record::SetChecker(world_source_events::memory_cell_tag, &readCell);
	world_source_record::SetChecker(world_source_tracks::track_tag, &readTrack);
	world_source_record::SetChecker(world_source_tracks::traction_tag, &readTraction);
	world_source_record::SetChecker(world_source_tracks::power_source_tag, &readPowerSource);
	world_source_record::SetChecker(world_source_tracks::rail_profile_tag, &readRailProfile);
	using namespace world_source_scenario;
	world_source_record::SetChecker(config_tag, &readSection<config_end>);
	world_source_record::SetChecker(atmo_tag, &readAtmo);
	world_source_record::SetChecker(time_tag, &readTime);
	world_source_record::SetChecker(sky_tag, &readSky);
	world_source_record::SetChecker(first_init_tag, &readFirstInit);
	world_source_record::SetChecker(trainset_end_tag, &readTrainsetEnd);
	world_source_record::SetChecker(lua_tag, &readLua);
	world_source_record::SetChecker(camera_tag, &readCamera);
	world_source_record::SetChecker(light_tag, &readSection<light_end>);
	world_source_record::SetChecker(description_tag, &readSection<description_end>);
	world_source_record::SetChecker(test_tag, &readSection<test_end>);
	world_source_record::SetChecker(trainset_tag, &readTrainset);
	world_source_record::SetChecker(vehicle_tag, &readVehicle);
	world_source_record::SetChecker(include_tag, &readInclude);
}

} // namespace world_source_checks
