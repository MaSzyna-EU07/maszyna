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

#include <algorithm>
#include <array>
#include <format>
#include <initializer_list>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "model/modelwords.h"
#include "scene/nodewords.h"
#include "scene/scene.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "world/Event.h"
#include "world/RailProfileFile.h"
#include "world/NodeEntries.h"
#include "world/RoadPointReading.h"
#include "world/SweepReading.h"
#include "world/TrackReading.h"
#include "world/TractionReading.h"
#include "world/TrackPointDefinition.h"
#include "world/launcherwords.h"
#include "world/powerline_line.h"
#include "world/powerline_poleentry.h"
#include "world/MemCellReading.h"
#include "world/worldsourceevents.h"
#include "world/worldsourcetracks.h"
#include "world/worldsourcecatenary.h"
#include "world/worldsourcerecord.h"
#include "world/worldsourcescenario.h"
#include "world/worldsourcescenery.h"
#include "world/worldsourcesignal.h"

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
	auto token{parser.getToken<std::string>()};
	while (false == token.empty()) {
		if (token == end)
			return true;
		token = parser.getToken<std::string>();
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

// light, description and test with their words split at the white space alone, as their records keep them (Type::wholeWords): the
// same end as skip_until() finds, since a record of one has no word whose part between ';' is its end word
template <std::string_view const &End> bool readWholeSection(cParser &parser) {
	readKeyword(parser);
	for (auto token{parser.getToken<std::string>(true, "\n\r\t ")}; false == token.empty(); token = parser.getToken<std::string>(true, "\n\r\t ")) {
		if (token == End)
			return atEnd(parser);
	}
	return false;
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
	if (auto const loadcount{parser.getToken<int>(false)}; loadcount != 0 && parser.getToken<std::string>() == "enddynamic")
		return true;
	if (parser.getToken<std::string>() == "enddynamic")
		return true;
	static_cast<void>(parser.getToken<std::string>());
	auto token{parser.getToken<std::string>()};
	while (false == token.empty()) {
		if (token == "enddynamic")
			return true;
		token = parser.getToken<std::string>();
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
	auto token{parser.getToken<std::string>()};
	while (false == token.empty()) {
		if (token == "endtrainset")
			return atEnd(parser);
		if (auto const read{(token == "node" && readVehicleWords(parser, true)) || (token == "assignment" && skipPast(parser, "endassignment")) || token == "reversed"}; false == read)
			return false;
		token = parser.getToken<std::string>();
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

// a sweep as sweep_node::import_from() reads it, up to its endsweep
bool readSweep(cParser &parser) {
	QuietLog const quiet;
	if (false == readNodeHeader(parser, "sweep"))
		return false;
	sweep_reading::Statement statement;
	return sweep_reading::Read(parser, statement) && parser.getToken<std::string>().empty();
}

// a point of the train protection as TrackPoint::ImportFrom() reads it (ReadTrackPoint()), up to its endtrackpoint: false where the
// reading says the entry isn't closed, or its model
bool readTrackPoint(cParser &parser) {
	QuietLog const quiet;
	if (false == readNodeHeader(parser, "trackpoint"))
		return false;
	std::vector<std::string> problems;
	static_cast<void>(ReadTrackPoint(parser, problems));
	auto const unclosed{[](std::string const &problem) { return problem.find("isn't closed") != std::string::npos; }};
	return std::ranges::none_of(problems, unclosed) && parser.getToken<std::string>().empty();
}

// a road as the serializer reads it: its axis, then its entries up to its end word; false where the parser doesn't end there
bool readRoad(cParser &parser) {
	if (false == readNodeHeader(parser, "road"))
		return false;
	track_reading::Path axis;
	track_reading::ReadPath(parser, axis);
	static_cast<void>(node_entries::Read(parser, node_entries::RoadProperties, "endroad"));
	return parser.getToken<std::string>().empty();
}

// a junction as node_entries::Read() reads it after its centre, up to its end word: false where the parser doesn't end there
bool readJunction(cParser &parser) {
	if (false == readNodeHeader(parser, "junction"))
		return false;
	glm::dvec3 centre{0.0};
	parser.getTokens(3);
	parser >> centre.x >> centre.y >> centre.z;
	static_cast<void>(node_entries::Read(parser, node_entries::JunctionProperties, "endjunction"));
	return parser.getToken<std::string>().empty();
}

// a point of the roads as roadpoint_reading::Read() reads it, up to its end word: false where the parser doesn't end there
bool readRoadPoint(cParser &parser) {
	readKeyword(parser);
	static_cast<void>(parser.headerText(4));
	scene::node_data nodedata;
	parser.getTokens(4);
	parser >> nodedata.range_max >> nodedata.range_min >> nodedata.name >> nodedata.type;
	if (nodedata.type != "crossing" && nodedata.type != "spawn" && nodedata.type != "despawn" && nodedata.type != "crosswalk")
		return false;
	roadpoint_reading::Statement statement;
	roadpoint_reading::Read(parser, nodedata.type, nodedata.name, statement);
	return parser.getToken<std::string>().empty();
}

// a power line and a pole as powerline::ReadLine() and powerline::ReadPole() read them, up to their end word, a broken one too (the
// reader skips the rest of it): false where the parser doesn't end there
bool readPowerLine(cParser &parser) {
	if (false == readNodeHeader(parser, "powerline"))
		return false;
	powerline::LineDefinition line;
	std::string error;
	static_cast<void>(powerline::ReadLine(parser, glm::dvec3{0.0}, line, error));
	return parser.getToken<std::string>().empty();
}

bool readPowerPole(cParser &parser) {
	if (false == readNodeHeader(parser, "powerpole"))
		return false;
	powerline::PoleEntry pole;
	std::string error;
	static_cast<void>(powerline::ReadPole(parser, glm::dvec3{0.0}, pole, error));
	return parser.getToken<std::string>().empty();
}

// a profile of the rails as TTrack::deserialize_profile() reads its text, to its end
bool readRailProfile(cParser &parser) {
	static_cast<void>(rail_profile::ReadText(parser));
	return true;
}

// the header of a node as state_serializer::deserialize_node() reads it after its keyword: the text of its four words, then the words.
// false unless the type is one of the types given
bool readHeader(cParser &parser, scene::node_data &nodedata, std::initializer_list<std::string_view> const types) {
	readKeyword(parser);
	static_cast<void>(parser.headerText(4));
	parser.getTokens(4);
	parser >> nodedata.range_max >> nodedata.range_min >> nodedata.name >> nodedata.type;
	return std::ranges::find(types, std::string_view{nodedata.type}) != types.end();
}

// whether the parser ends where the statement ends
bool ended(cParser &parser) {
	return parser.getToken<std::string>().empty();
}

// the words of a node up to the end word, the loop of state_serializer::skip_until(); false if the text ends first
bool skipUntil(cParser &parser, std::string_view const end) {
	auto token{parser.getToken<std::string>()};
	while (false == token.empty() && token != end)
		token = parser.getToken<std::string>();
	return token == end;
}

// the options of a model instance as the check reads them: nothing is done with them
struct ModelOptions {
	glm::vec3 angles{};

	void Model(std::string const &, std::string const &) const { /* the model isn't loaded */ }
	void Light(int, std::string const &) const { /* nor its lights set */ }
	void LightColour(int, std::string const &) const { /* nor their colours */ }
	glm::vec3 &Angles() { return angles; }
	void Scale(glm::vec3 const &) const { /* nor the instance scaled */ }
	void NoTransition() const { /* nor its transition turned off */ }
};

// a model instance as state_serializer::deserialize_model() reads it, then the words TAnimModel::Load() reads (model_words::Read(),
// which Load() calls too)
bool readModel(cParser &parser) {
	QuietLog const quiet;
	if (scene::node_data nodedata; false == readHeader(parser, nodedata, {"model"}))
		return false;
	glm::dvec3 location;
	glm::vec3 rotation;
	parser.getTokens(4);
	parser >> location.x >> location.y >> location.z >> rotation.y;
	ModelOptions options;
	return model_words::Read(parser, options) && ended(parser);
}

// a node of triangles as scene::shape_node::import_from() reads it: its material, its texture and its vertices up to endtri
// (scene::node_words, which import_from() calls too)
bool readShape(cParser &parser) {
	QuietLog const quiet;
	if (scene::node_data nodedata; false == readHeader(parser, nodedata, {"triangles", "triangle_strip", "triangle_fan"}))
		return false;
	if (auto token{parser.getToken<std::string>()}; token == "material") {
		glm::vec4 colour;
		scene::node_words::ReadMaterial(parser, token, [&colour](std::string_view const word) {
			return word == "ambient:" || word == "diffuse:" || word == "specular:" ? &colour : nullptr;
		});
	}
	return scene::node_words::ReadVertices(parser, [](world_vertex const &) { /* the vertices are only read */ }) && ended(parser);
}

// a node of lines as scene::lines_node::import_from() reads it: its colour and width, then its points up to endline
// (scene::node_words, which import_from() calls too)
bool readLines(cParser &parser) {
	QuietLog const quiet;
	if (scene::node_data nodedata; false == readHeader(parser, nodedata, {"lines", "line_strip", "line_loop"}))
		return false;
	glm::vec4 colour;
	float width{0.f};
	scene::node_words::ReadLinesLook(parser, colour, width);
	return scene::node_words::ReadPoints(parser, [](world_vertex const &) { /* the points are only read */ }) && ended(parser);
}

// a sound as state_serializer::deserialize_sound() reads it: its place, its file as sound_source::deserialize() reads a single one
// (a block or a random set of files isn't checked), and the words up to endsound
bool readSound(cParser &parser) {
	QuietLog const quiet;
	if (scene::node_data nodedata; false == readHeader(parser, nodedata, {"sound"}))
		return false;
	glm::dvec3 location;
	parser.getTokens(3);
	parser >> location.x >> location.y >> location.z;
	constexpr auto breaks{"\n\r\t ,;"};
	auto const autoclear{parser.autoclear()};
	parser.getTokens(1, true, breaks);
	if (parser.peek() == "{")
		return false;
	parser.autoclear(false);
	auto const file{parser.getToken<std::string>(true, breaks)};
	parser.autoclear(autoclear);
	if (file == "[")
		return false;
	return skipUntil(parser, "endsound") && ended(parser);
}

// an event launcher as state_serializer::deserialize_eventlauncher() reads it, then the words TEventLauncher::Load() reads
// (launcher_words::Read(), which Load() calls too). the end after a traintriggered, which Load() leaves, the loop of the loader reads as a
// word of its own
bool readLauncher(cParser &parser) {
	QuietLog const quiet;
	if (scene::node_data nodedata; false == readHeader(parser, nodedata, {"eventlauncher"}))
		return false;
	glm::dvec3 location;
	parser.getTokens(3);
	parser >> location.x >> location.y >> location.z;
	auto const definition{launcher_words::Read(parser)};
	auto const rest{parser.getToken<std::string>()};
	return rest.empty() || (definition.trainTriggered && rest == "end" && ended(parser));
}

// a statement of a name or words up to its end word, as state_serializer::deserialize_isolated() and deserialize_terrain() read them
bool readIsolated(cParser &parser) {
	readKeyword(parser);
	return skipUntil(parser, "endisolated") && ended(parser);
}

bool readTerrain(cParser &parser) {
	readKeyword(parser);
	return skipUntil(parser, "endterrain") && ended(parser);
}

bool readArea(cParser &parser) {
	readKeyword(parser);
	return skipUntil(parser, "endarea") && ended(parser);
}

// a condition of the old builds: the loader reads each of its words as an unknown one, up to endcond
bool readCondition(cParser &parser) {
	readKeyword(parser);
	return skipUntil(parser, "endcond") && ended(parser);
}

// as state_serializer::deserialize_heightmapterrain() reads it: the words in their case up to the end word as written
bool readHeightmap(cParser &parser) {
	readKeyword(parser);
	for (auto token{parser.getToken<std::string>(false)}; false == token.empty(); token = parser.getToken<std::string>(false)) {
		if (token == "endheightmap_terrain")
			return ended(parser);
	}
	return false;
}

// origin, rotate and scale with their three numbers as state_serializer::deserialize_origin(), _rotate() and _scale() read them, and
// the words of the ends and the groups alone
bool readPlacement(cParser &parser) {
	parser.getTokens();
	std::string keyword;
	parser >> keyword;
	if (keyword == "origin") {
		glm::dvec3 offset;
		parser.getTokens(3);
		parser >> offset.x >> offset.y >> offset.z;
	}
	else if (keyword == "rotate" || keyword == "scale") {
		glm::vec3 values;
		parser.getTokens(3);
		parser >> values.x >> values.y >> values.z;
	}
	return ended(parser);
}

// an entry of the catenary as state_serializer::deserialize_node() reads its header and catenary_scene_node() its words, to its end word
// end<type> (in a file of the catenary, catenary_scene_load(), the same words are read as words). what the words make is the matter of
// the reader of the catenary, catenary::parse_suspensions(), which the type compares (world/worldsourcecatenary.cpp)
bool readCatenary(cParser &parser) {
	QuietLog const quiet;
	readKeyword(parser);
	static_cast<void>(parser.headerText(4));
	scene::node_data nodedata;
	parser.getTokens(4);
	parser >> nodedata.range_max >> nodedata.range_min >> nodedata.name >> nodedata.type;
	if (constexpr std::array<std::string_view, 7> types{"suspension", "chain", "gantry", "anchor", "earthing", "disconnector", "substation"};
	    std::ranges::find(types, std::string_view{nodedata.type}) == types.end())
		return false;
	auto const closing{std::format("end{}", nodedata.type)};
	for (auto token{parser.getToken<std::string>(false)}; false == token.empty(); token = parser.getToken<std::string>(false)) {
		if (world_source_record::Lowered(token) == closing)
			return parser.getToken<std::string>().empty();
	}
	return false;
}

// the default skin of the suspensions of the file, as catenary_scene_skin() reads it
bool readCatenarySkin(cParser &parser) {
	readKeyword(parser);
	return false == parser.getToken<std::string>(false).empty() && parser.getToken<std::string>().empty();
}

// the directive of a file of the catenary, as catenary_scene_load() reads it: the file, then the words up to endcatenary
bool readCatenaryFile(cParser &parser) {
	readKeyword(parser);
	if (auto const file{parser.getToken<std::string>(false)}; file.empty() || file == "endcatenary")
		return false;
	auto token{parser.getToken<std::string>()};
	while (false == token.empty()) {
		if (token == "endcatenary")
			return parser.getToken<std::string>().empty();
		token = parser.getToken<std::string>();
	}
	return false;
}

// a signal, by the function the loader reads it with (world/worldsourcesignal.h)
bool readSignal(cParser &parser) {
	QuietLog const quiet;
	if (false == readNodeHeader(parser, "signal"))
		return false;
	world_source_signal::PlacedSignal signal;
	return world_source_signal::ReadSignal(parser, "signal", signal).empty() && parser.getToken<std::string>().empty();
}

} // namespace

void Register() {
	world_source_record::SetChecker(world_source_events::event_tag, &readEvent);
	world_source_record::SetChecker(world_source_events::memory_cell_tag, &readCell);
	world_source_record::SetChecker(world_source_tracks::track_tag, &readTrack);
	world_source_record::SetChecker(world_source_tracks::traction_tag, &readTraction);
	world_source_record::SetChecker(world_source_tracks::power_source_tag, &readPowerSource);
	world_source_record::SetChecker(world_source_tracks::sweep_tag, &readSweep);
	world_source_record::SetChecker(world_source_tracks::track_point_tag, &readTrackPoint);
	world_source_record::SetChecker(world_source_tracks::road_tag, &readRoad);
	world_source_record::SetChecker(world_source_tracks::junction_tag, &readJunction);
	world_source_record::SetChecker(world_source_tracks::road_point_tag, &readRoadPoint);
	world_source_record::SetChecker(world_source_tracks::power_line_tag, &readPowerLine);
	world_source_record::SetChecker(world_source_tracks::power_pole_tag, &readPowerPole);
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
	world_source_record::SetChecker(light_tag, &readWholeSection<light_end>);
	world_source_record::SetChecker(description_tag, &readWholeSection<description_end>);
	world_source_record::SetChecker(test_tag, &readWholeSection<test_end>);
	world_source_record::SetChecker(trainset_tag, &readTrainset);
	world_source_record::SetChecker(vehicle_tag, &readVehicle);
	world_source_record::SetChecker(include_tag, &readInclude);
	world_source_record::SetChecker(world_source_scenery::model_tag, &readModel);
	world_source_record::SetChecker(world_source_scenery::shape_tag, &readShape);
	world_source_record::SetChecker(world_source_scenery::lines_tag, &readLines);
	world_source_record::SetChecker(world_source_scenery::sound_tag, &readSound);
	world_source_record::SetChecker(world_source_scenery::launcher_tag, &readLauncher);
	world_source_record::SetChecker(world_source_scenery::isolated_tag, &readIsolated);
	world_source_record::SetChecker(world_source_scenery::terrain_tag, &readTerrain);
	world_source_record::SetChecker(world_source_scenery::area_tag, &readArea);
	world_source_record::SetChecker(world_source_scenery::heightmap_tag, &readHeightmap);
	world_source_record::SetChecker(world_source_scenery::condition_tag, &readCondition);
	world_source_record::SetChecker(world_source_scenery::placement_tag, &readPlacement);
	world_source_record::SetChecker(world_source_catenary::catenary_tag, &readCatenary);
	world_source_record::SetChecker(world_source_catenary::catenary_skin_tag, &readCatenarySkin);
	world_source_record::SetChecker(world_source_catenary::catenary_file_tag, &readCatenaryFile);
	world_source_record::SetChecker(world_source_signal::signal_tag, &readSignal);
}

} // namespace world_source_checks
