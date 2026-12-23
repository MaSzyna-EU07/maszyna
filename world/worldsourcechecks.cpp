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

#include "model/modelwords.h"
#include "scene/nodewords.h"
#include "scene/scene.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "world/Event.h"
#include "world/launcherwords.h"
#include "world/RailProfileFile.h"
#include "world/TrackReading.h"
#include "world/TractionReading.h"
#include "world/MemCellReading.h"
#include "world/worldsourceevents.h"
#include "world/worldsourcetracks.h"
#include "world/worldsourcecatenary.h"
#include "world/worldsourcerecord.h"
#include "world/worldsourcescenery.h"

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
	scene::node_data nodedata;
	if (false == readHeader(parser, nodedata, {"model"}))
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
	scene::node_data nodedata;
	if (false == readHeader(parser, nodedata, {"triangles", "triangle_strip", "triangle_fan"}))
		return false;
	auto token{parser.getToken<std::string>()};
	if (token == "material") {
		glm::vec4 colour;
		scene::node_words::ReadMaterial(parser, token, [&colour](std::string const &word) {
			return word == "ambient:" || word == "diffuse:" || word == "specular:" ? &colour : nullptr;
		});
	}
	return scene::node_words::ReadVertices(parser, [](world_vertex const &) { /* the vertices are only read */ }) && ended(parser);
}

// a node of lines as scene::lines_node::import_from() reads it: its colour and width, then its points up to endline
// (scene::node_words, which import_from() calls too)
bool readLines(cParser &parser) {
	QuietLog const quiet;
	scene::node_data nodedata;
	if (false == readHeader(parser, nodedata, {"lines", "line_strip", "line_loop"}))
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
	scene::node_data nodedata;
	if (false == readHeader(parser, nodedata, {"sound"}))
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
	scene::node_data nodedata;
	if (false == readHeader(parser, nodedata, {"eventlauncher"}))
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
	constexpr std::array<std::string_view, 7> types{"suspension", "chain", "gantry", "anchor", "earthing", "disconnector", "substation"};
	if (std::ranges::find(types, std::string_view{nodedata.type}) == types.end())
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
	for (auto token{parser.getToken<std::string>()}; false == token.empty(); token = parser.getToken<std::string>()) {
		if (token == "endcatenary")
			return parser.getToken<std::string>().empty();
	}
	return false;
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
	world_source_record::SetChecker(world_source_scenery::model_tag, &readModel);
	world_source_record::SetChecker(world_source_scenery::shape_tag, &readShape);
	world_source_record::SetChecker(world_source_scenery::lines_tag, &readLines);
	world_source_record::SetChecker(world_source_scenery::sound_tag, &readSound);
	world_source_record::SetChecker(world_source_scenery::launcher_tag, &readLauncher);
	world_source_record::SetChecker(world_source_scenery::isolated_tag, &readIsolated);
	world_source_record::SetChecker(world_source_scenery::terrain_tag, &readTerrain);
	world_source_record::SetChecker(world_source_scenery::placement_tag, &readPlacement);
	world_source_record::SetChecker(world_source_tracks::track_tag, &readTrack);
	world_source_record::SetChecker(world_source_tracks::traction_tag, &readTraction);
	world_source_record::SetChecker(world_source_tracks::power_source_tag, &readPowerSource);
	world_source_record::SetChecker(world_source_tracks::rail_profile_tag, &readRailProfile);
	world_source_record::SetChecker(world_source_catenary::catenary_tag, &readCatenary);
	world_source_record::SetChecker(world_source_catenary::catenary_skin_tag, &readCatenarySkin);
	world_source_record::SetChecker(world_source_catenary::catenary_file_tag, &readCatenaryFile);
}

} // namespace world_source_checks
