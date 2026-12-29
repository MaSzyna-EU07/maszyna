/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the readers of the records of the types (world/worldload.h), one line each in readers(): with the game, not with the core, as what
// they make goes through the serializer

#include "stdafx.h"
#include "world/worldload.h"
#include "world/worldloadlogic.h"

#include "audio/sound.h"
#include "scene/nodewords.h"
#include "scene/scene.h"
#include "scene/scenenodegroups.h"
#include "simulation/simulationstateserializer.h"
#include "utilities/Globals.h"
#include "utilities/transparenthash.h"
#include "world/TractionTail.h"
#include "world/catenary_scene.h"
#include "world/worldloadscenario.h"
#include "world/worldloadtracks.h"
#include "world/worldsourcecatenary.h"
#include "world/worldsourceevents.h"
#include "world/worldsourcerecord.h"
#include "world/worldsourcescenario.h"
#include "world/worldsourcescenery.h"
#include "world/worldsourcetracks.h"
#include "model/MdlMngr.h"
#include "utilities/utilities.h"
#include "world/trees/treepool.h"

#include <algorithm>
#include <array>
#include <functional>
#include <format>
#include <condition_variable>
#include <deque>
#include <fstream>
#include <mutex>
#include <thread>
#include <unordered_set>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace world_load {

namespace {

// the placement of what follows (world_source_scenery::PlacementType()): origin, endorigin, rotate, scale, endscale, group, endgroup
class placement_statement final : public Statement {
public:
	placement_statement(Origin const &Where, std::uint32_t const Form, glm::dvec3 const &Values) : Statement{Where}, form{Form}, values{Values} {}

	void Make(Context &Load) override {
		auto const place{[this]() { return Where().Text(); }};
		switch (form) {
		case 0:
			Load.serializer.LoadOrigin(values, Load.scratchpad);
			break;
		case 1:
			Load.serializer.LoadEndOrigin(Load.scratchpad, place);
			break;
		case 2:
			Load.serializer.LoadRotate(glm::vec3{values}, Load.scratchpad);
			break;
		case 3:
			Load.serializer.LoadScale(glm::vec3{values}, Load.scratchpad, place);
			break;
		case 4:
			Load.serializer.LoadEndScale(Load.scratchpad, place);
			break;
		case 5:
			scene::Groups.create(true);
			break;
		default:
			scene::Groups.close();
			break;
		}
	}
	// the groups (forms 5 and 6) are of the logic alone
	bool Places() const override { return form < 5; }

private:
	std::uint32_t form{0};
	// the shift as doubles; the turn and the scale, which the text way reads as floats, as the floats they read as
	glm::dvec3 values{0.0};
};

std::unique_ptr<Statement> readPlacement(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form > 6)
		return nullptr;
	glm::dvec3 values{0.0};
	if (Form == 0) {
		auto const x{Values.Real()};
		auto const y{Values.Real()};
		auto const z{Values.Real()};
		values = {x, y, z};
	}
	else if (Form == 2 || Form == 3) {
		// read one after another: the order of the arguments of a constructor isn't that of their evaluation
		auto const x{Values.Float()};
		auto const y{Values.Float()};
		auto const z{Values.Float()};
		values = {x, y, z};
	}
	return std::make_unique<placement_statement>(Where, Form, values);
}

// where the statement is, for the log
std::function<std::string()> placeOf(Statement const &statement) {
	return [&statement]() { return statement.Where().Text(); };
}

// the data of the node of the head read, in the layer and the instance of the context, as deserialize_node() makes it
scene::node_data nodeOf(Context const &load, NodeHead const &head, std::string_view const type) {
	auto node{load.node};
	node.range_max = head.rangeMax;
	node.range_min = head.rangeMin;
	node.name = head.name;
	node.type = type;
	return node;
}

// a node of the tracks and the catenary: its head, and the values of its statement as the reader of the game reads them of the text
template <typename Values_> class node_statement : public Statement {
public:
	node_statement(Origin const &Where, NodeHead Head, Values_ Read) : Statement{Where}, m_head{std::move(Head)}, m_read{std::move(Read)} {}

	NodeHead const &head() const { return m_head; }
	Values_ const &read() const { return m_read; }

private:
	NodeHead m_head;
	Values_ m_read;
};

class track_statement final : public node_statement<track_reading::Statement> {
public:
	using node_statement::node_statement;
	void Make(Context &Load) override {
		static_cast<void>(Load.serializer.LoadTrack(read(), nodeOf(Load, head(), "track"), Load.scratchpad, placeOf(*this)));
	}
};

std::unique_ptr<Statement> readTrack(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1)
		return nullptr;
	auto head{ReadNodeHead(Values)};
	track_reading::Statement read;
	if (false == ReadTrack(Values, Form, read))
		return nullptr;
	// where the text way's parser is, for the log
	read.file = Where.package;
	read.line = static_cast<int>(Where.line);
	return std::make_unique<track_statement>(Where, std::move(head), std::move(read));
}

// the offset of the origin blocks the statement is in
glm::dvec3 originOf(Context const &Load) {
	auto const &offsets{Load.scratchpad.location.offset};
	return offsets.empty() ? glm::dvec3{0.0} : glm::dvec3{offsets.top()};
}

// a span, with the ends of its second messenger as written
struct traction_values {
	traction_reading::Statement statement;
	std::array<glm::dvec3, 2> rope2{};
};

class traction_statement final : public node_statement<traction_values> {
public:
	using node_statement::node_statement;
	void Make(Context &Load) override {
		// the ends of the second messenger in the origin, as the text way reads them
		auto const origin{originOf(Load)};
		auto statement{read().statement};
		for (std::size_t end = 0; end < statement.tail.rope2.size(); ++end) {
			if (statement.tail.rope2set[end])
				statement.tail.rope2[end] = traction_tail_detail::Rope2Point(read().rope2[end], origin);
		}
		static_cast<void>(Load.serializer.LoadTraction(statement, nodeOf(Load, head(), "traction"), Load.scratchpad, placeOf(*this)));
	}
};

std::unique_ptr<Statement> readTraction(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form != 0)
		return nullptr;
	auto head{ReadNodeHead(Values)};
	traction_values read;
	if (false == ReadTraction(Values, read.statement, read.rope2))
		return nullptr;
	return std::make_unique<traction_statement>(Where, std::move(head), std::move(read));
}

class power_statement final : public node_statement<traction_reading::PowerSource> {
public:
	using node_statement::node_statement;
	void Make(Context &Load) override {
		static_cast<void>(Load.serializer.LoadPowerSource(read(), nodeOf(Load, head(), "tractionpowersource"), Load.scratchpad, placeOf(*this)));
	}
};

std::unique_ptr<Statement> readPowerSource(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form != 0)
		return nullptr;
	auto head{ReadNodeHead(Values)};
	traction_reading::PowerSource read;
	if (false == ReadPowerSource(Values, read))
		return nullptr;
	return std::make_unique<power_statement>(Where, std::move(head), std::move(read));
}

class sweep_statement final : public node_statement<sweep_reading::Statement> {
public:
	using node_statement::node_statement;
	void Make(Context &Load) override {
		static_cast<void>(Load.serializer.LoadSweep(read(), nodeOf(Load, head(), "sweep"), Load.scratchpad, placeOf(*this)));
	}
};

std::unique_ptr<Statement> readSweep(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form != 0)
		return nullptr;
	auto head{ReadNodeHead(Values)};
	sweep_reading::Statement read;
	if (false == ReadSweep(Values, read))
		return nullptr;
	return std::make_unique<sweep_statement>(Where, std::move(head), std::move(read));
}

// a point, with what couldn't be read of it
struct point_values {
	TrackPointDefinition definition;
	std::vector<std::string> problems;
};

class point_statement final : public node_statement<point_values> {
public:
	using node_statement::node_statement;
	void Make(Context &Load) override {
		static_cast<void>(Load.serializer.LoadTrackPoint(read().definition, read().problems, nodeOf(Load, head(), "trackpoint"), Load.scratchpad, placeOf(*this)));
	}
};

std::unique_ptr<Statement> readTrackPoint(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form != 0)
		return nullptr;
	auto head{ReadNodeHead(Values)};
	point_values read;
	if (false == ReadTrackPoint(Values, read.definition, read.problems))
		return nullptr;
	return std::make_unique<point_statement>(Where, std::move(head), std::move(read));
}

// a road: its axis as written and its entries
struct road_values {
	track_reading::Path axis;
	std::vector<node_entries::Entry> entries;
};

class road_statement final : public node_statement<road_values> {
public:
	using node_statement::node_statement;
	void Make(Context &Load) override {
		static_cast<void>(Load.serializer.LoadRoad(read().axis, read().entries, nodeOf(Load, head(), "road"), Load.scratchpad, placeOf(*this)));
	}
};

std::unique_ptr<Statement> readRoad(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form != 0)
		return nullptr;
	auto head{ReadNodeHead(Values)};
	road_values read;
	if (false == ReadRoad(Values, read.axis, read.entries))
		return nullptr;
	return std::make_unique<road_statement>(Where, std::move(head), std::move(read));
}

// a junction: its centre as written and its entries
struct junction_values {
	glm::dvec3 centre{0.0};
	std::vector<node_entries::Entry> entries;
};

class junction_statement final : public node_statement<junction_values> {
public:
	using node_statement::node_statement;
	void Make(Context &Load) override {
		static_cast<void>(Load.serializer.LoadJunction(read().centre, read().entries, nodeOf(Load, head(), "junction"), Load.scratchpad, placeOf(*this)));
	}
};

std::unique_ptr<Statement> readJunction(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form != 0)
		return nullptr;
	auto head{ReadNodeHead(Values)};
	junction_values read;
	if (false == ReadJunction(Values, read.centre, read.entries))
		return nullptr;
	return std::make_unique<junction_statement>(Where, std::move(head), std::move(read));
}

// a point of the roads, with its kind
struct road_point_values {
	std::string kind;
	roadpoint_reading::Statement statement;
};

class road_point_statement final : public node_statement<road_point_values> {
public:
	using node_statement::node_statement;
	void Make(Context &Load) override {
		static_cast<void>(Load.serializer.LoadRoadPoint(read().statement, nodeOf(Load, head(), read().kind), Load.scratchpad, placeOf(*this)));
	}
};

std::unique_ptr<Statement> readRoadPoint(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	auto const &forms{world_source_tracks::RoadPointType().forms};
	if (Version != 1 || Form >= forms.size())
		return nullptr;
	auto head{ReadNodeHead(Values)};
	road_point_values read{std::string{forms[Form].name}, {}};
	if (false == ReadRoadPoint(Values, read.statement))
		return nullptr;
	return std::make_unique<road_point_statement>(Where, std::move(head), std::move(read));
}

// a power line or a pole as read, with no offset, and the error of its reading
template <typename Definition_> struct power_values {
	Definition_ definition;
	std::string error;
};

class power_line_statement final : public node_statement<power_values<powerline::LineDefinition>> {
public:
	using node_statement::node_statement;
	void Make(Context &Load) override {
		// the points in the origin, as powerline::ReadLine() moves them
		auto definition{read().definition};
		auto const origin{originOf(Load)};
		for (auto &point : definition.points)
			point.position += origin;
		// where the reading stopped, which the text way tells of a broken entry
		auto const end{read().error.empty() ? std::string{} : Where().Text()};
		static_cast<void>(Load.serializer.LoadPowerLine(std::move(definition), read().error, nodeOf(Load, head(), "powerline"), Load.scratchpad, placeOf(*this), end));
	}
};

std::unique_ptr<Statement> readPowerLine(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form != 0)
		return nullptr;
	auto head{ReadNodeHead(Values)};
	power_values<powerline::LineDefinition> read;
	if (false == ReadPowerLine(Values, read.definition, read.error))
		return nullptr;
	return std::make_unique<power_line_statement>(Where, std::move(head), std::move(read));
}

class power_pole_statement final : public node_statement<power_values<powerline::PoleEntry>> {
public:
	using node_statement::node_statement;
	void Make(Context &Load) override {
		// the foot in the origin, as powerline::ReadPole() moves it
		auto definition{read().definition};
		definition.position += originOf(Load);
		// where the reading stopped, which the text way tells of a broken entry
		auto const end{read().error.empty() ? std::string{} : Where().Text()};
		static_cast<void>(Load.serializer.LoadPowerPole(definition, read().error, nodeOf(Load, head(), "powerpole"), Load.scratchpad, placeOf(*this), end));
	}
};

std::unique_ptr<Statement> readPowerPole(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form != 0)
		return nullptr;
	auto head{ReadNodeHead(Values)};
	power_values<powerline::PoleEntry> read;
	if (false == ReadPowerPole(Values, read.definition, read.error))
		return nullptr;
	return std::make_unique<power_pole_statement>(Where, std::move(head), std::move(read));
}

// an isolated circuit: its name and its tracks
class isolated_statement final : public Statement {
public:
	isolated_statement(Origin const &Where, std::string Name, std::vector<std::string> Tracks) : Statement{Where}, name{std::move(Name)}, tracks{std::move(Tracks)} {}
	void Make(Context &Load) override { Load.serializer.LoadIsolated(name, tracks); }

private:
	std::string name;
	std::vector<std::string> tracks;
};

std::unique_ptr<Statement> readIsolated(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form != 0)
		return nullptr;
	std::string name;
	std::vector<std::string> tracks;
	if (false == ReadIsolated(Values, name, tracks))
		return nullptr;
	return std::make_unique<isolated_statement>(Where, std::move(name), std::move(tracks));
}

// an entry of the catenary, of its words as the reader of the catenary takes them; the file it belongs to is that of the text way, the
// package
class catenary_statement final : public Statement {
public:
	catenary_statement(Origin const &Where, std::vector<std::string> Tokens) : Statement{Where}, tokens{std::move(Tokens)} {}
	void Make(Context &Load) override { Load.serializer.LoadCatenary(tokens, std::string{Where().package}, Load.scratchpad); }

private:
	std::vector<std::string> tokens;
};

std::unique_ptr<Statement> readCatenary(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1)
		return nullptr;
	std::vector<std::string> tokens;
	if (false == ReadCatenary(Values, Form, tokens))
		return nullptr;
	return std::make_unique<catenary_statement>(Where, std::move(tokens));
}

// the skin of the suspensions of the file, and the directive of a file of the catenary: a word each
class catenary_word_statement final : public Statement {
public:
	catenary_word_statement(Origin const &Where, std::string Word, bool const File) : Statement{Where}, word{std::move(Word)}, file{File} {}
	void Make(Context &Load) override {
		if (file)
			Load.serializer.LoadCatenaryFile(word, Load.scratchpad);
		else
			catenary_scene_skin(word, std::string{Where().package});
	}

private:
	std::string word;
	bool file{false};
};

std::unique_ptr<Statement> readCatenaryWord(Fields &Values, std::uint32_t const Version, Origin const &Where, bool const File) {
	if (Version != 1)
		return nullptr;
	std::string word{Values.Text()};
	return std::make_unique<catenary_word_statement>(Where, std::move(word), File);
}

std::unique_ptr<Statement> readCatenarySkin(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	return Form == 0 ? readCatenaryWord(Values, Version, Where, false) : nullptr;
}

std::unique_ptr<Statement> readCatenaryFile(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	return Form == 0 ? readCatenaryWord(Values, Version, Where, true) : nullptr;
}

// the head of a node as the text way reads it (state_serializer::deserialize_node()): the ranges, the name in lower case, none for none
scene::node_data readNodeHead(Fields &Values, std::string_view const Type) {
	scene::node_data node;
	node.range_max = Values.Real();
	node.range_min = Values.Real();
	node.name = Values.Lowered();
	if (node.name == "none")
		node.name.clear();
	node.type = Type;
	return node;
}

// the node with the layer and the instance of a template the load gives it
scene::node_data placedNode(scene::node_data Node, Context const &Load) {
	Node.layer = Load.node.layer;
	Node.instance = Load.node.instance;
	return Node;
}

// the file the text way reads a node of from: the template of the instance where the record is in its definition, the file of the map
// otherwise
std::string_view sourceFile(Origin const &Where) {
	return Where.templateFile.empty() ? Where.file : Where.templateFile;
}

// a node of triangles (world_source_scenery::ShapeType()), of the form triangles, triangle_strip or triangle_fan
class shape_statement final : public Statement {
public:
	shape_statement(Origin const &Where, scene::node_data Node, scene::node_words::ShapeSource Source) : Statement{Where}, node{std::move(Node)}, source{std::move(Source)} {}

	void Make(Context &Load) override { Load.serializer.LoadShape(source, placedNode(node, Load), Load.scratchpad, sourceFile(Where())); }
	bool Shows() const override { return true; }

private:
	scene::node_data node;
	scene::node_words::ShapeSource source;
};

std::unique_ptr<Statement> readShape(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	static constexpr std::array<std::string_view, 3> types{"triangles", "triangle_strip", "triangle_fan"};
	if (Version != 1 || Form >= types.size())
		return nullptr;
	auto node{readNodeHead(Values, types[Form])};
	scene::node_words::ShapeSource source;
	if (false == world_source_scenery::ReadShapeSource(Values, source))
		return nullptr;
	return std::make_unique<shape_statement>(Where, std::move(node), std::move(source));
}

// a node of lines (world_source_scenery::LinesType()), of the form lines, line_strip or line_loop
class lines_statement final : public Statement {
public:
	lines_statement(Origin const &Where, scene::node_data Node, scene::node_words::LinesSource Source) : Statement{Where}, node{std::move(Node)}, source{std::move(Source)} {}

	void Make(Context &Load) override { Load.serializer.LoadLines(source, placedNode(node, Load), Load.scratchpad, Where().Text()); }
	bool Shows() const override { return true; }

private:
	scene::node_data node;
	scene::node_words::LinesSource source;
};

std::unique_ptr<Statement> readLines(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	static constexpr std::array<std::string_view, 3> types{"lines", "line_strip", "line_loop"};
	if (Version != 1 || Form >= types.size())
		return nullptr;
	auto node{readNodeHead(Values, types[Form])};
	scene::node_words::LinesSource source;
	world_source_scenery::ReadLinesSource(Values, source);
	return std::make_unique<lines_statement>(Where, std::move(node), std::move(source));
}

// what follows a terrain directive for a text terrain file of it: the file made of the records of its stored file, or the text way where
// it can't be (the file on the disk); the editor data its binary file holds, as text
void makeFollowup(simulation::terrain_followup const &Followup, Context &Load, Origin const &Where) {
	if (Followup.file.empty() && Followup.text.empty())
		return;
	std::string reason;
	std::unique_ptr<Statement> statement;
	if (false == Followup.file.empty())
		statement = IncludeOfRecords(Followup.file, Where, reason);
	if (statement == nullptr && Followup.file.empty())
		statement = TextStatement(Where, Followup.text, world_source_scenery::terrain_tag, "the editor data of its binary terrain file");
	else if (statement == nullptr)
		statement = TextStatement(Where, std::format("include \"{}{}\" end", Global.asCurrentSceneryPath, Followup.file), world_source_scenery::terrain_tag, reason);
	statement->Make(Load);
	Count(*statement);
}

// a terrain directive (world_source_scenery::TerrainType()): the binary terrain (.sbt) and the binary files of the text terrain files
// (.txtf, .btf) loaded as the text way loads them, followed by what the text way gives the parser after it
class terrain_statement final : public Statement {
public:
	terrain_statement(Origin const &Where, std::vector<std::string> Files) : Statement{Where}, files{std::move(Files)} {}

	void Make(Context &Load) override {
		for (auto const &followup : Load.serializer.LoadTerrain(files, Load.scratchpad, nullptr))
			makeFollowup(followup, Load, Where());
	}

private:
	std::vector<std::string> files;
};

std::unique_ptr<Statement> readTerrain(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form != 0)
		return nullptr;
	return std::make_unique<terrain_statement>(Where, world_source_scenery::ReadTerrainFiles(Values));
}

// a heightmap_terrain directive (world_source_scenery::HeightmapTerrainType()): its words as written, the name the first of them
class heightmap_statement final : public Statement {
public:
	heightmap_statement(Origin const &Where, std::vector<std::string> Words) : Statement{Where}, words{std::move(Words)} {}

	void Make(Context &Load) override { Load.serializer.LoadHeightmapTerrain(words, Load.scratchpad, nullptr); }

private:
	std::vector<std::string> words;
};

std::unique_ptr<Statement> readHeightmap(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form != 0)
		return nullptr;
	return std::make_unique<heightmap_statement>(Where, world_source_scenery::ReadHeightmapWords(Values));
}

// a model instance (world_source_scenery::ModelType()), as deserialize_node() reads its words: the ranges and the place as doubles, the
// turns and the scales as floats, the name, the model and the colours in lower case, the skin as written
class model_statement final : public Statement {
public:
	model_statement(Origin const &Where, simulation::state_serializer::model_record Model) : Statement{Where}, model{std::move(Model)} {}

	void Make(Context &Load) override {
		Load.serializer.MakeModel(model, Load.scratchpad, [this]() { return Where().Text(); });
	}
	bool Shows() const override { return model.node.name.empty() || Streamed(model.node.name); }
	std::string_view ModelName() const override { return model.node.name; }

private:
	simulation::state_serializer::model_record model;
};

// the three numbers of an optional group read as floats, or none
std::optional<glm::vec3> readFloats(Fields &values) {
	if (false == values.Present())
		return std::nullopt;
	auto const x{values.Float()};
	auto const y{values.Float()};
	auto const z{values.Float()};
	return glm::vec3{x, y, z};
}

// the files of the models the records name, read by threads of their own as the region files are read, so that the main thread finds
// them in the cache of the system when it loads them one after the other: on a cold start most of the load is waiting for the disk
class model_files_ahead {
public:
	model_files_ahead() = default;
	model_files_ahead(model_files_ahead const &) = delete;
	model_files_ahead &operator=(model_files_ahead const &) = delete;
	~model_files_ahead() {
		{
			std::scoped_lock const lock{mutex};
			stop = true;
		}
		queued.notify_all();
	}

	// the model the statement names: its file is read once, the first time it's named
	void Name(std::string const &Model) {
		if (OnlySearching() || Model.empty() || Model == "none" || Model.starts_with(trees::pool_folder) || Global.test.skip_assets())
			return;
		std::scoped_lock const lock{mutex};
		if (false == named.insert(Model).second)
			return;
		models.push_back(Model);
		if (threads.empty()) {
			for (int idx = 0; idx < thread_count; ++idx)
				threads.emplace_back([this]() { work(); });
		}
		queued.notify_one();
	}

private:
	static constexpr int thread_count{4};

	// the file the load reads, as TModel3d::LoadFromFile() picks it: none if there's no such model
	static std::string fileOf(std::string Model) {
		erase_extension(Model);
		auto const name{TModelsManager::find_on_disk(Model)};
		if (name.empty())
			return {};
		if (Global.modelformat_eu07m) {
			if (auto file{FileCased(name + ".ng3d")}; false == file.empty())
				return file;
		}
		if (auto file{FileCased(name + ".e3d")}; false == file.empty())
			return file;
		return FileCased(name + ".t3d");
	}

	static void read(std::string const &File) {
		std::ifstream input{File, std::ios::binary};
		std::vector<char> buffer(1 << 20);
		while (input.read(buffer.data(), static_cast<std::streamsize>(buffer.size()))) {
			// the bytes only go through the cache of the system
		}
	}

	void work() {
		std::unique_lock lock{mutex};
		while (true) {
			queued.wait(lock, [this]() { return stop || false == models.empty(); });
			if (stop)
				return;
			auto const model{std::move(models.front())};
			models.pop_front();
			lock.unlock();
			if (auto const file{fileOf(model)}; false == file.empty())
				read(file);
			lock.lock();
		}
	}

	std::mutex mutex;
	std::condition_variable queued;
	std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> named;
	std::deque<std::string> models;
	bool stop{false};
	// last, so that they're joined before what they use goes
	std::vector<std::jthread> threads;
};

model_files_ahead &modelFilesAhead() {
	static model_files_ahead kept;
	return kept;
}

std::unique_ptr<Statement> readModel(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form != 0)
		return nullptr;
	simulation::state_serializer::model_record model;
	model.node.range_max = Values.Real();
	model.node.range_min = Values.Real();
	if (model.node.range_min < 0.0) {
		// 3d terrain, imported as shapes: the text way
		return nullptr;
	}
	model.node.name = Values.Lowered();
	if (model.node.name == "none")
		model.node.name.clear();
	model.node.type = "model";
	auto const x{Values.Real()};
	auto const y{Values.Real()};
	auto const z{Values.Real()};
	model.location = {x, y, z};
	model.angle = Values.Float();
	model.values.model = Values.Lowered();
	modelFilesAhead().Name(model.values.model);
	model.values.skin = Values.Text();
	if (Values.Present()) {
		for (auto count{Values.Count()}; count > 0 && false == Values.Failed(); --count)
			model.values.lights.push_back(world_source_record::Word(Values.Real()));
	}
	if (Values.Present()) {
		for (auto count{Values.Count()}; count > 0 && false == Values.Failed(); --count)
			model.values.colours.emplace_back(Values.Lowered());
	}
	model.values.angles = readFloats(Values);
	model.values.scale = readFloats(Values);
	model.values.transition = false == Values.Flag();
	return std::make_unique<model_statement>(Where, std::move(model));
}

struct listed_reader {
	std::uint32_t tag{0};
	Reader read{nullptr};
};

std::span<listed_reader const> readers() {
	static std::array const listed{
	    listed_reader{world_source_scenery::placement_tag, &readPlacement},
	    listed_reader{world_source_tracks::track_tag, &readTrack},
	    listed_reader{world_source_tracks::traction_tag, &readTraction},
	    listed_reader{world_source_tracks::power_source_tag, &readPowerSource},
	    listed_reader{world_source_tracks::sweep_tag, &readSweep},
	    listed_reader{world_source_tracks::track_point_tag, &readTrackPoint},
	    listed_reader{world_source_tracks::road_tag, &readRoad},
	    listed_reader{world_source_tracks::junction_tag, &readJunction},
	    listed_reader{world_source_tracks::road_point_tag, &readRoadPoint},
	    listed_reader{world_source_tracks::power_line_tag, &readPowerLine},
	    listed_reader{world_source_tracks::power_pole_tag, &readPowerPole},
	    listed_reader{world_source_scenery::isolated_tag, &readIsolated},
	    listed_reader{world_source_catenary::catenary_tag, &readCatenary},
	    listed_reader{world_source_catenary::catenary_skin_tag, &readCatenarySkin},
	    listed_reader{world_source_catenary::catenary_file_tag, &readCatenaryFile},
	    listed_reader{world_source_scenery::model_tag, &readModel},
	    listed_reader{world_source_events::event_tag, &world_load_logic::ReadEvent},
	    listed_reader{world_source_events::memory_cell_tag, &world_load_logic::ReadMemoryCell},
	    listed_reader{world_source_scenery::launcher_tag, &world_load_logic::ReadLauncher},
	    listed_reader{world_source_scenery::sound_tag, &world_load_logic::ReadSound},
	    listed_reader{world_source_scenario::atmo_tag, &ReadAtmoRecord},
	    listed_reader{world_source_scenario::camera_tag, &ReadCameraRecord},
	    listed_reader{world_source_scenario::sky_tag, &ReadSkyRecord},
	    listed_reader{world_source_scenario::time_tag, &ReadTimeRecord},
	    listed_reader{world_source_scenario::lua_tag, &ReadLuaRecord},
	    listed_reader{world_source_scenario::first_init_tag, &ReadFirstInitRecord},
	    listed_reader{world_source_scenario::config_tag, &ReadConfigRecord},
	    listed_reader{world_source_scenario::light_tag, &ReadOldRecord},
	    listed_reader{world_source_scenario::description_tag, &ReadOldRecord},
	    listed_reader{world_source_scenario::test_tag, &ReadOldRecord},
	    listed_reader{world_source_scenario::trainset_tag, &ReadTrainsetRecord},
	    listed_reader{world_source_scenario::trainset_end_tag, &ReadTrainsetEndRecord},
	    listed_reader{world_source_scenario::vehicle_tag, &ReadVehicleRecord},
	    listed_reader{world_source_scenario::include_tag, &ReadIncludeRecord},
	    listed_reader{world_source_scenery::shape_tag, &readShape},
	    listed_reader{world_source_scenery::lines_tag, &readLines},
	    listed_reader{world_source_scenery::terrain_tag, &readTerrain},
	    listed_reader{world_source_scenery::heightmap_tag, &readHeightmap},
	};
	return listed;
}

} // namespace

Reader ReaderOf(std::uint32_t const Tag) {
	auto const listed{readers()};
	auto const found{std::ranges::find(listed, Tag, &listed_reader::tag)};
	return found == listed.end() ? nullptr : found->read;
}

} // namespace world_load

// the objects of the records of the logic (world/worldloadlogic.h), made and put into the simulation as their text is
void world_load_logic::AddEvent(world_load::Context &Load, basic_event *Event) {
	Load.serializer.add_event(Event);
}

void world_load_logic::AddMemoryCell(world_load::Context &Load, scene::node_data const &Node, MemCellWords const &Words, world_load::Origin const &Where) {
	auto *cell{Load.serializer.make_memorycell(Node, Words, Load.scratchpad)};
	Load.serializer.add_memorycell(cell, Where.Text(), {});
}

void world_load_logic::AddLauncher(world_load::Context &Load, scene::node_data const &Node, glm::dvec3 const &Place, launcher_words::Definition const &Definition,
                                   world_load::Origin const &Where) {
	auto *launcher{Load.serializer.make_eventlauncher(Node, Place, Definition, Load.scratchpad)};
	Load.serializer.add_eventlauncher(launcher, Where.Text(), {});
}

void world_load_logic::AddSound(world_load::Context &Load, scene::node_data const &Node, glm::dvec3 const &Place, std::string const &File, world_load::Origin const &Where) {
	auto *sound{Load.serializer.make_sound(Node, Place, Load.scratchpad)};
	sound->LoadSingle(File);
	Load.serializer.add_sound(sound, Where.Text());
}
