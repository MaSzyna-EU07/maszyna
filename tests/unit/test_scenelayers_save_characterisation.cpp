#include "stdafx.h"
#include "doctest.h"

#include "scenery_stubs.h"
#include "scratch.h"

#include "model/AnimModel.h"
#include "scene/scenelayers.h"
#include "scene/scenenodegroups.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/parser.h"
#include "world/EvLaunch.h"
#include "world/Event.h"
#include "world/MemCell.h"
#include "world/Road.h"
#include "world/RoadPoint.h"
#include "world/Sweep.h"
#include "world/Track.h"
#include "world/TrackPoint.h"
#include "world/Traction.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

// the save of a scenery opened in the editor (scene::node_layers::save()): small sceneries written into a folder of their own are
// opened the way the loader opens them (the parser of the game tells the layers of the files and of the templates), changed as the
// editor changes them, and saved. everything the save leaves behind goes into one text: its result, the log, every file of the
// folder byte for byte, and what the layers know about their files afterwards. the text is compared with the one kept in
// data/scenelayers/<name>.txt; a run with EU07_UNIT_TESTS_UPDATE_SCENELAYERS=1 on the code before a change writes these anew.
// the nodes are those of the game's headers made simple (scenery_stubs.cpp, light_stubs.cpp), the event launchers those of the game

void unit_tests_log_capture(bool Enabled); // engine_stubs.cpp
std::vector<std::string> unit_tests_logged_lines(); // engine_stubs.cpp

namespace
{

namespace fs = std::filesystem;
using FileTexts = std::map<std::string, std::string, std::less<>>;
using Statements = std::vector<std::string>;
using scene::Layers;
using scene::layer_handle;

std::string readFile(fs::path const &path)
{
	std::ifstream input{path, std::ios::binary};
	std::stringstream text;
	text << input.rdbuf();
	return text.str();
}

void writeFile(fs::path const &path, std::string const &text)
{
	fs::create_directories(path.parent_path());
	std::ofstream{path, std::ios::binary | std::ios::trunc} << text;
}

// the text with one piece of it replaced everywhere
std::string replaced(std::string_view text, std::string_view const what, std::string_view const with)
{
	std::string result;
	auto at{text.find(what)};
	while (at != std::string_view::npos)
	{
		result += text.substr(0, at);
		result += with;
		text.remove_prefix(at + what.size());
		at = text.find(what);
	}
	result += text;
	return result;
}

// the text with its line ends in sight: ^M for a carriage return, $ at each line end
std::string shown(std::string_view const text)
{
	std::string result;
	for (auto const c : text)
	{
		if (c == '\r')
		{
			result += "^M";
		}
		else if (c == '\n')
		{
			result += "$\n    ";
		}
		else if (c == '\t')
		{
			result += "^I";
		}
		else
		{
			result += c;
		}
	}
	return result;
}

// the same on a single line
std::string oneLine(std::string_view const text)
{
	return '"' + replaced(shown(text), "$\n    ", "$") + '"';
}

// the files of the layers held by the packages of the world source, with the faults the save has to live with
class PackageStore : public scene::LayerStore
{
  public:
	FileTexts texts;
	bool unreadable{false};
	std::string scenarioFailure;
	std::string writeFailure;
	std::string takeBackFailure;
	std::function<void()> onCheck{[]() { /* nothing happens */ }}; // what happens to the files of the disk as the save is about to write
	std::function<void()> onWrite{[]() { /* nothing happens */ }}; // and after the temporary files are written
	std::string calls;
	FileTexts previous; // the texts before the last write

	bool Holds(std::string const &name) const override { return texts.contains(name); }
	std::shared_ptr<std::string const> Text(std::string const &name) const override
	{
		return unreadable ? nullptr : std::make_shared<std::string const>(texts.at(name));
	}
	std::string Write(std::vector<std::pair<std::string, std::string>> const &newTexts, std::vector<std::string> &written) override
	{
		onWrite();
		previous = texts;
		written.emplace_back("package");
		for (auto const &[name, text] : newTexts)
		{
			calls += std::format("  package takes {}\n    {}<end>\n", name, shown(text));
			if (writeFailure.empty())
			{
				texts[name] = text;
			}
		}
		return writeFailure;
	}
	std::string TakeBack() override
	{
		calls += "  package taken back\n";
		if (takeBackFailure.empty())
		{
			texts = previous;
		}
		return takeBackFailure;
	}
	std::string CheckScenario(std::string_view const text) const override
	{
		onCheck();
		return text.empty() ? "empty scenario" : scenarioFailure;
	}
};

// a line of a power line: its points, written from the offset of the file
class TestLine : public powerline_entry
{
  public:
	using powerline_entry::powerline_entry;
	std::vector<glm::dvec3> points;

  private:
	void serialize_(std::ostream &) const override { /* not kept in a binary file here */ }
	void deserialize_(std::istream &) override { /* not kept in a binary file here */ }
	void export_as_text_(std::ostream &Output) const override
	{
		Output << "powerline";
		for (auto const &point : points)
		{
			auto const local{point - ExportOffset()};
			Output << std::format(" {:.3f} {:.3f} {:.3f}", local.x, local.y, local.z);
		}
		Output << " endpowerline\n";
	}
};

// a sweep of the game (world/Sweep.cpp), written in the short form the other nodes have (scenery_stubs.cpp)
class TestSweep : public sweep_node
{
  public:
	using sweep_node::sweep_node;

  private:
	void export_as_text_(std::ostream &Output) const override
	{
		Output << "sweep";
		for (auto const &piece : definition().pieces)
		{
			auto const &start{piece.points[segment_data::point::start]};
			auto const &end{piece.points[segment_data::point::end]};
			Output << std::format(" piece {:.3f} {:.3f} {:.3f} {:.3f} {:.3f} {:.3f}", start.x, start.y, start.z, end.x, end.y, end.z);
		}
		Output << " endsweep\n";
	}
};

template <typename Table_>
void emptyTable(Table_ &table)
{
	for (auto *item : table.take_out([](auto const *) { return true; }))
	{
		delete item; // NOSONAR: owned by the table as a plain pointer, as everywhere in basic_table
	}
}

void emptyScene()
{
	emptyTable(simulation::Instances);
	emptyTable(simulation::Memory);
	emptyTable(simulation::Traction);
	emptyTable(simulation::Paths);
	emptyTable(simulation::Roads);
	emptyTable(simulation::Sweeps);
	emptyTable(simulation::Junctions);
	emptyTable(simulation::Roadpoints);
	emptyTable(simulation::TrackPoints);
	for (auto *launcher : simulation::Events.launchers())
	{
		if (launcher != nullptr)
		{
			simulation::Events.purge(launcher);
		}
	}
	test::powerlineEntries().clear();
	scene::Groups = scene::node_groups{};
	Layers.clear();
}

// makes the nodes of a scenery out of its text and tells the layers of them, as simulation/simulationstateserializer.cpp does
class SceneryReader
{
  public:
	explicit SceneryReader(std::string const &file) : input{file, cParser::buffer_FILE, Global.asCurrentSceneryPath, true} { input.sceneryLayers = true; }

	void read()
	{
		std::map<std::string, void (SceneryReader::*)(), std::less<>> const statements{
		    {"node", &SceneryReader::readNode},     {"origin", &SceneryReader::readOrigin}, {"endorigin", &SceneryReader::endOrigin},
		    {"rotate", &SceneryReader::readRotate}, {"scale", &SceneryReader::readScale},   {"endscale", &SceneryReader::endScale},
		    {"firstinit", &SceneryReader::initialize}};
		for (auto word{input.getToken<std::string>()}; false == word.empty(); word = input.getToken<std::string>())
		{
			if (auto const lookup{statements.find(word)}; lookup != statements.end())
			{
				(this->*lookup->second)();
			}
		}
	}

  private:
	void sync() const { Layers.context(context); }
	double value() { return std::stod(input.getToken<std::string>()); }
	glm::dvec3 point()
	{
		auto const x{value()};
		auto const y{value()};
		auto const z{value()};
		return {x, y, z};
	}
	void readOrigin()
	{
		offsets.push_back(context.offset);
		context.offset += point();
		sync();
	}
	void endOrigin()
	{
		context.offset = offsets.back();
		offsets.pop_back();
		sync();
	}
	void readRotate()
	{
		context.rotation = glm::vec3{point()};
		sync();
	}
	void readScale()
	{
		context.scale = glm::vec3{point()};
		sync();
	}
	void endScale()
	{
		context.scale = glm::vec3{1.f};
		sync();
	}
	void initialize() { Layers.initialization({input.TokenBegin(), input.TokenEnd()}, input.InLayerFile()); } // NOSONAR(cpp:S5817) in the table of the statements, whose functions change the reader

	void readNode()
	{
		begin = input.TokenBegin();
		data = {};
		data.layer = Layers.handle();
		if (false == input.InLayerFile())
		{
			data.instance = Layers.instance() != 0 ? Layers.instance() : scene::untracked_instance;
		}
		data.range_max = value();
		data.range_min = value();
		data.name = input.getToken<std::string>();
		data.type = input.getToken<std::string>();
		if (data.name == "none")
		{
			data.name.clear();
		}
		std::map<std::string, std::string, std::less<>> const closings{{"eventlauncher", "end"}, {"triangles", "endtri"}};
		auto const lookup{closings.find(data.type)};
		auto const closing{lookup != closings.end() ? lookup->second : "end" + data.type};
		words.clear();
		for (auto word{input.getToken<std::string>()}; word != closing; word = input.getToken<std::string>())
		{
			REQUIRE(false == word.empty());
			words.push_back(word);
		}
		makeNode();
	}

	void makeNode()
	{
		std::map<std::string, void (SceneryReader::*)(), std::less<>> const makers{
		    {"model", &SceneryReader::makeModel},       {"memcell", &SceneryReader::makeCell},         {"traction", &SceneryReader::makeTraction},
		    {"eventlauncher", &SceneryReader::makeLauncher}, {"track", &SceneryReader::makeTrack},     {"road", &SceneryReader::makeRoad},
		    {"sweep", &SceneryReader::makeSweep},       {"junction", &SceneryReader::makeJunction},    {"crossing", &SceneryReader::makeCrossing},
		    {"trackpoint", &SceneryReader::makeTrackPoint}, {"powerline", &SceneryReader::makeLine},   {"triangles", &SceneryReader::makeShape}};
		(this->*makers.at(data.type))();
	}
	scene::source_span span() const { return {begin, input.TokenEnd()}; }
	glm::dvec3 pointAt(std::size_t const first) const { return {std::stod(words.at(first)), std::stod(words.at(first + 1)), std::stod(words.at(first + 2))}; }
	// the values after the word, if it's there
	std::optional<glm::vec3> block(std::string const &word) const
	{
		auto const lookup{std::ranges::find(words, word)};
		return lookup == words.end() ? std::nullopt : std::optional{glm::vec3{pointAt(static_cast<std::size_t>(std::distance(words.begin(), lookup)) + 1)}};
	}

	void makeModel()
	{
		auto *model{new TAnimModel{data}}; // NOSONAR: goes to the table, which owns its items as plain pointers
		model->location(context.to_world(pointAt(0)));
		model->Angles(block("angles").value_or(context.rotation + glm::vec3{0.f, std::stof(words.at(3)), 0.f}));
		model->Scale(context.scale * block("scale").value_or(glm::vec3{1.f}));
		model->asText = words.at(4);
		model->m_skintoken = words.size() > 5 ? words.at(5) : std::string{};
		simulation::Instances.insert(model);
		Layers.track(model, span(), model->Angles(), model->Scale());
		Layers.count(data.layer, scene::layer_item::model);
	}
	template <typename Node_, typename Table_>
	Node_ *makeAt(Table_ &table, glm::dvec3 const &place)
	{
		auto *node{new Node_{data}}; // NOSONAR: goes to the table, which owns its items as plain pointers
		node->location(place);
		table.insert(node);
		Layers.track(node, span());
		return node;
	}
	void makeCell() { makeAt<TMemCell>(simulation::Memory, context.to_world(pointAt(0))); }
	void makeLauncher() { makeAt<TEventLauncher>(simulation::Events, words.size() < 3 ? context.offset : context.to_world(pointAt(0))); }
	void makeTraction()
	{
		if (words.size() < 21)
		{
			makeAt<TTraction>(simulation::Traction, context.offset);
			return;
		}
		auto *traction{makeAt<TTraction>(simulation::Traction, pointAt(7) + context.offset)};
		traction->pPoint1 = pointAt(7) + context.offset;
		traction->pPoint2 = pointAt(10) + context.offset;
		traction->pPoint3 = pointAt(13) + context.offset;
		traction->pPoint4 = pointAt(16) + context.offset;
		traction->fHeightDifference = (traction->pPoint3.y - traction->pPoint1.y + traction->pPoint4.y - traction->pPoint2.y) * 0.5 - std::stod(words.at(19));
		auto const length{std::stod(words.at(20))};
		traction->iNumSections = length > 0.0 ? static_cast<int>(glm::length(traction->pPoint1 - traction->pPoint2) / length) : 0;
	}
	void makeTrack()
	{
		auto *track{makeAt<TTrack>(simulation::Paths, pointAt(1) + context.offset)};
		for (std::size_t first{1}; first + 5 < words.size(); first += 6)
		{
			segment_data path;
			path.points[segment_data::point::start] = pointAt(first) + context.offset;
			path.points[segment_data::point::end] = pointAt(first + 3) + context.offset;
			track->m_paths.push_back(path);
		}
	}
	void makeRoad()
	{
		road_node::state state;
		state.axis.points[segment_data::point::start] = pointAt(0) + context.offset;
		state.axis.points[segment_data::point::end] = pointAt(3) + context.offset;
		makeAt<road_node>(simulation::Roads, pointAt(0) + context.offset)->define(state);
	}
	void makeSweep()
	{
		sweep_node::state state;
		for (std::size_t first{1}; first + 5 < words.size(); first += 7)
		{
			segment_data piece;
			piece.points[segment_data::point::start] = pointAt(first) + context.offset;
			piece.points[segment_data::point::end] = pointAt(first + 3) + context.offset;
			state.pieces.push_back(piece);
		}
		makeAt<TestSweep>(simulation::Sweeps, pointAt(1) + context.offset)->define(state);
	}
	void makeJunction()
	{
		junction_node::state state;
		state.centre = pointAt(0) + context.offset;
		for (std::size_t first{4}; first + 2 < words.size(); first += 4)
		{
			junction_node::arm_data arm;
			arm.position = pointAt(first) + context.offset;
			state.arms.push_back(arm);
		}
		makeAt<junction_node>(simulation::Junctions, state.centre)->define(state);
	}
	void makeCrossing()
	{
		roadpoint_node::state state;
		state.position = pointAt(0) + context.offset;
		makeAt<roadpoint_node>(simulation::Roadpoints, state.position)->define(state);
	}
	void makeTrackPoint()
	{
		TrackPointDefinition definition;
		definition.position = pointAt(0) + context.offset;
		makeAt<TrackPoint>(simulation::TrackPoints, definition.position)->Define(definition);
	}
	void makeLine()
	{
		auto line{std::make_unique<TestLine>(data)};
		for (std::size_t first{0}; first + 2 < words.size(); first += 3)
		{
			line->points.push_back(pointAt(first) + context.offset);
		}
		line->location(line->points.front());
		Layers.track(line.get(), span());
		test::powerlineEntries().push_back(std::move(line));
	}
	void makeShape()
	{
		Layers.shape(std::stoi(words.at(0)), span());
		Layers.count(data.layer, scene::layer_item::shape);
	}

	cParser input;
	scene::layer_context context;
	std::vector<glm::dvec3> offsets;
	std::streamoff begin{0};
	scene::node_data data;
	std::vector<std::string> words;
};

// every node of the scene, in the order of the tables
std::vector<scene::basic_node *> sceneNodes()
{
	std::vector<scene::basic_node *> nodes;
	auto const add = [&nodes](auto const &items) {
		for (auto *item : items)
		{
			if (item != nullptr)
			{
				nodes.push_back(item);
			}
		}
	};
	add(simulation::Instances.sequence());
	add(simulation::Memory.sequence());
	add(simulation::Traction.sequence());
	add(simulation::Events.launchers());
	add(simulation::Paths.sequence());
	add(simulation::Roads.sequence());
	add(simulation::Sweeps.sequence());
	add(simulation::Junctions.sequence());
	add(simulation::Roadpoints.sequence());
	add(simulation::TrackPoints.sequence());
	add(PowerlineEntries());
	return nodes;
}

template <typename Node_>
Node_ &nodeNamed(std::string_view const name)
{
	Node_ *result{nullptr};
	for (auto *node : sceneNodes())
	{
		if (auto *found{dynamic_cast<Node_ *>(node)}; result == nullptr && found != nullptr && node->name() == name)
		{
			result = found;
		}
	}
	INFO("node ", std::string{name});
	REQUIRE(result != nullptr);
	return *result;
}

TAnimModel &model(std::string_view const name) { return nodeNamed<TAnimModel>(name); }

layer_handle layerNamed(std::string_view const name)
{
	for (std::size_t idx = Layers.size(); idx > 0; --idx)
	{
		if (Layers.layer(static_cast<layer_handle>(idx)).name == name)
		{
			return static_cast<layer_handle>(idx);
		}
	}
	FAIL("no layer named " << std::string{name});
	return null_handle;
}

scene::node_data newNode(std::string_view const name, layer_handle const layer)
{
	scene::node_data data;
	data.range_max = -1.0;
	data.name = name;
	data.layer = layer;
	return data;
}

TAnimModel &placeModel(std::string const &name, layer_handle const layer, glm::dvec3 const &place)
{
	auto *placed{new TAnimModel{newNode(name, layer)}}; // NOSONAR: goes to the table, which owns its items as plain pointers
	placed->location(place);
	placed->asText = "new.t3d";
	placed->m_skintoken = "none";
	simulation::Instances.insert(placed);
	return *placed;
}

// deletes the model as the editor does
void eraseModel(std::string_view const name)
{
	auto &erased{model(name)};
	Layers.forget(&erased);
	simulation::Instances.purge(&erased);
}

// leaves the model with a text too short for a definition
void breakModel(std::string_view const name)
{
	auto &broken{model(name)};
	broken.asText.clear();
	broken.m_skintoken.clear();
	broken.Angles(glm::vec3{0.f});
	broken.Scale(1.f);
}

// what the saves of a test case left behind, under the name of the file it's kept in
struct Record
{
	std::string name;
	std::string text;
};

// a scenery in a folder of its own, opened for editing; the record gets what happens to it
class Scenery
{
  public:
	Scenery(Record &record, std::string const &title, FileTexts const &files, std::string const &root = "root.scn", std::shared_ptr<PackageStore> packages = nullptr)
	    : record{record}, store{std::move(packages)}, folder{test::scratch_path("scenelayers_save_" + record.name)}
	{
		record.text += "==== " + title + "\n";
		fs::remove_all(folder);
		Global.asCurrentSceneryPath = folder.generic_string() + "/";
		for (auto const &[name, text] : files)
		{
			writeFile(folder / name, text);
		}
		emptyScene();
		if (store != nullptr)
		{
			Layers.UseStore(store);
		}
		Layers.active(Layers.open(root));
		SceneryReader{root}.read();
		Layers.close();
		before = folderTexts();
	}
	~Scenery()
	{
		try
		{
			Global.asCurrentSceneryPath = previousPath;
			emptyScene();
			std::error_code error;
			fs::remove_all(folder, error);
		}
		catch (std::exception const &error)
		{
			std::fputs(error.what(), stderr); // the next scenery starts with an empty scene and folder anyway
		}
	}
	Scenery(Scenery const &) = delete;
	Scenery &operator=(Scenery const &) = delete;

	fs::path path(std::string const &name) const { return folder / name; }

	scene::save_result save(std::string const &title, Statements const &rootStatements = {}, Statements const &trailing = {}, std::map<layer_handle, Statements> const &layerStatements = {},
	                        scene::node_blocks const *blocks = nullptr)
	{
		unit_tests_log_capture(true);
		auto result{Layers.save(rootStatements, trailing, layerStatements, blocks)};
		auto const log{unit_tests_logged_lines()};
		unit_tests_log_capture(false);
		std::string text{std::format("-- save: {}\n  {}: {}\n", title, result.success ? "saved" : "failed", result.message)};
		for (auto const &line : log)
		{
			text += "  log: " + line + '\n';
		}
		if (store != nullptr)
		{
			text += std::exchange(store->calls, {});
		}
		text += resultText(result) + filesText() + layersText();
		checkEdits(result);
		record.text += masked(text);
		return result;
	}

  private:
	FileTexts folderTexts() const
	{
		FileTexts texts;
		for (auto const &entry : fs::recursive_directory_iterator{folder})
		{
			auto const name{fs::relative(entry.path(), folder).generic_string()};
			texts[name] = entry.is_directory() ? "<folder>" : readFile(entry.path());
		}
		return texts;
	}

	static std::string resultText(scene::save_result const &result)
	{
		std::string text;
		REQUIRE(result.files.size() == result.previous.size());
		for (std::size_t idx = 0; idx < result.files.size(); ++idx)
		{
			text += std::format("  file {}, before the save {}\n", result.files[idx], result.previous[idx].has_value() ? std::format("{} bytes", result.previous[idx]->size()) : "none");
		}
		for (auto const &backup : result.backups)
		{
			text += "  backup " + backup + '\n';
		}
		for (auto const &package : result.packages)
		{
			text += "  written " + package + '\n';
		}
		std::array<char const *, 5> const kinds{"node", "mark", "include", "shape", "addition"};
		for (auto const &edit : result.edits)
		{
			text += std::format("  edit {} [{}, {}) {} {} {} {}\n", edit.file, edit.begin, edit.end, kinds.at(static_cast<std::size_t>(edit.kind)), edit.node != nullptr ? "of " + oneLine(edit.node->name()) : "-",
			                    edit.instance, oneLine(edit.text));
		}
		return text;
	}

	// the files, the ones the save left as they were only by name
	std::string filesText()
	{
		std::string text;
		auto const now{folderTexts()};
		for (auto const &[name, content] : now)
		{
			if (auto const lookup{before.find(name)}; lookup != before.end() && lookup->second == content)
			{
				text += "  " + name + " as it was\n";
				continue;
			}
			text += "  " + name + "\n    " + shown(content) + "<end>\n";
		}
		for (auto const &[name, content] : before)
		{
			if (false == now.contains(name))
			{
				text += "  " + name + " is gone\n";
			}
		}
		before = now;
		return text;
	}

	std::string spanText(layer_handle const layer, scene::source_span const &span) const
	{
		if (false == span.valid())
		{
			return "nowhere";
		}
		std::string text;
		if (false == Layers.Read(layer, text))
		{
			return "in no file";
		}
		return span.end <= static_cast<std::streamoff>(text.size()) ? oneLine(std::string_view{text}.substr(static_cast<std::size_t>(span.begin), static_cast<std::size_t>(span.end - span.begin))) : "past the end";
	}

	// what the layers know about the files
	std::string layersText() const
	{
		std::string text;
		for (std::size_t idx = 1; idx <= Layers.size(); ++idx)
		{
			text += layerText(static_cast<layer_handle>(idx));
		}
		for (std::size_t idx = 1; idx <= Layers.instance_count(); ++idx)
		{
			text += instanceText(static_cast<scene::instance_handle>(idx));
		}
		for (auto const &shape : Layers.shapes())
		{
			text += std::format("  shape {} in {}{}\n", shape.material, shape.layer, shape.erased ? ", erased" : "");
		}
		text += "  sources: " + sourcesText() + '\n';
		std::string changed;
		for (auto const *node : sceneNodes())
		{
			changed += node->dirty() ? ' ' + oneLine(node->name()) : "";
		}
		return text + "  still changed:" + changed + '\n';
	}
	std::string layerText(layer_handle const handle) const
	{
		auto const &layer{Layers.layer(handle)};
		std::string size{"none"};
		if (std::error_code error; layer.filesize != 0)
		{
			size = fs::file_size(folder / layer.name, error) == layer.filesize && false == static_cast<bool>(error) ? "of the file" : "another";
		}
		auto text{std::format("  layer {} {}: in {}{}{}{}, merged with {}, anchor {}, size {}\n", handle, layer.name, layer.parent, layer.created ? ", created" : "", layer.removed ? ", removed" : "",
		                      layer.dead ? ", dead" : "", layer.merged, layer.anchor, size)};
		for (auto const &site : layer.sites)
		{
			text += std::format("    included in {} by {}\n", site.parent, spanText(site.parent, site.span));
		}
		if (layer.init.valid())
		{
			text += std::format("    initialized by {} at {} {} {}\n", spanText(handle, layer.init), layer.context_init.offset.x, layer.context_init.offset.y, layer.context_init.offset.z);
		}
		for (auto const *mark : {"//$p", "//$c", "//$z"})
		{
			for (auto const &line : Layers.marked(handle, mark))
			{
				text += std::format("    marked {} {}\n", mark, oneLine(line));
			}
		}
		return text;
	}
	std::string instanceText(scene::instance_handle const handle) const
	{
		auto const &instance{Layers.instance(handle)};
		return std::format("  include {} of {}: in {}{}{} at {}, directive {} read as {}\n", handle, *instance.file, instance.layer, instance.removed ? ", removed" : "", instance.dead ? ", dead" : "",
		                   instance.dead ? "-" : spanText(instance.layer, instance.span), oneLine(instance.directive), instance.dead ? "-" : oneLine(Layers.directive(handle)));
	}
	// what check_sources() says of the definitions of the nodes. it goes through them in the order of a hash table of their
	// addresses, so the ones it finds bad are put in order here. it stops naming them at five: no scenery here has that many
	std::string sourcesText() const
	{
		for (std::size_t idx = 1; idx <= Layers.size(); ++idx)
		{
			if (fs::is_directory(folder / Layers.layer(static_cast<layer_handle>(idx)).name))
			{
				// as the kept texts have it: they were made when read_whole_file() ran out of memory on a folder under Linux
				return "not read, a folder stands in place of a file";
			}
		}
		auto const report{Layers.check_sources()};
		std::string_view rest{report};
		std::vector<std::string_view> bad;
		auto at{rest.rfind(" [")};
		while (at != std::string_view::npos)
		{
			bad.push_back(rest.substr(at));
			rest = rest.substr(0, at);
			at = rest.rfind(" [");
		}
		CHECK(bad.size() < 5);
		std::ranges::sort(bad);
		std::string text{rest};
		for (auto const &definition : bad)
		{
			text += definition;
		}
		return text;
	}

	// the edits given make the new text of each file out of the one before
	void checkEdits(scene::save_result const &result) const
	{
		for (std::size_t idx = 0; idx < result.before.size(); ++idx)
		{
			std::vector<scene::SaveEdit> edits;
			std::ranges::copy_if(result.edits, std::back_inserter(edits), [&](scene::SaveEdit const &edit) { return edit.file == result.files[idx]; });
			CHECK(scene::ApplyEdits(result.before[idx], edits) == readFile(folder / result.files[idx]));
		}
	}

	// what differs from a machine or a moment to another
	std::string masked(std::string text) const
	{
		text = std::regex_replace(replaced(text, Global.asCurrentSceneryPath, "scenery/"), std::regex{"[0-9]{8}-[0-9]{6}"}, "<time>");
		return std::regex_replace(text, std::regex{"(can't (?:make a backup of|replace) file \"[^\"]*\": )[^\n]*"}, "$1<cause>");
	}

	Record &record;
	std::shared_ptr<PackageStore> store;
	std::string previousPath{Global.asCurrentSceneryPath};
	fs::path folder;
	FileTexts before;
};

void compareWithKept(Record const &record)
{
	auto const &[name, text]{record};
	auto const path{fs::path{EU07_UNIT_TESTS_DATA} / "scenelayers" / (name + ".txt")};
	if (std::getenv("EU07_UNIT_TESTS_UPDATE_SCENELAYERS") != nullptr)
	{
		writeFile(path, text);
	}
	auto kept{readFile(path)};
	std::erase(kept, '\r'); // the line ends of the checkout
	if (kept == text)
	{
		CHECK(kept.size() == text.size());
		return;
	}
	std::istringstream keptLines{kept};
	std::istringstream lines{text};
	std::string keptLine;
	std::string line;
	std::string section;
	for (int number{1};; ++number)
	{
		auto const more{static_cast<bool>(std::getline(lines, line))};
		auto const keptMore{static_cast<bool>(std::getline(keptLines, keptLine))};
		if (more && (line.starts_with("==== ") || line.starts_with("-- save")))
		{
			section += line.starts_with("====") ? '\n' + line : " / " + line;
		}
		if (more != keptMore || line != keptLine || false == more)
		{
			FAIL_CHECK(name << ".txt, line " << number << ", in " << section << "\nkept: " << (keptMore ? keptLine : "<end>") << "\nnow:  " << (more ? line : "<end>"));
			return;
		}
	}
}

std::string modelText(std::string const &name, std::string const &place = "1 2 3") { return "node -1 0 " + name + " model " + place + " 0 a.t3d none endmodel"; }

} // namespace

// models, memory cells ------------------------------------------------------------------------------------------------------

TEST_CASE("scenery layers save: a scenery not opened for editing has nothing to save")
{
	emptyScene();
	auto const result{Layers.save()};
	CHECK_FALSE(result.success);
	CHECK(result.files.empty());
	CHECK(result.message == "The scenery wasn't opened for editing, there are no layers to save");
}

TEST_CASE("scenery layers save: the models and the memory cells changed, added and deleted")
{
	Record record{"nodes", {}};
	{
		Scenery scenery{record,
		                "nodes",
		                {{"root.scn", "// the scenario\r\n"
		                              "node -1 0 m1 model 1 2 3 0 a.t3d none endmodel // the first\r\n"
		                              "node -1 0 m2 model 10 0 0 90 a.t3d none angles 1 2 3 scale 2 2 2 endmodel\r\n"
		                              "\tnode 100 5 m3 model 20 0 0 0 a.t3d none endmodel\r\n"
		                              "node -1 0 m4 model 30 0 0 0 a.t3d none endmodel\r\n"
		                              "node -1 0 same model 40 0 0 0 a.t3d none endmodel\r\n"
		                              "node -1 0 still model 50 0 0 0 a.t3d none endmodel\r\n"
		                              "node -1 0 gone model 60 0 0 0 a.t3d none endmodel\r\n"
		                              "node -1 0 c1 memcell 5 0 5 \"text a\" 1 2 none endmemcell\r\n"
		                              "node -1 0 c2 memcell 6 0 6 none 1 2 none endmemcell\r\n"
		                              "node -1 0 c3 memcell 7 0 7 none 1 2 none endmemcell\r\n"
		                              "include sub.scm end\r\n"
		                              "origin 100 0 100\r\nrotate 0 90 0\r\nscale 2 2 2\r\n"
		                              "include placed.scm end\r\n"
		                              "endscale\r\nrotate 0 0 0\r\nendorigin\r\n"
		                              "include params.scm 5 6 end\r\n"
		                              "include twice.scm end\r\ninclude twice.scm end\r\n"
		                              "include lamp.inc 1 2 3 end\r\n"
		                              "FirstInit\r\n"
		                              "node -1 0 last model 70 0 0 0 a.t3d none endmodel\r\n"},
		                 {"sub.scm", "node -1 0 s1 model 1 0 1 45 b.t3d none endmodel\nnode -1 0 s2 model 2 0 2 0 b.t3d none endmodel"},
		                 {"placed.scm", "node -1 0 p1 model 1 0 1 0 b.t3d none endmodel\nnode -1 0 p2 model 2 0 2 0 b.t3d none scale 3 3 3 endmodel\n"},
		                 {"params.scm", "node -1 0 q1 model (p1) 0 (p2) 0 b.t3d none endmodel\n"},
		                 {"twice.scm", "node -1 0 w1 model 9 0 9 0 b.t3d none endmodel\n"},
		                 {"lamp.inc", "node -1 0 lamp model (p1) (p2) (p3) 0 lamp.t3d none endmodel\n"}}};
		scenery.save("nothing changed");

		model("m1").location({1.5, 2.25, -3.0625});
		model("m2").Angles({4.f, 5.f, 6.f});
		model("m2").Scale(1.f);
		Layers.renamed(&model("m3"));
		model("m3").m_name = "m3b";
		Layers.renamed(&model("m4"));
		model("m4").m_name = "";
		Layers.renamed(&model("same"));
		eraseModel("gone");
		model("s1").location({7.0, 0.0, 8.0});
		model("s1").Angles({0.f, 60.f, 0.f});
		model("p1").location({120.0, 1.0, 130.0});
		model("p2").Scale({8.f, 8.f, 8.f});
		model("q1").location({0.0, 0.0, 0.0});
		model("w1").location({0.0, 0.0, 0.0});
		model("lamp").location({0.0, 0.0, 0.0});
		auto &track{*new TTrack{newNode("t9", 1)}}; // NOSONAR: goes to the table, which owns its items as plain pointers
		simulation::Paths.insert(&track);
		nodeNamed<TMemCell>("c1").Track = &track;
		nodeNamed<TMemCell>("c1").mark_dirty();
		nodeNamed<TMemCell>("c2").location({6.5, 0.0, 6.0});
		nodeNamed<TMemCell>("c3").Track = &track; // not changed, so its track stays as it's written
		simulation::Memory.insert(new TMemCell{newNode("c4", 1)}); // NOSONAR: the save writes no new cells
		auto &deleted{nodeNamed<TMemCell>("c3")};
		Layers.forget(&deleted);
		simulation::Memory.purge(&deleted);
		placeModel("n1", 1, {11.0, 12.0, 13.0});
		placeModel("n2", layerNamed("sub.scm"), {21.0, 22.0, 23.0}).Angles({0.f, 30.f, 0.f});
		placeModel("n3", layerNamed("placed.scm"), {110.0, 2.0, 120.0});
		placeModel("n4", 1, {0.0, 0.0, 0.0}).m_instance = scene::untracked_instance;
		scenery.save("changed");
		scenery.save("nothing more");

		for (auto const *name : {"m1", "m2", "s1", "p1", "n1", "n2", "n3"})
		{
			auto &moved{model(name)};
			moved.location(moved.location() + glm::dvec3{1.0, 0.0, 0.0});
		}
		scenery.save("moved again");
	}
	compareWithKept(record);
}

// the kinds of nodes written anew whole --------------------------------------------------------------------------------------

namespace
{

struct NodeKind
{
	std::string type;
	// the entry of a node at the place, past its name
	std::function<std::string(double x)> entry;
	std::function<void(scene::basic_node &node, glm::dvec3 const &by)> move;
	std::function<void(scene::basic_node &node)> remove;
	std::function<void(scene::node_data const &data, glm::dvec3 const &place)> create;
	std::function<void(scene::basic_node &node)> purge;
};

segment_data straight(glm::dvec3 const &place)
{
	segment_data path;
	path.points[segment_data::point::start] = place;
	path.points[segment_data::point::end] = place + glm::dvec3{0.0, 0.0, 10.0};
	return path;
}

template <typename Node_>
void markRemoved(scene::basic_node &node)
{
	dynamic_cast<Node_ &>(node).m_editorremoved = true;
}

template <typename Node_, typename Change_>
void redefine(scene::basic_node &node, Change_ const &change)
{
	auto &changed{dynamic_cast<Node_ &>(node)};
	auto definition{changed.definition()};
	change(definition);
	changed.define(definition);
}

template <typename Node_>
Node_ *newItem(scene::node_data const &data, glm::dvec3 const &place)
{
	auto *item{new Node_{data}}; // NOSONAR: goes to a table, which owns its items as plain pointers
	item->location(place);
	return item;
}

std::vector<NodeKind> writtenKinds()
{
	std::vector<NodeKind> kinds;
	kinds.emplace_back("track", [](double const x) { return std::format("track normal {} 0 1 {} 0 11 endtrack", x, x); },
	                 [](scene::basic_node &node, glm::dvec3 const &by) { dynamic_cast<TTrack &>(node).m_paths.front().translate(by); }, markRemoved<TTrack>,
	                 [](scene::node_data const &data, glm::dvec3 const &place) {
		                 auto *track{newItem<TTrack>(data, place)};
		                 track->m_paths.push_back(straight(place));
		                 simulation::Paths.insert(track);
	                 },
	                 [](scene::basic_node &node) { simulation::Paths.purge(&dynamic_cast<TTrack &>(node)); });
	kinds.emplace_back("road", [](double const x) { return std::format("road {} 0 1 {} 0 11 endroad", x, x); },
	                 [](scene::basic_node &node, glm::dvec3 const &by) { redefine<road_node>(node, [&by](road_node::state &state) { state.axis.translate(by); }); }, markRemoved<road_node>,
	                 [](scene::node_data const &data, glm::dvec3 const &place) {
		                 auto *road{newItem<road_node>(data, place)};
		                 redefine<road_node>(*road, [&place](road_node::state &state) { state.axis = straight(place); });
		                 simulation::Roads.insert(road);
	                 },
	                 [](scene::basic_node &node) { simulation::Roads.purge(&dynamic_cast<road_node &>(node)); });
	kinds.emplace_back("sweep", [](double const x) { return std::format("sweep piece {} 0 1 {} 0 11 piece {} 0 11 {} 0 21 endsweep", x, x, x, x); },
	                 [](scene::basic_node &node, glm::dvec3 const &by) { redefine<sweep_node>(node, [&by](sweep_node::state &state) { state.pieces.back().translate(by); }); }, markRemoved<sweep_node>,
	                 [](scene::node_data const &data, glm::dvec3 const &place) {
		                 auto *sweep{newItem<TestSweep>(data, place)};
		                 redefine<sweep_node>(*sweep, [&place](sweep_node::state &state) { state.pieces.push_back(straight(place)); });
		                 simulation::Sweeps.insert(sweep);
	                 },
	                 [](scene::basic_node &node) { simulation::Sweeps.purge(&dynamic_cast<sweep_node &>(node)); });
	kinds.emplace_back("junction", [](double const x) { return std::format("junction {} 0 1 arm {} 0 2 arm {} 0 3 endjunction", x, x, x); },
	                 [](scene::basic_node &node, glm::dvec3 const &by) { redefine<junction_node>(node, [&by](junction_node::state &state) { state.arms.back().position += by; }); }, markRemoved<junction_node>,
	                 [](scene::node_data const &data, glm::dvec3 const &place) {
		                 auto *junction{newItem<junction_node>(data, place)};
		                 redefine<junction_node>(*junction, [&place](junction_node::state &state) {
			                 state.centre = place;
			                 state.arms.emplace_back().position = place;
		                 });
		                 simulation::Junctions.insert(junction);
	                 },
	                 [](scene::basic_node &node) { simulation::Junctions.purge(&dynamic_cast<junction_node &>(node)); });
	kinds.emplace_back("crossing", [](double const x) { return std::format("crossing {} 0 1 endcrossing", x); },
	                 [](scene::basic_node &node, glm::dvec3 const &by) { redefine<roadpoint_node>(node, [&by](roadpoint_node::state &state) { state.position += by; }); }, markRemoved<roadpoint_node>,
	                 [](scene::node_data const &data, glm::dvec3 const &place) {
		                 auto *point{newItem<roadpoint_node>(data, place)};
		                 redefine<roadpoint_node>(*point, [&place](roadpoint_node::state &state) { state.position = place; });
		                 simulation::Roadpoints.insert(point);
	                 },
	                 [](scene::basic_node &node) { simulation::Roadpoints.purge(&dynamic_cast<roadpoint_node &>(node)); });
	auto const moveTrackPoint = [](scene::basic_node &node, glm::dvec3 const &by) {
		auto &point{dynamic_cast<TrackPoint &>(node)};
		auto definition{point.Definition()};
		definition.position += by;
		point.Define(definition);
	};
	kinds.emplace_back("trackpoint", [](double const x) { return std::format("trackpoint {} 0 1 endtrackpoint", x); }, moveTrackPoint, markRemoved<TrackPoint>,
	                 [moveTrackPoint](scene::node_data const &data, glm::dvec3 const &place) {
		                 auto *point{newItem<TrackPoint>(data, place)};
		                 moveTrackPoint(*point, place);
		                 simulation::TrackPoints.insert(point);
	                 },
	                 [](scene::basic_node &node) { simulation::TrackPoints.purge(&dynamic_cast<TrackPoint &>(node)); });
	kinds.emplace_back("powerline", [](double const x) { return std::format("powerline {} 9 1 {} 9 101 endpowerline", x, x); },
	                 [](scene::basic_node &node, glm::dvec3 const &by) { dynamic_cast<TestLine &>(node).points.back() += by; },
	                 [](scene::basic_node &node) { dynamic_cast<TestLine &>(node).editorRemoved = true; },
	                 [](scene::node_data const &data, glm::dvec3 const &place) {
		                 auto line{std::make_unique<TestLine>(data)};
		                 line->location(place);
		                 line->points.push_back(place);
		                 test::powerlineEntries().push_back(std::move(line));
	                 },
	                 [](scene::basic_node const &node) {
		                 std::ranges::find_if(test::powerlineEntries(), [&node](std::unique_ptr<powerline_entry> const &entry) { return entry.get() == &node; })->reset();
	                 });
	return kinds;
}

void change(NodeKind const &kind, std::string const &name)
{
	auto &node{nodeNamed<scene::basic_node>(name)};
	kind.move(node, {0.5, 0.25, 0.125});
	node.mark_dirty();
}

} // namespace

TEST_CASE("scenery layers save: the nodes written anew whole")
{
	Record record{"written_whole", {}};
	for (auto const &kind : writtenKinds())
	{
		auto const entry = [&kind](std::string const &name, double const x) { return "node -1 0 " + name + ' ' + kind.entry(x) + '\n'; };
		Scenery scenery{record,
		                kind.type,
		                {{"root.scn", entry("changed", 1) + entry("removed", 2) + entry("still", 3) + entry("purged", 4) + "include sub.scm end\ninclude params.scm 7 end\ninclude params2.scm 7 end\ninclude dropped.scm end\ninclude part.inc 1 end\n"},
		                 {"sub.scm", "origin 100 0 0\n" + entry("s1", 1) + entry("s2", 2)},
		                 {"params.scm", entry("q1", 1) + entry("q2", 2)},
		                 {"params2.scm", entry("none", 1)},
		                 {"dropped.scm", entry("d1", 1)},
		                 {"part.inc", entry("i1", 1)}}};
		auto const sub{layerNamed("sub.scm")};
		auto const params{layerNamed("params.scm")};
		for (auto const *name : {"changed", "s1", "q1", "d1", "i1", ""})
		{
			change(kind, name);
		}
		kind.remove(nodeNamed<scene::basic_node>("removed"));
		kind.remove(nodeNamed<scene::basic_node>("s2"));
		kind.remove(nodeNamed<scene::basic_node>("q2"));
		auto &purged{nodeNamed<scene::basic_node>("purged")};
		Layers.forget(&purged);
		kind.purge(purged);
		REQUIRE(Layers.remove(layerNamed("dropped.scm")));
		for (auto const &[name, layer] : std::vector<std::pair<std::string, layer_handle>>{{"new1", 1}, {"new2", sub}, {"new3", 1}, {"new4", 1}, {"new5", layerNamed("dropped.scm")}})
		{
			kind.create(newNode(name, layer), {200.0, 1.0, 2.0});
		}
		if (kind.type == "track")
		{
			// a new track of a file with parameters goes to the scenario; the tracks of the roads and of the rivers of the map aren't saved
			kind.create(newNode("new6", params), {300.0, 1.0, 2.0});
			kind.create(newNode("lane", 1), {300.0, 1.0, 2.0});
			kind.create(newNode("hidden", 1), {300.0, 1.0, 2.0});
			nodeNamed<TTrack>("new6").mark_dirty();
			nodeNamed<TTrack>("lane").mark_dirty();
			nodeNamed<TTrack>("lane").m_road = &nodeNamed<TTrack>("still");
			nodeNamed<TTrack>("hidden").mark_dirty();
			nodeNamed<TTrack>("hidden").iCategoryFlag = 0x80;
		}
		for (auto const *name : {"new1", "new2", "new4", "new5"})
		{
			nodeNamed<scene::basic_node>(name).mark_dirty();
		}
		kind.remove(nodeNamed<scene::basic_node>("new4"));
		scenery.save("changed");
		// what was removed goes with the undo of the editor
		for (auto const *name : {"removed", "s2", "new4", "new5", "i1"})
		{
			kind.purge(nodeNamed<scene::basic_node>(name));
		}
		scenery.save("nothing more");
		change(kind, "new1");
		change(kind, "s1");
		scenery.save("changed again");
	}
	compareWithKept(record);
}

// what the save can't write ---------------------------------------------------------------------------------------------------

namespace
{

// what the save says of the changes it leaves out, when it writes no file
std::string leftOut(std::string_view const names)
{
	return std::format("Changed nodes left unsaved (their files are included with parameters or more than once): {}", names);
}

} // namespace

TEST_CASE("scenery layers save: a change which can't be written is told of, whatever the kind of the node")
{
	for (auto const &kind : writtenKinds())
	{
		CAPTURE(kind.type);
		auto const entry = [&kind](std::string const &name, double const x) { return "node -1 0 " + name + ' ' + kind.entry(x) + '\n'; };
		Record record{"left_out", {}};
		Scenery scenery{record,
		                kind.type,
		                {{"root.scn", "include params.scm 7 end\ninclude twice.scm end\ninclude twice.scm end\n"},
		                 {"params.scm", entry("q1", 1) + entry("q2", 2) + entry("still", 3) + entry("none", 4)},
		                 {"twice.scm", entry("w1", 1)}}};
		CHECK(scenery.save("nothing changed").message == "No changes to save");

		change(kind, "q1");
		kind.remove(nodeNamed<scene::basic_node>("q2"));
		change(kind, "");
		change(kind, "w1");
		auto const result{scenery.save("changed")};
		CHECK(result.success);
		CHECK(result.files.empty());
		CHECK(result.message == leftOut("4, q1, q2, (no name), w1"));
	}
}

TEST_CASE("scenery layers save: a model or a memory cell whose change can't be written is told of")
{
	auto const cell = [](std::string const &name) { return "node -1 0 " + name + " memcell 5 0 5 none 1 2 none endmemcell\n"; };
	Record record{"left_out_placed", {}};
	Scenery scenery{record,
	                "models and memory cells",
	                {{"root.scn", "include params.scm 7 end\ninclude twice.scm end\ninclude twice.scm end\n"},
	                 {"params.scm", modelText("q1") + '\n' + modelText("q2") + '\n' + modelText("still") + '\n' + cell("c1") + cell("c2") + cell("c3")},
	                 {"twice.scm", modelText("w1") + '\n'}}};
	CHECK(scenery.save("nothing changed").message == "No changes to save");

	model("q1").location({7.0, 8.0, 9.0});
	Layers.renamed(&model("q2"));
	model("q2").m_name = "q2b";
	model("w1").Angles({0.f, 60.f, 0.f});
	nodeNamed<TMemCell>("c1").location({6.0, 0.0, 6.0});
	auto &track{*new TTrack{newNode("t9", 1)}}; // NOSONAR: goes to the table, which owns its items as plain pointers
	simulation::Paths.insert(&track);
	nodeNamed<TMemCell>("c2").Track = &track; // its track was given another name
	nodeNamed<TMemCell>("c2").mark_dirty();
	nodeNamed<TMemCell>("c3").Track = &track; // not changed
	auto const result{scenery.save("changed")};
	CHECK(result.success);
	CHECK(result.files.empty());
	CHECK(result.message == leftOut("5, q1, q2b, w1, c1, c2"));
}

TEST_CASE("scenery layers save: a model which can't be written out of its group is told of once")
{
	Record record{"left_out_group", {}};
	Scenery scenery{record, "a group dissolved", {{"root.scn", "include params.scm 7 end\n"}, {"params.scm", modelText("q1") + '\n'}}};
	scene::Groups.dissolve(scene::Groups.make({&model("q1")}));
	auto const result{scenery.save("dissolved")};
	CHECK(result.files.empty());
	CHECK(result.message == leftOut("1, q1"));
	CHECK(scenery.save("nothing more").message == "No changes to save");
}

// traction and event launchers ------------------------------------------------------------------------------------------------

namespace
{

std::string tractionText(std::string const &name, std::string const &points = "0 5 0 0 5 60 0 6 0 0 6 60", std::string const &sections = "1 6")
{
	return "node -1 0 " + name + " traction pwr 3000 100 0.1 cu 10 0 " + points + " " + sections + " 2 0 vis parallel none endtraction\n";
}

std::string launcherText(std::string const &name) { return "node -1 0 " + name + " eventlauncher 1 2 3 10 none 0 event1 end\n"; }

void moveTraction(std::string const &name, glm::dvec3 const &by)
{
	auto &traction{nodeNamed<TTraction>(name)};
	for (auto *point : {&traction.pPoint1, &traction.pPoint2, &traction.pPoint3, &traction.pPoint4})
	{
		*point += by;
	}
	traction.mark_dirty();
}

} // namespace

TEST_CASE("scenery layers save: a traction wire or a launcher with no name whose change can't be written is told of")
{
	Record record{"left_out_unnamed", {}};
	Scenery scenery{record,
	                "traction and launchers with no name",
	                {{"root.scn", "include params.scm 7 end\ninclude params2.scm 7 end\n"}, {"params.scm", tractionText("none") + tractionText("q1")}, {"params2.scm", launcherText("none")}}};
	CHECK(scenery.save("nothing changed").message == "No changes to save");
	nodeNamed<TTraction>("").mark_dirty();
	nodeNamed<TTraction>("q1").mark_dirty();
	nodeNamed<TEventLauncher>("").mark_dirty();
	auto const result{scenery.save("changed")};
	CHECK(result.success);
	CHECK(result.files.empty());
	CHECK(result.message == leftOut("3, (no name), q1, (no name)"));
}

TEST_CASE("scenery layers save: the traction and the event launchers moved with a track")
{
	Record record{"traction", {}};
	{
		Scenery scenery{record,
		                "traction and launchers",
		                {{"root.scn", tractionText("t1") + tractionText("t2", "0 5 0 0 5 60 0 6 0 0 6 60", "1 0") + tractionText("t3") + tractionText("t4") + launcherText("l1") + launcherText("l2") + launcherText("l3") +
		                                  "include params.scm 1 end\ninclude dropped.scm end\ninclude part.inc 1 end\ninclude sub.scm end\n"},
		                 {"params.scm", tractionText("q1") + launcherText("q2") + launcherText("q3") + launcherText("q4") + launcherText("q5") + launcherText("q6")},
		                 {"dropped.scm", tractionText("d1") + launcherText("d2")},
		                 {"part.inc", tractionText("i1") + launcherText("i2")},
		                 {"sub.scm", "origin 10 0 0\nrotate 0 90 0\n" + tractionText("s1") + launcherText("s2")}}};
		for (auto const *name : {"t1", "t2", "q1", "d1", "i1", "s1"})
		{
			moveTraction(name, {0.5, 0.25, 0.125});
		}
		for (auto const *name : {"l1", "d2", "i2", "s2"})
		{
			auto &launcher{nodeNamed<TEventLauncher>(name)};
			launcher.location(launcher.location() + glm::dvec3{0.5, 0.25, 0.125});
			launcher.mark_dirty();
		}
		auto &traction{nodeNamed<TTraction>("t4")};
		Layers.forget(&traction);
		simulation::Traction.purge(&traction);
		auto &launcher{nodeNamed<TEventLauncher>("l3")};
		Layers.forget(&launcher);
		simulation::Events.purge(&launcher);
		REQUIRE(Layers.remove(layerNamed("dropped.scm")));
		scenery.save("moved");
		scenery.save("only what can't be saved left");
		for (auto const *name : {"q2", "q3", "q4", "q5"})
		{
			nodeNamed<TEventLauncher>(name).mark_dirty();
		}
		scenery.save("five nodes which can't be saved");
		nodeNamed<TEventLauncher>("q6").mark_dirty();
		moveTraction("t1", {1.0, 0.0, 0.0});
		scenery.save("six nodes which can't be saved, and one which can");
	}
	compareWithKept(record);
}

// groups ------------------------------------------------------------------------------------------------------------------------

TEST_CASE("scenery layers save: the groups made and dissolved")
{
	Record record{"groups", {}};
	auto const cell{std::string{"node -1 0 c1 memcell 5 0 5 none 1 2 none endmemcell\n"}};
	FileTexts const files{{"root.scn", modelText("m1") + "\n" + modelText("m2") + "\n" + modelText("m3") + "\n" + cell + "include sub.scm end\ninclude params.scm 1 end\ninclude dropped.scm end\ninclude part.inc 1 end\nFirstInit\n"},
	                      {"sub.scm", "origin 10 0 0\nrotate 0 90 0\nscale 2 2 2\n" + modelText("s1") + "\n" + modelText("s2") + "\n"},
	                      {"params.scm", modelText("q1") + "\n"},
	                      {"dropped.scm", modelText("d1") + "\n" + modelText("d2") + "\n"},
	                      {"part.inc", modelText("i1") + "\n"}};
	{
		Scenery scenery{record, "groups", files};
		auto &fresh{placeModel("n1", 1, {7.0, 8.0, 9.0})};
		auto const group{scene::Groups.make({&model("m1"), &nodeNamed<TMemCell>("c1"), &model("i1"), &model("s1"), &model("q1"), &fresh})};
		auto const other{scene::Groups.make({&model("s2"), &model("m2")})};
		scene::Groups.make({});
		scene::Groups.make({&model("d1"), &model("d2")});
		model("m1").location({1.5, 2.0, 3.0});
		REQUIRE(Layers.remove(layerNamed("dropped.scm")));
		scenery.save("made");
		scenery.save("nothing more");
		model("m1").location({2.5, 2.0, 3.0});
		model("s1").location({3.5, 2.0, 3.0});
		model("s2").Scale(1.f);
		scenery.save("the models of the groups moved");
		scene::Groups.dissolve(other);
		scenery.save("one dissolved");
		eraseModel("m1");
		scene::Groups.remove(&fresh);
		scenery.save("one with a model deleted");
		CHECK(false == scene::Groups.group(group).nodes.empty());
	}
	{
		Scenery scenery{record, "loose nodes left where they are", files};
		scene::Groups.dissolve(scene::Groups.make({&model("i1"), &nodeNamed<TMemCell>("c1"), &model("q1"), &model("d1")}));
		REQUIRE(Layers.remove(layerNamed("dropped.scm")));
		scenery.save("dissolved");
	}
	{
		Scenery scenery{record, "a group which can't be written", files};
		breakModel("s1");
		scene::Groups.make({&model("s1")});
		scenery.save("bad text");
	}
	{
		Scenery scenery{record, "a loose model which can't be written", files};
		breakModel("s1");
		scene::Groups.dissolve(scene::Groups.make({&model("s1")}));
		scenery.save("bad text");
	}
	{
		Scenery scenery{record, "a group of a file which is gone", files};
		scene::Groups.make({&model("s1")});
		fs::remove(scenery.path("sub.scm"));
		scenery.save("no file");
	}
	compareWithKept(record);
}

// what stops a save ahead of the files ------------------------------------------------------------------------------------------

TEST_CASE("scenery layers save: files gone, changed by others or with definitions the save can't read")
{
	Record record{"failures", {}};
	auto const cell{std::string{"node -1 0 c1 memcell 5 0 5 none 1 2 none endmemcell\n"}};
	{
		Scenery scenery{record, "no scenario", {{"root.scn", modelText("m1") + "\n"}}};
		fs::remove(scenery.path("root.scn"));
		scenery.save("no file");
	}
	{
		Scenery scenery{record, "scenario changed by another program", {{"root.scn", modelText("m1") + "\n"}}};
		writeFile(scenery.path("root.scn"), "// longer\n" + modelText("m1") + "\n");
		scenery.save("another size");
	}
	{
		Scenery scenery{record, "scenario written again", {{"root.scn", modelText("m1") + "\n"}}};
		fs::last_write_time(scenery.path("root.scn"), fs::last_write_time(scenery.path("root.scn")) - std::chrono::hours{1});
		scenery.save("another time");
	}
	{
		Scenery scenery{record, "a file with a deleted node gone", {{"root.scn", "include sub.scm end\n"}, {"sub.scm", modelText("m1") + "\n"}}};
		eraseModel("m1");
		fs::remove(scenery.path("sub.scm"));
		scenery.save("no file");
	}
	// a node changed in a file which is gone
	std::vector<std::pair<std::string, std::function<void()>>> changes{{modelText("n") + "\n", []() { model("n").location({0.0, 0.0, 0.0}); }},
	                                                                   {"node -1 0 n memcell 5 0 5 none 1 2 none endmemcell\n", []() { nodeNamed<TMemCell>("n").location({0.0, 0.0, 0.0}); }},
	                                                                   {tractionText("n"), []() { nodeNamed<TTraction>("n").mark_dirty(); }},
	                                                                   {launcherText("n"), []() { nodeNamed<TEventLauncher>("n").mark_dirty(); }}};
	for (auto const &kind : writtenKinds())
	{
		changes.emplace_back("node -1 0 n " + kind.entry(1) + '\n', [kind]() { change(kind, "n"); });
	}
	for (auto const &[text, makeChange] : changes)
	{
		Scenery scenery{record, "a file gone", {{"root.scn", "include sub.scm end\n"}, {"sub.scm", text}}};
		makeChange();
		fs::remove(scenery.path("sub.scm"));
		scenery.save("no file");
	}
	// definitions the save doesn't know its way in
	std::vector<std::pair<std::string, std::function<void()>>> const odd{
	    {"node -1 0 n model 1 2 3 0 a.t3d endmodel\n", []() { model("n").location({0.0, 0.0, 0.0}); }},
	    {"node -1 0 n memcell 5 0 5 none 1 endmemcell\n", []() { nodeNamed<TMemCell>("n").location({0.0, 0.0, 0.0}); }},
	    {"node -1 0 n traction pwr 3000 endtraction\n", []() { nodeNamed<TTraction>("n").mark_dirty(); }},
	    {"node -1 0 n eventlauncher 1 2 end\n", []() { nodeNamed<TEventLauncher>("n").mark_dirty(); }},
	    {"origin 1 0 0\n", []() { placeModel("n", 1, {1.0, 2.0, 3.0}).asText = ""; }}};
	for (auto const &[text, makeChange] : odd)
	{
		Scenery scenery{record, "a bad definition", {{"root.scn", text}}};
		makeChange();
		scenery.save("not understood");
	}
	// a package which gives another text than it gave as the scenery was loaded
	std::vector<std::pair<std::string, std::function<void()>>> const inPackages{{modelText("n") + "\n", []() { model("n").location({0.0, 0.0, 0.0}); }}, {launcherText("n"), []() { nodeNamed<TEventLauncher>("n").mark_dirty(); }}};
	for (auto const &[text, makeChange] : inPackages)
	{
		auto const packages{std::make_shared<PackageStore>()};
		packages->texts["root.scn"] = text;
		Scenery scenery{record, "a definition past the end of the file", {{"root.scn", text}}, "root.scn", packages};
		makeChange();
		packages->texts["root.scn"] = "// short\n";
		scenery.save("out of bounds");
		packages->unreadable = true;
		scenery.save("unreadable");
	}
	{
		Scenery scenery{record, "a changed node among the ones written anew", {{"root.scn", modelText("m1") + "\n" + cell}}};
		model("m1").location({0.0, 0.0, 0.0});
		scene::node_blocks const blocks{{"model"}, {{layer_handle{1}, {"// the new ones"}}}};
		scenery.save("conflict", {}, {}, {}, &blocks);
	}
	compareWithKept(record);
}

// the text around a definition taken out -----------------------------------------------------------------------------------------

TEST_CASE("scenery layers save: a definition taken out goes with its line, if it had one")
{
	Record record{"lines", {}};
	auto const one{modelText("a")};
	auto const two{modelText("b")};
	std::vector const texts{
	    one + "\n" + two + "\n",
	    one + "\r\n" + two + "\r\n",
	    "// before\n \t" + one + " \t\n" + two,
	    "// before\r\n" + one,
	    "// before\r\n  " + one + "  ",
	    one + " " + two + "\n// after\n",
	    "time 10 " + one + "\n" + two + "\n",
	    one + " // why\n" + two + " \r",
	    one + "\r" + two + "\r",
	    "// before\n\n" + one + "\n\n" + two + "\n\n// after",
	    one + "\n",
	};
	for (auto const &text : texts)
	{
		for (auto const *which : {"a", "b", "ab"})
		{
			if (text.find(two) == std::string::npos && which != std::string_view{"a"})
			{
				continue;
			}
			Scenery scenery{record, "lines of " + oneLine(text) + " without " + which, {{"root.scn", text}}};
			for (auto const name : std::string_view{which})
			{
				eraseModel(std::string(1, name));
			}
			scenery.save("deleted");
		}
	}
	compareWithKept(record);
}

// marks and blocks -------------------------------------------------------------------------------------------------------------

TEST_CASE("scenery layers save: the marked lines, the statements and the definitions written as a whole")
{
	Record record{"marks", {}};
	FileTexts const files{{"root.scn", "//$p one\n//$c two\n//$p three\n//$a point 1 2\n" + tractionText("t1") + "include sub.scm end\ninclude other.scm end\ninclude params.scm 1 end\ninclude dropped.scm end\n" + modelText("m1") + "\nFirstInit\n"},
	                      {"sub.scm", "//$p sub\n//$a point 3 4\n" + tractionText("t2") + modelText("m2") + "\n" + tractionText("t3")},
	                      {"other.scm", modelText("m3")},
	                      {"params.scm", "//$a point 5 6\n" + modelText("q1") + "\n"},
	                      {"dropped.scm", "//$a point 7 8\n" + modelText("d1") + "\n"}};
	{
		Scenery scenery{record, "marks", files};
		REQUIRE(Layers.remove(layerNamed("dropped.scm")));
		scenery.save("the marks on the letters they had before are moved");
		scenery.save("nothing more");
		Layers.mark(1, "//$p", {"new one", "new two"});
		Layers.mark(layerNamed("sub.scm"), "//$p", {});
		Layers.mark(layerNamed("other.scm"), "//$c", {"first"});
		Layers.mark(layerNamed("dropped.scm"), "//$c", {"nowhere"});
		scenery.save("marked");
		Layers.mark(1, "//$z", {"point 9 9"});
		scenery.save("another mark");
	}
	{
		Scenery scenery{record, "a mark moved and set at once", files};
		Layers.mark(1, "//$z", {"point 9 9"});
		scenery.save("marked");
	}
	{
		Scenery scenery{record, "statements", files};
		scenery.save("everywhere", {"root one", "root two"}, {"trailing one", "trailing two"}, {{layerNamed("other.scm"), {"other one", "other two"}}, {layerNamed("sub.scm"), {}}});
		scenery.save("only at the end of the scenario", {}, {"trailing three"});
	}
	{
		Scenery scenery{record, "definitions written as a whole", files};
		REQUIRE(Layers.remove(layerNamed("dropped.scm")));
		scene::node_blocks const blocks{{"traction"}, {{layer_handle{1}, {"// traction one", "// traction two"}}, {layerNamed("sub.scm"), {}}, {layerNamed("other.scm"), {"// traction three"}}, {layerNamed("dropped.scm"), {"// nowhere"}}}};
		scenery.save("the traction", {}, {}, {}, &blocks);
	}
	{
		Scenery scenery{record, "definitions written as a whole in a file which is gone", files};
		scene::node_blocks const blocks{{"traction"}, {{layerNamed("sub.scm"), {"// traction"}}}};
		fs::remove(scenery.path("sub.scm"));
		scenery.save("the traction", {}, {}, {}, &blocks);
	}
	compareWithKept(record);
}

TEST_CASE("scenery layers save: every line of a filled area is read, and none is left behind as it's written anew")
{
	Record record{"filled area", {}};
	Statements const area{"# areas filled", "area fill1 seed 1", "clear 3.000", "rows 1 0", "points 1", "plants verge1 1 0 0 0.5 0.5 90 1 0", "outline 3 0 0 0 1 0 0 0 0 1", "template node", "end"};
	std::string text{modelText("m1") + "\n"};
	for (auto const &line : area)
		text += "//$u " + line + "\n";
	Scenery scenery{record, "filled area", {{"root.scn", text}}};
	CHECK(Layers.marked(1, "//$u") == area);
	Layers.mark(1, "//$u", {});
	scenery.save("the area taken out");
	CHECK(readFile(scenery.path("root.scn")).find("//$u") == std::string::npos);
}

// includes of templates --------------------------------------------------------------------------------------------------------

TEST_CASE("scenery layers save: the includes of templates placed, changed and removed")
{
	Record record{"includes", {}};
	FileTexts const files{{"root.scn", "include lamp.inc 1 0 0 end\ninclude lamp.inc 2 0 0 end // second\ninclude lamp.inc 3 0 0 end\ninclude sub.scm end\ninclude dropped.scm end\n"},
	                      {"sub.scm", "origin 10 0 0\ninclude lamp.inc 4 0 0 end\n"},
	                      {"dropped.scm", modelText("d1") + "\n"},
	                      {"lamp.inc", "node -1 0 lamp model (p1) (p2) (p3) 0 lamp.t3d none endmodel\n"},
	                      {"start.inc", "FirstInit\n"}};
	{
		Scenery scenery{record, "includes", files};
		auto const sub{layerNamed("sub.scm")};
		scenery.save("nothing changed");
		REQUIRE(Layers.modify(1, "include lamp.inc 11 22 33 end", "other.inc"));
		Layers.removed(2, true);
		CHECK(Layers.place(1, "lamp.inc", "include lamp.inc 5 0 0 end") == 5);
		CHECK(Layers.place(sub, "lamp.inc", "include lamp.inc 6 0 0 end") == 6);
		CHECK(Layers.place(sub, "lamp.inc", "include lamp.inc 7 0 0 end") == 7);
		CHECK(Layers.place(layerNamed("dropped.scm"), "lamp.inc", "include lamp.inc 8 0 0 end") == 8);
		Layers.removed(7, true);
		REQUIRE(Layers.remove(layerNamed("dropped.scm")));
		scenery.save("changed");
		scenery.save("nothing more");
		REQUIRE(Layers.modify(5, "include lamp.inc 55 0 0 end"));
		Layers.removed(4, true);
		scenery.save("changed again");
	}
	{
		Scenery scenery{record, "an include placed for another origin", files};
		CHECK(Layers.place(layerNamed("sub.scm"), "lamp.inc", "include lamp.inc 6 0 0 end") == 5);
		Layers.layer(layerNamed("sub.scm")).context_end.offset.x = 20.0;
		scenery.save("refused");
	}
	compareWithKept(record);
}

// layers -----------------------------------------------------------------------------------------------------------------------

namespace
{

layer_handle createLayer(std::string const &name, layer_handle const parent, std::string const &header = {})
{
	std::string reason;
	auto const layer{Layers.create(name, parent, reason, true, header)};
	INFO(reason);
	REQUIRE(layer != null_handle);
	return layer;
}

void mergeLayer(std::string const &source, std::string const &target)
{
	std::string reason;
	auto const possible{Layers.can_merge(layerNamed(source), layerNamed(target), reason)};
	INFO(source << " into " << target << ": " << reason);
	REQUIRE(possible);
	REQUIRE(Layers.merge(layerNamed(source), layerNamed(target)));
}

} // namespace

TEST_CASE("scenery layers save: the layers created")
{
	Record record{"layers_created", {}};
	{
		Scenery scenery{record, "after the included files", {{"root.scn", "include sub.scm end\r\n" + modelText("m1") + "\r\nFirstInit\r\n"}, {"sub.scm", "// no line end"}}};
		auto const first{createLayer("first", 1)};
		auto const second{createLayer("maps/second.scm", first, "// the second one")};
		auto const third{createLayer("third.scm", layerNamed("sub.scm"))};
		createLayer("fourth.scm", third);
		placeModel("n1", first, {1.0, 2.0, 3.0});
		placeModel("n2", second, {4.0, 5.0, 6.0});
		scenery.save("created");
		scenery.save("nothing more");
		placeModel("n3", first, {7.0, 8.0, 9.0});
		model("n1").location({1.5, 2.0, 3.0});
		eraseModel("n2");
		scenery.save("changed later");
	}
	{
		Scenery scenery{record, "with no included file to go after", {{"root.scn", modelText("m1")}}};
		createLayer("first.scm", 1);
		scenery.save("created");
	}
	{
		Scenery scenery{record, "ahead of the initialization", {{"root.scn", modelText("m1") + "\n  FirstInit\n"}}};
		createLayer("first.scm", 1);
		scenery.save("created");
		eraseModel("m1");
		scenery.save("a model deleted ahead of it");
	}
	{
		Scenery scenery{record, "in a file which is gone", {{"root.scn", "include sub.scm end\n"}, {"sub.scm", "// nothing\n"}}};
		createLayer("first.scm", layerNamed("sub.scm"));
		fs::remove(scenery.path("sub.scm"));
		scenery.save("no file");
	}
	{
		Scenery scenery{record, "created and dropped", {{"root.scn", modelText("m1") + "\n"}}};
		REQUIRE(Layers.remove(createLayer("first.scm", 1)));
		scenery.save("nothing left");
		scenery.save("nothing more");
	}
	compareWithKept(record);
}

TEST_CASE("scenery layers save: the layers merged")
{
	Record record{"layers_merged", {}};
	auto const sub{modelText("s1") + "\n" + modelText("s2") + "\n"};
	// into the file which includes them: the text takes the place of the directive
	std::vector<std::pair<std::string, std::string>> const pairs{
	    {"include sub.scm end\n" + modelText("m1") + "\n", sub},
	    {"include sub.scm end\r\n" + modelText("m1") + "\r\n", modelText("s1") + "\r\n" + modelText("s2") + "\r\n"},
	    {"include sub.scm end\n" + modelText("m1") + "\n", modelText("s1") + "\n" + modelText("s2")},
	    {"include sub.scm end " + modelText("m1") + "\n", modelText("s1") + "\n" + modelText("s2")},
	    {modelText("m1") + "\ninclude sub.scm end", sub},
	};
	for (auto const &[root, text] : pairs)
	{
		Scenery scenery{record, "into " + oneLine(root), {{"root.scn", root}, {"sub.scm", text}}};
		mergeLayer("sub.scm", "root.scn");
		model("s2").location({9.0, 9.0, 9.0});
		scenery.save("merged");
		scenery.save("nothing more");
		model("s1").location({8.0, 8.0, 8.0});
		scenery.save("changed later");
	}
	for (auto const *text : {"\n", "\r\n"})
	{
		Scenery scenery{record, "a file of nothing but a line end", {{"root.scn", "include sub.scm end\n" + modelText("m1") + "\n"}, {"sub.scm", text}}};
		mergeLayer("sub.scm", "root.scn");
		scenery.save("merged");
	}
	{
		Scenery scenery{record,
		                "into a file beside it",
		                {{"root.scn", "include one.scm end\ninclude two.scm end\ninclude three.scm end\n"},
		                 {"one.scm", modelText("a1")},
		                 {"two.scm", "//$p two\n//$a point 1 2\n" + modelText("b1") + "\ninclude deep.scm end\ninclude lamp.inc 1 end\n" + modelText("b2")},
		                 {"three.scm", "//$p three\n" + modelText("c1") + "\n"},
		                 {"deep.scm", modelText("e1") + "\n"},
		                 {"lamp.inc", modelText("i1") + "\n"}}};
		mergeLayer("two.scm", "one.scm");
		mergeLayer("three.scm", "one.scm");
		model("b2").location({9.0, 9.0, 9.0});
		placeModel("n1", layerNamed("two.scm"), {1.0, 1.0, 1.0});
		scenery.save("merged");
		scenery.save("nothing more");
		model("b1").location({8.0, 8.0, 8.0});
		model("e1").location({8.0, 8.0, 8.0});
		scenery.save("changed later");
	}
	{
		Scenery scenery{record, "layers created", {{"root.scn", "include one.scm end\n"}, {"one.scm", modelText("a1") + "\n"}}};
		createLayer("new.scm", 1);
		createLayer("newer.scm", layerNamed("new.scm"));
		placeModel("n1", layerNamed("new.scm"), {1.0, 1.0, 1.0});
		mergeLayer("new.scm", "one.scm");
		mergeLayer("one.scm", "root.scn");
		scenery.save("merged");
	}
	{
		Scenery scenery{record, "with what can't be made to its text", {{"root.scn", "include one.scm end\ninclude two.scm end\n"}, {"one.scm", modelText("a1") + "\n"}, {"two.scm", modelText("b1") + "\n"}}};
		mergeLayer("two.scm", "one.scm");
		eraseModel("b1");
		Layers.mark(layerNamed("two.scm"), "//$p", {});
		// the same definition deleted twice, as two edits of the same place
		auto &copy{placeModel("b2", layerNamed("two.scm"), {1.0, 2.0, 3.0})};
		Layers.track(&copy, {0, 5});
		Layers.forget(&copy);
		simulation::Instances.purge(&copy);
		scenery.save("conflict");
	}
	{
		// each file includes the next one
		FileTexts files{{"root.scn", "include l01.scm end\n"}};
		int const count{34};
		for (int idx{1}; idx <= count; ++idx)
		{
			files[std::format("l{:02}.scm", idx)] = idx < count ? std::format("include l{:02}.scm end\n", idx + 1) : modelText("m1") + "\n";
		}
		Scenery scenery{record, "too deep", files};
		for (int idx{1}; idx <= count; ++idx)
		{
			mergeLayer(std::format("l{:02}.scm", idx), "root.scn");
		}
		CHECK_FALSE(scenery.save("too deep").success);
	}
	compareWithKept(record);
}

TEST_CASE("scenery layers save: the layers removed")
{
	Record record{"layers_removed", {}};
	auto const shape{std::string{"node -1 0 none triangles 7 0 0 0 endtri\n"}};
	FileTexts const files{{"$root.scn", "include one.scm end\n" + modelText("m1") + "\ninclude two.scm end // the second\n"},
	                      {"one.scm", modelText("a1") + "\ninclude deep.scm end\n"},
	                      {"two.scm", shape + modelText("b1") + "\n"},
	                      {"deep.scm", modelText("e1") + "\n"},
	                      {"root.sbt", "the terrain"}};
	Scenery scenery{record, "removed", files, "$root.scn"};
	REQUIRE(Layers.remove(layerNamed("one.scm")));
	model("a1").location({0.0, 0.0, 0.0});
	scenery.save("a file with another in it");
	REQUIRE(Layers.remove(layerNamed("two.scm")));
	scenery.save("a file with the ground");
	scenery.save("nothing more");
	compareWithKept(record);
}

// the scenario initialization -----------------------------------------------------------------------------------------------------

TEST_CASE("scenery layers save: what is added goes ahead of the scenario initialization")
{
	Record record{"initialization", {}};
	auto const vehicles{std::string{"trainset none t 0 0\nendtrainset\n"}};
	std::vector const roots{modelText("m1") + "\nFirstInit\n" + vehicles, modelText("m1") + "\n \tFirstInit\n" + vehicles, "FirstInit\n" + modelText("m1") + "\n", modelText("m1") + " FirstInit\n" + vehicles, modelText("m1") + "\n"};
	for (auto const &root : roots)
	{
		Scenery scenery{record, "additions to " + oneLine(root), {{"root.scn", root}}};
		model("m1").location({1000.0, 2.0, 3.0});
		placeModel("n1", 1, {1.0, 1.0, 1.0});
		scenery.save("added", {"statement"}, {"trailing"});
		placeModel("n2", 1, {2.0, 2.0, 2.0});
		scenery.save("added again");
	}
	FileTexts const files{{"root.scn", "origin 5 0 0\ninclude first.scm end\ninclude second.scm end\n" + vehicles},
	                      {"first.scm", modelText("f1") + "\n"},
	                      {"second.scm", modelText("s1") + "\norigin 1 0 0\nendorigin\nFirstInit\n" + modelText("s2") + "\n"}};
	{
		Scenery scenery{record, "in an included file", files};
		placeModel("n1", 1, {1.0, 1.0, 1.0});
		placeModel("n2", layerNamed("second.scm"), {1.0, 1.0, 1.0});
		scenery.save("added");
	}
	{
		Scenery scenery{record, "in a file merged into the scenario", files};
		mergeLayer("second.scm", "root.scn");
		placeModel("n1", 1, {1.0, 1.0, 1.0});
		scenery.save("merged");
		placeModel("n2", 1, {2.0, 2.0, 2.0});
		scenery.save("added later");
	}
	{
		Scenery scenery{record, "in a file merged into another", files};
		mergeLayer("second.scm", "first.scm");
		placeModel("n1", layerNamed("first.scm"), {1.0, 1.0, 1.0});
		placeModel("n2", 1, {1.0, 1.0, 1.0});
		scenery.save("merged");
		placeModel("n3", layerNamed("first.scm"), {2.0, 2.0, 2.0});
		scenery.save("added later");
	}
	{
		Scenery scenery{record, "in a template", {{"root.scn", modelText("m1") + "\ninclude start.inc end\n" + vehicles}, {"start.inc", "FirstInit\n"}}};
		placeModel("n1", 1, {1.0, 1.0, 1.0});
		scenery.save("added");
		REQUIRE(Layers.modify(1, "include start.inc 1 end"));
		placeModel("n2", 1, {2.0, 2.0, 2.0});
		scenery.save("the include changed");
	}
	compareWithKept(record);
}

// the ground --------------------------------------------------------------------------------------------------------------------

TEST_CASE("scenery layers save: a file which loses its ground is kept beside the new one")
{
	Record record{"ground", {}};
	auto const shape = [](int const material) { return std::format("node -1 0 none triangles {} 0 0 0 endtri\n", material); };
	FileTexts const files{{"root.scn", shape(7) + modelText("m1") + "\ninclude sub.scm end\ninclude other.scm end\n"}, {"sub.scm", shape(7) + shape(8) + shape(7)}, {"other.scm", shape(8) + modelText("m2") + "\n"}, {"root.sbt", "the terrain"}};
	{
		Scenery scenery{record, "ground", files};
		CHECK(Layers.erase_shapes({7}).first == 3);
		model("m2").location({0.0, 0.0, 0.0});
		eraseModel("m1");
		scenery.save("erased");
		scenery.save("nothing more");
	}
	{
		auto withoutTerrain{files};
		withoutTerrain.erase("root.sbt");
		Scenery scenery{record, "ground of a scenery with no binary terrain", withoutTerrain};
		std::set const layers{layerNamed("sub.scm")};
		CHECK(Layers.erase_shapes({7}, &layers).first == 2);
		scenery.save("erased");
	}
	compareWithKept(record);
}

TEST_CASE("scenery layers save: the binary terrain goes with a layer which had a part in it, the unbounded one too")
{
	Record record{"terrain_files", {}}; // compared with nothing kept, the files are looked at here
	auto const shape{std::string{"node -1 0 none triangles 7 0 0 0 endtri\n"}};
	FileTexts const files{{"root.scn", modelText("m1") + "\ninclude ground.scm end\ninclude plain.scm end\n"}, {"ground.scm", shape}, {"plain.scm", modelText("b1") + "\n"}, {"root.sbt", "the terrain"}, {"root.unbounded.sbt", "the terrain"}, {"other.unbounded.sbt", "of another scenery"}};
	Scenery scenery{record, "terrain", files};
	REQUIRE(Layers.remove(layerNamed("plain.scm")));
	scenery.save("a file with no ground");
	CHECK(fs::exists(scenery.path("root.sbt")));
	CHECK(fs::exists(scenery.path("root.unbounded.sbt")));
	REQUIRE(Layers.remove(layerNamed("ground.scm")));
	scenery.save("a file with the ground");
	CHECK_FALSE(fs::exists(scenery.path("root.sbt")));
	CHECK_FALSE(fs::exists(scenery.path("root.unbounded.sbt")));
	CHECK(fs::exists(scenery.path("other.unbounded.sbt")));
}

TEST_CASE("scenery layers save: the binary terrain goes with a change of an include whose template has shapes")
{
	Record record{"terrain_templates", {}}; // compared with nothing kept, the files are looked at here
	FileTexts const files{{"root.scn", "include hill.inc 1 0 0 end\ninclude lamp.inc 2 0 0 end\n"}, {"lamp.inc", modelText("lamp") + "\n"}, {"hill.inc", "include slope.inc end\n"}, {"slope.inc", "node -1 0 none triangles 7 0 0 0 endtri\n"}};
	Scenery scenery{record, "templates", files};
	auto const putTerrain = [&scenery]() { writeFile(scenery.path("root.unbounded.sbt"), "the terrain"); };
	auto const terrainLeft = [&scenery]() { return fs::exists(scenery.path("root.unbounded.sbt")); };

	putTerrain();
	CHECK(Layers.place(1, "lamp.inc", "include lamp.inc 3 0 0 end") != 0);
	scenery.save("a lamp placed");
	CHECK(terrainLeft());

	auto const hill{Layers.place(1, "hill.inc", "include hill.inc 4 0 0 end")};
	REQUIRE(hill != 0);
	scenery.save("a hill placed");
	CHECK_FALSE(terrainLeft());

	putTerrain();
	scenery.save("nothing more");
	CHECK(terrainLeft());

	REQUIRE(Layers.modify(hill, "include hill.inc 5 0 0 end", {}));
	scenery.save("the hill moved");
	CHECK_FALSE(terrainLeft());

	putTerrain();
	Layers.removed(hill, true);
	scenery.save("the hill removed");
	CHECK_FALSE(terrainLeft());
}

// the files written -----------------------------------------------------------------------------------------------------------

TEST_CASE("scenery layers save: the files held by packages, and the faults of writing")
{
	Record record{"writing", {}};
	auto const shape{std::string{"node -1 0 none triangles 7 0 0 0 endtri\n"}};
	FileTexts const files{{"root.scn", shape + modelText("m1") + "\ninclude map.scm end\ninclude one.scm end\ninclude two.scm end\n"}, {"map.scm", modelText("p1") + "\n"}, {"one.scm", modelText("a1") + "\n"}, {"two.scm", shape + modelText("b1") + "\n"}};
	auto const packed = [&files]() {
		auto packages{std::make_shared<PackageStore>()};
		packages->texts["map.scm"] = files.at("map.scm");
		return packages;
	};
	// a change in every file, a new one among them
	auto const changeAll = []() {
		for (auto const *name : {"m1", "p1", "a1", "b1"})
		{
			auto &moved{model(name)};
			moved.location(moved.location() + glm::dvec3{1.0, 0.0, 0.0});
		}
	};
	auto const createNew = []() { placeModel("n1", createLayer("new.scm", layerNamed("one.scm")), {1.0, 1.0, 1.0}); };
	// a file replaced by a folder with something in it: neither copied nor written over
	auto const blockFile = [](Scenery const &scenery, std::string const &name) {
		fs::remove(scenery.path(name));
		writeFile(scenery.path(name) / "inside.txt", "in the way");
	};
	{
		auto const packages{packed()};
		Scenery scenery{record, "a map in a package", files, "root.scn", packages};
		changeAll();
		scenery.save("changed");
		scenery.save("nothing more");
		model("p1").location({5.0, 5.0, 5.0});
		scenery.save("only the map");
	}
	{
		auto const packages{packed()};
		packages->scenarioFailure = "the scenario doesn't hold together";
		Scenery scenery{record, "a scenario the packages don't take", files, "root.scn", packages};
		changeAll();
		scenery.save("refused");
	}
	{
		auto const packages{packed()};
		packages->writeFailure = "the package is read only";
		Scenery scenery{record, "a package which can't be written", files, "root.scn", packages};
		changeAll();
		scenery.save("failed");
		packages->writeFailure.clear();
		scenery.save("tried again");
	}
	{
		Scenery scenery{record, "a file which can't be written", files};
		changeAll();
		fs::create_directories(scenery.path("one.scm.tmp"));
		scenery.save("failed");
		writeFile(scenery.path("two.scm.tmp") / "inside.txt", "in the way");
		scenery.save("failed at another file");
	}
	for (auto const erased : {true, false})
	{
		auto const packages{packed()};
		Scenery scenery{record, erased ? "a file without its ground which can't be copied" : "a file which can't be copied", files, "root.scn", packages};
		changeAll();
		if (erased)
		{
			CHECK(Layers.erase_shapes({7}).first == 2);
		}
		packages->onCheck = [&blockFile, &scenery]() { blockFile(scenery, "two.scm"); };
		scenery.save("failed");
	}
	{
		auto const packages{packed()};
		Scenery scenery{record, "files taken away as they are written", files, "root.scn", packages};
		changeAll();
		CHECK(Layers.erase_shapes({7}).first == 2);
		packages->onCheck = [&scenery]() { fs::remove(scenery.path("two.scm")); };
		scenery.save("saved nevertheless");
	}
	for (auto const *failure : {"", "the package is gone"})
	{
		auto const packages{packed()};
		packages->takeBackFailure = failure;
		Scenery scenery{record, "a file which can't be replaced", files, "root.scn", packages};
		changeAll();
		createNew();
		auto const root{readFile(scenery.path("root.scn"))};
		packages->onWrite = [&blockFile, &scenery]() { blockFile(scenery, "two.scm"); };
		scenery.save("failed");
		CHECK(readFile(scenery.path("root.scn")) == root);
		// put back by hand
		fs::remove_all(scenery.path("two.scm"));
		writeFile(scenery.path("two.scm"), files.at("two.scm"));
		Layers.layer(layerNamed("two.scm")).filetime = fs::last_write_time(scenery.path("two.scm"));
		packages->onWrite = []() { /* nothing in the way now */ };
		scenery.save("tried again");
	}
	{
		auto const packages{packed()};
		Scenery scenery{record, "a new file which can't be put in place", files, "root.scn", packages};
		createNew();
		placeModel("n2", createLayer("newer.scm", 1), {2.0, 2.0, 2.0});
		packages->onWrite = []() { /* only the packages change */ };
		packages->onCheck = [&blockFile, &scenery]() { blockFile(scenery, "newer.scm"); };
		scenery.save("failed");
	}
	{
		auto withCopy{files};
		withCopy["two.scm.bak"] = "an older copy";
		auto const packages{packed()};
		Scenery scenery{record, "a file which can't be replaced, the packages not written", withCopy, "root.scn", packages};
		model("m1").location({0.0, 0.0, 0.0});
		model("b1").location({0.0, 0.0, 0.0});
		createNew();
		packages->onCheck = [&blockFile, &scenery]() { blockFile(scenery, "two.scm"); };
		scenery.save("failed");
	}
	compareWithKept(record);
}
