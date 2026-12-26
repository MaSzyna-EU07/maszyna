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
#include "scene/scenenodegroups.h"
#include "simulation/simulationstateserializer.h"
#include "world/worldsourceevents.h"
#include "world/worldloadscenario.h"
#include "world/worldsourcerecord.h"
#include "world/worldsourcescenario.h"
#include "world/worldsourcescenery.h"
#include "model/MdlMngr.h"
#include "utilities/Globals.h"
#include "utilities/utilities.h"
#include "world/trees/treepool.h"

#include <algorithm>
#include <array>
#include <condition_variable>
#include <deque>
#include <fstream>
#include <mutex>
#include <thread>
#include <unordered_set>
#include <optional>
#include <span>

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

// a model instance (world_source_scenery::ModelType()), as deserialize_node() reads its words: the ranges and the place as doubles, the
// turns and the scales as floats, the name, the model and the colours in lower case, the skin as written
class model_statement final : public Statement {
public:
	model_statement(Origin const &Where, simulation::state_serializer::model_record Model) : Statement{Where}, model{std::move(Model)} {}

	void Make(Context &Load) override {
		Load.serializer.MakeModel(model, Load.scratchpad, [this]() { return Where().Text(); });
	}
	bool Shows() const override { return model.node.name.empty() || Streamed(model.node.name); }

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
		if (Model.empty() || Model == "none" || Model.starts_with(trees::pool_folder) || Global.test.skip_assets())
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
	std::unordered_set<std::string> named;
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
