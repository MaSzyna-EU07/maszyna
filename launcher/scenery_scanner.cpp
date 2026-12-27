#include "stdafx.h"
#include "scenery_scanner.h"
#include "utilities/utilities.h"
#include "utilities/Logs.h"
#include "physics/vehicletypes.h"
#include "world/scenarioindex.h"
#include "world/worldsource.h"

#include <algorithm>
#include <format>
#include <sstream>
#include <system_error>

namespace
{

// the skin of the vehicle by the name of its file, none for one the vehicle doesn't have
std::shared_ptr<ui::skin_set> skinNamed(ui::vehicle_desc const &Vehicle, std::string_view const Name)
{
	for (const std::shared_ptr<ui::skin_set> &vehicle_skin : Vehicle.matching_skinsets) {
		if (vehicle_skin->skin == Name)
			return vehicle_skin;
	}
	return nullptr;
}

// the couplings as a number above zero: a file writes the ones which aren't parted when shunting below it, as the loader reads them
// (coupling_type() of simulation/simulationstateserializer.cpp)
unsigned int couplingsOf(unsigned int const Written)
{
	auto const number{static_cast<int>(Written)};
	return static_cast<unsigned int>(number < 0 ? (CouplingSet::FromBits(-number) | Coupling::permanent).Bits() : number);
}

} // namespace

std::string trainset_statement(trainset_desc const &Trainset)
{
	std::string set = "trainset ";
	set += Trainset.name + " ";
	set += Trainset.track + " ";
	set += std::format("{:f} ", Trainset.offset);
	set += std::format("{:f}{}", Trainset.velocity, Trainset.reversed ? " reversed\n" : "\n");
	for (const auto &veh : Trainset.vehicles) {
		// a vehicle the bank has no such skin of goes as the file has it: the game may well load it, and tells if it can't
		if (!veh.skin && veh.written.empty()) {
			ErrorLog("trainset contains invalid vehicle " + veh.name);
			continue;
		}

		set += "node -1 0 " + veh.name + " dynamic ";
		if (veh.skin) {
			set += veh.vehicle->path.parent_path().generic_string() + " ";
			set += veh.skin->skin + " ";
			// the whole name: what follows a dot in it is a part of it ("9-107.4"), the path has no extension
			set += veh.vehicle->path.filename().generic_string() + " ";
		}
		else {
			set += veh.written + " ";
		}
		set += std::format("{:f} {} ", veh.offset, veh.drivertype);
		set += std::to_string(veh.coupling);
		if (veh.params.size() > 0)
			set += "." + veh.params;
		set += std::format(" {} ", veh.loadcount);
		if (veh.loadcount > 0)
			set += veh.loadtype + " ";
		set += "enddynamic\n";
	}
	set += Trainset.assignment;
	set += "endtrainset\n";
	return set;
}

scenery_scanner::scenery_scanner(ui::vehicles_bank &bank)
    : bank(bank)
{

}

void scenery_scanner::scan()
{
	std::error_code error;
	for (std::filesystem::directory_iterator f{"scenery", std::filesystem::directory_options::skip_permission_denied, error}, end; f != end; f.increment(error)) {
		std::filesystem::path path(std::filesystem::relative(f->path(), "scenery/", error));
		std::string name;
		try {
			name = path.string();
		}
		catch (std::system_error const &) {
			// a name outside of the code page, which the path can't give as a string on Windows
			continue;
		}

		if (name.empty() || path.filename().string().front() == '$')
			continue;

		if (name.ends_with(".scn"))
			scan_scn(path);
	}
	// the scenarios whose files are gone, stored beside the packages of their maps (world_source::StoreScenario())
	for (auto const &name : world_source::StoredOnlyScenarios("scenery/", [](std::string const &file) { return file; }))
		scan_scn(name);

	std::ranges::sort(scenarios,
	          [](const scenery_desc &a, const scenery_desc &b) { return a.path < b.path; });

	build_categories();
}

void scenery_scanner::scan_scn(std::filesystem::path const &path)
{
	scenarios.emplace_back();
	scenery_desc &desc = scenarios.back();
	desc.path = path;

	std::string file_path = "scenery/" + path.string();

	std::string bytes;
	if (false == world_source::ScenarioText("scenery/", path.generic_string(), [](std::string const &file) { return file; }, bytes))
		ErrorLog("Failed to open file \"" + file_path + "\"");

	// what the index of the scenario holds of it, read alike (world/scenarioindex.h)
	auto const contents{scenario_index::ReadText(bytes, file_path)};
	for (auto const &trainset : contents.trainsets)
		addTrainset(trainset);

	for (auto const &mark : contents.marks)
	{
		// the line //$<letter> <text>
		// one with nothing after the space is left out, but in the description it's an empty line between two paragraphs
		if (mark.text.size() < 3 && mark.text != "d ")
			continue;

		auto const text{mark.text.substr(2)};
		if (mark.text[0] == 'i')
			desc.image_path = "scenery/images/" + text;
		else if (mark.text[0] == 'n')
			desc.name = data_text_to_utf8(text);
		else if (mark.text[0] == 'd')
			desc.description += data_text_to_utf8(text) + '\n';
		else if (mark.text[0] == 'l')
			desc.category = data_text_to_utf8(text);
		else if (mark.text[0] == 'f') {
			std::string lang;
			std::string file;
			std::string label;

			std::istringstream fieldStream(text);
			fieldStream >> lang >> file;
			std::getline(fieldStream, label);

			desc.links.emplace_back(file, data_text_to_utf8(label));
		}
	}
}

void scenery_scanner::addTrainset(scenario_index::Trainset const &read)
{
	scenery_desc &desc = scenarios.back();
	auto &trainset = desc.trainsets.emplace_back();

	trainset.file_bounds = {read.firstLine, read.lastLine};
	trainset.name = read.name;
	trainset.track = read.track;
	trainset.offset = read.offset;
	trainset.velocity = read.velocity;
	trainset.reversed = read.reversed;
	trainset.assignment = read.assignment;
	if (false == read.description.empty())
		trainset.description = data_text_to_utf8(read.description);

	for (auto const &vehicle : read.vehicles) {
		dynamic_desc &dyn = trainset.vehicles.emplace_back();
		dyn.name = vehicle.name;
		dyn.drivertype = vehicle.driver;
		dyn.offset = vehicle.offset;
		dyn.loadtype = vehicle.loadType;
		dyn.loadcount = vehicle.loadCount;
		dyn.coupling = couplingsOf(vehicle.coupling);
		dyn.params = vehicle.parameters;
		dyn.written = std::format("{} {} {}", vehicle.folder, vehicle.skin, vehicle.mmd);

		auto skinfile = ToLower(vehicle.skin);
		erase_extension(skinfile);
		auto datafolder = vehicle.folder;
		replace_slashes(datafolder);
		auto vehicle_path = std::filesystem::path(ToLower(datafolder)) / ToLower(vehicle.mmd);

		auto it = bank.vehicles.find(vehicle_path);
		if (it != bank.vehicles.end()) {
			dyn.vehicle = it->second;
			dyn.skin = skinNamed(*it->second, skinfile);
			if (!dyn.skin && skinfile != "none")
				ErrorLog("skin not found: " + skinfile + ", vehicle type: " + vehicle_path.string() + ", file: " + read.file, logtype::file);
		}
		else {
			ErrorLog("vehicle type not found: " + vehicle_path.string() + ", file: " + read.file, logtype::file);
		}
	}
}

void scenery_scanner::build_categories()
{
	for (auto &desc : scenarios) {
		std::string name = desc.path.stem().string();
		std::string prefix = desc.category;
		// If the scenario does have a category, add it to the list so we can render it later in a group.
		if (!prefix.empty())
			categories[prefix].push_back(&desc);
	}
}
