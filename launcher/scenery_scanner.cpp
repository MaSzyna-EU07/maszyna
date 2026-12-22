#include "stdafx.h"
#include "scenery_scanner.h"
#include "utilities/Logs.h"
#include "world/scenarioindex.h"
#include "world/worldsource.h"

#include <algorithm>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string_view>
#include <system_error>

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
	// the scenarios whose files are gone, stored beside the packages of their maps (world_source::StoreScenario()): source/files/<name>.eu07
	constexpr std::string_view stored{".scn.eu07"};
	for (std::filesystem::directory_iterator f{"scenery/source/files", std::filesystem::directory_options::skip_permission_denied, error}, end; f != end; f.increment(error)) {
		std::string name;
		try {
			name = f->path().filename().string();
		}
		catch (std::system_error const &) {
			continue;
		}
		if (false == f->is_regular_file(error) || false == name.ends_with(stored) || name.front() == '$')
			continue;
		name.resize(name.size() - stored.size() + 4);
		if (std::filesystem::exists("scenery/" + name, error))
			continue;
		scan_scn(name);
	}

	std::ranges::sort(scenarios,
	          [](const scenery_desc &a, const scenery_desc &b) { return a.path < b.path; });

	build_categories();
}

void scenery_scanner::scan_scn(std::filesystem::path path)
{
	scenarios.emplace_back();
	scenery_desc &desc = scenarios.back();
	desc.path = path;

	std::string file_path = "scenery/" + path.string();

	std::string bytes;
	if (std::ifstream stream{file_path, std::ios_base::binary | std::ios_base::in}; stream.is_open())
		bytes.assign(std::istreambuf_iterator<char>{stream}, std::istreambuf_iterator<char>{});
	else if (false == world_source::ReadStoredFile(world_source::StoredFileName("scenery/", file_path), bytes))
		ErrorLog("Failed to open file \"" + file_path + "\"");

	// what the index of the scenario holds of it, read alike (world/scenarioindex.h)
	auto const contents{scenario_index::ReadText(bytes, file_path)};
	for (auto const &trainset : contents.trainsets)
		addTrainset(trainset);

	for (auto const &mark : contents.marks)
	{
		// the line //$<letter> <text>
		if (mark.text.size() < 3)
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
	if (false == read.description.empty())
		trainset.description = data_text_to_utf8(read.description);

	for (auto const &vehicle : read.vehicles) {
		dynamic_desc &dyn = trainset.vehicles.emplace_back();
		dyn.name = vehicle.name;
		dyn.drivertype = vehicle.driver;
		dyn.offset = vehicle.offset;
		dyn.loadtype = vehicle.loadType;
		dyn.loadcount = vehicle.loadCount;
		dyn.coupling = vehicle.coupling;
		dyn.params = vehicle.parameters;

		auto skinfile = ToLower(vehicle.skin);
		erase_extension(skinfile);
		auto datafolder = vehicle.folder;
		replace_slashes(datafolder);
		auto vehicle_path = std::filesystem::path(ToLower(datafolder)) / ToLower(vehicle.mmd);

		auto it = bank.vehicles.find(vehicle_path);
		if (it != bank.vehicles.end()) {
			dyn.vehicle = it->second;
			bool found = false;

			for (const std::shared_ptr<ui::skin_set> &vehicle_skin : it->second->matching_skinsets) {
				if (vehicle_skin->skin != skinfile)
					continue;

				dyn.skin = vehicle_skin;
				found = true;
				break;
			}
			if (!found && skinfile != "none")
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
