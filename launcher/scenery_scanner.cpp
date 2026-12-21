#include "stdafx.h"
#include "scenery_scanner.h"
#include "utilities/Logs.h"

#include <algorithm>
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

	cParser parser(file_path, cParser::buffer_FILE);
	parser.expandIncludes = false;
	while (!parser.eof()) {
		parser.getTokens();
		if (parser.peek() == "trainset")
			parse_trainset(parser);
	}

	std::ifstream stream(file_path, std::ios_base::binary | std::ios_base::in);

	int line_counter = 0;
	std::string line;
	while (std::getline(stream, line))
	{
		line_counter++;

		if (line.size() < 6 || !line.starts_with("//$"))
			continue;

		if (line[3] == 'i')
			desc.image_path = "scenery/images/" + line.substr(5);
		else if (line[3] == 'n')
			desc.name = data_text_to_utf8(line.substr(5));
		else if (line[3] == 'd')
			desc.description += data_text_to_utf8(line.substr(5)) + '\n';
		else if (line[3] == 'l')
			desc.category = data_text_to_utf8(line.substr(5));
		else if (line[3] == 'f') {
			std::string lang;
			std::string file;
			std::string label;

			std::istringstream fieldStream(line.substr(5));
			fieldStream >> lang >> file;
			std::getline(fieldStream, label);

			desc.links.emplace_back(file, data_text_to_utf8(label));
		}
		else if (line[3] == 'o') {
			for (auto &trainset : desc.trainsets) {
				if (line_counter < trainset.file_bounds.first
				        || line_counter > trainset.file_bounds.second)
					continue;

				trainset.description = data_text_to_utf8(line.substr(5));
			}
		}
	}
}

void scenery_scanner::parse_trainset(cParser &parser)
{
	scenery_desc &desc = scenarios.back();
	desc.trainsets.emplace_back();
	auto &trainset = desc.trainsets.back();

	trainset.file_bounds.first = static_cast<int>(parser.Line());
	parser.getTokens(4);
	parser >> trainset.name >> trainset.track >> trainset.offset >> trainset.velocity;

	parser.getTokens();
	if (parser.peek() == "reversed") {
		trainset.reversed = true;
		parser.getTokens();
	}
	while (parser.peek() == "node") {
		trainset.vehicles.emplace_back();
		dynamic_desc &dyn = trainset.vehicles.back();

		std::string datafolder;
		std::string skinfile;
		std::string mmdfile;
		std::string params;

		parser.getTokens(2); // range_max, range_min
		parser.getTokens(1, false); // name
		parser >> dyn.name;

		if (!parser.expectToken("dynamic"))
			break;

		parser.getTokens(7, false);
		parser >> datafolder >> skinfile >> mmdfile >> dyn.offset >> dyn.drivertype >> params >> dyn.loadcount;

		if (size_t params_pos = params.find('.'); params_pos != -1 && params_pos < params.size()) {
			dyn.params = params.substr(params_pos + 1, -1);
			params.erase(params_pos);
		}

		{
			std::istringstream couplingparser(params);
			couplingparser >> dyn.coupling;
		}

		skinfile = ToLower(skinfile);
		erase_extension(skinfile);
		replace_slashes(datafolder);
		auto vehicle_path = std::filesystem::path(ToLower(datafolder)) / ToLower(mmdfile);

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
				ErrorLog("skin not found: " + skinfile + ", vehicle type: " + vehicle_path.string() + ", file: " + parser.Name(), logtype::file);
		}
		else {
			ErrorLog("vehicle type not found: " + vehicle_path.string() + ", file: " + parser.Name(), logtype::file);
		}

		parser.getTokens();
		if (parser.peek() != "enddynamic") {
			parser >> dyn.loadtype;
			parser.getTokens();
		}

		parser.getTokens();
	}

	trainset.file_bounds.second = static_cast<int>(parser.Line());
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
