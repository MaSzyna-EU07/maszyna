#pragma once

#include <filesystem>
#include "interfaces/ITexture.h"
#include "textures_scanner.h"
#include "world/scenarioindex.h"

struct dynamic_desc {
	std::string name;
	std::string drivertype = "nobody";

	float offset;
	std::string loadtype = "none";
	int loadcount;

	unsigned int coupling;
	std::string params;

	std::shared_ptr<ui::vehicle_desc> vehicle;
	std::shared_ptr<ui::skin_set> skin;
	// the folder, the skin and the .mmd as the scenario file has them, for a vehicle whose skin the bank doesn't know; none for one put
	// in by the player
	std::string written;
};

struct trainset_desc {
	std::pair<int, int> file_bounds;

	std::string description;

	std::string name;
	std::string track;

	float offset { 0.f };
	float velocity { 0.f };
	bool reversed { false };

	std::vector<dynamic_desc> vehicles;

	// the task of the driver, its section of the scenario file as written there (scenario_index::Trainset): it's of the trainset, not of
	// its vehicles, so it stays when they are changed
	std::string assignment;
};

// the trainset as the game reads it in place of the one of the scenario file (global_settings::trainset_overrides)
std::string trainset_statement(trainset_desc const &Trainset);

struct scenery_desc {
	std::filesystem::path path;
	std::string name;
	std::string description;
	std::string category;
	std::string image_path;
	texture_handle image = 0;

	std::vector<std::pair<std::string, std::string>> links;
	std::vector<trainset_desc> trainsets;

	std::string title() const {
		if (!name.empty())
			return name;
		else
			return path.stem().string();
	}
};

class scenery_scanner {
public:
	explicit scenery_scanner(ui::vehicles_bank &bank);

	std::vector<scenery_desc> &Scenarios() { return scenarios; }
	std::map<std::string, std::vector<scenery_desc*>, std::less<>> const &Categories() const { return categories; }

	void scan();

private:
	void scan_scn(std::filesystem::path const &path);
	void addTrainset(scenario_index::Trainset const &read);
	void build_categories();

	ui::vehicles_bank &bank;
	std::vector<scenery_desc> scenarios;
	std::map<std::string, std::vector<scenery_desc*>, std::less<>> categories;
};
