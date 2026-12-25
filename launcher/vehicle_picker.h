#pragma once

#include "application/uilayer.h"
#include "textures_scanner.h"
#include "utilities/translation.h"

namespace ui {

class vehiclepicker_panel : public ui_panel
{
  public:
	vehiclepicker_panel();

	void render_contents() override;

private:
	bool selectable_image(const char *desc, bool selected, deferred_image *image, const skin_set *pickable = nullptr) const;
	// the rows of the columns: the types, the texture groups or the vehicles of the type, the skins
	void typeRows();
	void groupRows(std::vector<const std::string *> const &Models);
	void vehicleRows(std::vector<std::shared_ptr<const vehicle_desc>> const &Models);
	void skinRows(std::vector<skin_set *> const &Skins);
	// whether the group has a skin for a vehicle of the type selected; Skins: gets those of the group when it's the one selected
	bool groupSkins(std::string const &Group, std::set<std::shared_ptr<vehicle_desc>> const &Vehicles, std::vector<skin_set *> &Skins) const;
	// the texture groups and the vehicles of the type selected; Skins: gets those of the one selected
	std::vector<const std::string *> groupModels(std::vector<skin_set *> &Skins) const;
	std::vector<std::shared_ptr<const vehicle_desc>> vehicleModels(std::vector<skin_set *> &Skins) const;

	vehicle_type selected_type = vehicle_type::none;
	std::shared_ptr<const vehicle_desc> selected_vehicle;
	const std::string *selected_group = nullptr;
	const skin_set *selected_skinset = nullptr;
	bool display_by_groups = true;
	deferred_image placeholder_mini{"textures/mini/other"};
	std::array<char, 128> search_query = { 0 };
	std::map<vehicle_type, std::string> type_names =
	{
		{ vehicle_type::electric_loco, STRN("Electric locos") },
		{ vehicle_type::diesel_loco, STRN("Diesel locos") },
		{ vehicle_type::steam_loco, STRN("Steam locos") },
		{ vehicle_type::railcar, STRN("Railcars") },
		{ vehicle_type::emu, STRN("EMU") },
		{ vehicle_type::utility, STRN("Utility") },
		{ vehicle_type::draisine, STRN("Draisines") },
		{ vehicle_type::tram, STRN("Trams") },
		{ vehicle_type::carriage, STRN("Carriages") },
		{ vehicle_type::truck, STRN("Trucks") },
		{ vehicle_type::bus, STRN("Buses") },
		{ vehicle_type::car, STRN("Cars") },
		{ vehicle_type::man, STRN("People") },
		{ vehicle_type::animal, STRN("Animals") },
		{ vehicle_type::unknown, STRN("Unknown") }
	};

	vehicles_bank bank;

	struct search_info
	{
		enum class search_mode
		{
			TEXT,
			YEAR_MIN,
			YEAR_MAX
		};
		using enum search_mode;

		search_mode mode = TEXT;
		bool alternative = false;
		bool negation = false;

		std::string text;
		int number;
	};

	std::vector<search_info> parse_search_query(const std::string &str) const;
	bool skin_filter(const skin_set *skin, std::vector<search_info> const &info_list) const;
	static bool term_found(const skin_set *skin, const search_info &term);
};
} // namespace ui
