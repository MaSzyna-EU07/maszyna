#include "stdafx.h"
#include "doctest.h"
#include "editor/editorCommands.hpp"

#include <cstring>
#include <map>
#include <string>

using editor_commands::all;
using editor_commands::command;
using editor_commands::entry;
using editor_commands::held;

TEST_CASE("editor commands: every command has a name, a description, an icon and a key") {
	for (auto const &item : all()) {
		CAPTURE(static_cast<int>(item.id));
		REQUIRE(item.label != nullptr);
		CAPTURE(item.label);
		CHECK(std::strlen(item.label) > 0);
		REQUIRE(item.description != nullptr);
		// a description says more than the name
		CHECK(std::strlen(item.description) > std::strlen(item.label));
		CHECK(item.picture != editor_icons::icon::count);
		// the files of the scenery are opened, their versions saved and committed from the File menu alone, and the editor is left
		// or the simulator quit from the menu and the buttons of the window; the norms and the assumptions of the project have no key
		if (item.id == command::open_scenery || item.id == command::save_version || item.id == command::repository || item.id == command::quit || item.id == command::leave_editor || item.id == command::tracks_norms || item.id == command::project_setup)
			CHECK(item.key.key == 0);
		else
			CHECK(item.key.key != 0);
		CHECK(item.where != 0);
	}
}

TEST_CASE("editor commands: the keys keep to the rules") {
	for (auto const &item : all()) {
		CAPTURE(item.label);
		CAPTURE(editor_commands::text(item.key));
		// a command of the menu alone has no key to keep to them
		if (item.key.key != 0)
			CHECK(editor_commands::allowed(item.key));
	}
	// the main functions alone on F1-F12
	CHECK(editor_commands::text(editor_commands::of(command::help).key) == "F1");
	CHECK(editor_commands::text(editor_commands::of(command::minimap).key) == "F12");
	// F7 is the models, F8 the power lines, ~ the orthophoto, the top view Ctrl+Shift+A and the tracks drawn in it Ctrl+Shift+=
	CHECK(editor_commands::text(editor_commands::of(command::area_models).key) == "F7");
	CHECK(editor_commands::text(editor_commands::of(command::area_power).key) == "F8");
	CHECK(editor_commands::text(editor_commands::of(command::area_geotools).key) == "F10");
	CHECK(editor_commands::text(editor_commands::of(command::orthophoto).key) == "`");
	CHECK(editor_commands::of(command::quit).key.key == 0);
	CHECK(editor_commands::of(command::leave_editor).key.key == 0);
	CHECK(editor_commands::text(editor_commands::of(command::top_view).key) == "Ctrl+Shift+A");
	CHECK(editor_commands::text(editor_commands::of(command::top_view_tracks).key) == "Ctrl+Shift+=");
	CHECK(editor_commands::text(editor_commands::of(command::tracks_lay).key) == "Ctrl+Shift+L");
	CHECK(editor_commands::text(editor_commands::of(command::save).key) == "Ctrl+S");
	CHECK_FALSE(editor_commands::allowed({editor_commands::keys::letter('L'), held::nothing}));
	CHECK_FALSE(editor_commands::allowed({editor_commands::keys::letter('L'), held::ctrl}));
	CHECK(editor_commands::allowed({editor_commands::keys::letter('L'), held::ctrl_shift}));
}

TEST_CASE("editor commands: no two commands share a key where both work") {
	auto const commands{all()};
	for (std::size_t a = 0; a < commands.size(); ++a) {
		for (std::size_t b = a + 1; b < commands.size(); ++b) {
			// two commands of the menu alone share no key: they have none
			if (commands[a].key.key == 0 || false == (commands[a].key == commands[b].key) || (commands[a].where & commands[b].where) == 0)
				continue;
			CAPTURE(commands[a].label);
			CAPTURE(commands[b].label);
			CAPTURE(editor_commands::text(commands[a].key));
			FAIL_CHECK("two commands with one key in one field of work");
		}
	}
}

TEST_CASE("editor commands: no icon stands for two commands") {
	// the first audit: every icon of the table once
	std::map<editor_icons::icon, char const *> used;
	for (auto const &item : all()) {
		CAPTURE(item.label);
		auto const [place, fresh]{used.try_emplace(item.picture, item.label)};
		if (false == fresh)
			CAPTURE(place->second);
		CHECK(fresh);
	}
	// the second audit, the other way round: every icon of the commands is a different one of the atlas
	CHECK(used.size() == all().size());
}

TEST_CASE("editor commands: a key finds its command only where it works") {
	using namespace editor_commands;
	auto const *lay{find(of(command::tracks_lay).key, tracks)};
	REQUIRE(lay != nullptr);
	CHECK(lay->id == command::tracks_lay);
	CHECK(find(of(command::tracks_lay).key, surroundings) == nullptr);
	// the same key does different things in different fields of work
	CHECK(find({keys::letter('P'), held::ctrl_shift}, tracks)->id == command::tracks_profile);
	CHECK(find({keys::letter('P'), held::ctrl_shift}, roads)->id == command::roads_profile);
	CHECK(find({keys::letter('C'), held::ctrl_shift}, catenary)->id == command::catenary_continue);
	CHECK(find({keys::letter('P'), held::ctrl_shift}, power)->id == command::power_wire);
	CHECK(find({keys::letter('S'), held::ctrl_shift}, power)->id == command::power_pole);
	CHECK(find(of(command::power_pole).key, tracks)->id == command::tracks_speed);
	// a ride going on adds its keys to the field of work
	CHECK(find(of(command::ride_way).key, tracks) == nullptr);
	CHECK(find(of(command::ride_way).key, tracks | ride)->id == command::ride_way);
	CHECK(find({}, everywhere) == nullptr);
}

TEST_CASE("editor commands: a key alone stands for its Ctrl+Shift key, as before the table") {
	using editor_commands::from_bare;
	using editor_commands::keys::letter;
	auto const ctrlShift = [](int const key) { return editor_commands::chord{key, held::ctrl_shift}; };
	CHECK(from_bare(letter('K')) == ctrlShift(letter('K')));
	CHECK(from_bare(editor_commands::keys::digit(3)) == ctrlShift(editor_commands::keys::digit(3)));
	CHECK(from_bare(editor_commands::keys::end) == ctrlShift(editor_commands::keys::end));
	// O the top view and V the speed, as they were; A and S stay the camera's
	CHECK(from_bare(letter('O')) == ctrlShift(letter('A')));
	CHECK(from_bare(letter('V')) == ctrlShift(letter('S')));
	CHECK_FALSE(from_bare(letter('A')).has_value());
	CHECK_FALSE(from_bare(letter('S')).has_value());
	CHECK_FALSE(from_bare(editor_commands::keys::function(3)).has_value());
	// the menus show the key alone where it works alone
	CHECK(editor_commands::shown(editor_commands::of(command::tracks_split).key) == "K");
	CHECK(editor_commands::shown(editor_commands::of(command::top_view).key) == "O");
	CHECK(editor_commands::shown(editor_commands::of(command::tracks_speed).key) == "V");
	CHECK(editor_commands::shown(editor_commands::of(command::wireframe).key) == "Ctrl+Shift+O");
	CHECK(editor_commands::shown(editor_commands::of(command::tracks_paste_properties).key) == "Ctrl+Shift+V");
	CHECK(editor_commands::shown(editor_commands::of(command::top_view_tracks).key) == "Ctrl+Shift+=");
	CHECK(editor_commands::shown(editor_commands::of(command::save).key) == "Ctrl+S");
	CHECK(std::string{editor_commands::key_text(command::tracks_lay)} == "L");
}
