/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/uilayer.h"
#include "simulation/simulationsnapshotlist.h"

#include <string>
#include <vector>

namespace ui
{

// the list of the saved games: loads one, or deletes its file
class savedgames_panel : public ui_panel
{
  public:
	savedgames_panel();

	void render_contents() override;
	// reads the folder of the saved games anew
	void refresh();

  private:
	void draw_list();
	void draw_row(int Index);
	void draw_details();
	void draw_delete_window();
	void draw_failure_window();
	void load(simulation::snapshot::saved_game const &Game);
	simulation::snapshot::saved_game const *selected() const;

	std::vector<simulation::snapshot::saved_game> m_games;
	int m_selected{0};
	std::string m_failure; // what the window of the saved game which couldn't be loaded or deleted says
	bool m_failed{false}; // that window is to open
};

// the window of a saved game which wasn't loaded, as its scenery isn't what it was (simulation::snapshot::saved_game_refused()), drawn
// over the simulation standing at the start of the scenario
void draw_refused_saved_game();
// the window of a saved game which was loaded though its scenery has changed (simulation::snapshot::saved_game_scenery_changed()), drawn
// over the paused simulation until the player goes on
void draw_changed_saved_game();

// the part of the window of the pause which saves the game, and asks before it's left for the list of the saved games
class pause_saving
{
  public:
	// draws the two buttons, as wide as given, with what became of the last save under the first one, and the question while it's open
	void draw(float Width);
	// whether the question is open: the keys of the window of the pause are its own then
	bool asking() const { return m_asking; }

  private:
	void draw_state(float Width) const;
	void draw_question();

	bool m_asking{false};
	bool m_leaving{false}; // for the list, once the game is saved
	bool m_failed{false}; // the game couldn't be started again
};

} // namespace ui
