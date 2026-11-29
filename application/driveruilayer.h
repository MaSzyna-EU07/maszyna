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
#include "application/driveruipanels.h"
#include "application/driverhud.h"
#include "application/pausemenu.h"
#include "application/mapscreen.h"
#include "input/command.h"

#include "widgets/vehiclelist.h"
#include "widgets/vehicleparams.h"
#include "widgets/map.h"
#include "widgets/time.h"
#include "widgets/trainingcard.h"
#include "widgets/perfgraphs.h"
#include "widgets/cameraview_extcam.h"

class driver_ui : public ui_layer {

public:
// constructors
    // Keyboard: the keys of the driver, which the menu of the pause lists
    explicit driver_ui( keyboard_input const &Keyboard );
// methods
	void showDebugUI() override;
    // potentially processes provided input key. returns: true if the input was processed, false otherwise
    bool
        on_key( int const Key, int const Action ) override;
    // potentially processes provided mouse movement. returns: true if the input was processed, false otherwise
    bool
        on_cursor_pos( double const Horizontal, double const Vertical ) override;
    // potentially processes provided mouse button. returns: true if the input was processed, false otherwise
    bool
        on_mouse_button( int const Button, int const Action ) override;
    // updates state of UI elements
    void
        update() override;
    // the pause or the map of RmlUi is on
    bool holds_cursor() const override { return m_holdscursor; }
	// the hud of RmlUi shows the hint of the control of the cab under the cursor
	bool shows_tooltip() const override { return m_hudshown; }

protected:
    void render_menu_contents() override;


private:
// methods
    // sets visibility of the cursor
    void
        set_cursor( bool const Visible );
    // render() subclass details
    void
        render_() override;
    // escape, while the map of RmlUi is on and the simulation isn't paused, closes it. returns: the key was taken
    bool
        close_map_on_escape( int const Action );

// members
	drivingaid_panel m_aidpanel { "Driving Aid", false };
	scenario_panel m_scenariopanel { "Scenario", false };
    timetable_panel m_timetablepanel { "Timetable", false };
    debug_panel m_debugpanel { "Debug Data", false };
    transcripts_panel m_transcriptspanel { "Transcripts", true }; // voice transcripts
	trainingcard_panel m_trainingcardpanel;
	perfgraph_panel m_perfgraphpanel;
    bool m_paused { false };

	command_relay m_relay;
	ui::vehiclelist_panel m_vehiclelist { ui::vehiclelist_panel(*this) };
	ui::map_panel m_mappanel;
	ui::time_panel m_timepanel;
	ui::cameraview_panel m_cameraviewpanel;
	driver_hud m_hud; // the driving aid, the timetable and the scenario made with RmlUi, in place of their panels while RmlUi runs
	pause_menu m_pausemenu; // the menu of the pause made with RmlUi, in place of the window of imgui while RmlUi runs
	bool m_pausemenushown { false }; // m_pausemenu shows the pause
	map_screen m_mapscreen { m_mappanel }; // the map over the whole screen made with RmlUi, on Tab while RmlUi runs
	bool m_mapshown { false }; // m_mapscreen is on
	bool m_mapescape { false }; // escape closed the map, its release is taken too
	bool m_holdscursor { false }; // the pause or the map is on, the cursor is seen
	bool m_hudshown { false }; // m_hud shows the parts, and the hint of the control under the cursor
};
