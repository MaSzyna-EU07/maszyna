/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/applicationmode.h"
#include "simulation/simulation.h"

class scenarioloader_ui;

class scenarioloader_mode : public application_mode {
	std::shared_ptr<simulation::deserializer_state> state;
	std::chrono::system_clock::time_point timestart;
	// the loading screen was drawn, the loading may start
	bool m_shown{false};
	// the scenery is loaded: the loading screen kept while the renderer prepares the programs (gfx_renderer::Prewarm_Shaders())
	int m_closing{0};
	// the geometry of the streamed models around the start asked for, when, and how many loads it took (modelstreaming)
	bool m_geometryasked{false};
	std::chrono::steady_clock::time_point m_geometrystart;
	std::size_t m_geometrytotal{0};

	scenarioloader_ui &loadingScreen() const;
	// the geometry of the streamed models around the start loaded before the simulation starts. returns: whether it's done
	bool geometry_ready();
	// the programs of the materials and the geometry around the start made ready behind the loading screen, then on to the simulation
	void prepare_graphics();
	// opens the scenario. returns: whether its loading goes on; without it the run is over, or the launcher is back
	bool open_scenario();
	// the scenario which couldn't be loaded let go of: the end of a test run, told as Testreason, or back to the launcher
	void give_up(char const *Testreason);
	// --build-caches: the scenery was loaded for its caches only, the run ends with what became of them
	void finish_cache_build();
	// shows on the loading screen that the server of the network game keeps refusing this client, or hides it
	void show_refusal() const;

public:
// constructors
    scenarioloader_mode();
// methods
    // initializes internal data structures of the mode. returns: true on success, false otherwise
    bool init() override;
    // mode-specific update of simulation data. returns: false on error, true otherwise
    bool update() override;
    // maintenance method, called when the mode is activated
    void enter() override;
    // maintenance method, called when the mode is deactivated
    void exit() override;
    // input handlers
    void on_key( int const Key, int const Scancode, int const Action, int const Mods ) override { /* no input while loading */ }
    void on_cursor_pos( double const Horizontal, double const Vertical ) override { /* no input while loading */ }
    void on_mouse_button( int const Button, int const Action, int const Mods ) override { /* no input while loading */ }
	void on_scroll( double const Xoffset, double const Yoffset ) override { /* no input while loading */ }
	void on_window_resize( int w, int h ) override { /* no input while loading */ }
    void on_event_poll() override { /* no input while loading */ }
    bool is_command_processor() const override;
    // the loading screen kept over the whole of the main window. returns: whether it draws itself, on a thread of its own
    bool keep_screen() const;
    // the loading screen fading over the first frames of the simulation, drawn into the frame of its interface
    void fade_out() const;
};
