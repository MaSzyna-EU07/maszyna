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
#include "utilities/Classes.h"
#include "physics/vehicletypes.h"
#include "rendering/renderer.h"

#include "utilities/Globals.h"

class TDynamicObject;
class TController;

// HUD overlay configuration; the layout values live in Global.gui_hud and are persisted in
// the HUD's own config file (hud.ini); the parsers of hud.ini in driveruipanels.cpp read and write it
namespace hudcfg {

using settings = global_settings::hud_config;

// HUD display modes (chosen in the Mode windows menu): 0 = Standard (read-only rendering of whatever
// Custom was configured to show), 1 = Custom (draggable, resizable, per-item checkboxes), 2 = Off
enum hud_mode : int {
    standard = 0,
    custom = 1,
    off = 2,
};

// vehicle-dependent capabilities used to grey out items the current vehicle does not have
struct vehicle_caps {
    bool ed        { true };  // dedicated ED handle (electrodynamic splitFromPneumatic, EP09 excluded)
    bool shunt     { true };  // field-weakening controller (DC series with SCPN)
    bool doors     { true };  // passenger doors (EMU/DMU)
    bool speedctrl { true };  // cruise control (tempomat) fitted
};

// registry of every displayable HUD data item. stable string ids are used for persistence
// (hud.ini) and as the extension point for future developers: adding a row here makes the
// datum appear in the customisation window; the panel still has to draw it under an item_visible() check
struct hud_item {
    char const *id;        // stable key; persisted as gui.hud.custom "<id>,<id>,..."
    char const *name;      // display name; STR_C() translation key (falls back to the literal)
    int         group;     // 0 = main panel (the only group left; kept for future panels)
    bool        default_on;
};

// the live settings the renderer reads
settings const &get();
// shared live visibility: set from the Mode windows menu, read by the HUD panels
void set_panels( ui_panel *Panel );
// the customisation window; entering the Custom mode opens it automatically
void set_custom_window( ui_panel *Panel );
// master switch over the overlay; set_panels() seeds it from gui.hud.enabled
void set_visible( bool Show );
// display modes; set from the Mode windows menu, persisted as gui.hud.mode
int mode();
int mode_count();   // how many modes mode_name() accepts (3)
void set_mode( int Mode );
char const *mode_name( int Mode );
// main panel group switch (can only be changed in Custom mode, applies in both)
bool panel_group();
void set_panel_group( bool On );
// mode-name feedback toast in seconds (drawn on the HUD panel while > 0; switching to Off
// closes the panel, so that change shows no toast)
float toast();
void update_toast( float DeltaTime );
// item registry lookup / effective visibility for the current mode
int item_count();
hud_item const &item_by_index( int Index );
bool item_visible( char const *Id );
// vehicle-dependent availability (false = the vehicle has no such system):
// e.g. EU07 has no ED handle, so the "Dynamic brake" item is greyed out in the window
bool item_available( char const *Id, vehicle_caps const &Caps );
// Custom-mode checkbox state; writes back to gui.hud.custom
bool custom_checked( char const *Id );
void set_custom_item( char const *Id, bool Checked );
// effective main-panel size in window pixels (layout * res_scale()); the height is the configured
// panel height or the measured layout, capped at 80% of the screen - it does not grow with the rows
int main_panel_width();
int main_panel_height();
// drag state: while dragging the update() anchor is suspended
bool dragging();
void set_dragging( bool Drag );
// free positioning (called when a drag ends)
void set_panel_pos( int X, int Y );

}

class drivingaid_panel : public ui_expandable_panel {

public:
    drivingaid_panel( std::string const &Name, bool const Isopen )
        : ui_expandable_panel( Name, Isopen )
    {}

    void update() override;
    void render_contents() override;

private:
// members
    std::array<char, 256> m_buffer;
    // the broken coupler next to the camera, which the panel offers to repair: the vehicle and its end
    TDynamicObject const *m_brokenvehicle { nullptr };
    VehicleEnd m_brokenend { VehicleEnd::front };
};

class timetable_panel : public ui_expandable_panel {

public:
    timetable_panel( std::string const &Name, bool const Isopen )
        : ui_expandable_panel( Name, Isopen ) {}

    void update() override;
    void render() override;

private:
    // members
    std::array<char, 256> m_buffer;
    std::vector<text_line> m_tablelines;
};

class scenario_panel : public ui_panel {

public:
    scenario_panel( std::string const &Name, bool const Isopen )
        : ui_panel( Name, Isopen ) {}

    void update() override;
    void render() override;

    bool is_expanded{ false };

private:
// members
	TDynamicObject const *m_nearest { nullptr };
};

class debug_panel : public ui_panel {

public:
    debug_panel( std::string const &Name, bool const Isopen )
        : ui_panel( Name, Isopen ) {
        m_eventsearch.fill( 0 ); }

    void update() override;
	void render() override;

private:
//  types
    struct input_data {
        TTrain const *train;
        TDynamicObject const *controlled;
        TCamera const *camera;
        TDynamicObject const *vehicle;
        physics::Vehicle *physics;
        TController const *mechanik;
    };
// methods
    // generate and send section data to provided output
    void update_section_vehicle( std::vector<text_line> &Output );
    void update_section_engine( std::vector<text_line> &Output ) const;
    void update_section_ai( std::vector<text_line> &Output ) const;
    void update_section_scantable( std::vector<text_line> &Output ) const;
    void update_section_scenario( std::vector<text_line> &Output ) const;
    void update_section_eventqueue( std::vector<text_line> &Output );
    void update_section_powergrid( std::vector<text_line> &Output ) const;
    void update_section_camera( std::vector<text_line> &Output ) const;
    void update_section_renderer( std::vector<text_line> &Output );
    // the coupler nearest to the camera, and the state of its coupling
    void update_section_coupler( std::vector<text_line> &Output );
#ifdef WITH_UART
    void update_section_uart( std::vector<text_line> &Output ) const;
#endif
    // section update helpers
    std::string update_vehicle_coupler( VehicleEnd const Side );
    std::string update_vehicle_brake() const;
    // renders provided lines, under specified collapsing header
    bool render_section( std::string const &Header, std::vector<text_line> const &Lines );
    bool render_section( std::vector<text_line> const &Lines ) const;
    bool render_section_scenario();
    bool render_section_eventqueue();
    bool render_section_renderer();
    // the coupler section, with the parameters of the physical model to try out in the debug mode
    bool render_section_coupler();
    bool render_section_settings() const;
	bool render_section_developer() const;
	    // members
    std::array<char, 1024> m_buffer;
    std::array<char, 128> m_eventsearch;
    input_data m_input;
    std::vector<text_line> m_vehiclelines;
    std::vector<text_line> m_enginelines;
    std::vector<text_line> m_ailines;
    std::vector<text_line> m_scantablelines;
    std::vector<text_line> m_cameralines;
    std::vector<text_line> m_scenariolines;
    std::vector<text_line> m_eventqueuelines;
    std::vector<text_line> m_powergridlines;
    std::vector<text_line> m_rendererlines;
    std::vector<gfx_renderer::info_section> m_renderersections; // the data of the renderer, each part under a header of its own
    std::vector<text_line> m_uartlines;
    std::vector<text_line> m_couplerlines;
    // the coupler nearest to the camera
    struct coupler_pick {
        TDynamicObject const *vehicle { nullptr };
        VehicleEnd end { VehicleEnd::front };
    };
    coupler_pick m_coupler;
    bool m_couplerbothends { true }; // changes to the parameters apply to the end of the other vehicle of the pair too

	double last_time = std::numeric_limits<double>::quiet_NaN();

	struct graph_data
	{
		double last_val = 0.0;
		std::array<float, 150> data = { 0.0f };
		size_t pos = 0;
		float range = 25.0f;

		void update(float data);
		void render();
	};
	graph_data AccN_jerk_graph;
	graph_data AccN_acc_graph;
	float last_AccN;


    bool m_eventqueueactivevehicleonly { false };
};

class transcripts_panel : public ui_panel {

public:
    transcripts_panel( std::string const &Name, bool const Isopen )
        : ui_panel( Name, Isopen ) {}

    void update() override;
	void render() override;
};

// heads-up display: semi-transparent overlay with big speed readout, direction arrows and gradient triangles.
// drawn as a borderless panel: click-through, corner-anchored and fixed-size in Standard mode,
// draggable and resizable in Custom mode
class hud_panel : public ui_panel {

public:
    hud_panel( std::string const &Name, bool const Isopen )
        : ui_panel( Name, Isopen )
    {
        no_title_bar = true;
        window_flags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoScrollbar
                     | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing;
    }

    // custom render: sized to the configured layout (main_panel_width()/height()) until the player grabs
    // the resize grip
    void render() override;
    void update() override;
    void render_contents() override;

private:
// members
    glm::vec4 m_speedcolor { 0.70f, 0.88f, 1.00f, 1.00f };
    bool m_manual_size { false }; // true once the player resizes the panel: the layout size is no longer forced on it
    bool m_dragging { false };    // true while the player drags the panel (per instance)
    // display size (Global.fb_size) seen by the last update(); a change of it is the only event
    // that re-fits a stored position to the screen. (-1,-1) means "not seen yet" -> first frame
    glm::vec2 m_last_fb { -1.0f, -1.0f };
};

// custom HUD configuration window: same style as the other internal windows (draggable,
// closable with the X). closing it does NOT hide the HUD - the overlay keeps showing per
// the checked items until the mode is changed in the Mode windows menu again
class hud_custom_panel : public ui_panel {

public:
    hud_custom_panel( std::string const &Name, bool const Isopen )
        : ui_panel( Name, Isopen )
    {
        size_min = { 340, 240 };
        size_max = { 560, 1000000 };
    }

    void update() override;
    void render_contents() override;
};
