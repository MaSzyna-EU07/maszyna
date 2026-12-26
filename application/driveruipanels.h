/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/timetablecardview.h"
#include "application/uilayer.h"
#include "utilities/Classes.h"
#include "physics/vehicletypes.h"
#include "rendering/renderer.h"

#include <memory>
#include <optional>

class drivingaid_panel : public ui_expandable_panel {

public:
    drivingaid_panel( std::string const &Name, bool const Isopen )
        : ui_expandable_panel( Name, Isopen )
    {}

    void update() override;
    void render() override;
    void render_contents() override;

private:
// methods
    // what the expanded panel adds to the line of the throttle, and to that of the alerter
    std::string speed_details( TDynamicObject const &Vehicle, TController const &Owner );
    std::string stop_details( TController const &Owner );
    ImVec2 repair_size() const;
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
    // methods
    // the color the table shows the station the train makes for, or stands at, with
    glm::vec4 stationColor( TController const &Owner, TDynamicObject const &Vehicle ) const;
    void renderCard();
    void add_consist_lines( TController const &Owner );
    void add_station_lines( TController const &Owner, TDynamicObject const &Vehicle, int Station );
    // members
    std::array<char, 256> m_buffer;
    std::vector<text_line> m_tablelines;
    // the timetable drawn as a card, when it has one: the card takes the place of the table
    std::shared_ptr<timetable::Card const> m_card;
    int m_cardstation { 0 };
    std::optional<glm::vec3> m_cardcolor; // of the state the train is in at the station, if it is in one
    TimetableCardView m_cardview;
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
    void add_vehicle_state( std::vector<text_line> &Output );
    void add_vehicle_devices( std::vector<text_line> &Output );
    void add_vehicle_controllers( std::vector<text_line> &Output );
    void add_vehicle_brakes( std::vector<text_line> &Output );
    void add_vehicle_motion( std::vector<text_line> &Output );
    void add_vehicle_power( std::vector<text_line> &Output );
    void update_section_engine( std::vector<text_line> &Output ) const;
    void add_inverter_lines( std::vector<text_line> &Output ) const;
    void add_genset_lines( std::vector<text_line> &Output ) const;
    void add_diesel_lines( std::vector<text_line> &Output ) const;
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
#ifdef WITH_HARDWARE_PROTOCOL_V2
    void update_section_hardware( std::vector<text_line> &Output );
    // interactive part of the hardware section: connect, disconnect, diagnostics
    void render_section_hardware();
    // message box a controller asked the simulator to show; rendered as its own window
    void render_hardware_prompt();
#endif
    // section update helpers
    std::string update_vehicle_coupler( VehicleEnd const Side );
    std::string update_vehicle_brake() const;
    // renders provided lines, under specified collapsing header
    bool render_section( std::string const &Header, std::vector<text_line> const &Lines ) const;
    bool render_section( std::vector<text_line> const &Lines ) const;
    bool render_section_scenario() const;
    bool render_section_eventqueue();
    bool render_section_renderer() const;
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
#ifdef WITH_HARDWARE_PROTOCOL_V2
    std::vector<text_line> m_hardwarelines;
    // debug panel state for the hardware protocol section
    std::vector<int> m_hardwarefunction; // selected diagnostic function, per link
    std::vector<char const *> m_hardwareports; // port names for the combo, valid for one frame
    std::vector<std::string> m_hardwareportnames;
    int m_hardwareport { -1 };
    int m_hardwarebaud { 4 }; // 115200
#endif

	double last_time = std::numeric_limits<double>::quiet_NaN();

	struct graph_data
	{
		double last_val = 0.0;
		std::array<float, 150> data = { 0.0f };
		size_t next = 0; // the place in data of the next value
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
