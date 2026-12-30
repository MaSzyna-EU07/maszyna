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

#include "input/driverkeyboardinput.h"
#include "input/drivermouseinput.h"
#include "input/gamepadinput.h"
#include "Console/Console.h"
#include "vehicle/Camera.h"
#include "application/consistviews.h"
#include "audio/railsinging.h"
#include "utilities/Classes.h"
#include "utilities/motiontelemetry.h"
#ifdef WITH_UART
#include "utilities/uart.h"
#endif
#ifdef WITH_HARDWARE_PROTOCOL_V2
#include "hardware/hardware_manager.h"
#include "hardware/mqtt/mqttinterface.h"
#endif
#ifdef WITH_ZMQ
#include "input/zmq_input.h"
#endif

class driver_mode : public application_mode {

public:
// constructors
    driver_mode();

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
    void on_key( int Key, int Scancode, int Action, int Mods ) override;
    void on_cursor_pos( double Horizontal, double Vertical ) override;
    void on_mouse_button( int Button, int Action, int Mods ) override;
    void on_scroll( double Xoffset, double Yoffset ) override;
	void on_window_resize( int w, int h ) override { /* nothing depends on the size of the window */ }
    void on_event_poll() override;
    bool is_command_processor() const override;
    void begin_render() override;
    void end_render() override;
    // the editor opened over this mode. push_mode() doesn't call exit() of the mode it covers, so the singing of the rails is
    // stopped here: its loops would go on playing in the editor, and the scenery may change there
    void push_editor(); // also when a quit finds the editor beneath with changes not saved

private:
    void update_simulation(double deltatime);
    void update_simulation_fixed(double Deltatime);
    // physics.fixedstep in this session
    static bool fixed_step_on();
    // the smoke and the other particles
    void update_particles();

// types
    enum view {
        consistfront,
        consistrear,
        bogie,
        driveby,
        // the views of consist_views (eu07/maszyna#551), left out of the cycle with consistviews off in eu07.ini
        orbit,
        shunting,
        coupling,
        trackside,
        count_
    };

    struct view_config {
        TDynamicObject const *owner { nullptr };
        glm::vec3 offset {};
        glm::vec3 angle {};
    };

    struct drivermode_input {

        gamepad_input gamepad;
        drivermouse_input mouse;
        glm::dvec2 mouse_pickmodepos; // stores last mouse position in control picking mode
        driverkeyboard_input keyboard;
#ifdef _WIN32
        Console console;
#endif
#ifdef WITH_UART
        std::unique_ptr<uart_input> uart;
#endif
#ifdef WITH_HARDWARE_PROTOCOL_V2
        std::unique_ptr<hardware::hardware_manager> hardware;
        std::unique_ptr<hardware::MqttInterface> mqtt;
#endif
#ifdef WITH_ZMQ
        std::unique_ptr<zmq_input> zmq;
#endif
        std::unique_ptr<motiontelemetry> telemetry;

        bool init();
        void close_mqtt() const; // the player leaves the drive
        void poll();
        std::string
            binding_hints( std::pair<user_command, user_command> const &Commands ) const;
        std::pair<user_command, user_command>
            command_fallback( user_command const Command ) const;
    };

// methods
    void update_camera( const double Deltatime );
    // the camera turned level: towards the vehicle controlled or the nearest one when it's free
    void resetCamera( TDynamicObject const *Controlled );
    // the regular camera moved by the keys, within the cab when it's there
    void moveCamera();
    // the camera put at the mirror of the cab, at the shaking vehicle it's bound to
    void placeMirrorView( TDynamicObject const &Controlled );
    void placeOwnerView();
    double shake_fraction() const;
    // handles vehicle change flag
    void OnKeyDown( int cKey );
    void use_free_camera( int const i );
    void enter_nearest_vehicle();
    void change_vehicle();
    void note_camera() const;
    void update_tooltip();
    void show_control_tooltip( TTrain const &Train );
    void InOutKey();
    void CabView();
    void ExternalView();
    // the camera bound to the vehicle as it was last in this view, or by default at the offset, turned by the yaw in degrees
    void bindCamera( TDynamicObject *Owner, glm::vec3 const &Offset, double const Yaw );
    void DistantView( bool const Near = false );
    // whether the camera shows one of the views of consist_views now
    bool consist_view_active() const;
    // the offset of the camera of the views fixed to a vehicle, kept out of its body; as it is in the other views and in the debug mode
    glm::vec3 clamp_outside( glm::vec3 const &Offset ) const;
    // places the camera of the view of consist_views for the frame
    void update_consist_view( double const Deltatime );
	void set_picking( bool const Picking );
	// the free camera moved to Location, out of the cab if it was in it, looking the way it did
	void teleport_camera( glm::dvec3 const &Location );

// members
    drivermode_input m_input;
    TCamera Camera;
    TCamera DebugCamera;
    int m_externalviewmode { view::consistfront }; // selected external view mode
	bool m_externalview { true };
    std::array<view_config, view::count_> m_externalviewconfigs;
    consist_views m_consistviews; // the orbit, shunting, coupling and trackside views
    TDynamicObject *pDynamicNearest { nullptr }; // vehicle nearest to the active camera. GE#628: move to camera
    double fTime50Hz { 0.0 }; // bufor czasu dla komunikacji z PoKeys
    double const m_primaryupdaterate { 1.0 / 100.0 };
    double const m_secondaryupdaterate { 1.0 / 50.0 };
    double m_secondaryupdateaccumulator { m_secondaryupdaterate }; // keeps track of elapsed simulation time, for less important fixed step routines
    int iPause { 0 }; // wykrywanie zmian w zapauzowaniu
    double m_fixedstepaccumulator { 0.0 }; // with physics.fixedstep: the simulation time not yet taken by a step of the physics
    double m_drawnleftover { 0.0 }; // with physics.fixedstep: the accumulator as of the moment the frame is drawn, see fixed_step::drawn_leftover()
	[[no_unique_address]] command_relay m_relay;
	std::string change_train; // train name awaiting entering
	bool m_editorpending { false }; // scenery was opened for editing, switch to the editor after the initial update
	TDynamicObject const *m_reportedvehicle { nullptr }; // the vehicle the crash report was told of, only compared
	bool m_cursorcentred { false }; // the cursor was put at (0, 0) after its last position, so the next one is a move from there
    audio::rail_singing_effect m_railsinging; // the rail by the listener hissing with the trains coming along it
};
