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
#include <string_view>
#include "scripting/PyInt.h"
#include "scripting/scriptscreens.h"
#include "network/catchup.h"
#include "application/focuspause.h"
#include "network/manager.h"
#include "application/diagnosticchannel.h"
#include "utilities/headtrack.h"
#include <chrono>
#ifdef WITH_UART
#include "utilities/uart.h"
#endif

struct gfx_backend_desc;

class eu07_application {
    const int MAX_NETWORK_PER_FRAME = 1000;

public:
// types
    enum mode {
		launcher = 0,
        scenarioloader,
        driver,
        editor,
        count_
    };
// constructors
    eu07_application() = default;
// methods
    // 0 when the simulator started, below 0 when its start failed, above 0 when the player closed it before it started
    int
        init( int Argc, char *Argv[] );
    int
        run();
    // issues request for a worker thread to perform specified task. returns: true if task was scheduled

    #ifdef WITH_DISCORD_RPC
    void DiscordRPCService(); // discord rich presence service function (runs as separate thread)
    #endif
    bool
        request( python_taskqueue::task_request const &Task );
    // the screens drawn by scripts (Lua, WebAssembly)
    script_screen_queue &
        screens() {
            return m_screenqueue; }
    void
        exit();
    void
        render_ui();
	void
	    begin_ui_frame();
    // called between the long steps of the loading of a scenery, on the main thread: the window answers the system and the loading
    // screen is drawn anew where it has no thread of its own, ten times a second at most. does nothing outside of the loading
    void
        KeepLoadingScreen();
    // the mode the application is in
    mode
        CurrentMode() const {
            return m_modestack.empty() ? mode::launcher : m_modestack.top(); }
    // switches application to specified mode
    bool
        pop_mode();
    bool
        push_mode( eu07_application::mode const Mode );
    void
        set_title( std::string const &Title );
    void
        set_progress( float const Progress = 0.f, float const Subtaskprogress = 0.f );
    void
        set_tooltip( std::string const &Tooltip );
    void
        set_cursor( int const Mode );
    void
        set_cursor_pos( double const Horizontal, double const Vertical );
    // Interface: the window as shown, the user interface included, rather than the view of the scenery
    void queue_screenshot(bool withInterface = false);
    // input handlers
    void on_key( int const Key, int const Scancode, int const Action, int const Mods );
    void on_char( unsigned int const Char );
    void on_cursor_pos( double const Horizontal, double const Vertical );
    void on_mouse_button( int const Button, int const Action, int const Mods );
    void on_scroll( double const Xoffset, double const Yoffset );
	// any window of the application got the focus or lost it
	void on_focus_change(GLFWwindow const *Window, bool Focus);
	void on_window_resize(int w, int h);
    // gives access to specified window, creates a new window if index == -1
    GLFWwindow *
        window( int const Windowindex = 0, bool visible = false, int width = 1, int height = 1, GLFWmonitor *monitor = nullptr, bool keep_ownership = true, bool share_ctx = true );
    GLFWmonitor * find_monitor( std::string_view const str ) const;
    std::string describe_monitor( GLFWmonitor *monitor ) const;
	// the windows of the renderer have an opengl context, which the windows made later can share (not with vulkan)
	bool WindowsHaveGlContext() const;
	// generate network sync verification number
	double
	    generate_sync();
	// a quit the active mode holds back (hold_quit) doesn't happen: the mode asks the user and quits again once they confirm
	void
        queue_quit(bool direct);
	// the buttons of the window of the editor: minimised, the whole screen of its monitor or back to the window it was
	void minimize_window();
	void toggle_window_fullscreen();
	bool window_fullscreen() const;
	// the active mode keeps the application from closing, see application_mode::hold_quit
	bool
        hold_quit();
    bool
        is_client() const;
	// whether the server of the network game keeps refusing this client
	bool is_refused() const;
	// of a client of a network game which goes through the frames the server ran before: how far it is, 0 to 1
	std::optional<float> catching_up() const { return m_catchup.share(); }

private:
// types
    using modeptr_array = std::array<std::shared_ptr<application_mode>, static_cast<std::size_t>( mode::count_ )>;
    using mode_stack = std::stack<mode>;
// methods
    void init_debug();
    void init_console();
    void init_files();
    int  init_settings( int Argc, char *Argv[] );
    int  init_locale();
    int  init_glfw();
    // the backend of the renderer picked by gfxrenderer, opengl if it can't run here
    void select_gfx_backend();
    // gpupolicy.json against the graphics card, before the renderer is chosen: may turn vulkan to opengl
    void apply_gpu_policy();
    int  create_main_window();
    // the backend picked can't run after all: the main window is made anew for opengl
    int  fallback_to_opengl( std::string const &Reason );
    void init_callbacks();
    int  init_ui();
    int  init_gfx();
    int  init_audio();
    int  init_data();
    int  init_modes();
	bool init_network();
	// inactivepause: the simulation stops while no window of the application has the focus
	void update_focus_pause();
    int run_crashgui();
    void init_screens();
    bool update_mode();
    double take_commands( command_queue::commands_map &commands, int &remaining );
    void finish_network_frame( command_queue::commands_map const &commands, double const sync, double const masterSync, double const startTime );
    void take_queued_screenshot();
    // the mode whose interface is drawn: the active one, or the loading screen while the simulation isn't ready to be shown
    application_mode const &shownMode() const;
// members

    std::chrono::steady_clock::time_point m_loadingframe; // when the loading screen was drawn last
    bool m_screenshot_queued = false;
    bool screenshotInterface = false;
    // the ui of the crash gui, drawn in the frames of the renderer instead of the ui of the modes while it's there
    std::function<void()> m_crashui;

    modeptr_array m_modes { nullptr }; // collection of available application behaviour modes
    mode_stack m_modestack; // current behaviour mode
    python_taskqueue m_taskqueue;
    script_screen_queue m_screenqueue;
    std::vector<GLFWwindow *> m_windows;
    std::array<int, 4> m_windowed_rect{100, 100, 1280, 720}; // x, y, width, height of the window before it took the whole screen
    gfx_backend_desc const *m_gfxbackend { nullptr }; // owned by gfx_renderer_factory

	std::optional<network::manager> m_network;
	network::catch_up_progress m_catchup;
	focus_pause<GLFWwindow> m_focuspause;
	DiagnosticChannel diagnostics;
    std::optional<headtrack> m_headtrack;
};

extern eu07_application Application;
