/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <string>
#include <string_view>
#include "model/Texture.h"
#include "application/uibackdrop.h"
#include "application/uipanel.h"
#include "application/uistyle.h"

// GuiLayer -- basic user interface class. draws requested information on top of openGL screen

class ui_log_panel : public ui_panel {
    using ui_panel::ui_panel;
	void render_contents() override;
};

// the window of the game and what comes to it, passed on to imgui, with the cursor in it
class ui_input {

public:
	static void set_cursor( int Mode );
	// the cursor drawn into the picture by the interface instead of the system: seen in a stream or a recording of the window
	static void draw_cursor( bool Draw );
	static bool drawn_cursor() { return m_drawcursor; }

    // callback functions for imgui input
    // returns true if input is consumed
    static bool key_callback(int key, int scancode, int action, int mods);
    static bool char_callback(unsigned int c);
    static bool scroll_callback(double xoffset, double yoffset);
    static bool mouse_button_callback(int button, int action, int mods);
	// state updates only, nothing to consume
	static void cursor_pos_callback(double x, double y);
	static void cursor_enter_callback(int entered);
	static void focus_callback(int focused);
	// key presses in windows of the ui outside of the main window, passed on to the simulator like those of the main window
	static void viewport_key_callback(GLFWwindow *Window, int key, int scancode, int action, int mods);

protected:
	// the window of the game and the context of imgui made for it, from the start of the interface on
	static void attach( GLFWwindow *Window );
	static GLFWwindow *window() { return m_window; }
	static ImGuiIO &imgui_io() { return *m_imguiio; }
	static bool cursor_visible() { return m_cursorvisible; }

private:
	static inline GLFWwindow *m_window{ nullptr };
	static inline GLFWwindow *m_keywindow{ nullptr }; // window of the key event being handled
	static inline ImGuiIO *m_imguiio{ nullptr };
	static inline bool m_cursorvisible{ false };
	static inline bool m_drawcursor{ false };
};

// the fonts and the colours of the interface, the same for the ui of every mode
class ui_look {

public:
	static void imgui_style();
	// the font of the loading screen, added to the atlas. returns: nullptr when the game folder has none
	static ImFont *AddLoadingFont(ImFontAtlas &atlas, float rasterScale);
	// colours of the user interface: 0 the green ones shared with the starter, 1 the amber ones of the editor,
	// 2 and 3 the light and the dark ones of the editor with rounded, padded elements and a colour of the work mode
	static void imgui_colors(int const Palette);
	// the palettes drawn with rounded, padded elements and an accent given by the ui, see ui_layer::accent()
	static bool rounded_palette(int const Palette) { return ui_style::Rounded(Palette); }
	static bool rounded() { return rounded_palette(m_palette); }
	// the colours set at the moment
	static int palette_set() { return m_palette; }

	static inline ImFont *font_default{ nullptr };
	static inline ImFont *font_mono{ nullptr };
	static inline ImFont *font_loading{ nullptr };
	// the serif fonts of the timetable card, none without their files
	static inline ImFont *font_card{ nullptr };
	static inline ImFont *font_card_bold{ nullptr };
	// bigger and bold, for headings like the fields of work of the editor; nullptr if the font isn't there
	static inline ImFont *font_bold{ nullptr };

protected:
	// the fonts of the game put in the atlas, rasterized RasterScale times larger than they are shown
	static void load_fonts( ImFontAtlas &Atlas, float const RasterScale );
	// the colours of the ui drawn now, set if they aren't those of the last one
	static void follow( int const Palette, int const Accent );

private:
	static inline int m_palette{ 0 }; // colours set at the moment
	static inline int m_accent{ -1 }; // accent set at the moment
};

class ui_layer : public ui_input, public ui_look, public ui_panel_list, public ui_backdrop {

public:
// constructors
    ui_layer();
// destructor
    virtual ~ui_layer();

	// methods
    static bool init( GLFWwindow *Window );
    static void shutdown();
	virtual void showDebugUI() { /* nothing by default: a layer overrides it */ };
    // potentially processes provided input key. returns: true if the input was processed, false otherwise
    virtual bool on_key( int Key, int Action );
    // potentially processes provided mouse movement. returns: true if the input was processed, false otherwise
    virtual bool on_cursor_pos( double Horizontal, double Vertical );
    // potentially processes provided mouse button. returns: true if the input was processed, false otherwise
    virtual bool on_mouse_button( int Button, int Action );
    // processes window resize.
	virtual void on_window_resize(int w, int h);
    // updates state of UI elements
    virtual void update();
	// draws requested UI elements
	void render();
    static void render_internal();
	// begins new UI frame
	// (this is separate from render() to allow for debug GUI outside of proper UI framework)
	void begin_ui_frame();
    static void begin_ui_frame_internal();
    void set_tooltip( std::string_view const Tooltip ) { m_tooltip = Tooltip; }

protected:
// members
   virtual void render_menu_contents();
	// items of the windows menu which belong to the ui of a mode, after the common ones
	// F10 asks whether to quit; the editor has the close button of its window for that
	virtual bool f10_asks_to_quit() const { return true; }
	virtual void render_windows_menu() { /* nothing by default: a layer overrides it */ }
	// items of the tools menu which belong to the ui of a mode, after the common ones
	virtual void render_tools_menu() { /* nothing by default: a layer overrides it */ }
	// colours this ui is drawn in, see ui_look::imgui_colors()
	virtual int palette() const
	{
		return 0;
	}
	// accent of the rounded palettes as 0xRRGGBB, below 0 their own
	virtual int accent() const
	{
		return -1;
	}
   ui_log_panel m_logpanel { "Log", true };
	// the question whether to quit (F10) asked, or taken back
	void toggle_quit() { m_quit_active = false == m_quit_active; }
	bool quit_asked() const { return m_quit_active; }
	// the entries of the windows menu for those who work on the simulator, in the debug mode only: the ImGui demo, the debug windows of the renderer
	void render_debug_windows_entries();
	// the entry of the windows menu of the editor for the window of the nodes registered in the scene
	void render_hierarchy_entry();
	bool m_suppress_menu = false; // if `true`, the menu at the top of the window will not be present
	bool m_menu_always = false; // if `true`, the menu is shown all the time, not only when the mouse is at the top of the window
	int m_dockspaceframe{-1}; // frame the dockspace was last submitted in

 private:
// methods
	// render() subclass details
   virtual void render_() { /* nothing by default: a layer overrides it */ }
	// called before the frame of imgui starts, once its colours are set: the settings of imgui can be loaded there
	virtual void before_frame() { /* nothing by default: a layer overrides it */ }
	// submitted right after the start of the frame, before any window that may be docked in it
	virtual void render_dockspace() { /* nothing by default: a layer overrides it */ }
    void render_tooltip() const;
	void render_menu();
	void render_quit_widget();
    void render_hierarchy();
// members
    std::string m_tooltip;
    bool m_quit_active = false;
	bool m_imgui_demo = false;
    bool m_editor_hierarchy = false;
    bool m_editor_change_history = false;
};
