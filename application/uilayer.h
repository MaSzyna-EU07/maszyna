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
#include "widgets/popup.h"
#include "application/uistyle.h"

// GuiLayer -- basic user interface class. draws requested information on top of openGL screen

class ui_panel {

public:
// constructor
    ui_panel( std::string Identifier, bool Isopen );
	virtual ~ui_panel() = default;
// methods
    virtual void update() { /* nothing by default: a layer overrides it */ }
	virtual void on_window_resize(int w, int h) { /* nothing by default: a layer overrides it */ }
	virtual void render();
	virtual void render_contents();
    // temporary  access
// types
    struct text_line {
        std::string data;
        glm::vec4 color;
        text_line( std::string const &Data, glm::vec4 const &Color) : data(Data), color(Color) {}
    };
// members
    std::string title;
    bool is_open;

	glm::ivec2 pos { -1, -1 };
    glm::ivec2 size { -1, -1 };
    glm::ivec2 size_min { -1, -1 };
    glm::ivec2 size_max { -1, -1 };
    std::deque<text_line> text_lines;
	int window_flags = -1;
	bool no_title_bar = false;

	const std::string& name() const { return m_name; }
	void register_popup(std::unique_ptr<ui::popup> &&popup);

protected:
// members
	std::string m_name;
	std::list<std::unique_ptr<ui::popup>> popups;
};

class ui_expandable_panel : public ui_panel {
public:
    using ui_panel::ui_panel;
    bool is_expanded { false };
	void render_contents() override;
};

class ui_log_panel : public ui_panel {
    using ui_panel::ui_panel;
	void render_contents() override;
};

struct ImFont;
class ui_layer {

public:
// constructors
    ui_layer();
// destructor
    virtual ~ui_layer();

	// methods
    static bool init( GLFWwindow *Window );
	static void imgui_style();
	// the font of the loading screen, added to the atlas. returns: nullptr when the game folder has none
	static ImFont *AddLoadingFont(ImFontAtlas &atlas, float rasterScale);
	// colours of the user interface: 0 the green ones shared with the starter, 1 the amber ones of the editor,
	// 2 and 3 the light and the dark ones of the editor with rounded, padded elements and a colour of the work mode
	static void imgui_colors(int const Palette);
	// the palettes drawn with rounded, padded elements and an accent given by the ui, see accent()
	static bool rounded_palette(int const Palette) { return ui_style::Rounded(Palette); }
	static bool rounded() { return rounded_palette(m_palette); }

    // assign texturing hardware unit
    static void set_unit( GLint const Textureunit ) { m_textureunit = GL_TEXTURE0 + Textureunit; }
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
    //
	static void set_cursor( int Mode );
	// the cursor drawn into the picture by the interface instead of the system: seen in a stream or a recording of the window
	static void draw_cursor( bool Draw );
	static bool drawn_cursor() { return m_drawcursor; }
	// loading
	void set_progress(std::string_view const Text);
	void set_progress(float progress, float subtaskprogress);
	// sets the ui background texture, if any
	void set_background( std::string const &Filename = "" );
    void set_tooltip( std::string_view const Tooltip ) { m_tooltip = Tooltip; }
    void clear_panels();
    void add_external_panel( ui_panel *Panel ) { m_panels.emplace_back( Panel ); }
	void add_owned_panel( ui_panel *Panel );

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

	static ImFont *font_default;
	static ImFont *font_mono;
	static ImFont *font_loading;
	// the serif fonts of the timetable card, none without their files
	static ImFont *font_card;
	static ImFont *font_card_bold;
	// bigger and bold, for headings like the fields of work of the editor; nullptr if the font isn't there
	static ImFont *font_bold;

protected:
// members
    static GLFWwindow *m_window;
	static GLFWwindow *m_keywindow; // window of the key event being handled
    static ImGuiIO *m_imguiio;
    static bool m_cursorvisible;
    static inline bool m_drawcursor{ false };

   virtual void render_menu_contents();
	// items of the windows menu which belong to the ui of a mode, after the common ones
	// F10 asks whether to quit; the editor has the close button of its window for that
	virtual bool f10_asks_to_quit() const { return true; }
	virtual void render_windows_menu() { /* nothing by default: a layer overrides it */ }
	// items of the tools menu which belong to the ui of a mode, after the common ones
	virtual void render_tools_menu() { /* nothing by default: a layer overrides it */ }
	// colours this ui is drawn in, see imgui_colors()
	virtual int palette() const
	{
		return 0;
	}
	// accent of the rounded palettes as 0xRRGGBB, below 0 their own
	virtual int accent() const
	{
		return -1;
	}
	static int m_palette; // colours set at the moment
	static int m_accent; // accent set at the moment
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
	// progress bar config
	float m_progress { 0.0f }; // percentage of filled progres bar, to indicate lengthy operations.
	float m_subtaskprogress{ 0.0f }; // percentage of filled progres bar, to indicate lengthy operations.
	std::string m_progresstext; // label placed over the progress bar
	// draws the background picture into the list
	void draw_background( ImDrawList &List ) const;

 private:
// methods
	// render() subclass details
   virtual void render_() { /* nothing by default: a layer overrides it */ }
	// called before the frame of imgui starts, once its colours are set: the settings of imgui can be loaded there
	virtual void before_frame() { /* nothing by default: a layer overrides it */ }
	// submitted right after the start of the frame, before any window that may be docked in it
	virtual void render_dockspace() { /* nothing by default: a layer overrides it */ }
    // draws background quad with specified earlier texture
    void render_background() const;
    void render_tooltip() const;
	void render_panels();
	void render_menu();
	void render_quit_widget();
    void render_hierarchy();
    // draws a quad between coordinates x,y and z,w with uv-coordinates spanning 0-1
    void quad( glm::vec4 const &Coordinates, glm::vec4 const &Color );
// members
    static GLint m_textureunit;

    texture_handle m_background { null_handle }; // path to texture used as the background. size depends on mAspect.
    std::vector<ui_panel *> m_panels;
	std::vector<std::unique_ptr<ui_panel>> m_ownedpanels;
    std::string m_tooltip;
    bool m_quit_active = false;
	bool m_imgui_demo = false;
    bool m_editor_hierarchy = false;
    bool m_editor_change_history = false;
};
