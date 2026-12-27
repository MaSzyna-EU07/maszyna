/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/debugwindows.h"
#include "application/uilayer.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <iterator>
#include <utility>

#include "utilities/Globals.h"
#include "rendering/renderer.h"
#include "utilities/Logs.h"
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "utilities/translation.h"
#include "application/framebuffersize.h"
#include "application/hostonly.h"
#include "application/uifonts.h"
#include "application/application.h"
#include "application/editormode.h"
#include "application/editoruilayer.h"
#include "application/soundmenu.h"

#include "imgui/imgui_impl_glfw.h"
#include "imgui/imgui_internal.h"
#include "application/uidescription.h"
#include "application/uistyle.h"

GLFWwindow *ui_layer::m_window{nullptr};
GLFWwindow *ui_layer::m_keywindow{nullptr};
ImGuiIO *ui_layer::m_imguiio{nullptr};
GLint ui_layer::m_textureunit{GL_TEXTURE0};
bool ui_layer::m_cursorvisible;
int ui_layer::m_palette{0};
int ui_layer::m_accent{-1};
ImFont *ui_layer::font_default{nullptr};
ImFont *ui_layer::font_mono{nullptr};
ImFont *ui_layer::font_loading{nullptr};
ImFont *ui_layer::font_card{nullptr};
ImFont *ui_layer::font_card_bold{nullptr};
ImFont *ui_layer::font_bold{nullptr};

ui_panel::ui_panel(std::string Identifier, bool const Isopen) : is_open(Isopen), m_name(std::move(Identifier)) {}

void ui_panel::render()
{
	if (false == is_open)
		return;

	int flags = window_flags;
	if (flags == -1)
		flags = ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoCollapse;
	if (size.x > 0)
		flags |= ImGuiWindowFlags_NoResize;
	if (no_title_bar)
		flags |= ImGuiWindowFlags_NoTitleBar;

	if (pos.x != -1 && pos.y != -1)
		ImGui::SetNextWindowPos(ImVec2(static_cast<float>(pos.x), static_cast<float>(pos.y)), ImGuiCond_Always);
	if (size.x > 0)
		ImGui::SetNextWindowSize(ImVec2S(size.x, size.y), ImGuiCond_Always);
	else if (size_min.x == -1)
		ImGui::SetNextWindowSize(ImVec2(0, 0), ImGuiCond_FirstUseEver);

	if (size_min.x > 0)
		ImGui::SetNextWindowSizeConstraints(ImVec2S(size_min.x, size_min.y), ImVec2S(size_max.x, size_max.y));

	if (auto const panelname{(title.empty() ? m_name : title) + "###" + m_name}; ImGui::Begin(panelname.c_str(), &is_open, flags))
	{
		render_contents();

		popups.remove_if([](const std::unique_ptr<ui::popup> &popup) { return popup->render(); });
	}

	ImGui::End();
}

void ui_panel::render_contents()
{
	for (auto const &line : text_lines)
	{
		ImGui::TextColored(ImVec4(line.color.r, line.color.g, line.color.b, line.color.a), "%s", line.data.c_str());
	}
}

void ui_panel::register_popup(std::unique_ptr<ui::popup> &&popup)
{
	popups.push_back(std::move(popup));
}

void ui_expandable_panel::render_contents()
{
	ImGui::Checkbox(STR_C("expand"), &is_expanded);
	ui_panel::render_contents();
}

void ui_log_panel::render_contents()
{
	ImGui::PushFont(ui_layer::font_mono);

	for (const std::string &s : log_scrollback_lines())
		ImGui::TextUnformatted(s.c_str());
	if (ImGui::GetScrollY() == ImGui::GetScrollMaxY())
		ImGui::SetScrollHereY(1.0f);

	ImGui::PopFont();
}

ui_layer::ui_layer()
{
	if (Global.loading_log)
		add_external_panel(&m_logpanel);
	m_logpanel.size = {700, 400};
}

ui_layer::~ui_layer() = default;

bool ui_layer::key_callback(int key, int scancode, int action, int mods)
{
	ImGui_ImplGlfw_KeyCallback(m_keywindow != nullptr ? m_keywindow : m_window, key, scancode, action, mods);
	return m_imguiio->WantCaptureKeyboard;
}

bool ui_layer::char_callback(unsigned int c)
{
	ImGui_ImplGlfw_CharCallback(m_window, c);
	return m_imguiio->WantCaptureKeyboard;
}

bool ui_layer::scroll_callback(double xoffset, double yoffset)
{
	ImGui_ImplGlfw_ScrollCallback(m_window, xoffset, yoffset);
	// a line a second in the log of where a scroll went, for a wheel or a touchpad that seems to do nothing
	static double logged{-10.0};
	if (auto const now{glfwGetTime()}; now - logged > 1.0)
	{
		logged = now;
		auto const *hovered{ImGui::GetCurrentContext() != nullptr ? ImGui::GetCurrentContext()->HoveredWindow : nullptr};
		WriteLog(std::format("scroll {:f} {:f}, taken by the ui: {}, over: {}", xoffset, yoffset, m_imguiio->WantCaptureMouse ? "yes" : "no", hovered != nullptr ? hovered->Name : "the view"));
	}
	return m_imguiio->WantCaptureMouse;
}

bool ui_layer::mouse_button_callback(int button, int action, int mods)
{
	ImGui_ImplGlfw_MouseButtonCallback(m_window, button, action, mods);
	return m_imguiio->WantCaptureMouse;
}

// the glfw backend of imgui works with events since 1.87: position, hover and focus of the window are passed to it as they come
void ui_layer::cursor_pos_callback(double x, double y)
{
	if (ImGui::GetCurrentContext() == nullptr)
		return;
	ImGui_ImplGlfw_CursorPosCallback(m_window, x, y);
}

void ui_layer::cursor_enter_callback(int entered)
{
	if (ImGui::GetCurrentContext() == nullptr)
		return;
	ImGui_ImplGlfw_CursorEnterCallback(m_window, entered);
}

void ui_layer::focus_callback(int focused)
{
	if (ImGui::GetCurrentContext() == nullptr)
		return;
	ImGui_ImplGlfw_WindowFocusCallback(m_window, focused);
}

void ui_layer::viewport_key_callback(GLFWwindow *Window, int key, int scancode, int action, int mods)
{
	// imgui gets the key with the window it came from (the state of modifiers is read from it), the simulator gets it unless imgui takes it
	m_keywindow = Window;
	Application.on_key(key, scancode, action, mods);
	m_keywindow = nullptr;
}

namespace
{
// window creation of the glfw backend, wrapped to give the new windows the key callback of the simulator
void (*imgui_create_window)(ImGuiViewport *Viewport){nullptr};

// a panel in its own window belongs to the application like the main window: going to it isn't leaving the game
void viewport_focus_callback(GLFWwindow *Window, int Focused)
{
	ImGui_ImplGlfw_WindowFocusCallback(Window, Focused);
	Application.on_focus_change(Window, Focused != 0);
}

void create_viewport_window(ImGuiViewport *Viewport)
{
	imgui_create_window(Viewport);
	if (Viewport->PlatformHandle != nullptr)
	{
		auto *const window{static_cast<GLFWwindow *>(Viewport->PlatformHandle)};
		glfwSetKeyCallback(window, ui_layer::viewport_key_callback);
		glfwSetWindowFocusCallback(window, viewport_focus_callback);
	}
#ifdef _WIN32
	if (Viewport->PlatformHandleRaw != nullptr)
		::SetWindowLongPtr(static_cast<HWND>(Viewport->PlatformHandleRaw), GWLP_HWNDPARENT, reinterpret_cast<LONG_PTR>(ImGui::GetMainViewport()->PlatformHandleRaw));
#endif
}

// the common ideographs, and the ones of the texts of the translation and of the trivia of the loading screen past them.
// kept for good: the atlas reads them when it is built
ImWchar const *common_cjk_ranges(ImFontAtlas &Atlas)
{
	static ImVector<ImWchar> ranges;
	if (ranges.empty())
	{
		ImFontGlyphRangesBuilder builder;
		builder.AddRanges(Atlas.GetGlyphRangesChineseSimplifiedCommon());
		auto const translated{Translations().translated_texts()};
		builder.AddText(translated.data(), translated.data() + translated.size());
		std::ifstream file("lang/trivia_" + Global.asLang + ".json", std::ios::binary);
		std::string const trivia{std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
		builder.AddText(trivia.data(), trivia.data() + trivia.size());
		builder.BuildRanges(&ranges);
	}
	return ranges.Data;
}

// the CJK glyphs the language needs, from the file, merged into the font added last. a language written in the latin
// script gets none: the whole set takes most of the atlas and the time it is built in
void merge_cjk_glyphs(ImFontAtlas &Atlas, char const *File, float const Size)
{
	auto const glyphs{ui_fonts::cjk_glyphs_for(Global.asLang, Size)};
	if (glyphs == ui_fonts::cjk_glyphs::latinOnly || false == FileExists(File))
		return;
	ImFontConfig config;
	config.MergeMode = true;
	config.PixelSnapH = true;
	config.OversampleH = 1;
	config.OversampleV = 1;
	Atlas.AddFontFromFileTTF(File, Size, &config, glyphs == ui_fonts::cjk_glyphs::full ? Atlas.GetGlyphRangesChineseFull() : common_cjk_ranges(Atlas));
}
} // namespace

void ui_layer::imgui_colors(int const Palette)
{
	if (rounded_palette(Palette) != rounded_palette(m_palette) || Palette == m_palette)
		ui_style::SetGeometry(rounded_palette(Palette), Global.ui_scale);
	m_palette = Palette;
	ui_style::SetColours(Palette, m_accent, Global.UIBgOpacity); // ui.bg.opacity from config file
}

namespace
{

// the raster scale of the fonts for the framebuffer of the window (see ui_fonts::RasterScale)
float fontRasterScale(GLFWwindow *window)
{
	int width{0};
	int height{0};
	int framebufferWidth{0};
	int framebufferHeight{0};
	glfwGetWindowSize(window, &width, &height);
	GetFramebufferSize(window, &framebufferWidth, &framebufferHeight);
	return ui_fonts::RasterScale(width, framebufferWidth);
}

// the characters of the fonts of the interface
constexpr std::array<ImWchar, 19> glyphRanges
{
	0x0020, 0x00FF, // Basic Latin + Latin Supplement
	0x0100, 0x017F, // Latin Extended-A
	0x02C7, 0x02DD, // spacing modifier letters, the caron, breve, dot, ogonek and double acute of cp1250
	0x2000, 0x206F, // General Punctuation: dashes, quotes, ellipsis, per mille, bullet
	0x2070, 0x2079, // superscript
	0x20AC, 0x20AC, // euro sign
	0x2122, 0x2122, // trade mark sign
	0x2500, 0x256C, // box drawings
	0xFFFD, 0xFFFD, // replacement character, the glyph imgui shows for a missing one
	0,
};

} // namespace

void ui_layer::imgui_style()
{
	// flat, square elements with thin borders, in the green colours; the sizes are set by imgui_colors()
	m_palette = 0;
	imgui_colors(0);
}

ImFont *ui_layer::AddLoadingFont(ImFontAtlas &atlas, float const rasterScale)
{
	if (false == FileExists("fonts/bahnschrift.ttf"))
		return nullptr;
	auto *const font{atlas.AddFontFromFileTTF("fonts/bahnschrift.ttf", 48.f * rasterScale, nullptr, &glyphRanges[0])};
	if (font)
		merge_cjk_glyphs(atlas, "fonts/NotoSansMonoCJKsc-Regular.ttf", 48.f * rasterScale);
	return font;
}

bool ui_layer::init(GLFWwindow *Window)
{
    m_window = Window;

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    m_imguiio = &ImGui::GetIO();
	if (Global.test.enabled)
	{
		// a test leaves the player's window layout alone (imgui.ini in the game folder), runs in parallel included
		m_imguiio->IniFilename = nullptr;
	}
	ImGui::GetCurrentContext()->ConfigNavWindowingKeyNext = ImGuiKey_None;
	ImGui::GetCurrentContext()->ConfigNavWindowingKeyPrev = ImGuiKey_None;
	// imgui.ini is read with the first frame, which may be of another mode than the editor
	editor_ui::register_settings();

	m_imguiio->ConfigFlags |= ImGuiConfigFlags_NoMouseCursorChange;

	// an atlas of any height, not rounded up to a power of two: with the chinese glyphs up to almost half of it would be empty
	m_imguiio->Fonts->Flags |= ImFontAtlasFlags_NoPowerOfTwoHeight;

	// on a high-DPI display (macOS Retina) imgui lays out in window points but draws into pixels: the glyphs are rasterized at the
	// pixel size and shown at the point size, or the atlas is stretched and the text blurs. 1 where a point is a pixel. a font
	// of the game only: the built-in one is a bitmap of 13 px and stays stretched
	auto const rasterScale{ui_fonts::RasterScaleKeepingGlyphs(Global.asLang, Global.ui_fontsize, fontRasterScale(m_window))};
	m_imguiio->FontGlobalScale = 1.f / rasterScale;
	auto const fontSize{Global.ui_fontsize * rasterScale};

	// a test run without the assets (test.noassets) shows its interface to nobody: the font of imgui will do. the fonts of the
	// game take the best part of a second to rasterize, with the chinese glyphs
	auto const gamefonts{false == Global.test.skip_assets()};
	if (gamefonts && FileExists("fonts/dejavusans.ttf"))
	{
		font_default = m_imguiio->Fonts->AddFontFromFileTTF("fonts/dejavusans.ttf", fontSize, nullptr, &glyphRanges[0]);
		if (font_default)
			merge_cjk_glyphs(*m_imguiio->Fonts, "fonts/NotoSansSC-Regular.ttf", fontSize);
	}
	if (gamefonts && FileExists("fonts/dejavusansmono.ttf"))
	{
		font_mono = m_imguiio->Fonts->AddFontFromFileTTF("fonts/dejavusansmono.ttf", fontSize, nullptr, &glyphRanges[0]);
		if (font_mono)
			merge_cjk_glyphs(*m_imguiio->Fonts, "fonts/NotoSansSC-Regular.ttf", fontSize);
	}
	for (auto const *bold : {"fonts/dejavusans-bold.ttf", "fonts/DejaVuSans-Bold.ttf"})
	{
		if (gamefonts && font_bold == nullptr && FileExists(bold))
		{
			ImFontConfig bold_config;
			font_bold = m_imguiio->Fonts->AddFontFromFileTTF(bold, fontSize * 1.25f, &bold_config, &glyphRanges[0]);
		}
	}
	if (gamefonts)
		font_loading = AddLoadingFont(*m_imguiio->Fonts, rasterScale);

	if (gamefonts)
	{
		// drawn smaller than this, at any size the card is zoomed to
		auto const cardsize{std::clamp(Global.ui_fontsize * 2.f, 26.f, 48.f) * rasterScale};
		if (FileExists("fonts/times.ttf"))
			font_card = m_imguiio->Fonts->AddFontFromFileTTF("fonts/times.ttf", cardsize, nullptr, &glyphRanges[0]);
		if (FileExists("fonts/timesbd.ttf"))
			font_card_bold = m_imguiio->Fonts->AddFontFromFileTTF("fonts/timesbd.ttf", cardsize, nullptr, &glyphRanges[0]);
	}

	if (!font_default && !font_mono)
	{
		font_mono = m_imguiio->Fonts->AddFontDefault();
		font_default = font_mono;
		font_default->Scale = rasterScale; // the built-in font has a fixed size of 13 px: shown at that size through the global scale
	}
	else if (!font_default)
		font_default = font_mono;
	else if (!font_mono)
		font_mono = font_default;
	if (!font_loading)
		font_loading = font_default;
	// built here rather than by the renderer, to tell its size in the log
	if (m_imguiio->Fonts->Build())
		WriteLog(std::format("ui: font atlas {}x{} for language {}", m_imguiio->Fonts->TexWidth, m_imguiio->Fonts->TexHeight, Global.asLang));

	imgui_style();

    // a window without an opengl context belongs to the vulkan renderer
    if (glfwGetWindowAttrib(m_window, GLFW_CLIENT_API) == GLFW_NO_API)
        ImGui_ImplGlfw_InitForVulkan(m_window, false);
    else
        ImGui_ImplGlfw_InitForOpenGL(m_window, false);

    if (!GfxRenderer->GetImguiRenderer() || !GfxRenderer->GetImguiRenderer()->Init())
	  {
		  return false;
	  }

	// panels can be docked together, and dragged out of the simulator window into windows of their own (e.g. on another monitor)
	// when both backends can do it. glfw can't place windows under wayland. gamescope does not work well with popup windows.
	// both flags have to be set before the first frame
	m_imguiio->ConfigFlags |= ImGuiConfigFlags_DockingEnable;
	const char* desktop = std::getenv("XDG_CURRENT_DESKTOP");
	const char* gamepadui = std::getenv("SteamGamepadUI");
	if (!desktop) desktop = "";
	if (!gamepadui) gamepadui = "";
	auto const viewportsupport{(m_imguiio->BackendFlags & ImGuiBackendFlags_PlatformHasViewports) && (m_imguiio->BackendFlags & ImGuiBackendFlags_RendererHasViewports) &&
	                           glfwGetPlatform() != GLFW_PLATFORM_WAYLAND && std::string_view{desktop} != "gamescope" && std::string_view{gamepadui} != "1"};
	// a tooltip as long as a paragraph is wrapped: in one line it can run past the screen
	m_imguiio->ConfigTooltipsWrapWidth = std::round(Global.ui_fontsize * 40.0f);
	if (Global.ui_viewports && viewportsupport)
	{
		m_imguiio->ConfigFlags |= ImGuiConfigFlags_ViewportsEnable;
		m_imguiio->ConfigViewportsNoTaskBarIcon = true;
		// only dragging a panel with the cursor past the main window takes it out, not resizing it or placing it at the edge
		m_imguiio->ConfigViewportsNoAutoDetach = true;
		auto &platformio{ImGui::GetPlatformIO()};
		imgui_create_window = platformio.Platform_CreateWindow;
		platformio.Platform_CreateWindow = create_viewport_window;
	}
	char const *viewports{viewportsupport ? "disabled in settings" : "not supported here"};
	if (m_imguiio->ConfigFlags & ImGuiConfigFlags_ViewportsEnable)
		viewports = "enabled";
	WriteLog(std::string("ui: panels in separate windows ") + viewports);

    return true;
}

void ui_layer::shutdown()
{
	// the frame begun last, if there was one: the test mode begins none (eu07_application::begin_ui_frame())
	if (GImGui != nullptr && GImGui->WithinFrameScope)
		ImGui::EndFrame();

	// the vulkan renderer is gone by now (its backend of imgui went with it)
	if (auto *renderer{GfxRenderer->GetImguiRenderer()})
	{
		renderer->Shutdown();
	}
	ImGui_ImplGlfw_Shutdown();
	ImGui::DestroyContext();
}

bool ui_layer::on_key(int const Key, int const Action)
{
	if (Action == GLFW_PRESS)
	{
		if (Key == GLFW_KEY_PRINT_SCREEN)
		{
			Application.queue_screenshot();
			return true;
		}

		if (Key == GLFW_KEY_F9)
		{
			m_logpanel.is_open = !m_logpanel.is_open;
			return true;
		}

		if (Key == GLFW_KEY_F10 && f10_asks_to_quit())
		{
			m_quit_active = !m_quit_active;
			return true;
		}

		if (m_quit_active)
		{
			if (Key == GLFW_KEY_Y)
			{
				Application.queue_quit(false);
				return true;
			}
			else if (Key == GLFW_KEY_N)
			{
				m_quit_active = false;
				return true;
			}
		}
	}

	return false;
}

bool ui_layer::on_cursor_pos(double const Horizontal, double const Vertical)
{
	return false;
}

bool ui_layer::on_mouse_button(int const Button, int const Action)
{
	return false;
}

void ui_layer::on_window_resize(int w, int h)
{
	for (auto *panel : m_panels)
		panel->on_window_resize(w, h);
}

void ui_layer::update()
{
	for (auto *panel : m_panels)
		panel->update();

	for (auto it = m_ownedpanels.rbegin(); it != m_ownedpanels.rend(); it++)
	{
		(*it)->update();
		if (!(*it)->is_open)
			m_ownedpanels.erase(std::next(it).base());
	}
}

void ui_layer::render()
{
	// the frame may have been started by the ui of another mode, when the mode changes; the windows docked in the dockspace
	// of this one would come undocked if they were drawn in a frame without it
	if (m_dockspaceframe != ImGui::GetFrameCount())
	{
		render_dockspace();
		m_dockspaceframe = ImGui::GetFrameCount();
	}
	render_background();
	render_panels();
	render_tooltip();
	render_menu();
	render_quit_widget();
	render_hierarchy();
	// template method implementation
	render_();

	render_internal();
}

void ui_layer::render_internal()
{
	ImGui::Render();
	GfxRenderer->GetImguiRenderer()->Render();

	if (m_imguiio->ConfigFlags & ImGuiConfigFlags_ViewportsEnable)
	{
		// panels outside of the main window are drawn in their own windows, whose gl contexts are shared with the main one
		auto *context{glfwGetCurrentContext()};
		ImGui::UpdatePlatformWindows();
		ImGui::RenderPlatformWindowsDefault();
		GfxRenderer->Make_Current(context);
	}
}

void ui_layer::begin_ui_frame()
{
	// the colours follow the ui of the mode drawn
	if (palette() != m_palette)
	{
		m_accent = accent();
		imgui_colors(palette());
	}
	else if (rounded() && accent() != m_accent)
	{
		// the work mode changed: its colour in the accents
		m_accent = accent();
		ui_style::SetColours(m_palette, m_accent, Global.UIBgOpacity);
	}
	before_frame();
	begin_ui_frame_internal();
	render_dockspace();
	m_dockspaceframe = ImGui::GetFrameCount();
}

void ui_layer::begin_ui_frame_internal()
{
	GfxRenderer->GetImguiRenderer()->BeginFrame();
	// a test run without the assets (test.noassets) shows its interface to nobody and takes no input: the part of the frame of the
	// window system (its size, the mouse, the keyboard, the gamepads; a twentieth of a frame of a big scenery) is taken once, the
	// frames after it keep what it gave
	static bool platformframe{false};
	if (false == Global.test.skip_assets() || false == platformframe)
	{
		ImGui_ImplGlfw_NewFrame();
#ifdef __APPLE__
		if (macos::HasFramebufferScale())
		{
			// imgui takes the scale from glfwGetFramebufferSize(), which counts the pixels of the screen (GetFramebufferSize())
			int width{0};
			int height{0};
			int framebufferWidth{0};
			int framebufferHeight{0};
			glfwGetWindowSize(m_window, &width, &height);
			GetFramebufferSize(m_window, &framebufferWidth, &framebufferHeight);
			if ((width > 0) && (height > 0))
			{
				ImGui::GetIO().DisplayFramebufferScale = ImVec2(static_cast<float>(framebufferWidth) / static_cast<float>(width), static_cast<float>(framebufferHeight) / static_cast<float>(height));
			}
		}
#endif
		platformframe = true;
	}
	ImGui::NewFrame();
}

void ui_layer::render_quit_widget()
{
	if (!m_quit_active)
		return;

	ImGui::SetNextWindowSize(ImVec2(0, 0));
	ImGui::Begin(STR_C("Quit"), &m_quit_active, ImGuiWindowFlags_NoResize);
	ImGui::TextUnformatted(STR_C("Quit simulation?"));
	if (ImGui::Button(STR_C("Yes")))
		Application.queue_quit(false);

	ImGui::SameLine();
	if (ImGui::Button(STR_C("No")))
		m_quit_active = false;
	ImGui::End();
}

void ui_layer::render_hierarchy(){
	if(!m_editor_hierarchy)
		return;

	// fitted to the contents when it first appears; no auto resize, which a docked window can't do
	ImGui::SetNextWindowSize(ImVec2(0, 0), ImGuiCond_FirstUseEver);
	ImGui::Begin((std::string(STR_C("Scene Hierarchy")) + "###scenehierarchy").c_str(), &m_editor_hierarchy);
	ImGui::Text(STR_C("Registered nodes: %zu"), scene::Hierarchy.size());
    ImGui::BeginChild("hierarchy_list", ImVec2(500, 300), true);

	for (auto const &[entryFirst, entrySecond] : scene::Hierarchy)
        {
        	const std::string &uuid = entryFirst;
            scene::basic_node *node = entrySecond;

            if (node)
            {
                std::array<char, 512> buf{};
                std::format_to_n(buf.data(), buf.size() - 1, "{} | {} ({:.1f}, {:.1f}, {:.1f})",
                            node->name(),
                            uuid,
                            node->location().x,
                            node->location().y,
                            node->location().z);

                if (ImGui::Selectable(buf.data(), false))
                {
                    // Focus camera on selected node
                    auto const &node_pos = node->location();
                    auto const camera_offset = glm::dvec3(0.0, 10.0, -20.0);
					editor_mode::set_focus_active(false);
					TCamera &camera = editor_mode::get_camera(); 
					camera.Pos = node_pos + camera_offset;
				
                }

                if (ImGui::IsItemHovered())
                {
                    ImGui::SetTooltip(STR_C("UUID: %s\nNode type: %s"), uuid.c_str(), typeid(*node).name());
                }
            }
        }

    ImGui::EndChild();
    ImGui::End();

}
 
void ui_layer::set_cursor(int const Mode)
{
	// the cursor drawn into the picture: the one of the system hidden, so only that one shows, also in a capture of the window
	auto const hidden{Mode == GLFW_CURSOR_NORMAL && m_drawcursor};
	glfwSetInputMode(m_window, GLFW_CURSOR, hidden ? GLFW_CURSOR_HIDDEN : Mode);
	m_cursorvisible = Mode != GLFW_CURSOR_DISABLED;
	if (m_imguiio != nullptr)
		m_imguiio->MouseDrawCursor = m_drawcursor && m_cursorvisible;
}

void ui_layer::draw_cursor(bool const Draw)
{
	m_drawcursor = Draw;
	set_cursor(m_cursorvisible ? GLFW_CURSOR_NORMAL : GLFW_CURSOR_DISABLED);
}

void ui_layer::set_progress(std::string_view const Text)
{
	m_progresstext = Text;
}

void ui_layer::set_progress(float const progress, float const subtaskprogress)
{
	m_progress = progress * 0.01f;
	m_subtaskprogress = subtaskprogress * 0.01f;
}

void ui_layer::set_background(std::string const &Filename)
{
	m_background = Filename.empty() ? null_handle : GfxRenderer->Fetch_Texture(Filename);
}

void ui_layer::clear_panels()
{
	m_panels.clear();
	m_ownedpanels.clear();
}

void ui_layer::add_owned_panel(ui_panel *Panel)
{
	for (auto const &panel : m_ownedpanels)
		if (panel->name() == Panel->name())
		{
			delete Panel;
			return;
		}

	Panel->is_open = true;
	m_ownedpanels.emplace_back(Panel);
}

void ui_layer::render_panels()
{
	for (auto *panel : m_panels)
		panel->render();
	for (auto const &panel : m_ownedpanels)
		panel->render();

	if (m_imgui_demo)
		ImGui::ShowDemoWindow(&m_imgui_demo);
}

void ui_layer::render_tooltip() const
{
	if (!m_cursorvisible || m_imguiio->WantCaptureMouse || m_tooltip.empty())
		return;

	ImGui::BeginTooltip();
	ImGui::TextUnformatted(m_tooltip.c_str());
	ImGui::EndTooltip();
}

// the description shown when the cursor rests on an entry the menu of the editor shares with the one of the simulator: the
// descriptions came with the editor, and the menu of the simulator stays as it was
static void editor_description(std::string_view const Text)
{
	if (EditorModeFlag)
	{
		ui::rest_description(Text);
	}
}

void ui_layer::render_menu_contents()
{
	if (ImGui::BeginMenu(STR_C("General")))
	{
		{
			ui::host_only const hostonly;
			if (bool flag = DebugModeFlag; ImGui::MenuItem(STR_C("Debug mode"), nullptr, &flag))
			{
				command_relay relay;
				relay.post(user_command::debugtoggle, 0.0, 0.0, GLFW_RELEASE, 0);
			}
			hostonly.tooltip();
		}
		editor_description(STR_C("Turns the debug mode of the simulator on or off. It shows more in the windows and the log and allows the debug commands, such as the jump in time. In the Windows menu it adds the ImGui Demo and the Headlight config."));
		ImGui::MenuItem(STR_C("Quit"), "F10", &m_quit_active);
		editor_description(STR_C("Asks whether to quit the simulator: Y or Yes quits, N, No or F10 again leaves the question."));
		ImGui::EndMenu();
	}
	if (ImGui::BeginMenu(STR_C("Tools")))
	{
		static bool log = Global.iWriteLogEnabled & 1;

		ImGui::MenuItem(STR_C("Logging to log.txt"), nullptr, &log);
		editor_description(STR_C("Writes the messages of the simulator to its log file: log.txt in the game folder, or a file for each run in the logs folder when the simulator keeps them apart. Turned off, nothing more is written there until it's turned on again. The choice lasts until the simulator is closed."));
		if (log)
			Global.iWriteLogEnabled |= 1;
		else
			Global.iWriteLogEnabled &= ~1;

		if (ImGui::MenuItem(STR_C("Screenshot"), "PrtScr"))
			Application.queue_screenshot();
		editor_description(STR_C("Saves the picture of the window as a PNG file in the screenshots folder, named by the date and time. The file is written in the background, a moment after the click."));
		render_tools_menu();
		ImGui::EndMenu();
	}
	if (ImGui::BeginMenu(STR_C("Windows")))
	{
		ImGui::MenuItem(STR_C("Log"), "F9", &m_logpanel.is_open);
		editor_description(STR_C("The window with the messages of the simulator as they are written to its log file, the newest at the bottom. Warnings and errors of the scenery show up here too."));
		render_debug_windows_entries();
		ui::render_sound_menu();
		if(EditorModeFlag){
			render_hierarchy_entry();
			if (bool change_history_enabled = editor_mode::change_history(); ImGui::MenuItem(STR_C("Change History"), nullptr, &change_history_enabled))
			{
				editor_mode::set_change_history(change_history_enabled);
			}
			ui::rest_description(STR_C("The window of the changes made in this session, the newest at the end, which Ctrl+Z takes back one by one. In it you set how many changes are kept and how far from the camera an object may be placed."));
			if (bool settings_open = editor_mode::settings_open(); ImGui::MenuItem(STR_C("Editor Settings"), nullptr, &settings_open))
			{
				editor_mode::set_settings_open(settings_open);
			}
			ui::rest_description(STR_C("The settings of the editor, such as the colours of the interface, the node bank and the signals. They are kept in eu07_editor.ini in the user's profile and come back at the next start."));
		}
		render_windows_menu();
		ImGui::EndMenu();
	}
}

void ui_layer::render_debug_windows_entries()
{
	if (false == DebugModeFlag)
		return;
	ImGui::MenuItem(STR_C("ImGui Demo"), nullptr, &m_imgui_demo);
	editor_description(STR_C("The demo window of ImGui, the library these windows are made with. For those who work on the interface."));
	// the debug windows of the renderer, each on its own
	if (ImGui::BeginMenu(STR_C("Renderer")))
	{
		gfx::debug_windows_menu();
		ImGui::EndMenu();
	}
}

void ui_layer::render_hierarchy_entry()
{
	ImGui::MenuItem(STR_C("Scene Hierarchy"), nullptr, &m_editor_hierarchy);
	ui::rest_description(STR_C("The list of the nodes registered in the scene. A click on one takes the camera to it, and its identifier and type show when the cursor is over it."));
}

void ui_layer::render_menu()
{
	if (glm::dvec2 const mousepos = Global.cursor_pos; m_suppress_menu || (false == m_menu_always && !((Global.ControlPicking && mousepos.y < 50.0f) || m_imguiio->WantCaptureMouse)))
		return;

	if (ImGui::BeginMainMenuBar())
	{
		render_menu_contents();
		ImGui::EndMainMenuBar();
	}
}

void ui_layer::render_background() const
{
	draw_background(*ImGui::GetBackgroundDrawList(ImGui::GetMainViewport()));
}

void ui_layer::draw_background( ImDrawList &List ) const
{
	if (m_background == 0)
		return;

	ImVec2 display_size = ImGui::GetIO().DisplaySize;
	ITexture &tex = GfxRenderer->Texture(m_background);
	tex.create();

	auto tex_w = (float)tex.get_width();
	auto tex_h = (float)tex.get_height();

	// skalowanie "cover" – wypełnia cały ekran, zachowując proporcje
	float scale_factor = display_size.x / display_size.y > tex_w / tex_h ? display_size.x / tex_w : display_size.y / tex_h;

	ImVec2 image_size(tex_w * scale_factor, tex_h * scale_factor);

	// wyśrodkowanie obrazka
	ImVec2 start_position((display_size.x - image_size.x) * 0.5f, (display_size.y - image_size.y) * 0.5f);
	ImVec2 end_position(start_position.x + image_size.x, start_position.y + image_size.y);

	// obrazek jest odwrócony w pionie – odwracamy UV
	List.AddImage((ImTextureID)(intptr_t)(tex.get_id()), start_position, end_position, ImVec2(0, 1), ImVec2(1, 0));
}
