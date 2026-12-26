/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/offscreen_standalone.h"

#include "rendering/renderer.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"

#include <stdexcept>

namespace offscreen
{

namespace
{

// creates the hidden window with the gl context for the renderer. on a computer without a graphics driver able to provide
// gl 4.6 the software rasterizer of mesa can take over: on linux mesa picks it by itself, on windows its opengl32.dll
// (with the libraries it needs) is looked for in the mesa folder.
// llvmpipe implements everything gl 4.6 adds, but reports 4.5 (no formal 4.6 conformance), hence the version override
GLFWwindow *createContext(bool const Software)
{
	if (Software)
	{
#ifdef _WIN32
		auto const folder{std::filesystem::absolute("mesa")};
		::SetDllDirectoryW(folder.wstring().c_str());
		::_putenv_s("MESA_GL_VERSION_OVERRIDE", "4.6");
		::_putenv_s("MESA_GLSL_VERSION_OVERRIDE", "460");
#else
		::setenv("LIBGL_ALWAYS_SOFTWARE", "1", 1);
		::setenv("MESA_GL_VERSION_OVERRIDE", "4.6", 1);
		::setenv("MESA_GLSL_VERSION_OVERRIDE", "460", 1);
#endif
	}
	if (glfwInit() == GLFW_FALSE)
	{
		return nullptr;
	}
	glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
	glfwWindowHint(GLFW_CLIENT_API, GLFW_OPENGL_API);
	glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
	glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
	glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
	glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 6);
	if (Global.gfx_gldebug)
		glfwWindowHint(GLFW_OPENGL_DEBUG_CONTEXT, GLFW_TRUE);
	auto *window{glfwCreateWindow(64, 64, "eu07 previews", nullptr, nullptr)};
	if (window == nullptr)
	{
		glfwTerminate();
		return nullptr;
	}
	glfwMakeContextCurrent(window);
	if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress))
	{
		glfwDestroyWindow(window);
		glfwTerminate();
		return nullptr;
	}
	return window;
}

} // namespace

void Report(std::string const &Text, bool const Error)
{
	std::fprintf((Error ? stderr : stdout), "%s\n", Text.c_str());
	std::fflush(Error ? stderr : stdout);
	if (Error)
	{
		// goes to the log as well
		ErrorLog(Text);
	}
	else
	{
		WriteLog(Text);
	}
}

bool ParseNumber(char const *Text, int &Value)
{
	try
	{
		std::size_t used{0};
		auto const value{std::stoi(Text, &used)};
		if (Text[used] != '\0')
		{
			return false;
		}
		Value = value;
		return true;
	}
	catch (std::logic_error const &) // not a number, or one out of range
	{
		return false;
	}
}

void Prepare()
{
#ifdef _WIN32
	// the simulator is a windows application, so the console it was started from has to be joined to report progress
	if (::AttachConsole(ATTACH_PARENT_PROCESS))
	{
		FILE *stream{nullptr};
		freopen_s(&stream, "CONOUT$", "w", stdout);
		freopen_s(&stream, "CONOUT$", "w", stderr);
	}
#endif
	// settings of the simulator, for the paths and the graphics options which aren't set for the previews below
	if (auto const inipath{user_config_path("eu07.ini")}; false == inipath.empty() && std::filesystem::exists(inipath))
	{
		Global.LoadIniFile(inipath.string());
	}
	else
	{
		Global.LoadIniFile("eu07.ini");
	}
	// the settings are read, so the log service writes as it goes instead of holding everything until it stops
	OpenLogFiles();
	// the progress goes to the console, the log keeps the details
	Global.iWriteLogEnabled &= ~2;
}

bool StartRenderer(bool const Software, bool const Shadows)
{
	// the full renderer, drawing offscreen
	Global.GfxRenderer = "default";
	Global.gfx_skippipeline = false;
	Global.gfx_postfx_motionblur_enabled = false;
	Global.gfx_postfx_chromaticaberration_enabled = false;
	Global.gfx_postfx_ao = 0;
	Global.gfx_envmap_enabled = false;
	Global.gfx_shadowmap_enabled = Shadows;
	Global.shadowtune.map_size = std::max(Global.shadowtune.map_size, 2048u);
	Global.iMultisampling = 0;
	Global.vr = false;
	Global.extra_viewports.clear();
	Global.VSync = false;
	Global.fb_size = {64, 64};
	Global.window_size = {64, 64};
	Global.gfx_framebuffer_width = 64;
	Global.gfx_framebuffer_height = 64;
	Global.gfx_texture_streaming = false;
	Global.gfx_texture_releasedistance = 0.f;
	// summer daylight, which picks the seasonal variants of models and materials and keeps the lamps off
	Global.Season = "summer:";
	Global.Overcast = 0.f;
	Global.fLuminance = 1.0;

	auto *window{createContext(Software)};
	if ((window == nullptr) && (false == Software))
	{
		Report("no gl 4.6 context from the graphics driver, trying the software renderer");
		window = createContext(true);
	}
	if (window == nullptr)
	{
#ifdef _WIN32
		Report("failed to create gl 4.6 context. for computers without a capable graphics driver put opengl32.dll of mesa (with the libraries it comes with) in the mesa folder", true);
#else
		Report("failed to create gl 4.6 context. without a display run it through xvfb-run", true);
#endif
		return false;
	}
	GfxRenderer = gfx_renderer_factory::get_instance()->create("modern");
	if ((!GfxRenderer) || (false == GfxRenderer->Init(window)))
	{
		Report("failed to initialize the renderer", true);
		return false;
	}
	Report(std::string("renderer: ") + reinterpret_cast<char const *>(glGetString(GL_RENDERER)));
	return true;
}

} // namespace offscreen
