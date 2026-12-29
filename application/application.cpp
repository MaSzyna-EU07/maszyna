/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/application.h"
#include "application/discordpresence.h"
#include "application/drivermode.h"
#include "application/framebuffersize.h"
#include "application/windowsize.h"
#include "application/editormode.h"
#include "application/scenarioloadermode.h"
#include "launcher/launchermode.h"

#include "utilities/Globals.h"
#include "utilities/utilities.h"
#include "simulation/simulation.h"
#include "scene/scene.h"
#include "simulation/memoryreport.h"
#include "world/powerline_node.h"
#include "simulation/simulationsounds.h"
#include "simulation/blackboxrecorder.h"
#include "vehicle/Train.h"
#include "utilities/dictionary.h"
#include "scene/sceneeditor.h"
#include "scene/farterrain.h"
#include "scene/grassclumps.h"
#include "scene/grassground.h"
#include "rendering/renderer.h"
#include "rendering/geometrystreamer.h"
#include "rendering/common/modelprefetch.h"
#include "application/uilayer.h"
#include "utilities/filesopenedahead.h"
#include "utilities/Logs.h"
#include "utilities/logfiles.h"
#include "world/SleeperWorker.h"
#include "rendering/screenshot.h"
#include "utilities/translation.h"
#include "utilities/Timer.h"
#include "utilities/memorystats.h"
#include "utilities/framepacer.h"
#include "utilities/hardwareprobe.h"
#include "version_info.h"
#include "simulation/simulationtest.h"
#include "simulation/simulationsnapshotworld.h"
#include "utilities/physicslog.h"
#include "utilities/crashdump.h"
#include "utilities/sessionstate.h"
#include "utilities/gpupolicy.h"
#include "application/modelview.h"
#include "utilities/hardwareinfo.h"
#include <algorithm>
#include <chrono>
#include <filesystem>
#include <format>
#include <fstream>
#include <map>
#include <mutex>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <vector>
#include "physics/vehicle.h"

#if WITH_DISCORD_RPC
#include "ref/discord-rpc/include/discord_rpc.h"
#include <discord_rpc.h>
#endif

#include "rendering/common/watersurroundings.h"

#ifdef _WIN32
#pragma comment(lib, "dsound.lib")
#pragma comment(lib, "winmm.lib")
#pragma comment(lib, "setupapi.lib")
#pragma comment(lib, "dbghelp.lib")
#pragma comment(lib, "version.lib")
#include <timeapi.h>
#endif

#ifdef __APPLE__
#include "application/macoswindow.h"
#endif

#ifdef __unix__
#include <unistd.h>
#include <sys/stat.h>
#endif

eu07_application Application;
screenshot_manager screenshot_man;
ui_layer uilayerstaticinitializer;

namespace
{
// gfx.textures.streaming not set in eu07.ini: the textures are streamed with the vulkan renderer, which was measured with it, and
// read whole with opengl as before
void default_texture_streaming()
{
	if (Global.gfx_texture_streaming_set)
		return;
	Global.gfx_texture_streaming = (Global.GfxRenderer == "vulkan");
	// the settings were logged before the renderer was chosen
	if (Global.gfx_texture_streaming)
		WriteLog("gfx.textures.streaming yes: the default of the vulkan renderer");
}

#ifdef _WIN32
// a window nothing was drawn in yet shows white, and the first frame comes only once the renderer, the sound and the data are ready
void paintWindowBlack(HWND const window)
{
	auto *const context{::GetDC(window)};
	if (context == nullptr)
		return;
	RECT area{};
	::GetClientRect(window, &area);
	::FillRect(context, &area, static_cast<HBRUSH>(::GetStockObject(BLACK_BRUSH)));
	::ReleaseDC(window, context);
}

// windows wakes a sleeping thread of a process which didn't ask for a finer timer in steps of up to ~15.6 ms.
// the wait of fpslimit sleeps, so a 10 ms frame slot of fpslimit 100 ended ~15.6 ms later, the pacer made it up
// with no wait in the next frame, and the frames came in turns long and short: with vsync on, shown for one or
// two refreshes of the screen. the finer timer is asked for only with fpslimit, the only steady sleeper of the
// main loop, as it costs some power for as long as it's held
bool timer_period_set{false};
#endif

// asks for the finer timer once, when fpslimit is set
void begin_timer_period()
{
#ifdef _WIN32
	if (!timer_period_set && Global.minframetime.count() > 0.f)
		timer_period_set = (timeBeginPeriod(1) == TIMERR_NOERROR);
#endif
}

void end_timer_period()
{
#ifdef _WIN32
	if (timer_period_set)
		timeEndPeriod(1);
	timer_period_set = false;
#endif
}

// debug.perflog: every so many seconds the tables of the debug panel of the renderer, its times on the cpu and the gpu by the pass
// and its counts of the draws, appended to perf.txt beside the log (emptied at the first write of the run), to tell what slows the
// frame down while the game runs
void write_performance_log()
{
	if ((Global.debug_perflog <= 0.f) || (GfxRenderer == nullptr) || (false == simulation::is_ready))
		return;
	// the frames between two writes: the longest and how many took long, which the averages of the tables don't show
	static auto last{std::chrono::steady_clock::now()};
	static auto next{last + std::chrono::seconds(5)};
	static bool started{false};
	static double longest{0.0};
	static int slow{0};
	static int stalled{0};
	static int frames{0};
	// the frames by their time in whole milliseconds, for the share of the slow ones over a drive (the writes summed)
	static std::map<int, int> bytime;
	auto const now{std::chrono::steady_clock::now()};
	auto const frame{std::chrono::duration<double, std::milli>(now - last).count()};
	last = now;
	Timer::subsystem.watch_vehicles();
	longest = std::max(longest, frame);
	slow += (frame > 25.0 ? 1 : 0);
	stalled += (frame > 50.0 ? 1 : 0);
	++frames;
	++bytime[static_cast<int>(frame)];
	// a frame held long: at once, what of it took the time, which the averages of the next write would hide
	if (frame > 200.0)
	{
		std::ofstream held{"perf.txt", started ? std::ios::app : std::ios::trunc};
		started = true;
		auto const &parts{Timer::subsystem};
		auto const took{[](Timer::stopwatch const &Part) { return Part.last().count() / 1000.0; }};
		held << std::format("held frame {:.0f} ms at {:.1f} s, camera {:.1f} {:.1f} {:.1f}: render {:.1f} ms (colour {:.1f}, shadows {:.1f}, reflections {:.1f}, gui {:.1f}, animate {:.1f}, swap {:.1f}), simulation {:.1f} ms\n",
		    frame, Timer::GetTime(), Global.pCamera.Pos.x, Global.pCamera.Pos.y, Global.pCamera.Pos.z, took(parts.gfx_total), took(parts.gfx_color), took(parts.gfx_shadows), took(parts.gfx_reflections),
		    took(parts.gfx_gui), took(parts.gfx_animate), took(parts.gfx_swap), took(parts.sim_total));
	}
	if (now < next)
		return;
	next = now + std::chrono::milliseconds(static_cast<long long>(Global.debug_perflog * 1000.f));
	std::ofstream out{"perf.txt", started ? std::ios::app : std::ios::trunc};
	started = true;
	out << std::format("==== {:.1f} s, {} frames, the longest {:.1f} ms, {} over 25 ms, {} over 50 ms\n", Timer::GetTime(), frames, longest, slow, stalled);
	out << "frames by their time [ms: frames]:";
	for (auto const &[milliseconds, count] : bytime)
		out << std::format(" {}:{}", milliseconds, count);
	out << "\n";
	bytime.clear();
	longest = 0.0;
	slow = 0;
	stalled = 0;
	frames = 0;
	// the simulation of the drawn frame, part by part, and what the vehicle update went through in its last frame
	auto const &parts{Timer::subsystem};
	auto const &vehicles{parts.vehicleslast};
	out << std::format("simulation: {:.2f} ms, vehicles {:.2f} ms (prepare {:.2f}, forces {:.2f}, update {:.2f}, of it ai {:.2f}), cabs {:.2f} ms, events {:.2f} ms\n",
	    parts.sim_total.average(), parts.sim_dynamics.average(), parts.vehicles_prepare.average(), parts.vehicles_forces.average(), parts.vehicles_update.average(),
	    parts.vehicles_ai.average(), parts.sim_trains.average(), parts.sim_events.average());
	out << std::format("vehicles: {} enabled, {} with the ai, {} with the physics on, {} kinematic, {} steps, {} threads\n", vehicles.enabled, vehicles.ai, vehicles.active, vehicles.kinematic, vehicles.steps,
	    vehicles.threads);
	out << std::format("simulation parts [ms]: scripting {:.2f}, environment {:.2f}, commands {:.2f}, ui {:.2f}, camera {:.2f}, precipitation {:.2f}, animations {:.2f}, powergrid {:.2f}, roads {:.2f}, secondary {:.2f}, lights {:.2f}, poses {:.2f}\n",
	    parts.sim_scripting.average(), parts.sim_environment.average(), parts.sim_commands.average(), parts.sim_ui.average(), parts.sim_camera.average(), parts.sim_precipitation.average(),
	    parts.sim_animations.average(), parts.sim_powergrid.average(), parts.sim_roads.average(), parts.sim_secondary.average(), parts.sim_lights.average(), parts.sim_poses.average());
	out << std::format("main loop parts [ms]: input {:.2f}, ui frame {:.2f}, audio {:.2f}, particles {:.2f}, renderer update {:.2f}, terrain {:.2f}, tasks {:.2f}, render {:.2f}, frame start {:.2f}, sync {:.2f}, poses {:.2f}, swap {:.2f}\n",
	    parts.loop_input.average(), parts.loop_ui_frame.average(), parts.loop_audio.average(), parts.loop_particles.average(), parts.loop_renderer_update.average(), parts.loop_terrain.average(),
	    parts.loop_tasks.average(), parts.gfx_total.average(), parts.loop_frame_start.average(), parts.loop_sync.average(), parts.loop_poses.average(), parts.loop_swap.average());
	out << GfxRenderer->info_times() << "\n" << GfxRenderer->info_stats() << "\n";
}
} // namespace

#ifdef _WIN32
extern "C"
{
	GLFWAPI HWND glfwGetWin32Window(GLFWwindow *window);
}

LRESULT APIENTRY WndProc(HWND hWnd, UINT uMsg, WPARAM wParam, LPARAM lParam);
extern HWND Hwnd;
extern WNDPROC BaseWindowProc;
#endif

// user input callbacks

void focus_callback(GLFWwindow *window, int focus)
{
	ui_layer::focus_callback(focus);
	Application.on_focus_change(window, focus != 0);
}

// the other windows: the extra views and the screens of the cab. the ones of the panels have the callback of the ui
void child_focus_callback(GLFWwindow *window, int focus)
{
	Application.on_focus_change(window, focus != 0);
}

// the close button of the window, Alt+F4: the mode may keep the window open to ask first
void close_callback(GLFWwindow *window)
{
	if (Application.hold_quit())
		glfwSetWindowShouldClose(window, GLFW_FALSE);
}

void cursor_enter_callback(GLFWwindow *, int entered)
{
	if (scripted_input::HoldsMouse())
		return;
	ui_layer::cursor_enter_callback(entered);
}

void framebuffer_resize_callback(GLFWwindow *window, int, int)
{
	int width{0};
	int height{0};
	GetFramebufferSize(window, &width, &height);
	Global.fb_size = glm::ivec2(width, height);
}

void window_resize_callback(GLFWwindow *, int w, int h)
{
	Global.window_size = glm::ivec2(w, h);
	Application.on_window_resize(w, h);
}

void cursor_pos_callback(GLFWwindow *, double x, double y)
{
	if (scripted_input::HoldsMouse())
		return;
	ui_layer::cursor_pos_callback(x, y);
	Global.cursor_pos = glm::ivec2(x, y);
	Application.on_cursor_pos(x, y);
}

void mouse_button_callback(GLFWwindow *, int button, int action, int mods)
{
	if (scripted_input::HoldsMouse())
		return;
	Application.on_mouse_button(button, action, mods);
}

void scroll_callback(GLFWwindow *, double xoffset, double yoffset)
{
	if (scripted_input::HoldsMouse())
		return;
	Application.on_scroll(xoffset, yoffset);
}

void key_callback(GLFWwindow *, int key, int scancode, int action, int mods)
{
	if (scripted_input::driving())
		return;

	Application.on_key(key, scancode, action, mods);
}

void char_callback(GLFWwindow *, unsigned int c)
{
	if (scripted_input::driving())
		return;
	Application.on_char(c);
}

namespace
{

// what glfw says went wrong during the start (init()), such as why the window or its context couldn't be made (no
// OpenGL driver, no pixel format that fits). each message once, so one repeated, for each window or worker's context,
// is told once. glfw may call this from any thread that uses it
void glfw_error_callback(int const Code, char const *Description)
{
	auto message{std::format("GLFW error 0x{:08X}: {}", static_cast<unsigned int>(Code), Description != nullptr ? Description : "(no description)")};

	static std::mutex reportedmutex;
	static std::set<std::string, std::less<>> reported;
	{
		std::scoped_lock lock(reportedmutex);
		if (false == reported.insert(message).second)
			return;
	}
	ErrorLog(message);
}

#ifdef WITH_CRASHPAD
// there while the renderer starts (init_gfx()): left behind by a start which crashed in it
constexpr char const *GFX_START_MARK{"crashdumps/gfx_start.pending"};
#endif

// the mark of the start of the renderer put down (Starting) or taken away
void mark_gfx_start(bool const Starting)
{
#ifdef WITH_CRASHPAD
	std::error_code error;
	if (Starting)
	{
		std::ofstream mark(GFX_START_MARK, std::ios::trunc);
	}
	else
	{
		std::filesystem::remove(GFX_START_MARK, error);
	}
#else
	(void)Starting;
#endif
}

// the crash made on purpose for Moment, if armed; -crashtest fatal reports an error first, as a device lost is reported
// before the crash it leads to
void trigger_crash_test(crashdump::CrashTestMoment const Moment)
{
	if (crashdump::CrashTestReportsFirst(Moment))
	{
		crashdump::ReportFatal("crash_test", "crash test: an error reported before the crash");
	}
	crashdump::TriggerCrashTest(Moment);
}

// the question about the report of the last crash, asked before the renderer starts when that crash came while it started: the window
// of the question is drawn by the renderer (run_crashgui()), so a crash in its start, which repeats at every start, would never let it
// show. a box of the system asks instead, on Windows, where the reports are made
void ask_crash_report_before_gfx()
{
#if defined(WITH_CRASHPAD) && defined(_WIN32)
	std::error_code error;
	if ((false == crashreport_is_pending()) || Global.test.enabled || (false == std::filesystem::exists(GFX_START_MARK, error)))
	{
		return;
	}
	auto const polish{Global.asLang == "pl"};
	auto const *text{
		polish ? L"Podczas ostatniego uruchomienia symulator uległ awarii przy uruchamianiu grafiki.\nWysłać raport o błędzie do deweloperów?" :
		         L"The simulator crashed while starting the graphics during the last launch.\nSend the crash report to the developers?"};
	auto const *caption{polish ? L"Raportowanie błędów" : L"Crash reporting"};
	if (::MessageBoxW(nullptr, text, caption, MB_YESNO | MB_ICONERROR) == IDYES)
	{
		crashreport_upload_accept();
	}
	else
	{
		crashreport_upload_reject();
	}
#endif
}

// the texts of the window with the questions about the crash of the last run
struct crash_texts
{
	char const *title;
	char const *question;
	char const *provider; // the name of the service follows
	char const *accept;
	char const *automatic;
	char const *hint;
	char const *reject;
};

constexpr crash_texts crash_texts_pl{
    "Raportowanie błędów",
    "Podczas ostatniego uruchomienia symulatora wystąpił błąd.\nWysłać raport o błędzie do deweloperów?\n",
    "Usługa udostępniana przez ",
    "Tak",
    "W przyszłości przesyłaj raporty o błędach automatycznie",
    "W celu wyłączenia tej funkcji będzie trzeba skasować plik crashdumps/autoupload_enabled.conf",
    "Nie"};

constexpr crash_texts crash_texts_en{
    "Crash reporting",
    "Crash occurred during last launch of the simulator.\nSend crash report to developers?\n",
    "Service provided by ",
    "Yes",
    "In future send crash reports automatically",
    "To disable this feature remove file crashdumps/autoupload_enabled.conf",
    "No"};

// the questions about the crash of the last run, a frame of their ui
void render_crash_questions(bool &accepted, bool &automatic, bool &rejected)
{
	auto const &texts{Global.asLang == "pl" ? crash_texts_pl : crash_texts_en};

	ui_layer::begin_ui_frame_internal();

	ImGui::Begin(texts.title, nullptr, ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoResize);
	ImGui::TextUnformatted(texts.question);
	ImGui::TextUnformatted((texts.provider + crashreport_get_provider() + "\n").c_str());
	accepted = ImGui::Button(texts.accept, ImVec2S(60, 0));
	ImGui::SameLine();
	ImGui::Checkbox(texts.automatic, &automatic);

	ImGui::SameLine();
	ImGui::TextDisabled("(?)");
	if (ImGui::IsItemHovered())
	{
		ImGui::BeginTooltip();
		ImGui::TextUnformatted(texts.hint);
		ImGui::EndTooltip();
	}

	ImGui::NewLine();
	rejected = ImGui::Button(texts.reject, ImVec2S(60, 0));
	ImGui::End();

	ui_layer::render_internal();
}

} // namespace

// public:

void eu07_application::queue_screenshot(bool const withInterface)
{
	m_screenshot_queued = true;
	screenshotInterface = withInterface;
}

int eu07_application::run_crashgui()
{
	bool autoup = false;
	bool y{false};
	bool n{false};

	// the questions are the ui of the frames the renderer draws (render_ui()), whichever api it is: the window has no opengl
	// context with vulkan
	m_crashui = [&y, &autoup, &n]() { render_crash_questions(y, autoup, n); };

	while (!glfwWindowShouldClose(m_windows.front()))
	{
		glfwPollEvents();

		y = false;
		n = false;
		if (!GfxRenderer->Render())
			break;
		GfxRenderer->SwapBuffers();

		if (y)
		{
			crashreport_upload_accept();
			if (autoup)
				crashreport_set_autoupload();
			m_crashui = nullptr;
			return 0;
		}

		if (n)
		{
			crashreport_upload_reject();
			m_crashui = nullptr;
			return 0;
		}
	}
	m_crashui = nullptr;
	// the player closed the window: the simulator closes with it, as it always has, but that is no failed start
	return 1;
}
#if WITH_DISCORD_RPC
namespace
{

// what the presence tells of the player's vehicle
void describeVehicle(discord_presence_texts &texts)
{
	std::string PlayerVehicle = simulation::Train->name();
	// make to upper
	for (auto &c : PlayerVehicle)
		c = static_cast<char>(toupper(c));

	texts.details = Translations().lookup_s("Driving: ") + PlayerVehicle;

	auto playerTrainVelocity = static_cast<uint16_t>(simulation::Train->Dynamic()->GetVelocity());
	if (playerTrainVelocity > 1)
	{
		// ikonka ze jedziemy i nie spimy
		texts.small_image_key = "driving";
		texts.small_image_text = std::format("{}{} km/h", Translations().lookup_s("Speed: "), playerTrainVelocity);
	}
	else
	{
		// krecimy postoj
		texts.small_image_key = "halt";
		texts.small_image_text = Translations().lookup_s("Stopped");
	}
}

} // namespace

void eu07_application::DiscordRPCService()
{
	// initialize discord-rpc
	WriteLog("Initializing Discord Rich Presence...");
	static const char *discord_app_id = "1343662664504840222";
	DiscordEventHandlers handlers;
	memset(&handlers, 0, sizeof(handlers));
	Discord_Initialize(discord_app_id, &handlers, 1, nullptr);

	// calculate startup timestamp
	auto now = std::chrono::system_clock::now();
	auto now_c = std::chrono::system_clock::to_time_t(now);

	// Init RPC object
	static DiscordRichPresence discord_rpc;
	memset(&discord_rpc, 0, sizeof(discord_rpc));
	discord_rpc.startTimestamp = static_cast<int64_t>(now_c);
	discord_presence_texts texts;
	auto const update{[&texts]() {
		texts.show(discord_rpc);
		Discord_UpdatePresence(&discord_rpc);
	}};

	// run loop
	while (!glfwWindowShouldClose(m_windows.front()) && !m_modestack.empty() && !Global.applicationQuitOrder)
	{
		auto currentMode = m_modestack.top();
		if (currentMode == mode::launcher)
		{
			// in launcher mode

			texts.state = Translations().lookup_s("In main menu");
			texts.details = Translations().lookup_s("Browsing scenarios...");
			texts.large_image_key.clear();
			// RPC upload
			update();

			std::this_thread::sleep_for(std::chrono::milliseconds(5000)); // update RPC every 5 secs
			continue;
		}
		else if (currentMode == mode::scenarioloader)
		{
			std::string rpcScnName = Global.SceneryFile;
			if (rpcScnName[0] == '$')
				rpcScnName.erase(0, 1);
			rpcScnName.erase(rpcScnName.size() - 4, 4);
			if (rpcScnName.find('_') != std::string::npos)
			{
				std::ranges::replace(rpcScnName, '_', ' ');
			}

			// realworld timestamp from datetime
			texts.state = Translations().lookup_s("Scenery: ") + rpcScnName;
			texts.details = Translations().lookup_s("Loading scenery...");
			texts.large_image_key = "logo";

			// RPC upload
			update();

			std::this_thread::sleep_for(std::chrono::milliseconds(5000)); // update RPC every 5 secs
			continue;
		}

		if (currentMode != mode::driver)
		{
			// the editor and the other modes: nothing to tell, without spinning a core on it
			std::this_thread::sleep_for(std::chrono::milliseconds(250));
			continue;
		}

		// Discord RPC updater
		if (simulation::is_ready)
		{
			if (simulation::Train != nullptr)
				describeVehicle(texts);

			update();
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(5000)); // update RPC every 5 secs
	}

	Discord_Shutdown();

}
#endif

namespace
{

// a model opened from Explorer (-model): the game reads its data in the folder of the exe, wherever it was started from, and the
// file is named whole while the folder it was started from is known
void openAskedModel(std::span<char *const> const arguments)
{
	if (false == model_view::Asked(arguments))
		return;
	if (auto const model{std::ranges::find_if(arguments, [](char const *Argument) { return std::string_view{Argument} == "-model"; })}; model + 1 < arguments.end())
	{
		Global.model_view = std::filesystem::absolute(std::filesystem::path{*(model + 1)}).generic_string();
		if (auto const root{model_view::DataRoot(Global.model_view)}; root.has_value())
			model_view::SetOwnData(*root);
	}
	std::error_code error;
	std::filesystem::current_path(model_view::GameFolder(), error);
	crashdump::UseCurrentFolder();
}

// the files the last load of the scenario given on the command line opened are opened from now on, while the window, the
// renderer and the sound start (file.openahead). not for the editor nor the model view, nor without a scenario (the launcher)
void openFilesAhead()
{
	if (false == Global.file_open_ahead || Global.SceneryFile.empty() || Global.editor_session)
		return;
	if (auto const list{files_opened_ahead::ListFile(Global.SceneryFile)}; false == list.empty())
		files_opened_ahead::OpenAhead(list);
}

// the marker of the start, which the starter reads when the start doesn't get to the first frame: it offers the safe mode
void beginCrashSession()
{
	crashdump::SessionInfo session;
	session.folder = std::filesystem::current_path() / "crashdumps";
	session.sessionId = crashdump::ReportUuid();
	session.shortId = crashdump::ShortId();
	session.gitSha = GIT_SHA;
	session.renderer = Global.GfxRenderer;
	auto const *launcherName{std::getenv("EU07_LAUNCHER")};
	session.launcher = launcherName != nullptr ? launcherName : "";
	auto const *safemode{std::getenv("EU07_SAFE_MODE")};
	session.safeMode = (safemode != nullptr) && (std::string_view{safemode} == "1");
	crashdump::BeginSession(session);
	if (session.safeMode)
		WriteLog("Started in the safe mode of the starter");
}

} // namespace

// the scripts which draw the screens of the cabs
void eu07_application::init_screens()
{
	if (Global.luascreens_enabled || Global.wasm_enabled)
	{
		m_screenqueue.init();
		if (Global.screens_gpupost)
		{
			m_screenqueue.set_post_processor(GfxRenderer->Screen_post_processor());
		}
	}
}

int eu07_application::init(int Argc, char *Argv[])
{

	int result{0};
	openAskedModel(std::span{Argv, static_cast<std::size_t>(Argc)});
	// a test run is known before anything is logged: whoever started it reads its result on the standard output,
	// which the log isn't written to then (eu07/maszyna#541)
	Global.test.enabled = simulation::parse_test_command_line(std::span<char const *const>(Argv, static_cast<std::size_t>(Argc))).enabled;
	// start logging service
	std::thread sLoggingService(LogService);
	Global.threads.try_emplace("LogService", std::move(sLoggingService));

	init_debug();
	result = init_settings(Argc, Argv);
	// the log files are named by the settings (multiplelogs), so they are cleared and opened once those are read
	init_files();
	if (result != 0)
	{
		ErrorLog("Failed to initialize settings! Maybe you're missing eu07.ini file?");
		return result;
	}
	openFilesAhead();
	// fpslimit is known now
	begin_timer_period();
	// the crashes the simulator can't report itself go to eu07_wer.dll, unless crashdump.wer says no; not for a test run,
	// which leaves nothing behind in the registry of whoever runs it
	crashdump::EnableWerHelper(Global.crashdump_wer && (false == Global.test.enabled));
	// a test run starts no marker, nobody is to recover it
	if (false == Global.test.enabled)
	{
		beginCrashSession();
	}
	// a crash made on purpose at the start (-crashtest <kind> startup), the log already being written
	trigger_crash_test(crashdump::CrashTestMoment::startup);

	// the run's seed, settled once and kept in Globals: the engines come out of it.
	// narrowed on purpose - mt19937 and seed_of() both work on 32 bits, and that is
	// the seed somebody can write down and pass on
	if (false == Global.random_seed_given)
		Global.random_seed = static_cast<std::uint32_t>(true_random_seed());
	Global.random_engine.seed(Global.random_seed);
	Global.local_random_engine.seed(Global.random_seed);

	// configure the OS console according to Globals.ShowSystemConsole.
	// must run AFTER init_settings (so the ini-loaded value is honoured) and
	// BEFORE the first WriteLog below (so colored \033[...] sequences emitted
	// by utilities/Logs.cpp land in a console with VT processing enabled).
	init_console();

	WriteLog("Starting MaSzyna rail vehicle simulator (release: " + Global.asVersion + ")");
	WriteLog("For online documentation and additional files refer to: http://eu07.pl");
	WriteLog("Authors: Marcin_EU, McZapkie, ABu, Winger, Tolaris, nbmx, OLO_EU, Bart, Quark-t, "
	         "ShaXbee, Oli_EU, youBy, KURS90, Ra, hunter, szociu, Stele, Q, firleju and others");

	if (!crashreport_get_provider().empty())
		WriteLog("Crashdump analysis provided by " + crashreport_get_provider() + "\n");

	{
		WriteLog("// settings");
		std::stringstream settingspipe;
		Global.export_as_text(settingspipe);
		WriteLog(settingspipe.str());
	}

	// the cpu, the memory and the graphics adapters, for the bug reports
	hardware::log_system();

	WriteLog("// startup");

	if ((result = init_glfw()) != 0)
	{
		ErrorLog("Failed to initialize glfw!");
		return result;
	}

	if ((result = init_locale()) != 0)
	{
		ErrorLog("Failed to initialize locales! Maybe you're missing lang directory?");
		return result;
	}

	ask_crash_report_before_gfx();
	mark_gfx_start(true);
	if ((result = init_gfx()) != 0)
	{
		// a start which failed, not one which crashed
		mark_gfx_start(false);
		ErrorLog("Failed to initialize GFX!");
		return result;
	}

	if ((result = init_ui()) != 0)
	{ // ui now depends on activated renderer
		mark_gfx_start(false);
		ErrorLog("Failed to init UI!");
		return result;
	}
	mark_gfx_start(false);
	// run crashgui as early as possible: it's drawn by the renderer
	if (crashreport_is_pending() && false == Global.test.enabled)
		result = run_crashgui();
	if (result != 0)
	{
		// above 0 the player closed the window, which is no error
		if (result < 0)
			ErrorLog("Failed to run crash gui!");
		else
			WriteLog("Crash report window closed, closing");
		return result;
	}
	if ((result = init_audio()) != 0)
	{
		ErrorLog("Failed to initialize OpenAL");
		return result;
	}
	if ((result = init_data()) != 0)
	{
		ErrorLog("Failed to load data/ contents! Maybe your installation is broken?");
		return result;
	}
	crashreport_add_info("python_enabled", Global.python_enabled ? "yes" : "no");
	if (Global.python_enabled)
	{
		m_taskqueue.init();
	}
	crashreport_add_info("luascreens_enabled", Global.luascreens_enabled ? "yes" : "no");
	crashreport_add_info("wasm_enabled", Global.wasm_enabled ? "yes" : "no");
	init_screens();
	if ((result = init_modes()) != 0)
	{
		ErrorLog("Failed to initialize game modes");
		return result;
	}


	#if WITH_DISCORD_RPC
	// Run DiscordRPC service
	// not for a test run: it would show the test scenery as the player's presence, and hold up the closing
	if (false == Global.test.enabled)
	{
		std::thread sDiscordRPC(&eu07_application::DiscordRPCService, this);
		Global.threads.try_emplace("DiscordRPC", std::move(sDiscordRPC));
	}
	#endif

	if (!init_network())
		return -1;
	diagnostics.Open();

	// glfw's errors are told to explain a failed start. once the simulator runs they would only repeat what the
	// platform can't do (no setting of the cursor position on Wayland) or what a scenery asks for in vain (old key
	// codes of its launchers), every frame
	glfwSetErrorCallback(nullptr);

	return result;
}

double eu07_application::generate_sync()
{
	if (Timer::GetDeltaTime() == 0.0)
		return 0.0;
	double sync = 0.0;
	// the sum of the positions only matters to the machines of a network session; the draw of Random() is made in any case, so that
	// the draws after it stay the same
	if (m_network && (m_network->servers || m_network->client))
	{
		for (const TDynamicObject *vehicle : simulation::Vehicles.sequence())
		{
			auto const pos{vehicle->GetPosition()};
			sync += pos.x + pos.y + pos.z;
		}
	}
	sync += Random(1.0, 100.0);
	return sync;
}

bool eu07_application::hold_quit()
{
	if (m_modestack.empty())
		return false;
	auto const top{m_modestack.top()};
	if (m_modes[top] != nullptr && m_modes[top]->hold_quit())
		return true;
	// the editor left for the driving keeps what it changed in the scenery: it comes back over the driving to ask about it
	if (top != driver || m_modes[driver] == nullptr || m_modes[editor] == nullptr || false == m_modes[editor]->hold_quit())
		return false;
	static_cast<driver_mode &>(*m_modes[driver]).push_editor();
	return true;
}

void eu07_application::minimize_window()
{
	if (false == m_windows.empty() && m_windows[0] != nullptr)
		glfwIconifyWindow(m_windows[0]);
}

bool eu07_application::window_fullscreen() const
{
	return false == m_windows.empty() && m_windows[0] != nullptr && glfwGetWindowMonitor(m_windows[0]) != nullptr;
}

void eu07_application::toggle_window_fullscreen()
{
#ifndef __APPLE__
	if (m_windows.empty() || m_windows[0] == nullptr)
		return;
	auto *const window{m_windows[0]};
	if (glfwGetWindowMonitor(window) != nullptr)
	{
		// back to the window it was, or to a window of the default size when it started on the whole screen
		glfwSetWindowMonitor(window, nullptr, m_windowed_rect[0], m_windowed_rect[1], m_windowed_rect[2], m_windowed_rect[3], GLFW_DONT_CARE);
		return;
	}
	glfwGetWindowPos(window, &m_windowed_rect[0], &m_windowed_rect[1]);
	glfwGetWindowSize(window, &m_windowed_rect[2], &m_windowed_rect[3]);
	auto *monitor{find_monitor(Global.fullscreen_monitor)};
	if (monitor == nullptr)
		monitor = glfwGetPrimaryMonitor();
	if (auto const *mode{monitor != nullptr ? glfwGetVideoMode(monitor) : nullptr}; mode != nullptr)
		glfwSetWindowMonitor(window, monitor, 0, 0, mode->width, mode->height, mode->refreshRate);
#endif
}

void eu07_application::queue_quit(bool direct)
{
	if (hold_quit())
		return;
	// a player who joined a network game ends only their own: the game of the others is the host's (input/commandrights.h)
	if (direct || is_client() || !m_modes[m_modestack.top()]->is_command_processor())
	{
		glfwSetWindowShouldClose(m_windows[0], GLFW_TRUE);
		return;
	}

	command_relay relay;
	relay.post(user_command::quitsimulation, 0.0, 0.0, GLFW_PRESS, 0);
}

bool eu07_application::is_client() const
{

	return m_network && m_network->client;
}

bool eu07_application::is_refused() const
{
	return is_client() && m_network->client->is_refused();
}

// the commands of the frame of a network game: those given here and, on a server, those its clients asked for. a client sends them to its
// master and takes for the frame what the master ran in it, the others run them themselves
// commands: those to run in the frame; remaining: the rounds of the loop of the frames left, below 0 when this is the last one
// returns: the sync number the master had after the frame, 0 without one
double eu07_application::take_commands(command_queue::commands_map &commands, int &remaining)
{
	command_queue::commands_map local_commands = simulation::Commands.pop_intercept_queue();

	// if we're the server
	if (m_network && m_network->servers)
	{
		// fetch from network layer command requests received from clients
		command_queue::commands_map remote_commands = m_network->servers->pop_commands();

		// push these into local queue
		add_to_dequemap(local_commands, remote_commands);
	}

	// if we're master
	if (false == is_client())
	{
		// just push local commands to execution
		add_to_dequemap(commands, local_commands);

		remaining = -1;
		return 0.0;
	}

	// if we're slave
	// fetch frame info from network layer,
	auto const [delta, received_sync, received_commands] = m_network->client->get_next_delta(MAX_NETWORK_PER_FRAME - remaining);

	// use delta and commands received from master
	Timer::set_delta_override(delta);
	add_to_dequemap(commands, received_commands);

	// and send our local commands to master
	m_network->client->send_commands(local_commands);

	if (delta == 0.0)
		remaining = -1;
	return received_sync;
}

// what the others of a network game are told of the frame, and what a client checks after it
// commands: run in the frame; sync: the sync number after it; masterSync: that of the master; startTime: of the simulation, before the loop
void eu07_application::finish_network_frame(command_queue::commands_map const &commands, double const sync, double const masterSync, double const startTime)
{
	// if we're the server
	if (m_network && m_network->servers)
	{
		// send delta, sync, and commands we just executed to clients
		double delta = Timer::GetDeltaTime();
		double render = Timer::GetDeltaRenderTime();
		m_network->servers->push_delta(render, delta, sync, commands);
	}

	// if we're slave
	if (is_client())
	{
		// verify sync
		if (sync != masterSync)
		{
			WriteLog(std::format("net: desync! calculated: {:f}, received: {:f}", sync, masterSync), logtype::net);

			Global.desync = static_cast<float>(masterSync - sync);
		}

		// set total delta for rendering code
		double totalDelta = Timer::GetTime() - startTime;
		Timer::set_delta_override(totalDelta);
	}
}

// multiplayer command relaying logic can seem a bit complex
//
// we are simultaneously:
// => master (not client) OR slave (client)
// => server OR not
//
// trivia: being client and server is possible
// returns: false if the mode ends the application
bool eu07_application::update_mode()
{
	if (false == m_modes[m_modestack.top()]->is_command_processor())
	{
		// active mode is loader

		// clear local command queue
		simulation::Commands.pop_intercept_queue();

		// do actual frame processing
		return m_modes[m_modestack.top()]->update();
	}

	// active mode is doing real calculations (e.g. drivermode)
	double const frameStartTime = Timer::GetTime();
	int loop_remaining = MAX_NETWORK_PER_FRAME;
	while (--loop_remaining > 0)
	{
		command_queue::commands_map commands_to_exec;
		auto const slave_sync{take_commands(commands_to_exec, loop_remaining)};

		// send commands to command queue
		simulation::Commands.push_commands(commands_to_exec);

		// do actual frame processing (depending on mode)
		if (!m_modes[m_modestack.top()]->update())
			return false;

		// update continuous commands
		Timer::subsystem.loop_sync.start();
		simulation::Commands.update();

		double const sync = generate_sync();
		Timer::subsystem.loop_sync.stop();

		finish_network_frame(commands_to_exec, sync, slave_sync, frameStartTime);
	}

	if (is_client())
	{
		auto const received{static_cast<std::size_t>(m_network->client->get_frame_counter())};
		auto const waiting{static_cast<std::size_t>(m_network->client->get_awaiting_frames())};
		// the loop broken by its counter, with the frames of the server still coming one after another
		m_catchup.update(received - waiting, waiting, loop_remaining == 0);
	}
	return true;
}

namespace
{

// the clumps of grass of the classic scenery (gfx.grass.classic) and the grass of its ground (gfx.grass.ground), which
// the heightmap terrain hands over with its own
void publishClassicGrass()
{
	std::vector<gfx::grass_kind> kinds;
	std::vector<gfx::grass_chunk> chunks;
	if (scene::ClassicGrassClumps::Wanted())
		scene::GrassClumps().Publish(Global.pCamera.Pos, scene::ClassicGrassClumps::Reach(), kinds, chunks);
	if (scene::ClassicGrassGround::Wanted())
		scene::GrassGround().Publish(Global.pCamera.Pos, scene::ClassicGrassClumps::Reach(), kinds, chunks);
	GfxRenderer->Terrain_Grass(kinds, chunks);
}

// keep streamed terrain loaded around the active camera in every mode (editor + driver),
// once the simulation is live (avoid streaming while the scenery is still loading)
void updateSurroundings()
{
	Timer::subsystem.loop_terrain.start();
	if (simulation::is_ready && EditorTerrain.active())
	{
		EditorTerrain.update(Global.pCamera.Pos);
		// the spans of the power lines over the chunks just loaded hang as the air is now
		simulation::PowerLines.Update();
	}
	else if (simulation::is_ready && (scene::ClassicGrassClumps::Wanted() || scene::ClassicGrassGround::Wanted()) && (GfxRenderer != nullptr))
	{
		publishClassicGrass();
	}
	// the tiles of the far terrain the walk of the scene asked for (gfx.terrain.far)
	if (simulation::is_ready && scene::FarTerrain().Active())
		scene::FarTerrain().Update();
	// and the map of the water around the camera, for the fog over the water (gfx.water.fog)
	if (simulation::is_ready)
		gfx::water_surroundings::instance().update(simulation::Region, Global.pCamera.Pos);
	Timer::subsystem.loop_terrain.stop();
}

// the geometry of the streamed scenery models (modelstreaming): asked for around the camera ahead of its drawing, handed to the
// banks it was read for, and let go of where it's unused. the textures read ahead (gfx.textures.streaming) go by their own setting.
// the shapes of the sections streamed (world.streaming) go the same way, asked for in a ring around the camera and along the route
// of the player's train ahead of it, and the geometry of their tracks and traction is made between frames, a millisecond a frame
void updateStreaming()
{
	auto const streamsgeometry{GfxRenderer->Streams_Geometry()};
	auto const streamsshapes{scene::basic_section::StreamsShapes()};
	if (simulation::is_ready && (streamsgeometry || GfxRenderer->Prefetches_Textures()))
		gfx::model_prefetch::instance().update(Global.pCamera.Pos, false);
	if (simulation::is_ready && streamsshapes)
	{
		auto const route{simulation::Region->RouteAhead(simulation::Train != nullptr ? simulation::Train->Dynamic() : nullptr)};
		simulation::Region->PrefetchShapes(Global.pCamera.Pos, route, std::chrono::milliseconds{1});
	}
	if (streamsgeometry || streamsshapes)
		gfx::geometry_streamer::instance().update();
}

} // namespace

// the screenshot asked for, of the frame just shown
void eu07_application::take_queued_screenshot()
{
	if (false == m_screenshot_queued)
		return;
	m_screenshot_queued = false;
	if (screenshotInterface)
		GfxRenderer->MakeInterfaceScreenshot();
	else
		GfxRenderer->MakeScreenshot();
}

int eu07_application::run()
{
	frame_pacer framepacer;
	// the window of the test mode is hidden and takes no input: its messages are looked at a few times a second. looked for
	// every frame, PeekMessage gives up the rest of the time slice of the thread when there are none, which in a short frame
	// came to a tenth of it
	auto nextpoll{std::chrono::steady_clock::now()};
	Timer::subsystem.mainloop_period.start();
	// main application loop
	while (!glfwWindowShouldClose(m_windows.front()) && !m_modestack.empty())
	{
		// the time from one frame's start to the next, the wait for fpslimit included
		Timer::subsystem.mainloop_period.stop();
		Timer::subsystem.mainloop_period.start();
		Timer::subsystem.mainloop_total.start();
		Timer::subsystem.loop_frame_start.start();
		GfxRenderer->Frame_Start();
		Timer::subsystem.loop_frame_start.stop();
		Timer::subsystem.loop_input.start();
		if (false == Global.test.enabled || std::chrono::steady_clock::now() >= nextpoll)
		{
			glfwPollEvents();
			nextpoll = std::chrono::steady_clock::now() + std::chrono::milliseconds{50};
		}
		update_focus_pause();

		if (m_headtrack)
			m_headtrack->update();
		Timer::subsystem.loop_input.stop();

		Timer::subsystem.loop_ui_frame.start();
		begin_ui_frame();
		Timer::subsystem.loop_ui_frame.stop();

		if (false == update_mode())
			return 0;

		updateSurroundings();
		updateStreaming();

		Timer::subsystem.loop_tasks.start();
		m_taskqueue.update();
		m_screenqueue.update();
		Timer::subsystem.loop_tasks.stop();

		Timer::subsystem.loop_poses.start();
		m_modes[m_modestack.top()]->begin_render();
		Timer::subsystem.loop_poses.stop();
		auto const rendered { GfxRenderer->Render() };
		Timer::subsystem.loop_swap.start();
		m_modes[m_modestack.top()]->end_render();
		if (!rendered)
			break;

		GfxRenderer->SwapBuffers();

		if (m_modestack.empty())
			break;

		// the first frame of the simulation or of the editor is on the screen: the start went well
		if (auto const shown{m_modestack.top()}; (shown == mode::driver) || (shown == mode::editor))
		{
			crashdump::MarkFirstFrame();
			trigger_crash_test(crashdump::CrashTestMoment::afterLoad);
		}

		diagnostics.Pump();
		m_modes[m_modestack.top()]->on_event_poll();

		take_queued_screenshot();

		if (m_network)
			m_network->update();
		Timer::subsystem.loop_swap.stop();

		Timer::subsystem.mainloop_total.stop();
		write_performance_log();
		// fpslimit: wait for the next frame's slot (eu07/maszyna#416)
		if (auto const nextframe{framepacer.next_frame(frame_pacer::clock::now(), Global.minframetime)})
		{
			// fpslimit may come from the config block of the scenery, read after the settings
			begin_timer_period();
			std::this_thread::sleep_until(*nextframe);
		}
	}
	return 0;
}

// issues request for a worker thread to perform specified task. returns: true if task was scheduled
bool eu07_application::request(python_taskqueue::task_request const &Task)
{

	auto const result{m_taskqueue.insert(Task)};
	if (false == result && Task.input != nullptr)
	{
		// clean up allocated resources since the worker won't
	}
	return result;
}

void eu07_application::exit()
{
	Global.applicationQuitOrder = true;
	crashdump::SetPhase(crashdump::Phase::exit);
	// each step of the closing in the log, to tell from it where a closing that hangs stops
	auto const closing{std::chrono::steady_clock::now()};
	auto const step = [closing](char const *What) {
		WriteLog(std::format("Closing: {} at {} ms", What, std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - closing).count()));
	};
	// first, as the scenery and the player are all there yet
	step("the saved game");
	simulation::snapshot::autosave_at_exit(CurrentMode() == mode::driver && false == is_client());
	// with debug.memorystats: what the run keeps in memory as it closes, the renderer's part with what it sent to the card
	log_memory_report("as the program closes");
	if (scene::basic_section::StreamsShapes())
	{
		// world.streaming: how often a section in view wasn't there yet, drawn by the far terrain (docs/world-streaming.md, S4)
		auto const [frames, sections]{scene::basic_section::Waiting()};
		WriteLog(std::format("Shape cache: sections in view not made yet in {} frames, {} sections in all (world.streaming)", frames, sections));
	}
	// the files found in another case, counted over the whole run: the vehicles, sounds and textures loaded after the scenery
	// count as well as those loaded with it
	LogFilesInAnotherCase();
	step("the sleepers laid in the background");
	// the sleepers laid in the background read the scenery, which goes below
	track_sleepers::stop_background();
	step("the black box");
	simulation::Blackbox.close();
	step("the physics logs");
	// what is kept of them, the black box's written last
	PhysicsLogs.stop();
	step("the modes");
	for (auto &mode : m_modes)
		mode.reset();

	step("the renderer");
	// the screens' post-processing goes with the renderer
	m_screenqueue.set_post_processor(nullptr);
	GfxRenderer->Shutdown();
	m_network.reset();

	step("the screenshots being written");
	// a screenshot is encoded on its own thread; the process must not end under it, or the file is left cut short
	screenshot_manager::WaitForWriters();

	step("the odometers");
	simulation::Vehicles.save_odometers();
	step("the scenery");
	SafeDelete(simulation::Region);

	step("the ui and the python workers");
	ui_layer::shutdown();

	// the python workers detach their GL context on the way out, so they have to be done before the windows they use are destroyed
	m_taskqueue.exit();
	m_screenqueue.exit();
	step("the sound");
	audio::renderer.Shutdown();
	step("the windows");
	for (auto *window : m_windows)
	{
		glfwDestroyWindow(window);
	}
	glfwPollEvents(); // GE#703: This fixes a segfault on Wayland when closing. Remove after updating glfw to 3.5.
	glfwTerminate();

	if (!Global.exec_on_exit.empty() && std::system(Global.exec_on_exit.c_str()) != 0)
		WriteLog("The command run on exit returned an error: " + Global.exec_on_exit);

	end_timer_period();
	step("done");
	StopLogService();
	auto it = Global.threads.find("LogService");
	if (it != Global.threads.end() && it->second.joinable())
		it->second.join();

	#if WITH_DISCORD_RPC
	it = Global.threads.find("DiscordRPC");
	if (it != Global.threads.end() && it->second.joinable())
		it->second.join();
	#endif
}

void eu07_application::render_ui()
{
	if (m_crashui)
	{
		m_crashui();
		return;
	}

	if (m_modestack.empty() || Global.test.enabled)
	{
		return;
	}

	auto const &shown{shownMode()};
	if (auto const &loader{m_modes[mode::scenarioloader]}; loader != nullptr && &shown != loader.get() && simulation::is_ready)
		static_cast<scenarioloader_mode const &>(*loader).fade_out();
	shown.render_ui();
}

void eu07_application::begin_ui_frame()
{

	// in the test mode nobody sees the window (hidden, the null renderer): no ui frames, whose start polled the window,
	// the mouse and the gamepads every frame through imgui's glfw backend
	if (m_modestack.empty() || Global.test.enabled)
	{
		return;
	}

	shownMode().begin_ui_frame();
}

application_mode const &eu07_application::shownMode() const
{
	// the first frames of the driver mode bring the player into the vehicle and its cab, and the renderer draws nothing but black
	// until that's done: the loading screen stays over them
	auto const &loader{m_modes[mode::scenarioloader]};
	auto const active{m_modestack.top()};
	if ((active == mode::driver || active == mode::editor) && false == simulation::is_ready && loader != nullptr)
		return *loader;
	return *m_modes[active];
}

void eu07_application::KeepLoadingScreen()
{
	if (Global.test.enabled || m_modestack.empty() || m_modestack.top() != mode::scenarioloader)
		return;
	if (std::chrono::steady_clock::now() - m_loadingframe < std::chrono::milliseconds{100})
		return;
	if (static_cast<scenarioloader_mode const &>(*m_modes[mode::scenarioloader]).keep_screen())
	{
		glfwPollEvents();
		m_loadingframe = std::chrono::steady_clock::now();
		return;
	}
	// the rest of the frame of the main loop the loading runs in, then the start of the next one, which the main loop goes on with
	if (false == GfxRenderer->Render())
		return;
	GfxRenderer->SwapBuffers();
	GfxRenderer->Frame_Start();
	glfwPollEvents();
	begin_ui_frame();
	m_loadingframe = std::chrono::steady_clock::now();
}

bool eu07_application::pop_mode()
{
	if (m_modestack.empty())
	{
		return false;
	}

	m_modes[m_modestack.top()]->exit();
	m_modestack.pop();
	return true;
}

bool eu07_application::push_mode(mode const Mode)
{

	if (Mode >= count_)
		return false;

	if (!m_modes[Mode])
	{
		if (Mode == launcher)
			m_modes[Mode] = std::make_shared<launcher_mode>();
		if (Mode == scenarioloader)
			m_modes[Mode] = std::make_shared<scenarioloader_mode>();
		if (Mode == driver)
			m_modes[Mode] = std::make_shared<driver_mode>();
		if (Mode == editor)
			m_modes[Mode] = std::make_shared<editor_mode>();

		if (!m_modes[Mode]->init())
			return false;
	}

	m_modes[Mode]->enter();
	m_modestack.push(Mode);

	return true;
}

void eu07_application::set_title(std::string const &Title)
{

	glfwSetWindowTitle(m_windows.front(), Title.c_str());
}

void eu07_application::set_progress(float const Progress, float const Subtaskprogress)
{

	if (m_modestack.empty())
	{
		return;
	}

	m_modes[m_modestack.top()]->set_progress(Progress, Subtaskprogress);
}

void eu07_application::set_tooltip(std::string const &Tooltip)
{

	if (m_modestack.empty())
	{
		return;
	}

	m_modes[m_modestack.top()]->set_tooltip(Tooltip);
}

void eu07_application::set_cursor(int const Mode)
{

	ui_layer::set_cursor(Mode);
}

void eu07_application::set_cursor_pos(double const Horizontal, double const Vertical)
{

	glfwSetCursorPos(m_windows.front(), Horizontal, Vertical);
}

void eu07_application::on_key(int const Key, int const Scancode, int const Action, int const Mods)
{

	if (ui_layer::key_callback(Key, Scancode, Action, Mods))
		return;

	if (m_modestack.empty())
	{
		return;
	}

#ifdef __unix__
	if (Key == GLFW_KEY_LEFT_SHIFT || Key == GLFW_KEY_RIGHT_SHIFT)
		Global.shiftState = Action == GLFW_PRESS;
	if (Key == GLFW_KEY_LEFT_CONTROL || Key == GLFW_KEY_RIGHT_CONTROL)
		Global.ctrlState = Action == GLFW_PRESS;
	if (Key == GLFW_KEY_LEFT_ALT || Key == GLFW_KEY_RIGHT_ALT)
		Global.altState = Action == GLFW_PRESS;
#endif

	m_modes[m_modestack.top()]->on_key(Key, Scancode, Action, Mods);
}

void eu07_application::on_cursor_pos(double const Horizontal, double const Vertical)
{

	if (m_modestack.empty())
	{
		return;
	}

	m_modes[m_modestack.top()]->on_cursor_pos(Horizontal, Vertical);
}

void eu07_application::on_mouse_button(int const Button, int const Action, int const Mods)
{

	if (ui_layer::mouse_button_callback(Button, Action, Mods))
		return;

	if (m_modestack.empty())
	{
		return;
	}

	m_modes[m_modestack.top()]->on_mouse_button(Button, Action, Mods);
}

void eu07_application::on_scroll(double const Xoffset, double const Yoffset)
{

	if (ui_layer::scroll_callback(Xoffset, Yoffset))
		return;

	if (m_modestack.empty())
	{
		return;
	}

	m_modes[m_modestack.top()]->on_scroll(Xoffset, Yoffset);
}

void eu07_application::on_char(unsigned int c)
{
	if (ui_layer::char_callback(c))
		return;
}

void eu07_application::on_focus_change(GLFWwindow const *Window, bool const Focus)
{
	m_focuspause.focus(Window, Focus);
}

void eu07_application::update_focus_pause()
{
	// a player who joined a network game doesn't stop it for the others by leaving their own window
	auto const enabled{Global.bInactivePause && false == is_client()};
	// the commands given outside of the simulation (the launcher, the loading, the editor) are dropped
	auto const listening{m_modes[m_modestack.top()]->is_command_processor()};
	if (auto const pause{m_focuspause.update(enabled, listening)}; pause.has_value())
	{
		command_relay const relay;
		relay.post(user_command::focuspauseset, *pause ? 0.0 : 1.0, 0.0, GLFW_PRESS, 0);
	}
}

void eu07_application::on_window_resize(int w, int h)
{
	if (m_modestack.empty())
		return;
	m_modes[m_modestack.top()]->on_window_resize(w, h);
}

GLFWwindow *eu07_application::window(int const Windowindex, bool visible, int width, int height, GLFWmonitor *monitor, bool keep_ownership, bool share_ctx)
{

	if (Windowindex >= 0)
	{
		return Windowindex < m_windows.size() ? m_windows[Windowindex] : nullptr;
	}
	// for index -1 create a new child window

	auto *videomonitor{monitor ? monitor : glfwGetPrimaryMonitor()};
	// a machine without a display (e.g. a test runner) has no monitor to match
	if (auto const *vmode{videomonitor ? glfwGetVideoMode(videomonitor) : nullptr})
	{
		// match requested video mode to current to allow for
		// fullwindow creation when resolution is the same
		glfwWindowHint(GLFW_RED_BITS, vmode->redBits);
		glfwWindowHint(GLFW_GREEN_BITS, vmode->greenBits);
		glfwWindowHint(GLFW_BLUE_BITS, vmode->blueBits);
		glfwWindowHint(GLFW_REFRESH_RATE, vmode->refreshRate);
	}

	glfwWindowHint(GLFW_VISIBLE, visible);
#ifdef __APPLE__
	// the scale of the layer is the game's (gfx.retina no, a resolution of its own in full screen): glfw keeps off it
	glfwWindowHint(GLFW_SCALE_FRAMEBUFFER, macos::HasFramebufferScale() ? GLFW_FALSE : GLFW_TRUE);
#endif

	if (share_ctx && (false == WindowsHaveGlContext()))
	{
		// the windows of the renderer have no opengl context to share
		WriteLog("window with an opengl context shared with the main window isn't available with the " + m_gfxbackend->name + " renderer");
		return nullptr;
	}

	auto *childwindow = glfwCreateWindow(width, height, "eu07window", monitor, share_ctx ? m_windows.front() : nullptr);
	if (!childwindow)
		return nullptr;

	glfwSetWindowFocusCallback(childwindow, child_focus_callback);

	if (keep_ownership)
		m_windows.emplace_back(childwindow);

	if (glfwGetWindowAttrib(m_windows.front(), GLFW_VISIBLE))
		glfwFocusWindow(m_windows.front()); // restore focus to main window

	return childwindow;
}

bool eu07_application::WindowsHaveGlContext() const
{
	return (m_gfxbackend == nullptr) || m_gfxbackend->gl_context;
}

// private:
GLFWmonitor *eu07_application::find_monitor(std::string_view const str) const
{
	int monitor_count;
	GLFWmonitor **monitors = glfwGetMonitors(&monitor_count);

	for (size_t i = 0; i < monitor_count; i++)
	{
		if (describe_monitor(monitors[i]) == str)
			return monitors[i];
	}

	return nullptr;
}

std::string eu07_application::describe_monitor(GLFWmonitor *monitor) const
{
	std::string name(glfwGetMonitorName(monitor));
	std::ranges::replace(name, ' ', '_');

	int x;
	int y;
	glfwGetMonitorPos(monitor, &x, &y);

	return std::format("{}:{},{}", name, x, y);
}

// private:

void eu07_application::init_debug()
{

#if defined(_MSC_VER) && defined(_DEBUG)
	// memory leaks
	_CrtSetDbgFlag(_CrtSetDbgFlag(_CRTDBG_REPORT_FLAG) | _CRTDBG_LEAK_CHECK_DF);
	/*
	// floating point operation errors
	auto state { _clearfp() };
	state = _control87( 0, 0 );
	// this will turn on FPE for #IND and zerodiv
	state = _control87( state & ~( _EM_ZERODIVIDE | _EM_INVALID ), _MCW_EM );
	*/
#endif
}

// Honours Globals.ShowSystemConsole (default: true).
//
// Windows: if the toggle is on, ensure a console is attached (allocate one when
// the binary was linked as the WINDOWS subsystem and none is inherited), then
// reopen the C stdio streams onto it and turn on ENABLE_VIRTUAL_TERMINAL_PROCESSING
// so the ANSI colour escapes used by utilities/Logs.cpp render correctly.
// If the toggle is off, hide the console window (or free an allocated one) so
// the GUI launches without a stray cmd window.
//
// Other platforms: no-op. stdout is the launching terminal (or already detached);
// hiding it on Linux/macOS would mean redirecting to /dev/null and is left to the
// user's shell (e.g. "./eu07 >/dev/null 2>&1").
void eu07_application::init_console()
{
#ifdef _WIN32
	if (Global.test.enabled)
	{
		// a test is started by whoever waits for its result, often reading its output: no console of its own
		// (showsystemconsole) pops up and takes stdout away from them, and a console it was started from isn't hidden
		return;
	}

	HWND consoleWnd = ::GetConsoleWindow();
	const bool hadConsole = consoleWnd != nullptr;

	if (Global.ShowSystemConsole)
	{
		if (!hadConsole)
		{
			// no console inherited (e.g. WINDOWS subsystem build, or launched
			// detached) -- create one and wire stdio to it so printf in
			// utilities/Logs.cpp actually reaches the user
			if (::AllocConsole())
			{
				FILE *fp = nullptr;
				freopen_s(&fp, "CONOUT$", "w", stdout);
				freopen_s(&fp, "CONOUT$", "w", stderr);
				freopen_s(&fp, "CONIN$",  "r", stdin);
				// keep C++ streams in sync with the redirected C streams
				std::ios::sync_with_stdio(true);
				std::cout.clear();
				std::cerr.clear();
				std::clog.clear();
				std::cin.clear();
				consoleWnd = ::GetConsoleWindow();
			}
		}

		// enable ANSI virtual-terminal processing so the colour escapes in
		// utilities/Logs.cpp ("\033[1;37;41m...", "\033[32m...") render as
		// colours instead of literal garbage on the conhost.
		//
		// IMPORTANT: do NOT rely on GetStdHandle(STD_OUTPUT_HANDLE). After
		// AllocConsole + freopen_s the CRT may have rewired things, and on a
		// console-subsystem build the std handle can also point to a redirected
		// pipe/file rather than the actual console screen buffer -- in either
		// case SetConsoleMode silently fails and the escape bytes leak through
		// as text ("←[32m" etc). Open CONOUT$ directly to get the real screen
		// buffer handle, then flip VT on it.
		auto enable_vt = [](const char *devName) {
			HANDLE h = ::CreateFileA(
				devName,
				GENERIC_READ | GENERIC_WRITE,
				FILE_SHARE_READ | FILE_SHARE_WRITE,
				nullptr,
				OPEN_EXISTING,
				0,
				nullptr);
			if (h == INVALID_HANDLE_VALUE)
				return;
			DWORD mode = 0;
			if (::GetConsoleMode(h, &mode))
			{
				::SetConsoleMode(h, mode | ENABLE_VIRTUAL_TERMINAL_PROCESSING | ENABLE_PROCESSED_OUTPUT);
			}
			::CloseHandle(h);
		};
		// CONOUT$ is the console's active screen buffer; enabling VT on it
		// affects everything that ends up being written there, regardless of
		// which FILE* / std handle the writer used
		enable_vt("CONOUT$");

		if (consoleWnd)
		{
			::ShowWindow(consoleWnd, SW_SHOW);
			// give the console a recognisable title
			::SetConsoleTitleA("MaSzyna log");
		}
	}
	else
	{
		// user wants no console window -- hide whatever we have
		if (consoleWnd)
		{
			::ShowWindow(consoleWnd, SW_HIDE);
		}
		// if we'd allocated one ourselves on a previous run path we'd FreeConsole here,
		// but on first init the console (if any) was inherited from the launcher and
		// belongs to it -- just hiding the window is the least-surprising behaviour
	}
#endif
}

void eu07_application::init_files()
{
	// without multiplelogs the run writes the shared log.txt / errors.txt, and those of the run before go. with it the
	// run writes files of its own in logs/, and the shared ones are left to whoever ran the game last without it
	for (auto const &file : stale_log_files(Global.MultipleLogs))
	{
		std::error_code error; // not there is fine
		std::filesystem::remove(file, error);
	}
#ifdef _WIN32
	CreateDirectory("logs", nullptr);
#elif __unix__
	mkdir("logs", 0750);
#endif
	OpenLogFiles();
}
namespace fs = std::filesystem;

namespace
{

// what the command line gave itself, which the settings and a snapshot to load don't change then
struct given_arguments
{
	bool scenery{false};
	bool editor_alone{false}; // -edit without a scenery
	bool seed{false};
	bool vr{false};
	bool vehicle{false};
};

// takes the arguments of the command line one after another, in the order they are given: a later one wins over an earlier one, and
// the settings files of -ini are read in their place among them
class command_line_reader
{
  public:
	explicit command_line_reader(std::span<char const *const> const Arguments) : m_arguments{Arguments} {}
	// returns: false at the first argument it can't take, with the reason told; the program ends then
	bool read();
	given_arguments const &given() const
	{
		return m_given;
	}

  private:
	bool take(std::string_view Argument);
	// the value after the argument, taken with it. returns: nullptr if the command line ends there
	char const *value();
	void take_scenery();
	void take_vehicle();
	void take_editor();
	void take_model();
	void take_seed();
	bool take_crash_test();
	void take_settings_file();
	void refuse(std::string_view Argument) const;

	std::span<char const *const> m_arguments;
	std::size_t m_next{1}; // past the name of the program
	given_arguments m_given;
};

bool command_line_reader::read()
{
	while (m_next < m_arguments.size())
	{
		if (false == take(m_arguments[m_next++]))
		{
			return false;
		}
	}
	return true;
}

bool command_line_reader::take(std::string_view const Argument)
{
	if (Argument == "-s" || Argument == "--build-caches")
	{
		// the scenario whose caches are built (parse_test_command_line()) is loaded as one given with -s
		take_scenery();
	}
	else if (Argument == "-v")
	{
		take_vehicle();
	}
	else if (Argument == "-edit")
	{
		take_editor();
	}
	else if (Argument == "-model")
	{
		take_model();
	}
	else if (Argument == "-seed")
	{
		take_seed();
	}
	else if (Argument == "--test" || Argument == "--test-no-assets" || Argument == "--keep-binary-terrain" || Argument == "--reuse-segments" || Argument == "--player-settings" || Argument == "--world-source-only")
	{
		// integration test: the scenery runs unattended and the exit code is the result (eu07/maszyna#541). taken by
		// parse_test_command_line() already, applied once the settings files are read
	}
	else if (Argument == "--test-timeout" || Argument == "--test-wall-timeout")
	{
		// taken by parse_test_command_line() already, with its value
		++m_next;
	}
	else if (Argument == "--load-snapshot" || Argument == "--snapshot-at" || Argument == "--load-snapshot-force")
	{
		// taken by simulation::snapshot::parse_command_line() already, with their values
		m_next += simulation::snapshot::option_value_count(Argument);
	}
	else if (Argument == "--saved-games")
	{
		Global.launcher_saved_games = true;
	}
	else if (Argument == "-crashtest")
	{
		return take_crash_test();
	}
	else if (Argument == "-vr")
	{
		m_given.vr = true;
	}
	else if (Argument == "-ini")
	{
		take_settings_file();
	}
	else
	{
		refuse(Argument);
		return false;
	}
	return true;
}

char const *command_line_reader::value()
{
	return m_next < m_arguments.size() ? m_arguments[m_next++] : nullptr;
}

void command_line_reader::take_scenery()
{
	if (auto const *scenery{value()}; scenery != nullptr)
	{
		Global.SceneryFile = ToLower(scenery);
		m_given.scenery = true;
	}
}

void command_line_reader::take_vehicle()
{
	if (auto const *vehicle{value()}; vehicle != nullptr)
	{
		Global.local_start_vehicle = ToLower(vehicle);
		m_given.vehicle = true;
	}
}

// edit session: the scenery is loaded without player vehicle, straight into the editor
void command_line_reader::take_editor()
{
	Global.editor_session = true;
	Global.local_start_vehicle = "ghostview";
	if (m_next < m_arguments.size() && m_arguments[m_next][0] != '-')
	{
		take_scenery();
	}
	else
	{
		m_given.editor_alone = true;
	}
}

// a model shown alone in the editor (its file is taken by openAskedModel()): an empty scene lit at noon, no vehicle, nothing converted
void command_line_reader::take_model()
{
	++m_next;
	// among the caches of the user, not in the shared temporary folder
	auto const scene{user_cache_path("model_view")};
	if (Global.model_view.empty() || false == model_view::WriteScenery(scene, "model.scn"))
	{
		return;
	}
	Global.editor_session = true;
	Global.local_start_vehicle = "ghostview";
	Global.iConvertModels = 0;
	Global.asCurrentSceneryPath = scene.generic_string() + '/';
	Global.SceneryFile = "model.scn";
	m_given.scenery = true;
}

// a number is the seed; anything else is a word that stands for one. said in the log as it was given, because that is what gets passed
// on to somebody else. 0 is a seed too; an empty word gives none, as randomseed with nothing after it
void command_line_reader::take_seed()
{
	auto const *text{value()};
	if (text == nullptr)
	{
		return;
	}
	if (auto const seed{seed_given(text)}; seed.has_value())
	{
		Global.random_seed = *seed;
		Global.random_seed_given = true;
		m_given.seed = true;
		WriteLog(std::format("seed given on the command line: {} -> {}", text, Global.random_seed));
	}
}

// a crash made on purpose, to try the crash report on a build as people get it: -crashtest <kind> [startup|afterload]
bool command_line_reader::take_crash_test()
{
	auto const kind{m_next < m_arguments.size() ? std::string_view{m_arguments[m_next]} : std::string_view{}};
	auto const moment{m_next + 1 < m_arguments.size() ? std::string_view{m_arguments[m_next + 1]} : std::string_view{}};
	auto const withmoment{crashdump::ParseCrashTest(kind, moment)};
	auto const test{withmoment ? withmoment : crashdump::ParseCrashTest(kind, {})};
	if (false == test.has_value())
	{
		std::cerr << "-crashtest takes av, cpp, abort, stack or fastfail, then startup or afterload" << std::endl;
		return false;
	}
	m_next += withmoment ? 2 : 1;
	crashdump::ArmCrashTest(*test);
	return true;
}

// extra settings file read on top of eu07.ini, so a run can override a few keys (window size, physicslog...) without touching the user's
// own config
void command_line_reader::take_settings_file()
{
	if (auto const *file{value()}; file != nullptr)
	{
		Global.LoadIniFile(file);
		Global.ini_files.emplace_back(file);
	}
	// debug.memorystats given there counts from here on, before the scenery is loaded
	if (Global.debug_memorystats)
	{
		start_heap_counting();
	}
}

void command_line_reader::refuse(std::string_view const Argument) const
{
	// a test's standard output carries its result only
	(Global.test.enabled ? std::cerr : std::cout) << "usage: " << std::string(m_arguments[0]) << " [-s sceneryfilepath]"
	          << " [-v vehiclename]"
	          << " [-edit [sceneryfilepath]]"
	          << " [-model modelfile]"
	          << " [-seed number|word]"
	          << " [-ini settingsfile]"
	          << " [-vr]"
	          << " [-crashtest av|cpp|abort|stack|fastfail [startup|afterload]]"
	          << " [--test [--test-timeout seconds] [--test-wall-timeout seconds] [--test-no-assets]]"
	          << " [--saved-games]"
	          << " [--load-snapshot file [--load-snapshot-force]] [--snapshot-at seconds file]"
	          << " [--build-caches scenariofile [--keep-binary-terrain] [--reuse-segments] (exit code 16: it wrote the .sbt, run it again)]" << std::endl;
	simulation::test().conclude(simulation::test_result::error, std::format("unknown command line argument {}", Argument));
}

// the options of a test run which the settings files don't change
void take_test_options(simulation::test_command_line const &Options, std::span<char const *const> const Arguments)
{
	if (Options.timeout.has_value())
	{
		Global.test.timeout = *Options.timeout;
		Global.test.timeout_from_command_line = true;
	}
	if (Options.wall_timeout.has_value())
	{
		Global.test.wall_timeout = Options.wall_timeout;
		Global.test.wall_timeout_from_command_line = true;
	}
	Global.test.build_caches = false == Options.build_caches.empty();
	Global.test.keep_binary_terrain = Options.keep_binary_terrain;
	Global.test.reuse_segments = Options.reuse_segments;
	Global.test.world_source_only = Options.world_source_only;
	Global.test.arguments.assign(Arguments.begin() + 1, Arguments.end());
}

// a test reads the settings of the game folder only (and those given with -ini), not the player's own
// (%APPDATA%/MaSzyna, ~/.config/MaSzyna), so it runs the same for whoever runs it. the compiler the editor
// starts after a save (--player-settings) reads them as the game does, as they are in the hash of the caches
void load_settings(bool const Playersettings)
{
	if (fs::path const iniPath = user_config_path("eu07.ini"); (false == Global.test.enabled || Playersettings) && !iniPath.empty() && fs::exists(iniPath))
	{
		Global.ini_main = iniPath.string();
	}
	Global.LoadIniFile(Global.ini_main);
	if (Global.debug_memorystats)
	{
		start_heap_counting();
	}
}

// what a snapshot to load brings with it, unless the command line gives it
void take_snapshot_settings(simulation::snapshot::command_line const &Options, given_arguments const &Given)
{
	simulation::snapshot::request(Options);
	// the scenario as it was, with the trainsets chosen then; one given with -s stays
	simulation::snapshot::put_back_requested_scenario(Given.scenery || Global.editor_session);
	// the scenery of a snapshot loads the way it did when the snapshot was taken only with the seed it had then
	if (auto const seed{simulation::snapshot::requested_seed()}; seed.has_value() && false == Given.seed)
	{
		Global.random_seed = *seed;
		Global.random_seed_given = true;
		WriteLog(std::format("seed taken from the snapshot to load: {}", Global.random_seed));
	}
	// and the player goes on in the vehicle they were in
	if (auto const vehicle{simulation::snapshot::requested_player_vehicle()}; false == vehicle.empty() && false == Given.vehicle)
		Global.local_start_vehicle = vehicle;
}

// the settings of a test run, over those of the files. returns: false if there's no scenery to test
bool set_up_test_run(bool const Sceneryfromcommandline, bool const Noassets)
{
	if (false == Sceneryfromcommandline || Global.SceneryFile.empty())
	{
		simulation::test().conclude(simulation::test_result::error, "--test needs a scenery given with -s");
		return false;
	}
	// the command line wins over test.noassets of the settings files
	if (Noassets)
	{
		Global.test.no_assets = true;
	}
	simulation::apply_test_mode_settings();
	if (Global.test.skip_assets())
	{
		WriteLog("test: no textures, sounds, terrain nor models of the scenery loaded, model instances without a name left out (test.noassets)");
	}
	return true;
}

} // namespace

int eu07_application::init_settings(int Argc, char *Argv[])
{
	Global.asVersion = VERSION_INFO;

	// a test run is known before the rest of the command line is read (Global.test.enabled, see init()), so a
	// command line it can't take ends with the error code of the test, not with 0, which would pass it
	std::vector<char const *> const arguments(Argv, Argv + Argc);
	auto const testcommandline{simulation::parse_test_command_line(arguments)};
	if (false == testcommandline.error.empty())
	{
		if (false == simulation::test().conclude(simulation::test_result::error, testcommandline.error))
		{
			// not a test run (--test-no-assets alone): told in the log, as any other start that fails
			ErrorLog("Bad init: " + testcommandline.error);
		}
		return -1;
	}
	take_test_options(testcommandline, arguments);

	// the simulation snapshots to load and to take (--load-snapshot, --snapshot-at)
	auto const snapshotcommandline{simulation::snapshot::parse_command_line(arguments)};
	if (false == snapshotcommandline.error.empty())
	{
		std::cerr << snapshotcommandline.error << '\n';
		simulation::test().conclude(simulation::test_result::error, snapshotcommandline.error);
		return -1;
	}

	load_settings(testcommandline.player_settings);

	command_line_reader reader{arguments};
	if (false == reader.read())
	{
		return -1;
	}
	auto const &given{reader.given()};
	if (given.vr)
	{
		// whatever the settings files say, those given with -ini too
		Global.vr = true;
		Global.FinalizeConfig();
	}
	// after the last settings file: a later one may put gfx.shading back to full
	Global.LimitToSimpleShading();
	// the list of the saved games is in the launcher, which a scenery named in eu07.ini would load instead of
	if ((given.editor_alone || Global.launcher_saved_games) && false == given.scenery)
		Global.SceneryFile.clear();

	take_snapshot_settings(snapshotcommandline, given);

	if (Global.test.enabled && false == set_up_test_run(given.scenery, testcommandline.no_assets))
	{
		return -1;
	}

	// a renderer this build doesn't have: the values of the removed renderers are taken for "default" as eu07.ini is read
	// (global_settings::ConfigParse), and a vulkan renderer which can't run here falls back to opengl (select_gfx_backend())

	return 0;
}

int eu07_application::init_locale()
{

	Translations().init();

	return 0;
}

int eu07_application::init_glfw()
{
	// set before glfwInit(), so a failure of the start itself is told too
	glfwSetErrorCallback(glfw_error_callback);

	if (auto const *vulkan{gfx_renderer_factory::get_instance()->backend("vulkan")}; (vulkan != nullptr) && (vulkan->beforeGlfwInit != nullptr))
	{
		vulkan->beforeGlfwInit();
	}

#ifdef __APPLE__
	// glfw would otherwise move to Contents/Resources of MaSzyna.app, away from the game folder
	glfwInitHint(GLFW_COCOA_CHDIR_RESOURCES, GLFW_FALSE);
#endif
	if (glfwInit() == GLFW_FALSE)
	{
		ErrorLog("Bad init: failed to initialize glfw");
		return -1;
	}

	{
		int monitor_count;
		GLFWmonitor **monitors = glfwGetMonitors(&monitor_count);

		WriteLog("available monitors:");
		for (size_t i = 0; i < monitor_count; i++)
		{
			WriteLog(describe_monitor(monitors[i]));
		}
	}

	crashdump::SetPhase(crashdump::Phase::gfxInit);
	apply_gpu_policy();
	select_gfx_backend();

	return create_main_window();
}

namespace
{

// the card the renderer will most likely run on: of the adapters the system lists, the one with the most memory of its own
hardware::gpu_adapter const *main_adapter()
{
	hardware::gpu_adapter const *best{nullptr};
	for (auto const &adapter : hardware::adapters())
	{
		if (!adapter.software && ((best == nullptr) || (adapter.dedicated_video_memory > best->dedicated_video_memory)))
		{
			best = &adapter;
		}
	}
	return best;
}

std::string running_system()
{
#ifdef _WIN32
	auto const ntdll{::GetModuleHandleW(L"ntdll.dll")};
	return (ntdll != nullptr) && (::GetProcAddress(ntdll, "wine_get_version") != nullptr) ? "wine" : "windows";
#else
	return "linux";
#endif
}

#ifdef __APPLE__
// the scale of the layers of the windows (macos::SetFramebufferScale()): the pixels of the screen for a point, or 1 with
// gfx.retina no. in full screen the window takes the whole screen, and the resolution picked, in points as the size of the
// screen is, is the size it is drawn at: the scale shrinks by it and the system scales the image up. glfw's own scale where it
// comes to the backing scale of the screen
void setFramebufferScale(GLFWmonitor *monitor, bool const fullScreen)
{
	if (monitor == nullptr)
	{
		// no display (a test runner without one): no screen to take the scale from
		macos::SetFramebufferScale(1.f);
		WriteLog("main window: 1 pixel for a point, no screen");
		return;
	}
	float backing{1.f};
	glfwGetMonitorContentScale(monitor, &backing, nullptr);
	auto scale{Global.gfxRetina ? backing : 1.f};
	auto own{false == Global.gfxRetina};
	if (auto const *mode{glfwGetVideoMode(monitor)}; fullScreen && (mode != nullptr))
	{
		if ((Global.window_size.x > 0) && (Global.window_size.x < mode->width))
		{
			scale *= static_cast<float>(Global.window_size.x) / static_cast<float>(mode->width);
			own = true;
		}
		Global.window_size = {mode->width, mode->height};
	}
	macos::SetFramebufferScale(own ? scale : 0.f);
	WriteLog(std::format("main window: {} pixels for a point of the screen{}", scale, own ? "" : " (the screen's)"));
}
#endif

// settings without the size of the window (no eu07.ini), or with one no window can have: a size is picked, else none is made. called once
// the full screen modes which take the size of the screen themselves are settled, as a width of 0 means that size there
void pick_window_size(GLFWmonitor *Monitor, bool const Fullscreen)
{
	auto const *mode{Monitor != nullptr ? glfwGetVideoMode(Monitor) : nullptr};
	auto const picked{MainWindowSize(Global.window_size, mode != nullptr ? glm::ivec2{mode->width, mode->height} : glm::ivec2{0}, Fullscreen)};
	if (picked == Global.window_size)
	{
		return;
	}
	WriteLog(std::format("main window: {}x{} (width and height of eu07.ini) is no size of a window, {}x{} taken", Global.window_size.x, Global.window_size.y, picked.x, picked.y));
	Global.window_size = picked;
}

} // namespace

void eu07_application::apply_gpu_policy()
{
	if (false == Global.gpu_policy)
	{
		return;
	}
	std::vector<std::string> problems;
	// the starter's copy, checked against its signature, and the one of the installation: the newer counts
	auto const policy{gpupolicy::LoadNewest({"starter/gpupolicy.json", "gpupolicy.json"}, problems)};
	for (auto const &problem : problems)
	{
		WriteLog("gpu policy: " + problem + ", not used");
	}
	if (!policy)
	{
		return;
	}
	crashreport_add_info("gpu_policy", std::to_string(policy->version));
	auto const *adapter{main_adapter()};
	if (adapter == nullptr)
	{
		WriteLog(std::format("gpu policy {}: no graphics adapter listed before the renderer starts, nothing checked", policy->version));
		return;
	}
	gpupolicy::Gpu const gpu{adapter->vendor_id, adapter->device_id, crashdump::DriverVersionFromWindows(adapter->vendor_id, adapter->driver_version),
	                         Global.GfxRenderer == "vulkan" ? "vulkan" : "opengl", running_system()};
	auto const verdict{gpupolicy::Evaluate(*policy, gpu)};
	for (auto const *rule : verdict.matched)
	{
		WriteLog(std::format("gpu policy {}: {}, driver {}: rule {} ({}){}{}{}{}", policy->version, adapter->description, gpu.driverVersion, rule->id,
		                     gpupolicy::ActionName(rule->action), rule->note.empty() ? "" : ": ", rule->note, rule->link.empty() ? "" : " ", rule->link));
	}
	// the reports of this run say it ran on a card the project doesn't support, so they don't weigh as the simulator's own bugs
	if (auto const *unsupported{gpupolicy::FirstOf(verdict, gpupolicy::Action::unsupported)}; unsupported != nullptr)
	{
		crashreport_add_info("gpu_unsupported", unsupported->id);
	}
	// moved to opengl, the run is on a renderer the project supports: not marked for that
	if (auto const *opengl{gpupolicy::FirstOf(verdict, gpupolicy::Action::useOpenGl)}; (opengl != nullptr) && (Global.GfxRenderer == "vulkan"))
	{
		WriteLog("gfxrenderer vulkan: not used on this card (gpu policy rule " + opengl->id + "), using opengl");
		crashreport_add_info("gfxrenderer_fallback", "gpu policy rule " + opengl->id);
		Global.GfxRenderer = "default";
	}
}

void eu07_application::select_gfx_backend()
{
	auto const *factory{gfx_renderer_factory::get_instance()};
	m_gfxbackend = nullptr;

	// a build without the opengl renderer (macOS, which has no opengl 4.6) draws with vulkan whatever eu07.ini names
	if ((Global.GfxRenderer == "default") && (factory->backend("modern") == nullptr))
	{
		Global.GfxRenderer = "vulkan";
	}

	if (Global.GfxRenderer == "vulkan")
	{
		// a renderer which can't run here falls back to opengl, so a setting in eu07.ini doesn't leave the user with a black screen
		std::string reason;
		if (auto const *vulkan{factory->backend("vulkan")}; vulkan == nullptr)
		{
			reason = "this build of the simulator has no vulkan renderer";
		}
		else if ((vulkan->probe == nullptr) || vulkan->probe(reason))
		{
			m_gfxbackend = vulkan;
		}
		if (m_gfxbackend == nullptr)
		{
			if (factory->backend("modern") == nullptr)
			{
				ErrorLog("gfxrenderer vulkan: not available (" + reason + "), and this build has no other renderer");
			}
			else
			{
				WriteLog("gfxrenderer vulkan: not available (" + reason + "), using opengl");
			}
			crashreport_add_info("gfxrenderer_fallback", reason);
			Global.GfxRenderer = "default";
		}
	}
	else if (Global.GfxRenderer == "null")
	{
		// draws nothing (test mode): reads the materials and what the texture files say of them, with no texture made
		m_gfxbackend = factory->backend("null");
	}

	if (m_gfxbackend == nullptr)
	{
		m_gfxbackend = factory->backend("modern");
	}
	default_texture_streaming();

	crashreport_add_info("gfxrenderer", Global.GfxRenderer);
	WriteLog("renderer: " + (m_gfxbackend != nullptr ? m_gfxbackend->name : std::string("none")));
}

int eu07_application::create_main_window()
{
	if (m_gfxbackend == nullptr)
	{
		ErrorLog("Bad init: no renderer found");
		return -1;
	}

	auto *monitor{find_monitor(Global.fullscreen_monitor)};
	if (!monitor)
		monitor = glfwGetPrimaryMonitor();

	// the window may be made a second time, after another backend was tried
	glfwDefaultWindowHints();
	glfwWindowHint(GLFW_AUTO_ICONIFY, GLFW_FALSE);
	// NOTE: the hints stay in effect for the additional windows and shared contexts created later through window()
	if (m_gfxbackend->window_hints != nullptr)
		m_gfxbackend->window_hints();

	if (Global.fullscreen_windowed)
	{
		auto const mode = glfwGetVideoMode(monitor);
		Global.window_size.x = mode->width;
		Global.window_size.y = mode->height;
		Global.bFullScreen = true;
	}

	// test mode keeps its window hidden: glfw, the ui and the input still need one, but nothing is shown in it.
	// so does a selftest of the editor run while the computer is in use for something else: never shown nor focused
	bool const shown{false == Global.test.enabled && selftest_script("EU07_EDITOR_SELFTEST_HIDDEN") == nullptr};
	auto *fullscreenmonitor{Global.bFullScreen && shown ? monitor : nullptr};
#ifdef __APPLE__
	// the system's full screen rather than glfw's: a window on the monitor picked, which the system then takes whole
	auto const systemfullscreen{fullscreenmonitor != nullptr};
	fullscreenmonitor = nullptr;
	setFramebufferScale(monitor, systemfullscreen);
#endif
	pick_window_size(monitor, fullscreenmonitor != nullptr);
	auto *mainwindow = window(-1, shown, Global.window_size.x, Global.window_size.y, fullscreenmonitor, true, false);

	if (mainwindow == nullptr)
	{
		char const *glfwerror = nullptr;
		glfwGetError(&glfwerror);
		std::string const reason = (glfwerror != nullptr ? glfwerror : "unknown error");
		if (m_gfxbackend->window_failed != nullptr)
			m_gfxbackend->window_failed(reason);
		ErrorLog("Bad init: failed to create glfw window");
		return -1;
	}

	if ((m_gfxbackend->after_window != nullptr) && (false == m_gfxbackend->after_window(mainwindow)))
	{
		return -1;
	}

#ifdef __APPLE__
	if (systemfullscreen)
	{
		int x{0};
		int y{0};
		glfwGetMonitorPos(monitor, &x, &y);
		glfwSetWindowPos(mainwindow, x, y);
		macos::EnterFullScreen(mainwindow);
	}
#endif

	{
		int width;
		int height;

		GetFramebufferSize(mainwindow, &width, &height);
		framebuffer_resize_callback(mainwindow, width, height);

		glfwGetWindowSize(mainwindow, &width, &height);
		window_resize_callback(mainwindow, width, height);
	}

#ifdef _WIN32
	// setup wrapper for base glfw window proc, to handle copydata messages
	Hwnd = glfwGetWin32Window(mainwindow);
	paintWindowBlack(Hwnd);
	// commands sent by other programs are input from outside, which a test doesn't take
	if (false == Global.test.enabled)
		BaseWindowProc = (WNDPROC)::SetWindowLongPtr(Hwnd, GWLP_WNDPROC, (LONG_PTR)WndProc);
	// switch off the topmost flag
	::SetWindowPos(Hwnd, HWND_NOTOPMOST, 0, 0, 0, 0, SWP_NOMOVE | SWP_NOSIZE);
#endif

	return 0;
}

int eu07_application::fallback_to_opengl(std::string const &Reason)
{
	WriteLog("gfxrenderer vulkan: " + Reason + ", using opengl");
	crashreport_add_info("gfxrenderer_fallback", Reason);
	Global.GfxRenderer = "default";
	m_gfxbackend = gfx_renderer_factory::get_instance()->backend("modern");
	default_texture_streaming();
	crashreport_add_info("gfxrenderer", Global.GfxRenderer);
	WriteLog("renderer: " + (m_gfxbackend != nullptr ? m_gfxbackend->name : std::string("none")));

	// nothing hangs on the window yet (the ui is set up later), so it can be made anew with the hints of opengl
	for (auto *window : m_windows)
		glfwDestroyWindow(window);
	m_windows.clear();

	return create_main_window();
}

void eu07_application::init_callbacks()
{

	auto *window{m_windows.front()};
	glfwSetWindowSizeCallback(window, window_resize_callback);
	glfwSetFramebufferSizeCallback(window, framebuffer_resize_callback);
	glfwSetWindowFocusCallback(window, focus_callback);
	// it may have got the focus when it was made, before the callback was there
	if (glfwGetWindowAttrib(window, GLFW_FOCUSED) != 0)
		on_focus_change(window, true);
	glfwSetCursorEnterCallback(window, cursor_enter_callback);
	glfwSetWindowCloseCallback(window, close_callback);
	if (Global.test.enabled)
	{
		// a test takes no input: keys and clicks sent to its hidden window would change the run
		return;
	}
	glfwSetCursorPosCallback(window, cursor_pos_callback);
	glfwSetMouseButtonCallback(window, mouse_button_callback);
	glfwSetKeyCallback(window, key_callback);
	glfwSetScrollCallback(window, scroll_callback);
	glfwSetCharCallback(window, char_callback);
}

int eu07_application::init_ui()
{
	if (false == ui_layer::init(m_windows.front()))
	{
		return -1;
	}
	init_callbacks();
	return 0;
}

int eu07_application::init_gfx()
{

	// NOTE: global_settings maps unsupported gfxrenderer values (e.g. the removed "legacy") to "default"
	GfxRenderer = (m_gfxbackend != nullptr && m_gfxbackend->create != nullptr) ? m_gfxbackend->create() : nullptr;

	if (!GfxRenderer)
	{
		ErrorLog("no renderer found!");
		return -1;
	}

	if (false == GfxRenderer->Init(m_windows.front()))
	{
		if (Global.GfxRenderer != "vulkan")
		{
			return -1;
		}
		// the reason is in the log already
		GfxRenderer->Shutdown();
		GfxRenderer.reset();
		// the shutdown of the vulkan renderer stopped the streaming of the geometry; opengl streams it too
		gfx::geometry_streamer::instance().resume();
		if (fallback_to_opengl("the renderer failed to start") != 0)
		{
			return -1;
		}
		GfxRenderer = m_gfxbackend->create();
		if (!GfxRenderer || (false == GfxRenderer->Init(m_windows.front())))
		{
			return -1;
		}
	}

	for (const extraviewport_config &conf : Global.extra_viewports)
		if (!GfxRenderer->AddViewport(conf))
			return -1;

	if (!Global.headtrack_conf.joy.empty())
		m_headtrack.emplace();

	return 0;
}

int eu07_application::init_audio()
{

	if (Global.bSoundEnabled)
	{
		Global.bSoundEnabled &= audio::renderer.init();
	}
	// NOTE: lack of audio isn't deemed a failure serious enough to throw in the towel
	return 0;
}

int eu07_application::init_data()
{

	// HACK: grab content of the first {} block in load_unit_weights using temporary parser, then parse it normally. on any error our weight list will be empty string
	auto loadweights{cParser(cParser("data/load_weights.txt", cParser::buffer_FILE).getToken<std::string>(true, "{}"), cParser::buffer_TEXT)};
	while (true == loadweights.getTokens(2))
	{
		std::pair<std::string, float> weightpair;
		loadweights >> weightpair.first >> weightpair.second;
		weightpair.first.erase(weightpair.first.end() - 1); // trim trailing ':' from the key
		simulation::Weights.try_emplace(weightpair.first, weightpair.second);
	}
	cParser override_parser("data/sound_overrides.txt", cParser::buffer_FILE);
	deserialize_map(simulation::Sound_overrides(), override_parser);

	return 0;
}

int eu07_application::init_modes()
{
	// local cosmetics only (sound pitch, editor placement), never security related
	Global.local_random_engine.seed(static_cast<std::mt19937::result_type>(true_random_seed())); // NOSONAR

	if ((!Global.network_servers.empty() || Global.network_client) && Global.SceneryFile.empty())
	{
		ErrorLog("launcher mode is currently not supported in network mode");
		return -1;
	}

	// activate the default mode
	if (Global.SceneryFile.empty())
		push_mode(mode::launcher);
	else
		push_mode(mode::scenarioloader);

	return 0;
}

bool eu07_application::init_network()
{
	if (!Global.network_servers.empty() || Global.network_client)
	{
		// create network manager
		m_network.emplace();
	}

	for (auto const &[pairFirst, pairSecond] : Global.network_servers)
	{
		// create all servers
		m_network->create_server(pairFirst, pairSecond);
	}

	if (Global.network_client)
	{
		// create client
		m_network->connect(Global.network_client->first, Global.network_client->second);
	}
	else
	{
		// we're simulation master
		std::time_t utc_now = std::time(nullptr);
		// the local clock's reading, kept as if it were UTC (utc_tm() takes it apart); with the date of the local
		// clock, which around midnight isn't the one of UTC. a client of a network game gets this reading and takes it as it
		// is, whatever its own time zone, as the clock of the scenery has to be the same on every machine (eu07/maszyna#713)
		Global.starting_timestamp = utc_now + clock_offset(local_tm(utc_now), utc_tm(utc_now));
		Global.ready_to_load = true;
	}

	return true;
}
