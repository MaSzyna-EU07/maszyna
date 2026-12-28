/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/Classes.h"
#include "vehicle/Camera.h"
#include "rendering/light.h"
#include "utilities/utilities.h"

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <ctime>
#include <map>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

// a viewport besides the main one (extra_viewports), named by the renderers
struct extraviewport_config {
	std::string monitor;

	int width;
	int height;
	float draw_range;

    viewport_proj_config projection;
};

// The settings come in layers, each in a header of its own and derived from the one below: GlobalSession (utilities/globalsession.h, the
// state of the session), GlobalSimulation (utilities/globalsimulation.h), GlobalGraphics (utilities/globalgraphics.h) and global_settings
// with the rest (utilities/Globals.h). It is one object: Global is the layer of the highest header included, so a file takes the lowest
// one which has what it reads, and a change of the others doesn't compile it again. A new setting goes to the highest layer it can.
// In a header, call the function of the layer (GetGlobalSession()...) rather than Global, whose type goes by the includes of the file.

struct GlobalSession {
// members
    // data items
    // TODO: take these out of the settings

    std::chrono::steady_clock::time_point startTimestamp;
    bool shiftState{ false }; //m7todo: brzydko
    bool ctrlState{ false };
    bool altState{ false };
    // Simulation randomness, never used for anything security related: no keys, tokens or
    // credentials come out of these. Reproducibility is a requirement here, which is why both
    // are plain mt19937 -- the run's seed can be written down and passed on, and it travels in
    // server_hello so that every client in a session replays the same sequence. A generator
    // that cannot be seeded to a known state would break both of those.
    std::mt19937 random_engine; // NOSONAR shared run seed, kept in sync across the network
    std::mt19937 local_random_engine; // NOSONAR re-seeded from a true random source in init_modes,
                                      // drives purely local cosmetics (sound pitch, editor placement)
    bool ready_to_load{ false };
    std::time_t starting_timestamp = 0; // starting time, in local timezone
    uint32_t random_seed = 0;
    // whether random_seed was given (-seed, randomseed, the server of a network session) or is still to be drawn:
    // 0 is a seed like any other, so it can't stand for none
    bool random_seed_given{ false };
    TCamera pCamera; // parametry kamery
    TCamera pDebugCamera;
    // a point the free camera is to be moved to, as the map asks for it; driver_mode moves it there and clears it
    std::optional<glm::dvec3> CameraTeleport;
    std::array<glm::dvec3, 10> FreeCameraInit; // pozycje kamery
    glm::dvec3 FreeFlyRead { 0.0 }; // the camera of the freefly key as read, before it's put onto the planet (world.planet); the settings log writes it back
    std::array<glm::vec3, 10> FreeCameraInitAngle;
    int iCameraLast{ -1 };
    int iSlowMotion{ 0 }; // info o malym FPS: 0-OK, 1-wyłączyć multisampling, 3-promień 1.5km, 7-1km
    basic_light DayLight;
    float SunAngle{ 0.f }; // angle of the sun relative to horizon
    double fLuminance{ 1.0 }; // jasność światła do automatycznego zapalania // TODO: Why double?
    double fTimeAngleDeg{ 0.0 }; // godzina w postaci kąta
    std::array<float, 6> fClockAngleDeg; // kąty obrotu cylindrów dla zegara cyfrowego
    std::string LastGLError;
    float ZoomFactor{ 1.f }; // determines current camera zoom level. TODO: move it to the renderer
    bool CabWindowOpen{ false }; // controls sound attenuation between cab and outside
    bool ControlPicking{ true }; // indicates controls pick mode is active
    int iPause{ 0 }; // globalna pauza ruchu: b0=start,b1=klawisz,b2=tło,b3=lagi,b4=wczytywanie
    float AirTemperature{ 15.f };
    std::string asCurrentSceneryPath{ "scenery/" };
    std::string asCurrentTexturePath{ paths::textures };
    std::string asCurrentDynamicPath;
    int CurrentMaxTextureSize{ 4096 };
    bool UpdateMaterials{ true };
	std::string SceneryFile;
    std::string local_start_vehicle{ "EU07-424" };
    std::string editor_enter_vehicle; // vehicle placed in the editor, to be entered when the driving goes on
    // eu07 -model: the file of the model shown alone in the editor, whole, with / between the folders
    std::string model_view;
    bool launcher_saved_games{ false }; // --saved-games: the launcher opens with the list of the saved games
    bool editor_session{ false }; // scenery was opened for editing (-edit): loader keeps track of scenery layers and hands over to the editor
    bool editor_open{ false }; // the editor is in use: the time of the simulation stands still, the lamps of the models go by the frames drawn
    // integration test mode (--test, eu07/maszyna#541); the limits can be set in the scenery's config block (test.*)
    struct test_settings {
        bool enabled{ false };
        double timeout{ 3600.0 }; // [s] of simulation time; no result by then fails the test
        double standstill{ 300.0 }; // [s] the tested trains standing still this long ends the test; 0 = never
        bool pass_on_standstill{ false }; // the standstill end passes the test instead of failing it
        bool fail_if_stop_overran{ true }; // a train passing a signal at stop ends the test as failed; with false it's only logged
        bool no_movement_before_pass{ true }; // a pass waits until the tested trains stand still; with false it ends the test at once
        bool fail_on_derailment{ false }; // a derailment of a vehicle of the tested trains ends the test; with false it's only logged
        std::vector<std::string> vehicles; // test.vehicle: the trains under test are the consists of these; none = every vehicle
        bool timeout_from_command_line{ false }; // --test-timeout given, the scenery doesn't override it
        std::optional<double> wall_timeout; // [s] of real time since the start; none = test.timeout + time for the loading, 0 = no limit
        bool wall_timeout_from_command_line{ false }; // --test-wall-timeout given, the scenery doesn't override it
        // test.step: [s] the simulation time of a frame of the test, 0 = the default (simulation::default_test_frame_step). a longer
        // frame makes fewer frames of the same physics steps of 10 ms: faster, the results change but repeat run to run
        double step{ 0.0 };
        // test.noassets, --test-no-assets (eu07/maszyna#507): no textures, sounds, terrain nor models of the scenery are loaded
        // (a model is read for the layout of its parts when an event animates one; the vehicles are read whole), and the model
        // instances without a name are left out. read from eu07.ini and the -ini files, not from a scenery, which loads with it
        bool no_assets{ false };
        // the assets are left out: test.noassets counts in the test mode only, a game started without --test loads them all
        bool skip_assets() const { return enabled && no_assets; }
        // test.roadtraffic: the road vehicles of a test run without the assets, left out unless yes. their roads don't join the
        // rails and nothing of the trains goes by them, they only take time. read from eu07.ini and the -ini files, as test.noassets
        bool road_traffic{ false };
        // the road vehicles of the scenery and of its spawn points are left out
        bool skip_road_traffic() const { return skip_assets() && false == road_traffic; }
        // --build-caches: the scenery is loaded only to write the caches of the world format, and the run ends once it's loaded
        bool build_caches{ false };
        // --keep-binary-terrain: with --build-caches, the binary terrain file the run finds is trusted, not removed before the load (the
        // run after one which wrote it, the editor's compile after a save)
        bool keep_binary_terrain{ false };
        // --reuse-segments: with --build-caches, the unchanged shared segments of the logic cache written before are taken over (the
        // editor's compile after a save); without it the caches are made whole
        bool reuse_segments{ false };
        // --world-source-only: with --build-caches, the pass of a run with world.terrain which writes the packages of the source only
        bool world_source_only{ false };
        // the command line (after the program), which the pass of --build-caches writing the packages is started with, and the game which
        // goes back to the list of the saved games
        std::vector<std::string> arguments;
    };
    test_settings test;
    // the settings files given with -ini, in their order: the editor passes them on to the compiler it starts after a save
    std::vector<std::string> ini_files;
    struct multiplayer_settings {
        bool enabled{ false };
        bool admin{ false }; // the panel of the administrators instead of the game
        bool insecure{ false }; // a connection to another machine without encryption was asked for
        bool use_tls{ true };
        bool tls_optional{ false }; // the address doesn't say, so the player can go without on the first screen
        std::string host;
        uint16_t port{ 42400 };
        std::string login;
        std::string password; // only until the player is let in
    };
    multiplayer_settings multiplayer;
    // eu07.ini the settings came from: the one of the player's profile, or of the game folder if there is none
    std::string ini_main{ "eu07.ini" };
    bool editor_tracks{ false }; // F3 track workspace: draw and pick tracks without the scenery draw-range cap
    // sky.cameraplace: on a curved body (docs/world-format-eu07.md, section 4) the sun, the moon and the stars are worked out for the
    // latitude and the longitude of the camera, so the sky turns as the camera goes around the body. off, or on the plane, they're
    // worked out for 52 degrees north, 19 east, as always
    bool sky_camera_place{ true };
    int iWriteLogEnabled{ 3 }; // maska bitowa: 1-zapis do pliku, 2-okienko, 4-nazwy torów
    bool MultipleLogs{ false };
    bool ParserLogIncludes{ true };
    float Overcast{ 0.1f }; // NOTE: all this weather stuff should be moved elsewhere
    glm::vec3 FogColor = { 0.6f, 0.7f, 0.8f };
    float fFogEnd{ 7500 };
    float fTurbidity{ 128 };
    std::string Season{}; // season of the year, based on simulation date
    std::string Weather{ "cloudy:" }; // current weather
    std::string Period{}; // time of the day, based on sun position
    float fMoveLight{ 0.f }; // numer dnia w roku albo -1
    // seasons.wintertextures: the winter variants of the textures and models (winter:) in winter, as always; off, the winter is the
    // autumn till the end of January and the spring from February, the snow lying on it as the weather has it
    bool WinterTextures{ true };
    // seasons.editorsummer: a scenery opened for editing (-edit) has the summer textures (summer:) whatever the season, and none of
    // the snowfall (snow:); the season itself goes on as it is. off, the textures follow the season as in the game
    bool EditorSummerTextures{ true };
    // the season the textures and the seasonal variants of the models are shown in: the summer in a scenery opened for editing
    // (seasons.editorsummer), the season itself otherwise. both go by it, so a tree whose winter variant has no crown doesn't
    // lose it when the near model (a variant) and the far one (a texture) take different seasons
    bool EditorSummerShown() const {
        return editor_session && EditorSummerTextures;
    }
    std::string const &SeasonShown() const {
        static std::string const summer{ "summer:" };
        return EditorSummerShown() ? summer : Season;
    }
    // weather.mode: the weather of the scenery and the starter as they set it (scenery), with weather.manual over it (manual: the
    // values of a weather section), the weather the climate of the place has in the month (auto, as preset random), a preset of the
    // climate or one drawn as often as each comes (preset, weather.preset), or the weather now at the vehicle driven, from Open-Meteo,
    // on a scenery laid on the map (live, environment/liveweather.h; the weather of the scenery elsewhere)
    enum class weather_mode : int { scenery = 0, manual, automatic, preset, live };
    weather_mode WeatherMode{ weather_mode::scenery };
    // weather.scenerymodel: the weather section of a scenery (weather.mode scenery) taken the way the other modes take theirs: the
    // grey, dimmer light under its clouds, the wind at the ground from the wind group of its METAR, and the snow told from the
    // rain by the dew point of its METAR. off by default: such a scenery looks and runs as it did before; the new entries of the
    // section (wind, dewpoint, humidity) are taken either way
    bool WeatherSceneryModel{ false };
    // the weather is taken by the full model: asked for with weather.scenerymodel, or in a mode the player chose over the scenery's
    bool weather_model() const { return WeatherSceneryModel || ( WeatherMode != weather_mode::scenery ); }
    std::vector<std::string> WeatherManual; // weather.manual: the body of a weather section, up to endweather
    std::string WeatherPreset{ "random" }; // weather.preset: a preset of environment/climate.h by its name, or random
    float WeatherLiveInterval{ 300.f }; // weather.live.interval: seconds between the fetches of the live weather, 60..300
    bool WeatherLiveLockTime{ true }; // weather.live.locktime: with the live weather the time can't go faster nor be set by hand, it keeps the clock of the system
    std::string ScenarioDate; // scenario.date as given (DD.MM or today), for the settings in the log; the day itself is fMoveLight
    bool FakeLight{ false }; // toggle between fixed and dynamic daylight
    double fTimeSpeed{ 1.0 }; // przyspieszenie czasu, zmienna do testów
    bool ClockLocked{ false }; // the clock of the simulation is the one of the system: it goes as fast as it, whatever fTimeSpeed says, and can't be set by hand (the live weather with weather.live.locktime)
	double default_timespeed { 1.0 }; // timescale loaded from config
    double fLatitudeDeg{ 52.0 }; // szerokość geograficzna
    float ScenarioTimeOverride{ std::numeric_limits<float>::quiet_NaN() }; // requested scenario start time
    float ScenarioTimeOffset{ 0.f }; // time shift (in hours) applied to train timetables
    bool ScenarioTimeCurrent{ false }; // automatic time shift to match scenario time with local clock
    glm::vec4 UITextColor{ glm::vec4( 225.f / 255.f, 225.f / 255.f, 225.f / 255.f, 1.f ) }; // base color of UI text
    float UIBgOpacity{ 0.94f }; // opacity of ui windows
    std::string asLang{ "pl" }; // domyślny język - http://tools.ietf.org/html/bcp47
    // gfx
    glm::ivec2 window_size; // main window size in platform-specific virtual pixels
    glm::ivec2 cursor_pos; // cursor position in platform-specific virtual pixels
    glm::ivec2 fb_size; // main window framebuffer size
    float fDistanceFactor{ 1.f }; // baza do przeliczania odległości dla LoD
	bool applicationQuitOrder{false};
    bool EditorOrtho{ false };
    float EditorOrthoExtent{ 150.f };
    int EditorOrthoTracks{ 0 }; // the railway in the top view of the editor: 0 whole, 1 without the ballast, 2 the rails alone
    // the free camera of the editor: its speed set in the View menu, the Ctrl multiplier of it, and in the top view whether it goes as far
    // as the view reaches, so the map moves across the screen as fast zoomed in as out
    bool EditorCameraOn{ false }; // the editor is on: its camera goes by the settings below
    double EditorCameraSpeed{ 1.0 };
    double EditorCameraFast{ 30.0 };
    bool EditorCameraZoomed{ false };
    float fFpsAverage{ 0.f }; // oczekiwana wartosć FPS
    float fFpsDeviation{ 5.f }; // odchylenie standardowe FPS
    // multiplayer
    int iMultiplayer{ 0 }; // blokada działania niektórych eventów na rzecz kominikacji
    // other
    std::string AppName{ "MaSzyna" };
    std::string asVersion; // z opisem
	std::string screenshot_dir;
	bool loading_log = false;
	bool render_cab = true;

    bool python_enabled = true;
	bool luascreens_enabled{true}; // screens drawn by Lua scripts (luascreen:, luadestinationsign: in the .mmd)
	bool wasm_enabled{true}; // screens drawn by WebAssembly modules (wasmscreen:, wasmdestinationsign: in the .mmd)

    float ui_fontsize = 13.0f;
    float ui_scale = 1.0f;

	std::string exec_on_exit;

	std::vector<extraviewport_config> extra_viewports;

    glm::vec3 viewport_move;
    glm::mat3 viewport_rotate;

	std::vector<std::pair<std::string, std::string>> network_servers;
	std::optional<std::pair<std::string, std::string>> network_client;
	// a network session: this machine serves the simulation (network.server) or follows one (network.client)
	bool network_session() const
	{
		return (false == network_servers.empty()) || network_client.has_value();
	}
	float desync = 0.0f;

	std::unordered_map<int, std::string> trainset_overrides;
};

// the settings are made on the first call of GetGlobalSession(), from the static objects of the other files too, whatever
// the order they're made in. after that a pointer to them is kept, which the calls read: the guard of a function-local
// static took a call and a look at the thread's storage for each use of Global, many times in the step of every vehicle
namespace global_settings_detail
{
// zero until the settings are made: set before any other thread starts. always a whole global_settings
extern std::atomic<GlobalSession *> instance; // NOSONAR(cpp:S5421): set once, when the settings are made, so it can't be const
// makes the settings on the first call, keeps the pointer to them
GlobalSession &make();
} // namespace global_settings_detail

inline GlobalSession &GetGlobalSession()
{
	auto *const instance{global_settings_detail::instance.load(std::memory_order_acquire)}; // NOSONAR(cpp:S8417): acquire pairs with the release store of make(), which is all a reader needs; seq_cst would cost a fence on each use of Global
	return instance != nullptr ? *instance : global_settings_detail::make();
}

#undef Global
#define Global (GetGlobalSession())
