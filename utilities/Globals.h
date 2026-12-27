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
#include "utilities/motiontelemetry.h"
#include "physics/weatherphysics.h"
#include <array>
#include <atomic>
#include <functional>
#include <map>
#include <optional>
#include <ostream>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#ifdef WITH_UART
#include "utilities/uartconfig.h"
#endif
#ifdef WITH_HARDWARE_PROTOCOL_V2
#include "hardware/hardware_config.h"
#endif
#ifdef WITH_ZMQ
#include "input/zmq_input.h"
#endif

// where the keys global_settings::ConfigParse reads come from
enum class config_source {
	ini, // eu07.ini, and the file given with -ini
	scenery // a config block of a scenery (.scn, .inc), read as it loads
};

// a setting of a config block of a scenery as its record holds it (world_source_scenario::ConfigType()): its key and the values after it
struct config_setting {
	std::string key;
	std::vector<std::string> values;
};

// a viewport besides the main one (extra_viewports), named by the renderers
struct extraviewport_config {
	std::string monitor;

	int width;
	int height;
	float draw_range;

    viewport_proj_config projection;
};

struct global_settings {
// members
    // data items
    // TODO: take these out of the settings

    std::chrono::steady_clock::time_point startTimestamp;

	/// <summary>
	/// Mapa z watkami w formacie <std::string nazwa, std::thread watek>
	/// </summary>
	std::map<std::string, std::thread, std::less<>> threads = {};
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
	int trainThreads{0};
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
    // settings
    // filesystem
    bool bLoadTraction{ true };
    bool CatenaryProcedural{ true }; // przęsła z dopiskiem "type" rysowane wg typu sieci (lina nośna, wieszaki i Y liczone)
    bool CreateSwitchTrackbeds{ true };
    bool Frogs{ false }; // whether the rails are cut where they cross other rails into frogs, wing rails and check rails; off, they're laid whole as before
    std::string szTexturesTGA{ ".tga" }; // lista tekstur od TGA
    std::string szTexturesDDS{ ".dds" }; // lista tekstur od DDS
    std::string szDefaultExt{ szTexturesDDS };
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
    // eu07.ini the settings came from: the one of the player's profile, or of the game folder if there is none
    std::string ini_main{ "eu07.ini" };
    bool editor_tracks{ false }; // F3 track workspace: draw and pick tracks without the scenery draw-range cap
    int iConvertModels{ 0 }; // tworzenie plików binarnych
    int iConvertIndexRange{ 1000 }; // range of duplicate vertex scan
    bool file_binary_terrain{ true }; // enable binary terrain (de)serialization
    // file.loadcache: a scenery load outside the editor keeps what it reads of the disk until it ends (load_cache): the files the
    // parser reads, and whether the files of the assets exist, by one listing of their folders. no: every file is read and looked
    // for on the disk each time, as before. test runs keep what they read either way
    bool file_loadcache{ true };
    // file.openahead: threads open the files the last load of the scenario opened as the next load of it begins
    // (utilities/filesopenedahead.h), so that the first opening of each, which costs several milliseconds, isn't paid on the loading thread
    bool file_open_ahead{ true };
    // world.binary: the new world format (docs/world-format-eu07.md), one switch for all of it. the logic of a scenery is kept in a
    // cache file next to it (<scenery>.logic.eu07) and read back from it while it's current, with no include expanded, and the region
    // reaches as far as the nodes do instead of ending at +-250 km from its zero, where the nodes beyond were left out (shapes, lines,
    // events) or put into the sections at the edge. on by default; world.binary no: nothing is written and nothing changes
    bool world_binary{ true };
    // world.binary.standalone: with world.binary, a source file of the logic cache that isn't there counts as stamped, as the cache is
    // its only source, so a scenery whose map files (.scm, .inc) aren't there loads from its cache (docs/world-format-eu07.md, section
    // 10, E3 (a)); a file that is there still has to match its stamp. off by default: then a file that isn't there makes the cache out
    // of date, as before
    bool world_binary_standalone{ false };
    // world.terrain: with world.binary, the triangles of the scenery (the terrain files _ter.scm and .txtf, the 3d terrain and every other
    // shape) are kept welded in the cache of the shapes of the scenario (<scenario>.shapes.eu07, scene/shapeblocks.h) with what places
    // them, rather than on the tape of the logic or in the binary terrain files (.sbt, .btf), which are neither read nor written then;
    // each section gets its shapes from that file when it is drawn first. off by default: then nothing changes
    bool world_terrain{ false };
    // world.streaming: with world.terrain, the shapes of the sections are kept out of memory (docs/world-streaming.md). the first
    // load: each shape goes to a scratch file next to the cache of the shapes as it's read, and is read back when its section's block
    // is made, so the shapes aren't all held at once; the cache is the same. the height layer (world.terrain.heights, gfx.terrain.far)
    // is made of the terrain shapes written to a scratch file of their own as the blocks are made, and is the same too. a load from the
    // cache, with the opengl 4.6 or the vulkan renderer: the shapes of a section are made of its block by the threads of the geometry
    // streamer, in a ring around the camera and along the route of the player's train ahead of it, and their meshes are let go of after
    // modelstreaming.evictafter seconds out of it; the tracks and the traction of a section are made between frames before it's drawn. off
    // by default: then nothing changes
    bool world_streaming{ false };
    // world.terrain.heights: with world.terrain, the cache of the shapes is written with the height layer of the terrain beside it
    // (<scenario>.heights.eu07, scene/heightlayer.h), made of the terrain files and the heightmap terrain; gfx.terrain.far draws it. off
    // by default: then it isn't made, and the caches stay as they are
    bool world_terrain_heights{ false };
    // world.terrain.prefabs: with world.terrain, the geometry of a shape of a template placed more than once is kept once in the cache
    // of the shapes, as a prefab, and each copy as a record of where it went (scene/prefabblocks.h); a section's shapes are put back
    // together of them when its block is read, so the same is drawn. on by default; off: the cache is written as before
    bool world_terrain_prefabs{ true };
    // gfx.terrain.far: with world.terrain, the height layer is made (as with world.terrain.heights) and drawn beyond the sections the
    // renderer draws, as far as it reaches (scene/farterrain.h). off by default: then nothing is drawn there, as before
    bool gfx_terrain_far{ false };
    // world.source: the maps of a scenario are read from the packages of the source of the new world format (world/worldsource.h)
    // where there are some and they're current: a run of includes of the scenario file from a package next to the file its first
    // include opens (scenery/source/<file>.eu07/), the files of the regions of the logic of the map, in the syntax of .scn. the scenario file is read
    // as it is, and the logic cache (world.binary) isn't used. off by default, and without a package or with one out of date: then the
    // includes are read from their files, as always
    bool world_source{ false };
    // world.source.read: without world.source, a scenario one of whose include directives opens a file with a package of the source it can
    // read (scenery/source/, world_source::IncludesPackages()) is read as with world.source: its maps from the packages which stand for
    // its text and are current, or whose map files aren't there (stage E3, as with world.binary.standalone), and a file it reads as a file
    // from its stored file when it isn't there. the scenarios without such a package load as before, and the editor reads the maps whose
    // files are gone and the stored files with it. on by default; off: the packages are read only with world.source, as before
    bool world_source_read{ true };
    // world.prefab.records: a template read from its definition in the store of the prefabs (a package of version 6 or newer) is made
    // into records with the slots of its parameters once, and each instance of it is put together of them with its values, the
    // parameters declared by an edited definition (its names, types and values for none) taken into account
    // (world/worldsourceprefabrecords.h); the objects are the same as of the text. on by default; off: the parser puts the values
    // into the text of the template, as before, and the values for none of an edited definition aren't used
    bool world_prefab_records{ true };
    // world.load.records: a scenario of version 8 is loaded straight from its records, their fields put into the objects with no text
    // made of them (world/worldload.h); the objects are the same as of the text. on by default; off: each record is made into its
    // statement and read by the parser, as before
    bool world_load_records{ true };
    // world.load.tiles: with world.load.records, the tiles of the surroundings of a scenario of version 8 (surroundings/<tile>.eu07) are
    // read and made only around the camera, as it moves (simulation/scenerychunks.h). on by default; off: they're made with their
    // package at the start, as the rest of it
    bool world_load_tiles{ true };
    // world.chunks: the chunks of the scenery (docs/world-format-eu07.md, section 13, step 3). the model instances nothing can refer to
    // (with no name, no group, no lights) go into the tiles of the layer of the surroundings, 1024 m each, written to the cache file
    // <scenery>.surroundings.eu07 next to the scenery, and are made only while the camera is within their range, so what is drawn
    // stays the same and the rest takes no memory. not in the editor, nor on a curved body. off by default: then nothing changes
    bool world_chunks{ false };
    // world.regions: with world.binary, the logic loads by its regions of 8192 m (docs/world-format-eu07.md, section 13, step 3): of
    // a current logic cache only the statements of the whole package and of the regions around the vehicles of the scenery (with the
    // regions bound to them by repeated names) are replayed first, and the rest comes in region by region as the vehicles come near
    // it. off by default: then the whole logic loads
    bool world_regions{ false };
    // world.regions.release: with world.regions, a region of the logic no vehicle has needed for 300 s of the simulation is let go of,
    // with what the events changed of it kept, and loads anew when a vehicle comes near (simulation/regionrelease.h). not while a
    // script of the scenery runs. off: the regions loaded stay, as before
    bool world_regions_release{ true };
    // the vehicles and the events draw from engines of their own, seeded from the frame and keyed by their names, rather than from
    // the one of the run: in a test run without the assets, and with world.regions, where which of them are loaded (and since when)
    // mustn't change what the others draw
    bool own_draws() const { return test.skip_assets() || ( world_binary && world_regions ); }
    // sky.cameraplace: on a curved body (docs/world-format-eu07.md, section 4) the sun, the moon and the stars are worked out for the
    // latitude and the longitude of the camera, so the sky turns as the camera goes around the body. off, or on the plane, they're
    // worked out for 52 degrees north, 19 east, as always
    bool sky_camera_place{ true };
    // world.planet: a scenery read from its .scn is put onto the shared fictional planet as it is read (docs/world-format-eu07.md,
    // step 7), its zero at the anchor of the grid EU07-424 (latitude 0, longitude 0), the north of the scenery the north of the planet.
    // a test of the curved body from end to end, not the import of the world format; not in the editor, which would save the
    // scenery in the axes of the planet. off by default: the scenery stays on the plane, as always
    bool world_planet{ false };
    // world.planet.radius: the fictional planet as a sphere of this radius in metres, for a world small enough to go round in a test
    // (the acceptance test of step 7); 0, the default, the planet on the WGS84 ellipsoid
    double world_planet_radius{ 0.0 };
    // world.planet.ecef: the coordinates of the .scn are those of the planet itself (metres from its centre, ECEF) and go in as they
    // are, with no projection: a scenery made on the body, such as the loop around the equator of the acceptance test, which no flat
    // scenery can hold without stretching the lengths of its tracks. off by default: the flat scenery projected around its zero
    bool world_planet_ecef{ false };
    int file_binary_terrain_checksum{ 1 }; // check of a binary terrain file (.btf) against its text: 0 = none, 1 = length of the text, 2 = length and checksum
	bool file_binary_terrain_state{true};
	int file_binary_terrain_skipped{0}; // number of terrain includes left out by the parser during the current scenery load
    // logs
	bool priorityLoadText3D{false}; // ladowanie T3D priorytetowo
	bool modelformat_eu07m{false}; // modelformat ng3d: models are loaded from their .ng3d files where there are some
	// modelstreaming yes: the geometry of the larger scenery models loaded from .ng3d files is read when they're about to be drawn and
	// let go of when they're unused for a while (rendering/geometrystreamer.h); no: it's read with the models, as before
	bool modelstreaming{true};
	int modelstreaming_minsize{256}; // KiB of the .ng3d file, below which a model is loaded whole
	float modelstreaming_evictafter{30.f}; // seconds a streamed model goes undrawn before its geometry is let go of
	int modelstreaming_budget{0}; // MB of the geometry of the streamed models above which it's let go of sooner; 0 no limit
    int iWriteLogEnabled{ 3 }; // maska bitowa: 1-zapis do pliku, 2-okienko, 4-nazwy torów
    bool MultipleLogs{ false };
    bool crashdump_full{ false }; // crash dump with the whole memory of the process instead of the small one
    bool gpu_policy{ true }; // the rules of gpupolicy.json for cards and drivers known to crash (utilities/gpupolicy.h)
    bool crashdump_wer{ true }; // the crashes past the simulator's own handler (a fail fast) reported through eu07_wer.dll and Windows Error Reporting
    // the black box of the session (docs/blackbox_doc.md): "blackbox yes" writes it whatever the physics logs, "blackbox no"
    // never, and with no entry it is written along with the physics logs
    std::optional<bool> BlackBox;
    bool ShowSystemConsole{ false }; // toggle visibility of the OS console window with log output
    unsigned int DisabledLogTypes{ 0 };
    // logs.filecase: each file found on the disk only in another case than asked for (not on Windows) is written to the log;
    // without it only their count is, once, at the closing
    bool FileCaseLog{ false };
    bool ParserLogIncludes{ true };
    // simulation
    bool RealisticControlMode{ false }; // controls ability to steer the vehicle from outside views
    // odometer.expiry: the saved odometer state of a vehicle not run for longer than this many days is dropped from the
    // store (vehicle/odometer.h); 0 = never
    int odometer_expiry{ 365 };
    bool bEnableTraction{ true };
    float fFriction{ 1.f }; // mnożnik tarcia - KURS90
    float FrictionWeatherFactor{ 1.f };
    bool bLiveTraction{ true };
    float Overcast{ 0.1f }; // NOTE: all this weather stuff should be moved elsewhere
    glm::vec3 FogColor = { 0.6f, 0.7f, 0.8f };
    float fFogEnd{ 7500 };
    float fTurbidity{ 128 };
    std::string Season{}; // season of the year, based on simulation date
    std::string Weather{ "cloudy:" }; // current weather
    std::string Period{}; // time of the day, based on sun position
    bool FullPhysics{ true }; // full calculations performed for each simulation step
    bool physics_sleepheld{ false }; // vehicles standing still and held by their brakes let their physics sleep, see physics::Vehicle::accelerating()
    bool physics_snow{ false }; // physics.snow: the snow lying on the tracks holds the vehicles back (TTrack::snow_at()); off (the default) as before
    weather_physics::settings physics_weather; // physics.weather.*: the weather in the physics of the vehicles (physics/weatherphysics.h)
    bool physics_fixedstep{ true }; // the physics in steps of 10 ms whatever the frame rate, the vehicles drawn between steps, see simulation/fixedstep.h
    bool physics_roadlod{ false }; // road vehicles far from the camera go by one step of the physics in a frame, see vehicle_table::update()
    // road vehicles the AI drives with nobody in them go by a light model instead of the forces of the train model, see
    // physics/roadmotion.h and TDynamicObject::roadSimpleEligible(). off by default
    bool physics_roadsimple{ false };
    bool physics_parallelupdate{ false }; // the update of the vehicles in stages, the movement of their physics on the threads, see vehicle_table::update_staged()
    // physics.lod: AI consists running a train order farther than this from the player's train and the camera [m] go
    // kinematically, at the speed their driver wants, without the forces and the brakes; 0 = off (the default, as it changes
    // how AI trains drive; 5000 is the distance measured in the PR). see vehicle_table::update()
    double physics_lod{ 0.0 };
    float physics_pipewake{ 0.f }; // bar: air flowing along a pipe wakes the physics of a vehicle when it changes its pressure by more than this. 0: any flow does
    bool performance_multithreading{ true }; // work split over the logical cores of the machine (worker_pool), as many as each job is worth
    float debug_perflog{ 0.f }; // every so many seconds the times and the counts of the renderer (its debug panel) go to perf.txt beside the log; 0: never
    bool debug_memorystats{ false }; // the memory of the parts of the program in the debug panel, with new and delete counted (start_heap_counting()). slows the loading down
    bool bnewAirCouplers{ true };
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
    // the weather model (physics.weather, physics.snow, weather.mode, weather.scenerymodel) off where the run has to go as it did
    // before it. in a network session the model isn't kept the same on the machines yet: each would work out a weather of its own
    // from its own eu07.ini, its camera and the live reports, and the physics of the vehicles would go apart. in a test run (--test)
    // the eu07.ini of whoever runs it mustn't decide the result: the live weather would fetch a report and put the date and the
    // clock of the system in place of the scenario's, a random preset would change the run, the weather in the physics the braking
    // and the adhesion. what the model draws (gfx.snow, gfx.wetsurfaces, gfx.precipitation.flakes) changes nothing in the
    // simulation and is left alone. called by FinalizeConfig(), so after every parse: a config block of a scenery can't turn the
    // model back on. true when it changed anything
    bool restrain_weather_model() {
        if( ( false == network_session() ) && ( false == test.enabled ) ) { return false; }
        if( ( false == physics_weather.enabled ) && ( false == physics_snow ) && ( WeatherMode == weather_mode::scenery ) && ( false == WeatherSceneryModel ) ) { return false; }
        physics_weather.enabled = false;
        physics_snow = false;
        WeatherMode = weather_mode::scenery;
        WeatherSceneryModel = false;
        return true;
    }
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
    bool bInactivePause{ false }; // inactivepause: the simulation stops while no window of the game has the focus
    bool bRollFix{ true }; // czy wykonać przeliczanie przechyłki
    bool bJoinEvents{ false }; // czy grupować eventy o tych samych nazwach
    int iHiddenEvents{ 1 }; // czy łączyć eventy z torami poprzez nazwę toru
    bool AITrainman{ true }; // virtual assistant performing consist coupling/decoupling and other maintenance tasks
    bool DriverFigureFollowsDirection{ true }; // driverfigure.followsdirection: the player's lowpoly driver figure in a single desk vehicle faces the selected direction, no: the occupied cab as before eu07/maszyna#535
    bool AISignalScope{ true }; // ai.signalscope: the AI keeps to the speed of a signal written as a statement as far as its aspect says, no: as to any other signal
    bool AIPowerlessAhead{ true }; // ai.powerlessahead: the AI shuts off the current before a section run without power, no: once on it
    bool AIBrakeSettingCw1{ true }; // ai.brakesetting.cw1: the AI wagon inspector sets the brakes (G/P/R/Mg) by the instruction Cw-1, no: as before eu07/maszyna#350
    // ui
    int PythonScreenUpdateRate{ 200 }; // delay between python-based screen updates, in milliseconds
    int iTextMode{ 0 }; // tryb pracy wyświetlacza tekstowego
    glm::vec4 UITextColor{ glm::vec4( 225.f / 255.f, 225.f / 255.f, 225.f / 255.f, 1.f ) }; // base color of UI text
    float UIBgOpacity{ 0.94f }; // opacity of ui windows
    std::string asLang{ "pl" }; // domyślny język - http://tools.ietf.org/html/bcp47
    // gfx
    glm::ivec2 window_size; // main window size in platform-specific virtual pixels
    glm::ivec2 cursor_pos; // cursor position in platform-specific virtual pixels
    glm::ivec2 fb_size; // main window framebuffer size
	float ShakingMultiplierBF {1.f}; // mnożnik bujania kamera przod/tyl
	float ShakingMultiplierRL {1.f}; // mnożnik bujania kamera lewo/prawo
	float ShakingMultiplierUD {1.f}; // mnożnik bujania kamera gora/dol
    float fDistanceFactor{ 1.f }; // baza do przeliczania odległości dla LoD
    float targetfps{ 0.0f };
    bool bFullScreen{ false };
    bool VSync{ false };
    bool bWireFrame{ false };
    float BaseDrawRange{ 2500.f };
    int DynamicLightCount{ 7 };
    bool ScaleSpecularValues{ true };
    std::string GfxRenderer{ "default" };
	bool applicationQuitOrder{false};
	// the flashlight of the player is on: a cone of light from the camera where it looks (gfx::local_lights), switched with
	// flashlighttoggle (Ctrl+Shift+F). off at the start, not kept between the runs
	bool flashlight{false};
    struct shadowtune_t {
        unsigned int map_size{ 2048 };
        float range{ 250.f };
    };
    shadowtune_t shadowtune;
    struct reflectiontune_t {
        // how often the environment map (the sky and the clouds around the camera, the reflection of what the screen space
        // reflections and the ray tracing don't find) is drawn anew
        double update_interval{ 300.0 };
        // what the ray traced reflections of the vulkan renderer hold (gfx.raytracing): 0: sections, 1: +static models, 2: +vehicles
        int fidelity{ 2 };
        float range_instances{ 750.f };
        float range_vehicles{ 250.f };
    };
    reflectiontune_t reflectiontune;
    float AnisotropicFiltering{ 8.f }; // requested level of anisotropic filtering. TODO: move it to renderer object
    float FieldOfView{ 45.f }; // vertical field of view for the camera. TODO: move it to the renderer
    bool EditorOrtho{ false };
    float EditorOrthoExtent{ 150.f };
    int EditorOrthoTracks{ 0 }; // the railway in the top view of the editor: 0 whole, 1 without the ballast, 2 the rails alone
    // the free camera of the editor: its speed set in the View menu, the Ctrl multiplier of it, and in the top view whether it goes as far
    // as the view reaches, so the map moves across the screen as fast zoomed in as out
    bool EditorCameraOn{ false }; // the editor is on: its camera goes by the settings below
    double EditorCameraSpeed{ 1.0 };
    double EditorCameraFast{ 30.0 };
    bool EditorCameraZoomed{ false };
    GLint iMaxTextureSize{ 4096 }; // maksymalny rozmiar tekstury
    GLint iMaxCabTextureSize{ 4096 }; // largest allowed texture in vehicle cab
    int iMultisampling{ 2 }; // tryb antyaliasingu: 0=brak,1=2px,2=4px,3=8px,4=16px
    // gfx.antialiasing: off, msaax2/x4/x8 (the samples go to iMultisampling), taa (one sample, with the history of the last frames;
    // iMultisampling 0) or dlss (nvidia dlss of the vulkan renderer, one sample: the image of gfx.buffer.percent upscaled to the
    // window; dlaa is dlss at the full size of the window). the old key multisampling sets msaa or off. read at the start; where dlss
    // can't be had at the start (the opengl renderers, no nvidia rtx, a build without WITH_DLSS) the renderer takes taa instead, a
    // failure of dlss later leaves the scene stretched to the window without anti-aliasing. metalfx is the same with apple's metalfx
    // temporal scaler, on macOS only (elsewhere the key is ignored with a line in the log). fsr is the same with amd fsr 3.1, on any
    // gpu (fsraa at the full size of the window), in a build with WITH_FSR
    enum class antialiasing_mode { off, msaa, taa, dlss, metalfx, fsr };
    antialiasing_mode gfx_antialiasing{ antialiasing_mode::msaa };
    // the temporal anti-aliasing is on: asked for, and the post-processing which does it is there
    bool gfx_taa() const { return ( gfx_antialiasing == antialiasing_mode::taa ) && ( false == gfx_skippipeline ); }
    // dlss is on: asked for, with the post-processing (the renderer sets gfx_antialiasing to taa where it can't have it)
    bool gfx_dlss() const { return ( gfx_antialiasing == antialiasing_mode::dlss ) && ( false == gfx_skippipeline ); }
    // metalfx is on, the same way
    bool GfxMetalfx() const { return ( gfx_antialiasing == antialiasing_mode::metalfx ) && ( false == gfx_skippipeline ); }
    // fsr is on, the same way
    bool GfxFsr() const { return ( gfx_antialiasing == antialiasing_mode::fsr ) && ( false == gfx_skippipeline ); }
    // gfx.buffer.percent: the size of the image the scene of the main window is drawn to, as a part of the size of the window
    // (0.5: half its width and half its height). dlss, metalfx and fsr upscale it to the window, the other modes stretch it. read at
    // the start
    float gfx_buffer_scale{ 1.f };
    // gfx.antialiasing dlaa: dlss at the full size of the window whatever gfx.buffer.percent says
    bool gfx_dlss_native{ false };
    // gfx.antialiasing fsraa: fsr at the full size of the window (its native anti-aliasing) whatever gfx.buffer.percent says
    bool gfxFsrNative{ false };
    // gfx.dlss.preset: default, j, k, l or m, the value of NVSDK_NGX_DLSS_Hint_Render_Preset (0, 10, 11, 12, 13)
    int gfx_dlss_preset{ 0 };
    // gfx.dlss.autoexposure: dlss works the exposure out itself instead of taking the one of the tonemapping
    bool gfx_dlss_autoexposure{ false };
    // gfx.dlss.lodbias: added to the bias of the mipmaps of the textures of the scene dlss is given (log2(render / window) - 1)
    float gfx_dlss_lodbias{ 0.f };
    // gfx.dlss.developer: the development library of dlss (ngx_dev/ next to the program) with its indicator and debug keys
    bool gfx_dlss_developer{ false };
    // gfx.framegeneration off, x2, x3, x4: the frames shown for each frame drawn (dlss frame generation of the vulkan renderer, with
    // gfx.antialiasing dlss or dlaa; x3 and x4 where the gpu has multi frame generation, else x2). 1: off. read at the start
    int gfx_framegeneration{ 1 };
    // gfx.reflex off, on, boost: nvidia reflex of the vulkan renderer (VK_NV_low_latency2), the frame begun as late as the gpu
    // allows; on at least with the frame generation. read at the start
    int gfx_reflex{ 0 };
    float SplineFidelity{ 1.f }; // determines segment size during conversion of splines to geometry
    float SleeperDistance{ 250.f }; // max distance (in meters) at which per-track sleeper models are still drawn; 0 disables sleeper rendering entirely
    std::string Sleepers3D; // model of the sleepers and switch timbers laid where the simulator makes the ballast; empty: none
    std::string Sleepers3DPlain { "quark/podklad1" }; // model of the sleepers of a track running alone, those of Sleepers3D being the timbers of switches and crossings; empty: the timbers there too
    std::string Sleepers3DPlainSkin { "quark/podklad_betonowy1" };
    bool Sleepers3DBed { true }; // whether the ballast is laid under the tracks with 3D sleepers
    float Sleepers3DPlainSeat { 0.24f }; // how high the rails sit on the plain sleeper above the origin of its model; below 0: on its top
    bool Smoke{ true }; // toggles smoke simulation and visualization
    float SmokeFidelity{ 1.f }; // determines amount of generated smoke particles
    bool ResourceSweep{ true }; // gfx resource garbage collection
    bool ResourceMove{ false }; // gfx resources are moved between cpu and gpu side instead of sending a copy
    bool gfx_texture_streaming{ false }; // data of dds textures is read by worker threads, the rest of the loading doesn't wait for it
    // whether eu07.ini sets gfx.textures.streaming; when it doesn't, the textures are streamed with the vulkan renderer only
    bool gfx_texture_streaming_set{ false };
    float gfx_texture_releasedistance{ 0.f }; // gl textures of vehicles farther than this many draw ranges are released. 0 = off
    bool compress_tex{ true }; // all textures are compressed on gpu side
    std::string asSky{ "1" };
    float fFpsAverage{ 0.f }; // oczekiwana wartosć FPS
    float fFpsDeviation{ 5.f }; // odchylenie standardowe FPS
    // audio
    bool bSoundEnabled{ true };
    float AudioVolume{ 1.f };
    float DefaultRadioVolume{ 0.75f };
    float VehicleVolume{ 1.0f };
    float EnvironmentPositionalVolume{ 1.0f };
    float EnvironmentAmbientVolume{ 1.0f };
    bool RailSinging{ true }; // sound.railsinging: the rail by the listener hisses with the trains coming along it
    int audio_max_sources = 30;
    std::string AudioRenderer;
    bool AudioAsyncLoad{ true }; // sound files are decoded by worker threads; no decodes them on the thread which loads the scenery
    bool modelsAsyncLoad{ true }; // the text models a scenery names are parsed ahead by worker threads; no parses each as the load comes to it
    // broadcast radio receiver
    bool fmradio_enabled{ true }; // allows cab radio receivers to play internet radio streams
    bool fmradio_cleansound{ false }; // disables simulation of the receiver speaker
    std::string fmradio_stations{ "fmradio.txt" }; // list of stations available to the receivers
    // OpenAL Soft device and mixing options; the defaults leave the choice to the library, as before they existed
    std::string AudioOutputMode{ "auto" }; // sound.outputmode: auto, mono, stereo, stereo-basic, uhj, headphones, quad, 5.1, 6.1, 7.1
    std::string AudioHrtf{ "auto" }; // sound.hrtf: auto, on, off
    std::string AudioHrtfProfile; // sound.hrtf.profile: name of the HRTF data set, empty for the library's choice
    std::string AudioResampler; // sound.resampler: name of the resampler, empty for the library's default
    std::string AudioLimiter{ "auto" }; // sound.limiter: auto, on, off
    int AudioFrequency{ 0 }; // sound.frequency: mixing rate in Hz, 0 for the device's
    float AudioDoppler{ 0.25f }; // sound.doppler: strength of the Doppler effect
    bool AudioLowpass{ false }; // sound.efx.lowpass: soundproofing also muffles the high frequencies
    float AudioAirAbsorption{ 0.f }; // sound.efx.airabsorption: 0-10, high frequencies fade with distance
    // input
    float fMouseXScale{ 1.5f };
    float fMouseYScale{ 0.2f };
    int iFeedbackMode{ 1 }; // tryb pracy informacji zwrotnej
    int iFeedbackPort{ 0 }; // dodatkowy adres dla informacji zwrotnych
    int remoteTimetablePort{ 7424 }; // port of the timetable served to phones and tablets ("Phone / tablet" window); taken ones are skipped upwards
    bool InputGamepad{ true }; // whether gamepad support is enabled
    bool InputMouse{ true }; // whether control pick mode can be activated
    bool ConsistViews{ true }; // whether [Shift]+[F4] goes on to the orbit, shunting, coupling and trackside views of the train (eu07/maszyna#551)
    double fBrakeStep { 1.0 }; // krok zmiany hamulca innych niż FV4a dla klawiszy [Num3] i [Num9]
    double brake_speed { 3.0 }; // prędkość przesuwu hamulca dla FV4a
    // parametry kalibracyjne wejść z pulpitu
    std::array<std::array<double, 6>, 6> fCalibrateIn {};
    // parametry kalibracyjne wyjść dla pulpitu
    std::array<std::array<double, 6>, 7> fCalibrateOut { {
        { 0, 1, 0, 0, 0, 0 },
        { 0, 1, 0, 0, 0, 0 },
        { 0, 1, 0, 0, 0, 0 },
        { 0, 1, 0, 0, 0, 0 },
        { 0, 1, 0, 0, 0, 0 },
        { 0, 1, 0, 0, 0, 0 },
        { 0, 1, 0, 0, 0, 0 } } };
    // wartości maksymalne wyjść dla pulpitu
    std::array<double, 7> fCalibrateOutMax {};
    int iCalibrateOutDebugInfo{ -1 }; // numer wyjścia kalibrowanego dla którego wyświetlać informacje podczas kalibracji
    std::array<int, 7> iPoKeysPWM { 0, 1, 2, 3, 4, 5, 6 }; // numery wejść dla PWM
#ifdef WITH_UART
    uart_config uart_conf;
    std::map<std::string, bool *, std::less<>> uartfeatures_map = {
        {"main", &uart_conf.mainenable},
        {"scnd", &uart_conf.scndenable},
        {"train", &uart_conf.trainenable},
        {"local", &uart_conf.localenable},
        {"radiovolume", &uart_conf.radiovolumeenable},
        {"radiochannel", &uart_conf.radiochannelenable},
        {"dynamicbrake", &uart_conf.dynamicenable},
    };
#endif
#ifdef WITH_HARDWARE_PROTOCOL_V2
    // hardware protocol v2; independent of the legacy uart link above, both may run at the same time
    hardware::config hardware_conf;
#endif
#ifdef WITH_ZMQ
    std::string zmq_address;
#endif
    // multiplayer
    int iMultiplayer{ 0 }; // blokada działania niektórych eventów na rzecz kominikacji
	bool bIsolatedTrainName{ false }; //wysyłanie zajęcia odcinka izolowanego z nazwą pociągu
    // other
    std::string AppName{ "MaSzyna" };
    std::string asVersion; // z opisem
	motiontelemetry::conf_t motiontelemetry_conf;
	std::string screenshot_dir;
	std::string snapshot_dir{"snapshots"}; // where the snapshotsave command writes the simulation snapshots
	int autosave_minutes{5}; // autosave: the game saves itself each that many minutes of play and when it's left, 0 for never
	bool loading_log = false;
	bool dds_upper_origin = false;
    bool captureonstart = true;
	bool render_cab = true;
	bool crash_damage = true;
	// the buckling of welded track in the heat (physics.trackbuckling in eu07.ini, see world/TrackBuckle.h): off, none; scenery, the
	// buckles the scenery enters and its trackbuckle events; automatic, also by the temperature of the rails at the weak places
	enum class track_buckling_mode { off, scenery, automatic };
	track_buckling_mode track_buckling = track_buckling_mode::scenery;
	// the physical model of the couplings (physics/couplerphysics.h): progressive buffers and draw gear with hysteresis,
	// the play of the coupling, its yield and breaking; the legacy model of physics::Vehicle::CouplerForce() without it.
	// it covers the player's train and the trains it closes in on (vehicle_table::update_coupler_physics()), or every
	// train with coupler_physics_all
	bool coupler_physics = false;
	bool coupler_physics_all = false;
	// a vehicle too fast in a curve (physics.derailment in eu07.ini): new, it overturns or its flange climbs the rail
	// by the criteria of physics/derailment.h held over 2 m, and slides on with the friction of the ballast; old, the
	// legacy draw of the lateral acceleration against the gauge to the height of the vehicle in every step, which stops
	// it; off, it stays on the rails at any speed; monitor, the legacy draw decides and the log tells where the criteria
	// would derail a vehicle (derailment monitor:, once for a vehicle on a track), for the run of a scenery as it was.
	// new is the default: the tracks whose speed limit allows more than a vehicle survives in their curve (144 of them
	// in 12 bundled sceneries) don't derail a train driven at the limit, physics.derailment.trustlimits below; on a curve
	// without a limit the AI keeps to the one the curve takes (TController::curveSpeedLimit())
	enum class derailment_model { off, old, physical, monitor };
	derailment_model derailment = derailment_model::physical;
	// physics.derailment.trustlimits, with new: on a track whose speed limit (and 10 % and 5 km/h over it) the curve and
	// the cant alone don't take, a defect of the scenery, nothing the curve, the cant and the couplings bring about
	// derails a vehicle under that speed; the track is told once in the log (derailment monitor: data:). what a buckle or
	// the damage or unevenness of the track bring about derails at any speed, and so does everything on a track whose
	// limit the curve takes, see derailment::limit_answers_for(). no: the criteria decide at any speed
	bool derailment_trust_limits = true;
	// physics.derailment.runthrough: the damage of a switch run through from its frog end (world/switchfork.h) acts with
	// new, or is told with monitor: the throws of the events are refused for the rest of the run, and a vehicle running
	// onto the switch from its points splits on its loose blades. no (the default, as existing sceneries trail through
	// switches set against the train in ordinary play): the run-through is still told in the log, kept, and given to
	// the scenery, but the switch is thrown and run over as before
	bool derailment_run_through_damage = false;
	// the collisions of rail vehicles past their buffers (physics.collisions in eu07.ini): new, the ends crush, a vehicle
	// may ride up onto the other one or be pushed off the track (physics/collision.h); old, the legacy rule of the safe
	// closing speed weighed by the masses; monitor, the legacy rule decides and the log tells what the crush would be
	// (collision monitor:, once for a hit). the road vehicles of the traffic keep the legacy rule with any, but with new and
	// physics.collisions.road (below)
	enum class collision_model { old, physical, monitor };
	collision_model collisions = collision_model::physical;
	// physics.collisions.flank: with physics.collisions new, the vehicles on the rails at a switch, short of its fouling point,
	// meet by their sides (vehicle/flankcontact.h); with monitor they pass through each other and the log tells of it (flank
	// collision monitor:); no: they pass through each other there, as before, untold
	bool collisions_flank = true;
	// physics.collisions.road: with physics.collisions new, the road vehicles meet the trains at the level crossings (and one
	// another at the junctions, with physics.collisions.road.junctions) by their bodies, and run into the one ahead on a lane
	// by the same model (vehicle/roadcontact.h);
	// with monitor they pass through each other and the log tells of it (road collision monitor:); no: they pass through each
	// other, and the one ahead on a lane is hit by the legacy rule, as before
	bool collisionsRoad = true;
	// physics.collisions.road.junctions: with physics.collisions.road, the road vehicles meet one another at the crossings of
	// roads too. no (the default, as the traffic of the sceneries doesn't give way at the junctions and would wreck there):
	// they pass through each other there, as before
	bool collisionsRoadJunctions = false;
	// physics.collisions.road.yield: with physics.collisions new and physics.collisions.road, the AI of a road vehicle waits short
	// of a level crossing while a rail vehicle is on it or comes within 30 s (vehicle/crossingyield.h). no: it drives on over the
	// crossing whatever comes, as before
	bool collisionsRoadYield = true;
	// the buffer stops at the free ends of rail tracks (physics.bufferstops in eu07.ini, physics/bufferstop.h), with
	// physics.collisions new: marked, the ends the scenery marks with the attribute bufferstop1 / bufferstop2 of the
	// track; auto, those and the ends with a model of a stop placed at them; off, none. any other end keeps the
	// derailment off the end of the track. marked is the default until the table of the models of the stops is
	// checked against the models
	enum class bufferstop_mode { off, marked, automatic };
	bufferstop_mode buffer_stops = bufferstop_mode::marked;
	// physics.trackcheck: the geometry of the rail tracks the criteria of derailment find suspicious, to the log once the
	// scenery loaded (trackcheck:, see world/TrackCheck.h), and at the first update the vehicles standing foul of a switch
	// (vehicle_table::log_foul_vehicles())
	bool track_check = false;
	// physics.parallelchecks: the checks of every vehicle the update of the vehicles makes, for the pairs at the switches and the
	// crossings, the derailments to tell and the buffer stops ahead, on the threads of performance.multithreading when the
	// vehicles are many (vehicle/dynamic/parallelchecks.h); the results are those of one thread
	bool physics_parallelchecks = false;
	bool control_coupling_engine_check = true; // no multiple-unit control between electric and diesel traction vehicles (eu07/maszyna#520)
	bool gui_defaultwindows = true;
	bool gui_showtranscripts = true;
    bool gui_trainingdefault = false;

	std::string extcam_cmd;
	std::string extcam_rec;
	glm::ivec2 extcam_res{800, 600};

	std::chrono::duration<float> minframetime {0.0f};
    std::string fullscreen_monitor;
    bool fullscreen_windowed{ false };

    bool python_enabled = true;
	bool python_mipmaps = true;
	bool python_displaywindows = false;
	bool python_threadedupload = true;
	bool python_vsync = true;
	bool python_sharectx = true;
	bool python_uploadmain = true;
	std::chrono::duration<float> python_minframetime {0.01f};
	bool luascreens_enabled{true}; // screens drawn by Lua scripts (luascreen:, luadestinationsign: in the .mmd)
	bool lua_fulllibraries{false}; // the scenery scripts (lua in the .scn) get all of LuaJIT's libraries (io, os, ffi, require...), not only the sandboxed ones
	bool wasm_enabled{true}; // screens drawn by WebAssembly modules (wasmscreen:, wasmdestinationsign: in the .mmd)
	int screens_cabframes{4}; // the script screens in the cab are refreshed every so many rendered frames
	int screens_externalframes{30}; // the script screens outside the cab (destination signs) are refreshed every so many rendered frames
	bool screens_gpupost{true}; // the post-processing of the script screens (image:led_post, image:resize) on the gpu, when the renderer can
	// screens.display: a lit script screen shows the very image of its script on the monitor, whatever light falls on it and whatever
	// the exposure and the tonemapping make of the scene (as with the legacy renderer); off, it is lit as any other surface
	bool screensDisplay{true};

    bool gfx_skiprendering = false;
    // the size of the image the scene of the main window is drawn to: -1 until the renderer works it out from the window and
    // gfx.buffer.percent (the old keys gfx.framebuffer.width and .height aren't taken any more)
    int gfx_framebuffer_width = -1;
    int gfx_framebuffer_height = -1;
    // the size of the image of the main window drawn from the window and gfx.buffer.percent (Scale: the part of the window, 0: that
    // of the settings), at least a pixel
    glm::ivec2 gfx_buffer_size( float Scale = 0.f ) const;
    bool gfx_shadowmap_enabled = true;
    bool gfx_envmap_enabled = true;
    bool gfx_lights_clustered = true; // headlights from the light lists of the clusters (no limit of lit headlights) or the first dynamiclights of them
    bool gfx_lights_clusterheatmap = false; // debug view of the light clusters
    // culling of the model instances of the main view (opengl 4.6): 0 on the cpu, 1 in a compute pass, which the instances are
    // drawn from with indirect draws, 2 on the cpu, which draws, and in a compute pass too, for the results to be compared
    int gfx_gpucull = 0;
    bool gfx_gpucull_occlusion = true; // with gfx_gpucull 1: instances hidden behind the depth drawn before them are left out
    bool gfx_gpucull_occlusion_instances = true; // with gfx_gpucull_occlusion: in two phases, so that instances hide one another too
    bool gfx_depthprepass = true; // with gfx_gpucull 1: the depth of the instances is drawn before their colour
    // with gfx_gpucull 1: the draws of the instances which follow one another with the same material and geometry bank are
    // made with one multi draw, their model blocks read from a storage buffer by the number of the draw
    bool gfx_gpucull_multidraw = true;
    // with gfx_gpucull 1 or 2: the instances of the cascades of the sun shadows and of the faces of the environment map are
    // culled in compute passes as well (drawn from their result, or compared), not only those of the main view
    bool gfx_gpucull_shadows = true;
    // with gfx_gpucull 1 or 2: the same for the maps of the headlights of vehicles and for the scenery parts of the maps of
    // scenery lamps, each map with a culling of its own
    bool gfx_gpucull_shadows_headlights = true;
    bool gfx_gpucull_shadows_lamps = true;
    // with gfx_gpucull 1 or 2: the sleepers of the tracks (sleepermodel) of the main view are culled with the instances as well,
    // and with 1 drawn from the result
    bool gfx_gpucull_sleepers = true;
    // with gfx_gpucull 1 or 2: the model instances drawn on their own (with lights, animations or skins of their own, which
    // keep them out of the instanced draws) are culled with the instances as well, each one a group of its own, in every pass
    // culled on the gpu, and with 1 drawn from the result. models with billboards stay on the cpu
    bool gfx_gpucull_models = true;
    // the scenery models with numbered lights (Light_On## / Light_Off##, the lights event) drawn with the instanced draws: the
    // state of the lights of each instance goes with its matrix, and the shaders hide the parts it doesn't show. no: each one
    // drawn on its own, as before
    bool gfx_instancedlights = false;
    // the skinned parts of EU07M models moved by a compute shader where the renderer can (the vulkan one), else on the cpu
    bool gfx_skinning_gpu = true;
    // TreeGenX (model/TreeGenXModels.cpp): the share of the leaves of a full tree the trees of the pool carry; the models made are
    // kept apart for each share
    float treegenx_share = 1.f;
    // treegenx.wind: the trees of TreeGenX sway in the wind of the simulation (tree_sway.glsl, opengl 4.6 and vulkan); off, they stand still
    bool treegenx_wind = true;
    // treegenx.translucency: the sun shines through the leaves of the trees of TreeGenX (mat_leaves.frag); off, they are drawn as
    // any textured model (mat_default)
    bool treegenx_translucency = false;
    // the time of the year the trees of TreeGenX are made for: auto (from the date the scenery starts at), spring, summer, autumn, winter
    std::string treegenx_season{"auto"};
    // treegenx.generate: the game makes the models of the trees a scenery asks for and doesn't find (models/treegenx/, with
    // their textures and their binary copies, whatever convertmodels says). no: it writes nothing there, the trees whose
    // models are there are drawn and the others left out; for a run which mustn't change the game data
    bool treegenx_generate = true;
    // treegenx.classic: the classic trees of the sceneries (tree.inc, treesmall.inc, treebig.inc) are drawn as trees of TreeGenX of
    // the species their texture shows (world/trees/treeclassic.h); off, they're the crossed quads they were. with treegenx.generate
    // no, a tree whose model isn't in models/treegenx/ is left out rather than drawn as its quads. the scenario's own binary terrain
    // file (.sbt) is neither read nor written while it's on
    bool treegenx_classic = false;
    // treegenx.classicmodels: the classic trees placed as model nodes (tree.t3d, tree_small.t3d with the texture of a tree) are drawn
    // as trees of TreeGenX too, apart from treegenx.classic as a scenery may have several times more of them. a scenery opened for
    // editing keeps their models, so that saving a changed one doesn't turn it into another tree
    bool treegenxClassicModels = false;
    // treegenx.shadowlod: the shadows of the trees of TreeGenX near by are cast by their second level of detail rather than the
    // nearest (trees::shadow_square_distance()): softer, of far fewer triangles. off, by the level the colour pass draws
    bool treegenx_shadowlod = false;
    // treegenx.lodfade: the trees of TreeGenX drawn instanced change their level of detail by a dithered crossfade before the bound
    // (trees::lod_fade()) rather than at once. off: they switch at the bound, as before
    bool treegenx_lodfade = false;
    // gfx.wind.gusts: the trees of TreeGenX and the grass sway in one field of gusts which the wind carries over the land
    // (world/windgust.h), a gust running through a field and the crowns beside it at once. off: each tree in gusts of its own and the
    // grass in waves of its own, as before
    bool gfxWindGusts = false;
    // treegenx.detail: the trees of TreeGenX near by in more detail: the leaves of the nearest level in the outline of their
    // species (trees::build_mesh()). their models are made in a folder of their own (trees::made_folder()); off: as before
    bool treegenxDetail = false;
    // the buckets of instances of a scene cell lying wholly beyond their range (the largest range of their instances and of
    // the submodels of their model) are left out of a pass before the culling, the gpu one included, which would leave out
    // each of their instances anyway
    bool gfx_gpucull_bucketrange = true;
    // the walks of the submodel trees which record the draws of the instances culled on the gpu are kept from frame to frame and
    // made again only when the model changes: the trees of animated models, ones lit by the luminance and the models drawn on their
    // own are walked every time
    bool gfx_gpucull_walkcache = true;
    // (opengl 4.6) the geometry of the banks without user data (models, scenery) is kept in a few large buffers shared by them, so
    // the multi draws can take the chunks of many models at once. read when a bank sets its buffers up (load time)
    bool gfx_geometry_shared = true;
    // (vulkan, opengl 4.6) the shapes of the scenery (the terrain and the triangles of the .scn) go to the card in the compact layout of the EU07M
    // models, 28 bytes a vertex instead of 48, with their vertices welded where they are the same in every bit (rendering/compactmesh.h).
    // read when a section makes its geometry
    bool gfx_geometry_compact = false;
    // the models of .e3d and .t3d get simplified levels of their meshes as they load (meshoptimizer, rendering/meshlevels.h), and are drawn
    // with the coarsest one which lies at most this many pixels from the full mesh. 0: none are made, the models are drawn as they are
    float gfx_models_simplify = 0.f;
    // with gfx.geometry.compact and world.binary the welded shapes of the sections are kept in the cache of the shapes of the scenario
    // (<scenario>.shapes.eu07 beside the logic cache, scene/shapeblocks.h) and read from it at the next start
    bool gfx_geometry_compact_cache = false;
    // (opengl 4.6) the depth of the whole opaque scene of the main view is drawn before its colour, the instances included
    bool gfx_depthprepass_scene = false;
    // (opengl 4.6) the depth pass of the scene (gfx_depthprepass_scene, or the one of the contact shadows) walks the scene for
    // the colour pass as well: its opaque draws are recorded once, their depth drawn from the record (with the contact shadows
    // alone only within their reach) and their colour too. false: the scene is walked twice, as before
    bool gfx_depthprepass_replay = true;
    // (opengl 4.6) grass of the heightmap terrain, grown where it's painted: drawn, how far from the camera (metres), and how
    // many blades of the density painted (1: all)
    bool gfx_grass = true;
    // (opengl 4.6, vulkan 1.4) the clumps of grass of the classic sceneries (crossed planes, grass.inc and the like) drawn as the
    // blades of the grass within its reach, the planes beyond it (scene/grassclumps.h). false: the planes all the way, as before
    bool gfx_grass_classic = false;
    // (opengl 4.6, vulkan 1.4) blades of grass on the ground of the classic sceneries, the nearly level scenery triangles of a
    // grass material within the reach of the blades, away from the tracks and roads (scene/grassground.h). false: the bare
    // ground textures, as before
    bool grassGround = false;
    // (opengl 4.6, vulkan 1.4) the heightmap terrain takes the colour of the grass painted on it where the blades fade out and
    // beyond them, so the patch of the blades around the camera doesn't show. false: the ground as it's painted, as before
    bool gfx_grass_far = false;
    // (opengl 4.6, vulkan 1.4) the blades of grass lit as blades: rounded across, the sun through them seen against it, a darker
    // root and the colour in patches a few metres across (grass_plant.glsl). false: lit as the ground under them, as before
    bool gfx_grass_light = false;
    // (opengl 4.6, vulkan 1.4) the blades of grass lit as the ground under them (gfx.grass.light off) are shaded by the sward, the
    // deeper down a blade and the lower the sun the more, their colour is brought down to what a leaf reflects and they have
    // no highlight (grass_plant.glsl). false: the colours of the kinds as they are, with the highlight, as before
    bool gfx_grass_shade = true;
    float gfx_grass_distance = 60.f;
    // (opengl 4.6) the grass thins out from gfx_grass_distance to here, where it ends
    float gfx_grass_fadedistance = 70.f;
    float gfx_grass_density = 1.f;
    // the reach of the crops (the kinds of grass with a reach of their own) is multiplied by this; 0: no crops are drawn, the grass is
    // drawn as it was before them
    float gfx_grass_crops = 1.f;
    // (opengl 4.6) the smoke is simulated and drawn on the gpu (opengl46_gpu_particles), lit by the sun, the sky and the lamps
    // when gfx_smoke_lighting; false: simulated on the cpu and drawn as before
    // sieć trakcyjna: iskrzenie pantografu (łuk, iskry) przy oblodzonym przewodzie, oderwaniu pod prądem i przejściu sekcji;
    // mnożnik częstości i liczby iskier
    bool CatenaryArcing { false };
    float CatenaryArcingScale { 1.f };
    bool gfx_smoke_gpu = true;
    bool gfx_smoke_lighting = true;
    // (opengl 4.6) the particles of the gpu fade where they near what is behind them, over this share of their size (smoke) or of
    // a few decimetres (rain, snow), instead of being cut by it; 0: cut, as before
    float gfx_particles_soft = 1.f;
    // (opengl 4.6) rain and snow as particles around the camera, lit like the smoke (opengl46_gpu_particles), at most this many of
    // them in the heaviest rain or snow; false: the textured cylinder, as before
    bool gfx_precipitation_gpu = true;
    // snow on the poles and the fittings of the catenary in winter (world/catenary_dust.h, dust.glsl: patches by the place in
    // the world, on the tops and the windward sides); false: none, as before
    bool gfx_catenary_snow = false;
    bool gfx_rail_joints = true; // the gaps and the fishplates of jointed track drawn (world/RailJoints.h), the wheels clattering over them
    // gfx.catenary.far_supports: the poles, gantries and beams of the catenary whose models have phases of detail change them twice as
    // far, and the last one is seen to 2000 m rather than 500 m. off by default: the existing sceneries look and run as they did
    bool gfx_catenary_far_supports = false;
    // gfx.precipitation.flakes: the falling snow of the gpu drawn as flakes (short, a crystal up close) rather than as the streaks
    // the rain is drawn with. off by default: the snowfall of the existing sceneries looks as it did
    bool gfx_precipitation_flakes = false;
    int gfx_precipitation_particles = 65536;
    // (opengl 4.6) the model block of every draw and the matrices of instances are written to persistently mapped buffers,
    // one for each of the last frames, instead of with glBufferSubData. read at the start
    bool gfx_bufferstreaming = true;
    bool gfx_postfx_motionblur_enabled = true;
    // the colour pass writes the velocities of the pixels: for the motion blur, the temporal anti-aliasing or dlss
    // the velocity target is there also without them: the windscreens (mat_rain_windscreen, mat_bugs_windscreen, mat_snow_windscreen)
    // send the post-processing their drops and haze through it (not without the pipeline: no post-processing there). the renderers
    // draw it and run the pass of the motion blur only in the frames which need it: with something moving and the motion blur on,
    // with the anti-aliasing which takes it, or with a glass of the kind in the view (windscreen_water::wants_glass_requests())
    bool gfx_motion_vectors() const { return ( false == gfx_skippipeline ) || gfx_postfx_motionblur_enabled; }
    float gfx_postfx_motionblur_shutter = 0.01f;
    GLenum gfx_postfx_motionblur_format = GL_RG16F;
    GLenum gfx_format_color = GL_RGB16F;
    GLenum gfx_format_depth = GL_DEPTH_COMPONENT32F;
    bool gfx_postfx_chromaticaberration_enabled = true;
    bool gfx_skippipeline = false;
    bool gfx_extraeffects = true;
    bool gfx_shadergamma = false;
    // (macos) yes: the main window drawn at the pixels of a retina screen; no: at its size in points, a quarter of the pixels,
    // which the system scales up to the screen. read at the start
    bool gfxRetina{ true };
    bool gfx_gldebug = false;
    // the shaders are loaded from the SPIR-V binaries of shaders/ogl46bin and shaders/vk14bin where there are up to date ones
    bool gfx_shader_binaries = true;
    // (vulkan) the gpu to run on: its index in the list of the log or a part of its name; empty: the best one
    std::string gfx_vulkan_device;
    // (vulkan) 0: no validation layer, 1: validation layer, 2: also gpu-assisted validation
    int gfx_vulkan_validation { 0 };
    // (vulkan) frames recorded while the gpu works on the earlier ones, 2 or 3
    int gfx_vulkan_framesinflight { 2 };
    // (vulkan) the command buffers of the frame recorded, submitted and presented by a thread of its own while the simulation goes on
    // with the next frame
    bool gfx_vulkan_renderthread { true };
    // threads recording the command buffers of the vulkan renderer; 0: the cores less two, 1: one thread records them all
    int gfx_threads { 0 };
    // (vulkan) the pipelines and the textures a draw needs first made by the background threads, the draw left out till then (the
    // cab waits for them); the pipelines of the last session made ahead at the start
    bool gfx_vulkan_asyncresources { true };
    // (vulkan) the cascades of the sun shadows and the shadow maps of the lamps and the headlights walked by threads of their own while
    // the main thread walks the colour pass
    bool gfx_vulkan_parallelpasses { true };
    // (vulkan) the submodel trees of the instances culled on the gpu walked by the threads of gfx.threads, model by model
    bool gfx_vulkan_parallelmodels { true };
    // (vulkan) the passes of the sky and the weather run on the compute queue, at the same time as the sun shadows, where the gpu has a
    // compute family of its own; off until a measurement on such a gpu shows what it gains
    bool gfx_vulkan_asynccompute { false };
    // (vulkan) the passes leave checkpoints where the gpu has them (VK_NV_device_diagnostic_checkpoints): the report of a lost device
    // in the log tells the pass the gpu got to
    bool gfx_vulkan_checkpoints { true };
    // a vr headset, through openxr: on for one run with the argument -vr
    bool vr = false;

    float gfx_distance_factor_max { 3.f };
    float gfx_shadow_angle_min { -0.2f };
    int gfx_shadow_rank_cutoff { 3 };
    // (opengl 4.6) the cascades of the sun shadows are fitted to the depth of the main view of a frame or two before (SDSM):
    // the distances they cover go from the nearest to the farthest pixel which isn't the sky, and the map of each covers only
    // the area of the pixels it takes. false: the fixed cascades of shadowtune
    bool gfx_shadow_sdsm { false };
    // with gfx_shadow_sdsm: how the distances between the nearest and the farthest pixel are split between the cascades,
    // 0: in equal lengths, 1: in equal ratios
    float gfx_shadow_sdsm_split { 0.9f };
    // the far cascades of the sun shadows (all but the nearest) are drawn every this many frames at least, taking turns, and
    // in between only when the map drawn last no longer holds the slice of the view of the cascade; 1: every cascade every frame
    int gfx_shadow_cascade_interval { 2 };
    // the models smaller than this many texels of the map of a cascade of the sun shadows (radius) cast no shadow in it; 0: all
    float gfx_shadow_smallcasters { 0.f };

    // sky light and exposure of the opengl 4.6 renderer. the switches can also be changed at run time in the debug window
    // "Sky and exposure"; the scales are multipliers of the calibrated defaults (1 = as calibrated)
    bool gfx_ambient_sh { true }; // the ambient light depends on where a surface faces: the sky above, the ground below
    float gfx_ambient_sh_strength { 1.f }; // 0 = uniform ambient light as before, 1 = full directional difference
    float gfx_ambient_groundalbedo { 0.1f }; // how much light the ground below the horizon gives back
    bool gfx_envmap_ggx { true }; // rough reflections from the environment map prefiltered with the GGX lobe
    bool gfx_atmosphere { true }; // sky, sun, ambient light and fog colour from the physical atmosphere (Hillaire 2020)
    float gfx_atmosphere_sky { 1.f }; // brightness of the drawn sky and of the fog
    float gfx_atmosphere_ambient { 1.f }; // brightness of the ambient light
    float gfx_atmosphere_sun { 1.f }; // brightness of the sunlight
    float gfx_atmosphere_haze { 1.f }; // amount of aerosols (mie scattering) on a clear day; grows with the overcast
    // the spectral atmosphere (gfx.atmosphere.spectral): the sky worked out at four wavelengths from the day through the twilight into
    // the night, the aerosols and the ozone by the place and the season, the blue of the far land, the light of a thick fog; off, the
    // sky and the fog are as they were
    bool gfx_atmosphere_spectral { false };
    // kind of the aerosols of the place, with the spectral atmosphere: auto (rural, polar beyond the polar circles), continental (clean), rural, urban, maritime,
    // desert, polar. they set the colour and the amount of the haze; the season changes their amount and the ozone
    std::string gfx_atmosphere_aerosol { "auto" };
    float gfx_atmosphere_altitude { 200.f }; // height of the scenery above the sea level, in metres
    bool gfx_postfx_autoexposure { true }; // the exposure follows the brightness of the image, within limits
    float gfx_postfx_autoexposure_key { 0.3f }; // average luminance of the image the exposure is set for
    float gfx_postfx_autoexposure_min { -1.f }; // lowest exposure correction, EV (darkening of bright images)
    float gfx_postfx_autoexposure_max { 0.5f }; // highest exposure correction, EV (brightening of dark images, tunnels)
    float gfx_postfx_autoexposure_max_cab { 2.f }; // the same seen from the cab by day: the eye takes to the light of the cab
    float gfx_postfx_autoexposure_speed_dark { 1.f }; // rate of adaptation to a darker image, 1/s
    float gfx_postfx_autoexposure_speed_bright { 3.f }; // rate of adaptation to a brighter image, 1/s
    float gfx_postfx_autoexposure_compensation { 0.f }; // fixed exposure correction, EV, applied with and without the adaptation
    bool gfx_postfx_bloom { true }; // glow around bright parts of the image
    float gfx_postfx_bloom_intensity { 0.04f }; // share of the blurred image in the result
    float gfx_postfx_bloom_threshold { 0.f }; // luminance below which nothing glows, 0 = everything contributes
    bool gfx_postfx_whitebalance { true }; // white balance of the camera, applied to the image before the tonemapping
    float gfx_postfx_whitebalance_temperature { 7500.f }; // colour temperature of the light taken as white, K; 6500 = none, more = warmer image
    float gfx_postfx_whitebalance_tint { 0.f }; // -1..1, shift off the daylight locus: + magenta image, - green image
    // screen space ambient occlusion of the opengl 4.6 renderer, applied to the image (debug window "Sky and exposure").
    // 0 off, 1 the older ssao, 2 ground truth ambient occlusion; when 0 at the start the targets are not made at all
    int gfx_postfx_ao { 2 };
    float gfx_postfx_ao_radius { 1.5f }; // reach of the occluders, metres
    float gfx_postfx_ao_strength { 1.f }; // power the occlusion is raised to, 1 = as computed, 0 = none
    float gfx_postfx_ao_bounce { 0.3f }; // albedo of the surfaces assumed for the light coming back after more bounces
    int gfx_postfx_ao_slices { 3 }; // directions searched around each pixel
    int gfx_postfx_ao_steps { 4 }; // samples on each side of a direction
    float gfx_postfx_ao_cab { 0.5f }; // share of the occlusion the cab and the low poly interiors take, 1 = all of it
    // with gfx_postfx_ao 2 (opengl 4.6 and vulkan): the occlusion is worked out from the depth of the scene drawn before its colour
    // (which it turns on, see gfx_depthprepass_scene) and darkens the ambient light and the reflection of the surroundings in the
    // shading, not the light of the sun and the lamps. false: it darkens the finished image, as before
    bool gfx_postfx_ao_lighting { true };
    // local lights of the opengl 4.6 renderer, besides the sun and the vehicle headlights (debug window "Light clusters").
    // they go through the light clusters, so they need gfx_lights_clustered
    bool gfx_lights_scenery { true }; // light points (freespot lights) of scenery models light their surroundings
    bool gfx_lights_vehicles { true }; // light points of vehicles and their lit compartments light their surroundings
    // the old lighting ahead of vehicles: the beam of their headlights (light_array, the projected texture of the beam), with its
    // shadows and its light in the fog. off: the vehicles light what is ahead of them only with the light points of their lamps
    bool gfx_lights_headlights { true };
    bool gfx_lights_cab { true }; // the lamp of the occupied cab is a point light instead of an addition to the ambient light
    float gfx_lights_freespot_intensity { 10.f }; // brightness of a light point of a model
    // a scenery model with light points is drawn however small it is in the view, so its lamps are seen from afar as far as the ranges
    // of their submodels reach. no: as before, a model smaller than 0.3% of the view is left out with its lamps
    bool gfx_lights_freespot_far { true };
    float gfx_lights_compartment_intensity { 1.f }; // brightness of the light of a lit vehicle compartment
    float gfx_lights_cab_intensity { 1.5f }; // brightness of the cab lamp
    float gfx_lights_cab_bounce { 0.3f }; // share of the former ambient light of the cab lamp kept, for the light which bounces around the cab
    // a light point of a scenery lamp shining downwards lights its surroundings also closer than its glare is seen from (the
    // minimal distance of its submodel, which many lamps have set for the glare seen from afar), so the lamp doesn't go out as the
    // camera comes near it. off: as before
    bool gfx_lights_points_near { false };
    // names of the smt_Stars submodels of scenery models (many street lamps have nothing else) whose glowing points light their
    // surroundings, each one downwards as the lamp of a street light, separated with |. other glowing points (lights of signals,
    // of chimneys, the stars of the sky) only glow. empty (as before): none. the lamps of many models are named "lamp"
    std::string gfx_lights_stars {};
    // the half angle of the cone of the light of a light point of a scenery lamp shining downwards is at least this, degrees.
    // 0: the cone of its glare, which many lamps have narrow. lights shining sideways (signals) keep their cones
    float gfx_lights_freespot_mincone { 0.f };
    // the brightness of the light the lamps of the scenery shining downwards (and their glowing points, gfx_lights_stars) light
    // their surroundings with is multiplied by this. lights shining sideways (signals) keep theirs
    float gfx_lights_lamps_gain { 1.f };
    // the lamps of the scenery are gathered from this far from the camera when it's above gfx_lights_range, metres, so the lit
    // stations are seen from afar; the vehicles keep gfx_lights_range. 0: from gfx_lights_range
    float gfx_lights_lamps_range { 0.f };
    // textures of the planes models fake the light of their lamps with (pools of light on the ground, glows), separated with |:
    // they aren't drawn while the light points of scenery models light their surroundings. empty: they're drawn
    std::string gfx_lights_hideglow;
    // the probe of the occupied cab (opengl 4.6 and vulkan, gfx::cab_probe): cube maps of the cab lit by its lamp (and what glows in
    // it) and of its albedo, drawn every few frames: the light of the lamp bounces around the cab from it (in place of
    // gfx_lights_cab_bounce) and the cab reflects itself in its glasses and glossy parts. 0 off, 1 low, 2 medium, 3 high (faces of
    // 64, 128, 256 pixels); the frames between its updates, the share of the reflected light which lights the cab again, and
    // whether the cab reflects itself (where the screen space reflections don't find it) instead of the sky
    int gfx_cabprobe { 2 };
    int gfx_cabprobe_interval { 4 };
    float gfx_cabprobe_bounce { 1.f };
    bool gfx_cabprobe_reflections { true };
    // the probe of the cab is lit by the sun (the moon) coming in through the windows too, so the light which bounces around the cab
    // is the light of the sun where it falls in it; the scale of that light, 0 for none
    float gfx_cabprobe_sun { 1.f };
    // the light of the sun coming in through the windows of the low poly interiors of the vehicles and of the cab without its probe,
    // bounced around them, as a share of the light of the sun on a surface facing it; 0 for none
    float gfx_interior_bounce { 0.1f };
    // the water of the scenery (the materials of the water shader, opengl 4.6 and vulkan, water_surface.glsl in shaders/ogl46 and
    // shaders/vk14): rippled by layers of its normal map, reflecting the scene and the sky with the fresnel of water, seen through as deep as it is and fading
    // out at the shore. off: the water drawn as before
    bool gfx_water_realistic { false };
    // the fog over the water of the scenery (water_fog): the map of the water around the camera is kept for the renderers
    // (gfx::water_surroundings), which don't draw the fog yet; no: no map
    bool gfx_water_fog { false };
    // the occlusion of the sky and of the sun by the scenery around the camera (opengl 4.6 and vulkan, gfx::sky_occlusion, the track T):
    // tunnels, the ground under bridges and roofs, cuttings and the foot of slopes are dark by their geometry, worked out in the
    // background from the scenery seen from above. 0 off (nothing is occluded), 1 low (256 m around the camera, texels of 1 m),
    // 2 medium (512 m, 1 m), 3 high (512 m, 0.5 m, searched farther); whether the sun (the moon) is held back too, and the light of
    // the volumetric fog
    int gfx_skyvisibility { 2 };
    // gfx.shading: how much of the costly shading is drawn at most, for weak graphics cards. full: what the keys of the effects say.
    // medium: nothing which needs the depth of the scene drawn before its colour (no reflections of the scene nor contact shadows, the
    // ambient occlusion put on the finished image), the other effects at their low quality, msaa of 2 samples and shorter shadows of the
    // sun. low: also no ambient occlusion, volumetric clouds and fog, probe of the cab, shadows of the lamps nor msaa, smaller maps of
    // the shadows of the sun and a shorter range of the scenery. simple: also the light of the surfaces worked out in a shorter way, no
    // motion blur, and these two shorter still. it only takes away: an effect set lower than the level has it stays so. read at the start, the shaders leave out
    // the code of what is off
    enum class ShadingLevel { full, medium, low, simple };
    ShadingLevel gfxShading { ShadingLevel::full };
    // the effects brought down to the level: once eu07.ini and the command line are read, and after the config block of a scenery
    void LimitToShading();
    // the level of the value of gfx.shading, and the value of a level
    static ShadingLevel ShadingLevelOf(std::string_view Value);
    static std::string NameOf(ShadingLevel Level);
    // what the shaders of the scene have the code of: the effects read from the depth and the image of the scene, the occlusion of
    // the sky, and the shadow maps of the lamps with the probe of the cab
    bool ShadesScreenEffects() const { return gfxShading == ShadingLevel::full; }
    bool ShadesSkyOcclusion() const { return ( gfxShading == ShadingLevel::full ) || ( gfx_skyvisibility > 0 ); }
    bool ShadesLampDetail() const { return gfxShading < ShadingLevel::low; }
    // whether the shaders of the scene work the light of the surfaces out in the shorter way
    bool ShadesSimply() const { return gfxShading == ShadingLevel::simple; }
    // the snow lying on the scenery (environment/snowcover.h): 0 none, 1 on the surfaces only, 2 with the drifts as a surface of their own
    // over the ground around the camera, worked out from the maps of gfx_skyvisibility (none without them); in the opengl 4.6 and the vulkan renderers.
    // none by default: the existing sceneries look as they did until the player turns it on
    int gfx_snow { 0 };
    // gfx.wetsurfaces: the surfaces in the open darker and glossier where wet, glassy where iced, as the weather leaves the rails
    // (environment/railsurface.h); in the opengl 4.6 and the vulkan renderers. off by default, as gfx_snow
    bool gfx_wetsurfaces { false };
    // gfx.snow.wake: the cloud of snow the vehicles throw up going through the loose snow on the tracks (vehicle/snowwake.h); only
    // with gfx.snow and physics.snow on. 0 (no): none; 1 (medium): the haze of the snow in the fog of the main view on a coarser
    // map and a few particles under the vehicles next to the camera; 2 (max): the haze on a finer map, more particles, further
    int gfx_snow_wake { 1 };
    bool gfx_skyvisibility_sun { true };
    bool gfx_skyvisibility_fog { true };
    // the occlusion only around the tracks with the tunnel flag (the geometry there makes the tunnel dark, the portals, the passage at
    // them); elsewhere the scenery is lit as in the open. off: everywhere
    bool gfx_skyvisibility_tunnels { true };
    // the environment flags of the tracks (tunnel, canyon) darken the tracks and the vehicles on them, as before the track T. off: the
    // renderers leave them alone and the light comes from the geometry (gfx_skyvisibility); the flags stay in the scenery files for
    // the sound and the driver
    bool gfx_tunnelflags { false };
    // the glare of a light point follows how much of its point is seen over time (gfx::glare_fade(): up in 0.12 s, down in 0.6 s)
    // instead of being drawn by what the last occlusion query saw at once, so that a flake of snow or a drop of rain going past
    // the point doesn't blink the glare of a signal. no: the glare as it was, by the last query alone
    bool gfx_lights_glare_fade { true };
    float gfx_lights_range { 300.f }; // distance from the camera the lights of models and vehicles are taken from, metres
    // moths flying about the lit lamps of the scenery (rendering/common/moths.cpp, moths.vert): a swarm of ten worked out by the renderers
    // (their flight and the beats of their wings, the pictures of the atlas fx/butterflies) at a part of the lamps shining downwards,
    // picked by their places, in the warm months, within the range of the camera
    bool moths { true };
    float moths_share { 0.4f }; // part of the lamps with a swarm, 0-1
    float moths_range { 80.f }; // distance from the camera the swarms are shown at, metres
    float moths_temperature { 8.f }; // the lowest temperature of the air moths fly at, degrees Celsius
    // butterflies and flies over the grass (rendering/common/fieldinsects.cpp, insects.vert): the grass of the terrain (heightmap and
    // classic) and the models of grass and reed of the scenery, flies also over water; on warm days of the year without the winter,
    // in dry weather, near the camera; the butterflies from the atlas fx/butterflies
    bool insects { true };
    float insectsDensity { 1.f }; // how many of them, 1: as many as usual, 0-3
    float insectsRange { 100.f }; // distance from the camera they are drawn to, metres
    // deer at the tracks (world/deer.cpp): put on the path ahead of the train of the player, grazing, they run away from the horn
    // or the train coming close
    bool deer { true };
    float deer_interval { 5000.0f }; // metres the train covers between the deer, 0 none
    float deer_distance { 2000.0f }; // metres ahead of the train a deer is put at
    float deer_chance { 0.3f }; // of a deer at each interval, 0-1
    float deer_hornrange { 600.0f }; // the horn sends away the deer within this many metres
    float deer_reactiontime { 3.5f }; // a deer runs away from the train this many seconds of its speed away, seconds
    float deer_reactiondistance { 20.0f }; // and from a slow or a standing train come this close, metres
    // sparrows at the tracks (world/sparrows.cpp): flocks flushed off the wires of the catenary ahead by the horn, flying across the
    // track ahead of the train, in the daytime and not in a heavy rain
    bool sparrows { true };
    float sparrows_flushchance { 0.35f }; // of a flock off the wires ahead at each sounding of the horn, 0-1
    float sparrows_crossinterval { 3000.0f }; // metres the train covers between the flocks across the track, 0 none
    float sparrows_crosschance { 0.3f }; // of a flock across the track at each interval, 0-1
    // ravens flying across the sky in the daytime (world/ravens.cpp)
    bool ravens { true };
    float ravens_maxflocks { 4.0f }; // flocks in the sky at once at most, 1-10
    float ravens_flocksize { 12.0f }; // ravens in a flock at most, 2-20
    float ravens_interval { 20.0f }; // seconds between the flocks at most, 5-600
    // shadows of the lamps (cube shadow maps), 0 none, 1 low, 2 medium, 3 high; see opengl46_local_shadows. for now the lamp of the
    // occupied cab, its shadows cast by the cab
    int gfx_lights_shadows { 2 };
    // with gfx_lights_shadows above 0: how many lights of the occupied cab (its lamps, the lights of its desk) at most have shadows
    // cast by the cab, the brightest ones (0-16); the others take the shadows of the map of the closest light with one
    int gfx_lights_shadows_cab { 8 };
    // shadows of the lamps of scenery models (cube maps of the scenery around them, kept; vehicles added as they pass), with
    // gfx_lights_shadows above 0: how many lamps at once, the size of a face of their maps, the distance from the camera within
    // which lamps get shadows and within which vehicles (and the cab) cast them
    int gfx_lights_shadows_lamps { 8 };
    int gfx_lights_shadows_lamps_size { 512 };
    float gfx_lights_shadows_lamps_range { 100.f };
    float gfx_lights_shadows_vehicles_range { 50.f };
    // shadows of the headlights of vehicles (a map drawn with the projector of the beam), with gfx_lights_shadows above 0: for how
    // many sets of headlights at once (the most important ones, 0-4), and the distance ahead of the vehicle within which things
    // cast them, metres
    int gfx_lights_shadows_headlights { 2 };
    float gfx_lights_shadows_headlights_range { 250.f };
    // (opengl 4.6) contact shadows: short rays through the depth of the scene drawn before its colour (which they turn on, see
    // gfx_depthprepass_scene) towards the sun and the nearest lamps. 0 none, 1 low (the sun), 2 medium (and 2 lamps), 3 high
    // (and 4 lamps, more steps); the length of the rays and the distance from the camera within which they are traced, metres
    int gfx_contactshadows { 0 };
    float gfx_contactshadows_length { 0.5f };
    float gfx_contactshadows_range { 50.f };
    // screen space reflections of the opengl 4.6 and vulkan renderers, in place of the scenery in the environment map: the
    // reflection of a surface traced through the depth of the scene drawn before its colour (which they turn on, see
    // gfx_depthprepass_scene) and taken from the image of the last frame; where the screen doesn't hold it, the environment map
    // (the sky) or the ray tracing. 0 none, 1 low, 2 medium, 3 high (steps of the rays); the longest ray, metres, and the
    // roughest surface they're traced for (perceptual roughness, rougher ones reflect the environment map)
    int gfx_ssr { 2 };
    float gfx_ssr_range { 1000.f };
    float gfx_ssr_roughness { 0.6f };
    // (vulkan) ray traced reflections where the screen space ones find nothing, on a gpu with ray queries: the scenery within
    // the range, metres, as gfx.reflections.fidelity says. taken at the start
    bool gfx_raytracing { false };
    float gfx_raytracing_range { 500.f };
    // weather of the opengl 4.6 renderer (debug window "Weather"); the weather itself comes from the scenery, see
    // environment/weather.h. fog: 1 volumetric (a volume over the view with the shafts of the sun, the shadows of the clouds and
    // the light of lamps and headlights, worked out along the ray past it), 0 analytic (the same fog along the ray only, the way
    // the old one was drawn); the quality of the volume 1-4 (low, medium, high, ultra), its depth (metres), the brightness of the
    // lamps in it (0: none), whether the sun and the headlights cast their shadows into it, blending over frames and the share of
    // a new frame in the blend (lower: smoother, but the light of moving lamps lags more behind them)
    int gfx_fog { 1 };
    int gfx_fog_quality { 2 };
    float gfx_fog_range { 1500.f };
    float gfx_fog_lights { 1.f };
    bool gfx_fog_shadows { true };
    bool gfx_fog_temporal { true };
    float gfx_fog_temporal_share { 0.2f };
    // volumetric clouds, 0 none, 1-4 the quality (low, medium, high, ultra); the farthest they are drawn (metres); the shadows
    // they cast (a map around the camera: its size in texels and in metres)
    int gfx_clouds { 2 };
    float gfx_clouds_distance { 40000.f };
    bool gfx_clouds_shadows { true };
    int gfx_clouds_shadows_size { 512 };
    float gfx_clouds_shadows_range { 16000.f };
    // the clouds and the cells of the fog volume the scenery hid in the last frame aren't worked out anew (the vulkan renderer)
    bool gfx_weather_occlusion { true };
    // a quarter of the pixels of the clouds of the main view is marched a frame, the image made of the last ones
    bool gfx_clouds_interleave { true };
    // stars from the catalogue, and their brightness
    bool gfx_stars { true };
    float gfx_stars_brightness { 1.f };
    // brightness of the sun disc against the radiance its sunlight gives it (1: physical, held within the range of the image),
    // and of the moon disc
    float gfx_sun_disc { 1.f };
    float gfx_moon_disc { 1.f };
    // how much the moon lights the scenery at night (its direct light, the night light that comes with it and the moonlit sky)
    float gfx_moonlight { 1.f };

    float ui_fontsize = 13.0f;
    float ui_scale = 1.0f;
    bool ui_timetable_dark = true; // the card of a timetable (a json one) is light print on dark paper, not black on white
    bool ui_viewports = true; // panels of the ui can be dragged out of the simulator window, into windows of their own

	float map_highlight_distance = 3000.0f;

	std::string exec_on_exit;
    std::string prepend_scn;

	std::vector<extraviewport_config> extra_viewports;

	struct pythonviewport_config {
		std::string surface;

		std::string monitor;
		glm::ivec2 size;

		glm::vec2 offset;
		glm::vec2 scale;
	};
	std::vector<pythonviewport_config> python_viewports;

    struct headtrack_config {
        std::string joy;

        bool magic_window = false;

        glm::ivec3 move_axes;
        glm::vec3 move_mul;

        glm::ivec3 rot_axes;
        glm::vec3 rot_mul;
    };
    headtrack_config headtrack_conf;

    glm::vec3 viewport_move;
    glm::mat3 viewport_rotate;

    bool map_manualswitchcontrol = false;;

	std::vector<std::pair<std::string, std::string>> network_servers;
	std::optional<std::pair<std::string, std::string>> network_client;
	// a network session: this machine serves the simulation (network.server) or follows one (network.client)
	bool network_session() const
	{
		return (false == network_servers.empty()) || network_client.has_value();
	}
	float desync = 0.0f;

	std::unordered_map<int, std::string> trainset_overrides;

    float m_skysaturationcorrection{ 1.65f };
    float m_skyhuecorrection{ 0.5f };

	// methods
	void LoadIniFile( std::string const &asFileName );
	void FinalizeConfig();
	// the keys of eu07.ini. Source: where they come from, eu07.ini or a config block of a scenery, which doesn't change
	// the settings only eu07.ini sets (utilities/inionlysettings.h)
	void ConfigParse(cParser &parser, config_source Source = config_source::ini);
	// the settings of a config block of a scenery from its record, each key read from the words after it as ConfigParse() reads it
	void ConfigParseScenery(std::span<config_setting const> Settings);
	// the key read from the words of the parser after it, by the parser of its group; false for a key none reads
	bool ConfigParseKey(cParser &Parser, std::string const &Token);
	bool ConfigParseGeneral(cParser& Parser, std::string_view token);
	bool ConfigParseAudio(cParser& Parser, std::string_view token);
	bool ConfigParseAudioDevice(cParser& Parser, std::string_view token);
	bool ConfigParseGraphics(cParser& Parser, std::string_view token);
	bool ConfigParseInput(cParser& Parser, std::string_view token);
	bool ConfigParseSimulation(cParser& Parser, std::string_view token);
	bool ConfigParseUI(cParser& Parser, std::string_view token);
	bool ConfigParsePython(cParser& Parser, std::string_view token);
	bool ConfigParseScriptScreens(cParser& Parser, std::string_view token);
	bool ConfigParseNetwork(cParser& Parser, std::string_view token);
	bool ConfigParseHardware(cParser& Parser, std::string_view token);
	bool ConfigParseDebug(cParser& Parser, std::string_view token);
	bool ConfigParseTest(cParser& Parser, std::string_view Token);
	bool ConfigParse_gfx( cParser &parser, std::string_view const Token );
	// sky light and exposure switches of the opengl 4.6 renderer (gfx.ambient.*, gfx.envmap.ggx, gfx.atmosphere*, gfx.postfx.autoexposure*, gfx.postfx.bloom*, gfx.postfx.whitebalance*, gfx.postfx.ao*)
	bool ConfigParse_gfx_sky( cParser &parser, std::string_view const Token );
	bool ConfigParse_gfx_lamps( cParser &parser, std::string_view const Token );
	bool ConfigParse_ravens( cParser &parser, std::string_view const Token );
	bool ConfigParse_sparrows( cParser &parser, std::string_view const Token );
    // sends basic content of the class in legacy (text) format to provided stream
    void
        export_as_text( std::ostream &Output ) const;
    template <typename Type_>
    void
        export_as_text( std::ostream &Output, std::string_view const Key, Type_ const &Value ) const;
};

template <typename Type_>
void
global_settings::export_as_text( std::ostream &Output, std::string_view const Key, Type_ const &Value ) const {

    Output << Key << " " << Value << "\n";
}

template <>
void
global_settings::export_as_text( std::ostream &Output, std::string_view const Key, std::string const &Value ) const;

template <>
void
global_settings::export_as_text( std::ostream &Output, std::string_view const Key, bool const &Value ) const;

// the models of physics.collisions by their names in eu07.ini: new (the default, also for a name it doesn't know), old,
// monitor
inline global_settings::collision_model collision_model_of( std::string_view const Name ) {
    using enum global_settings::collision_model;
    if( Name == "old" ) { return old; }
    if( Name == "monitor" ) { return monitor; }
    return physical;
}
inline std::string_view name_of( global_settings::collision_model const Model ) {
    switch( Model ) {
        case global_settings::collision_model::old: { return "old"; }
        case global_settings::collision_model::monitor: { return "monitor"; }
        default: { return "new"; }
    }
}
// the modes of physics.bufferstops by their names in eu07.ini: auto, off (or no), marked (the default, also for a name it
// doesn't know)
inline global_settings::bufferstop_mode bufferstop_mode_of( std::string_view const Name ) {
    using enum global_settings::bufferstop_mode;
    if( Name == "auto" ) { return automatic; }
    if( Name == "off" || Name == "no" ) { return off; }
    return marked;
}
inline std::string_view name_of( global_settings::bufferstop_mode const Mode ) {
    switch( Mode ) {
        case global_settings::bufferstop_mode::automatic: { return "auto"; }
        case global_settings::bufferstop_mode::off: { return "off"; }
        default: { return "marked"; }
    }
}
// the models of physics.derailment by their names in eu07.ini: new (the default, also for a name it doesn't know), old,
// off or no, monitor
inline global_settings::derailment_model derailment_model_of(std::string_view const Name) {
    using enum global_settings::derailment_model;
    if( Name == "old" ) { return old; }
    if( Name == "off" || Name == "no" ) { return off; }
    if( Name == "monitor" ) { return monitor; }
    return physical;
}
inline std::string_view name_of( global_settings::derailment_model const Model ) {
    using enum global_settings::derailment_model;
    switch( Model ) {
        case old: { return "old"; }
        case off: { return "off"; }
        case monitor: { return "monitor"; }
        default: { return "new"; }
    }
}

// the settings are made on the first call of GetGlobalSettings(), from the static objects of the other files too, whatever
// the order they're made in. after that a pointer to them is kept, which the calls read: the guard of a function-local
// static took a call and a look at the thread's storage for each use of Global, many times in the step of every vehicle
namespace global_settings_detail
{
// zero until the settings are made: set before any other thread starts
extern std::atomic<global_settings *> instance; // NOSONAR(cpp:S5421): set once, when the settings are made, so it can't be const
// makes the settings on the first call, keeps the pointer to them
global_settings &make();
} // namespace global_settings_detail

inline global_settings &GetGlobalSettings()
{
	auto *const instance{global_settings_detail::instance.load(std::memory_order_acquire)}; // NOSONAR(cpp:S8417): acquire pairs with the release store of make(), which is all a reader needs; seq_cst would cost a fence on each use of Global
	return instance != nullptr ? *instance : global_settings_detail::make();
}

#define Global (GetGlobalSettings())
