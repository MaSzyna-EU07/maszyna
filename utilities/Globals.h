/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/globalgraphics.h"
#include "utilities/Classes.h"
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

struct global_settings : GlobalGraphics {
	/// <summary>
	/// Mapa z watkami w formacie <std::string nazwa, std::thread watek>
	/// </summary>
	std::map<std::string, std::thread, std::less<>> threads = {};
	int trainThreads{0};
    bool CreateSwitchTrackbeds{ true };
    std::string szTexturesTGA{ ".tga" }; // lista tekstur od TGA
    std::string szTexturesDDS{ ".dds" }; // lista tekstur od DDS
    std::string szDefaultExt{ szTexturesDDS };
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
    float debug_perflog{ 0.f }; // every so many seconds the times and the counts of the renderer (its debug panel) go to perf.txt beside the log; 0: never
    bool debug_memorystats{ false }; // the memory of the parts of the program in the debug panel, with new and delete counted (start_heap_counting()). slows the loading down
    // ui
    int PythonScreenUpdateRate{ 200 }; // delay between python-based screen updates, in milliseconds
    int iTextMode{ 0 }; // tryb pracy wyświetlacza tekstowego
    // audio
    bool bSoundEnabled{ true };
    float AudioVolume{ 1.f };
    float DefaultRadioVolume{ 0.75f };
    float VehicleVolume{ 1.0f };
    float EnvironmentPositionalVolume{ 1.0f };
    float EnvironmentAmbientVolume{ 1.0f };
    bool RailSinging{ true }; // sound.railsinging: the rail by the listener hisses with the trains coming along it
    int audio_max_sources = 30;
    bool clatterInside{ true }; // inside a vehicle the clatter of its own wheels fades less with the distance; off, as heard from outside as before
    bool switchClatter{ true }; // the wheels clatter on the joints at the ends of a switch and on its frog; off, on the joints of gfx.railjoints alone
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
    // the mqtt interface, for programs on this machine
    hardware::mqtt_config mqtt_conf;
#endif
#ifdef WITH_ZMQ
    std::string zmq_address;
#endif
	bool bIsolatedTrainName{ false }; //wysyłanie zajęcia odcinka izolowanego z nazwą pociągu
	motiontelemetry::conf_t motiontelemetry_conf;
	std::string snapshot_dir{"snapshots"}; // where the snapshotsave command writes the simulation snapshots
	bool dds_upper_origin = false;
    bool captureonstart = true;
	bool gui_defaultwindows = true;
	bool gui_showtranscripts = true;
    bool gui_trainingdefault = false;

	std::string extcam_cmd;
	std::string extcam_rec;
	glm::ivec2 extcam_res{800, 600};
    std::string fullscreen_monitor;
    bool fullscreen_windowed{ false };
	bool python_mipmaps = true;
	bool python_displaywindows = false;
	bool python_threadedupload = true;
	bool python_vsync = true;
	bool python_sharectx = true;
	bool python_uploadmain = true;
	std::chrono::duration<float> python_minframetime {0.01f};
	bool lua_fulllibraries{false}; // the scenery scripts (lua in the .scn) get all of LuaJIT's libraries (io, os, ffi, require...), not only the sandboxed ones
	int screens_cabframes{4}; // the script screens in the cab are refreshed every so many rendered frames
	int screens_externalframes{30}; // the script screens outside the cab (destination signs) are refreshed every so many rendered frames
	bool screens_gpupost{true}; // the post-processing of the script screens (image:led_post, image:resize) on the gpu, when the renderer can
	// screens.display: a lit script screen shows the very image of its script on the monitor, whatever light falls on it and whatever
	// the exposure and the tonemapping make of the scene (as with the legacy renderer); off, it is lit as any other surface
	bool screensDisplay{true};
    bool ui_timetable_dark = true; // the card of a timetable (a json one) is light print on dark paper, not black on white
    bool ui_viewports = true; // panels of the ui can be dragged out of the simulator window, into windows of their own

	float map_highlight_distance = 3000.0f;
    std::string prepend_scn;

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

    bool map_manualswitchcontrol = false;;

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
	bool ConfigParsePhysics(cParser& Parser, std::string_view token);
	bool ConfigParseWeather(cParser& Parser, std::string_view token);
	bool ConfigParseTime(cParser& Parser, std::string_view token);
	bool ConfigParseTracks(cParser& Parser, std::string_view token);
	bool ConfigParseUI(cParser& Parser, std::string_view token);
	bool ConfigParsePython(cParser& Parser, std::string_view token);
	bool ConfigParseScriptScreens(cParser& Parser, std::string_view token);
	bool ConfigParseNetwork(cParser& Parser, std::string_view token);
	bool ConfigParseHardware(cParser& Parser, std::string_view token);
#ifdef WITH_UART
	bool ConfigParseUart(cParser& Parser, std::string_view token);
#endif
#ifdef WITH_HARDWARE_PROTOCOL_V2
	bool ConfigParseUart2(cParser& Parser, std::string_view token);
#endif
	bool ConfigParseDebug(cParser& Parser, std::string_view token);
	bool ConfigParseTest(cParser& Parser, std::string_view Token);
	bool ConfigParse_gfx( cParser &parser, std::string_view const Token );
	// the keys of the vulkan renderer, and those of the picture whose words need more than a row of a table
	bool ConfigParse_gfx_vulkan( cParser &parser, std::string_view const Token );
	bool ConfigParse_gfx_sky( cParser &parser, std::string_view const Token );
    // sends basic content of the class in legacy (text) format to provided stream
    void
        export_as_text( std::ostream &Output ) const;
    // its parts, called by it: the desks, the windows and the links, and what is drawn
    void
        export_controls_as_text( std::ostream &Output ) const;
    void
        export_picture_as_text( std::ostream &Output ) const;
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

inline global_settings &GetGlobalSettings()
{
	return static_cast<global_settings &>(GetGlobalSession());
}

#undef Global
#define Global (GetGlobalSettings())
