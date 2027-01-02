/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/scenarioloadermode.h"

#include "utilities/Globals.h"
#include "simulation/simulation.h"
#include "simulation/simulationstateserializer.h"
#include "simulation/simulationtime.h"
#include "simulation/simulationenvironment.h"
#include "simulation/simulationsnapshotscenario.h"
#include "simulation/simulationsnapshotworld.h"
#include "simulation/simulationtest.h"
#include "simulation/simulationtestrules.h"
#include "simulation/memoryreport.h"
#include "application/application.h"
#include "application/scenarioloaderuilayer.h"
#include "application/selfprocess.h"
#include "rendering/renderer.h"
#include "rendering/geometrystreamer.h"
#include "rendering/common/modelprefetch.h"
#include "vehicle/DynObj.h"
#include "utilities/Logs.h"
#include "utilities/crashdump.h"
#include "utilities/translation.h"
#include "audio/audiorenderer.h"
#include "model/materialdata.h"
#include "model/TextModelsAhead.h"
#include "utilities/filesopenedahead.h"
#include "scene/scene.h"
#include "simulation/simulationtestrules.h"
#include "utilities/utilities.h"
#include "world/scenarioindex.h"
#include "world/tractionreach.h"

#include <filesystem>
#include <format>
#include <system_error>

namespace {

// --build-caches without --keep-binary-terrain: the binary terrain file of the scenery is removed before the load, which writes its own,
// so that the caches stand for a file the run wrote (one found may be older than the scenery, or written by an older exe). false, with
// the run ended, when it couldn't be removed
bool removeFoundBinaryTerrain()
{
	std::filesystem::path const file{FileOnDisk(scene::region_file_name(Global.SceneryFile))};
	std::error_code error;
	auto const removed{std::filesystem::remove(file, error)};
	if (error)
	{
		simulation::test().finish(simulation::test_result::error, std::format("the binary terrain file {} couldn't be removed: {}", file.string(), error.message()));
		return false;
	}
	if (removed)
		WriteLog(std::format("Binary terrain file removed, the run writes its own (--build-caches without --keep-binary-terrain): \"{}\"", file.string()));
	return true;
}

// --build-caches with world.terrain: the packages of the source come from a pass of their own (simulation::source_pass_wanted()), this
// program run with the same command line and --world-source-only. it goes ahead of the load of this run, as the binary terrain files
// of the terrain files (.btf) it may write are among the files the caches of this one depend on. returns: nothing when it wrote the
// packages, the verdict the run ends with when it didn't
std::optional<simulation::test_verdict> runSourcePass()
{
	auto const arguments{simulation::source_pass_arguments(Global.test.arguments)};
	std::string error;
	auto const started{StartSelf(arguments, false, error)};
	if (false == started.has_value())
		return simulation::test_verdict{simulation::test_result::error, std::format("the pass writing the packages of the source couldn't be started{}", error.empty() ? std::string{} : ", " + error)};
	WriteLog("World source: the packages are written by a pass without world.terrain (--world-source-only), its log is in logs/");
	auto const code{SelfProcessEnded(*started, true).value_or(-1)};
	auto const result{static_cast<simulation::test_result>(code)};
	WriteLog(std::format("World source: the pass writing the packages ended with {} ({})", code, simulation::to_string(result)));
	if (result == simulation::test_result::pass)
		return std::nullopt;
	if (result == simulation::test_result::run_again)
		// it wrote the binary terrain file of the scenery, and the packages stand for a load with it: the run is made again, as one
		// without world.terrain is
		return simulation::test_verdict{result, "the pass writing the packages of the source wrote the binary terrain file, run --build-caches again to build the caches"};
	return simulation::test_verdict{simulation::test_result::error, std::format("the caches weren't built: the pass writing the packages of the source ended with {}, its log is in logs/", code)};
}

// --build-caches: the reach of the cells of the catenary on the planet, for a load of the packages there which streams the surroundings
// (world/tractionreach.h), comes from a pass of its own, as the planet lays its cells out otherwise than the plane: this program run
// with the same command line and --world-reach-only, once the packages it reads are written. a pass which fails takes nothing from the
// caches written: a load on the planet goes as without its file. the one found is of the packages before, so it's removed first
void runReachPass()
{
	auto const &scenario{Global.SceneryFile};
	// a scenario without packages has no index, and that a launcher wrote ($ ahead of its name) no files of its own
	if (scenario[scenario.find_last_of("/\\") + 1] == '$' || FileCased(scenario_index::FileName(Global.asCurrentSceneryPath, scenario)).empty())
		return;
	std::error_code ignored;
	std::filesystem::remove(FileOnDisk(traction_reach::FileName(Global.asCurrentSceneryPath, scenario, true)), ignored);
	WriteLog("World source: the reach of the cells of the catenary on the planet is written by a pass there (--world-reach-only), its log is in logs/");
	std::string error;
	auto const started{StartSelf(simulation::ReachPassArguments(Global.test.arguments), false, error)};
	if (false == started.has_value())
	{
		ErrorLog(std::format("Bad world source: the pass writing the reach of the cells of the catenary on the planet couldn't be started: {}", error));
		return;
	}
	if (auto const code{SelfProcessEnded(*started, true).value_or(-1)}; code != static_cast<int>(simulation::test_result::pass))
		ErrorLog(std::format("Bad world source: the pass writing the reach of the cells of the catenary on the planet ended with {}, its log is in logs/", code));
}

// the parts of the bar of the loading screen: the scenery, up to loadedPart, then the programs of the materials, up to
// preparedPart, and the geometry and the textures around the start
constexpr float loadedPart{0.8f};
constexpr float preparedPart{0.9f};

} // namespace

scenarioloader_mode::scenarioloader_mode() {
    m_userinterface = std::make_shared<scenarioloader_ui>();
}

// the interface of this mode is always the loader's, made in the constructor
scenarioloader_ui &scenarioloader_mode::loadingScreen() const {
	return static_cast<scenarioloader_ui &>(*m_userinterface);
}

// initializes internal data structures of the mode. returns: true on success, false otherwise
bool scenarioloader_mode::init() {
    // nothing to do here
    return true;
}

// tells the player of a network game that the server keeps refusing it, which otherwise looks like waiting for the server
void scenarioloader_mode::show_refusal() const {
	auto &screen{loadingScreen()};
	if (Application.is_refused())
		screen.set_notice(STR("The server refuses the connection. Check that both games are of the same version."));
	else
		screen.set_notice({});
}

// the programs of the materials made ready a few at a frame, the loading screen with its bar kept on the screen and the window answering
// meanwhile; then on to the simulation
void scenarioloader_mode::prepare_graphics() {
	auto const [done, total] { GfxRenderer->Prewarm_Shaders( 50.0 ) };
	if( done < total ) {
		m_userinterface->set_progress( static_cast<float>( done ) * 100.f / static_cast<float>( total ), 0.f );
		return;
	}
	if( false == geometry_ready() ) {
		return;
	}
	m_closing = 0;
	// not the client of a network game, which goes by the time of the server
	if( false == Application.is_client() ) {
		loadingScreen().hold_simulation();
	}
	Application.pop_mode();
	Application.push_mode( eu07_application::mode::driver );
}

void scenarioloader_mode::give_up( char const *Testreason ) {
	// the threads reading it ahead (deserialize_begin(), and those started with the program) stop with it
	text_models_ahead::Stop();
	files_opened_ahead::Stop();
	state.reset();
	if( Global.test.enabled ) {
		// there's nothing to test; the exit code says the run went wrong
		simulation::test().finish( simulation::test_result::error, Testreason );
		return;
	}
	Global.SceneryFile.clear();
	loadingScreen().close();
	Application.pop_mode();
	Application.push_mode( eu07_application::mode::launcher );
}

bool scenarioloader_mode::open_scenario() {
	// the server has answered
	loadingScreen().set_notice({});
	WriteLog(std::format("using simulation seed: {}", Global.random_seed), logtype::generic);
	WriteLog(std::format("using simulation starting timestamp: {}", Global.starting_timestamp), logtype::generic);

	// the command line gives the name lowercased, the file may be named in another case, as a scenery made on Windows;
	// the scenery is saved back to its own file then
	if (auto const cased{FileCased(Global.asCurrentSceneryPath + Global.SceneryFile)}; cased.size() > Global.asCurrentSceneryPath.size())
		Global.SceneryFile = cased.substr(Global.asCurrentSceneryPath.size());
	Application.set_title( Global.AppName + " (" + Global.SceneryFile + ")" );
	WriteLog( "\nLoading scenario \"" + Global.SceneryFile + "\"..." );

	if (simulation::RemovesFoundBinaryTerrain(Global) && false == removeFoundBinaryTerrain())
		return false;
	if (simulation::source_pass_wanted(Global)) {
		if (auto const verdict{runSourcePass()}; verdict.has_value()) {
			simulation::test().finish(verdict->result, verdict->reason);
			return false;
		}
	}
	// for the snapshots taken in this run
	simulation::snapshot::scenario_loading();
	timestart = std::chrono::system_clock::now();
	try {
		state = simulation::State.deserialize_begin(Global.SceneryFile);
	}
	// the file it can't read, as the parser and the scenery opening report it; invalid_scenery_exception is one of these, and so is
	// what the file system throws
	catch (std::runtime_error const &e) {
		ErrorLog(std::format("Bad init: scenario \"{}\" couldn't be opened ({})", Global.SceneryFile, e.what()));
		give_up( "scenario couldn't be opened" );
		return false;
	}
	return true;
}

// the binary terrain file the caches stand for stays, and the package carries it: the null renderer describes the textures as the drawing
// renderers read them, so the file is the one the game of a player writes
void scenarioloader_mode::finish_cache_build() {
	if (std::error_code error; false == state->binaryTerrain.empty() && false == std::filesystem::exists(state->binaryTerrain, error)) {
		// none there: the load read the file of the classic square standing in for the one of the unbounded region (world.binary
		// on the plane), which comes with the scenery
		state->binaryTerrain.clear();
	}
	if (simulation::source_pass_wanted(Global) && false == state->cachefiles.empty()) {
		state->cachefiles.emplace_back("the packages of the source, by the pass without world.terrain");
	}
	else if (Global.test.world_source_only && state->cachefiles.empty()) {
		// the pass writing the packages only: a scenario whose includes make none has nothing to write
		state->cachefiles.emplace_back("no package of the source, none is made of the includes of the scenario");
	}
	auto const verdict{simulation::cache_build_verdict(state->cachefiles, state->cachefailures, state->binaryTerrain, state->binaryTerrainWritten)};
	state.reset();
	if (verdict.result == simulation::test_result::pass && simulation::ReachPassWanted(Global))
		runReachPass();
	simulation::test().finish(verdict.result, verdict.reason);
}

// mode-specific update of simulation data. returns: false on error, true otherwise
bool scenarioloader_mode::update() {
	if (!Global.ready_to_load) {
		// waiting for network connection
		show_refusal();
		return true;
	}

	if (m_closing > 0) {
		prepare_graphics();
		return true;
	}

	if (false == m_shown) {
		// the loading screen first: opening the scenario takes seconds, with nothing of the game on the screen until then
		m_shown = true;
		return true;
	}

	if (!state && false == open_scenario())
		return true;

	try {
		if (simulation::State.deserialize_continue(state))
			return true;
	}
	catch (invalid_scenery_exception const &) {
		// back to the launcher as when the scenario can't be opened, not on to the driver mode with the scenery half loaded
		ErrorLog( "Bad init: scenario loading failed" );
		give_up( "scenario loading failed" );
		return true;
	}
	if (Global.test.build_caches) {
		finish_cache_build();
		return true;
	}
	// the loading state holds the scenario file open, which on some systems keeps the file from being replaced
	// when the scenery is saved in the editor. it'd also get in the way of another load
	state.reset();
	// sound files decoded in the background are all ready before the simulation starts
	audio::renderer.complete_buffers();

	WriteLog( std::format( "Scenario loading time: {} seconds", std::chrono::duration_cast<std::chrono::seconds>( std::chrono::system_clock::now() - timestart ).count() ) );
	// with debug.memorystats: where the memory of the scenery went
	log_memory_report( "after loading the scenery" );

	// the loading screen stays, saying the graphics are being prepared, until the programs are ready (above).
	// at the top of the screen: the bottom is taken by the trivia and by the texts some backgrounds carry
	m_userinterface->set_progress(std::string_view{});
	loadingScreen().set_stage(loadedPart, preparedPart);
	loadingScreen().set_notice(STR("Preparing the graphics (takes longer at the first start of a new version)"));
	m_closing = 1;

    return true;
}

// the geometry of the streamed models around the start (modelstreaming) loaded with the loading screen kept, so the simulation starts with
// them drawn; two minutes at most, the rest comes as it's drawn. the same for the shapes of the sections around it (world.streaming)
bool scenarioloader_mode::geometry_ready() {
	auto const geometry { GfxRenderer->Streams_Geometry() || scene::basic_section::StreamsShapes() };
	if( ( false == geometry ) && ( false == GfxRenderer->Prefetches_Textures() ) ) {
		return true;
	}
	auto &streamer { gfx::geometry_streamer::instance() };
	// where the simulation starts: the vehicle of the player, or the free camera
	auto const *vehicle { Global.local_start_vehicle != "ghostview" ? simulation::Vehicles.find( Global.local_start_vehicle ) : nullptr };
	auto const start { vehicle != nullptr ? vehicle->GetPosition() : simulation::snapshot::start_camera().position };
	auto const first { false == m_geometryasked };
	if( first ) {
		loadingScreen().set_stage( preparedPart, 1.f );
		m_geometryasked = true;
		m_geometrystart = std::chrono::steady_clock::now();
		GfxRenderer->Collect_Start_Textures( true );
		if( GfxRenderer->Streams_Geometry() || GfxRenderer->Prefetches_Textures() ) {
			gfx::model_prefetch::instance().update( start, true );
		}
		GfxRenderer->Collect_Start_Textures( false );
	}
	if( scene::basic_section::StreamsShapes() ) {
		// asked for at every frame of the loading screen, as the main loop asks for the ring: the sweep of the streamer, which goes on
		// meanwhile, doesn't let go of what was made while the textures are made
		simulation::Region->PrefetchShapes( start, {}, {} );
	}
	if( first ) {
		m_geometrytotal = geometry ? streamer.pending() : 0;
	}
	// the geometry handed to the banks, the data of the textures read by their workers, then the textures made on the gpu
	auto left { ( geometry ? streamer.finish( std::chrono::milliseconds { 50 } ) : 0 ) + GfxRenderer->Textures_Being_Read() };
	if( ( left == 0 ) && scene::basic_section::StreamsShapes() ) {
		// the tracks and the traction of the sections around the start made with their shapes, all of them (world.streaming)
		simulation::Region->PrefetchShapes( start, {}, std::chrono::minutes { 1 } );
	}
	if( left == 0 ) {
		left = GfxRenderer->Make_Start_Textures();
	}
	if( m_geometrytotal < left ) {
		m_geometrytotal = left;
	}
	if( ( left == 0 ) || ( std::chrono::steady_clock::now() - m_geometrystart > std::chrono::minutes { 2 } ) ) {
		WriteLog( std::format( "Geometry of the streamed models around the start loaded, {} of {} in {} ms", m_geometrytotal - std::min( left, m_geometrytotal ), m_geometrytotal,
		                       std::chrono::duration_cast<std::chrono::milliseconds>( std::chrono::steady_clock::now() - m_geometrystart ).count() ) );
		return true;
	}
	auto const done { m_geometrytotal - std::min( left, m_geometrytotal ) };
	m_userinterface->set_progress( static_cast<float>( done ) * 100.f / static_cast<float>( std::max<std::size_t>( m_geometrytotal, 1 ) ), 0.f );
	return false;
}

bool scenarioloader_mode::keep_screen() const {
	loadingScreen().keep();
	return loadingScreen().draws_itself();
}

void scenarioloader_mode::fade_out() const {
	loadingScreen().fade_out();
	loadingScreen().cover_jump();
}

bool scenarioloader_mode::is_command_processor() const {
	return false;
}

// maintenance method, called when the mode is activated
void scenarioloader_mode::enter() {
    // TBD: hide cursor in fullscreen mode?
    Application.set_cursor( GLFW_CURSOR_NORMAL );

    simulation::is_ready = false;
	m_shown = false;
    // a file the last load missed may have been put in since; the lookups are made again for this load
    audio::renderer.clear_file_lookups();
    ClearTextureTests();
	crashdump::SetPhase(crashdump::Phase::sceneryLoading);

    Application.set_title( Global.AppName + " (" + Global.SceneryFile + ")" );
	m_userinterface->set_progress(STR("Loading scenery"));
	loadingScreen().begin();
	loadingScreen().set_stage(0.f, loadedPart);
	// the notice of a load before is gone
	loadingScreen().set_notice({});
}

// maintenance method, called when the mode is deactivated
void scenarioloader_mode::exit() {
    simulation::Time.init( Global.starting_timestamp );
    simulation::Environment.init();
}
