/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the debug windows of the opengl renderer, and the times, the counts and the memory they and the log show

#include "stdafx.h"
#include "rendering/opengl46/opengl46renderer.h"
#include "model/AnimModel.h"
#include "rendering/common/debugpanels.h"
#include "rendering/common/debugwindows.h"
#include "rendering/common/memoryreport.h"
#include "rendering/opengl46/opengl46geometrybank.h"
#include "rendering/particles.h"
#include "simulation/memoryreport.h"
#include "utilities/Globals.h"
#include "utilities/Timer.h"
#include "utilities/memorystats.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <format>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

// what the process and its parts keep in memory, for the debug panel (m_memorytext). gathered every 2 s: it goes through every
// texture, geometry chunk, model and scenery shape
void opengl46_renderer::Update_Memory_Info()
{
	auto const now { std::chrono::steady_clock::now() };
	if( ( false == m_memorytext.empty() ) && ( now - m_memorytime < std::chrono::seconds( 2 ) ) ) { return; }
	m_memorytime = now;

	auto const mb = []( std::uint64_t const Bytes ) {
		return memory_megabytes( Bytes ); };
	std::string text;

	auto const process { query_process_memory() };
	text += process_memory_line( process );
	// the memory of the card, all processes: GL_NVX_gpu_memory_info (in kB)
	if( m_nvxmemory < 0 ) {
		m_nvxmemory = 0;
		GLint extensions { 0 };
		::glGetIntegerv( GL_NUM_EXTENSIONS, &extensions );
		for( GLint index = 0; index < extensions; ++index ) {
			auto const *name { reinterpret_cast<char const *>( ::glGetStringi( GL_EXTENSIONS, static_cast<GLuint>( index ) ) ) };
			if( ( name != nullptr ) && ( std::strcmp( name, "GL_NVX_gpu_memory_info" ) == 0 ) ) {
				m_nvxmemory = 1;
				break;
			}
		}
	}
	if( m_nvxmemory > 0 ) {
		GLint dedicated { 0 };
		GLint available { 0 };
		GLint evicted { 0 };
		::glGetIntegerv( 0x9047, &dedicated ); // GL_GPU_MEMORY_INFO_DEDICATED_VIDMEM_NVX
		::glGetIntegerv( 0x9049, &available ); // GL_GPU_MEMORY_INFO_CURRENT_AVAILABLE_VIDMEM_NVX
		::glGetIntegerv( 0x904B, &evicted ); // GL_GPU_MEMORY_INFO_EVICTED_MEMORY_NVX
		text += "card memory, all programs: " + mb( static_cast<std::uint64_t>( std::max( dedicated - available, 0 ) ) * 1024 ) + " used of "
			+ mb( static_cast<std::uint64_t>( dedicated ) * 1024 ) + ( evicted > 0 ? ", " + mb( static_cast<std::uint64_t>( evicted ) * 1024 ) + " evicted" : std::string{} ) + "\n";
	}

	// the rest needs new and delete counted, which slows the loading down: only with debug.memorystats
	if( false == heap_counting() ) {
		text += "the memory of the parts of the program: off (debug.memorystats yes in eu07.ini, it slows the loading down)";
		m_memorytext = std::move( text );
		return;
	}
	// what the program took with new, by the size of the blocks and the large ones by the place which took them
	text += heap_memory_report( process, 15 ).text;
	// what the renderer keeps: the textures and the geometry banks
	auto const renderer { Memory_Report() };
	std::uint64_t accounted { renderer.accounted };
	text += renderer.text;
	// the models, the scenery, the sounds and the tables of the simulation
	auto const program { program_memory_report() };
	accounted += program.accounted;
	text += program.text;
	text += accounted_memory_line( process, accounted );
	text += "gathered in " + to_string( std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - now ).count(), 2 ) + " ms, every 2 s";
	m_memorytext = std::move( text );
}

// what the renderer keeps in memory: the copies of the data of the textures and of the geometry chunks in the process, and what
// it takes the textures on the card to hold
memory_report opengl46_renderer::Memory_Report() const
{
	memory_report result;
	// textures: the copies of the data kept in the process after the upload
	auto const textures { m_textures.memory() };
	result.accounted += textures.cpu.bytes;
	result.accounted += textures.readahead.bytes;
	result.text += std::format(
		"textures: {} keep their data in ram, {}; {} on the card, ~{}\n", textures.cpu.count, memory_megabytes( textures.cpu.bytes ), textures.gpu.count,
		memory_megabytes( textures.gpu.bytes ) );
	if( textures.readahead.count + textures.reading + textures.waiting > 0 ) {
		result.text += std::format(
			" streamed: {} read ahead, not drawn yet, {}; {} being read; {} not read until they're needed\n", textures.readahead.count,
			memory_megabytes( textures.readahead.bytes ), textures.reading, textures.waiting );
	}
	// geometry: the copies of the chunks sent to the card
	auto const geometry { m_geometry.memory() };
	result.accounted += geometry.vertices.bytes + geometry.indices.bytes + geometry.userdata.bytes;
	result.text += std::format(
		"geometry banks: {}, {} chunks: vertices {}, indices {}, user data {}\n", geometry.banks, geometry.vertices.count,
		memory_megabytes( geometry.vertices.bytes ), memory_megabytes( geometry.indices.bytes ), memory_megabytes( geometry.userdata.bytes ) );
	result.text += gfx::opengl46_vaogeometrybank::shared_info();
	return result;
}

void opengl46_renderer::cpu_timeline::begin( char const *Name )
{
	if( active ) { end(); }
	active = true;
	mark = std::chrono::steady_clock::now();
	current = parts.size();
	next( Name );
}

void opengl46_renderer::cpu_timeline::next( char const *Name )
{
	if( false == active ) { return; }
	auto const now { std::chrono::steady_clock::now() };
	if( current < parts.size() ) {
		parts[ current ].frame += std::chrono::duration<float, std::milli>( now - mark ).count();
	}
	mark = now;
	current = 0;
	while( ( current < parts.size() ) && ( parts[ current ].name != Name ) && ( std::strcmp( parts[ current ].name, Name ) != 0 ) ) {
		++current;
	}
	if( current == parts.size() ) {
		parts.push_back( { Name } );
	}
}

void opengl46_renderer::cpu_timeline::end()
{
	if( false == active ) { return; }
	auto const now { std::chrono::steady_clock::now() };
	if( current < parts.size() ) {
		parts[ current ].frame += std::chrono::duration<float, std::milli>( now - mark ).count();
	}
	// the average of Timer::stopwatch: the last 20 frames or so. parts left out in the frame fade away
	for( auto &part : parts ) {
		part.time = 0.95f * part.time + 0.05f * part.frame;
		part.frame = 0.f;
	}
	active = false;
}

std::optional<float> opengl46_renderer::cpu_timeline::time( char const *Name ) const
{
	for( auto const &part : parts ) {
		if( ( part.name == Name ) || ( std::strcmp( part.name, Name ) == 0 ) ) { return part.time; }
	}
	return std::nullopt;
}

namespace
{

// a line of a table of times: the name indented and padded to a column, then the time(s)
std::string timeLine( int const Indent, std::string const &Name, std::string const &Values )
{
	auto line { std::string( static_cast<std::size_t>( Indent ), ' ' ) + Name };
	line.resize( std::max<std::size_t>( line.size() + 1, 44 ), ' ' );
	return line + Values + "\n";
}

std::string ms( double const Value, int const Precision = 2 )
{
	auto text { to_string( Value, Precision ) };
	return std::string( std::max<int>( 0, 7 - static_cast<int>( text.size() ) ), ' ' ) + text;
}

// by kind: how many, standing still, the time of the forces and of the update
std::string vehicleKindTimes()
{
	auto const &timers { Timer::subsystem };
	auto const &counts { timers.vehicleslast };
	auto const count = []( unsigned int const Value ) {
		auto text { std::to_string( Value ) };
		return std::string( std::max<int>( 0, 6 - static_cast<int>( text.size() ) ), ' ' ) + text; };
	auto const nearlimit { std::format( "{} m", static_cast<int>( Timer::subsystem_stopwatches::VEHICLE_NEAR ) ) };
	std::array<char const *, 4> const kindnames{ "rail, within ", "rail, farther", "road, within ", "road, farther" };
	std::string text;
	text += timeLine( 3, "by kind (near: " + nearlimit + ")", " count  stand  forces  update" );
	for( std::size_t kind = 0; kind < 4; ++kind ) {
		text += timeLine(
			4, kindnames[ kind ],
			count( counts.kind[ kind ] ) + " " + count( counts.standing[ kind ] ) + " " + ms( timers.vehicles_forces_kind[ kind ].average() ) + " "
				+ ms( timers.vehicles_update_kind[ kind ].average() ) );
	}
	return text;
}

// how the steps of the vehicles went over the threads
std::string vehicleThreads()
{
	auto const &counts { Timer::subsystem.vehicleslast };
	std::string text;
	auto const singlethread { counts.singlethread.empty() ? std::string{} : ": " + counts.singlethread };
	text += timeLine(
		3,
		( counts.threads > 1 ?
			std::format(
				"steps on {} of {} threads: {} groups, largest {}, {} in the main thread (forces by kind not timed)", counts.threads, counts.capacity,
				counts.groups, counts.largestgroup, counts.maingroups ) :
			std::format( "steps on 1 thread of {}{}", counts.capacity, singlethread ) ),
		"" );
	if( counts.movementThreads > 0 ) {
		// physics.parallelupdate: the movement of the physics in the vehicle update, by the groups on the threads. the update
		// by kind below then adds up the time of the vehicles on all the threads, not the time of the frame
		text += timeLine(
			3,
			std::format(
				"movement on {} of {} threads: {} groups{}, {} moved along the tracks with it, update by kind in cpu time", counts.movementThreads,
				counts.capacity, counts.movementGroups, counts.movementSerial ? " one after another (a vehicle coupled with one it doesn't see)" : "",
				counts.movedAhead ),
			"" );
	}
	return text;
}

// what keeps the physics of the vehicles on, and what resets their switching time, in the last second
std::string vehicleWakes()
{
	auto const &timers { Timer::subsystem };
	auto const &awake { timers.vehicleslast.awake };
	std::string text;
	text += timeLine(
		3,
		std::format(
			"{} rail standing with physics on: cab {}, speed {}, acceleration {}, switching {}, ezt/dmu {}, neighbour {}", awake.vehicles, awake.cab,
			awake.speed, awake.acceleration, awake.switching, awake.multipleunit, awake.neighbour ),
		"" );
	// what resets the switching time of the vehicles, in the last second
	auto const &switching { timers.switching.last() };
	using source = Timer::switching_counter::source;
	text += timeLine(
		3,
		std::format(
			"switching per second: compressor on {}, off {}, mains {}, diesel {}", switching.events[ source::compressor_on ],
			switching.events[ source::compressor_off ], switching.events[ source::mains ], switching.events[ source::diesel ] ),
		"" );
	text += timeLine(
		3,
		std::format(
			"physics woken per second: brake pipe {}, main reservoir pipe {}, command {}, speed {}, acceleration {}, neighbour {}, cab/ezt {}, other {}",
			switching.events[ source::wake_mainpipe ], switching.events[ source::wake_scndpipe ], switching.events[ source::wake_command ],
			switching.events[ source::wake_speed ], switching.events[ source::wake_acceleration ], switching.events[ source::wake_neighbour ],
			switching.events[ source::wake_rest ], switching.events[ source::wake ] ),
		"" );
	if( switching.busiestevents > 0 ) {
		text += timeLine( 3, std::format( "most often: {} ({})", switching.busiest, switching.busiestevents ), "" );
	}
	return text;
}

// the parts of the step of the vehicles
std::string vehicleTimes()
{
	auto const &timers { Timer::subsystem };
	auto const &counts { timers.vehicleslast };
	auto const dynamicsparts {
		timers.sim_animations.average() + timers.sim_powergrid.average() + timers.sim_roads.average()
		+ timers.vehicles_prepare.average() + timers.vehicles_forces.average() + timers.vehicles_update.average() };
	std::string text;
	text += timeLine( 3, "scenery animations", ms( timers.sim_animations.average() ) );
	text += timeLine( 3, "power grid", ms( timers.sim_powergrid.average() ) );
	text += timeLine( 3, "road junctions, spawn points", ms( timers.sim_roads.average() ) );
	text += timeLine( 3, "wires, constants, neighbours", ms( timers.vehicles_prepare.average() ) );
	text += timeLine( 3, std::format( "forces, {} steps", counts.steps ), ms( timers.vehicles_forces.average() ) );
	text += timeLine( 3, "vehicle update", ms( timers.vehicles_update.average() ) );
	text += timeLine( 4, "of it ai drivers", ms( timers.vehicles_ai.average() ) );
	text += timeLine( 3, "rest", ms( timers.sim_dynamics.average() - dynamicsparts ) );
	text += timeLine(
		3,
		std::format( "{} vehicles: {} enabled, {} active, {} road, {} ai", counts.all, counts.enabled, counts.active, counts.road, counts.ai ),
		"" );
	return text + vehicleThreads() + vehicleKindTimes() + vehicleWakes();
}

// the whole frame of the main loop on the cpu and its parts, the simulation with its own; what's left is measured by none
std::string mainLoopTimes()
{
	auto const &timers { Timer::subsystem };
	auto const mainloop { timers.mainloop_total.average() };
	auto const simulation { timers.sim_total.average() };
	auto const render { timers.gfx_total.average() };
	auto const swap { timers.gfx_swap.average() };
	auto const simulationparts {
		timers.sim_scripting.average() + timers.sim_environment.average() + timers.sim_precipitation.average() + timers.sim_dynamics.average()
		+ timers.sim_secondary.average() + timers.sim_trains.average() + timers.sim_events.average() + timers.sim_lights.average()
		+ timers.sim_commands.average() + timers.sim_ui.average() + timers.sim_camera.average() };
	auto const loopparts {
		timers.loop_input.average() + timers.loop_ui_frame.average() + simulation + timers.loop_audio.average() + timers.loop_particles.average() + timers.loop_renderer_update.average()
		+ timers.loop_terrain.average() + timers.loop_tasks.average() + render + swap };
	std::string text;
	text += timeLine( 0, "main loop", std::format( "{} ms ({} fps)", ms( mainloop ), static_cast<int>( std::round( 1000.f / std::max( mainloop, 0.001f ) ) ) ) );
	text += timeLine( 1, "input, head tracking", ms( timers.loop_input.average() ) );
	text += timeLine( 1, "start of the ui frame", ms( timers.loop_ui_frame.average() ) );
	text += timeLine( 1, "simulation", ms( simulation ) );
	text += timeLine( 2, "clocks, scripting", ms( timers.sim_scripting.average() ) );
	text += timeLine( 2, "environment", ms( timers.sim_environment.average() + timers.sim_precipitation.average() ) );
	text += timeLine( 2, "vehicles (physics, ai)", ms( timers.sim_dynamics.average() ) );
	text += vehicleTimes();
	text += timeLine( 2, "secondary steps", ms( timers.sim_secondary.average() ) );
	text += timeLine( 2, "trains (cabs)", ms( timers.sim_trains.average() ) );
	text += timeLine( 2, "events", ms( timers.sim_events.average() ) );
	text += timeLine( 2, "lights", ms( timers.sim_lights.average() ) );
	text += timeLine( 2, "commands", ms( timers.sim_commands.average() ) );
	text += timeLine( 2, "ui panels, tooltips (50 Hz)", ms( timers.sim_ui.average() ) );
	text += timeLine( 2, "camera", ms( timers.sim_camera.average() ) );
	text += timeLine( 2, "rest", ms( simulation - simulationparts ) );
	text += timeLine( 1, "sounds", ms( timers.loop_audio.average() ) );
	text += timeLine( 1, "particles", ms( timers.loop_particles.average() ) );
	text += timeLine( 1, "renderer update", ms( timers.loop_renderer_update.average() ) );
	text += timeLine( 1, "terrain streaming", ms( timers.loop_terrain.average() ) );
	text += timeLine( 1, "tasks", ms( timers.loop_tasks.average() ) );
	text += timeLine( 1, "render", ms( render ) );
	text += timeLine( 1, "swap", ms( swap ) );
	text += timeLine( 1, "rest", ms( mainloop - loopparts ) );
	return text;
}

} // namespace

void opengl46_renderer::updateDebugInfo()
{
	// the debug data, in sections for the panel. info_times() and info_stats() hold the same, joined
	m_debugsections.clear();
	Update_Memory_Info();
	m_debugsections.emplace_back("CPU: main loop", mainLoopTimes(), true);
	m_debugsections.emplace_back("Render: cpu / gpu by part", framePartTimes(), true);
	m_debugsections.emplace_back("GPU steps", gpuStepTimes(), false);
	auto scenetext { sceneStatistics() };
	auto culltext { cullStatistics() };
	m_debugsections.emplace_back("Scene statistics", std::move( scenetext ), false);
	m_debugsections.emplace_back("GPU culling", std::move( culltext ), false);
	m_debugsections.emplace_back("Memory", m_memorytext, true);

	// the parts of the sections start with a line break here and there, and end with one or not
	for( auto &section : m_debugsections ) {
		auto &text { section.text };
		text.erase( 0, text.find_first_not_of( '\n' ) == std::string::npos ? text.size() : text.find_first_not_of( '\n' ) );
		while( ( false == text.empty() ) && ( text.back() == '\n' ) ) { text.pop_back(); }
	}
	// the same joined, the first three sections times, the others statistics
	m_debugtimestext.clear();
	m_debugstatstext.clear();
	for( std::size_t index = 0; index < m_debugsections.size(); ++index ) {
		auto &target { index < 3 ? m_debugtimestext : m_debugstatstext };
		target += ( target.empty() ? "" : "\n" ) + m_debugsections[ index ].title + ":\n" + m_debugsections[ index ].text;
	}
}

std::string opengl46_renderer::framePartTimes()
{
	// the parts of the frame of the renderer, cpu and gpu side by side. the gpu ones follow one another and add up to the frame;
	// while the gpu waits for the cpu, the wait goes to the part drawn next
	std::string text;
	text += timeLine( 0, "part", "    cpu      gpu  ms" );
	auto const &gpuparts { m_gputimeline.result() };
	auto cputotal { 0.f };
	for( auto const &part : m_cputimeline.parts ) {
		cputotal += part.time;
		std::string gpu { "        -" };
		for( auto const &gpupart : gpuparts ) {
			if( std::strcmp( gpupart.name, part.name ) == 0 ) {
				gpu = "  " + ms( static_cast<double>( gpupart.time ) / 1000000.0, 3 );
				break;
			}
		}
		text += timeLine( 1, part.name, ms( part.time ) + gpu );
	}
	// parts the gpu measured and the cpu didn't, if any
	for( auto const &gpupart : gpuparts ) {
		if( false == m_cputimeline.time( gpupart.name ).has_value() ) {
			text += timeLine( 1, gpupart.name, "      -  " + ms( static_cast<double>( gpupart.time ) / 1000000.0, 3 ) );
		}
	}
	text += timeLine(
		0, "total",
		ms( cputotal ) + "  " + ( gpuparts.empty() ? std::string{ "      -" } : ms( static_cast<double>( m_gputimeline.total() ) / 1000000.0, 3 ) ) );
	text += "\n";
	text += timeLine( 0, "cpu of the passes", "" );
	text += timeLine( 1, std::format( "colour ({} sectors)", m_cellqueue.size() ), ms( Timer::subsystem.gfx_color.average() ) );
	if( Global.gfx_shadowmap_enabled ) {
		text += timeLine( 1, "shadows", ms( Timer::subsystem.gfx_shadows.average() ) );
	}
	if( Global.gfx_envmap_enabled ) {
		text += timeLine( 1, "reflections", ms( Timer::subsystem.gfx_reflections.average() ) );
	}
	text += timeLine( 1, "ui", ms( Timer::subsystem.gfx_gui.average() ) );
	if( m_gllasttime ) {
		text += timeLine( 0, "gpu frame (query)", ms( static_cast<double>( m_gllasttime / 1000ULL ) / 1000.0, 3 ) );
	}
	return text;
}

std::string opengl46_renderer::gpuStepTimes()
{
	// the steps below are timed each on its own on the gpu and can hold the tail of the work before them
	std::string text;
	if (auto const clusterstime = m_clusterstimer.result(); clusterstime.has_value())
		text += " clusters: " + to_string(static_cast<double>(*clusterstime) / 1000000.0, 3) + " ms\n";
	if (auto const culltime = m_cullstimer.result(); culltime.has_value())
		text += " cull: " + to_string(static_cast<double>(*culltime) / 1000000.0, 3) + " ms\n";
	text += m_sky.info_times();
	text += m_weather.info_times();
	text += m_exposure.info_times();
	text += m_ao.info_times();
	text += m_cabprobe.info_times();
	text += m_instancecull.info_times();
	// the cullings of the other passes; the environment map is drawn now and then, its numbers are of its last update
	if( Global.gfx_gpucull_shadows ) {
		for( std::size_t cascade = 0; cascade < m_shadowcull.size(); ++cascade ) {
			text += m_shadowcull[ cascade ].info_times( std::format( "instance cull shadows {}", cascade + 1 ) );
		}
	}
	text += Light_Shadow_Cull_Info( true );
	if( Global.gfx_depthprepass_scene || m_contactshadowslast ) {
		if( auto const scenedepthtime = m_scenedepthtimer.result(); scenedepthtime.has_value() )
			text += " scene depth: " + to_string( static_cast<double>( *scenedepthtime ) / 1000000.0, 3 ) + " ms\n";
	}
	if( m_contactshadowslast ) {
		if( auto const contacttime = m_contactshadowstimer.result(); contacttime.has_value() )
			text += " contact shadows depth: " + to_string( static_cast<double>( *contacttime ) / 1000000.0, 3 ) + " ms\n";
	}
	if( Global.gfx_ssr > 0 ) {
		if( auto const historytime = m_ssrhistorytimer.result(); historytime.has_value() )
			text += " reflections, image of the frame: " + to_string( static_cast<double>( *historytime ) / 1000000.0, 3 ) + " ms\n";
	}
	if( Global.gfx_gpucull == 1 ) {
		auto const twophase { m_instancecull.two_phase() };
		text += m_hiz.info_times( twophase );
		if( auto const prepasstime = m_prepasstimer.result(); prepasstime.has_value() ) {
			text += " depth prepass: " + to_string( static_cast<double>( *prepasstime ) / 1000000.0, 3 ) + " ms";
			if( auto const firsttime { m_prepassfirsttimer.result() }; twophase && firsttime.has_value() )
				text += " (+" + to_string( static_cast<double>( *firsttime ) / 1000000.0, 3 ) + " ms of the instances drawn first)";
			text += "\n";
		}
	}
	text += m_localshadows.info_times();
	if( Global.gfx_shadow_sdsm )
		text += m_shadowfit.info_times();
	text += m_gpuparticles.info_times();
	if( DebugModeFlag )
		text += m_textures.info();
	return text;
}

std::string opengl46_renderer::sceneDepthStatistics() const
{
	if( ( false == Global.gfx_depthprepass_scene ) && ( false == m_contactshadowslast ) ) { return {}; }
	auto const cputime { to_string( m_scenedepthcputime, 2 ) };
	auto const beyondreach { m_scenebeyondreach > 0 ? std::format( ", {} beyond the contact shadows", m_scenebeyondreach ) : std::string{} };
	return m_scenereplayed ?
			std::format(
				" scene depth: {} of {} recorded parts in {} calls{}, cpu {} ms with the walk of the colour pass\n", m_sceneprepassdraws, m_scenerecordedparts,
				m_sceneprepasscalls, beyondreach, cputime ) :
			std::format( " scene depth: {} draws, cpu {} ms\n", m_scenedepthstats.drawcalls, cputime );
}

std::string opengl46_renderer::contactShadowStatistics() const
{
	if( Global.gfx_contactshadows <= 0 ) { return {}; }
	auto const *const belowhigh { Global.gfx_contactshadows == 2 ? "medium" : "low" };
	auto text { std::format( " contact shadows: {}", Global.gfx_contactshadows == 3 ? "high" : belowhigh ) };
	text += m_contactshadowslast ?
		std::format( ", rays {} m within {} m\n", to_string( Global.gfx_contactshadows_length, 2 ), to_string( Global.gfx_contactshadows_range, 0 ) ) :
		std::string{ ", off in this view\n" };
	return text;
}

std::string opengl46_renderer::sceneStatistics()
{
	// the cascades which kept the map of an earlier frame drew nothing in this one
	debug_stats shadows;
	for( std::size_t cascade = 0; cascade < m_shadowpass.size(); ++cascade ) {
		if( ( cascade >= sunCascades.state.kept.size() ) || ( false == sunCascades.state.kept[ cascade ] ) ) {
			shadows += m_shadowpass[ cascade ].draw_stats;
		}
	}

	// the cascades of the sun shadows: where they end and the size of a texel of their maps, fixed or fitted to the depth
	auto const shadowcascadestext { gfx::SunShadowsInfo( sunCascades.state, m_shadowbuffersize ) };

	// the lines which are there only with their setting on
	auto const scenedepthtext { sceneDepthStatistics() };
	auto const contactshadowstext { contactShadowStatistics() };

	auto const &colour { m_colorpass.draw_stats };
	// a count of the colour pass, of the shadows and both together
	auto const counted = []( int const Colour, int const Shadows ) { return std::format( "{:7} +{:7} ={:7}", Colour, Shadows, Colour + Shadows ); };
	auto text { std::format( "triangles: {:7}\n", static_cast<int>( m_geometry.primitives_count() ) ) };
	text += std::format( "vehicles:  {}\n", counted( colour.dynamics, shadows.dynamics ) );
	text += std::format( "models:    {}\n", counted( colour.models, shadows.models ) );
	text += std::format( "drawcalls: {}\n", counted( colour.drawcalls, shadows.drawcalls ) );
	text += std::format(
		" instanced:{} ({} batches)\n", counted( colour.instances, shadows.instances ), colour.instanced_drawcalls + shadows.instanced_drawcalls );
	text += scenedepthtext + contactshadowstext
		+ ( Global.gfx_cabprobe > 0 ? " " + m_cabprobe.info() + "\n" : std::string{} )
		+ ( SnowWakeLevel() > 0 ? " " + m_snowwake.Info() + "\n" : std::string{} )
		+ ( Global.gfx_skyvisibility > 0 ? " " + m_skyocclusion.info() + "\n" : std::string{} )
		+ ( Global.gfx_snow > 0 ? " " + m_snow.info() + "\n" : std::string{} )
		+ shadowcascadestext;
	text += std::format(
		" instance buffer: {} matrices, {} KiB\n", m_instancestream->used() / static_cast<GLsizeiptr>( sizeof( glm::mat4 ) ), m_instancestream->size() / 1024 );
	text += std::format( " model blocks: {}", model_ubo->updates() );
	text += model_ubo->streamed() ?
		std::format(
			", {}/{} KiB, streamed (waits {}, grown {})\n", model_ubo->stream()->used() / 1024, model_ubo->stream()->size() / 1024,
			model_ubo->stream()->waits() + m_instancestream->waits(), model_ubo->stream()->grows() + m_instancestream->grows() ) :
		std::string{ ", glBufferSubData\n" };
	if( m_drawblockstream && ( Global.gfx_gpucull == 1 ) && Global.gfx_gpucull_multidraw ) {
		text += std::format(
			" multi draw blocks: {}, {} KiB (waits {}, grown {})\n", m_drawblockstream->used() / static_cast<GLsizeiptr>( sizeof( gl::model_ubs ) ),
			m_drawblockstream->size() / 1024, m_drawblockstream->waits(), m_drawblockstream->grows() );
	}
	text += std::format(
		" inst-pool:{}/{} rej(noModel/lights/anim/animSubM): {}/{}/{}/{}\n", TAnimModel::s_instanceable_total, TAnimModel::s_classified_total,
		TAnimModel::s_rejected_no_pmodel, TAnimModel::s_rejected_lights, TAnimModel::s_rejected_animlist, TAnimModel::s_rejected_animated_submodel );
	text += std::format( " submodels:{}\n", counted( colour.submodels, shadows.submodels ) );
	text += std::format( " paths:    {}\n", counted( colour.paths, shadows.paths ) );
	text += std::format( " shapes:   {}\n", counted( colour.shapes, shadows.shapes ) );
	text += std::format( " traction: {:7}\n lines:    {:7}\nparticles: {:7}", colour.traction, colour.lines, colour.particles );
	text += std::format( "\nlights:    {:7} ({} over capacity), ", static_cast<int>( m_lights_lit ), m_lights_dropped );
	text += Global.gfx_lights_clustered ? std::string{ "clustered" } : std::format( "first {}", std::max( Global.DynamicLightCount, 0 ) );
	text += "\n" + m_locallights.info()
		+ m_localshadows.info()
		+ m_gpuparticles.info()
		+ m_windscreenwater.info();
	if( auto const cullstats = ( m_viewports.empty() || !( Global.gfx_lights_clustered || Global.gfx_lights_clusterheatmap ) ? std::nullopt : m_viewports.front()->clusters->stats() ) ) {
		text += std::format( "\ncluster lists: {}, overflow {} (peak {})", cullstats->index_count, cullstats->overflow_count, cullstats->overflow_peak );
	}
	return text;
}

std::string opengl46_renderer::cullStatistics()
{
	auto text { m_instancecull.info() };
	if( Global.gfx_gpucull_shadows ) {
		for( std::size_t cascade = 0; cascade < m_shadowcull.size(); ++cascade ) {
			if( false == m_shadowcull[ cascade ].ran() ) { continue; }
			m_shadowcull[ cascade ].collect();
			text += m_shadowcull[ cascade ].info( std::format( "gpu cull shadows {}", cascade + 1 ), false );
		}
	}
	text += Light_Shadow_Cull_Info( false );
	if( Global.gfx_gpucull == 1 ) {
		auto const &parts { m_cullparts };
		text +=
			"gpu cull, cpu by part: depth of the scene so far " + to_string( parts.scenedepth, 3 ) + ", depth pyramid " + to_string( parts.pyramid, 3 )
			+ ", culling " + to_string( parts.culling, 3 ) + ", walks and order " + to_string( parts.record, 3 ) + ", depth draws " + to_string( parts.depth, 3 )
			+ ", colour draws " + to_string( parts.colour, 3 ) + " ms\n";
		// all passes of the last frame
		auto const &walks { m_lastwalkcounts };
		text += std::format(
			"walks of the submodel trees in the frame: {} made ({} not kept), {} kept from earlier frames ({} groups), cpu {} ms; the draws put in order and sent, cpu {} ms\n",
			walks.walked, walks.changing, walks.reused, m_walkrecords.size(), to_string( walks.walktime, 3 ), to_string( walks.ordertime, 3 ) );
	}
	return text;
}

void opengl46_renderer::draw_debug_ui()
{
	if (false == gfx::debug_windows_any())
		return;

	if (gfx::debug_window("Headlight config"))
	{
		if (ImGui::Begin("Headlight config", &gfx::debug_window("Headlight config")))
		{
			gfx::HeadlightsPanel(headlightConfig);
		}
		ImGui::End();
	}

	if (gfx::debug_window("Light clusters"))
	{
		if (ImGui::Begin("Light clusters", &gfx::debug_window("Light clusters")))
		{
			drawLightClusters();
		}
		ImGui::End();
	}

	if (gfx::debug_window("Sun shadows"))
	{
		if (ImGui::Begin("Sun shadows", &gfx::debug_window("Sun shadows")))
		{
			ImGui::Checkbox("cascades fitted to the depth of the view (gfx.shadow.sdsm)", &Global.gfx_shadow_sdsm);
			gfx::SunShadowsPanel(sunCascades.state, m_shadowbuffersize);
		}
		ImGui::End();
	}

	if (gfx::debug_window("Weather"))
	{
		if (ImGui::Begin("Weather", &gfx::debug_window("Weather")))
		{
			m_weather.draw_debug_ui();
		}
		ImGui::End();
	}

	if (gfx::debug_window("Particles"))
	{
		if (ImGui::Begin("Particles", &gfx::debug_window("Particles")))
		{
			gfx::ParticlesPanel(m_gpuparticles.info());
		}
		ImGui::End();
	}

	if (gfx::debug_window("Sky and exposure"))
	{
		if (ImGui::Begin("Sky and exposure", &gfx::debug_window("Sky and exposure")))
		{
			drawSkyAndExposure();
		}
		ImGui::End();
	}

	if (gfx::debug_window("Instance culling"))
	{
		if (ImGui::Begin("Instance culling", &gfx::debug_window("Instance culling")))
		{
			drawInstanceCulling();
		}
		ImGui::End();
	}

	drawPickBuffer();
}

void opengl46_renderer::drawLightClusters()
{
	ImGui::Checkbox("clustered lights (off: the first dynamiclights headlights)", &Global.gfx_lights_clustered);
	ImGui::Checkbox("heatmap", &Global.gfx_lights_clusterheatmap);
	ImGui::Checkbox("beams of vehicle headlights (gfx.lights.headlights)", &Global.gfx_lights_headlights);
	if (auto const &clusters{m_viewports.front()->clusters})
	{
		auto const read{clusters->stats()};
		gfx::ClusterStats const stats{read ? gfx::ClusterStats{read->index_count, read->overflow_count, read->overflow_peak} : gfx::ClusterStats{}};
		gfx::LightClustersPanel(clusters->params(), m_lights_lit, m_lights_dropped, read ? &stats : nullptr);
	}
	ImGui::Separator();
	m_locallights.draw_debug_ui();
	ImGui::Separator();
	m_localshadows.draw_debug_ui();
	ImGui::Separator();
	gfx::ContactShadowsPanel();
}

void opengl46_renderer::drawSkyAndExposure()
{
	m_sky.draw_debug_ui();
	gfx::SunAndMoonPanel();
	ImGui::Separator();
	m_exposure.draw_debug_ui();
	ImGui::Separator();
	gfx::AmbientOcclusionPanel(!m_viewports.empty() && m_viewports.front()->ssao_tex != nullptr);
	m_cabprobe.draw_debug_ui();
	ImGui::Separator();
	m_skyocclusion.draw_debug_ui();
	ImGui::Separator();
	m_ssr.draw_debug_ui(nullptr);
}

void opengl46_renderer::drawInstanceCulling()
{
	gfx::InstanceCullingPanel(m_drawblockstream != nullptr);
	if (Global.gfx_contactshadows > 0)
		ImGui::TextUnformatted("(drawn anyway for the contact shadows, gfx.contactshadows)");
	ImGui::Checkbox("walk the scene once for its depth and colour, drawing both from a record (gfx.depthprepass.replay)", &Global.gfx_depthprepass_replay);
	gfx::GrassPanel();
	auto info{m_instancecull.info()};
	if (Global.gfx_gpucull_shadows)
	{
		for (std::size_t cascade = 0; cascade < m_shadowcull.size(); ++cascade)
		{
			if (m_shadowcull[cascade].ran())
				info += m_shadowcull[cascade].info(std::format("gpu cull shadows {}", cascade + 1), false);
		}
	}
	info += Light_Shadow_Cull_Info(false);
	if (!info.empty())
		ImGui::TextUnformatted(info.c_str() + 1);
}

void opengl46_renderer::drawPickBuffer() const
{
	if (false == gfx::debug_window("Pickbuffer"))
		return;

	ImGui::SetNextWindowSize(ImVec2S(400, 400));
	if (ImGui::Begin("Pickbuffer", &gfx::debug_window("Pickbuffer")) && m_pick_tex) {
		ImGui::Image((ImTextureID)(intptr_t)(m_pick_tex->id), ImGui::GetContentRegionAvail(), ImVec2(0, 1.0), ImVec2(1.0, 0));
	}
	ImGui::End();
}

bool opengl46_renderer::Debug_Ui_State(std::optional<bool> param)
{
    // all the debug windows at once; each also has its own item in Windows > Renderer
    if (param.has_value()) {
        gfx::debug_windows_all(*param);
    }
    debug_ui_active = gfx::debug_windows_any();
    return debug_ui_active;
}

// debug performance string
std::string const &opengl46_renderer::info_times() const
{

	return m_debugtimestext;
}

std::vector<gfx_renderer::info_section> const &opengl46_renderer::info_sections() const
{
	return m_debugsections;
}

std::string const &opengl46_renderer::info_stats() const
{

	return m_debugstatstext;
}

std::string opengl46_renderer::Light_Shadow_Cull_Info(bool const Times)
{
	std::string text;
	if (Global.gfx_gpucull == 0)
		return text;
	// the maps are drawn now and then, the numbers are of the last drawing of each
	auto const add = [&](std::vector<std::unique_ptr<opengl46_instance_cull>> &Culls, bool const Enabled, std::string const &Label) {
		if (false == Enabled)
			return;
		for (std::size_t idx = 0; idx < Culls.size(); ++idx)
		{
			if (!Culls[idx] || (false == Culls[idx]->ran()))
				continue;
			if (Times)
			{
				text += Culls[idx]->info_times(std::format("instance cull {} {}", Label, idx + 1));
			}
			else
			{
				Culls[idx]->collect();
				text += Culls[idx]->info(std::format("gpu cull {} {}", Label, idx + 1), false);
			}
		}
	};
	add(m_headlightcull, Global.gfx_gpucull_shadows_headlights, "headlight shadows");
	add(m_lampcull, Global.gfx_gpucull_shadows_lamps, "lamp shadows, scenery");
	return text;
}
