/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "model/TextModelsAhead.h"

#include "model/MdlMngr.h"
#include "utilities/Globals.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "world/trees/treeclassic.h"
#include "world/trees/treepool.h"

#include <atomic>
#include <condition_variable>
#include <deque>
#include <format>
#include <map>
#include <mutex>
#include <set>
#include <thread>
#include <utility>

namespace text_models_ahead {

namespace {

enum class stage {
	queued, // waits for a worker
	parsing, // a worker parses it
	parsed, // done: the model, or none if its parse failed
	taken // by the load, or by nobody as it came before a worker took it
};

struct entry {
	stage state { stage::queued };
	std::unique_ptr<ParsedTextModel> parsed;
};

struct ahead_state {
	std::mutex mutex;
	std::condition_variable queued; // wakes the workers
	std::condition_variable parsed; // wakes the thread waiting for a model
	// by their text files, and whether they're the models of vehicles (the dynamic flag of TModel3d::LoadFromTextFile())
	using model_key = std::pair<std::string, bool>;
	std::map<model_key, entry> models;
	std::deque<model_key> queue;
	bool reading { false }; // the reader still reads the scenery
	std::atomic<bool> stop { false };
	std::vector<std::jthread> threads;
	// of the load: the models taken parsed, those waited for, those the load parsed itself as no worker had them yet
	std::size_t taken { 0 };
	std::size_t waited { 0 };
	std::size_t passed { 0 };
	std::string unread; // why the reader couldn't read the scenery, logged at the end of the load (Stop())

	ahead_state() = default;
	ahead_state( ahead_state const & ) = delete;
	ahead_state &operator=( ahead_state const & ) = delete;
	// the threads of a load which didn't end are stopped before they're joined
	~ahead_state() {
		{
			std::scoped_lock lock { mutex };
			stop = true;
		}
		queued.notify_all();
		threads.clear(); }
};

ahead_state &ahead() {
	static ahead_state kept;
	return kept;
}

// the settings the reader reads the scenery with, taken on the thread which loads it before the load starts: a config block of the
// scenery may change them on that thread while the reader reads
struct ReadSettings {
	std::string path; // Global.asCurrentSceneryPath
	bool traction; // Global.bLoadTraction
	bool classicTrees; // Global.treegenx_classic
	bool textFirst; // Global.priorityLoadText3D
	bool ng3d; // Global.modelformat_eu07m
	bool vehiclesOnly; // a test run without the assets: it leaves out the models of the scenery with no name, most of them, and the
	                   // few it loads are parsed by the load
};

// the text file of the model a token of the scenery names, as TModelsManager::GetModel() and TModel3d::LoadFromFile() find it; none
// for another token, a tree of TreeGenX or a model with a binary file
std::string text_file_named(std::string const &Token, ReadSettings const &Settings) {
	if( auto const extension { ToLower( Token.substr( Token.size() - std::min<std::size_t>( Token.size(), 4 ) ) ) };
	    ( extension != ".t3d" ) && ( extension != ".e3d" ) ) {
		return {};
	}
	auto name { Token };
	erase_extension( name );
	name = ToLower( name );
	if( name.starts_with( trees::pool_folder ) ) {
		return {};
	}
	auto const file { TModelsManager::find_on_disk( name, Settings.ng3d ) };
	return file.empty() ? std::string {} : TModel3d::TextFileParsed( file, Settings.textFirst, Settings.ng3d );
}

// queues the model of the text file for a worker, once a load
void queue(std::string File, bool const Dynamic) {
	auto &state { ahead() };
	std::scoped_lock lock { state.mutex };
	ahead_state::model_key key { std::move( File ), Dynamic };
	if( state.models.try_emplace( key ).second ) {
		state.queue.push_back( std::move( key ) );
		state.queued.notify_one();
	}
}

// the key of the model of a cab (cab0model: ... cab2model:, the engine room as cab0): that model is loaded when the cab is entered
// (TTrain::InitializeCab()), after the load, the cab of the player's vehicle too (driver_mode::enter()), not with the scenery
bool cab_model_key(std::string const &Token) {
	auto const key { ToLower( Token ) };
	return key.starts_with( "cab" ) && key.ends_with( "model:" );
}

// queues the text models the .mmd file of a vehicle names: its body, its low poly interior, its attachments
// (TDynamicObject::loadModelsSection()), from the folder of the vehicle; not its cabs
void read_vehicle(std::string const &Name, std::string Folder, std::string Skin, std::string Type, ReadSettings const &Settings) {
	replace_slashes( Folder );
	replace_slashes( Skin );
	replace_slashes( Type );
	auto const basedir { std::string { paths::dynamic } + Folder + "/" };
	// opened as TDynamicObject::LoadMMediaFile() opens it, with the same parameters
	cParser parser { "include " + Type + ".mmd " + Name + " " + Type + " " + Skin + " end", cParser::buffer_TEXT, basedir, true, std::vector<std::string> {}, true };
	auto const &state { ahead() };
	for( auto token { parser.getToken<std::string>() }; ( false == token.empty() ) && ( false == state.stop ); token = parser.getToken<std::string>() ) {
		if( cab_model_key( token ) ) {
			// the model of the cab, which follows
			parser.getToken<std::string>();
			continue;
		}
		replace_slashes( token );
		if( token.ends_with( '#' ) ) {
			// a model with many replaceable textures
			token.pop_back();
		}
		erase_leading_slashes( token );
		if( auto file { text_file_named( basedir + token, Settings ) }; false == file.empty() ) {
			queue( std::move( file ), true );
		}
	}
}

// reads the scenery as the load reads it, with no side effects, and queues the text models it names, and those of its vehicles
void read(std::string const &Scenery, ReadSettings const &Settings) {
	std::vector<RecordedLog> discarded; // what the load logs itself
	LogRecording const recording { &discarded };
	std::string unread; // why the scenery couldn't be read ahead
	ReportFilesInAnotherCase( false );
	cParser::ReadAhead( true );
	try {
		cParser parser { Scenery, cParser::buffer_FILE, Settings.path, Settings.traction };
		if( Settings.classicTrees ) {
			parser.rewriteIncludes( []( std::string const &File, std::vector<std::string> const &Parameters ) {
				return trees::classic_tree_text( File, Parameters, trees::pool_settings {} ); } );
		}
		auto const &state { ahead() };
		std::set<std::string, std::less<>> vehicles; // the .mmd files read, with their folders and skins
		std::string previous;
		// to the first empty token, as the load reads it
		for( auto token { parser.getToken<std::string>() }; ( false == token.empty() ) && ( false == state.stop ); token = parser.getToken<std::string>() ) {
			if( token == "dynamic" ) {
				// node ... <name> dynamic <folder> <skin> <type> (state_serializer::deserialize_dynamic())
				auto folder { parser.getToken<std::string>() };
				auto skin { parser.getToken<std::string>() };
				auto type { parser.getToken<std::string>() };
				if( vehicles.insert( std::format( "{} {} {} {}", previous, folder, skin, type ) ).second ) {
					read_vehicle( previous, std::move( folder ), std::move( skin ), std::move( type ), Settings );
				}
			}
			else if( token == "sky" ) {
				// the model the sky section names isn't loaded (state_serializer::deserialize_sky(), environment/sky.cpp)
				parser.getToken<std::string>();
			}
			else if( false == Settings.vehiclesOnly ) {
				if( auto file { text_file_named( token, Settings ) }; false == file.empty() ) {
					queue( std::move( file ), false );
				}
			}
			previous = std::move( token );
		}
	}
	// any fault of the reading, which mustn't end the game from this thread
	catch( std::exception const &Error ) { // NOSONAR: cpp:S1181 - every exception has to stop here, not only those of the parser
		// what can't be read ahead is parsed by the load itself
		unread = Error.what();
	}
	cParser::ReadAhead( false );
	ReportFilesInAnotherCase( true );
	auto &state { ahead() };
	std::scoped_lock lock { state.mutex };
	// logged by the thread which loads the scenery, at the end of the load, not at whatever time this one gets to it
	state.unread = std::move( unread );
	state.reading = false;
	state.queued.notify_all();
}

// parses the queued models one by one, till the scenery is read and none is left, or the load is over
void work() {
	auto &state { ahead() };
	std::unique_lock lock { state.mutex };
	while( true ) {
		state.queued.wait( lock, [ &state ]() { return state.stop || ( false == state.queue.empty() ) || ( false == state.reading ); } );
		if( state.stop || state.queue.empty() ) {
			return;
		}
		auto const key { std::move( state.queue.front() ) };
		state.queue.pop_front();
		state.models[ key ].state = stage::parsing;
		lock.unlock();
		auto parsed { TModel3d::ParseAhead( key.first, key.second ) };
		lock.lock();
		auto &model { state.models[ key ] };
		model.parsed = std::move( parsed );
		model.state = stage::parsed;
		state.parsed.notify_all();
	}
}

} // namespace

void Start(std::string const &Scenery) {
	Stop();
	auto &state { ahead() };
	{
		std::scoped_lock lock { state.mutex };
		state.stop = false;
		state.reading = true;
	}
	ReadSettings settings { Global.asCurrentSceneryPath, Global.bLoadTraction, Global.treegenx_classic, Global.priorityLoadText3D,
	                         Global.modelformat_eu07m, Global.test.skip_assets() };
	state.threads.emplace_back( [ Scenery, Settings = std::move( settings ) ]() { read( Scenery, Settings ); } );
	// the thread which loads the scenery has a processor of its own
	auto const workers { std::max( std::thread::hardware_concurrency(), 2u ) - 1 };
	for( unsigned int idx = 0; idx < workers; ++idx ) {
		state.threads.emplace_back( []() { work(); } );
	}
}

void Stop() {
	auto &state { ahead() };
	{
		std::scoped_lock lock { state.mutex };
		state.stop = true;
		state.queue.clear();
	}
	state.queued.notify_all();
	state.threads.clear();
	std::scoped_lock lock { state.mutex };
	if( false == state.unread.empty() ) {
		WriteLog( std::format( "Text models: the scenery can't be read ahead, the load parses them itself: {}", state.unread ), logtype::model );
		state.unread.clear();
	}
	if( false == state.models.empty() ) {
		WriteLog( std::format( "Text models parsed ahead: {} of {} named taken ({} waited for), {} parsed by the load itself", state.taken, state.models.size(), state.waited, state.passed ), logtype::model );
	}
	state.models.clear();
	state.taken = 0;
	state.waited = 0;
	state.passed = 0;
}

std::unique_ptr<ParsedTextModel> Take(std::string const &File, bool const Dynamic) {
	using enum stage;
	auto &state { ahead() };
	std::unique_lock lock { state.mutex };
	ahead_state::model_key const key { File, Dynamic };
	auto const lookup { state.models.find( key ) };
	if( ( lookup == state.models.end() ) || ( lookup->second.state == taken ) ) {
		return nullptr;
	}
	auto &model { lookup->second };
	if( model.state == queued ) {
		// no worker took it yet: parsed by the caller, which needs it now
		std::erase( state.queue, key );
		model.state = taken;
		++state.passed;
		return nullptr;
	}
	if( model.state == parsing ) {
		++state.waited;
	}
	state.parsed.wait( lock, [ &model ]() { return model.state == parsed; } );
	model.state = taken;
	++state.taken;
	return std::move( model.parsed );
}

} // namespace text_models_ahead
