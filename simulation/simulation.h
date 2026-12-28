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
#include "model/ResourceManager.h"

#ifdef WITH_LUA
#include "scripting/lua.h"
#endif

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

// the tables of the scenery are only named here, and so is the region: most of the program includes this header. a file which uses one of
// them includes the header of its class (Events: world/Event.h, Paths: world/Track.h, Region: scene/scene.h...)
class path_table;
class traction_table;
class sound_table;
namespace scene {
struct layer_context;
class basic_region;
}

namespace bufferstop {
struct notice;
}
namespace derailment {
struct notice;
}

namespace simulation {

namespace region_release {
struct region_state;
}
// simulation/simulationstateserializer.h. only named here: most of the program includes this header, and a change of the loader of the
// scenery isn't to compile it all again
class state_serializer;
struct deserializer_state;
struct released_region;

class state_manager {

public:
// constructors
    state_manager();
// destructor
    ~state_manager();
// methods
    void
        init_scripting_interface() const;
    // legacy method, calculates changes in simulation state over specified time
    void
        update( double Deltatime, int Iterationcount );
    void
        update_clocks() const;
    void
        update_scripting_interface();
    // process input commands
    void
        process_commands();
 	// create model from node string
	TAnimModel *
	    create_model(const std::string &src, const std::string &name, const glm::dvec3 &position, scene::layer_handle Layer = null_handle);
	// places the vehicles, given as their node statements, as a trainset on the path. returns: the vehicles made
	std::vector<TDynamicObject *>
	    insert_trainset(std::string const &Name, TTrack *Path, double const Offset, std::string const &Consist, bool const Reversed = false);
	// places the trainsets of the definition, written as in a scenery file (trainset ... endtrainset), at the start of the next
	// update of the simulation. a script can ask for it while the vehicles are being updated, or while the scenery loads
	void
	    queue_trainsets(std::string Definition);
	// create eventlauncher from node string
	TEventLauncher *
	    create_eventlauncher(const std::string &src, const std::string &name, const glm::dvec3 &position);
	// creates model instances defined by an include directive placed in the scenery editor
	std::pair<int, int>
	    preview_include(std::string const &Directive, scene::layer_context const &Context, scene::layer_handle Layer, scene::instance_handle Instance);
	// replaces models shown for specified include with the ones defined by its current directive. Retired: receives
	// the replaced models made by the editor. they're out of the scene already, but the renderer can still hold on
	// to them for a few frames; pass them to Instances.purge() afterwards
	std::pair<int, int>
	    rebuild_include(scene::instance_handle Instance, std::vector<TAnimModel *> &Retired);
	// delete TAnimModel instance
	void
	    delete_model(TAnimModel *model) const;
	// the same for a model no event and no track can refer to, as the game makes it by itself (a deer, a part of the catenary): these
	// are deleted many at a time while driving, and going through all the events and all the tracks for each would be felt
	void
	    delete_unreferenced_model(TAnimModel *model) const;
	// gives TAnimModel instance another name; empty text leaves it without one. returns: false if another instance uses the name
	bool
	    rename_model(TAnimModel *model, std::string const &name) const;
	// delete TEventLauncher instance
	void
	    delete_eventlauncher(TEventLauncher *launcher) const;
	// starts deserialization from specified file, returns context pointer on success, throws otherwise
	std::shared_ptr<deserializer_state>
	    deserialize_begin(std::string const &Scenariofile);
	// whether a scenery was begun in this run: its vehicles, tracks and events stay to the end of the program, also when its load was
	// cut off, so no other one can be loaded cleanly after it
	bool
	    scenery_begun() const {
		return m_scenerybegun; }
	// continues deserialization for given context, amount limited by time, returns true if needs to be called again
	bool
	    deserialize_continue(std::shared_ptr<deserializer_state> state);
	// with world.regions: loads the regions of the logic the vehicles came near
	void
	    update_regions( double const Deltatime );
	// with world.regions: the groups of regions loaded after the start of a scenery loaded by regions, nullopt for one loaded whole
	std::optional<std::vector<std::vector<std::uint64_t>>> const &
	    late_regions() const;
	// with world.regions: the regions of the logic let go of, with what they keep
	std::map<std::uint64_t, released_region> const &
	    released_regions() const;
	// with world.regions: lets go of again the regions a snapshot had let go of (state_serializer::release_restored())
	void
	    release_restored( std::map<std::uint64_t, region_release::region_state> States );
    // stores class data in specified file, in legacy (text) format
    void
        export_as_text( std::string const &Scenariofile ) const;
    // the vehicle derailed: the log, the black box, the test mode, and the scenery which asked for it. the scenery's
    // memory cells __simulation.derailment and <vehicle>:derailed get the notice (derailment::cell_text(), value 1 the
    // speed [km/h], value 2 the code of the cause) at once, then its events of those names run, the vehicle their
    // activator. __simulation.derailment holds the last derailment of a frame, its event runs once, for the first:
    // an event of one vehicle reads the cell of that vehicle. a scenery declares those it wants: nothing is made at the
    // start, where a node made would take a draw of the random numbers and change every run
    void
        report_derailment( TDynamicObject const &Vehicle, derailment::notice const &Notice ) const;
    // name of the memory cell and of the event of a derailment of any vehicle
    static constexpr std::string_view derailment_name { "__simulation.derailment" };
    // the vehicle hit a buffer stop (physics/bufferstop.h): the scenery's memory cells __simulation.bufferstop and
    // <track>:bufferstop get the notice (bufferstop::cell_text(), value 1 the speed [km/h], value 2 the code of the
    // outcome) at once, then its events of those names run, the vehicle their activator. as for a derailment, the
    // scenery declares those it wants, nothing is made otherwise
    void
        report_buffer_stop( TDynamicObject const &Vehicle, bufferstop::notice const &Notice ) const;
    // name of the memory cell and of the event of a hit on any buffer stop
    static constexpr std::string_view bufferstop_name { "__simulation.bufferstop" };
    // the vehicle ran through the switch (world/switchfork.h) at the Speed [km/h]: the scenery which asked for it. its
    // memory cell __simulation.runthrough gets "<switch> <vehicle>", value 1 the speed, value 2 the way the blades were
    // pushed over to, then its event of that name runs, the vehicle its activator. the events <switch>:forced+ and
    // <switch>:forced- of the scenery run as they always did. as with the derailment, nothing is made at the start
    void
        report_run_through( TTrack const &Switch, TDynamicObject const &Vehicle, double Speed ) const;
    static constexpr std::string_view run_through_name { "__simulation.runthrough" };

private:
// methods
    // places the trainsets queued since the last update
    void
        place_queued_trainsets();
// members
    std::unique_ptr<state_serializer> m_serializer;
    bool m_scenerybegun { false };
    std::vector<std::string> m_queuedtrainsets; // definitions of the trainsets to be placed at the next update
    struct {
        std::shared_ptr<TMemCell> weather;
        std::shared_ptr<TMemCell> time;
        std::shared_ptr<TMemCell> date;
        // the weather report last written to __simulation.metar, to tell when something else changed it
        std::string metar;
    } m_scriptinginterface;
};

// passes specified sound to all vehicles within range as a radio message broadcasted on specified channel
// the Sender: the vehicle whose event or driver sends the message, if any; in a multiplayer session only the player who drives it
// passes the message on to the others, who run the same event themselves
void radio_message( sound_source *Message, int const Channel, TDynamicObject const *Sender = nullptr );

extern state_manager State;
extern event_manager Events;
extern memory_table Memory;
extern path_table Paths;
extern road_table Roads;
extern sweep_table Sweeps;
extern junction_table Junctions;
extern roadpoint_table Roadpoints;
extern TrackPointTable TrackPoints;
extern powerline_table PowerLines;
extern powerpole_table PowerPoles;
extern traction_table Traction;
extern powergridsource_table Powergrid;
extern instance_table Instances;
extern vehicle_table Vehicles;
extern train_table Trains;
extern light_array Lights;
#ifdef WITH_LUA
extern lua Lua;
#endif

extern scene::basic_region *Region;
extern TTrain *Train;

extern bool is_ready;

// the smoke and the snow in the air
particle_manager &particles();

} // simulation

//---------------------------------------------------------------------------
