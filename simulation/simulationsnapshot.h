/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <fstream>
#include <functional>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include "simulation/regionrelease.h"
#include "utilities/functionref.h"

class cParser;
namespace junction_signals {
struct LaneMemory;
}
namespace bufferstop {
struct state;
}
namespace road_busstop {
struct service_memory;
}
namespace track_buckle {
struct shape;
}

// snapshot of a running simulation (stage A of the saved game): a text file in the syntax of the scenery files, which
// names the scenery it was taken in and holds what changed since that scenery was loaded. loading one means loading the
// scenery the usual way and then putting the saved state over it.
// this file is the text itself: the entries, how they're written and read. what goes into them is in
// simulationsnapshotmover.cpp (the state of a vehicle's machinery) and simulationsnapshotworld.cpp (the rest)
namespace simulation::snapshot {

// version of the format, the name of the "snapshot" entry which starts the file. a reader takes the files of its own
// version and older ones. a newer one holds a state this reader would leave out without a word, so it's refused; forced, it's
// used for what is known, as unknown entries and keys are skipped.
// 2: what the events changed of the models, and what they showed or hid
// 3: the weather changed since the start, the lights and the radio of the cab, the couplers broken
// 4: the scenario with its trainsets
// 5: the places of the things without a name and of the tracks, the events used, the types of the vehicles
// 6: the orders of the roads the drivers go by, at the bays for the buses and at the junctions
inline constexpr int format_version{6};

// writes a number so that reading it back gives the very same value
std::string number_text(double Value);
// a single precision value takes fewer digits to come back the same
std::string number_text(float Value);
// reads a number written by number_text(), or any other the standard reads, not a number and the infinities among them: a value
// of an entry isn't taken from these (record::get(), text_numbers()). returns: empty if the text isn't a number
std::optional<double> text_number(std::string_view Text);
// a few numbers as one value, with commas between them, and back; a list with something else in it than finite numbers is refused
// whole, and comes back empty
std::string numbers_text(std::span<double const> Numbers);
std::vector<double> text_numbers(std::string_view Text);
// a number of the file as a whole number between Min and Max. returns: empty if it isn't one (not finite, a fraction,
// out of the range)
std::optional<int> whole_number(double Value, int Min, int Max);

// the values of the file the reader doesn't take: a number out of the range of what it's put into, a count past what
// the entry can hold, a text where a number is needed. a snapshot from a damaged or edited file mustn't put an index
// past the end of a table nor a count which takes forever, so each such value is left out (or brought into its range,
// where that's said) and told of here; the simulation collects them while a snapshot is put back, for the log
void refuse(std::string Text);
// the refusals told of since the last call, in their order. a damaged file can give a great many: past the first
// hundred only their number is kept, given as the last line
std::vector<std::string> take_refusals();

// one entry of a snapshot: "<type> <name> <key> <value> <key> <value> ... end<type>". the values are single tokens,
// kept as text in the order of the file, so an entry read and written back comes out the same, whatever it holds
class record {

public:
	record() = default;
	record(std::string_view Type, std::string_view Name) : type(Type), name(Name) {}

	// adds the value, or replaces the one the key has
	template <typename Type_> record &set(std::string_view Key, Type_ const &Value);
	// the same for a few numbers as one value (numbers_text())
	record &set_numbers(std::string_view Key, std::span<double const> Numbers);
	// from now on set() only puts the key and the value away as they are, which takes a fraction of the time: the values are made into
	// text, and one replaces another of the same key, once the entry is written or something is looked for in it (settle()). until then
	// fields doesn't have them. for the state of the simulation, which the game waits for while the file is written on another thread
	void gather() { m_gathering = true; }
	// puts what was gathered into fields. an entry is used by one thread at a time, so it's done for one which is only read too
	void settle() const;
	// the value of the key, or nullptr
	std::string const *find(std::string_view Key) const;
	bool has(std::string_view Key) const { return find(Key) != nullptr; }
	// whether the entry has no value at all, gathered ones as well: fields.empty() is true for one with nothing but those
	bool empty() const
	{
		settle();
		return fields.empty();
	}
	// the value of the key in the type of Target, which stays as it is when the entry has no such key or the value
	// can't be read as that type (a whole number for a whole one, within the range of the type). a value which can't
	// be read is refused (refuse()). returns: true if Target was set
	template <typename Type_> bool get(std::string_view Key, Type_ &Target) const;
	// the same, for a value which has to be between Min and Max: one past them is refused
	template <typename Type_> bool get(std::string_view Key, Type_ &Target, Type_ Min, Type_ Max) const;
	// the same, but a value past Min or Max is brought to it, and that's told of (refuse())
	template <typename Type_> bool get_clamped(std::string_view Key, Type_ &Target, Type_ Min, Type_ Max) const;
	// the value of the key, or Fallback
	template <typename Type_> Type_ value(std::string_view Key, Type_ Fallback) const;
	// the value of the key between Min and Max, or Fallback
	template <typename Type_> Type_ value(std::string_view Key, Type_ Fallback, Type_ Min, Type_ Max) const;
	std::string text(std::string_view Key, std::string_view Fallback = {}) const;
	// the numbers of the key (text_numbers()): empty without it, and one with something else in it than finite numbers is refused whole
	std::vector<double> numbers(std::string_view Key) const;
	// tells of a value of the entry the reader didn't take, and why (refuse())
	void refuse(std::string_view Key, std::string_view Why) const;

	bool operator==(record const &Other) const;

	std::string type;
	std::string name;
	mutable std::vector<std::pair<std::string, std::string>> fields;

private:
	// what a gathered value is, for the text it's made into
	enum class kind : char {
		whole, // long long
		natural, // unsigned long long
		real, // double
		single, // float
		text,
		numbers // any number of doubles
	};
	void set_text(std::string_view Key, std::string Value);
	void put_away(std::string_view Key, kind Kind, void const *Data, std::size_t Size);
	template <typename Type_> void put_away_value(std::string_view Key, Type_ const &Value);

	bool m_gathering{false};
	mutable std::string m_gathered; // one after another: the length of the key, that of the value, the kind of it, the key, the value
};

// a count the entry gives of things it lists, each under a key of its own (the points of a table of a driver: "table"
// and "p0", "p1"...): a count past the number of keys of the entry can't be the count of what it lists, and is refused,
// as is one which isn't a whole number. returns: empty if the entry hasn't the key or its value is refused
std::optional<std::size_t> read_count(record const &Entry, std::string_view Key);
// an index the entry gives into a table of Size things: one past the end of the table is refused.
// returns: empty if the entry hasn't the key or its value is refused
std::optional<std::size_t> read_index(record const &Entry, std::string_view Key, std::size_t Size);

// the whole file: the entries in their order. the first one is the header, "snapshot <version> ... endsnapshot"
struct document {
	std::vector<record> records;
	// what the reader couldn't make sense of: the file is damaged or cut short. a document with problems isn't put
	// over a scenery unless that's forced (accepted())
	std::vector<std::string> problems;
	// what a reader should know, but which doesn't keep the document from being used: a file of an older version
	std::vector<std::string> warnings;
	// whether the entries added gather their values (record::gather())
	bool gathering{false};

	record &add(std::string_view Type, std::string_view Name);
	// the entries of the type, in the order of the file
	std::vector<record const *> of(std::string_view Type) const;
	// the first entry of the type with the name, or nullptr
	record const *find(std::string_view Type, std::string_view Name) const;
	record *find(std::string_view Type, std::string_view Name);
	// the header, or nullptr if the document doesn't start with one
	record const *header() const;
	// the version the header gives, 0 without a header
	int version() const;
};

// the document as text
void write(std::ostream &Output, document const &Document);
std::string to_text(document const &Document);
// reads the entries until the input ends
document read(cParser &Input);
document parse(std::string const &Text);
// reads the file; a file which can't be opened, or is larger than any the game writes, gives a document with that as its problem
inline constexpr std::uintmax_t largest_file{128U * 1024U * 1024U};
document load(std::string const &File);
// whether the document is to be put over the scenery: it has to start with a header, and to have no problems unless
// Force says to use what could be read of it all the same (--load-snapshot-force)
bool accepted(document const &Document, bool Force);
// the steps of write_file(): opens "<file>.tmp" for Output, and puts it in place of the file once it's written.
// returns: what went wrong, empty if nothing did
std::string open_temporary(std::string const &File, std::ofstream &Output);
std::string put_in_place(std::string const &File, std::ofstream &Output);
// in place of put_in_place(), for a write which didn't get to its end: closes "<file>.tmp" and removes it
void drop_temporary(std::string const &File, std::ofstream &Output);
// the entries of the file up to the one which makes it the types given, all of the file if some of them isn't in it: what a list of
// snapshots shows is at the start of them (capture()), and the rest is long. an entry which can't be read ends it, told in problems
document load_until(std::string const &File, std::span<std::string_view const> Types);
// writes the text Writer gives to the file, whole or not at all: to "<file>.tmp" first, which takes the place of the
// file only once it's all written. a write which fails leaves the file as it was, and no .tmp behind, also one ended by an
// exception, which goes on to the caller.
// returns: what went wrong, empty if nothing did
template <typename Writer_> std::string write_file(std::string const &File, Writer_ const &Writer)
{
	std::ofstream output;
	if (auto error{open_temporary(File, output)}; false == error.empty())
		return error;
	try
	{
		Writer(output);
	}
	catch (...)
	{
		drop_temporary(File, output);
		throw;
	}
	return put_in_place(File, output);
}
std::string write_file(std::string const &File, document const &Document);

// a thing of the scenery is named in a snapshot by its name where it has one of its own, which is the one the tables
// of the simulation find it by, and by its place in the table otherwise ("#12"): the tables are filled in the order
// of the scenery files, so the same scenery gives the same places
std::string reference(std::string_view Name, std::size_t Index, bool Foundbyname);
// the place in the table a reference gives, if it's of the "#12" kind
std::optional<std::size_t> reference_index(std::string_view Reference);

// a hash of names (FNV-1a, 64 bits), for the fingerprint of the scenery in the header: the snapshot remembers how many
// tracks, memory cells, events and vehicles the scenery had and a hash of their names, and a scenery which gives
// other numbers when the snapshot is loaded isn't the one it was taken in
class name_hash {

public:
	void add(std::string_view Name);
	std::uint64_t value() const { return m_hash; }
	// as text, 16 hexadecimal digits
	std::string text() const;

private:
	std::uint64_t m_hash{14695981039346656037ULL};
};

// the flags of a coupling a snapshot can give: every bit of the Coupling enum of the physics (physics/vehicletypes.h), from coupler
// (0x1) to power3x400v (0x400)
inline constexpr int coupling_flags_mask{0x7ff};

// what the vehicles of a snapshot are coupled to: for a vehicle and its end (0 front, 1 rear) the vehicle and the end
// on the other side, and the Coupling flags of what's joined
struct coupling_link {
	std::string vehicle;
	int end{0};
	std::string other;
	int otherend{0};
	int flags{0};

	bool operator==(coupling_link const &) const = default;
};

// what has to be done to the couplings of the scenery to get the ones of the snapshot: the links to part first, then
// the links to make. a link is listed once, by the vehicle and end which come first in the given lists
struct coupling_plan {
	std::vector<coupling_link> part;
	std::vector<coupling_link> join;
	// the links to set other flags on: joined to the same vehicle and end already, but by other means
	std::vector<coupling_link> change;
	// the links of the snapshot to vehicles which aren't in Present
	std::vector<coupling_link> missing;
	// the links of the snapshot which would close a ring of vehicles (a vehicle coupled to itself, or the last vehicle
	// of a consist to its first): a consist is a line, and the code which walks along one would never get to its end
	std::vector<coupling_link> refused;
};
// Current: the links as they are, each given from both of its ends or from one. Wanted: the same for the snapshot.
// Present: the names of the vehicles of the scenery which can be coupled as the snapshot has them. links of vehicles the
// snapshot says nothing of stay as they are, unless a vehicle of the snapshot needs the coupler at their other end. a
// vehicle left out of Present (one which stays where the scenery put it) is parted from the vehicles of the snapshot,
// and the links of the snapshot to it are missing
coupling_plan plan_couplings(std::vector<coupling_link> const &Current, std::vector<coupling_link> const &Wanted, std::vector<std::string> const &Present);
// the couplings of the vehicle entries ("coupler0", "coupler0end", "coupler0flags" and the same for 1), for
// plan_couplings(). an end other than 0 or 1, or flags which aren't those of a coupling, are refused (refuse()): that
// coupler is left out, as if the entry said nothing of it
std::vector<coupling_link> read_couplings(std::vector<record const *> const &Entries);

// how far a vehicle may be put from the place in the world its entry gives ("x", "y", "z") to be where the snapshot has
// it. further off, the track the entry names is another one now: the scenery changed since the snapshot was taken
inline constexpr double misplaced_distance{1.0};
// whether the vehicle, put at X Y Z, is where the entry has it. an entry without its place in the world can't tell, and
// is taken at its word; one with a place which isn't made of finite numbers isn't
bool placed_where_saved(record const &Entry, double X, double Y, double Z);
// what differs between the fingerprint of the scenery in the header of a snapshot (Saved) and the one of the scenery
// it's put over (Now): "tracks 812 (snapshot 811), names ...". returns: empty if they're the same
std::string fingerprint_changes(record const &Saved, record const &Now);
// with physics.fixedstep (simulation/fixedstep.h): the time the drawn frames gave which the frames of the simulation hadn't run
// yet when the snapshot was taken, kept in its header ("frameleftover"). a run loaded from it starts its frames from there, so
// that they fall between its drawn frames where they fell in the run the snapshot was taken in. at most this much [s], more
// than the accumulator keeps at the highest time speed
inline constexpr double longest_frame_leftover{60.0};
void set_frame_leftover(record &Header, double Leftover);
// the leftover the header keeps: 0 where it doesn't tell (a snapshot of an older simulator, or taken without
// physics.fixedstep), and for a value which can't be one, which is refused (refuse())
double frame_leftover(record const &Header);
// with world.regions: what a region let go of keeps of its objects (region_release::region_state), written into an entry and read
// back. the skins go by the names of their materials: Skinname gives the name of a handle (empty for none), Skinhandle the handle of a
// name. returns: empty if the entry doesn't hold a whole state, which is refused (refuse())
void write_region_state(record &Entry, region_release::region_state const &State, function_ref<std::string(int)> Skinname);
std::optional<region_release::region_state> read_region_state(record const &Entry, function_ref<int(std::string const &)> Skinhandle);
// the regions of the logic a session loaded after its start (world.regions), in groups each loaded at once, in the order they were
// loaded in. the tables of the scenery fill in that order, and the places in them ("#12") and the fingerprint hold only for a scenery
// loaded the same way, so a snapshot of a session loaded by regions keeps them in its header ("regions"), and a session which puts
// it over its scenery loads them again first. as text: "start", then "|" ahead of each group, its regions in hexadecimal parted by ","
std::string region_groups_text(std::vector<std::vector<std::uint64_t>> const &Groups);
// the groups the text gives. returns: nullopt where the text isn't such a list
std::optional<std::vector<std::vector<std::uint64_t>>> region_groups(std::string_view Text);
// a buffer stop at an end of a track which a vehicle met (physics/bufferstop.h, bufferstop::state::touched()): the
// entry "bufferstop" of the track has "end1" for the stop at its point 1 and "end2" for the one at its point 2, the
// numbers of what the stop went through: the stroke of its absorber, how far it slid, the crush of its frame, whether it
// was demolished, overrun or ridden up, the peak force, and the contact under way (what its buffers took in, their
// force and deflection, the body sliding). a stop no vehicle met has no key, as have the stops of the snapshots taken
// before they were kept: those come back as the scenery built them
void set_buffer_stop(record &Entry, int End, bufferstop::state const &State);
// the state the entry gives for the stop at the end (0 or 1) into State. returns: false, State as it was, without the
// key or for one refused (not eleven numbers, a negative depth)
bool read_buffer_stop(record const &Entry, int End, bufferstop::state &State);
// what a junction of roads keeps of a lane leading in (junction_node::gates(), world/Road.h): the entry "junction" of the junction has "lane1"
// for the first one, the numbers of the order its drivers have and of what its first vehicle was told: the speed, the sign shown, whether
// that vehicle goes on alone, whether it's told to wait, was let through, made its stop at the stop sign, how long it waited [s] and
// stands since it was let through [s], and what the traffic lights are to it: closed, decided, passing, the time of the red light [s]
void set_junction_lane(record &Entry, std::size_t Lane, junction_signals::LaneMemory const &Memory);
// what the entry gives for the lane (from 0) into Memory. returns: false, Memory as it was, without the key or for one refused (not
// twelve numbers, a sign there's none of, a time below zero, a speed no driver is told)
bool read_junction_lane(record const &Entry, std::size_t Lane, junction_signals::LaneMemory &Memory);
// the hit of an end of a vehicle on a buffer stop under way (track_end_contact of physics/vehicle.h): the vehicle entry
// has "bufferstop0" / "bufferstop1" for its front / rear end, the track of the stop, and "bufferstop0hit" with the
// end of the track, the speed at the first touch [km/h], the worst outcome so far (its code), the crush of the end of
// the vehicle in the hit, whether the log was told of it and whether the scenery is still to be. an end not in a hit
// has no keys, as have the vehicles of the snapshots taken before
struct buffer_stop_hit {
	std::string track; // the reference of the track
	int end{0}; // of the track: 0 its point 1, 1 its point 2
	double speed{0.0}; // [km/h]
	int worst{0}; // bufferstop::outcome
	double crush{0.0}; // [m]
	bool reported{false};
	bool pending{false};

	bool operator==(buffer_stop_hit const &) const = default;
};
void set_buffer_stop_hit(record &Entry, int Side, buffer_stop_hit const &Hit);
// the hit the entry gives for the end (0 front, 1 rear) of the vehicle. returns: empty without the keys or for values
// refused (an end of the track other than 0 or 1, an outcome which isn't one)
std::optional<buffer_stop_hit> read_buffer_stop_hit(record const &Entry, int Side);
// the damage of a switch run through from its frog end (world/switchfork.h): out of use for the rest of the run, its
// throws refused. the entry of the switch has "runthrough 1" for it, "runthroughtold 1" once the log told that a
// throw of it was refused, and "runthroughsplittold 1" once monitor told that a vehicle would split on it, which the log
// tells once each. a switch which wasn't run through has none of the keys, as have the switches of the snapshots taken
// before the damage was kept: those come back undamaged
struct switch_damage {
	bool runthrough{false};
	bool told{false}; // the log told a throw of it was (or, monitor, would be) refused
	bool splittold{false}; // monitor: the log told a vehicle running onto it from its points would split on it

	bool operator==(switch_damage const &) const = default;
};
void set_switch_damage(record &Entry, switch_damage const &Damage);
// the damage the entry gives; a refusal told of a switch which wasn't run through can't be, and is left out
switch_damage read_switch_damage(record const &Entry);
// the buckle of a track buckled or straightened during the game (world/TrackBuckle.h): the entry "trackbuckle" of the track has "amplitude",
// "length" and "centre" [m], a straightened one "amplitude 0" alone. the other tracks have no entry, as has every one of the snapshots
// taken before: those come back as the scenery has them
void set_buckle(record &Entry, track_buckle::shape const &Shape);
// the buckle the entry gives. returns: empty without a value or for one refused (larger or longer than a buckle can be)
std::optional<track_buckle::shape> read_buckle(record const &Entry);
// how far the stop in a bay for the buses got with its bus (road_busstop::service, world/RoadBusService.h): the entry "busstop" of the piece
// of road has "phase", what the bus is at (0: getting to its place, 1: standing its time, 2: waiting for a gap, 3: let out), and the times
// "settled", "stood", "waited", "idle" and "pause" [s]. a stop with no bus has no entry. the snapshots taken before have none, and a bus
// standing in a bay stands its time anew there
void set_bus_stop(record &Entry, road_busstop::service_memory const &Memory);
// returns: empty for a phase or a time refused (one no stop has), or without them
std::optional<road_busstop::service_memory> read_bus_stop(record const &Entry);
// a level crossing of a road (roadpoint_node, world/RoadPoint.h), as it was left by its last look at the rails: the entry "levelcrossing"
// has "closed", "hold", the time left for it to stay closed after the last train was seen [s], "look", the time left to the next look
// [s], and "seen <count>" with "seen<n>" for each rail vehicle near and "seen<n>at" for how far it was [m]. one getting closer closes
// the crossing, and it takes two looks to tell. the snapshots taken before have no such entry: their crossings start open
struct level_crossing {
	bool closed{false};
	double hold{0.0};
	double look{0.0};
	std::vector<std::pair<std::string, double>> seen; // the references of the vehicles (vehicle_reference())

	bool operator==(level_crossing const &) const = default;
};
void set_level_crossing(record &Entry, level_crossing const &Crossing);
// the crossing the entry gives. returns: empty without "closed", or for a time refused (one no crossing has). a vehicle with a
// distance which can't be one is left out
std::optional<level_crossing> read_level_crossing(record const &Entry);
// a point the cars of the road traffic appear at (roadpoint_node, world/RoadPoint.h): the entry "spawn" has "timer", the time left to its
// next car [s], "draws", how many random numbers it drew, and "cars <count>" with "car<n>" for each car of it on the road and
// "car<n>standing" for how long that has been standing still [s]. the cars themselves have the entries every vehicle has. the
// snapshots taken before have no such entry: their cars aren't put back, and the points send new ones
struct road_spawn {
	double timer{0.0};
	std::uint32_t draws{0};
	std::vector<std::pair<std::string, double>> cars; // the references of the vehicles (vehicle_reference())

	bool operator==(road_spawn const &) const = default;
};
void set_road_spawn(record &Entry, road_spawn const &Spawn);
// the point the entry gives. returns: empty for one without the timer, the draws or the cars, or with a time no point has
std::optional<road_spawn> read_road_spawn(record const &Entry);
// whether the state of the entry of a vehicle is of another type than the vehicle of its name is now (Type), so it means nothing to it.
// Left: the vehicle takes no state of the entry, whatever its type, as a car of the road traffic waiting at its spawn point. an entry
// without a type, of a snapshot taken before they were kept or of a vehicle gone from the simulation, has none to compare
bool of_another_type(record const &Entry, std::string_view Type, bool Left);
// whether the entry is of a car of the road traffic, one a spawn point puts on the road and takes back to its set: it has "traffic 1".
// a snapshot taken before that was kept has only the name the point gave the car, "<name of the point>:<number>"; Isspawn tells
// whether the scenery has a spawn point of the name given
bool of_road_traffic(record const &Entry, function_ref<bool(std::string const &)> Isspawn);
// the file to write in place of File, which is taken already: "<stem>_2<extension>", "<stem>_3<extension>"... the first
// one which isn't. returns: File itself if it isn't taken
std::string free_file(std::string const &File);

// a flank contact going on (physics.collisions new, vehicle/dynamic/flankzones.h): the vehicle of the entry and another one,
// after it in the table of the vehicles, at a switch with their bodies in each other. the log told of the contact when they
// met, and tells of it again when they part, with the most of it; the wheels of each may be climbing the rail over the
// window of EN 14363. the entry of the first vehicle has "flankcontacts <count>", and for each contact "flankcontact<n>" the
// other vehicle and "flankcontact<n>state" the numbers below. a vehicle in no contact has no keys for it, as have the
// vehicles of the snapshots taken before the contacts were kept: those meet anew, told of again
struct flank_contact {
	std::string other; // the reference of the other vehicle (vehicle_reference())
	double climb1{0.0}; // [m] the wheels of the vehicle of the entry climbed the rail over so far (flank::Climb)
	double climb2{0.0}; // the same of the other one
	double depth{0.0}; // the most they overlapped by [m]
	double force{0.0}; // the most force of the contact [N]
	double ratio1{0.0}; // the most Y / Q of each
	double ratio2{0.0};

	bool operator==(flank_contact const &) const = default;
};
void set_flank_contacts(record &Entry, std::vector<flank_contact> const &Contacts);
// the contacts the entry gives. a contact without the other vehicle, or with a state which isn't six numbers, finite and
// not below 0, is refused (refuse()) and left out
std::vector<flank_contact> read_flank_contacts(record const &Entry);

// the snapshots asked for on the command line of the simulator
struct command_line {
	struct save_request {
		double time{0.0}; // of the simulation, seconds since the scenery started (Timer::GetTime())
		std::string file;
	};
	std::string load; // --load-snapshot <file>: put over the scenery once it's loaded
	bool force{false}; // --load-snapshot-force: a damaged file is put over the scenery as far as it could be read
	std::vector<save_request> saves; // --snapshot-at <seconds> <file>, any number of them: written when the time comes
	std::string error; // what's wrong with the options; empty if nothing
};
// picks the snapshot options out of a command line (the first argument is the program), skipping the values of the
// other options the simulator takes
command_line parse_command_line(std::span<char const *const> Arguments);
// how many values follow an option of the simulator on its command line, for the parsers which pick out their own
int option_value_count(std::string_view Option);

// implementation of the templates

namespace detail {

template <typename Type_> std::string value_text(Type_ const &Value)
{
	using type = std::remove_cvref_t<Type_>;
	if constexpr (std::is_same_v<type, bool>)
		return Value ? "1" : "0";
	else if constexpr (std::is_enum_v<type>)
		return std::to_string(static_cast<long long>(Value));
	else if constexpr (std::is_integral_v<type>)
		return std::to_string(Value);
	else if constexpr (std::is_same_v<type, float>)
		return number_text(Value);
	else if constexpr (std::is_floating_point_v<type>)
		return number_text(static_cast<double>(Value));
	else
		return std::string(std::string_view(Value));
}

// whether the number fits a variable of the integer type: whole, and within its range
template <typename Integer_> bool fits_integer(double const Number)
{
	using limits = std::numeric_limits<Integer_>;
	// the bounds as exact doubles: -2^63 .. 2^63 for a 64 bit signed type, 0 .. 2^64 for an unsigned one; the upper one
	// is past the range
	auto const lowest{limits::is_signed ? -std::ldexp(1.0, limits::digits) : 0.0};
	auto const past{std::ldexp(1.0, limits::digits)};
	return std::isfinite(Number) && std::trunc(Number) == Number && Number >= lowest && Number < past;
}

// Unbounded: whether a measure may be infinite or not a number, for a reader which looks at its range next
template <typename Type_> bool text_value(std::string const &Text, Type_ &Target, bool const Unbounded = false)
{
	using type = std::remove_cvref_t<Type_>;
	if constexpr (std::is_same_v<type, std::string>)
	{
		Target = Text;
		return true;
	}
	else
	{
		auto const number{text_number(Text)};
		if (false == number.has_value())
			return false;
		if constexpr (std::is_same_v<type, bool>)
		{
			if (std::isnan(*number))
				return false;
			Target = *number != 0.0;
		}
		else if constexpr (std::is_enum_v<type> || std::is_integral_v<type>)
		{
			// an integer out of the range of its type is undefined, a fraction isn't what was written
			using integer = typename std::conditional_t<std::is_enum_v<type>, std::underlying_type<type>, std::type_identity<type>>::type;
			if (false == fits_integer<integer>(*number))
				return false;
			Target = static_cast<type>(static_cast<integer>(*number));
		}
		else
		{
			// a measure is finite: neither not a number nor an infinity, which would go on into everything reckoned from it,
			// nor a number too big for the type, one which rounds past its largest value
			auto const top{static_cast<double>(std::numeric_limits<type>::max())};
			if (auto const step{top - static_cast<double>(std::nextafter(std::numeric_limits<type>::max(), type{0}))};
			    (false == Unbounded && false == std::isfinite(*number)) || (std::isfinite(*number) && std::abs(*number) >= top + step / 2))
				return false;
			Target = static_cast<type>(*number);
		}
		return true;
	}
}

// the text of a bound, for what's told of a value out of its range
template <typename Type_> std::string bound_text(Type_ const Value)
{
	if constexpr (std::is_enum_v<Type_>)
		return std::to_string(static_cast<long long>(Value));
	else
		return value_text(Value);
}

} // namespace detail

// the kinds as detail::value_text() tells them apart
template <typename Type_> void record::put_away_value(std::string_view const Key, Type_ const &Value)
{
	using type = std::remove_cvref_t<Type_>;
	auto const put = [&](kind const Kind, auto const &Number) { put_away(Key, Kind, &Number, sizeof(Number)); };
	if constexpr (std::is_enum_v<type> || (std::is_integral_v<type> && std::is_signed_v<type>))
		put(kind::whole, static_cast<long long>(Value));
	else if constexpr (std::is_integral_v<type>)
		put(kind::natural, static_cast<unsigned long long>(Value));
	else if constexpr (std::is_same_v<type, float>)
		put(kind::single, Value);
	else if constexpr (std::is_floating_point_v<type>)
		put(kind::real, static_cast<double>(Value));
	else
	{
		std::string_view const text{Value};
		put_away(Key, kind::text, text.data(), text.size());
	}
}

template <typename Type_> record &record::set(std::string_view const Key, Type_ const &Value)
{
	if (m_gathering)
		put_away_value(Key, Value);
	else
		set_text(Key, detail::value_text(Value));
	return *this;
}

template <typename Type_> bool record::get(std::string_view const Key, Type_ &Target) const
{
	auto const *text{find(Key)};
	if (text == nullptr)
		return false;
	if (detail::text_value(*text, Target))
		return true;
	refuse(Key, "it can't be read as a value of its kind");
	return false;
}

template <typename Type_> bool record::get(std::string_view const Key, Type_ &Target, Type_ const Min, Type_ const Max) const
{
	auto const *text{find(Key)};
	if (text == nullptr)
		return false;
	auto value{Target};
	if (false == detail::text_value(*text, value, true))
	{
		refuse(Key, "it can't be read as a value of its kind");
		return false;
	}
	// written so that not a number fails too; an infinity is taken only where the range ends with it
	if (false == (value >= Min && value <= Max))
	{
		refuse(Key, std::format("it's out of the range {} .. {}", detail::bound_text(Min), detail::bound_text(Max)));
		return false;
	}
	Target = value;
	return true;
}

template <typename Type_> bool record::get_clamped(std::string_view const Key, Type_ &Target, Type_ const Min, Type_ const Max) const
{
	auto value{Target};
	if (false == get(Key, value))
		return false;
	if (value < Min || value > Max)
	{
		auto const clamped{value < Min ? Min : Max};
		refuse(Key, std::format("it's out of the range {} .. {}, {} is taken", detail::bound_text(Min), detail::bound_text(Max), detail::bound_text(clamped)));
		value = clamped;
	}
	Target = value;
	return true;
}

template <typename Type_> Type_ record::value(std::string_view const Key, Type_ Fallback) const
{
	get(Key, Fallback);
	return Fallback;
}

template <typename Type_> Type_ record::value(std::string_view const Key, Type_ Fallback, Type_ const Min, Type_ const Max) const
{
	get(Key, Fallback, Min, Max);
	return Fallback;
}

} // namespace simulation::snapshot
