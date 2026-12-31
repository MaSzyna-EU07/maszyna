/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/simulationsnapshotworld.h"

#include "physics/vehicle.h"
#include "application/uitranscripts.h"
#include "model/AnimModel.h"
#include "simulation/simulation.h"
#include "rendering/particles.h"
#include "simulation/simulationautosave.h"
#include "simulation/simulationenvironment.h"
#include "simulation/simulationsnapshotcab.h"
#include "simulation/simulationsnapshotlist.h"
#include "simulation/simulationsnapshotmodel.h"
#include "simulation/simulationsnapshotplace.h"
#include "simulation/simulationsnapshotscenario.h"
#include "simulation/simulationsnapshotweather.h"
#include "simulation/simulationsnapshotwriter.h"
#include "simulation/simulationstateserializer.h"
#include "simulation/simulationtest.h"
#include "simulation/simulationtime.h"
#include "simulation/yearday.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"
#include "vehicle/Driver.h"
#include "vehicle/DynObj.h"
#include "vehicle/dynamic/flankzones.h"
#include "vehicle/Train.h"
#include "world/catenary_scene.h"
#include "world/EvLaunch.h"
#include "world/Event.h"
#include "world/MemCell.h"
#include "world/Road.h"
#include "world/RoadOrder.h"
#include "world/RoadPoint.h"
#include "simulation/signals.h"
#include "world/Track.h"
#include "world/Traction.h"
#include "world/TractionPower.h"
#include "rendering/renderer.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <exception>
#include <filesystem>
#include <format>
#include <fstream>
#include <span>
#include <functional>
#include <iterator>
#include <map>
#include <optional>
#include <ranges>
#include <sstream>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace simulation::snapshot {

namespace {

// the cells the simulation itself writes each frame: the weather, the time and the date for the scripts
constexpr std::string_view scripting_cells{"__simulation."};
// a speed limit beyond any a track has: a value of the file past it is refused
constexpr double big_velocity{1e6};
// the most events sharing a name a snapshot looks among, the most seconds an event waits in the queue
constexpr int most_siblings{100000};
constexpr double longest_wait{1e9};

// with physics.fixedstep: the frames of the simulation and the drawn frames, for the snapshots (hold(), frame_leftover_now())
struct frames {
	bool held{false}; // between the frames of the simulation of one drawn frame
	double leftover{0.0}; // at the end of the drawn frame just run
	std::optional<double> loaded; // of the snapshot loaded at the start, not yet taken by the first drawn frame
};

frames &framing()
{
	static frames instance;
	return instance;
}

// the place of each thing of a table, to name the ones without a name of their own
template <typename Item_> class table_index {

public:
	// the place of the item in the sequence, or the size of the sequence for an item which isn't there
	template <typename Sequence_> std::size_t of(Sequence_ const &Sequence, Item_ const *Item)
	{
		if (auto const place{known(Sequence, Item)}; place < Sequence.size())
			return place;
		// the table has grown, or it's the table of another scenery now
		m_places.clear();
		std::size_t place{0};
		for (auto const *item : Sequence)
			m_places.emplace(item, place++);
		return known(Sequence, Item);
	}

private:
	template <typename Sequence_> std::size_t known(Sequence_ const &Sequence, Item_ const *Item) const
	{
		auto const lookup{m_places.find(Item)};
		return lookup != m_places.end() && lookup->second < Sequence.size() && Sequence[lookup->second] == Item ? lookup->second : Sequence.size();
	}

	std::unordered_map<Item_ const *, std::size_t> m_places;
};

// a thing of a table by its reference: its name, or its place
template <typename Table_> auto find_in(Table_ const &Table, std::string const &Reference) -> decltype(Table.find(Reference))
{
	if (auto const index{reference_index(Reference)}; index.has_value())
		return *index < Table.sequence().size() ? Table.sequence()[*index] : nullptr;
	return Table.find(Reference);
}

template <typename Table_, typename Item_> std::string reference_in(Table_ const &Table, table_index<Item_> &Index, Item_ const *Item)
{
	if (Item == nullptr)
		return {};
	auto const place{Index.of(Table.sequence(), Item)};
	if (place >= Table.sequence().size())
		return {};
	return reference(Item->name(), place, Table.find(Item->name()) == Item);
}

// as reference_in(), with the place the thing has among all of its table in the order they came in (table_births): its place in the
// table while nothing is let go of (world.regions), which is how a session putting the snapshot over its scenery has it then
template <typename Table_, typename Index_, typename Item_> std::string born_reference_in(Table_ const &Table, Index_ &Index, Item_ const *Item)
{
	if (Item == nullptr)
		return {};
	auto const place{Index.of(Table.sequence(), Item)};
	if (place >= Table.sequence().size())
		return {};
	return reference(Item->name(), static_cast<std::size_t>(Table.birth(place) - 1), Table.find(Item->name()) == Item);
}

table_index<TTrack> &track_index()
{
	static table_index<TTrack> index;
	return index;
}

table_index<TDynamicObject> &vehicle_index()
{
	static table_index<TDynamicObject> index;
	return index;
}

table_index<TTractionPowerSource> &powersource_index()
{
	static table_index<TTractionPowerSource> index;
	return index;
}

// the models know their places themselves (instance_table::place_of())
struct model_places {
	template <typename Sequence_> std::size_t of(Sequence_ const &, TAnimModel const *Model) const { return Instances.place_of(Model); }
};

table_index<TTraction> &traction_index()
{
	static table_index<TTraction> index;
	return index;
}

// the tracks the snapshot being taken names, and the other things it names which have no name of their own, by their references: it
// keeps where each of them stands (capture_places())
struct unnamed_things {
	bool collected{false}; // a snapshot is being taken
	std::map<std::string, TTrack const *, std::less<>> tracks;
	std::map<std::string, TAnimModel const *, std::less<>> models;
	std::map<std::string, TTraction const *, std::less<>> wires;
	std::map<std::string, TTractionPowerSource const *, std::less<>> sources;
	std::map<std::string, TEventLauncher const *, std::less<>> launchers;
	std::map<std::string, int, std::less<>> events; // by name, how many share it
};

unnamed_things &unnamed()
{
	static unnamed_things instance;
	return instance;
}

// the reference, of a thing whose place is to be kept if it has no name of its own
template <typename Item_> std::string noted(std::string Reference, Item_ const *Item, std::map<std::string, Item_ const *, std::less<>> &Things)
{
	if (unnamed().collected && reference_index(Reference).has_value())
		Things.try_emplace(Reference, Item);
	return Reference;
}

std::string model_reference(TAnimModel const *Model)
{
	model_places places;
	return noted(born_reference_in(Instances, places, Model), Model, unnamed().models);
}

// the scenery the snapshot is being put over isn't the one it was taken in: the things it names, found where they stood
// (match_scenery()). a place in a table leads to another thing then
struct changed_scenery {
	std::map<std::string, TTrack *, std::less<>> tracks;
	std::map<std::string, thing_place, std::less<>> madetracks; // the ones made on the run, which come with the snapshot
	bool cells{false}; // whether the memory cells are the ones they were
	bool vehicles{false}; // and the vehicles
};

std::optional<changed_scenery> &changed()
{
	static std::optional<changed_scenery> instance;
	return instance;
}

// a track the simulation made on the run, where a track of the scenery ends: the loop a road vehicle turns back on,
// the track a train runs off the rails along (TTrack::NullCreate())
bool made_on_the_run(TTrack const &Track)
{
	return (Track.iCategoryFlag & 0x80) != 0;
}

// what a scenery loaded by regions (world.regions) is made of: the things of its tables counted with those of the regions let go of,
// and their names with their births summed (region_release::region_tally), so that a session which has those regions loaded, as one
// putting the snapshot over its scenery has, comes out the same
void capture_region_fingerprint(record &Header)
{
	region_release::region_tally tally;
	auto const &tracks{Paths.sequence()};
	for (std::size_t index{0}; index < tracks.size(); ++index)
	{
		if (tracks[index] != nullptr)
			tally.add_track(*tracks[index], Paths.birth(index));
	}
	auto const &cells{Memory.sequence()};
	for (std::size_t index{0}; index < cells.size(); ++index)
	{
		if (cells[index] != nullptr)
			tally.add_cell(*cells[index], Memory.birth(index));
	}
	auto const &events{Events.sequence()};
	for (std::size_t index{0}; index < events.size(); ++index)
	{
		if (events[index] != nullptr)
			tally.add_event(*events[index], Events.birth(index));
	}
	tally.launchers = static_cast<std::uint64_t>(std::ranges::count_if(Events.launchers(), [](TEventLauncher const *Launcher) { return Launcher != nullptr; }));
	for (auto const &[region, released] : State.released_regions())
		tally.add(released.tally);
	name_hash vehicles;
	for (auto const *vehicle : Vehicles.sequence())
		vehicles.add(vehicle != nullptr ? vehicle->name() : std::string{});
	Header.set("tracks", tally.tracks);
	Header.set("switches", tally.switches);
	Header.set("memcells", tally.cells);
	Header.set("events", tally.events);
	Header.set("launchers", tally.launchers);
	Header.set("vehicles", Vehicles.sequence().size());
	Header.set("names", std::format("{:016x}", vehicles.value() ^ tally.names));
}

// what the scenery is made of, by which a snapshot tells whether it's put over the scenery it was taken in
void capture_fingerprint(record &Header)
{
	if (State.late_regions().has_value())
	{
		capture_region_fingerprint(Header);
		return;
	}
	name_hash names;
	auto switches{0};
	auto tracks{0};
	for (auto const *track : Paths.sequence())
	{
		// the tracks made on the run aren't the scenery's
		if (track == nullptr || made_on_the_run(*track))
			continue;
		++tracks;
		names.add(track->name());
		if (track->eType == tt_Switch)
			++switches;
	}
	for (auto const *cell : Memory.sequence())
		names.add(cell != nullptr ? cell->name() : std::string{});
	for (auto const *scenery_event : Events.sequence())
		names.add(scenery_event != nullptr ? scenery_event->m_name : std::string{});
	for (auto const *vehicle : Vehicles.sequence())
		names.add(vehicle != nullptr ? vehicle->name() : std::string{});
	Header.set("tracks", tracks);
	Header.set("switches", switches);
	Header.set("memcells", Memory.sequence().size());
	Header.set("events", Events.sequence().size());
	Header.set("launchers", Events.launchers().size());
	Header.set("vehicles", Vehicles.sequence().size());
	Header.set("names", names.text());
}

// the names of the cells and of the vehicles, each on their own, and that the snapshot keeps where everything it names stands: with
// them it can be put over a scenery which has changed (match_scenery()). not in a scenery loaded by regions, whose things are counted
// with those of the regions let go of
void set_name_hashes(record &Header)
{
	if (State.late_regions().has_value())
		return;
	name_hash cells;
	for (auto const *cell : Memory.sequence())
		cells.add(cell != nullptr ? cell->name() : std::string{});
	name_hash vehicles;
	for (auto const *vehicle : Vehicles.sequence())
		vehicles.add(vehicle != nullptr ? vehicle->name() : std::string{});
	Header.set("places", "all").set("cellnames", cells.text()).set("vehiclenames", vehicles.text());
}

void capture_header(document &Document)
{
	auto &header{Document.add("snapshot", std::to_string(format_version))};
	header.set("scenery", Global.SceneryFile);
	header.set("seed", Global.random_seed);
	// the hours the timetables and the launchers of the scenery were moved by, as it loaded
	header.set("timeoffset", Global.ScenarioTimeOffset);
	header.set("timer", Timer::GetTime());
	// how many models came into the scenery. it isn't a part of the fingerprint: a model more or less doesn't refuse the snapshot, it
	// says whether the places of the models without a name are what they were (model_finder)
	header.set("models", Instances.last_birth());
	set_frame_leftover(header, framing().leftover);
	capture_fingerprint(header);
	set_name_hashes(header);
	// with world.regions: the regions loaded after the start, which a session putting the snapshot over its scenery loads first
	if (auto const &late{State.late_regions()}; late.has_value())
		header.set("regions", region_groups_text(*late));
}

void capture_time(document &Document)
{
	auto const &time{Time.data()};
	auto &entry{Document.add("time", "now")};
	entry.set("year", time.wYear).set("month", time.wMonth).set("day", time.wDay).set("weekday", time.wDayOfWeek);
	entry.set("hour", time.wHour).set("minute", time.wMinute).set("second", time.wSecond).set("milliseconds", Time.milliseconds());
}

bool apply_time(record const &Entry)
{
	// the month and the day pick entries of the tables of the clock: a date which isn't one is refused whole
	auto time{Time.data()};
	if (false == Entry.get("year", time.wYear, WORD{1}, WORD{9999}) && Entry.has("year"))
		return false;
	if (false == Entry.get("month", time.wMonth, WORD{1}, WORD{12}) && Entry.has("month"))
		return false;
	if (constexpr std::array<WORD, 13> days{0, 31, 29, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
	    false == Entry.get("day", time.wDay, WORD{1}, days[time.wMonth]) && Entry.has("day"))
		return false;
	if (time.wMonth == 2 && time.wDay == 29 && false == calendar::leap_year(time.wYear))
	{
		Entry.refuse("day", "the year isn't a leap one");
		return false;
	}
	auto milliseconds{Time.milliseconds()};
	if ((false == Entry.get("weekday", time.wDayOfWeek, WORD{0}, WORD{6}) && Entry.has("weekday")) ||
	    (false == Entry.get("hour", time.wHour, WORD{0}, WORD{23}) && Entry.has("hour")) ||
	    (false == Entry.get("minute", time.wMinute, WORD{0}, WORD{59}) && Entry.has("minute")) ||
	    (false == Entry.get("second", time.wSecond, WORD{0}, WORD{59}) && Entry.has("second")) ||
	    (false == Entry.get("milliseconds", milliseconds, 0.0, 999.999999) && Entry.has("milliseconds")))
		return false;
	Time.restore(time, milliseconds);
	Environment.take_time_zone();
	// the season goes by the date, and the weather by the season
	Environment.compute_season(Time.year_day());
	return true;
}

void capture_weather(document &Document)
{
	auto &entry{Document.add("weather", "now")};
	entry.set("overcast", Global.Overcast).set("fog", Global.fFogEnd).set("temperature", Global.AirTemperature);
	// the grip of the whole scenery, which an event can change (friction_event)
	entry.set("friction", Global.fFriction);
	// the wind: it changes now and then, by numbers drawn at random
	std::vector<double> wind;
	for (auto const value : Environment.wind_state())
		wind.emplace_back(value);
	entry.set_numbers("wind", wind);

	auto const &weather{Environment.weather()};
	auto const now{weather.state()};
	auto const [sky, snow, rails, ice]{changed_weather(now, weather.start_state(), Global.WeatherMode != GlobalSimulation::weather_mode::scenery, Global.physics_weather.enabled)};
	if (sky)
		set_sky(Document.add("weatherstate", "sky"), now.sky);
	if (snow)
		set_snow(Document.add("weatherstate", "snow"), now.snow);
	if (rails)
		set_rails(Document.add("weatherstate", "rails"), now.rails);
	if (ice)
		set_ice(Document.add("weatherstate", "ice"), now.ice);
}

void apply_weather(record const &Entry)
{
	// the weather is drawn from these: a number which isn't one has no place in it
	constexpr auto big{1e9f};
	Entry.get("overcast", Global.Overcast, 0.f, 10.f);
	Entry.get("fog", Global.fFogEnd, 0.f, big);
	Entry.get("temperature", Global.AirTemperature, -100.f, 100.f);
	Entry.get("friction", Global.fFriction, 0.f, 100.f);
	Environment.compute_weather();
	auto state{Environment.wind_state()};
	if (auto const wind{Entry.numbers("wind")}; wind.size() == state.size())
	{
		if (std::ranges::all_of(wind, [](double const Value) { return std::isfinite(Value) && std::abs(Value) < 1e9; }))
		{
			std::ranges::transform(wind, state.begin(), [](double const Value) { return static_cast<float>(Value); });
			Environment.wind_state(state);
		}
		else
			Entry.refuse("wind", "a number of it isn't finite");
	}
}

bool apply_weather_state(record const &Entry)
{
	auto &weather{Environment.weather()};
	// the snow and the rails go by the wind of the frame before
	auto const wind{Environment.wind_state()};
	weather.surface_wind({wind[5], wind[7]});
	if (Entry.name == "sky")
	{
		weather.restore(read_sky(Entry));
		// what falls may be of the description
		Environment.compute_weather();
	}
	else if (Entry.name == "snow")
		weather.snow().state(read_snow(Entry));
	else if (Entry.name == "rails")
		weather.rails().state() = read_rails(Entry).value_or(weather.rails().state());
	else if (Entry.name == "ice")
	{
		if (auto const ice{read_ice(Entry)}; ice.has_value())
			weather.restore(*ice);
	}
	else
		return false;
	return true;
}

void add_point(thing_place &Place, glm::dvec3 const &Point)
{
	Place.points.insert(Place.points.end(), {Point.x, Point.y, Point.z});
}

std::string_view track_kind(TTrack const &Track)
{
	switch (Track.eType)
	{
	case tt_Normal:
		return "normal";
	case tt_Switch:
		return "switch";
	case tt_Table:
		return "table";
	case tt_Cross:
		return "cross";
	case tt_Tributary:
		return "tributary";
	default:
		return "unknown";
	}
}

// both ways of a switch and all of a crossing of roads, whichever is taken now. a turntable by its middle, however it's turned,
// and a traverser by where its middle is before it's shifted
thing_place place_of(TTrack const &Track)
{
	// a rail, a road or a river
	constexpr int categories{0x7f};
	thing_place place{std::format("{} {}", track_kind(Track), Track.iCategoryFlag & categories)};
	auto const add_way = [&place](TSegment const &Way) {
		add_point(place, Way.FastGetPoint_0());
		add_point(place, Way.FastGetPoint_1());
		place.sizes.emplace_back(Way.GetLength());
	};
	if ((Track.eType == tt_Switch || Track.eType == tt_Cross) && Track.SwitchExtension != nullptr)
	{
		for (auto const &way : Track.SwitchExtension->Segments)
		{
			if (way != nullptr)
				add_way(*way);
		}
	}
	else if (Track.eType == tt_Table && Track.Segment != nullptr)
	{
		auto const shift{Track.SwitchExtension != nullptr ? Track.SwitchExtension->vTrans : glm::dvec3{0.0}};
		add_point(place, 0.5 * (glm::dvec3{Track.Segment->FastGetPoint_0()} + glm::dvec3{Track.Segment->FastGetPoint_1()}) - shift);
		place.sizes.emplace_back(Track.Segment->GetLength());
	}
	else if (Track.Segment != nullptr)
		add_way(*Track.Segment);
	if (made_on_the_run(Track) && Track.Segment != nullptr)
		// the two halves of the loop at the end of a road have the same ends and the same length
		add_point(place, Track.Segment->FastGetPoint(0.5));
	return place;
}

thing_place place_of(TAnimModel const &Model)
{
	thing_place place{Model.Model() != nullptr ? Model.Model()->NameGet() : std::string{}};
	add_point(place, Model.location());
	auto const angles{Model.Angles()};
	place.sizes = {angles.x, angles.y, angles.z};
	return place;
}

thing_place place_of(TTraction const &Wire)
{
	thing_place place;
	add_point(place, Wire.pPoint1);
	add_point(place, Wire.pPoint2);
	return place;
}

thing_place place_of(TTractionPowerSource const &Source)
{
	thing_place place;
	add_point(place, Source.location());
	return place;
}

thing_place place_of(TEventLauncher const &Launcher)
{
	thing_place place{std::format("{} {}", Launcher.first_event_name(), Launcher.second_event_name())};
	add_point(place, Launcher.location());
	place.sizes = {Launcher.range_squared()};
	return place;
}

// the only one of the things of a table standing where the entry of the type given says the one of the reference stood, nullptr if
// there's none or more than one; for a scenery which isn't what it was
template <typename Sequence_> auto standing_where(document const &Document, std::string_view const Type, std::string const &Reference, Sequence_ const &Things)
{
	std::remove_cvref_t<decltype(Things[0])> found{nullptr};
	auto const *entry{Document.find(Type, Reference)};
	auto const place{entry != nullptr ? read_place(*entry) : std::nullopt};
	if (false == place.has_value())
		return found;
	for (auto *thing : Things)
	{
		if (thing == nullptr || false == same_place(place_of(*thing), *place))
			continue;
		if (found != nullptr)
			return decltype(found){nullptr};
		found = thing;
	}
	return found;
}

// a thing of a table by its reference, or by where it stood if it has no name and the scenery isn't what it was
template <typename Table_> auto find_or_where(document const &Document, std::string_view const Type, Table_ const &Table, std::string const &Reference)
{
	return changed().has_value() && reference_index(Reference).has_value() ? standing_where(Document, Type, Reference, Table.sequence()) : find_in(Table, Reference);
}

// what the vehicles left on the tracks, only with physics.snow and physics.weather
void capture_passages(document &Document)
{
	for (auto const *track : Paths.sequence())
	{
		if (track == nullptr || (track->snow_passages() == track_snow{} && track->wheel_passages() == track_wheels{} && track->drawn_snow().Stretches().empty() && track->uncovered().Stretches().empty() && track->swept_ground().Stretches().empty()))
			continue;
		auto &entry{Document.add("trackweather", track_reference(track))};
		set_passages(entry, track->snow_passages(), track->wheel_passages());
		set_drawn_snow(entry, track->drawn_snow());
		// the ground of a sunk track the wheels took off its rails
		set_drawn_snow(entry, track->uncovered(), "uncovered");
		// and that the blades of a sunk switch pushed aside
		set_drawn_snow(entry, track->swept_ground(), "sweptground");
	}
}

bool apply_passages(record const &Entry)
{
	auto *track{find_track(Entry.name)};
	if (track == nullptr)
		return false;
	if (auto const snow{read_track_snow(Entry)}; snow.has_value())
		track->snow_passages(*snow);
	if (auto const drawn{read_drawn_snow(Entry)}; drawn.has_value())
		track->drawn_snow(*drawn);
	if (auto const uncovered{read_drawn_snow(Entry, "uncovered")}; uncovered.has_value())
		track->uncovered(*uncovered);
	if (auto const swept{read_drawn_snow(Entry, "sweptground")}; swept.has_value())
		track->swept_ground(*swept);
	if (auto const wheels{read_track_wheels(Entry)}; wheels.has_value())
		track->wheel_passages(*wheels);
	return true;
}

// the sources of the traction power: the voltage an event may have set, the load of the step before, the fuses
void capture_power(document &Document)
{
	// what a source which has fed nothing yet says of itself, but for its voltage
	std::vector const idle{0.0, 1e-10, 1e-10, 0.0, 0.0, 0.0, 0.0, 0.0};
	for (auto const *source : Powergrid.sequence())
	{
		if (source == nullptr)
			continue;
		auto const state{source->state()};
		// the sources made for single wires are many, and most of them idle
		if (source->IsAutogenerated && std::ranges::equal(state.begin() + 1, state.end(), idle.begin(), idle.end()))
			continue;
		if (auto const name{noted(reference_in(Powergrid, powersource_index(), source), source, unnamed().sources)}; false == name.empty())
			Document.add("powersource", name).set_numbers("state", state);
	}
}

bool apply_power(document const &Document, record const &Entry)
{
	auto *source{find_or_where(Document, "sourceplace", Powergrid, Entry.name)};
	if (source == nullptr)
		return false;
	auto const state{Entry.numbers("state")};
	// the last one counts the times the fuse blew
	if (false == state.empty() && false == whole_number(state.back(), 0, std::numeric_limits<int>::max()).has_value())
	{
		Entry.refuse("state", "the count of its fuse isn't a whole number");
		return true;
	}
	source->state(state);
	return true;
}

// the disconnectors of the catenary by their names, as the events switch them: all the ones of a name together, whatever their files.
// those of one name in different states weren't switched since the start, and stay as the scenery has them
void capture_disconnectors(document &Document)
{
	std::map<std::string, std::optional<int>, std::less<>> states;
	for (std::size_t index{0}; index < catenary_disconnector_size(); ++index)
	{
		auto const *disconnector{catenary_disconnector_get(index)};
		if (disconnector == nullptr || disconnector->name.empty())
			continue;
		if (auto const [known, added]{states.try_emplace(ToLower(disconnector->name), disconnector->state)}; false == added && known->second != disconnector->state)
			known->second.reset();
	}
	for (auto const &[name, state] : states)
	{
		if (state.has_value())
			Document.add("disconnector", name).set("state", *state);
	}
}

bool apply_disconnector(record const &Entry)
{
	auto found{false};
	auto differs{false};
	auto state{0};
	auto const given{Entry.get("state", state, 0, 2)};
	for (std::size_t index{0}; index < catenary_disconnector_size(); ++index)
	{
		auto const *disconnector{catenary_disconnector_get(index)};
		if (disconnector == nullptr || ToLower(disconnector->name) != Entry.name)
			continue;
		found = true;
		differs = differs || disconnector->state != state;
	}
	// one which is as saved already isn't switched, for its blade would move
	if (found && given && differs)
		catenary_disconnector_switch(Entry.name, state);
	return found && given;
}

// the engine the simulation draws its random numbers from, as the numbers of its state, eight to a line
void capture_random(document &Document)
{
	std::ostringstream state;
	state << Global.random_engine;
	std::istringstream numbers{state.str()};
	std::string text;
	std::string number;
	auto count{0};
	while (numbers >> number)
	{
		if (false == text.empty())
			text += (count % 8 == 0 ? "\n    " : " ");
		text += number;
		++count;
	}
	Document.add("random", "engine").set("state", text);
}

bool apply_random(record const &Entry)
{
	std::istringstream state{Entry.text("state")};
	auto engine{Global.random_engine}; // NOSONAR: a copy of the simulation's reproducible engine, which nothing secure uses
	state >> engine;
	if (state.fail())
		return false;
	Global.random_engine = engine;
	return true;
}

void capture_memcells(document &Document)
{
	auto const &cells{Memory.sequence()};
	for (std::size_t index{0}; index < cells.size(); ++index)
	{
		auto const *cell{cells[index]};
		if (cell == nullptr || cell->name().starts_with(scripting_cells))
			continue;
		auto &entry{Document.add("memcell", reference(cell->name(), static_cast<std::size_t>(Memory.birth(index) - 1), Memory.find(cell->name()) == cell))};
		entry.set("text", cell->Text()).set("value1", cell->Value1()).set("value2", cell->Value2());
		if (false == cell->StopCommand())
		{
			// the command of the cell isn't waiting to be sent to a train: it's not a command, or it was sent already
			entry.set("sent", true);
		}
	}
}

bool apply_memcell(record const &Entry)
{
	// one without a name of its own, which no event gets at by its name
	if (changed().has_value() && false == changed()->cells && reference_index(Entry.name).has_value())
		return false;
	auto *cell{find_in(Memory, Entry.name)};
	if (cell == nullptr)
		return false;
	cell->UpdateValues(Entry.text("text", cell->Text()), Entry.value("value1", cell->Value1()), Entry.value("value2", cell->Value2()),
	                   basic_event::flags::text | basic_event::flags::value1 | basic_event::flags::value2);
	if (Entry.value("sent", false))
		cell->StopCommandSent();
	return true;
}

// what is asked of each signal of the scenery (simulation/signals.h); what it shows follows from it
void capture_signals(document &Document)
{
	for (auto const name : Signals().Names())
	{
		auto const &state{*Signals().Find(name)};
		auto const &asked{state.asked};
		auto &entry{Document.add("signal", name)};
		entry.set("intent", static_cast<int>(asked.intent.kind));
		if (asked.intent.speed.kmh.has_value())
			entry.set("speed", *asked.intent.speed.kmh);
		if (asked.intent.leftTrack)
			entry.set("lefttrack", true);
		if (asked.intent.absolute)
			entry.set("absolute", true);
		if (asked.intent.hump.has_value())
			entry.set("hump", static_cast<int>(*asked.intent.hump));
		if (asked.aspect.has_value())
			entry.set("aspect", asked.aspect->name);
		if (asked.shuntingSpeed.has_value())
			entry.set("shunting", *asked.shuntingSpeed);
		if (asked.dark)
			entry.set("dark", true);
		if (false == asked.lights.empty())
			entry.set_numbers("lights", std::vector<double>(asked.lights.begin(), asked.lights.end()));
		if (state.substituteUntil.has_value())
			entry.set("substitute", *state.substituteUntil - Timer::GetTime());
	}
}

bool apply_signal(record const &Entry)
{
	auto constexpr fastest{1000};
	signalling::SignalRequest asked;
	if (auto kind{0}; Entry.get("intent", kind, 0, static_cast<int>(signalling::IntentKind::shunting)))
		asked.intent.kind = static_cast<signalling::IntentKind>(kind);
	if (auto speed{0}; Entry.get("speed", speed, 0, fastest))
		asked.intent.speed = signalling::SpeedLimit::Of(speed);
	asked.intent.leftTrack = Entry.value("lefttrack", false);
	asked.intent.absolute = Entry.value("absolute", false);
	if (auto hump{0}; Entry.get("hump", hump, 0, static_cast<int>(signalling::Hump::closeUp)))
		asked.intent.hump = static_cast<signalling::Hump>(hump);
	if (Entry.has("aspect"))
	{
		asked.aspect = signalling::Aspect{Entry.text("aspect")};
		asked.aspect->leftTrack = asked.intent.leftTrack;
	}
	if (auto speed{0}; Entry.get("shunting", speed, 0, fastest))
		asked.shuntingSpeed = speed;
	asked.dark = Entry.value("dark", false);
	for (auto const light : Entry.numbers("lights"))
		asked.lights.push_back(whole_number(light, -1, 100).value_or(0));
	std::optional<double> until;
	if (auto left{0.0}; Entry.get("substitute", left, -longest_wait, longest_wait))
		until = Timer::GetTime() + left;
	return Signals().Restore(Entry.name, asked, until);
}

void capture_tracks(document &Document)
{
	// what an event can change of a track: bit 0x100 of iAction marks the damage, 0x200 the speed limit
	constexpr int changedbyevents{0x100 | 0x200};
	for (auto const *track : Paths.sequence())
	{
		if (track == nullptr || track->eType != tt_Switch)
			continue;
		auto &entry{Document.add("switch", track_reference(track)).set("state", track->GetSwitchState()).set("velocity", track->velocity_limit())};
		if (auto const *extension{track->SwitchExtension.get()}; extension != nullptr)
			set_switch_damage(entry, {extension->m_runthrough, extension->m_throwrefusaltold, extension->m_splittold});
	}
	for (auto const *track : Paths.sequence())
	{
		if (track != nullptr && track->eType != tt_Switch && (track->iAction & changedbyevents) != 0)
			Document.add("track", track_reference(track)).set("velocity", track->velocity_limit()).set("damage", track->iDamageFlag);
	}
}

void capture_buckles(document &Document)
{
	for (auto const *track : Paths.sequence())
	{
		if (track != nullptr && track->buckle_changed())
			set_buckle(Document.add("trackbuckle", track_reference(track)), track->buckle());
	}
}

bool apply_buckle(record const &Entry)
{
	auto *track{find_track(Entry.name)};
	auto const shape{read_buckle(Entry)};
	return track != nullptr && shape.has_value() && track->restore_buckle(*shape);
}

// the buffer stops a vehicle met (physics.bufferstops): an entry for the track, with a key for each end whose stop was
// met. the stops no vehicle met come back as the scenery builds them, as do those of a snapshot taken before they were
// kept
void capture_buffer_stops(document &Document)
{
	for (auto const *track : Paths.sequence())
	{
		if (track == nullptr || (track->bufferstop(0) == nullptr && track->bufferstop(1) == nullptr))
			continue;
		record entry{"bufferstop", {}};
		for (auto end{0}; end < 2; ++end)
		{
			if (auto const &stop{track->bufferstop(end)}; stop != nullptr)
				set_buffer_stop(entry, end, stop->now);
		}
		if (entry.empty())
			continue;
		// asked for only now: the place of each track with a reference is kept, and looked for as the snapshot is loaded
		entry.name = track_reference(track);
		Document.records.push_back(std::move(entry));
	}
}

bool apply_buffer_stop(record const &Entry)
{
	auto const *track{find_track(Entry.name)};
	if (track == nullptr)
		return false;
	for (auto end{0}; end < 2; ++end)
	{
		auto const &stop{track->bufferstop(end)};
		if (stop == nullptr)
		{
			// physics.bufferstops off, or another setting than the snapshot was taken with
			if (Entry.has(std::format("end{}", end + 1)))
				Entry.refuse(std::format("end{}", end + 1), "there's no buffer stop at that end of the track");
			continue;
		}
		read_buffer_stop(Entry, end, stop->now);
	}
	return true;
}

// the crossings of roads: which of the ways through was taken last. the crossing has it as its current segment, by
// which a driver looking ahead measures it
void capture_crossings(document &Document)
{
	for (auto const *track : Paths.sequence())
	{
		if (track == nullptr || track->eType != tt_Cross || track->SwitchExtension == nullptr)
			continue;
		auto const &segments{track->SwitchExtension->Segments};
		for (auto index{0}; index < 6; ++index)
		{
			if (segments[index] != nullptr && segments[index] == track->Segment)
			{
				Document.add("crossing", track_reference(track)).set("segment", index);
				break;
			}
		}
	}
}

bool apply_crossing(record const &Entry)
{
	auto *track{find_track(Entry.name)};
	if (track == nullptr || track->eType != tt_Cross || track->SwitchExtension == nullptr)
		return false;
	auto const index{Entry.value("segment", -1, 0, 5)};
	if (index < 0 || track->SwitchExtension->Segments[index] == nullptr)
		return false;
	track->Segment = track->SwitchExtension->Segments[index];
	return true;
}

// the junctions of roads: what each keeps from one look at the traffic to the next. who it let in and who it told to wait, how long they
// have stood and whether the lights hold them can't be told from where the vehicles are. by the name and the centre, as the names repeat
void capture_junctions(document &Document)
{
	for (auto const *junction : Junctions.sequence())
	{
		if (junction == nullptr || junction->m_editorremoved || junction->gates().empty())
			continue;
		auto const &gates{junction->gates()};
		auto const &centre{junction->definition().centre};
		auto &entry{Document.add("junction", junction->name())};
		entry.set_numbers("place", std::array{centre.x, centre.y, centre.z}).set("look", junction->next_look()).set("lanes", gates.size());
		for (std::size_t lane{0}; lane < gates.size(); ++lane)
		{
			set_junction_lane(entry, lane, junction->lane_memory(lane));
			if (gates[lane].first != nullptr)
				entry.set(std::format("lane{}first", lane + 1), vehicle_reference(gates[lane].first));
		}
	}
}

junction_node *find_junction(record const &Entry)
{
	constexpr double reach{0.1}; // m
	auto const place{Entry.numbers("place")};
	if (place.size() != 3)
		return nullptr;
	glm::dvec3 const centre{place[0], place[1], place[2]};
	auto const &junctions{Junctions.sequence()};
	auto const found{std::ranges::find_if(junctions, [&Entry, &centre](junction_node const *Junction) {
		return Junction != nullptr && false == Junction->m_editorremoved && Junction->name() == Entry.name && glm::distance(Junction->definition().centre, centre) < reach;
	})};
	return found != junctions.end() ? *found : nullptr;
}

// after the vehicles, the first ones of the lanes among them
bool apply_junction(record const &Entry)
{
	constexpr double longest_look{1.0}; // s, past the time from one look to the next
	auto *junction{find_junction(Entry)};
	if (junction == nullptr)
		return false;
	// with other lanes than it had the junction starts anew
	if (Entry.value("lanes", std::size_t{0}) != junction->gates().size())
		return false;
	if (auto left{0.0}; Entry.get("look", left, -longest_look, longest_look))
		junction->restore_next_look(left);
	for (std::size_t lane{0}; lane < junction->gates().size(); ++lane)
	{
		if (junction_signals::LaneMemory memory; read_junction_lane(Entry, lane, memory))
			junction->restore_lane(lane, find_vehicle(Entry.text(std::format("lane{}first", lane + 1))), memory);
	}
	return true;
}

// what the drivers of the cars found at the level crossings in the last second, and go by until they look again. each by the
// point of the crossing and not by its tracks: a track named has to be there for the snapshot to be loaded, and this is little
void capture_crossing_looks(document &Document)
{
	auto index{0};
	for (auto const &finding : Vehicles.contacts().CrossingFindings())
	{
		Document.add("crossinglook", std::to_string(++index))
		    .set("x", finding.point.x)
		    .set("y", finding.point.y)
		    .set("z", finding.point.z)
		    .set("at", finding.checkedAt)
		    .set("closed", finding.closed ? 1 : 0);
	}
}

bool apply_crossing_look(record const &Entry)
{
	vehicle_contacts::CrossingFinding finding;
	if (false == (Entry.get("x", finding.point.x) && Entry.get("y", finding.point.y) && Entry.get("z", finding.point.z) && Entry.get("at", finding.checkedAt, 0.0, Timer::GetTime())))
		return false;
	finding.closed = (Entry.value("closed", 0, 0, 1) == 1);
	return Vehicles.contacts().RestoreCrossingFinding(finding);
}

// the level crossings of the roads: whether each is closed, for how long yet, and the trains it saw the last time. without it one
// closed would be open for a moment, until it sees that a train is getting closer, and at once after the train is gone
void capture_level_crossings(document &Document)
{
	for (auto const *point : Roadpoints.sequence())
	{
		if (point == nullptr || point->m_editorremoved || point->definition().kind != roadpoint_node::kind_type::crossing)
			continue;
		auto const now{point->remembered()};
		level_crossing crossing{.closed = now.closed, .hold = now.hold, .look = now.look, .seen = {}};
		// in the order of the table, not of where the vehicles are in the memory of the computer
		for (auto const *vehicle : Vehicles.sequence())
		{
			if (auto const seen{now.seen.find(vehicle)}; seen != now.seen.end())
				crossing.seen.emplace_back(vehicle_reference(vehicle), seen->second);
		}
		auto const &place{point->definition().position};
		auto &entry{Document.add("levelcrossing", point->name())};
		entry.set_numbers("place", std::array{place.x, place.y, place.z});
		set_level_crossing(entry, crossing);
	}
}

// the points the cars of the road traffic appear at: how long to the next one, and which cars are out on the road
void capture_spawns(document &Document)
{
	for (auto const *point : Roadpoints.sequence())
	{
		if (point == nullptr || point->m_editorremoved || point->definition().kind != roadpoint_node::kind_type::spawn || false == point->prepared())
			continue;
		auto const now{point->remembered_traffic()};
		road_spawn spawn{.timer = now.timer, .draws = now.draws, .cars = {}};
		// in the order of the table, as the trains of a level crossing
		for (auto const *vehicle : Vehicles.sequence())
		{
			if (auto const out{now.standing.find(vehicle)}; out != now.standing.end())
				spawn.cars.emplace_back(vehicle_reference(vehicle), out->second);
		}
		auto const &place{point->definition().position};
		auto &entry{Document.add("spawn", point->name())};
		entry.set_numbers("place", std::array{place.x, place.y, place.z});
		set_road_spawn(entry, spawn);
	}
}

// the point of the roads of the Kind given which stands where the entry has it
roadpoint_node *find_road_point(record const &Entry, roadpoint_node::kind_type const Kind)
{
	constexpr double reach{0.1}; // m
	auto const place{Entry.numbers("place")};
	if (place.size() != 3)
		return nullptr;
	glm::dvec3 const position{place[0], place[1], place[2]};
	auto const &points{Roadpoints.sequence()};
	auto const found{std::ranges::find_if(points, [&Entry, &position, Kind](roadpoint_node const *Point) {
		return Point != nullptr && false == Point->m_editorremoved && Point->definition().kind == Kind && Point->name() == Entry.name &&
		       glm::distance(Point->definition().position, position) < reach;
	})};
	return found != points.end() ? *found : nullptr;
}

// after the vehicles, and before the memory cells: the crossing writes to its cell whether it's closed, and the cell can be one more
// crossings share, or one an event of the scenery wrote to since
bool apply_level_crossing(record const &Entry)
{
	auto *point{find_road_point(Entry, roadpoint_node::kind_type::crossing)};
	auto const crossing{read_level_crossing(Entry)};
	if (point == nullptr || false == crossing.has_value())
		return false;
	roadpoint_node::crossing_memory memory{.closed = crossing->closed, .hold = crossing->hold, .look = crossing->look, .seen = {}};
	for (auto const &[reference, distance] : crossing->seen)
	{
		if (auto const *vehicle{find_vehicle(reference)}; vehicle != nullptr)
			memory.seen.try_emplace(vehicle, distance);
	}
	point->restore(memory);
	return true;
}

// the vehicle, nullptr if it's gone from the simulation: it's looked for in the table and never asked for anything
TDynamicObject const *still_there(TDynamicObject const *Vehicle)
{
	return Vehicle != nullptr && std::ranges::find(Vehicles.sequence(), Vehicle) != Vehicles.sequence().end() ? Vehicle : nullptr;
}

// the stops in the bays for the buses: the bus each deals with, how long it has stood and waited for a gap, and whether its doors were
// opened. by the name of the piece of road and the place the buses stop at, as a piece can have many of them
void capture_bus_stops(document &Document)
{
	for (auto const *road : Roads.sequence())
	{
		if (road == nullptr || road->m_editorremoved)
			continue;
		for (auto const &stop : road->busstops())
		{
			auto const now{stop.remembered()};
			auto const *bus{still_there(now.bus)};
			auto const *opened{still_there(now.opened)};
			// one with no bus is as the scenery makes it
			if (bus == nullptr && opened == nullptr)
				continue;
			auto const &place{stop.stopping_place()};
			auto &entry{Document.add("busstop", road->name())};
			entry.set_numbers("place", std::array{place.x, place.y, place.z});
			if (bus != nullptr)
				entry.set("bus", vehicle_reference(bus));
			if (opened != nullptr)
				entry.set("opened", vehicle_reference(opened));
			set_bus_stop(entry, now.service);
		}
	}
}

road_busstop::stop *find_bus_stop(record const &Entry)
{
	constexpr double reach{0.1}; // m
	auto const numbers{Entry.numbers("place")};
	if (numbers.size() != 3)
		return nullptr;
	glm::dvec3 const place{numbers[0], numbers[1], numbers[2]};
	for (auto *road : Roads.sequence())
	{
		if (road == nullptr || road->m_editorremoved || road->name() != Entry.name)
			continue;
		for (auto &stop : road->busstops())
		{
			if (glm::distance(stop.stopping_place(), place) < reach)
				return &stop;
		}
	}
	return nullptr;
}

// after the vehicles, the bus among them
bool apply_bus_stop(record const &Entry)
{
	auto *stop{find_bus_stop(Entry)};
	auto const service{read_bus_stop(Entry)};
	auto const *bus{find_vehicle(Entry.text("bus"))};
	// a bus which isn't in the scenery any more leaves the stop as it is
	if (stop == nullptr || false == service.has_value() || (bus == nullptr && Entry.has("bus")))
		return false;
	stop->restore({.bus = bus, .service = *service, .opened = find_vehicle(Entry.text("opened"))});
	return true;
}

// the tracks made on the run, each by the track of the scenery it was made at and the end of it. they come back in
// the order they were made in, which gives them their places in the table again
void capture_made_tracks(document &Document)
{
	for (auto const *made : Paths.sequence())
	{
		if (made == nullptr || false == made_on_the_run(*made))
			continue;
		for (auto const *track : Paths.sequence())
		{
			if (track == nullptr || made_on_the_run(*track) || (track->trPrev != made && track->trNext != made))
				continue;
			Document.add("madetrack", track_reference(track)).set("end", track->trPrev == made ? 0 : 1);
			break;
		}
	}
}

bool apply_made_track(record const &Entry)
{
	auto *track{find_track(Entry.name)};
	if (track == nullptr)
		return false;
	auto end{0};
	if (false == Entry.get("end", end, 0, 1) && Entry.has("end"))
		return false;
	// made anew unless the scenery has something there by now
	if ((end == 0 ? track->trPrev : track->trNext) == nullptr)
		track->NullCreate(end);
	return true;
}

bool apply_switch(record const &Entry)
{
	auto *track{find_track(Entry.name)};
	if (track == nullptr || track->eType != tt_Switch)
		return false;
	if (auto state{0}; Entry.get("state", state, 0, 1) && state != track->GetSwitchState())
		track->Switch(state);
	if (auto velocity{0.0}; Entry.get("velocity", velocity, -big_velocity, big_velocity))
		track->velocity_limit(velocity);
	// the damage of a run through, after the throw above: the switch is put over to the way it was left at, which a
	// damaged switch refuses only to the events. a switch of the scenery as it's loaded wasn't run through, so one whose
	// entry doesn't have it stays undamaged
	if (track->SwitchExtension != nullptr)
	{
		auto const damage{read_switch_damage(Entry)};
		track->SwitchExtension->m_runthrough = damage.runthrough;
		track->SwitchExtension->m_throwrefusaltold = damage.told;
		track->SwitchExtension->m_splittold = damage.splittold;
	}
	return true;
}

bool apply_track(record const &Entry)
{
	auto *track{find_track(Entry.name)};
	if (track == nullptr)
		return false;
	if (auto velocity{0.0}; Entry.get("velocity", velocity, -big_velocity, big_velocity))
		track->velocity_limit(velocity);
	Entry.get("damage", track->iDamageFlag);
	return true;
}

void capture_events(document &Document)
{
	auto const now{Timer::GetTime()};
	for (auto const *queued : Events.queued())
	{
		auto &entry{Document.add("event", queued->m_name)};
		if (auto const sibling{event_sibling(queued)}; sibling != 0)
			entry.set("sibling", sibling);
		// when it runs, by the clock of the simulation; the seconds left are for the reader of the file
		entry.set("at", queued->m_launchtime).set("left", queued->m_launchtime - now);
		if (queued->m_activator != nullptr)
			entry.set("activator", vehicle_reference(queued->m_activator));
	}
}

bool apply_event(record const &Entry)
{
	auto sibling{0};
	if (false == Entry.get("sibling", sibling, 0, most_siblings) && Entry.has("sibling"))
		return false;
	auto *found{find_event(Entry.name, sibling)};
	if (found == nullptr)
		return false;
	// without the time it ran at, the seconds it had left count from now. the queue is kept in the order of the times,
	// which a time that isn't a number has none in
	auto const now{Timer::GetTime()};
	auto launchtime{now + Entry.value("left", 0.0, -longest_wait, longest_wait)};
	if (false == Entry.get("at", launchtime, now - longest_wait, now + longest_wait) && Entry.has("at"))
		return false;
	auto const *activator{Entry.has("activator") ? find_vehicle(Entry.text("activator")) : nullptr};
	return Events.restore_queued(found, activator, launchtime);
}

void capture_launchers(document &Document)
{
	auto const launchers{Events.launchers()};
	std::map<std::string, int, std::less<>> named;
	for (auto const *launcher : launchers)
	{
		if (launcher != nullptr)
			++named[launcher->name()];
	}
	auto const places{Events.launcher_places()};
	for (std::size_t index{0}; index < launchers.size(); ++index)
	{
		auto const *launcher{launchers[index]};
		// a launcher which hasn't counted any time yet is as the scenery makes it
		if (launcher == nullptr || launcher->timer() == 0.0)
			continue;
		auto const name{reference(launcher->name(), places[index], named[launcher->name()] == 1 && launcher->name() != "none")};
		Document.add("launcher", noted<TEventLauncher>(name, launcher, unnamed().launchers)).set("timer", launcher->timer());
	}
}

bool apply_launcher(document const &Document, record const &Entry, std::vector<TEventLauncher *> const &Launchers)
{
	TEventLauncher *launcher{nullptr};
	if (auto const index{reference_index(Entry.name)}; index.has_value())
	{
		if (changed().has_value())
			launcher = standing_where(Document, "launcherplace", Entry.name, Launchers);
		else
			launcher = (*index < Launchers.size() ? Launchers[*index] : nullptr);
	}
	else if (auto const lookup{std::ranges::find_if(Launchers, [&](TEventLauncher const *Item) { return Item != nullptr && Item->name() == Entry.name; })};
	         lookup != Launchers.end())
		launcher = *lookup;
	if (launcher == nullptr)
		return false;
	launcher->timer(Entry.value("timer", launcher->timer(), 0.0, longest_wait));
	return true;
}

template <typename Item_> void capture_places_of(document &Document, std::string_view const Type, std::map<std::string, Item_ const *, std::less<>> const &Things)
{
	for (auto const &[reference, thing] : Things)
	{
		if (auto const place{place_of(*thing)}; false == place.points.empty())
			set_place(Document.add(Type, reference), place);
	}
}

// where the things named by their places in the tables stand, for a scenery which isn't what it was when the snapshot is loaded
void capture_places(document &Document)
{
	auto const things{std::exchange(unnamed(), {})};
	for (auto const &[reference, track] : things.tracks)
	{
		auto const place{place_of(*track)};
		if (place.points.empty())
			continue;
		auto &entry{Document.add("trackplace", reference)};
		set_place(entry, place);
		if (made_on_the_run(*track))
			entry.set("made", true);
	}
	capture_places_of(Document, "modelplace", things.models);
	capture_places_of(Document, "wireplace", things.wires);
	capture_places_of(Document, "sourceplace", things.sources);
	capture_places_of(Document, "launcherplace", things.launchers);
	// the events the snapshot names by their names, and by their places among the ones sharing the name
	for (auto const &[name, count] : things.events)
		Document.add("usedevent", name).set("sharing", count);
}

// the track of the reference in a scenery which isn't what it was
TTrack *moved_track(changed_scenery const &Scenery, std::string const &Reference)
{
	if (auto const found{Scenery.tracks.find(Reference)}; found != Scenery.tracks.end())
		return found->second;
	auto const made{Scenery.madetracks.find(Reference)};
	if (made == Scenery.madetracks.end())
		return nullptr;
	auto const &tracks{Paths.sequence()};
	auto const track{std::ranges::find_if(tracks, [&made](TTrack const *Track) { return Track != nullptr && made_on_the_run(*Track) && same_place(place_of(*Track), made->second); })};
	return track != tracks.end() ? *track : nullptr;
}

int events_sharing(std::string const &Name)
{
	auto count{0};
	for (auto const *found{Events.FindEvent(Name)}; found != nullptr; found = found->m_sibling)
		++count;
	return count;
}

// finds the models of a snapshot put over the scenery. a model added to the scenery or taken out of it doesn't refuse the snapshot but
// moves the places of those without a name, so each of them is looked for where it stood
class model_finder {

public:
	explicit model_finder(document const &Document)
	{
		if (auto const *header{Document.header()}; header != nullptr)
			m_unchanged = (header->text("models") == std::to_string(Instances.last_birth()));
		for (auto const *entry : Document.of("modelplace"))
		{
			if (auto place{read_place(*entry)}; place.has_value())
				m_places.try_emplace(entry->name, std::move(*place));
		}
	}

	// the model the entry is of, nullptr if there's none, or more than one could be it
	TAnimModel *find(record const &Entry)
	{
		auto *model{find_in(Instances, Entry.name)};
		auto const place{m_places.find(Entry.name)};
		// one with a name, or a snapshot taken before the places were kept
		if (place == m_places.end())
			return model;
		// two models may stand in the same place: with none added nor taken out it's still the one of that place in the table
		if (m_unchanged && model != nullptr && same_place(place_of(*model), place->second))
			return model;
		if (auto const known{m_found.find(Entry.name)}; known != m_found.end())
			return known->second;
		auto *found{standing_at(place->second)};
		if (found == nullptr)
			Entry.refuse("name", "the scenery has other models now, and not exactly one like it stands where it did");
		m_found.try_emplace(Entry.name, found);
		return found;
	}

private:
	static TAnimModel *standing_at(thing_place const &Place)
	{
		TAnimModel *found{nullptr};
		for (auto *model : Instances.sequence())
		{
			// most of them are told by the first number, without the rest of the place
			if (model == nullptr || std::abs(model->location().x - Place.points.front()) > place_tolerance || false == same_place(place_of(*model), Place))
				continue;
			if (found != nullptr)
				return nullptr;
			found = model;
		}
		return found;
	}

	std::map<std::string, thing_place, std::less<>> m_places;
	std::map<std::string, TAnimModel *, std::less<>> m_found;
	bool m_unchanged{false}; // as many models came into the scenery as when the snapshot was taken
};

// the models whose lights the events of the scenery switch: the signals, mostly
std::vector<TAnimModel *> switched_models()
{
	std::vector<TAnimModel *> models;
	std::unordered_set<scene::basic_node const *> seen;
	for (auto const *scenery_event : Events.sequence())
	{
		if (dynamic_cast<lights_event const *>(scenery_event) == nullptr)
			continue;
		for (auto *node : scenery_event->target_nodes())
		{
			if (seen.emplace(node).second)
				models.emplace_back(static_cast<TAnimModel *>(node));
		}
	}
	return models;
}

void capture_lights(document &Document)
{
	for (auto *model : switched_models())
	{
		auto const name{model_reference(model)};
		if (name.empty())
			continue;
		record entry{"model", name};
		for (auto light{0}; light < iMaxNumLights; ++light)
		{
			if (auto const state{model->LightGet(light)}; state.has_value())
				entry.set(std::format("light{}", light), std::get<0>(*state));
		}
		if (false == entry.empty())
			Document.records.emplace_back(std::move(entry));
	}
}

bool apply_lights(record const &Entry, model_finder &Models)
{
	auto *model{Models.find(Entry)};
	if (model == nullptr)
		return false;
	for (auto light{0}; light < iMaxNumLights; ++light)
	{
		if (auto state{0.f}; Entry.get(std::format("light{}", light), state, -1e6f, 1e6f))
			model->LightSet(light, state);
	}
	return true;
}

// a turntable or a traverser. one without a model never moves
bool is_turntable(TTrack const *Track)
{
	return Track != nullptr && Track->eType == tt_Table && Track->SwitchExtension != nullptr && Track->SwitchExtension->pModel != nullptr;
}

// the models of the turntables, which their tracks go by
std::unordered_set<TAnimModel const *> turntable_models()
{
	std::unordered_set<TAnimModel const *> models;
	for (auto const *track : Paths.sequence())
	{
		if (is_turntable(track))
			models.emplace(track->SwitchExtension->pModel);
	}
	return models;
}

// the skins of the model changed by the events, by the names of their materials
void keep_skins(TAnimModel const &Model, model_state &Kept)
{
	for (std::size_t skin{0}; skin < Kept.skins.size(); ++skin)
	{
		auto const index{static_cast<int>(skin) + 1};
		if (false == Model.SkinChanged(index))
			continue;
		auto const handle{Model.Material()->replacable_skins[index]};
		auto const *material{handle != null_handle && GfxRenderer != nullptr ? GfxRenderer->Material(handle) : nullptr};
		auto name{material != nullptr ? material->GetName() : std::string{}};
		// one which can't be named can't be put back either
		if (handle == null_handle || false == name.empty())
			Kept.skins[skin] = std::move(name);
	}
}

// the parts of the model which aren't at rest, or are on their way
void keep_parts(TAnimModel const &Model, model_state &Kept)
{
	for (auto const &part : Model.Animations())
	{
		if ((part->PoseKinds() != 0 || part->InMovement()) && false == part->NameGet().empty())
			Kept.parts.emplace_back(part->NameGet(), part->Motion());
	}
}

// the models whose parts the events of the scenery animate or whose skins they change (barriers, semaphores), as they are now. a part
// at rest is as the scenery makes it. those of a turntable are kept with its track (capture_turntables())
void capture_models(document &Document)
{
	auto const turntables{turntable_models()};
	for (auto const *model : Instances.altered())
	{
		model_state state;
		if (false == turntables.contains(model))
			keep_parts(*model, state);
		keep_skins(*model, state);
		if (state.empty())
			continue;
		if (auto const name{model_reference(model)}; false == name.empty())
			set_model_state(Document.add("modelstate", name), state);
	}
}

// the turntables and the traversers: where they stand or how they move, whether they're locked
void capture_turntables(document &Document)
{
	for (auto const *track : Paths.sequence())
	{
		if (false == is_turntable(track))
			continue;
		auto const &extension{*track->SwitchExtension};
		model_state model;
		keep_parts(*extension.pModel, model);
		set_turntable_state(Document.add("turntable", track_reference(track)),
		                    {track->GetSwitchState() == 0, track->velocity_limit(), extension.fOffset, extension.vTrans, std::move(model.parts)});
	}
}

void put_parts(record const &Entry, TAnimModel &Model, std::vector<model_part> const &Parts)
{
	for (auto const &part : Parts)
	{
		if (auto const target{Model.GetContainer(part.name)}; target != nullptr)
			target->Motion(part.motion);
		else
			Entry.refuse(part.name, "the model has no such part");
	}
}

// before the vehicles, which are put on the tracks where these lie. the tracks at its ends are joined anew; one which stands as the scenery made it is left alone
bool apply_turntable(record const &Entry)
{
	auto *track{find_track(Entry.name)};
	if (false == is_turntable(track))
		return false;
	auto const state{read_turntable_state(Entry)};
	if (false == state.has_value())
		return false;
	put_parts(Entry, *track->SwitchExtension->pModel, state->parts);
	if (auto const &extension{*track->SwitchExtension}; state->locked != (track->GetSwitchState() == 0) || state->angle != extension.fOffset || state->shift != extension.vTrans)
		track->restore_turntable(state->locked, state->angle, state->shift);
	track->velocity_limit(state->velocity);
	return true;
}

bool apply_model(record const &Entry, model_finder &Models)
{
	auto *model{Models.find(Entry)};
	if (model == nullptr)
		return false;
	auto const state{read_model_state(Entry)};
	put_parts(Entry, *model, state.parts);
	for (std::size_t skin{0}; skin < state.skins.size(); ++skin)
	{
		auto const &name{state.skins[skin]};
		if (false == name.has_value())
			continue;
		auto const material{name->empty() || GfxRenderer == nullptr ? null_handle : GfxRenderer->Fetch_Material(*name)};
		if (material == null_handle && false == name->empty())
			Entry.refuse(std::format("skin{}", skin + 1), "there's no such material");
		else
			model->SkinSet(static_cast<int>(skin) + 1, material);
	}
	return true;
}

// what kind of thing of the scenery an event of visibility hides, and its reference: an empty one for anything else
std::pair<std::string_view, std::string> hideable_reference(scene::basic_node const *Node)
{
	if (auto const *model{dynamic_cast<TAnimModel const *>(Node)}; model != nullptr)
		return {"model", model_reference(model)};
	if (auto const *track{dynamic_cast<TTrack const *>(Node)}; track != nullptr)
		return {"track", track_reference(track)};
	if (auto const *wire{dynamic_cast<TTraction const *>(Node)}; wire != nullptr)
		return {"traction", noted(born_reference_in(Traction, traction_index(), wire), wire, unnamed().wires)};
	return {};
}

// the models, tracks and wires the events of the scenery hid or showed. one hidden with its layer by the editor isn't among them
void capture_visibility(document &Document)
{
	std::unordered_set<scene::basic_node const *> seen;
	for (auto const *scenery_event : Events.sequence())
	{
		if (dynamic_cast<visible_event const *>(scenery_event) == nullptr)
			continue;
		for (auto const *node : scenery_event->target_nodes())
		{
			if ((node->visible() && false == node->m_shownbyevent) || node->m_layerhidden || false == seen.emplace(node).second)
				continue;
			if (auto const [kind, name]{hideable_reference(node)}; false == name.empty())
				Document.add("visibility", name).set("kind", kind).set("visible", node->visible());
		}
	}
}

bool apply_visibility(document const &Document, record const &Entry, model_finder &Models)
{
	scene::basic_node *node{nullptr};
	if (auto const kind{Entry.text("kind")}; kind == "model")
		node = Models.find(Entry);
	else if (kind == "track")
		node = find_track(Entry.name);
	else if (kind == "traction")
		node = find_or_where(Document, "wireplace", Traction, Entry.name);
	if (node == nullptr)
		return false;
	node->visible(Entry.value("visible", 0) != 0);
	node->m_shownbyevent = node->visible();
	return true;
}

// the flank contacts going on (vehicle/dynamic/flankzones.h), by the first vehicle of each pair, the one earlier in the table
std::unordered_map<TDynamicObject const *, std::vector<flank_contact>> flank_contacts()
{
	std::unordered_map<TDynamicObject const *, std::vector<flank_contact>> result;
	auto const *state{std::as_const(Vehicles).contacts().flank_state()};
	if (state == nullptr)
		return result;
	for (auto const &[pair, contact] : state->contacts())
	{
		result[pair.first].emplace_back(
		    vehicle_reference(pair.second), contact.first.Distance(), contact.second.Distance(), contact.depth, contact.force, contact.ratio1, contact.ratio2);
	}
	return result;
}

void capture_vehicles(document &Document)
{
	auto const contacts{flank_contacts()};
	for (auto const *vehicle : Vehicles.sequence())
	{
		if (vehicle == nullptr || vehicle->physics == nullptr)
			continue;
		auto &entry{Document.add("vehicle", vehicle_reference(vehicle))};
		vehicle->snapshot_save(entry);
		if (vehicle->MyTrack != nullptr && Roadpoints.pools(*vehicle))
			entry.set("traffic", true);
		if (auto const found{contacts.find(vehicle)}; found != contacts.end())
			set_flank_contacts(entry, found->second);
	}
}

// the couplings as the vehicles have them now
std::vector<coupling_link> current_couplings(std::unordered_map<physics::Vehicle const *, TDynamicObject *> const &Owners)
{
	std::vector<coupling_link> links;
	for (auto const *vehicle : Vehicles.sequence())
	{
		if (vehicle == nullptr || vehicle->physics == nullptr)
			continue;
		for (auto const side : VehicleEnds)
		{
			auto const &joint{vehicle->physics->Couplers[side]};
			auto const owner{joint.Connected != nullptr ? Owners.find(joint.Connected) : Owners.end()};
			if (owner == Owners.end() || joint.CouplingFlag.Empty())
				continue;
			links.emplace_back(vehicle_reference(vehicle), NumberOf(side), vehicle_reference(owner->second), joint.ConnectedNr, joint.CouplingFlag.Bits());
		}
	}
	return links;
}

static_assert(coupling_flags_mask == (static_cast<int>(Coupling::power3x400v) << 1) - 1, "the flags a snapshot takes are every bit of the coupling enum");

void part(TDynamicObject &Vehicle, int const End)
{
	auto &joint{Vehicle.physics->Couplers[End]};
	if (joint.Connected != nullptr && joint.ConnectedNr >= 0 && joint.ConnectedNr < 2)
	{
		auto &other{joint.Connected->Couplers[joint.ConnectedNr]};
		other.Connected = nullptr;
		other.ConnectedNr = -1;
		other.CouplingFlag = CouplingSet{};
	}
	joint.Connected = nullptr;
	joint.ConnectedNr = -1;
	joint.CouplingFlag = CouplingSet{};
}

// whether the vehicle is there, with its physics
bool with_physics(TDynamicObject const *Vehicle)
{
	return Vehicle != nullptr && Vehicle->physics != nullptr;
}

// the flags of the link as the two vehicles can have them now: no control between an electric and a diesel locomotive
// (eu07/maszyna#520), whatever an edited file or a vehicle definition changed since the snapshot says
int compatible_flags(TDynamicObject const &Vehicle, TDynamicObject const &Other, coupling_link const &Link)
{
	return Vehicle.physics->CompatibleCoupling(EndOf(Link.end), *Other.physics, EndOf(Link.otherend), CouplingSet::FromBits(Link.flags)).Bits();
}

// the links of the plan which change the kind of a coupling the vehicles keep
void change_couplings(std::vector<coupling_link> const &Links)
{
	for (auto const &link : Links)
	{
		auto const *vehicle{find_vehicle(link.vehicle)};
		auto const *other{find_vehicle(link.other)};
		if (false == with_physics(vehicle) || false == with_physics(other))
			continue;
		auto const flags{compatible_flags(*vehicle, *other, link)};
		if (flags == 0)
			continue;
		vehicle->physics->Couplers[link.end].CouplingFlag = CouplingSet::FromBits(flags);
		other->physics->Couplers[link.otherend].CouplingFlag = CouplingSet::FromBits(flags);
	}
}

// the links of the plan to make. returns: how many couldn't be made
int join_couplings(std::vector<coupling_link> const &Links)
{
	auto failed{0};
	for (auto const &link : Links)
	{
		auto *vehicle{find_vehicle(link.vehicle)};
		auto *other{find_vehicle(link.other)};
		if (false == with_physics(vehicle) || false == with_physics(other) ||
		    false == vehicle->physics->Attach(link.end, link.otherend, other->physics, CouplingSet::FromBits(link.flags), true, false))
		{
			++failed;
			continue;
		}
		// the vehicles joined in the snapshot, whatever the scenery made of their couplers, as far as they can be
		auto const flags{compatible_flags(*vehicle, *other, link)};
		vehicle->physics->Couplers[link.end].CouplingFlag = CouplingSet::FromBits(flags);
		other->physics->Couplers[link.otherend].CouplingFlag = CouplingSet::FromBits(flags);
	}
	return failed;
}

void report_couplings(coupling_plan const &Plan, int const Failed, apply_summary &Summary)
{
	if (false == Plan.part.empty() || false == Plan.join.empty() || false == Plan.change.empty())
		Summary.remarks.emplace_back(std::format("couplings: {} parted, {} joined, {} changed", Plan.part.size(), static_cast<int>(Plan.join.size()) - Failed, Plan.change.size()));
	if (Failed != 0 || false == Plan.missing.empty())
		Summary.notes.emplace_back(std::format("couplings: {} of the snapshot couldn't be made, {} are to vehicles the scenery doesn't have or which stay where it put them",
		                                       Failed, Plan.missing.size()));
	if (false == Plan.refused.empty())
	{
		Summary.notes.emplace_back(std::format("couplings: {} of the snapshot refused, they'd close a ring of vehicles; the first one {} {} to {} {}", Plan.refused.size(),
		                                       Plan.refused.front().vehicle, Plan.refused.front().end, Plan.refused.front().other, Plan.refused.front().otherend));
	}
}

// each vehicle knows the one coupled to it as its neighbour at that end
void find_neighbours(std::unordered_map<physics::Vehicle const *, TDynamicObject *> const &Owners)
{
	for (auto *vehicle : Vehicles.sequence())
	{
		if (vehicle == nullptr || vehicle->physics == nullptr)
			continue;
		for (auto const side : VehicleEnds)
		{
			auto const &joint{vehicle->physics->Couplers[side]};
			auto &neighbour{vehicle->physics->Neighbours[side]};
			neighbour = neighbour_data();
			if (auto const owner{joint.Connected != nullptr ? Owners.find(joint.Connected) : Owners.end()}; owner != Owners.end())
			{
				neighbour.vehicle = owner->second;
				neighbour.vehicle_end = joint.ConnectedNr;
			}
		}
	}
	for (auto *vehicle : Vehicles.sequence())
	{
		if (vehicle != nullptr && vehicle->physics != nullptr && vehicle->bEnabled)
			vehicle->update_neighbours();
	}
}

// the vehicles of the snapshot which stay as the scenery made them: the ones it couldn't put where the snapshot has
// them, and the road traffic waiting at its spawn point
using vehicle_set = std::unordered_set<TDynamicObject const *>;

// parts and joins the vehicles of the scenery until they're coupled the way the snapshot has them. the vehicles Left
// aren't coupled to the ones put where the snapshot has them: the links to them are missing
void apply_couplings(std::vector<record const *> const &Entries, vehicle_set const &Left, apply_summary &Summary)
{
	std::unordered_map<physics::Vehicle const *, TDynamicObject *> owners;
	std::vector<std::string> present;
	for (auto *vehicle : Vehicles.sequence())
	{
		if (vehicle == nullptr || vehicle->physics == nullptr)
			continue;
		owners.emplace(vehicle->physics, vehicle);
		if (false == Left.contains(vehicle))
			present.emplace_back(vehicle_reference(vehicle));
	}
	std::vector<record const *> entries;
	std::ranges::copy_if(Entries, std::back_inserter(entries), [&Left](record const *Entry) { return false == Left.contains(find_vehicle(Entry->name)); });
	auto const plan{plan_couplings(current_couplings(owners), read_couplings(entries), present)};

	// the vehicles of the links are of the scenery (Present), with their physics
	for (auto const &link : plan.part)
	{
		if (auto *vehicle{find_vehicle(link.vehicle)}; with_physics(vehicle))
			part(*vehicle, link.end);
	}
	change_couplings(plan.change);
	auto const failed{join_couplings(plan.join)};
	report_couplings(plan, failed, Summary);
	find_neighbours(owners);
}

// a vehicle the scenery keeps out of the simulation until its time comes: a car a road spawn point (roadpoint_node) made
// as the scenery loaded, which waits off the road to be put on it
bool waits_off_the_road(TDynamicObject const &Vehicle)
{
	return false == Vehicle.bEnabled && Vehicle.MyTrack == nullptr;
}

// whether the vehicle of the entry isn't put back: a car of the road traffic which waits off the road now (Vehicle), or which the scenery
// hasn't (nullptr), as its point has fewer cars or couldn't make this one
bool stays_off_the_road(record const &Entry, TDynamicObject const *Vehicle)
{
	if (Vehicle != nullptr)
		return waits_off_the_road(*Vehicle);
	return of_road_traffic(Entry, [](std::string const &Name) {
		auto const *point{Roadpoints.find(Name)};
		return point != nullptr && point->definition().kind == roadpoint_node::kind_type::spawn;
	});
}

// the spawn points of the road traffic which go on as the snapshot has them, with their cars which were on the road
struct returning_traffic {
	std::vector<std::pair<roadpoint_node *, roadpoint_node::spawn_memory>> points;
	vehicle_set cars;
};

using entries_by_name = std::unordered_map<std::string_view, record const *>;

// what the point goes on with, if every car it had on the road is one it has now, of the type it was
std::optional<roadpoint_node::spawn_memory> returning_spawn(roadpoint_node const &Point, road_spawn const &Spawn, entries_by_name const &Entries)
{
	roadpoint_node::spawn_memory memory{.timer = Spawn.timer, .draws = Spawn.draws, .standing = {}};
	for (auto const &[name, standing] : Spawn.cars)
	{
		auto const *vehicle{find_vehicle(name)};
		// a car which was on the road has a type in its entry
		if (auto const entry{Entries.find(name)}; vehicle == nullptr || entry == Entries.end() || false == entry->second->has("type") || false == Point.pools(*vehicle) || of_another_type(*entry->second, vehicle->snapshot_type(), false))
			return std::nullopt;
		memory.standing.try_emplace(vehicle, standing);
	}
	return memory;
}

// the points whose cars are put back. a point with a car which can't be starts anew, as they all do in a scenery which isn't what it
// was: the roads may lead elsewhere now, and a car isn't worth a saved game which is refused over it
returning_traffic find_returning_traffic(document const &Document)
{
	returning_traffic result;
	auto const spawns{Document.of("spawn")};
	if (spawns.empty() || changed().has_value())
		return result;
	entries_by_name entries;
	for (auto const *entry : Document.of("vehicle"))
		entries.try_emplace(entry->name, entry);
	for (auto const *entry : spawns)
	{
		auto *point{find_road_point(*entry, roadpoint_node::kind_type::spawn)};
		auto const spawn{read_road_spawn(*entry)};
		if (point == nullptr || false == point->prepared() || false == spawn.has_value())
			continue;
		auto memory{returning_spawn(*point, *spawn, entries)};
		if (false == memory.has_value())
			continue;
		for (auto const &[vehicle, standing] : memory->standing)
			result.cars.emplace(vehicle);
		result.points.emplace_back(point, std::move(*memory));
	}
	return result;
}

// after the vehicles are put back and before the simulation goes on
void apply_spawns(document const &Document, returning_traffic const &Traffic, apply_summary &Summary)
{
	for (auto const &[point, memory] : Traffic.points)
		point->restore(memory);
	auto const taken{static_cast<int>(Traffic.points.size())};
	Summary.entries += taken;
	Summary.skipped += static_cast<int>(Document.of("spawn").size()) - taken;
}

// the vehicles of the snapshot's entries
struct vehicle_entries {
	std::vector<std::pair<TDynamicObject *, record const *>> known; // to put where the snapshot has them
	vehicle_set listed; // every vehicle of the scenery the snapshot has
	vehicle_set left; // the ones of them left as the scenery made them
};

vehicle_entries read_vehicles(std::vector<record const *> const &Entries, vehicle_set const &Returning, apply_summary &Summary)
{
	vehicle_entries result;
	auto traffic{0};
	for (auto const *entry : Entries)
	{
		auto *vehicle{find_vehicle(entry->name)};
		if (vehicle == nullptr || vehicle->physics == nullptr)
		{
			++Summary.skipped;
			if (vehicle == nullptr && stays_off_the_road(*entry, vehicle))
			{
				++traffic;
				continue;
			}
			Summary.notes.emplace_back(std::format("vehicle {} of the snapshot isn't in the scenery", entry->name));
			continue;
		}
		// a vehicle placed twice would have its axles counted out of their sections twice
		if (false == result.listed.emplace(vehicle).second)
		{
			++Summary.skipped;
			Summary.notes.emplace_back(std::format("vehicle {} has more than one entry in the snapshot, the first one is taken", entry->name));
			continue;
		}
		// a car of the road traffic which was on the road takes part in the simulation from now on, and goes back there with the others
		if (Returning.contains(vehicle))
			vehicle->bEnabled = true;
		if (false == waits_off_the_road(*vehicle))
		{
			result.known.emplace_back(vehicle, entry);
			continue;
		}
		// off the road in the snapshot too, or a car of the road traffic which isn't brought back
		result.left.emplace(vehicle);
		if (entry->value("removed", false))
		{
			++Summary.entries;
			continue;
		}
		++Summary.skipped;
		++traffic;
	}
	if (traffic != 0)
		Summary.notes.emplace_back(std::format("{} cars of the road traffic of the snapshot aren't put back, their spawn points send cars anew", traffic));
	return result;
}

// puts the vehicles of the snapshot in place, the cars Returning to the road among them. returns: the vehicles of the snapshot left as
// the scenery made them
vehicle_set apply_vehicles(document const &Document, vehicle_set const &Returning, apply_summary &Summary)
{
	auto const entries{Document.of("vehicle")};
	auto vehicles{read_vehicles(entries, Returning, Summary)};
	auto const &known{vehicles.known};
	auto const &listed{vehicles.listed};
	auto &left{vehicles.left};
	// where the vehicles are, then what they're coupled to, then what they're doing. a vehicle which can't be put where
	// the snapshot has it is left out of the rest: coupled to vehicles put elsewhere, it'd be torn off them
	auto misplaced{0};
	for (auto const &[vehicle, entry] : known)
	{
		if (false == vehicle->snapshot_place(*entry))
		{
			++misplaced;
			left.emplace(vehicle);
			// its spawn point sends it again
			if (Returning.contains(vehicle))
				TakeOffTheRoad(*vehicle);
		}
	}
	if (misplaced != 0)
		Summary.notes.emplace_back(std::format("{} vehicles of the snapshot couldn't be put where it has them, they stay as the scenery made them", misplaced));
	apply_couplings(entries, left, Summary);
	for (auto const &[vehicle, entry] : known)
	{
		if (left.contains(vehicle))
		{
			++Summary.skipped;
			continue;
		}
		vehicle->snapshot_load(*entry);
		++Summary.entries;
	}
	// the vehicles the snapshot doesn't know stay as the scenery made them
	if (auto const unknown{std::ranges::count_if(Vehicles.sequence(), [&](TDynamicObject const *Vehicle) { return Vehicle != nullptr && false == listed.contains(Vehicle); })};
	    unknown != 0)
		Summary.notes.emplace_back(std::format("{} vehicles of the scenery aren't in the snapshot, they stay as the scenery made them", unknown));
	return std::move(left);
}

// the flank contacts going on when the snapshot was taken, after the vehicles are in place: the pairs in them aren't told of
// as meeting anew, and the climbing of their wheels goes on. a contact of a vehicle Left as the scenery made it, or of one
// the scenery hasn't, is dropped: their bodies aren't where the snapshot has them
using saved_contacts = std::vector<std::pair<TDynamicObject *, std::vector<flank_contact>>>;

// a contact as it was when the snapshot was taken. inorder: the vehicle of the entry comes first in the table; the names are left empty
void restore_contact(flank_zones::contact &contact, flank_contact const &kept, bool const inorder)
{
	contact = {};
	contact.first.Restore(inorder ? kept.climb1 : kept.climb2);
	contact.second.Restore(inorder ? kept.climb2 : kept.climb1);
	contact.depth = kept.depth;
	contact.force = kept.force;
	contact.ratio1 = inorder ? kept.ratio1 : kept.ratio2;
	contact.ratio2 = inorder ? kept.ratio2 : kept.ratio1;
}

// puts the contacts Saved back in the table of the contacts; returns how many of them were of vehicles which aren't where the snapshot has them
int restore_flank_contacts(saved_contacts const &Saved, vehicle_set const &Left)
{
	auto &contacts{Vehicles.contacts().flank_state().contacts()};
	std::unordered_map<TDynamicObject const *, std::size_t> places;
	for (std::size_t place = 0; place < Vehicles.sequence().size(); ++place)
		places.emplace(Vehicles.sequence()[place], place);
	auto dropped{0};
	for (auto const &[vehicle, list] : Saved)
	{
		for (auto const &kept : list)
		{
			auto *other{find_vehicle(kept.other)};
			if (false == with_physics(vehicle) || false == with_physics(other) || vehicle == other || Left.contains(vehicle) || Left.contains(other))
			{
				++dropped;
				continue;
			}
			// the pair in the order of the table, as vehicle_contacts keys it
			auto const inorder{places[vehicle] < places[other]};
			auto *first{inorder ? vehicle : other};
			auto *second{inorder ? other : vehicle};
			auto &contact{contacts[{first, second}]};
			restore_contact(contact, kept, inorder);
			contact.names = std::format("{} and {}", first->physics->Name, second->physics->Name);
		}
	}
	return dropped;
}

void apply_flank_contacts(document const &Document, vehicle_set const &Left, apply_summary &Summary)
{
	saved_contacts saved;
	for (auto const *entry : Document.of("vehicle"))
	{
		if (auto contacts{read_flank_contacts(*entry)}; false == contacts.empty())
			saved.emplace_back(find_vehicle(entry->name), std::move(contacts));
	}
	// a contact of the scenery as it's loaded can't be going on, but a snapshot put over a running one gives way to these
	if (saved.empty() && std::as_const(Vehicles).contacts().flank_state() == nullptr)
		return;
	auto &contacts{Vehicles.contacts().flank_state().contacts()};
	contacts.clear();
	auto const dropped{restore_flank_contacts(saved, Left)};
	if (false == contacts.empty())
		Summary.remarks.emplace_back(std::format("flank contacts: {} going on", contacts.size()));
	if (dropped != 0)
		Summary.notes.emplace_back(std::format("{} flank contacts of the snapshot are of vehicles which aren't where it has them, they're left out", dropped));
}

// a hash of the text of a name, which finds a string key by any kind of string
struct name_hash {
	using is_transparent = void;
	std::size_t operator()(std::string_view const Name) const noexcept { return std::hash<std::string_view>{}(Name); }
};

using isolated_map = std::unordered_map<std::string, TIsolated *, name_hash, std::equal_to<>>;

// the isolated sections, by their names: the scenery makes one for each name (TIsolated::Find())
isolated_map isolated_sections()
{
	isolated_map sections;
	for (auto *section{TIsolated::Root()}; section != nullptr; section = section->Next())
		sections.try_emplace(section->asName, section);
	return sections;
}

// how many axles more or fewer each isolated section counts than the snapshot has, for the axles of the vehicles left as
// the scenery made them: they stand where the scenery put them, not where the snapshot has them
using section_counts = std::unordered_map<TIsolated *, int>;

// counts Axles in every section of the Track and in the sections those pass their counts to (TIsolated::Modify())
void count_axles(TTrack const *Track, int const Axles, section_counts &Counts)
{
	if (Track == nullptr)
		return;
	for (auto *section : Track->Isolated)
	{
		for (; section != nullptr; section = section->parent())
			Counts[section] += Axles;
	}
}

// the axles of the vehicles standing in each isolated section
section_counts standing_axles()
{
	section_counts counts;
	for (auto const *vehicle : Vehicles.sequence())
	{
		if (vehicle == nullptr || vehicle->MyTrack == nullptr)
			continue;
		count_axles(vehicle->Axle0.GetTrack(), 1, counts);
		count_axles(vehicle->Axle1.GetTrack(), 1, counts);
	}
	return counts;
}

// how many axles each isolated section counts. in a running simulation it's the vehicles on its tracks. a snapshot keeps the
// counts as they are: one taken before a portal counted out the vehicles of a consist which follow its first one has more
void capture_isolated(document &Document)
{
	auto const standing{standing_axles()};
	for (auto *section{TIsolated::Root()}; section != nullptr; section = section->Next())
	{
		auto &entry{Document.add("isolated", section->asName).set("axles", section->axles())};
		// the ones of no vehicle on its tracks, for a scenery whose section has other tracks by now
		auto const lookup{standing.find(section)};
		if (auto const stray{section->axles() - (lookup != standing.end() ? lookup->second : 0)}; stray != 0)
			entry.set("stray", stray);
	}
}

// the axles of the Left vehicles: counted in the sections they stand in now, and out of the ones the snapshot has them in
section_counts left_axles(document const &Document, vehicle_set const &Left)
{
	section_counts counts;
	if (Left.empty())
		return counts;
	vehicle_set seen;
	for (auto const *entry : Document.of("vehicle"))
	{
		// the first entry of a vehicle is the one taken (read_vehicles())
		auto const *vehicle{find_vehicle(entry->name)};
		if (vehicle == nullptr || false == Left.contains(vehicle) || false == seen.emplace(vehicle).second)
			continue;
		// a car off the road waits in its spawn point's set, on no track
		if (vehicle->MyTrack != nullptr)
		{
			count_axles(vehicle->Axle0.GetTrack(), 1, counts);
			count_axles(vehicle->Axle1.GetTrack(), 1, counts);
		}
		if (false == entry->value("removed", false))
		{
			count_axles(find_track(entry->text("track0")), -1, counts);
			count_axles(find_track(entry->text("track1")), -1, counts);
		}
	}
	std::erase_if(counts, [](auto const &Count) { return Count.second == 0; });
	return counts;
}

// sets the counts of the isolated sections to those of the snapshot, after the vehicles are put on their tracks: which
// counts them anew. a section whose count comes out other than the snapshot has is told of. the axles of the vehicles
// left as the scenery made them (Left) are counted where they stand instead of where the snapshot has them. returns:
// the sections whose counts that changed
std::vector<TIsolated *> apply_isolated(document const &Document, section_counts const &Left, apply_summary &Summary)
{
	std::vector<TIsolated *> moved;
	auto const entries{Document.of("isolated")};
	if (entries.empty())
		return moved;
	auto const sections{isolated_sections()};
	auto missing{0};
	auto differing{0};
	std::string example;
	for (auto const *entry : entries)
	{
		auto const lookup{sections.find(entry->name)};
		if (lookup == sections.end())
		{
			++Summary.skipped;
			++missing;
			continue;
		}
		// a count beyond any the vehicles of a scenery make
		auto axles{0};
		if (false == entry->get("axles", axles, -1000000, 1000000))
		{
			++Summary.skipped;
			continue;
		}
		auto *section{lookup->second};
		if (changed().has_value())
		{
			// the tracks of the section may be other ones now: what stands on them, and what the snapshot has beyond that
			axles = std::max(section->axles() + entry->value("stray", 0, -1000000, 1000000), 0);
			moved.emplace_back(section);
		}
		else if (auto const left{Left.find(section)}; left != Left.end())
		{
			// no fewer than none: a snapshot taken in another scenery can name a track the vehicle wasn't on
			axles = std::max(axles + left->second, 0);
			moved.emplace_back(section);
		}
		if (section->axles() != axles)
		{
			if (differing++ == 0)
				example = std::format("{}: {} axles, the snapshot has {}", section->asName, section->axles(), axles);
			section->axles(axles);
		}
		++Summary.entries;
	}
	if (missing != 0)
		Summary.notes.emplace_back(std::format("{} isolated sections of the snapshot aren't in the scenery", missing));
	if (false == moved.empty() && false == changed().has_value())
		Summary.notes.emplace_back(std::format("{} isolated sections count the axles of vehicles left where the scenery put them instead of where the snapshot has them; the first one {}",
		                                       moved.size(), moved.front()->asName));
	// not a fault as such: in a snapshot of an older build the vehicles a consist left behind as it went through a portal
	// are still counted where they were, and so are the cars of a road spawn point which wait off the road, on its lane
	if (differing != 0)
		Summary.remarks.emplace_back(std::format("{} isolated sections counted other axles with the vehicles placed than the snapshot has, set to its counts; the first one {}",
		                                       differing, example));
	return moved;
}

// the cells of the sections whose counts the left vehicles changed say whether they're taken by the count, not by the
// snapshot: as TIsolated::Modify() writes them, the lowest bits of the second value
void apply_isolated_cells(std::span<TIsolated *const> const Sections)
{
	for (auto const *section : Sections)
	{
		if (section->pMemCell == nullptr)
			continue;
		// a cell can hold any number, more than a whole one has room for too
		auto const held{section->pMemCell->Value2()};
		auto const value{std::abs(held) < static_cast<double>(std::numeric_limits<int>::max()) ? static_cast<int>(held) : 0};
		auto const busy{section->axles() > 0};
		if (busy != ((value & 1) != 0))
			section->pMemCell->UpdateValues("", 0, busy ? value | 1 : value & ~0xFF, basic_event::flags::value2);
	}
}

void capture_drivers(document &Document)
{
	for (auto const *vehicle : Vehicles.sequence())
	{
		if (vehicle != nullptr && vehicle->bEnabled && vehicle->Mechanik != nullptr)
			vehicle->Mechanik->snapshot_save(Document.add("driver", vehicle_reference(vehicle)));
	}
}

// a driver of the consist of the vehicle whom the snapshot doesn't have where the scenery put them: the one to move
// to the vehicle, where the snapshot has a driver and the scenery none (a driver changes ends of a train)
TController *spare_driver(TDynamicObject *Vehicle, std::unordered_set<TDynamicObject const *> const &Taken)
{
	TController *found{nullptr};
	Vehicle->for_each(Coupling::coupler, [&found, &Taken](TDynamicObject const *Coupled) {
		if (found == nullptr && Coupled->Mechanik != nullptr && false == Taken.contains(Coupled))
			found = Coupled->Mechanik;
	});
	return found;
}

// a driver for the vehicle, which the scenery has nobody in and the snapshot does, for the state of the Entry to be put in. none if the
// entry is too damaged to make one from. returns: whether the driver was made anew
bool give_driver(TDynamicObject &Vehicle, record const &Entry, std::unordered_set<TDynamicObject const *> const &Taken, TDynamicObject const *Player)
{
	if (auto *spare{spare_driver(&Vehicle, Taken)}; spare != nullptr)
	{
		spare->MoveTo(&Vehicle);
		return false;
	}
	// no driver of the scenery is in the train: one who went over to another vehicle of theirs before the two were parted, or whom an event put
	// there (vehicle/crewchange.cpp). made as for a vehicle of a trainset, with no order of its own; the driver the scenery has elsewhere
	// is let go of with the rest the snapshot doesn't have (delete_forgotten_drivers())
	if (Vehicle.bEnabled && makes_ai_driver(Entry))
	{
		Vehicle.create_controller("1", true);
		return true;
	}
	// the player may be in a cab the scenery has nobody in, with the AI driving from another one. made only as they get in, their
	// driver would take the train over from it
	if (&Vehicle == Player)
		Vehicle.create_controller("p", true);
	return false;
}

// the drivers of the snapshot, one by one, in the vehicles Taken, which it has them in. the vehicles Left keep the drivers the scenery gave
// them. returns: the number of those which had no vehicle or no driver to become
int load_driver_entries(std::vector<record const *> const &Entries, vehicle_set const &Left, apply_summary &Summary, std::unordered_set<TDynamicObject const *> const &Taken,
                        TDynamicObject const *Player)
{
	auto missing{0};
	auto made{0};
	for (auto const *entry : Entries)
	{
		auto *vehicle{find_vehicle(entry->name)};
		if (Left.contains(vehicle))
		{
			++Summary.skipped;
			continue;
		}
		if (vehicle == nullptr)
		{
			++Summary.skipped;
			++missing;
			continue;
		}
		if (vehicle->Mechanik == nullptr && give_driver(*vehicle, *entry, Taken, Player))
			++made;
		if (vehicle->Mechanik == nullptr)
		{
			++Summary.skipped;
			++missing;
			continue;
		}
		vehicle->Mechanik->snapshot_load(*entry, [&Left](TDynamicObject const *Vehicle) { return Left.contains(Vehicle); });
		++Summary.entries;
	}
	if (made != 0)
		Summary.remarks.emplace_back(std::format("{} drivers of the snapshot are in vehicles the scenery has nobody in, they're made anew", made));
	return missing;
}

// the drivers of the scenery the snapshot has no word of, in vehicles it does know, were gone when it was taken
std::unordered_set<TController const *> delete_forgotten_drivers(document const &Document, vehicle_set const &Left, std::unordered_set<TDynamicObject const *> const &Taken)
{
	std::unordered_set<TDynamicObject const *> known;
	for (auto const *entry : Document.of("vehicle"))
		known.emplace(find_vehicle(entry->name));
	std::unordered_set<TController const *> deleted;
	for (auto *vehicle : Vehicles.sequence())
	{
		if (vehicle == nullptr || vehicle->Mechanik == nullptr || Taken.contains(vehicle) || false == known.contains(vehicle) || Left.contains(vehicle))
			continue;
		if (vehicle->Mechanik->AIControllFlag())
		{
			deleted.emplace(vehicle->Mechanik);
			SafeDelete(vehicle->Mechanik);
		}
	}
	return deleted;
}

void apply_drivers(document const &Document, vehicle_set const &Left, apply_summary &Summary)
{
	auto const entries{Document.of("driver")};
	if (entries.empty())
		return;
	// the vehicles the snapshot has drivers in
	std::unordered_set<TDynamicObject const *> taken;
	for (auto const *entry : entries)
		taken.emplace(find_vehicle(entry->name));
	auto const players{Document.of("player")};
	auto const *player{players.empty() ? nullptr : find_vehicle(players.front()->name)};
	if (auto const missing{load_driver_entries(entries, Left, Summary, taken, player)}; missing != 0)
		Summary.notes.emplace_back(std::format("{} drivers of the snapshot aren't put back: their vehicle isn't in the scenery, or it has nobody in it and the entry doesn't make a driver", missing));
	auto const deleted{delete_forgotten_drivers(Document, Left, taken)};
	// the other vehicles of their consists had them in charge: those the snapshot has get their owners anew
	// (apply_owners()), but no vehicle is left pointing at a driver who's no more
	for (auto *vehicle : Vehicles.sequence())
	{
		if (vehicle != nullptr && deleted.contains(vehicle->ctOwner))
			vehicle->ctOwner = nullptr;
	}
}

// the driver in charge of each vehicle; after the drivers are where the snapshot has them. the vehicles Left keep
// theirs
void apply_owners(document const &Document, vehicle_set const &Left)
{
	for (auto const *entry : Document.of("vehicle"))
	{
		auto *vehicle{find_vehicle(entry->name)};
		if (vehicle == nullptr || Left.contains(vehicle))
			continue;
		// a vehicle gone from the simulation has nobody in charge
		if (entry->value("removed", false))
		{
			vehicle->ctOwner = nullptr;
			continue;
		}
		if (false == entry->has("first"))
			continue;
		auto const *owner{find_vehicle(entry->text("owner"))};
		vehicle->ctOwner = (owner != nullptr ? owner->Mechanik : nullptr);
	}
}

void capture_player(document &Document)
{
	if (Train == nullptr || Train->Dynamic() == nullptr)
	{
		// there's no cab to go on in, so the player goes on where they look from
		set_free_camera(Document.add("camera", "free"), {Global.pCamera.Pos, Global.pCamera.Angle});
		return;
	}
	auto const *vehicle{Train->Dynamic()};
	// by its name, which is what the simulator is started in a vehicle with. the cab the player is in is the one the
	// vehicle has occupied, which its entry keeps (caboccupied); a file written before has it here too, as cab, unread
	set_cab(Document.add("player", vehicle->name()), Train->CabState());
}

// the player of the snapshot loaded, until the cab of their vehicle is made (cab_made())
std::optional<record> &awaited_player()
{
	static std::optional<record> instance;
	return instance;
}

// the vehicle of the player of the snapshot loaded when the AI drove it, until the player gets into a cab (take_ai_driver()); empty: none
std::string &ai_driven()
{
	static std::string instance;
	return instance;
}

// with world.regions: the regions let go of, each with what it keeps of its objects and the launches of its events kept until it loads
// again ("released"), and the regions not loaded yet with the launches kept for them ("deferred"). a session putting the snapshot over
// its scenery has the regions let go of loaded, and lets go of them again (apply_regions())
void capture_regions(document &Document)
{
	auto const &launches{Events.deferred_launches()};
	auto const add_launches = [&launches](record &Entry, std::uint64_t const LogicRegion) {
		auto const lookup{launches.find(LogicRegion)};
		auto const count{lookup != launches.end() ? lookup->second.size() : 0};
		Entry.set("launches", count);
		for (std::size_t index{0}; index < count; ++index)
		{
			Entry.set(std::format("launch{}", index), lookup->second[index].first);
			Entry.set(std::format("launch{}owner", index), lookup->second[index].second);
		}
	};
	auto const skinname = [](int const Handle) {
		auto const *material{Handle != null_handle && GfxRenderer != nullptr ? GfxRenderer->Material(Handle) : nullptr};
		return material != nullptr ? material->GetName() : std::string{};
	};
	auto const &released{State.released_regions()};
	for (auto const &[region, kept] : released)
	{
		auto &entry{Document.add("released", std::format("{:x}", region))};
		write_region_state(entry, kept.state, skinname);
		add_launches(entry, region);
	}
	for (auto const &[region, list] : launches)
	{
		if (false == released.contains(region) && false == list.empty())
			add_launches(Document.add("deferred", std::format("{:x}", region)), region);
	}
}

// the region of an entry of capture_regions(), by its name
std::optional<std::uint64_t> entry_region(record const &Entry)
{
	std::uint64_t region{0};
	auto const *first{Entry.name.data()};
	auto const *last{first + Entry.name.size()};
	if (auto const [end, error]{std::from_chars(first, last, region, 16)}; error != std::errc{} || end != last || region == 0)
		return std::nullopt;
	return region;
}

// the launches kept for the region of the entry, as capture_regions() wrote them
bool apply_launches(record const &Entry, std::uint64_t const LogicRegion)
{
	auto const count{read_count(Entry, "launches")};
	if (false == count.has_value())
		return false;
	for (std::size_t index{0}; index < *count; ++index)
		Events.keep_launch(LogicRegion, Entry.text(std::format("launch{}", index)), Entry.text(std::format("launch{}owner", index)));
	return true;
}

// puts back the regions let go of and the launches kept for the regions (capture_regions()), once the rest is in place: the queue of
// events is the snapshot's then, and the vehicles are where they were, so what the regions let go of point at is as it was
void apply_regions(document const &Document, apply_summary &Summary)
{
	Events.clear_deferred_launches();
	auto const skinhandle = [](std::string const &Name) { return GfxRenderer != nullptr ? GfxRenderer->Fetch_Material(Name) : null_handle; };
	std::map<std::uint64_t, region_release::region_state> states;
	for (auto const *entry : Document.of("released"))
	{
		auto const region{entry_region(*entry)};
		auto state{region.has_value() ? read_region_state(*entry, skinhandle) : std::nullopt};
		if (false == state.has_value() || false == apply_launches(*entry, *region))
		{
			++Summary.skipped;
			continue;
		}
		states.try_emplace(*region, std::move(*state));
		++Summary.entries;
	}
	for (auto const *entry : Document.of("deferred"))
	{
		if (auto const region{entry_region(*entry)}; region.has_value() && apply_launches(*entry, *region))
			++Summary.entries;
		else
			++Summary.skipped;
	}
	State.release_restored(std::move(states));
}

// finds what the snapshot names in a scenery which may have changed since it was taken
class scenery_matcher {

public:
	// Same: whether the tables are of as many things of the same names as then, so that a place in them may lead to the same thing
	scenery_matcher(document const &Document, bool const Same) : m_document(Document), m_same(Same)
	{
		auto const &header{*Document.header()};
		record now;
		set_name_hashes(now);
		m_scenery.cells = (header.text("cellnames") == now.text("cellnames"));
		m_scenery.vehicles = (header.text("vehiclenames") == now.text("vehiclenames"));
		match_tracks();
		match_made_tracks();
		match_vehicles();
		match_events();
	}

	// what keeps the snapshot from being put over the scenery; none if everything it needs is there
	std::vector<std::string> const &reasons() const { return m_reasons; }
	// whether a track isn't the one its reference leads to
	bool moved() const { return m_moved; }
	changed_scenery &scenery() { return m_scenery; }

private:
	void match_tracks()
	{
		for (auto const *entry : m_document.of("trackplace"))
		{
			auto const place{read_place(*entry)};
			if (false == place.has_value())
				m_reasons.emplace_back(std::format("the place of the track {} can't be read", entry->name));
			else if (entry->value("made", false))
				m_scenery.madetracks.try_emplace(entry->name, *place);
			else if (auto *track{find_in(Paths, entry->name)}; track != nullptr && (m_same || false == reference_index(entry->name).has_value()) && same_place(place_of(*track), *place))
				m_scenery.tracks.try_emplace(entry->name, track);
			else
				match_track(entry->name, *place);
		}
	}

	// a track which isn't where its reference leads to: the only one standing where it stood
	void match_track(std::string const &Name, thing_place const &Place)
	{
		m_moved = true;
		auto const &tracks{Paths.sequence()};
		if (false == m_index.has_value())
		{
			m_index.emplace();
			for (std::size_t index{0}; index < tracks.size(); ++index)
			{
				if (tracks[index] != nullptr && false == made_on_the_run(*tracks[index]))
					m_index->add(index, place_of(*tracks[index]));
			}
		}
		auto const match{m_index->find(Place)};
		if (match.count == 1)
			m_scenery.tracks.try_emplace(Name, tracks[match.thing]);
		else if (match.count == 0)
			m_reasons.emplace_back(std::format("the track {} isn't where it was, or it's another one now", Name));
		else
			m_reasons.emplace_back(std::format("{} tracks stand where the track {} stood", match.count, Name));
	}

	// what the track of the reference is joined to at its end 0 or 1. a switch has other ends on each of its ways, and the scenery has
	// just been loaded: they're taken for the way the snapshot has it thrown to, which it is before anything is put on it
	TTrack const *joined_to(std::string const &Name, TTrack const &Track, int const End)
	{
		if (Track.eType != tt_Switch || Track.SwitchExtension == nullptr)
			return End == 0 ? Track.trPrev : Track.trNext;
		if (false == m_switches.has_value())
		{
			m_switches.emplace();
			for (auto const *entry : m_document.of("switch"))
				m_switches->try_emplace(entry->name, entry->value("state", 0, 0, 1));
		}
		auto const thrown{m_switches->find(Name)};
		auto const way{static_cast<std::size_t>(thrown != m_switches->end() ? thrown->second : Track.GetSwitchState() & 1)};
		return End == 0 ? Track.SwitchExtension->pPrevs[way] : Track.SwitchExtension->pNexts[way];
	}

	// a track made on the run needs the end of the track it was made at
	void match_made_tracks()
	{
		for (auto const *entry : m_document.of("madetrack"))
		{
			auto const track{m_scenery.tracks.find(entry->name)};
			if (track == m_scenery.tracks.end())
				continue;
			auto const *next{joined_to(entry->name, *track->second, entry->value("end", 0, 0, 1))};
			if (next != nullptr && false == made_on_the_run(*next))
				m_reasons.emplace_back(std::format("the track {} goes on where it ended", entry->name));
		}
	}

	void match_vehicles()
	{
		std::unordered_set<TDynamicObject const *> known;
		std::unordered_set<TTrack const *> taken;
		for (auto const *entry : m_document.of("vehicle"))
		{
			auto const told{m_scenery.vehicles || false == reference_index(entry->name).has_value()};
			auto const *vehicle{told ? find_in(Vehicles, entry->name) : nullptr};
			known.emplace(vehicle);
			// one gone from the simulation isn't needed, nor is a car of the road traffic, which isn't put back where it was
			if (entry->value("removed", false) || stays_off_the_road(*entry, vehicle))
				continue;
			if (vehicle == nullptr)
				m_reasons.emplace_back(std::format("the vehicle {} isn't in the scenery", entry->name));
			for (auto const *key : {"track0", "track1"})
			{
				auto const track{m_scenery.tracks.find(entry->text(key))};
				if (track == m_scenery.tracks.end())
					continue;
				for (auto const *beside : std::array<TTrack const *, 3>{track->second, joined_to(track->first, *track->second, 0), joined_to(track->first, *track->second, 1)})
					taken.emplace(beside);
			}
		}
		// a new vehicle stands where the scenery puts it, which a train of the snapshot may be at by now
		taken.erase(nullptr);
		for (auto const *vehicle : Vehicles.sequence())
		{
			if (vehicle == nullptr || known.contains(vehicle) || vehicle->MyTrack == nullptr)
				continue;
			if (taken.contains(vehicle->MyTrack) || taken.contains(vehicle->Axle0.GetTrack()) || taken.contains(vehicle->Axle1.GetTrack()))
				m_reasons.emplace_back(std::format("the new vehicle {} stands where a vehicle of the snapshot does", vehicle->name()));
		}
	}

	void match_events()
	{
		for (auto const *entry : m_document.of("usedevent"))
		{
			if (auto const count{events_sharing(entry->name)}; count != entry->value("sharing", 1, 1, most_siblings))
				m_reasons.emplace_back(count == 0 ? std::format("the event {} isn't in the scenery", entry->name) :
				                                    std::format("there are {} events {} in the scenery now", count, entry->name));
		}
	}

	document const &m_document;
	std::optional<std::map<std::string, int, std::less<>>> m_switches; // the ways the snapshot has the switches at
	bool m_same;
	bool m_moved{false};
	changed_scenery m_scenery;
	std::optional<place_index> m_index;
	std::vector<std::string> m_reasons;
};

// finds in a scenery which isn't what it was all that the snapshot needs. returns: false if it isn't there, or can't be told
bool match_scenery(document const &Document, bool const Same, apply_summary &Summary)
{
	scenery_matcher matcher{Document, Same};
	if (Same && false == matcher.moved() && matcher.reasons().empty())
		return true;
	if (auto const &reasons{matcher.reasons()}; false == reasons.empty())
	{
		// enough of them to see what has changed
		constexpr std::size_t told{5};
		for (auto const &reason : reasons | std::views::take(told))
			Summary.notes.emplace_back(reason);
		if (reasons.size() > told)
			Summary.notes.emplace_back(std::format("and {} other things like that", reasons.size() - told));
		return false;
	}
	changed() = std::move(matcher.scenery());
	Summary.changed = true;
	return true;
}

// whether each vehicle of the snapshot is of the type it was, the reasons in the summary: the state of one type means nothing to
// another, and an included file of the scenery may have put another vehicle under the same name. a spawn point of the road traffic
// draws which of its cars is of which type, by another seed another way; a car of another type isn't put back, so its type doesn't matter
bool same_vehicle_types(document const &Document, apply_summary &Summary)
{
	record now;
	set_name_hashes(now);
	auto const told{Document.header()->text("vehiclenames") == now.text("vehiclenames")};
	auto same{true};
	for (auto const *entry : Document.of("vehicle"))
	{
		// one without a name is named by its place among the vehicles, which leads to it only while they're the same ones
		auto const *vehicle{told || false == reference_index(entry->name).has_value() ? find_in(Vehicles, entry->name) : nullptr};
		if (vehicle == nullptr || false == of_another_type(*entry, vehicle->snapshot_type(), waits_off_the_road(*vehicle)))
			continue;
		Summary.notes.emplace_back(std::format("the vehicle {} was a {}, it's a {} now", entry->name, entry->text("type"), vehicle->snapshot_type()));
		same = false;
	}
	return same;
}

// tells whether the snapshot was taken in the scenery it's being put over. returns: false if the scenery isn't what it
// was then, which the snapshot isn't put over unless that's forced
bool check_scenery(document const &Document, bool const Force, apply_summary &Summary)
{
	auto const &Header{*Document.header()};
	if (auto const scenery{Header.text("scenery")}; false == same_scenario(scenery, Global.SceneryFile))
		Summary.notes.emplace_back(std::format(R"(the snapshot was taken in scenery "{}", this one is "{}")", scenery, Global.SceneryFile));
	if (auto const seed{Header.value("seed", Global.random_seed)}; seed != Global.random_seed)
	{
		Summary.notes.emplace_back(
		    std::format("the snapshot was taken with random seed {}, the scenery was loaded with {}: what it draws at random while it loads may differ", seed,
		                Global.random_seed));
	}
	if (Header.has("regions") != State.late_regions().has_value())
	{
		Summary.notes.emplace_back(std::format("the snapshot was taken in a session which loaded the logic of the scenery {}, this one loaded it {} (world.regions)",
		                                       Header.has("regions") ? "by regions" : "whole", State.late_regions().has_value() ? "by regions" : "whole"));
	}
	record now;
	capture_fingerprint(now);
	auto const changes{fingerprint_changes(Header, now)};
	// a snapshot which keeps where everything it names stands is put over a scenery which has all of that
	auto const placed{Header.text("places") == "all" && Header.has("regions") == State.late_regions().has_value()};
	auto const sametypes{same_vehicle_types(Document, Summary)};
	if (changes.empty() && (Force || (sametypes && (false == placed || match_scenery(Document, true, Summary)))))
		return true;
	if (false == changes.empty())
	{
		if (placed && sametypes && false == Force && match_scenery(Document, false, Summary))
		{
			Summary.remarks.emplace_back(std::format("the scenery isn't what it was when the snapshot was taken: {}. everything the snapshot needs is where it was", changes));
			return true;
		}
		// most tracks have no name and are named by their place: a track added early in a file of the scenery moves the
		// places of all after it, and the vehicles would be put on other tracks than they were on
		Summary.notes.emplace_back(std::format("the scenery isn't what it was when the snapshot was taken: {}. things named by their place in the scenery "
		                                       "(\"#12\") may be other ones now",
		                                       changes));
		if (Force)
			return true;
	}
	Summary.notes.emplace_back("the snapshot isn't loaded (--load-snapshot-force loads it all the same)");
	return false;
}

// applies the entries of a type, each by the function given, and counts how it went
template <typename Function_> void apply_each(document const &Document, std::string_view const Type, apply_summary &Summary, Function_ const Function)
{
	auto missing{0};
	std::string example;
	for (auto const *entry : Document.of(Type))
	{
		if (Function(*entry))
		{
			++Summary.entries;
			continue;
		}
		++Summary.skipped;
		if (missing++ == 0)
			example = entry->name;
	}
	if (missing != 0)
		Summary.notes.emplace_back(std::format("{} {} entries of the snapshot have nothing in the scenery to go to, the first one is {}", missing, Type, example));
}

// the snapshots asked for on the command line
struct schedule {
	command_line requests;
	std::optional<document> pending; // the one to load, read ahead for its header
	std::optional<free_camera> camera; // the free camera of the one to load
	std::size_t written{0}; // how many of the saves are done
	bool player{false}; // the one to load was picked by the player in the launcher (request_saved_game())
	bool refused{false}; // and it wasn't put over its scenery, which the player is to be told
	bool changed{false}; // and it was, though the scenery has changed, which they're to be told too
	std::optional<float> movelight; // the day of the year of the settings, while the scenery loads with the one of the snapshot
};

schedule &requested()
{
	static schedule instance;
	return instance;
}

// with no vehicle of the player to wait for the simulation is ready as soon as the snapshot is loaded
void start_ready()
{
	// the cells the scripts read the weather and the time from are made by the first, not yet ready, pass.
	// the run the snapshot comes from made them in its first frame; made here, the numbers their making
	// draws at random don't count
	auto const engine{Global.random_engine}; // NOSONAR: a copy of the simulation's reproducible engine, which nothing secure uses
	State.update_scripting_interface();
	if (false == Global.test.enabled)
	{
		// being ready, the scene is drawn before its first update: it needs the light of the saved time by then
		Environment.update();
	}
	Global.random_engine = engine;
	is_ready = true;
}

} // namespace

std::string track_reference(TTrack const *Track)
{
	auto reference{born_reference_in(Paths, track_index(), Track)};
	if (unnamed().collected && false == reference.empty())
		unnamed().tracks.try_emplace(reference, Track);
	return reference;
}

TTrack *find_track(std::string const &Reference)
{
	if (Reference.empty())
		return nullptr;
	return changed().has_value() ? moved_track(*changed(), Reference) : find_in(Paths, Reference);
}

TTrack const *buffer_stop_track(bufferstop::installation const *Stop)
{
	if (Stop == nullptr)
		return nullptr;
	auto const &tracks{Paths.sequence()};
	auto const found{std::ranges::find_if(tracks, [Stop](TTrack const *Track) { return Track != nullptr && Track->bufferstop(Stop->end).get() == Stop; })};
	return found != tracks.end() ? *found : nullptr;
}

std::string vehicle_reference(TDynamicObject const *Vehicle)
{
	return reference_in(Vehicles, vehicle_index(), Vehicle);
}

TDynamicObject *find_vehicle(std::string const &Reference)
{
	if (Reference.empty() || (changed().has_value() && false == changed()->vehicles && reference_index(Reference).has_value()))
		return nullptr;
	return find_in(Vehicles, Reference);
}

int event_sibling(basic_event const *Event)
{
	if (unnamed().collected)
		unnamed().events.try_emplace(Event->m_name, events_sharing(Event->m_name));
	auto index{0};
	for (auto const *sibling{Events.FindEvent(Event->m_name)}; sibling != nullptr && sibling != Event; sibling = sibling->m_sibling)
		++index;
	return index;
}

basic_event *find_event(std::string const &Name, int const Sibling)
{
	auto *found{Events.FindEvent(Name)};
	auto index{0};
	while (index < Sibling && found != nullptr)
	{
		found = found->m_sibling;
		++index;
	}
	return found;
}

basic_event *find_road_order(std::string_view const Name, glm::dvec3 const &Location)
{
	constexpr double reach{0.1}; // m
	for (auto const *track : Paths.sequence())
	{
		if (track == nullptr)
			continue;
		// the roads put their orders among the events of the second kind, as their lanes are driven from the first point to the second
		for (auto const &[name, event] : track->m_events2)
		{
			if (name != Name)
				continue;
			if (auto const *order{dynamic_cast<road_order const *>(event)}; order != nullptr && glm::distance(order->m_location, Location) < reach)
				return event;
		}
	}
	return nullptr;
}

namespace {

double milliseconds_since(std::chrono::steady_clock::time_point const Start)
{
	return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - Start).count();
}

// how long each part of the last snapshot took to gather [ms], for the log: the game stands still for the sum of them
std::vector<std::pair<std::string_view, double>> &gather_times()
{
	static std::vector<std::pair<std::string_view, double>> instance;
	return instance;
}

// the parts which took longest, "models 12.1, vehicles 8.0, tracks 3.2"
std::string slowest_parts()
{
	constexpr std::size_t listed{3};
	auto times{gather_times()};
	std::ranges::stable_sort(times, std::ranges::greater{}, &std::pair<std::string_view, double>::second);
	std::string text;
	for (auto const &[part, time] : times | std::views::take(listed))
		text += std::format("{}{} {:.1f}", text.empty() ? "" : ", ", part, time);
	return text;
}

// writes the games the player saves, while the simulation goes on
background_writer &writer()
{
	static background_writer instance;
	return instance;
}

// the player left the game without saving it, or has just saved it
bool &leaving_unsaved()
{
	static auto leaving{false};
	return leaving;
}

bool &asked_to_save()
{
	static auto asked{false};
	return asked;
}

saving_state &last_saving()
{
	static saving_state instance;
	return instance;
}

// the one being written: what last_saving() is once it's there
saving_state &next_saving()
{
	static saving_state instance;
	return instance;
}

// tells the player and the log how the writing of a saved game ended
void tell(written_file const &Written)
{
	auto &last{last_saving()};
	// a folder which can't be written to is told of once, not each time the game saves itself
	auto const told{last.failed && is_autosave(Written.file)};
	last.going_on = false;
	last.failed = false == Written.error.empty();
	if (false == last.failed)
	{
		last = next_saving();
		WriteLog(std::format("snapshot: \"{}\" written in the background in {:.0f} ms, {} entries", Written.file, Written.milliseconds, Written.entries));
		if (is_autosave(Written.file))
			ui::Transcripts().AddLine(STR("Game saved"), 0.f, 3.f, false);
		else
			ui::Transcripts().AddLine(STR("Game saved: ") + Written.file, 0.f, 10.f, false);
		return;
	}
	ErrorLog(std::format("snapshot: {}", Written.error));
	if (false == told)
		ui::Transcripts().AddLine(STR("The game couldn't be saved. The file errors.txt tells why."), 0.f, 10.f, false);
}

} // namespace

document capture()
{
	gather_times().clear();
	auto const gather = [](std::string_view const Part, document &Document, auto const &Capture) {
		auto const start{std::chrono::steady_clock::now()};
		Capture(Document);
		gather_times().emplace_back(Part, milliseconds_since(start));
	};
	unnamed() = {};
	unnamed().collected = true;
	document result;
	gather("header", result, capture_header);
	if (auto const &scenario{loaded_scenario()}; false == scenario.text.empty())
		set_scenario(result, scenario);
	gather("time", result, capture_time);
	// what the list of the saved games reads ends here (read_saved_game())
	gather("player", result, capture_player);
	// the text of the values is made as the file is written
	result.gathering = true;
	gather("weather", result, capture_weather);
	gather("memcells", result, capture_memcells);
	gather("signals", result, capture_signals);
	gather("tracks", result, capture_tracks);
	gather("buckles", result, capture_buckles);
	gather("turntables", result, capture_turntables);
	gather("passages", result, capture_passages);
	gather("buffer stops", result, capture_buffer_stops);
	gather("crossings", result, capture_crossings);
	gather("junctions", result, capture_junctions);
	gather("level crossings", result, capture_crossing_looks);
	gather("level crossings of roads", result, capture_level_crossings);
	gather("bus stops", result, capture_bus_stops);
	gather("spawn points of roads", result, capture_spawns);
	gather("made tracks", result, capture_made_tracks);
	gather("power", result, capture_power);
	gather("disconnectors", result, capture_disconnectors);
	gather("events", result, capture_events);
	gather("launchers", result, capture_launchers);
	gather("lights", result, capture_lights);
	gather("models", result, capture_models);
	gather("visibility", result, capture_visibility);
	gather("vehicles", result, capture_vehicles);
	gather("isolated", result, capture_isolated);
	gather("drivers", result, capture_drivers);
	// with world.regions: what the regions not loaded keep, for the regions loaded aren't all of the logic
	if (State.late_regions().has_value())
		gather("regions", result, capture_regions);
	// after everything which names a thing
	gather("places", result, capture_places);
	// the long one last, out of the way of whoever reads the file
	gather("random", result, capture_random);
	// a file cut short between two entries is told by this
	result.records.front().set("entries", result.records.size());
	return result;
}

apply_summary apply(document const &Document, bool const Force)
{
	apply_summary summary;
	// the things found for this snapshot are of no use to anything after it
	struct forget_changes {
		forget_changes() = default;
		~forget_changes() { changed().reset(); }
		forget_changes(forget_changes const &) = delete;
		forget_changes &operator=(forget_changes const &) = delete;
	};
	forget_changes const forgetting;
	auto const *header{Document.header()};
	if (header == nullptr)
	{
		summary.refused = true;
		summary.notes.emplace_back("not a snapshot, nothing was loaded from it");
		return summary;
	}
	if (false == check_scenery(Document, Force, summary))
	{
		summary.refused = true;
		return summary;
	}

	// nothing in the scenery reacts to the saved state being put back: the vehicles moved to their places don't
	// set off the events of the tracks, the sections they free and take don't change their signals
	Events.suspend(true);

	if (auto timer{0.0}; header->get("timer", timer, 0.0, longest_wait))
		Timer::set_time(timer);
	// with physics.fixedstep the first drawn frame runs the frames of the simulation from where the snapshot's run left them;
	// until then it's the leftover of the simulation, for a snapshot taken right away
	framing().leftover = frame_leftover(*header);
	framing().loaded = framing().leftover;
	apply_each(Document, "time", summary, apply_time);
	apply_each(Document, "weather", summary, [](record const &Entry) {
		apply_weather(Entry);
		return true;
	});
	apply_each(Document, "weatherstate", summary, apply_weather_state);
	// the switches first: a vehicle is put on the path a switch is set to
	apply_each(Document, "switch", summary, apply_switch);
	// before the speed limits of the tracks: a turntable locked lets the vehicles onto the tracks it joins
	apply_each(Document, "turntable", summary, apply_turntable);
	apply_each(Document, "track", summary, apply_track);
	apply_each(Document, "trackbuckle", summary, apply_buckle);
	apply_each(Document, "trackweather", summary, apply_passages);
	apply_each(Document, "bufferstop", summary, apply_buffer_stop);
	apply_each(Document, "crossing", summary, apply_crossing);
	apply_each(Document, "madetrack", summary, apply_made_track);
	apply_each(Document, "powersource", summary, [&Document](record const &Entry) { return apply_power(Document, Entry); });
	apply_each(Document, "disconnector", summary, apply_disconnector);
	auto const traffic{find_returning_traffic(Document)};
	auto const left{apply_vehicles(Document, traffic.cars, summary)};
	apply_flank_contacts(Document, left, summary);
	// the sections the vehicles were counted in and out of as they were put on their tracks
	auto const moved{apply_isolated(Document, left_axles(Document, left), summary)};
	apply_drivers(Document, left, summary);
	apply_owners(Document, left);
	apply_spawns(Document, traffic, summary);
	apply_each(Document, "junction", summary, apply_junction);
	apply_each(Document, "busstop", summary, apply_bus_stop);
	// the snow the vehicles threw up where they were before is gone, the sources of its particles go where they are now
	simulation::particles().snow_wake_moved();
	// the cells after the vehicles, whose sections write to their cells as they're taken and freed
	// the signals and the level crossings first: they write their state to their cells, and the cells are as saved after that
	apply_each(Document, "signal", summary, apply_signal);
	apply_each(Document, "levelcrossing", summary, apply_level_crossing);
	apply_each(Document, "memcell", summary, apply_memcell);
	apply_isolated_cells(moved);
	auto const launchers{Events.launchers()};
	apply_each(Document, "launcher", summary, [&Document, &launchers](record const &Entry) { return apply_launcher(Document, Entry, launchers); });
	model_finder models{Document};
	apply_each(Document, "model", summary, [&models](record const &Entry) { return apply_lights(Entry, models); });
	apply_each(Document, "modelstate", summary, [&models](record const &Entry) { return apply_model(Entry, models); });
	apply_each(Document, "visibility", summary, [&Document, &models](record const &Entry) { return apply_visibility(Document, Entry, models); });

	Events.suspend(false);
	// the queue of the scenery just loaded gives way to the saved one
	if (false == Document.of("event").empty() || header->has("timer"))
	{
		Events.clear_queue();
		apply_each(Document, "event", summary, apply_event);
	}
	// with world.regions, a snapshot of a session loaded by regions: the regions it had let go of go again
	if (header->has("regions") && State.late_regions().has_value())
		apply_regions(Document, summary);
	// after the last track made or let go of with its region: either has the crossings looked for anew, with nothing found at them yet
	apply_each(Document, "crossinglook", summary, apply_crossing_look);
	awaited_player().reset();
	ai_driven().clear();
	if (auto const players{Document.of("player")}; false == players.empty())
	{
		auto const &player{*players.front()};
		auto const vehicles{Document.of("vehicle")};
		if (auto const entry{std::ranges::find(vehicles, player.name, &record::name)}; entry != vehicles.end() && stays_off_the_road(**entry, find_vehicle(player.name)))
		{
			// a car of the road traffic which isn't brought back: the cab isn't kept for the car which gets its name next, nor waited for
			Global.local_start_vehicle = "ghostview";
			summary.remarks.emplace_back(std::format("the player was in {}, a car of the road traffic which isn't put back, and starts outside", player.name));
		}
		else
		{
			awaited_player() = player;
			if (driven_by_ai(Document, player.name))
				ai_driven() = player.name;
		}
	}
	// last, whatever was drawn at random on the way here doesn't count
	apply_each(Document, "random", summary, apply_random);
	// the values of the file which weren't taken
	for (auto &refusal : take_refusals())
		summary.notes.emplace_back(std::move(refusal));
	return summary;
}

bool save(std::string const &File)
{
	auto const document{capture()};
	// to a file of its own first, which takes the place of the one asked for once it's whole
	if (auto const error{write_file(File, document)}; false == error.empty())
	{
		ErrorLog(std::format("snapshot: {}", error));
		return false;
	}
	WriteLog(std::format("snapshot: the simulation at {:.2f} s saved to \"{}\", {} entries", Timer::GetTime(), File, document.records.size()));
	return true;
}

namespace {

// the folder of the saved games, made if it isn't there; the one of eu07.ini, as the game folder may be one the game can't write to
std::string ready_folder()
{
	auto const folder{saved_games_folder()};
	std::error_code error;
	std::filesystem::create_directories(folder, error);
	if (static auto cleaned{false}; false == std::exchange(cleaned, true))
		remove_leftovers(folder);
	return folder;
}

// takes the state, and has it written to the file in the background. a state which can't be taken (no memory for it, say) is told of as
// a file which can't be written, and neither ends the game nor cuts its closing short
void save_in_background(std::string const &File)
{
	auto const &time{Time.data()};
	auto const start{std::chrono::steady_clock::now()};
	try
	{
		auto document{capture()};
		WriteLog(std::format("snapshot: the simulation at {:.2f} s taken in {:.1f} ms (the longest: {}), goes to \"{}\"", Timer::GetTime(), milliseconds_since(start), slowest_parts(), File));
		next_saving() = {false, false, start, time.wHour, time.wMinute};
		last_saving().going_on = true;
		writer().start(File, std::move(document));
	}
	catch (std::exception const &Error)
	{
		if (is_autosave(File))
			give_up_claim(File);
		tell({File, std::format("the simulation couldn't be taken for \"{}\": {}", File, Error.what())});
	}
	// the picture stood for it, and so did the simulation: the train goes on from where it was
	Timer::leave_out(milliseconds_since(start) / 1000.0);
}

// to the next of the files of the games saved by themselves; other games run from this folder may be writing all of them
void save_itself()
{
	if (auto const file{autosave_file(ready_folder())}; false == file.empty())
		save_in_background(file);
	else
		WriteLog("snapshot: the game isn't saved by itself now, other games write to all of its files");
}

autosave_clock &played()
{
	static autosave_clock instance;
	return instance;
}

// whether the vehicle is on the rails, at a place and a speed which are numbers
bool runs_well(TDynamicObject const &Vehicle)
{
	auto const place{Vehicle.GetPosition()};
	return false == Vehicle.physics->DamageFlag.HasAll(VehicleDamage::derailed) && std::isfinite(Vehicle.GetVelocity()) && std::isfinite(place.x) &&
	       std::isfinite(place.y) && std::isfinite(place.z);
}

// whether the game is one to save by itself: the player has a vehicle, and all of its consist runs well, so that the last good save isn't
// pushed out by ones of a game which is over
bool worth_saving()
{
	if (false == is_ready || Train == nullptr || Train->Dynamic() == nullptr || saved_game_refused())
		return false;
	return Train->Dynamic()->find_vehicle(CouplingSet{Coupling::coupler}, [](TDynamicObject const *Vehicle) { return false == runs_well(*Vehicle); }) == nullptr;
}

} // namespace

void save_now()
{
	// one at a time: with another one being written this one waits for the end of it, not the game
	if (writer().busy())
	{
		ask_to_save();
		return;
	}
	auto const &time{Time.data()};
	auto scenery{Global.SceneryFile};
	if (auto const extension{scenery.rfind('.')}; extension != std::string::npos)
		scenery.erase(extension);
	std::ranges::replace_if(scenery, [](char const Character) { return Character == '/' || Character == '\\' || Character == ':'; }, '_');
	auto const folder{ready_folder()};
	// two saves in the same second of the simulation (while it's paused, say) don't write over each other
	save_in_background(free_file(std::format("{}/{}_{:04}-{:02}-{:02}_{:02}-{:02}-{:02}.snapshot", folder, scenery, time.wYear, time.wMonth, time.wDay, time.wHour,
	                                         time.wMinute, time.wSecond)));
}

void autosave(double const Seconds, bool const Joined)
{
	if (false == saves_itself(Global, requested().requests))
		return;
	auto const due{played().pass(Seconds, Global.autosave_minutes, false == Joined && worth_saving())};
	// one left out isn't made up for: the next one comes at its time
	if (next_save(writer().busy(), asked_to_save(), due) == save_kind::by_itself)
		save_itself();
}

void autosave_at_exit(bool const Driving)
{
	finish_saving();
	// one the player asked for while another was being written
	if (Driving && std::exchange(asked_to_save(), false))
	{
		save_now();
		finish_saving();
	}
	if (Driving && saves_itself(Global, requested().requests) && false == leaving_unsaved() && played().played() >= shortest_game && worth_saving())
		save_itself();
	finish_saving();
}

void leave_unsaved()
{
	leaving_unsaved() = true;
}

void ask_to_save()
{
	last_saving().going_on = true;
	asked_to_save() = true;
}

saving_state const &saving()
{
	return last_saving();
}

void poll_saving()
{
	if (auto const written{writer().take()}; written.has_value())
		tell(*written);
	if (next_save(writer().busy(), asked_to_save(), false) == save_kind::by_player)
	{
		asked_to_save() = false;
		save_now();
	}
}

void finish_saving()
{
	if (auto const written{writer().wait()}; written.has_value())
		tell(*written);
}

void request(command_line const &Requests)
{
	auto &schedule{requested()};
	schedule.requests = Requests;
	schedule.player = false;
	// the earliest first
	std::ranges::stable_sort(schedule.requests.saves, {}, &command_line::save_request::time);
	schedule.written = 0;
	schedule.pending.reset();
	schedule.camera.reset();
	if (false == Requests.load.empty())
	{
		schedule.pending = load(Requests.load);
		schedule.camera = read_free_camera(*schedule.pending);
	}
}

// the snapshot to load, if it's to be used
document const *accepted_pending()
{
	auto const &schedule{requested()};
	return schedule.pending.has_value() && accepted(*schedule.pending, schedule.requests.force) ? &*schedule.pending : nullptr;
}

void cab_made(TTrain &Cab, int const Dimmer)
{
	auto &player{awaited_player()};
	if (false == player.has_value() || Cab.name() != player->name)
		return;
	Cab.CabState(read_cab(*player, Cab.CabState()));
	Cab.Dimmer(Dimmer);
	player.reset();
	for (auto const &refusal : take_refusals())
		ErrorLog(std::format("snapshot: {}", refusal));
}

bool take_ai_driver(std::string_view const Vehicle)
{
	auto const driven{std::exchange(ai_driven(), {})};
	if (driven.empty() || driven != Vehicle)
		return false;
	WriteLog(std::format("snapshot: the AI goes on driving \"{}\"", driven));
	return true;
}

namespace {

// the pause of the player (command pausetoggle), GlobalSimulation::iPause
constexpr int player_pause{2};

// has the scenery load with the day of the year of the snapshot rather than the one of the settings: the trees made for a season
// (TreeGenX) take it as they load, long before the clock is put back. a day the scenery sets itself still goes first
void take_date(document const &Document)
{
	auto const times{Document.of("time")};
	if (times.empty())
		return;
	auto const month{times.front()->value("month", 0, 1, 12)};
	auto const day{times.front()->value("day", 0, 1, 31)};
	if (month == 0 || day == 0)
		return;
	if (auto &kept{requested().movelight}; false == kept.has_value())
		kept = Global.fMoveLight;
	Global.fMoveLight = static_cast<float>(calendar::day_of_date({day, month}, calendar::leap_year(times.front()->value("year", 1, 1, 9999))));
	Environment.compute_season(static_cast<int>(Global.fMoveLight));
}

// the settings the scenario of the snapshot is to load with. returns: what went wrong, empty if nothing did
std::string take_settings(document const &Document)
{
	if (auto const scenario{read_scenario(Document)}; scenario.has_value())
	{
		if (auto error{put_back_scenario(*scenario)}; false == error.empty())
			return error;
	}
	else
	{
		// a snapshot written before it kept the scenario has its name only
		auto const file{Document.header()->text("scenery")};
		if (false == ToLower(file).ends_with(".scn") || false == data_path_safe(file))
			return "it doesn't say which scenario it was taken in";
		Global.SceneryFile = file;
		Global.trainset_overrides.clear();
	}
	if (std::uint32_t seed{0}; Document.header()->get("seed", seed))
	{
		Global.random_seed = seed;
		Global.random_seed_given = true;
	}
	// nothing was drawn for the scenario yet, so it loads with the numbers it had then
	Global.random_engine.seed(Global.random_seed);
	take_date(Document);
	auto const players{Document.of("player")};
	Global.local_start_vehicle = players.empty() ? std::string{"ghostview"} : ToLower(players.front()->name);
	return {};
}

} // namespace

bool request_saved_game(std::string const &File)
{
	auto &schedule{requested()};
	auto requests{schedule.requests};
	requests.load = File;
	requests.force = false;
	request(requests);
	auto problems{schedule.pending->problems};
	if (auto const *pending{accepted_pending()}; pending != nullptr)
	{
		if (auto error{take_settings(*pending)}; false == error.empty())
			problems.emplace_back(std::move(error));
	}
	for (auto &refusal : take_refusals())
		ErrorLog(std::format("snapshot: {}", refusal));
	schedule.player = problems.empty();
	if (schedule.player)
		return true;
	for (auto const &problem : problems)
		ErrorLog(std::format("snapshot: \"{}\": {}", File, problem));
	schedule.requests.load.clear();
	schedule.pending.reset();
	return false;
}

void forget_saved_game()
{
	auto &schedule{requested()};
	if (false == schedule.player)
		return;
	schedule.player = false;
	schedule.requests.load.clear();
	schedule.pending.reset();
	Global.trainset_overrides.clear();
	if (schedule.movelight.has_value())
	{
		Global.fMoveLight = *schedule.movelight;
		schedule.movelight.reset();
		Environment.compute_season(static_cast<int>(Global.fMoveLight));
	}
}

bool saved_game_refused()
{
	return requested().refused;
}

bool saved_game_scenery_changed()
{
	return requested().changed;
}

void saved_game_answered()
{
	requested().refused = false;
	requested().changed = false;
	Global.iPause &= ~player_pause;
}

void put_back_requested_scenario(bool const Named)
{
	auto const *pending{accepted_pending()};
	auto const scenario{pending != nullptr ? read_scenario(*pending) : std::nullopt};
	if (pending != nullptr)
		take_date(*pending);
	for (auto const &refusal : take_refusals())
		ErrorLog(std::format("snapshot: {}", refusal));
	// without a scenery the launcher opens, and nothing would load the snapshot and tell what's wrong with it
	if (auto const &schedule{requested()}; pending == nullptr && schedule.pending.has_value() && Global.SceneryFile.empty())
	{
		for (auto const &problem : schedule.pending->problems)
			ErrorLog(std::format("snapshot: \"{}\": {}", schedule.requests.load, problem));
	}
	if (false == scenario.has_value())
		return;
	if (Named)
	{
		// the file asked for is the one which loads
		auto const file{Global.SceneryFile};
		scenario_loading();
		if (false == same_scenario(file, scenario->file) || loaded_scenario().text != scenario->text)
			return;
		Global.trainset_overrides.clear();
		Global.trainset_overrides.insert(scenario->trainsets.begin(), scenario->trainsets.end());
		return;
	}
	if (auto const error{put_back_scenario(*scenario)}; false == error.empty())
		ErrorLog(std::format("snapshot: the scenario couldn't be put back: {}", error));
}

std::optional<std::uint32_t> requested_seed()
{
	auto const *pending{accepted_pending()};
	auto const *header{pending != nullptr ? pending->header() : nullptr};
	if (std::uint32_t seed{0}; header != nullptr && header->get("seed", seed))
		return seed;
	return std::nullopt;
}

std::optional<float> requested_time_offset()
{
	// more hours than any scenario is moved by: the clock and the timetables take what is left of whole days
	constexpr auto most{1000.f};
	auto const *pending{accepted_pending()};
	auto const *header{pending != nullptr ? pending->header() : nullptr};
	if (auto offset{0.f}; header != nullptr && header->get("timeoffset", offset, -most, most))
		return offset;
	return std::nullopt;
}

std::string requested_player_vehicle()
{
	auto const *pending{accepted_pending()};
	if (pending == nullptr)
		return {};
	auto const players{pending->of("player")};
	return players.empty() ? std::string{} : players.front()->name;
}

free_camera start_camera()
{
	auto const &kept{requested().camera};
	return kept.has_value() && accepted_pending() != nullptr ? *kept : free_camera{Global.FreeCameraInit[0], Global.FreeCameraInitAngle[0]};
}

bool requested_whole_logic()
{
	auto const *pending{accepted_pending()};
	auto const *header{pending != nullptr ? pending->header() : nullptr};
	return header != nullptr && false == header->has("regions");
}

std::vector<std::vector<std::uint64_t>> requested_region_groups()
{
	auto const *pending{accepted_pending()};
	auto const *header{pending != nullptr ? pending->header() : nullptr};
	if (header == nullptr || false == header->has("regions"))
		return {};
	auto groups{region_groups(header->text("regions"))};
	if (false == groups.has_value())
	{
		ErrorLog(std::format("snapshot: \"{}\": the regions of its header can't be read, the regions it was taken with aren't loaded", requested().requests.load));
		return {};
	}
	return std::move(*groups);
}

namespace
{

// loads the snapshot asked for, read ahead. returns: whether the simulation goes on from it
bool load_pending(schedule &Schedule)
{
	auto const document{std::move(*Schedule.pending)};
	Schedule.pending.reset();
	for (auto const &problem : document.problems)
		ErrorLog(std::format("snapshot: \"{}\": {}", Schedule.requests.load, problem));
	for (auto const &warning : document.warnings)
		WriteLog(std::format("snapshot: \"{}\": {}", Schedule.requests.load, warning));
	// a damaged file would put back part of the world, and leave the rest as the scenery makes it
	apply_summary summary;
	if (accepted(document, Schedule.requests.force))
	{
		if (false == document.problems.empty())
			ErrorLog(std::format("snapshot: \"{}\" is loaded as far as it could be read, --load-snapshot-force says so", Schedule.requests.load));
		summary = apply(document, Schedule.requests.force);
	}
	else
	{
		summary.refused = true;
		summary.notes.emplace_back(std::format("\"{}\" isn't loaded, for the reasons above (--load-snapshot-force loads what can be read of it)", Schedule.requests.load));
	}
	for (auto const &note : summary.notes)
		ErrorLog(std::format("snapshot: {}", note));
	for (auto const &remark : summary.remarks)
		WriteLog(std::format("snapshot: {}", remark));
	auto const loaded{false == summary.refused};
	if (loaded && summary.changed && Schedule.player)
	{
		Schedule.changed = true;
		Global.iPause |= player_pause;
	}
	if (false == loaded && Schedule.player)
	{
		Schedule.refused = true;
		Global.iPause |= player_pause;
	}
	if (false == loaded && Global.test.enabled)
	{
		// a test run from a snapshot is no test without it
		test().finish(test_result::error, "the snapshot to load is damaged, missing or of another scenery");
	}
	if (loaded)
	{
		// the simulation goes on, it doesn't start: with nobody to wait for in a cab the drivers and the scenery
		// take the first frame as any other, the way they took it in the run the snapshot comes from
		if (Global.local_start_vehicle == "ghostview")
		{
			start_ready();
			if (auto const &camera{Schedule.camera}; camera.has_value())
				WriteLog(std::format("snapshot: the free camera is where it was, at {:.1f} {:.1f} {:.1f}", camera->position.x, camera->position.y, camera->position.z));
		}
		WriteLog(std::format("snapshot: \"{}\" loaded, the simulation goes on from {:.2f} s: {} entries put in place, {} left out", Schedule.requests.load,
		                     Timer::GetTime(), summary.entries, summary.skipped));
	}
	return loaded;
}

} // namespace

void start()
{
	auto &schedule{requested()};
	auto loaded{false};
	// what a snapshot loaded before in this run left for a cab the player never got into isn't for this one
	awaited_player().reset();
	ai_driven().clear();
	if (schedule.pending.has_value())
		loaded = load_pending(schedule);
	// a snapshot asked for at the very time the simulation starts from
	update();
	if (loaded && Timer::GetDeltaTime() == 0.0)
	{
		// the main loop draws a number after every frame of the simulation (eu07_application::generate_sync()), but
		// not after this start. the snapshot was taken at the end of a frame, before that draw: it's made up for here
		Random(1.0, 100.0);
	}
}

void update()
{
	if (framing().held)
		return;
	auto &schedule{requested()};
	auto const &saves{schedule.requests.saves};
	// a frame is never short of the time asked for by the rounding of its steps alone
	constexpr double margin{1e-6};
	while (schedule.written < saves.size() && Timer::GetTime() >= saves[schedule.written].time - margin)
	{
		save(saves[schedule.written].file);
		++schedule.written;
	}
}

void hold(bool const On)
{
	framing().held = On;
}

void frame_leftover_now(double const Leftover)
{
	framing().leftover = Leftover;
}

std::optional<double> take_loaded_frame_leftover()
{
	return std::exchange(framing().loaded, std::nullopt);
}

} // namespace simulation::snapshot
