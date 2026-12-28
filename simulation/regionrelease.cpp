/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/regionrelease.h"
#include "simulation/keptmodels.h"

#include "simulation/simulation.h"
#include "simulation/simulationsounds.h"
#include "simulation/logicregions.h"
#include "simulation/regiontrack.h"
#include "audio/sound.h"
#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "rendering/renderer.h"
#include "scene/scenelayers.h"
#include "scene/scenenodegroups.h"
#include "simulation/blackboxrecorder.h"
#include "vehicle/Driver.h"
#include "vehicle/DynObj.h"
#include "world/EvLaunch.h"
#include "world/Event.h"
#include "world/MemCell.h"
#include "world/RoadPoint.h"
#include "world/SleeperWorker.h"
#include "world/Track.h"
#include "world/Traction.h"

#include <algorithm>
#include <format>
#include <memory>
#include <ranges>
#include <string_view>
#include <unordered_set>

namespace simulation::region_release {

void region_objects::append(region_objects const &Other)
{
	tracks.insert(tracks.end(), Other.tracks.begin(), Other.tracks.end());
	traction.insert(traction.end(), Other.traction.begin(), Other.traction.end());
	cells.insert(cells.end(), Other.cells.begin(), Other.cells.end());
	models.insert(models.end(), Other.models.begin(), Other.models.end());
	sounds.insert(sounds.end(), Other.sounds.begin(), Other.sounds.end());
	launchers.insert(launchers.end(), Other.launchers.begin(), Other.launchers.end());
	events.insert(events.end(), Other.events.begin(), Other.events.end());
}

void region_births::append(region_births const &Other)
{
	tracks.insert(tracks.end(), Other.tracks.begin(), Other.tracks.end());
	traction.insert(traction.end(), Other.traction.begin(), Other.traction.end());
	cells.insert(cells.end(), Other.cells.begin(), Other.cells.end());
	models.insert(models.end(), Other.models.begin(), Other.models.end());
	sounds.insert(sounds.end(), Other.sounds.begin(), Other.sounds.end());
	launchers.insert(launchers.end(), Other.launchers.begin(), Other.launchers.end());
	events.insert(events.end(), Other.events.begin(), Other.events.end());
}

namespace {

// the name of an object of a kind with its birth, as a number to be summed with the others: FNV-1a, then mixed (splitmix64) so the
// sum of many keeps their bits
std::uint64_t name_birth_hash(char const Kind, std::string_view const Name, std::uint64_t const Birth)
{
	constexpr std::uint64_t prime{1099511628211ULL};
	std::uint64_t hash{14695981039346656037ULL};
	auto const add = [&hash](unsigned char const Byte) {
		hash ^= Byte;
		hash *= prime;
	};
	add(static_cast<unsigned char>(Kind));
	for (auto const character : Name)
		add(static_cast<unsigned char>(character));
	for (auto shift{0}; shift < 64; shift += 8)
		add(static_cast<unsigned char>(Birth >> shift));
	hash ^= hash >> 30;
	hash *= 0xbf58476d1ce4e5b9ULL;
	hash ^= hash >> 27;
	hash *= 0x94d049bb133111ebULL;
	hash ^= hash >> 31;
	return hash;
}

} // namespace

void region_tally::add(region_tally const &Other)
{
	tracks += Other.tracks;
	switches += Other.switches;
	cells += Other.cells;
	events += Other.events;
	launchers += Other.launchers;
	names += Other.names;
}

void region_tally::add_track(TTrack const &Track, std::uint64_t const Birth)
{
	// a track made on the run isn't the scenery's (TTrack::NullCreate())
	if ((Track.iCategoryFlag & 0x80) != 0)
		return;
	++tracks;
	if (Track.eType == tt_Switch)
		++switches;
	names += name_birth_hash('t', Track.name(), Birth);
}

void region_tally::add_cell(TMemCell const &Cell, std::uint64_t const Birth)
{
	++cells;
	names += name_birth_hash('m', Cell.name(), Birth);
}

void region_tally::add_event(basic_event const &Event, std::uint64_t const Birth)
{
	++events;
	names += name_birth_hash('e', Event.m_name, Birth);
}

bool region_objects::empty() const
{
	return tracks.empty() && traction.empty() && cells.empty() && models.empty() && sounds.empty() && launchers.empty() && events.empty();
}

namespace {

// the objects of a region by their addresses: the nodes as an event refers to them (basic_event::references), and the events
struct object_sets {
	std::unordered_set<void const *> nodes;
	std::unordered_set<TTrack const *> tracks;
	std::unordered_set<TTraction const *> traction;
	std::unordered_set<TMemCell const *> cells;
	std::unordered_set<TAnimModel const *> models;
	std::unordered_set<TEventLauncher const *> launchers;
	std::unordered_set<basic_event const *> events;

	explicit object_sets(region_objects const &Objects)
	    : tracks{Objects.tracks.begin(), Objects.tracks.end()}, traction{Objects.traction.begin(), Objects.traction.end()},
	      cells{Objects.cells.begin(), Objects.cells.end()}, models{Objects.models.begin(), Objects.models.end()},
	      launchers{Objects.launchers.begin(), Objects.launchers.end()},
	      events{Objects.events.begin(), Objects.events.end()}
	{
		auto const add = [this](scene::basic_node const *Node) { nodes.insert(Node); };
		std::ranges::for_each(Objects.tracks, add);
		std::ranges::for_each(Objects.traction, add);
		std::ranges::for_each(Objects.cells, add);
		std::ranges::for_each(Objects.models, add);
		std::ranges::for_each(Objects.launchers, add);
		for (auto const *sound : Objects.sounds)
			nodes.insert(sound);
	}

	bool refers(basic_event const &Event) const
	{
		basic_event::references references;
		Event.collect_references(references);
		return std::ranges::any_of(references.nodes, [this](void const *Node) { return nodes.contains(Node); })
		       || std::ranges::any_of(references.events, [this](basic_event const *Item) { return events.contains(Item); });
	}
};

std::string refusal_of_vehicles(object_sets const &Sets)
{
	auto const track = [&Sets](TTrack const *Track) { return Sets.tracks.contains(Track); };
	auto const eventListed = [&Sets](basic_event const *Event) { return Sets.events.contains(Event); };
	for (auto const *vehicle : Vehicles.sequence())
	{
		// one hidden while another player of a multiplayer session drives it comes back to its tracks (TDynamicObject::Show())
		if (vehicle != nullptr && vehicle->IsHidden() && std::ranges::any_of(Sets.tracks, [vehicle](TTrack const *Item) { return vehicle->ComesBackTo(Item); }))
			return std::format("the vehicle \"{}\" comes back to its track", vehicle->name());
		// one gone for good is let go of the tracks as the region goes (detach_gone()). a car of a road spawn point
		// taken off the road isn't: it's put on the road again, and its axles still know the tracks they were on
		if (vehicle == nullptr || left_for_good(*vehicle))
			continue;
		// either axle, and the track it's listed on, which may be another one than that of its leading axle
		if (track(vehicle->MyTrack) || track(vehicle->Axle0.GetTrack()) || track(vehicle->Axle1.GetTrack()))
			return std::format("the vehicle \"{}\" is on its track", vehicle->name());
		if (vehicle->Mechanik != nullptr && vehicle->Mechanik->holds(track, eventListed))
			return std::format("the driver of \"{}\" keeps its track or signal from the scan", vehicle->name());
	}
	return {};
}

// the vehicles gone for good refusal_of_vehicles() lets be: kept on the list of the vehicles, their axles are on the tracks they were
// last on and their drivers know the route they scanned last. they don't drive again, but one put on a track by hand (consistteleport)
// has its axles look at the tracks they're on (TTrackFollower::Place()), and the multiplayer list of the
// trains reads the section of the track of each driver (multiplayer::WyslijObsadzone()), so they're taken off the tracks which go,
// both axles
void detach_gone(object_sets const &Sets)
{
	auto const track = [&Sets](TTrack const *Track) { return Sets.tracks.contains(Track); };
	auto const regionEvent = [&Sets](basic_event const *Event) { return Sets.events.contains(Event); };
	for (auto *vehicle : Vehicles.sequence())
	{
		if (vehicle == nullptr || false == left_for_good(*vehicle))
			continue;
		if (track(vehicle->Axle0.GetTrack()) || track(vehicle->Axle1.GetTrack()))
		{
			vehicle->Axle0.Detach();
			vehicle->Axle1.Detach();
		}
		if (vehicle->Mechanik != nullptr && vehicle->Mechanik->holds(track, regionEvent))
			vehicle->Mechanik->forget_route();
	}
}

// what a launcher outside the region does to the objects in it: tests its memory cell or launches its event
std::string refusal_of_outside_launcher(object_sets const &Sets, TEventLauncher const &Launcher)
{
	if (Launcher.MemCell != nullptr && Sets.cells.contains(Launcher.MemCell))
		return std::format("the event launcher \"{}\" outside it tests its memory cell", Launcher.name());
	// a launcher of the whole package keeps the launches of the first event while it's deferred
	if (auto const global{Launcher.IsGlobal() || Launcher.IsRadioActivated()}; (false == global && Sets.events.contains(Launcher.Event1)) || Sets.events.contains(Launcher.Event2))
		return std::format("the event launcher \"{}\" outside it launches its event", Launcher.name());
	return {};
}

std::string refusal_of_events(object_sets const &Sets)
{
	for (auto const *queued{Events.begin()}; queued != nullptr; queued = queued->m_next)
	{
		if (Sets.events.contains(queued) || Sets.refers(*queued))
			return std::format("the event \"{}\" in the queue is of it or acts on it", queued->m_name);
	}
	for (auto const *outsideEvent : Events.sequence())
	{
		if (outsideEvent == nullptr || Sets.events.contains(outsideEvent))
			continue;
		if (Sets.refers(*outsideEvent))
			return std::format("the event \"{}\" outside it acts on it", outsideEvent->m_name);
		if (outsideEvent->m_sibling != nullptr && Sets.events.contains(outsideEvent->m_sibling))
			return std::format("the event \"{}\" outside it has its events of the same name appended", outsideEvent->m_name);
	}
	for (auto const *launcher : Events.launchers())
	{
		if (launcher == nullptr || Sets.launchers.contains(launcher))
			continue;
		if (auto refusal{refusal_of_outside_launcher(Sets, *launcher)}; false == refusal.empty())
			return refusal;
	}
	return {};
}

// a model outside the region with a part which sets off an event of the region at the end of its animation (<model>.<part>:done)
std::string refusal_of_outside_models(object_sets const &Sets)
{
	for (auto const *model : Instances.sequence())
	{
		if (model == nullptr || Sets.models.contains(model))
			continue;
		if (std::ranges::any_of(model->Animations(), [&Sets](auto const &Part) { return Sets.events.contains(Part->Event()); }))
			return std::format("the model \"{}\" outside it sets off its event at the end of an animation", model->name());
	}
	return {};
}

// what a track outside the region does to the objects in it: sets off its events, crosses its tracks, or moves with its track or model
std::string refusal_of_outside_track(object_sets const &Sets, TTrack const *Track)
{
	for (auto const *events : {&Track->m_events0, &Track->m_events1, &Track->m_events2, &Track->m_events0all, &Track->m_events1all, &Track->m_events2all})
	{
		if (std::ranges::any_of(*events, [&Sets](auto const &Item) { return Sets.events.contains(Item.second); }))
			return std::format("the track \"{}\" outside it sets off its events", Track->name());
	}
	if (std::ranges::any_of(Track->m_crossings, [&Sets](TTrack const *Other) { return Sets.tracks.contains(Other); }))
		return std::format("the track \"{}\" outside it crosses its tracks", Track->name());
	if (auto const *extension{Track->SwitchExtension.get()}; extension != nullptr)
	{
		if (Sets.events.contains(extension->evPlus) || Sets.events.contains(extension->evMinus))
			return std::format("the switch \"{}\" outside it sets off its events", Track->name());
		if (Sets.tracks.contains(extension->pNextAnim) || (Track->eType == tt_Table && Sets.models.contains(extension->pModel)))
			return std::format("the track \"{}\" outside it moves with its track or model", Track->name());
	}
	return {};
}

std::string refusal_of_tracks(object_sets const &Sets, region_objects const &Objects)
{
	std::unordered_set<TIsolated const *> sharedsections;
	for (auto const *track : Paths.sequence())
	{
		if (track == nullptr || Sets.tracks.contains(track))
			continue;
		if (auto refusal{refusal_of_outside_track(Sets, track)}; false == refusal.empty())
			return refusal;
		sharedsections.insert(track->Isolated.begin(), track->Isolated.end());
	}
	for (auto const *track : Objects.tracks)
	{
		if (auto refusal{refusal_of_inside_track(track, sharedsections)}; false == refusal.empty())
			return refusal;
	}
	for (auto const *traction : Traction.sequence())
	{
		if (traction == nullptr || traction->hvParallel == nullptr)
			continue;
		if (Sets.traction.contains(traction) != Sets.traction.contains(traction->hvParallel))
			return std::format("the parallel run of the wire \"{}\" crosses its edge", traction->name());
	}
	return {};
}

void forget_node(scene::basic_node *Node, scene::layer_item const Kind)
{
	if (GfxRenderer != nullptr)
		GfxRenderer->Forget_Node(Node);
	scene::Layers.count(Node->layer(), Kind, -1);
	scene::Layers.forget(Node);
	scene::Groups.remove(Node);
}

void release_events(region_objects const &Objects, std::uint64_t const LogicRegion)
{
	std::unordered_set<basic_event const *> const taken{Objects.events.begin(), Objects.events.end()};
	std::vector<std::string> names;
	for (auto *found : Events.take_out([&taken](basic_event const *Event) { return taken.contains(Event); }))
	{
		std::unique_ptr<basic_event> const takenEvent{found};
		names.push_back(takenEvent->m_name);
		scene::Groups.remove(takenEvent.get());
	}
	Events.defer_region(names, LogicRegion);
	std::unordered_set<TEventLauncher const *> const launchers{Objects.launchers.begin(), Objects.launchers.end()};
	for (auto *found : Events.take_out_launchers([&launchers](TEventLauncher const *Launcher) { return launchers.contains(Launcher); }))
	{
		std::unique_ptr<TEventLauncher> const launcher{found};
		if (false == launcher->IsGlobal() && false == launcher->IsRadioActivated())
			Region->erase(launcher.get());
		forget_node(launcher.get(), scene::layer_item::launcher);
	}
}

void release_paths(region_objects const &Objects)
{
	// the tracks the heat can buckle are looked for again among those left
	TTrack::reset_buckling();
	for (auto *track : Objects.tracks)
	{
		track_sleepers::forget_layout(*track);
		track->rebuild_geometry({});
		Region->erase_and_unregister(track);
		forget_node(track, scene::layer_item::track);
	}
	for (auto *track : Paths.release({Objects.tracks.begin(), Objects.tracks.end()}))
		std::unique_ptr<TTrack>{track}.reset();
	track_sleepers::outdate_layouts();
	// the fouling zones of the flank contacts are made again for the switches left
	Vehicles.tracks_changed();
	for (auto *traction : Objects.traction)
	{
		if (GfxRenderer != nullptr)
			GfxRenderer->Erase(traction->m_geometry);
		Region->erase_and_unregister(traction);
		forget_node(traction, scene::layer_item::traction);
	}
	for (auto *traction : Traction.release({Objects.traction.begin(), Objects.traction.end()}))
		std::unique_ptr<TTraction>{traction}.reset();
}

void release_nodes(region_objects const &Objects)
{
	std::unordered_set<TMemCell const *> const cells{Objects.cells.begin(), Objects.cells.end()};
	for (auto *cell : Objects.cells)
	{
		Region->erase(cell);
		forget_node(cell, scene::layer_item::memcell);
	}
	for (auto *cell : Memory.take_out([&cells](TMemCell const *Cell) { return cells.contains(Cell); }))
		std::unique_ptr<TMemCell>{cell}.reset();
	std::unordered_set<TAnimModel const *> const models{Objects.models.begin(), Objects.models.end()};
	for (auto *model : Objects.models)
	{
		Region->erase(model);
		forget_node(model, scene::layer_item::model);
	}
	for (auto *model : Instances.take_out([&models](TAnimModel const *Model) { return models.contains(Model); }))
		std::unique_ptr<TAnimModel>{model}.reset();
	std::unordered_set<sound_source const *> const sounds{Objects.sounds.begin(), Objects.sounds.end()};
	for (auto *sound : Objects.sounds)
		Region->erase(sound);
	for (auto *sound : Sounds.take_out([&sounds](sound_source const *Sound) { return sounds.contains(Sound); }))
		std::unique_ptr<sound_source>{sound}.reset();
}

std::string refusal_of_models(region_objects const &Objects)
{
	for (auto const *model : Objects.models)
	{
		// the sources of smoke keep the address of their model
		if (model->Model() != nullptr && false == model->Model()->smoke_sources().empty())
			return std::format("its model \"{}\" makes smoke", model->name());
		// a part on the move ends with an event, and is kept where it stops
		if (std::ranges::any_of(model->Animations(), [](auto const &Part) { return Part->InMovement(); }))
			return std::format("its model \"{}\" is moving", model->name());
	}
	return {};
}

// an object the region made anew, shown or hidden as the one let go of was. one the scenery hides was shown by an event, which a
// simulation snapshot has to know
void restore_visibility(scene::basic_node &Node, bool const Visible)
{
	Node.m_shownbyevent = Visible && false == Node.visible();
	Node.visible(Visible);
}

void keep_model(TAnimModel *Model, region_state::model &Kept)
{
	for (auto light{0}; light < iMaxNumLights; ++light)
	{
		auto const lightstate{Model->LightGet(light)};
		Kept.lights.push_back(lightstate.has_value() ? std::optional<float>{std::get<0>(*lightstate)} : std::nullopt);
	}
	for (auto const &part : Model->Animations())
	{
		if (auto const kinds{part->PoseKinds()}; kinds != 0 && false == part->NameGet().empty())
			Kept.poses.emplace_back(part->NameGet(), kinds, part->RotateAngles(), part->Translation());
	}
	for (std::size_t skin = 0; skin < Kept.skins.size(); ++skin)
		Kept.skins[skin] = Model->Material()->replacable_skins[skin + 1];
	Kept.visible = Model->visible();
}

void restore_model(region_state::model const &Kept, TAnimModel *Model)
{
	for (std::size_t light = 0; light < Kept.lights.size(); ++light)
	{
		if (Kept.lights[light].has_value())
			Model->LightSet(static_cast<int>(light), *Kept.lights[light]);
	}
	for (auto const &pose : Kept.poses)
	{
		if (auto const part{Model->GetContainer(pose.part)}; part != nullptr)
			part->SetPose(pose.angles, pose.shift, pose.kinds);
	}
	for (std::size_t skin = 0; skin < Kept.skins.size(); ++skin)
	{
		// only a changed one: a skin set takes the model out of the instanced draws
		if (Model->Material()->replacable_skins[skin + 1] != Kept.skins[skin])
			Model->SkinSet(static_cast<int>(skin + 1), Kept.skins[skin]);
	}
	restore_visibility(*Model, Kept.visible);
}

} // namespace

std::string refusal(region_objects const &Objects)
{
	if (auto reason{refusal_of_models(Objects)}; false == reason.empty())
		return reason;
	object_sets const sets{Objects};
	if (auto reason{refusal_of_vehicles(sets)}; false == reason.empty())
		return reason;
	if (auto reason{refusal_of_events(sets)}; false == reason.empty())
		return reason;
	if (auto reason{refusal_of_outside_models(sets)}; false == reason.empty())
		return reason;
	return refusal_of_tracks(sets, Objects);
}

region_state keep(region_objects const &Objects)
{
	region_state state;
	for (auto const *track : Objects.tracks)
	{
		auto &kept{state.tracks.emplace_back()};
		if (track->eType == tt_Switch)
			kept.switchstate = track->GetSwitchState();
		kept.velocity = track->velocity_limit();
		kept.damage = track->iDamageFlag;
		if (auto const *extension{track->SwitchExtension.get()}; extension != nullptr)
		{
			kept.runthrough = extension->m_runthrough;
			kept.refusaltold = extension->m_throwrefusaltold;
			kept.splittold = extension->m_splittold;
		}
		kept.visible = track->visible();
	}
	for (auto const *traction : Objects.traction)
		state.traction.push_back(traction->visible());
	for (auto const *cell : Objects.cells)
		state.cells.emplace_back( cell->Text(), cell->Value1(), cell->Value2(), false == cell->StopCommand(), cell->visible() );
	for (auto *model : Objects.models)
		keep_model(model, state.models.emplace_back());
	for (auto const *launcher : Objects.launchers)
		state.launchers.push_back(launcher->timer());
	return state;
}

region_births births(region_objects const &Objects)
{
	return {Paths.births_of(Objects.tracks),     Traction.births_of(Objects.traction), Memory.births_of(Objects.cells),
	        Instances.births_of(Objects.models), Sounds.births_of(Objects.sounds),     Events.births_of(Objects.launchers),
	        Events.births_of(Objects.events)};
}

region_tally tally(region_objects const &Objects, region_births const &Births)
{
	region_tally result;
	for (std::size_t index = 0; index < std::min(Objects.tracks.size(), Births.tracks.size()); ++index)
		result.add_track(*Objects.tracks[index], Births.tracks[index]);
	for (std::size_t index = 0; index < std::min(Objects.cells.size(), Births.cells.size()); ++index)
		result.add_cell(*Objects.cells[index], Births.cells[index]);
	for (std::size_t index = 0; index < std::min(Objects.events.size(), Births.events.size()); ++index)
		result.add_event(*Objects.events[index], Births.events[index]);
	result.launchers = Objects.launchers.size();
	return result;
}

void settle(region_objects const &Objects, region_births const &Births)
{
	Paths.settle(Objects.tracks, Births.tracks);
	Traction.settle(Objects.traction, Births.traction);
	Memory.settle(Objects.cells, Births.cells);
	Instances.settle(Objects.models, Births.models);
	Sounds.settle(Objects.sounds, Births.sounds);
	Events.settle(Objects.launchers, Births.launchers);
	Events.settle(Objects.events, Births.events);
}

std::vector<TIsolated *> release(region_objects const &Objects, std::uint64_t const LogicRegion)
{
	object_sets const sets{Objects};
	detach_gone(sets);
	// the isolated sections stay, with their axles: those whose events or memory cell go are bound again as the region loads
	std::vector<TIsolated *> unbound;
	for (auto *isolated{TIsolated::Root()}; isolated != nullptr; isolated = isolated->Next())
	{
		auto changed{false};
		for (auto **eventSlot : {&isolated->evBusy, &isolated->evFree, &isolated->evInc, &isolated->evDec})
		{
			if (*eventSlot != nullptr && sets.events.contains(*eventSlot))
			{
				*eventSlot = nullptr;
				changed = true;
			}
		}
		if (isolated->pMemCell != nullptr && sets.cells.contains(isolated->pMemCell))
		{
			isolated->pMemCell = nullptr;
			changed = true;
		}
		if (changed)
			unbound.push_back(isolated);
	}
	// the road points stay too: those tied to its rails or its memory cells tie themselves anew to what is left, and again as it loads
	Roadpoints.let_go(sets.tracks, sets.cells);
	Blackbox.scenery_released(sets.tracks, sets.cells);
	// the thread laying out the sleepers reads the links of the tracks with no lock
	track_sleepers::settle_background();
	release_events(Objects, LogicRegion);
	release_paths(Objects);
	release_nodes(Objects);
	scene::Groups.update_map();
	return unbound;
}

bool restore(region_state const &savedState, region_objects const &Objects)
{
	if (savedState.tracks.size() != Objects.tracks.size() || savedState.traction.size() != Objects.traction.size() || savedState.cells.size() != Objects.cells.size()
	    || savedState.models.size() != Objects.models.size() || savedState.launchers.size() != Objects.launchers.size())
		return false;
	for (std::size_t index = 0; index < Objects.tracks.size(); ++index)
	{
		auto *track{Objects.tracks[index]};
		auto const &kept{savedState.tracks[index]};
		if (kept.switchstate >= 0 && track->eType == tt_Switch && kept.switchstate != track->GetSwitchState())
			track->Switch(kept.switchstate);
		track->velocity_limit(kept.velocity);
		track->iDamageFlag = kept.damage;
		if (track->SwitchExtension != nullptr)
		{
			track->SwitchExtension->m_runthrough = kept.runthrough;
			track->SwitchExtension->m_throwrefusaltold = kept.refusaltold;
			track->SwitchExtension->m_splittold = kept.splittold;
		}
		restore_visibility(*track, kept.visible);
	}
	for (std::size_t index = 0; index < Objects.traction.size(); ++index)
		restore_visibility(*Objects.traction[index], savedState.traction[index]);
	for (std::size_t index = 0; index < Objects.cells.size(); ++index)
	{
		auto *cell{Objects.cells[index]};
		auto const &kept{savedState.cells[index]};
		cell->UpdateValues(kept.text, kept.value1, kept.value2, basic_event::flags::text | basic_event::flags::value1 | basic_event::flags::value2);
		if (kept.sent)
			cell->StopCommandSent();
		cell->visible(kept.visible);
	}
	for (std::size_t index = 0; index < Objects.models.size(); ++index)
		restore_model(savedState.models[index], Objects.models[index]);
	for (std::size_t index = 0; index < Objects.launchers.size(); ++index)
		Objects.launchers[index]->timer(savedState.launchers[index]);
	return true;
}

} // namespace simulation::region_release

// the streaming of the models of version 8 (simulation/keptmodels.h): a model let go of keeps all of its state, as a region does, and a
// model made gets what was kept of it, only what was set
namespace simulation::kept_models {

void KeepModel(TAnimModel &Model)
{
	region_release::region_state::model kept;
	region_release::keep_model(&Model, kept);
	auto &state{For(Model.name())};
	state = {};
	state.lights = std::move(kept.lights);
	for (auto &pose : kept.poses)
		state.poses.emplace_back(std::move(pose.part), pose.kinds, pose.angles, pose.shift);
	for (std::size_t skin = 0; skin < kept.skins.size(); ++skin)
		state.skins[skin] = kept.skins[skin];
	state.visible = kept.visible;
}

void ApplyKeptModel(TAnimModel &Model)
{
	auto const kept{Take(Model.name())};
	if (false == kept.has_value())
		return;
	for (std::size_t light = 0; light < kept->lights.size(); ++light)
	{
		if (kept->lights[light].has_value())
			Model.LightSet(static_cast<int>(light), *kept->lights[light]);
	}
	for (auto const &pose : kept->poses)
	{
		// marked as animated, as the event's init marks the part of a model made at the start: a part with no transform of its own is
		// drawn without its pose otherwise
		if (auto const part{Model.GetContainer(pose.part)}; part != nullptr)
		{
			part->WillBeAnimated();
			part->SetPose(pose.angles, pose.shift, pose.kinds);
		}
	}
	for (std::size_t skin = 0; skin < kept->skins.size(); ++skin)
	{
		// only a changed one: a skin set takes the model out of the instanced draws
		if (kept->skins[skin].has_value() && Model.Material()->replacable_skins[skin + 1] != *kept->skins[skin])
			Model.SkinSet(static_cast<int>(skin + 1), *kept->skins[skin]);
	}
	if (kept->visible.has_value())
		Model.visible(*kept->visible);
}

} // namespace simulation::kept_models
