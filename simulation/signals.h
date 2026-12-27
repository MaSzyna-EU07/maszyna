/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <iosfwd>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "signalling/signalnetwork.h"
#include "world/Event.h"
#include "world/worldsourcesignal.h"

// the signals of the scenery written as node ... signal ... endsignal (docs/signalling.md, step 2). each has what the scenery knows
// a signal of a template by: its memory cell (<name>_sem_mem, of a warning disc <name>_sem_distmem), the event which reads it
// (<name>_sem_info, <name>_sem_distinfo), and an event for each aspect it can show (<name>_s10,
// <name>_sz1). it lights the model instances its statement names. what to ask of which signal stays with the
// events and the scripts of the scenery
namespace simulation {

// where the signals write what they show: the memory cell and the model instance, by their names
class SignalOutput
{
  public:
	virtual ~SignalOutput() = default;

	virtual void WriteCell(std::string const &Cell, signalling::SignalCell const &Values) = 0;
	// the lights of the model as the event lights gives them: -1 leaves one as it is. false where there is no such model
	virtual bool Light(std::string const &Model, std::span<int const> Values) = 0;
	// whether the scenery has the event, in a region of the logic not loaded yet too
	virtual bool Knows(std::string const &Event) const = 0;
	virtual void Launch(std::string const &Event) = 0;
};

class SignalTable
{
  public:
	// Output has to live as long as the table
	explicit SignalTable(SignalOutput &Output) : m_output{Output} {}

	// adds a signal, at stop, a block signal at proceed; false where there is one of the name already
	bool Add(world_source_signal::PlacedSignal Placed);
	// the events of the aspects the signal can show, by the part after its name: s1, s10, sz1
	std::vector<std::string_view> EventsOf(std::string_view Name) const;
	// the part of the names of its cell and of the event reading it after the name of the signal; empty for a signal without a cell
	std::string_view CellSuffix(std::string_view Name) const;
	std::string_view ReadingSuffix(std::string_view Name) const;

	// what the signal of the memory cell tells, with its head, while the cell holds what the signal wrote into it: an event of the
	// scenery may write to the cell too, and what it wrote then counts. none for a cell of no signal
	struct Told
	{
		signalling::Indication indication;
		signalling::Head const &head;
	};
	std::optional<Told> ToldBy(std::string_view Cell, signalling::SignalCell const &Held) const;

	// asks the signal by the event of an aspect; false where it can't show it, and it stays at what it showed
	bool AskByAlias(std::string_view Name, std::string_view Event);
	// puts out the substitute signals whose time has passed
	void Update();
	// writes the cells and the lamps of all of them, once the scenery is loaded
	void ShowAll();
	// lights the models which weren't there when their signal last lit them: they may have come with a region of the logic. what else
	// the signals write, and the models lit already, stay as the scenery has them
	void LightMissing();
	// the models the signals light
	std::vector<std::string> Models() const;
	// the models the signals name which weren't there, each after its signal
	std::vector<std::pair<std::string, std::string>> Missing() const;
	// the signals the statements tell which have no event of a warning disc or a repeater, each after the signal which tells it
	std::vector<std::pair<std::string, std::string>> Untold() const;
	// the aspects the statement of the signal gives something for which its head never shows, as with a name written wrong
	std::vector<std::string> UnusedAspects(std::string_view Name) const;

	bool Empty() const { return m_signals.empty(); }
	void ExportAsText(std::ostream &Output) const;

	// for a snapshot
	std::vector<std::string_view> Names() const;
	signalling::SignalState const *Find(std::string_view Name) const;
	bool Restore(std::string_view Name, signalling::SignalRequest const &Request, std::optional<double> SubstituteUntil);

  private:
	struct Entry
	{
		world_source_signal::PlacedSignal placed;
		signalling::SignallingSystem const *system{nullptr};
		signalling::SignalNetwork *network{nullptr};
		// the instances which weren't there when it last lit its models
		std::set<std::string, std::less<>> missing;
	};

	Entry const *find(std::string_view Name) const;
	// the change of the lamps out of a snapshot, that of the indicator of the track alone, and that of a repeater by its sp1 to sp4, which
	// the templates make for its own lamps, isn't told to the discs
	enum class Telling
	{
		no,
		yes
	};
	void showChanged(Telling Discs);
	void tell(std::string_view Name, Entry const &Signal);
	// the event by which the told signal announces what another one shows: os1 to os4 of a warning disc, sp1 to sp4 of a repeater.
	// empty where the scenery has none
	std::string announcingEvent(std::string const &Told, int Number) const;
	void show(std::string_view Name, Entry &Signal);
	void light(std::string_view Name, Entry &Signal, std::span<world_source_signal::SignalModel const> Models);

	SignalOutput &m_output;
	std::map<std::string, Entry, std::less<>> m_signals;
	// the signals of each system, by its name: one refers to another of its own system
	std::map<std::string, std::unique_ptr<signalling::SignalNetwork>, std::less<>> m_networks;
};

extern SignalTable Signals;

// the event of an aspect of a signal, as the events of the templates: asks the signal for it
class SignalEvent : public basic_event
{
  public:
	SignalEvent(std::string Signal, std::string Alias);

	void init() override { /* the signal is looked up when the event runs */ }

  private:
	std::string type() const override { return "signal"; }
	void deserialize_(cParser &Input, scene::scratch_data &Scratchpad) override { /* made by the signals, not read from a file */ }
	void run_() override;
	void export_as_text_(std::ostream &Output) const override { /* written with its signal */ }

	std::string m_signal;
	std::string m_alias;
};

} // namespace simulation
