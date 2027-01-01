/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// a chain of the catenary turned round, joined with another one and cut in the editor: what stands in its spans (section insulators,
// electrical connections, the shared contact wire set by hand) is written as "the span after <pole>", so it has to follow its span
#pragma once
#include "world/catenary_suspension.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace catenary
{

// how far from its pole a connection is when its entry gives no distance (m)
inline constexpr double kConnectionFromPole{1.5};

// the place of the suspension in the list of the chain; their number: it isn't there
inline std::size_t chain_position(chain const &Chain, std::string_view const Name)
{
	return static_cast<std::size_t>(std::ranges::find(Chain.suspensions, Name) - Chain.suspensions.begin());
}

// the insulators in the order of their spans
inline void sort_insulators(chain &Chain)
{
	std::ranges::stable_sort(Chain.insulators, {}, [&Chain](chain::section_insulator const &Insulator) { return chain_position(Chain, Insulator.after); });
}

// the supply past the insulator: of the chain where the insulator gives none
inline std::string insulator_power(chain const &Chain, chain::section_insulator const &Insulator)
{
	return Insulator.power.empty() ? Chain.power : Insulator.power;
}

// the supply of the wires past the span after the pole on Position: the one past the last insulator up to there
inline std::string chain_power_past(chain const &Chain, std::size_t const Position)
{
	auto power{Chain.power};
	auto last{std::size_t{0}};
	for (auto const &insulator : Chain.insulators)
	{
		auto const at{chain_position(Chain, insulator.after)};
		if (at > Position || at < last)
			continue;
		power = insulator_power(Chain, insulator);
		last = at;
	}
	return power;
}

// the connection goes to the feeder of an earthing entry, not to another chain
inline bool connects_feeder(chain::connection const &Connection)
{
	return Connection.card == "0650" || Connection.card == "0652";
}

// the spans a fitting can stand in. Anchored: with the one from the last pole to the anchor
inline std::size_t fitting_spans(chain const &Chain, bool const Anchored)
{
	return Chain.suspensions.size() - (Anchored || Chain.suspensions.empty() ? 0 : 1);
}

// how many section insulators and connections drop_loose_fittings() takes away
inline std::size_t loose_fittings(chain const &Chain, bool const Anchored)
{
	auto const spans{fitting_spans(Chain, Anchored)};
	auto const loose = [&Chain, spans](auto const &Fitting) { return chain_position(Chain, Fitting.after) >= spans; };
	return static_cast<std::size_t>(std::ranges::count_if(Chain.insulators, loose) + std::ranges::count_if(Chain.connections, loose));
}

// what stands in a span which isn't there: after a pole of another chain, or after the last pole. Anchored: past the last pole the span
// to the anchor stays
inline void drop_loose_fittings(chain &Chain, bool const Anchored)
{
	auto const spans{fitting_spans(Chain, Anchored)};
	auto const loose = [&Chain, spans](std::string_view const After) { return chain_position(Chain, After) >= spans; };
	std::erase_if(Chain.insulators, [&loose](auto const &Insulator) { return loose(Insulator.after); });
	std::erase_if(Chain.connections, [&loose](auto const &Connection) { return loose(Connection.after); });
}

// the chain has a section break: its two ends aren't alike there (the entry names the first of the two poles), so it can't be turned round
inline bool has_section_break(chain const &Chain)
{
	return std::ranges::any_of(Chain.section_break, [](chain::break_end const &Met) { return false == Met.pole.empty(); });
}

// what keeps a chain from being joined by its pole on Position: that end is clamped to the wires of another chain at a section break, or the
// chain would have to be turned round (Turned) with one
enum class join_obstacle
{
	none,
	clamped_end,
	turned_break
};
inline join_obstacle joining_obstacle(chain const &Chain, std::size_t const Position, bool const Turned)
{
	if (false == Chain.section_break[Position == 0 ? 0 : 1].pole.empty())
		return join_obstacle::clamped_end;
	return Turned && has_section_break(Chain) ? join_obstacle::turned_break : join_obstacle::none;
}

// a suspension put into the list of the chain before Position (its number of suspensions: at the end) would come among the four points of a
// section break: the two poles, the one between them and the clamp. They are counted from the end of the chain, so the break would be gone
inline bool inside_section_break(chain const &Chain, std::size_t const Position)
{
	auto const count{Chain.suspensions.size()};
	auto const &[start, end]{Chain.section_break};
	auto const first{start.pole.empty() ? count : chain_position(Chain, start.pole)};
	auto const second{end.pole.empty() ? count : chain_position(Chain, end.pole)};
	return (first < count && Position <= first + 2) || (second < count && Position > second);
}

// the section breaks of Chain with the chain Old, called New now. OnNew: Old was cut in two and this part of it has the new name; the break
// goes with its pole. Returns whether there was one
inline bool repoint_section_breaks(chain &Chain, std::string_view const Old, std::string_view const New, chain const *const OnNew)
{
	auto touched{false};
	for (auto &met : Chain.section_break)
	{
		if (met.pole.empty() || met.other != Old || (OnNew != nullptr && chain_position(*OnNew, met.pole) >= OnNew->suspensions.size()))
			continue;
		met.other = New;
		touched = true;
	}
	return touched;
}

// the chain the other way round: what is at its ends (the anchors, the holders of the middle anchor's rope) changes ends with the list,
// what stands in a span is counted from the other pole of it. Lengths: of the spans between its poles, in plan (m). Not for a chain with a
// section break (joining_obstacle)
inline void reverse_chain(chain &Chain, std::span<double const> const Lengths)
{
	// a fitting in the span to the anchor would come before the first pole, which no entry can say
	drop_loose_fittings(Chain, false);
	sort_insulators(Chain);
	// the supply past every insulator, then the one before it: the way round the first is the last
	std::vector<std::string> powers{Chain.power};
	for (auto const &insulator : Chain.insulators)
		powers.push_back(insulator_power(Chain, insulator));
	Chain.power = powers.back();
	for (std::size_t k = 0; k < Chain.insulators.size(); ++k)
		Chain.insulators[k].power = powers[k] == Chain.power ? std::string{} : powers[k];

	auto const other_pole = [&Chain, Lengths](std::string &After, double &At, double const Unset) {
		auto const position{chain_position(Chain, After)};
		After = Chain.suspensions[position + 1];
		auto const from{At < 0.0 ? Unset : At};
		// in the middle of the span it stays there
		At = from < 0.0 || position >= Lengths.size() ? -1.0 : std::max(Lengths[position] - from, 0.0);
	};
	for (auto &insulator : Chain.insulators)
		other_pole(insulator.after, insulator.at, -1.0);
	for (auto &connection : Chain.connections)
		other_pole(connection.after, connection.at, kConnectionFromPole);
	// "start": the span from the anchor at the beginning
	for (auto &[after, sharing] : Chain.shared)
	{
		auto const next{after == "start" ? std::size_t{0} : chain_position(Chain, after) + 1};
		after = next < Chain.suspensions.size() ? Chain.suspensions[next] : std::string{"start"};
	}

	std::ranges::reverse(Chain.suspensions);
	sort_insulators(Chain);
	std::swap(Chain.anchor_start, Chain.anchor_end);
	std::swap(Chain.anchor_start_contact, Chain.anchor_end_contact);
	std::swap(Chain.middle_heights[0], Chain.middle_heights[1]);
	std::swap(Chain.middle_ground[0], Chain.middle_ground[1]);
	std::swap(Chain.isolated[0], Chain.isolated[1]);
	std::swap(Chain.isolated_at[0], Chain.isolated_at[1]);
	std::swap(Chain.isolated_hidden[0], Chain.isolated_hidden[1]);
	// the single pair goes on towards the same anchor
	for (auto &pair : Chain.pairs)
		pair.end = false == pair.end;
}

// "from_at" / "to_at" of a disconnector whose lead is on Point of Chain, for the lead to stay in its span once the chain is joined
// (Reversed: turned round first). Without a sign it goes past the pole, below zero to the span before it, and where the pole has one
// span only, to that one
inline double lead_distance(chain const &Chain, std::string_view const Point, double const At, bool const Reversed)
{
	auto const position{chain_position(Chain, Point)};
	auto const before{position > 0 || false == Chain.anchor_start.empty()};
	auto const after{position + 1 < Chain.suspensions.size() || false == Chain.anchor_end.empty()};
	if (position >= Chain.suspensions.size() || (false == before && false == after))
		return At;
	auto const onwards{after && (At >= 0.0 || false == before)};
	// nearer than that no lead is clamped on, and a zero has no sign
	auto const distance{std::max(std::abs(At), 0.3)};
	return onwards == Reversed ? -distance : distance;
}

// Second put on at the end of Chain, with what stands in its spans; its wires are supplied from the source of Chain, but for the
// sections which its insulators give another source than its own
inline void append_chain(chain &Chain, chain Second)
{
	auto const append = [](auto &To, auto const &From) { To.insert(To.end(), From.begin(), From.end()); };
	drop_loose_fittings(Chain, false);
	drop_loose_fittings(Second, false == Second.anchor_end.empty());
	// the spans to the anchors of the joined ends are gone
	std::erase_if(Chain.shared, [&Chain](auto const &Shared) { return false == Chain.suspensions.empty() && Shared.first == Chain.suspensions.back(); });
	std::erase_if(Second.shared, [](auto const &Shared) { return Shared.first == "start"; });
	// so are the single pairs towards them: left there, they would go on through the other chain
	std::erase_if(Chain.pairs, [](auto const &Pair) { return Pair.end; });
	std::erase_if(Second.pairs, [](auto const &Pair) { return false == Pair.end; });
	// its own source goes with it, also from the insulators written with it: left there, it would go on past them with the chain
	// showing another one
	for (auto &insulator : Second.insulators)
		if (insulator.power == Second.power)
			insulator.power.clear();
	// two parts of one chain need no connection
	std::erase_if(Chain.connections, [&Second](auto const &Connection) { return false == connects_feeder(Connection) && Connection.other == Second.name; });
	std::erase_if(Second.connections, [&Chain](auto const &Connection) { return false == connects_feeder(Connection) && Connection.other == Chain.name; });
	append(Chain.suspensions, Second.suspensions);
	append(Chain.second_net, Second.second_net);
	append(Chain.messenger_from, Second.messenger_from);
	append(Chain.free_wires, Second.free_wires);
	append(Chain.pairs, Second.pairs);
	append(Chain.insulators, Second.insulators);
	append(Chain.connections, Second.connections);
	append(Chain.shared, Second.shared);
	sort_insulators(Chain);
	// the joined ends are inside the chain now: it ends where Second ended, with what that end had
	Chain.anchor_end = Second.anchor_end;
	Chain.anchor_end_contact = Second.anchor_end_contact;
	Chain.isolated[1] = Second.isolated[1];
	Chain.isolated_at[1] = Second.isolated_at[1];
	Chain.isolated_hidden[1] = Second.isolated_hidden[1];
	Chain.section_break[1] = Second.section_break[1];
	if (Chain.middle.empty() && false == Second.middle.empty())
	{
		Chain.middle = Second.middle;
		Chain.middle_device = Second.middle_device;
		std::ranges::copy(Second.middle_heights, std::begin(Chain.middle_heights));
		Chain.middle_dismantled = Second.middle_dismantled;
		Chain.middle_ground = Second.middle_ground;
		Chain.middle_skin = Second.middle_skin;
	}
}

// the single pairs of a part of a chain: one which began in the other part and goes on through the whole of this one begins at its first pole
// past the cut, one towards the other end of the chain stays there
inline void part_pairs(chain &Part, bool const Start)
{
	auto const outside = [&Part](chain::wire_pair const &Pair) { return chain_position(Part, Pair.from) >= Part.suspensions.size(); };
	std::erase_if(Part.pairs, [&outside, Start](auto const &Pair) { return Pair.end == Start && outside(Pair); });
	for (auto &pair : Part.pairs)
		if (outside(pair) && false == Part.suspensions.empty())
			pair.from = Start ? Part.suspensions.back() : Part.suspensions.front();
}

// the section break of a part of a chain: only at the end which the part keeps, and with all its four points (the two poles, the one between
// them and the clamp)
inline void part_section_break(chain &Part, bool const Start)
{
	Part.section_break[Start ? 1 : 0] = {};
	if (auto &met{Part.section_break[Start ? 0 : 1]}; Part.suspensions.size() < 4 || chain_position(Part, met.pole) >= Part.suspensions.size())
		met = {};
}

// the poles From..To-1 of the chain with what stands in the spans between them. Start: the part with the beginning of the chain,
// otherwise the one with its end
inline chain chain_part(chain const &Before, std::size_t const From, std::size_t const To, bool const Start)
{
	auto const &list{Before.suspensions};
	chain result{Before};
	result.suspensions.assign(list.begin() + static_cast<std::ptrdiff_t>(From), list.begin() + static_cast<std::ptrdiff_t>(To));
	auto const has = [&result](std::string const &Name) { return std::ranges::find(result.suspensions, Name) != result.suspensions.end(); };
	if (Start)
	{
		result.anchor_end.clear();
		result.anchor_end_contact.clear();
	}
	else
	{
		result.anchor_start.clear();
		result.anchor_start_contact.clear();
		// past an insulator which stays in the other part, or goes with the span
		if (From > 0)
			result.power = chain_power_past(Before, From - 1);
		// past an insulator which gives no supply there was the one of the whole chain
		for (auto &insulator : result.insulators)
			if (insulator.power.empty() && result.power != Before.power)
				insulator.power = Before.power;
	}
	if (false == has(result.middle))
		result.middle.clear();
	std::erase_if(result.messenger_from, [&has](auto const &Pair) { return false == has(Pair.first); });
	std::erase_if(result.second_net, [&has](std::string const &Name) { return false == has(Name); });
	std::erase_if(result.free_wires, [&has](auto const &Free) { return false == has(Free.first); });
	part_pairs(result, Start);
	part_section_break(result, Start);
	drop_loose_fittings(result, false == result.anchor_end.empty());
	std::erase_if(result.shared, [&has, Start](auto const &Shared) { return Shared.first == "start" ? false == Start : false == has(Shared.first); });
	if (false == result.parallel.empty() && result.suspensions.size() < 2)
		result.parallel.clear();
	return result;
}

} // namespace catenary
