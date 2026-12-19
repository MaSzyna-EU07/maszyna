/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what a balise group of the ETCS transmits, field by field in the panel of the ATP tool (application/editormodeatp.h): the
// authority at a signal, a level transition order, the track conditions, temporary speed restrictions, a mode profile, a text.
// the fields are those of world/EtcsBalise.h, which writes them into the data of the point

#pragma once

#include <optional>
#include <string>

#include "world/EtcsBalise.h"

// a place of the content picked by a click on the tracks ahead of the group: the start or the end of an entry of one of its lists,
// or the border of its level transition
struct EtcsPick
{
	enum class List
	{
		condition,
		restriction,
		modeArea,
		crossing,
		levelBorder,
		routeVia, // the track a variant of the route is for
		crossingDisc // the crossing of the crossing warning disc of the group
	};
	List list{List::condition};
	int index{0};
	bool end{false};

	bool operator==(EtcsPick const &) const = default;
};

// the content edited. BoundToSignal: the point belongs to a signal; Variant: the content is of a variant, which has no authority of
// its own; Pick: set as a place is to be picked on the tracks, reset when the picking is given up. returns: true once a field was
// changed
bool RenderEtcsBalise(EtcsBaliseContent &Content, bool const BoundToSignal, bool const Variant, std::optional<EtcsPick> &Pick);
// the place picked Distance [m] ahead of the group given to the content
void ApplyEtcsPick(EtcsBaliseContent &Content, EtcsPick const &Pick, double const Distance);
// the name of a track condition, with the signs of the PKP PLK which stand at it, in the language of the editor
char const *EtcsTrackConditionLabel(physics::EtcsTrackConditionKind const Kind);
// how many balises the group has, and why
void RenderEtcsBaliseGroup(TrackPointDefinition const &Point);
// what the group sends in short, for a list of the points: "authority, L2 at 300 m, conditions: 2..."
std::string EtcsBaliseSummary(TrackPointDefinition const &Point);
