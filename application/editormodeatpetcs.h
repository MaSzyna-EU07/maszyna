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

#include "world/EtcsBalise.h"

// the content edited. BoundToSignal: the point belongs to a signal; Variant: the content is of a variant, which has no authority of
// its own. returns: true once a field was changed
bool RenderEtcsBalise(EtcsBaliseContent &Content, bool const BoundToSignal, bool const Variant);
