/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Catenary: the spans of the new catenary (chains, TTraction with m_catenary) and the power supplies of the scenery as a direct current circuit
// (world/catenary_power.h). The old catenary (node traction outside a chain) is still computed in the old way.
// Rules of the connections (stage B of the plan, tests/catenary/ZASILANIE.md):
// - spans joined by their ends (hvNext) are a single node if they have the same power supply or one of them has the name of a section (section
// cabin, entry "section") - as in the old catenary; different power supplies = a gap (section insulator, insulated overlap);
// - spans of a common running (overlap) with the same power supply are joined by those of their ends which lie next to each other (links 0640);
// - a power supply is connected with a cable to the nearest end of a span with its name in each part of the catenary, a section cabin (entry
// "section") is a busbar without a source, connected in the same way - it joins the catenaries of both tracks;
// - parts of the catenary without any power supply remain in the old way (the voltage of the entry of the span), so that the current isn't turned off in sceneries
// where the name of a power supply has no entry.
#pragma once

#include <string>
#include <string_view>

class TTraction;

// something changed in the catenary or in the power supplies: the circuit has to be rebuilt before the next step
void catenary_power_changed();
// step of the circuit: solution with the load of the vehicles reported since the previous step, high-speed circuit breakers
void catenary_power_update( double Dt );
// voltage for a pantograph on a span (the load Current [A] is reported for the next step); false - the span isn't in the circuit
// (old catenary or a part without a power supply) and is computed in the old way
// Along: place of the pantograph on the span (0 - pPoint1, 1 - pPoint2); <0 - unknown (middle of the span)
bool catenary_power_voltage( TTraction const &Span, double Current, double Along, double &Voltage );

// state of a power supply in the circuit (for the panel and the preview); false when the power supply isn't in the circuit of the new catenary
struct catenary_power_feeder {
    double current { 0.0 };        // A
    double voltage { 0.0 };        // V on the busbar of the power supply
    bool tripped { false };
    bool locked { false };
    bool conducting { true };
    double timer { 0.0 };          // s, since the trip (with the breaker open)
    int trips { 0 };               // consecutive trips
};
bool catenary_power_feeder_state( std::string const &Name, catenary_power_feeder &State );
// preview of the circuits in the editor (user 2026-11-30): the part of the circuit (island) which the span belongs to at the place Point (projected onto
// the span; a span with a section insulator has two). The number is a hash of the name of the power supply of the part (circuit::island_feed): it doesn't change
// when the circuit is divided elsewhere, but by itself it doesn't mean "connected": two parts supplied from a single substation (e.g. from
// both sides, with an open section disconnector between them) are joined by its busbar, so they have the same number, although along the track they are
// cut apart. -1 - without a power supply (disconnected, behind an open disconnector, outside the circuit). Earthed: there is a short to the rails in this part
// (an earthed disconnector)
int catenary_power_island_near( TTraction const &Span, glm::dvec3 const &Point, bool &Earthed );
// simple mode (user 2026-11-30): a span of a chain without a substation / cabin and without a power supply of the scenery, not connected with such ones -
// it has the nominal voltage of the chain, without a circuit (disconnectors, insulators and breakers do nothing)
bool catenary_power_basic( TTraction const &Span );
// state of an outlet of a substation / cabin of the new catenary (breaker "substation.outlet"); false - it isn't in the circuit
struct catenary_power_outlet {
    double current { 0.0 };        // A, from the busbar to the catenary
    bool tripped { false };
    bool locked { false };         // locked after the last reclosing
    bool shorted { false };        // last test of the line: a short
    double timer { 0.0 };          // s, since the trip
    int trips { 0 };
};
bool catenary_power_outlet_state( std::string_view Name, catenary_power_outlet &Outlet );
