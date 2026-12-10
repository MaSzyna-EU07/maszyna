/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <string>
#include <unordered_set>

// the events of a repeated name (event_manager::insert()): they follow in the order of their statements in the scenery file, whatever
// order the regions of the logic load in and are let go of (world.regions). the first of them leads: it doesn't run, the events appended
// to it do, unless the events are joined (doczepka, taki wirtualny multiple bez warunków). an event has the name, the next event of the
// name (m_sibling), whether it is only scanned (m_passive), the order of its statement (StatementOrder()) and the lead
// (LeadRepeatedName())
template <class Event_>
class repeated_names {

public:
    // puts Event among the events of its name, Lead the first of them. returns: true if Event comes first, and takes the lead
    bool
        Link( Event_ &Lead, Event_ &Event, bool const Joined ) {
            if( Event.StatementOrder() < Lead.StatementOrder() ) {
                Event.m_sibling = &Lead;
                Lead.m_passive = false; // ten doczepiony może być tylko kolejkowany
                leadsTakenOut.erase( Event.m_name );
                if( false == Joined ) {
                    // dezaktywacja pierwotnego - taka proteza na wsteczną zgodność
                    Lead.LeadRepeatedName( false );
                    Event.LeadRepeatedName( true );
                }
                return true;
            }
            auto *previous { &Lead };
            while( previous->m_sibling != nullptr && previous->m_sibling->StatementOrder() <= Event.StatementOrder() ) {
                previous = previous->m_sibling;
            }
            Event.m_sibling = previous->m_sibling;
            previous->m_sibling = &Event;
            Event.m_passive = false;
            if( false == Joined && false == leadsTakenOut.contains( Event.m_name ) ) {
                Lead.LeadRepeatedName( true );
            }
            return false; }
    // the first event of a name in a collection with none of it
    void
        First( std::string const &Name ) {
            leadsTakenOut.erase( Name ); }
    // the lead of the name was taken out with its region: the event first in the order left doesn't lead, as it doesn't with the region
    // in, until an event of an earlier statement comes
    void
        LeadTakenOut( std::string const &Name ) {
            leadsTakenOut.insert( Name ); }
    // the events left after those Taken holds were taken out, linked past them in their order
    template <class Sequence_, class Taken_>
    static
    void
        Relink( Sequence_ &Events, Taken_ const &Taken ) {
            for( auto *event : Events ) {
                while( event != nullptr && event->m_sibling != nullptr && Taken.contains( event->m_sibling ) ) {
                    event->m_sibling = event->m_sibling->m_sibling;
                }
            } }

private:
    std::unordered_set<std::string> leadsTakenOut;
};
