/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>
#include <cstdint>
#include <string>
#include <string_view>
#include <unordered_map>

// returns: true for a name of which only the first event loaded is kept, event_manager::insert() throws the later ones away: a name
// with a cross (#), as the W28 signs give theirs, and for now those of W5 (lineinfo:), of the horn (_warning) and of SHP (_shp)
inline
bool
keeps_first_only( std::string_view const Name ) {
    return Name.starts_with( '#' )
        || Name.ends_with( "lineinfo:" )
        || Name.ends_with( "_warning" )
        || Name.ends_with( "_shp" ); }

// the event the queue takes when Event is called (event_manager::AddToQuery()). one run at once instead of going through the queue is
// given to Run here, unless it is ignored, and the call goes on to the next event of its name which can be queued. returns: the event to
// queue with its own delay; nullptr when none is. an ignored event isn't queued, so the events after it in its name aren't reached either
template <class Event_, class Run_>
Event_ *
event_to_queue( Event_ *Event, Run_ const &Run ) {
    if( Event->is_instant() ) {
        if( false == Event->Ignored() ) {
            Run( *Event );
        }
        // NOTE: a called event may have queued the next ones already, so the bad events are discarded
        // GE#674: refactor this arrangement, it's hardly optimal
        do {
            Event = Event->m_sibling;
        } while( Event != nullptr
              && ( Event->m_passive
                || Event->m_inqueue > 0 ) );
    }
    return ( Event != nullptr && false == Event->Ignored() ) ? Event : nullptr; }

// the head of the queue once Event, its first one, is taken out of it (event_manager::CheckQuery()): the next event of the same name,
// which takes over the time and the vehicle of Event rather than any delay of its own, or else the next one in the queue
template <class Event_>
Event_ *
queue_past( Event_ &Event ) {
    auto *const follower { Event.m_sibling };
    if( follower == nullptr ) {
        return Event.m_next;
    }
    if( follower->m_inqueue > 0 ) {
        // another call of the name has queued it already (event_to_queue()). it leaves its place, as it would link the queue into a ring
        auto *previous { &Event };
        while( previous->m_next != nullptr && previous->m_next != follower ) {
            previous = previous->m_next;
        }
        if( previous->m_next == follower ) {
            previous->m_next = follower->m_next;
        }
    }
    follower->m_next = Event.m_next;
    follower->m_launchtime = Event.m_launchtime; // the time has to be the same, as it isn't updated
    follower->m_activator = Event.m_activator; // the vehicle which launched it
    follower->m_inqueue = 1;
    follower->m_lostcalllogged = false;
    return follower; }

// the events of a repeated name (event_manager::insert()): they follow in the order of their statements in the scenery file, whatever
// order the regions of the logic load in and are let go of (world.regions). the first of them in the file leads: it doesn't run, the
// events appended to it do, unless the events are joined (doczepka, taki wirtualny multiple bez warunków). while it isn't loaded, none
// leads. an event has the name, the next event of the name (m_sibling), whether it is only scanned (m_passive), the order of its
// statement (StatementOrder()) and the lead (LeadRepeatedName())
template <class Event_>
class repeated_names {

public:
    // the statement of the first event of the name in the file, as the statement table of the logic cache gives it, before any loads
    void
        FirstInFile( std::string const &Name, std::uint64_t const Order ) {
            fileFirsts.insert_or_assign( Name, Order );
            noteFirst( Name, Order ); }
    // returns: true if Event, the only event of its name loaded, leads the name: it is the first of the name in the file as the logic
    // cache gives it, so a whole load ignores it as it does when the events after it are in. without the cache the first isn't known.
    // the first of a name of which only the first is kept has no events after it to run instead, so it never leads, though the cache
    // lists its name as repeated
    bool
        LeadsAlone( Event_ const &Event, bool const Joined ) const {
            if( Joined || keeps_first_only( Event.m_name ) ) {
                return false;
            }
            auto const first { fileFirsts.find( Event.m_name ) };
            return first != fileFirsts.end() && first->second == Event.StatementOrder(); }
    // puts Event among the events of its name, Lead the first of them loaded. returns: true if Event comes first
    bool
        Link( Event_ &Lead, Event_ &Event, bool const Joined ) {
            noteFirst( Lead.m_name, Lead.StatementOrder() );
            auto const first { noteFirst( Event.m_name, Event.StatementOrder() ) };
            if( Event.StatementOrder() < Lead.StatementOrder() ) {
                Event.m_sibling = &Lead;
                Lead.m_passive = false; // the one attached can only be queued
                // the original one is made passive - a makeshift for backward compatibility
                Lead.LeadRepeatedName( false );
                Event.LeadRepeatedName( false == Joined && Event.StatementOrder() == first );
                return true;
            }
            auto *previous { &Lead };
            while( previous->m_sibling != nullptr && previous->m_sibling->StatementOrder() <= Event.StatementOrder() ) {
                previous = previous->m_sibling;
            }
            Event.m_sibling = previous->m_sibling;
            previous->m_sibling = &Event;
            Event.m_passive = false;
            Lead.LeadRepeatedName( false == Joined && Lead.StatementOrder() == first );
            return false; }
    // the events left after those Taken holds were taken out, linked past them in their order
    template <class Sequence_, class Taken_>
    static
    void
        Relink( Sequence_ &Events, Taken_ const &Taken ) {
            for( auto *item : Events ) {
                while( item != nullptr && item->m_sibling != nullptr && Taken.contains( item->m_sibling ) ) {
                    item->m_sibling = item->m_sibling->m_sibling;
                }
            } }

private:
    // notes the order as one of an event of the name. returns: the earliest order of the name noted, kept when its event is taken out
    std::uint64_t
        noteFirst( std::string const &Name, std::uint64_t const Order ) {
            auto const [ entry, added ] { firsts.try_emplace( Name, Order ) };
            if( false == added ) {
                entry->second = std::min( entry->second, Order );
            }
            return entry->second; }

    // the earliest statement of each repeated name, of those loaded or the first in the file
    std::unordered_map<std::string, std::uint64_t> firsts;
    // the first statement of each repeated name in the file, from the logic cache (FirstInFile())
    std::unordered_map<std::string, std::uint64_t> fileFirsts;
};
