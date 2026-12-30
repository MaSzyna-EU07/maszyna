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
#include <deque>

// the events waiting to run, in the order of their times (event_manager). the queue doesn't own them, and an event is in it once: it has
// the time it runs at (m_launchtime), whether it's in the queue (m_inqueue), the vehicle which launched it (m_activator) and the next
// event of its name (m_sibling)
template <class Event_>
class event_queue {

public:
    using sequence = std::deque<Event_ *>;

    typename sequence::const_iterator
        begin() const {
            return m_events.begin(); }
    typename sequence::const_iterator
        end() const {
            return m_events.end(); }
    bool
        empty() const {
            return m_events.empty(); }
    // the event which runs first. there has to be one
    Event_ const &
        first() const {
            return *m_events.front(); }
    // puts the event behind the ones which run no later than it does
    void
        insert( Event_ &Event ) {
            m_events.insert(
                std::ranges::find_if( m_events, [ &Event ]( Event_ const *Queued ) { return false == ( Queued->m_launchtime <= Event.m_launchtime ); } ),
                &Event ); }
    // takes the first event out. the next event of the same name comes in its place, and takes over its time and its vehicle rather than
    // any delay of its own. returns: the event taken out, for the caller to run and to mark as out of the queue
    Event_ &
        take_first() {
            auto &first { *m_events.front() };
            m_events.pop_front();
            if( auto *const follower { first.m_sibling }; follower != nullptr ) {
                if( follower->m_inqueue > 0 ) {
                    // another call of the name has queued it already, and it's in the queue once
                    std::erase( m_events, follower );
                }
                follower->m_launchtime = first.m_launchtime; // the time has to be the same, as it isn't updated
                follower->m_activator = first.m_activator; // the vehicle which launched it
                follower->m_inqueue = 1;
                follower->m_lostcalllogged = false;
                m_events.push_front( follower );
            }
            return first; }
    // takes every event out
    void
        clear() {
            for( auto *event : m_events ) {
                event->m_inqueue = 0; }
            m_events.clear(); }

private:
    sequence m_events;
};
