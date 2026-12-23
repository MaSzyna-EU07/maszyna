/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <string_view>

// the joints of a switch kept in the slots of its paths (TSwitchExtension: pPrevs, pNexts and their directions, one for each path), and
// the track ends bound to them as the switch is set (TTrack: trPrev, trNext). The ends of a switch are given by the codes find_path()
// gives them: 2 the start of the first path, 3 its end, 4 the start of the second path, 5 its end. Templates over the track and the
// slots, so that the unit tests can work them on plain structs, without the scenery
namespace switch_joints {

// the ends of the paths as the codes of the track joined to them have them: 0 the start of a switch, where both paths begin, 1 the end of
// its first path, 3 the end of its second one; a vehicle going on onto a start keeps its direction, onto an end it turns
constexpr int JoinedEndCode( int const Endpoint ) {

    if( Endpoint == 3 ) {
        return 1;
    }
    if( Endpoint == 5 ) {
        return 3;
    }
    return 0;
}

// the track joined at the end of the switch into the slots of the paths ending there, with the code of its own end there. Both paths
// begin at the start, so both take a track joined there
template <class Slots_, class Track_>
void AttachAtSwitch( Slots_ &Slots, int const Endpoint, Track_ *Track, int const Code ) {

    if( Endpoint == 2 || Endpoint == 4 ) {
        Slots.pPrevs[ 0 ] = Track;
        Slots.pPrevs[ 1 ] = Track;
        Slots.iPrevDirection[ 0 ] = Code;
        Slots.iPrevDirection[ 1 ] = Code;
        return;
    }
    auto const path { Endpoint == 5 ? 1 : 0 };
    Slots.pNexts[ path ] = Track;
    Slots.iNextDirection[ path ] = Code;
}

// the paths of the switch joined to its neighbours as it's set, as Switch() takes them
template <class Track_>
void BindSwitch( Track_ &Switch ) {

    auto const &slots { *Switch.SwitchExtension };
    auto const state { slots.CurrentIndex & 1 };
    Switch.trNext = slots.pNexts[ state ];
    Switch.trPrev = slots.pPrevs[ state ];
    Switch.iNextDirection = slots.iNextDirection[ state ];
    Switch.iPrevDirection = slots.iPrevDirection[ state ];
}

// an end of a plain track (0 its start, 1 its end) joined to an end of a switch which may be in use: the track goes into the slots of
// the paths ending there, and the switch is bound as it's set. The switch stays set as it was, and its other path keeps its neighbours.
// The load of the whole scenery writes the slots by throwing the switch over and back instead, which would throw a set route back to
// the main position
template <class Track_>
void JoinSetSwitch( Track_ &Track, int const End, Track_ &Switch, int const Endpoint ) {

    if( End == 0 ) {
        Track.trPrev = &Switch;
        Track.iPrevDirection = JoinedEndCode( Endpoint );
    }
    else {
        Track.trNext = &Switch;
        Track.iNextDirection = JoinedEndCode( Endpoint );
    }
    AttachAtSwitch( *Switch.SwitchExtension, Endpoint, &Track, End );
    BindSwitch( Switch );
}

// whether a track is a portal, where the vehicles reaching it leave the scenery: named *..., its start free and its end joined
constexpr bool IsPortal( std::string_view const Name, bool const StartJoined, bool const EndJoined ) {

    return Name.starts_with( '*' ) && false == StartJoined && EndJoined;
}

} // namespace switch_joints
