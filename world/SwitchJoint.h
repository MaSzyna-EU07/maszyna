/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

class TTrack;

// a joint of a switch with a clatter of its own (gfx.railjoints), as seen from a place near it: one always lies at each end of the switch
// and where its blades end in the rigid rail. There's none along the blades, and those past them go on from their end by its sound distance
struct SwitchJoint {
    TTrack const *track { nullptr }; // the switch, none: no such joint by the place
    int end { 0 }; // as in TTrack::iPrevDirection: 0 the start, 1 the end of the first path, 3 of the second one; 4 the end of the blade of the first path, 5 of the second one
    double at { 0.0 }; // the place from the joint, m: negative outside of the switch, positive in it
    bool solid { false }; // no joint after all, nor any near it: the end of a part of a double slip inside of the slip

    // whether the joint lies between the place it was seen from last and this one
    bool PassedSince( SwitchJoint const &Last ) const {
        if( track == nullptr || Last.track == nullptr || solid || Last.solid ) {
            return false;
        }
        if( track != Last.track ) {
            // from one switch straight on to another joined to it, each knowing its own joints only
            return Inside() && Last.Inside();
        }
        return end == Last.end && ( at < 0.0 ) != ( Last.at < 0.0 );
    }

private:
    // the place is in the switch itself. the end of a blade has the switch on either side of it
    bool Inside() const {
        return end >= 4 || at >= 0.0;
    }
};
