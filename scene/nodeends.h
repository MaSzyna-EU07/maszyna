/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the ends of a node (a path, a traction piece) in the lookup directories of the cells holding them (basic_cell::register_end()),
// where find_path() and find_traction() look for a neighbour. The region gives point_inside() and section(), whose register_node()
// and unregister_node() put the node into and take it out of the directory of the cell of a point. Templates over the region and
// the node, so that the unit tests can work them on plain structs, without the scenery
namespace node_ends {

// the node put into the directories of the cells of its ends, as they are now
template <class Region_, class Node_>
void Register( Region_ &Region, Node_ *Node ) {

    for( auto const &point : Node->endpoints() ) {
        if( Region.point_inside( point ) ) {
            Region.section( point ).register_node( Node, point );
        }
    }
}

// the node taken out of the directories of the cells of its ends, as they are now
template <class Region_, class Node_>
void Unregister( Region_ &Region, Node_ *Node ) {

    for( auto const &point : Node->endpoints() ) {
        if( Region.point_inside( point ) ) {
            Region.section( point ).unregister_node( Node, point );
        }
    }
}

// a turntable released to turn (TTrack::Switch(1)) leaves the directories of the ends it was locked at. Its ends move as it turns,
// possibly into other cells, and Unregister() at the ends as they are then (basic_region::erase_and_unregister()) wouldn't find it
// in the cells of the old ones: a track deleted afterwards (a region of the logic released, simulation/regionrelease.cpp) would
// stay there, for the next lookup in that cell to read
template <class Region_, class Track_>
void TableReleased( Region_ &Region, Track_ *Table ) {

    Unregister( Region, Table );
}

// a turntable locked (TTrack::Switch(0)) goes into the directories of the ends it's locked at. Taken out of them first: a turntable
// locked again where it stands is in them already, and register_node() drops only a duplicate right after the same node
template <class Region_, class Track_>
void TableLocked( Region_ &Region, Track_ *Table ) {

    Unregister( Region, Table );
    Register( Region, Table );
}

} // namespace node_ends
