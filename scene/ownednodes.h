/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// world.load.tiles: the shapes and lines a tile of the streaming put into the scene go with it (basic_region::OwnShapes()). a cell and a
// section keep them in their lists among the others, each with its owner (shape_node::Owner()); these give the nodes of one owner to
// another and let go of those of an owner. Node_ is a shape_node or a lines_node: Owner(), data().geometry, merge()

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace scene::owned_nodes {

// the nodes of the owner From given to To, each merged into the first node before it that it would have merged into had it come so:
// one which takes it (merge(), which keeps the owners apart) whose geometry isn't made, Joins( target data, node data ) letting them
// meet. the rest stay where they are, in their order
template <class Node_, class Joins_>
void
Adopt( std::vector<Node_> &Nodes, std::uint32_t const From, std::uint32_t const To, Joins_ const &Joins ) {

    std::vector<bool> merged( Nodes.size(), false );
    auto any { false };
    for( std::size_t index = 0; index < Nodes.size(); ++index ) {
        if( Nodes[ index ].Owner() != From ) { continue; }
        Nodes[ index ].Owner( To );
        for( std::size_t target = 0; target < index; ++target ) {
            auto const &data { Nodes[ target ].data() };
            if( merged[ target ] || static_cast<std::uint64_t>( data.geometry ) != 0 || false == Joins( data, Nodes[ index ].data() ) ) {
                continue;
            }
            if( Nodes[ target ].merge( Nodes[ index ] ) ) {
                merged[ index ] = true;
                any = true;
                break;
            }
        }
    }
    if( false == any ) { return; }
    std::size_t kept { 0 };
    for( std::size_t index = 0; index < Nodes.size(); ++index ) {
        if( merged[ index ] ) { continue; }
        if( kept != index ) {
            Nodes[ kept ] = std::move( Nodes[ index ] );
        }
        ++kept;
    }
    Nodes.resize( kept );
}

// the nodes of the Owner let go of, Erase( geometry ) called for each whose geometry is made. returns: how many
template <class Node_, class Erase_>
std::size_t
Drop( std::vector<Node_> &Nodes, std::uint32_t const Owner, Erase_ const &Erase ) {

    for( auto const &node : Nodes ) {
        if( node.Owner() == Owner && static_cast<std::uint64_t>( node.data().geometry ) != 0 ) {
            Erase( node.data().geometry );
        }
    }
    return std::erase_if( Nodes, [ Owner ]( Node_ const &Node ) { return Node.Owner() == Owner; } );
}

} // namespace scene::owned_nodes
