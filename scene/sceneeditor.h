/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "scene/scenenode.h"

namespace scene {

// TODO: move the snapshot to history stack
struct node_snapshot {

    scene::basic_node *node;
    std::string data;

    explicit node_snapshot( scene::basic_node *Node ) :
        node( Node ) {
        if( Node != nullptr ) {
            Node->export_as_text( data ); } };
};

inline bool operator==( node_snapshot const &Left, node_snapshot const &Right ) { return Left.node == Right.node && Left.data == Right.data; }

class basic_editor {

public:
// methods
    void
        translate( scene::basic_node *Node, glm::dvec3 const &Location, bool const Snaptoground );
    void
        translate( scene::basic_node *Node, float const Offset );
    void
        rotate( scene::basic_node *Node, glm::vec3 const &Angle, float const Quantization );
    // puts the node alone, not its group, at Location. a model or a memory cell is taken out of the region and put back there, so the
    // cell of the new location holds it and encloses it: a node only given a new location stays in the lists of the cell it was in,
    // is culled with that cell, and can't be taken out of the region any more, as that looks for it in the cell of where it is now
    static
    void
        place( scene::basic_node *Node, glm::dvec3 const &Location );
    // gives the instance in the region a new scale. it's taken out of the region and put back, so its cell encloses it at the new
    // size: the area of a cell grows with what's put into it, not with what's in it
    static
    void
        scale( TAnimModel *Instance, glm::vec3 const &Scale );

private:
// methods
    void
        translate_node( scene::basic_node *Node, glm::dvec3 const &Location ) const;
    void
        translate_node( scene::basic_node *Node, float const Offset ) const;
    static
    void
        translate_instance( TAnimModel *Instance, glm::dvec3 const &Location );
    void
        translate_instance( TAnimModel *Instance, float const Offset ) const;
    static
    void
        translate_memorycell( TMemCell *Memorycell, glm::dvec3 const &Location );
    void
        translate_memorycell( TMemCell *Memorycell, float const Offset ) const;
    void
        rotate_node( scene::basic_node *Node, glm::vec3 const &Angle ) const;
    void
        rotate_instance( TAnimModel *Instance, glm::vec3 const &Angle ) const;
};

} // scene

//---------------------------------------------------------------------------
