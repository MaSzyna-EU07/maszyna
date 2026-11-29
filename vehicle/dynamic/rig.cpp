/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the bones of a vehicle's model (bonepoint:, bone:, bonechain:, bonebend: of the .mmd, vehicle/bones.h): the rods of a
// steam locomotive, the couplers following the next vehicle, the hoses hanging on their chains and the submodels bent
// along them; and the buffers pressed on a curve

#include "stdafx.h"
#include "vehicle/dynamic/internal.h"
#include "vehicle/bones.h"
#include "rendering/common/walksync.h"

void TDynamicObject::load_bonepoint( cParser &Parser ) {

    Parser.getTokens( 2, false );
    std::string name;
    std::string kind;
    Parser >> name >> kind;
    std::vector<std::string> words { name, kind };
    for( auto word { 0 }; word < bones::point_words( kind ); ++word ) {
        Parser.getTokens( 1, false );
        std::string value;
        Parser >> value;
        words.emplace_back( value );
    }
    if( auto const error { bones::add_point( m_rig, words ) }; false == error.empty() ) {
        ErrorLog( "Bad model: " + asBaseDir + physics->TypeName + ".mmd" + " - bonepoint " + name + ": " + error, logtype::model );
    }
}

void TDynamicObject::load_bone( cParser &Parser ) {

    Parser.getTokens( 3, false );
    std::vector<std::string> words( 3 );
    Parser >> words[ 0 ] >> words[ 1 ] >> words[ 2 ];
    if( auto const error { bones::add_bone( m_rig, words ) }; false == error.empty() ) {
        ErrorLog( "Bad model: " + asBaseDir + physics->TypeName + ".mmd" + " - bone: " + error, logtype::model );
    }
}

void TDynamicObject::load_bonechain( cParser &Parser ) {

    Parser.getTokens( 4, false );
    std::vector<std::string> words( 4 );
    Parser >> words[ 0 ] >> words[ 1 ] >> words[ 2 ] >> words[ 3 ];
    auto const nodes { std::clamp( std::atoi( words[ 3 ].c_str() ), 0, 64 ) };
    for( auto word { 0 }; word < 3 * nodes; ++word ) {
        Parser.getTokens( 1, false );
        std::string value;
        Parser >> value;
        words.emplace_back( value );
    }
    if( auto const error { bones::add_chain( m_rig, words ) }; false == error.empty() ) {
        ErrorLog( "Bad model: " + asBaseDir + physics->TypeName + ".mmd" + " - bonechain: " + error, logtype::model );
    }
}

void TDynamicObject::load_bonebend( cParser &Parser ) {

    std::vector<std::string> words;
    // the submodel, a spine of a chain's start and up to 64 nodes and its end, the head and its two points
    for( auto word { 0 }; word < 72; ++word ) {
        Parser.getTokens( 1, false );
        std::string value;
        Parser >> value;
        if( value.empty() || value == "end" ) { break; }
        words.emplace_back( value );
    }
    if( auto const error { bones::add_bend( m_rig, words ) }; false == error.empty() ) {
        ErrorLog( "Bad model: " + asBaseDir + physics->TypeName + ".mmd" + " - bonebend: " + error, logtype::model );
    }
}

namespace {

// where the submodel is and how it's turned, in the frame of the model file: the loaded model has its own
// (float4x4::InitialRotate()), into which the matrices of the submodels take it
bones::binding model_file_placement( TSubModel *Submodel ) {

    float4x4 matrix;
    Submodel->ParentMatrix( &matrix );
    auto const placement { glm::dmat4( glm::make_mat4( matrix.readArray() ) ) };
    auto const frame { bones::model_file_frame() };
    return { Submodel, frame * glm::dvec3( placement[ 3 ] ), frame * glm::dmat3( placement ) };
}

} // namespace

void TDynamicObject::bind_bones() {

    m_bonesbound = true;
    m_bonewheels.assign( m_rig.points.size(), bone_wheel {} );
    for( std::size_t index { 0 }; index < m_rig.points.size(); ++index ) {
        auto const &point { m_rig.points[ index ] };
        if( point.kind != bones::point_kind::crank ) { continue; }
        auto *wheel { GetSubmodelFromName( mdModel, point.wheel ) };
        auto const animation { std::ranges::find( pAnimations, wheel, &TAnim::smAnimated ) };
        if( wheel == nullptr || animation == pAnimations.end() || animation - pAnimations.begin() >= iAnimType[ ANIM_WHEELS ] ) {
            ErrorLog( "Bad model: " + asBaseDir + physics->TypeName + ".mmd" + " - bonepoint " + point.name + ": no turning wheel " + point.wheel, logtype::model );
            continue;
        }
        auto const placement { model_file_placement( wheel ) };
        // the wheel animation turns it about its own X axis (UpdateAxle())
        m_bonewheels[ index ] = { static_cast<int>( animation - pAnimations.begin() ), { placement.origin, placement.rotation * glm::dvec3( 1.0, 0.0, 0.0 ), 0.0 } };
    }
    bind_flexes();
    m_bonebindings.clear();
    for( auto const &bone : m_rig.bones ) {
        auto *submodel { GetSubmodelFromName( mdModel, bone.submodel ) };
        if( submodel == nullptr ) {
            ErrorLog( "Bad model: " + asBaseDir + physics->TypeName + ".mmd" + " - missed submodel " + bone.submodel + " of a bone", logtype::model );
            m_bonebindings.emplace_back();
            continue;
        }
        submodel->WillBeAnimated();
        m_bonebindings.emplace_back( model_file_placement( submodel ) );
    }
}

namespace {

// s, the longest time since the chains moved last that they make up for rather than start again
constexpr double max_chain_gap { 0.5 };

// m, how far from where the coupling heads meet a bent hose is metal, held to the head as a whole: the head of the EU07's
// hoses reaches about 7 cm from there
constexpr double coupling_head_reach { 0.08 };

// the vertices of the submodel as drawn, in the frame of the model file, one triangle after another: the frame a model made
// of them takes them in, its matrix bringing them into that of the vehicle (float4x4::InitialRotate())
gfx::vertex_array model_file_vertices( TSubModel *Submodel ) {

    auto const &vertices { Submodel->m_geometry.handle != null_handle ? GfxRenderer->Vertices( Submodel->m_geometry.handle ) : Submodel->Vertices };
    gfx::vertex_array triangles;
    if( Submodel->m_geometry.index_count > 0 && Submodel->m_geometry.handle != null_handle ) {
        for( auto const index : GfxRenderer->Indices( Submodel->m_geometry.handle ) ) {
            if( index < vertices.size() ) {
                triangles.push_back( vertices[ index ] );
            }
        }
    }
    else {
        triangles = vertices;
    }
    float4x4 matrix;
    Submodel->ParentMatrix( &matrix );
    auto const frame { glm::mat4( glm::mat3( bones::model_file_frame() ) ) };
    auto const placement { frame * glm::make_mat4( matrix.readArray() ) };
    auto const turn { glm::mat3( placement ) };
    for( auto &vertex : triangles ) {
        vertex.position = glm::vec3( placement * glm::vec4( vertex.position, 1.f ) );
        vertex.normal = glm::normalize( turn * vertex.normal );
        vertex.tangent = glm::vec4( turn * glm::vec3( vertex.tangent ), vertex.tangent.w );
    }
    return triangles;
}

// m, the longest edge of the triangles of a bent submodel. a hose of a model may be a few straight tubes, which bend only
// where their rings are; halved again and again along their longest edge, its triangles bend smoothly
constexpr float max_flex_edge { 0.06f };
// the most vertices a bent submodel is halved to, should a model have far more or far larger triangles than a hose
constexpr std::size_t max_flex_vertices { 120000 };

// the vertex halfway along an edge
gfx::basic_vertex halfway( gfx::basic_vertex const &First, gfx::basic_vertex const &Second ) {

    gfx::basic_vertex middle;
    middle.position = 0.5f * ( First.position + Second.position );
    auto const normal { First.normal + Second.normal };
    middle.normal = glm::length( normal ) > 1e-6f ? glm::normalize( normal ) : First.normal;
    middle.texture = 0.5f * ( First.texture + Second.texture );
    middle.tangent = glm::vec4( 0.5f * ( glm::vec3( First.tangent ) + glm::vec3( Second.tangent ) ), First.tangent.w );
    return middle;
}

// the triangles, one after another, each halved along its longest edge until no edge is longer than given. an edge is
// halved at the same points whichever of the two triangles it bounds is halved, so no gaps open between them
gfx::vertex_array subdivided( gfx::vertex_array const &Triangles, float const Longest ) {

    std::vector<std::array<gfx::basic_vertex, 3>> pending;
    for( std::size_t index { 0 }; index + 2 < Triangles.size(); index += 3 ) {
        pending.push_back( { Triangles[ index ], Triangles[ index + 1 ], Triangles[ index + 2 ] } );
    }
    gfx::vertex_array result;
    while( false == pending.empty() ) {
        auto const triangle { pending.back() };
        pending.pop_back();
        auto longest { 0 };
        auto length { 0.f };
        for( auto edge { 0 }; edge < 3; ++edge ) {
            if( auto const edgelength { glm::distance( triangle[ edge ].position, triangle[ ( edge + 1 ) % 3 ].position ) }; edgelength > length ) {
                length = edgelength;
                longest = edge;
            }
        }
        if( length <= Longest || result.size() + 3 * pending.size() > max_flex_vertices ) {
            result.insert( result.end(), triangle.begin(), triangle.end() );
            continue;
        }
        auto const &from { triangle[ longest ] };
        auto const &to { triangle[ ( longest + 1 ) % 3 ] };
        auto const &opposite { triangle[ ( longest + 2 ) % 3 ] };
        auto const middle { halfway( from, to ) };
        pending.push_back( { from, middle, opposite } );
        pending.push_back( { middle, to, opposite } );
    }
    return result;
}

} // namespace

void TDynamicObject::bind_flexes() {

    m_flexes.clear();
    // the bends of one submodel bend one copy of it, each its own part
    std::vector<std::vector<std::size_t>> groups;
    for( std::size_t index { 0 }; index < m_rig.bends.size(); ++index ) {
        auto const group { std::ranges::find_if( groups, [ this, index ]( std::vector<std::size_t> const &Group ) {
            return m_rig.bends[ Group.front() ].submodel == m_rig.bends[ index ].submodel; } ) };
        if( group != groups.end() ) {
            group->push_back( index );
        }
        else {
            groups.push_back( { index } );
        }
    }
    for( auto const &group : groups ) {
        bind_flex( group );
    }
}

void TDynamicObject::bind_flex( std::vector<std::size_t> const &Bends ) {

    auto const &name { m_rig.bends[ Bends.front() ].submodel };
    auto *original { GetSubmodelFromName( mdModel, name ) };
    if( original == nullptr ) {
        ErrorLog( "Bad model: " + asBaseDir + physics->TypeName + ".mmd" + " - missed submodel " + name + " to bend", logtype::model );
        return;
    }
    flex_data flex;
    flex.original = original;
    flex.bends = Bends;
    // a hose is halved into small triangles to bend smoothly, one hanging from its cock too; a part of a joint of two cars
    // (rooted, its head held to the whole turn of the next car), the end of a car body, is taken as made
    auto const halved { std::ranges::any_of( Bends, [ this ]( std::size_t const Bend ) {
        auto const &bend { m_rig.bends[ Bend ] };
        return false == bend.rooted || bend.head_up < 0; } ) };
    flex.rest = halved ? subdivided( model_file_vertices( original ), max_flex_edge ) : model_file_vertices( original );
    if( flex.rest.empty() ) { return; }
    std::vector<glm::dvec3> points;
    for( auto const &vertex : flex.rest ) {
        points.push_back( glm::dvec3( vertex.position ) );
    }
    flex.binds.assign( points.size(), {} );
    flex.owners.assign( points.size(), -1 );
    for( std::size_t slot { 0 }; slot < Bends.size(); ++slot ) {
        bind_flex_part( flex, slot, points );
    }
    for( std::size_t vertex { 0 }; vertex < flex.owners.size(); ++vertex ) {
        if( flex.owners[ vertex ] >= 0 ) {
            flex.moving.push_back( static_cast<std::uint32_t>( vertex ) );
        }
    }
    flex.posed = flex.rest;
    // the copy of the vehicle's own, of the same material, its geometry made with the walks of the renderer held off
    gfx::walk_sync::change change;
    flex.model = std::make_shared<TModel3d>();
    flex.skin = flex.model->AppendChildFromGeometry( name, "none", flex.rest, gfx::index_array() );
    flex.skin->m_material = original->m_material;
    flex.skin->f4Ambient = original->f4Ambient;
    flex.skin->f4Diffuse = original->f4Diffuse;
    flex.skin->f4Specular = original->f4Specular;
    flex.model->Init();
    m_flexes.push_back( std::move( flex ) );
}

// the vertices the bend in the given slot of the flex bends: those past the root of a rooted one, all those not yet taken
// by another for one that isn't
void TDynamicObject::bind_flex_part( flex_data &Flex, std::size_t const Slot, std::vector<glm::dvec3> const &Points ) {

    auto const &bend { m_rig.bends[ Flex.bends[ Slot ] ] };
    std::vector<glm::dvec3> spine;
    for( auto const point : bend.spine ) {
        spine.push_back( m_rig.points[ point ].rest );
    }
    auto const binds { bones::bind_skin( spine, Points ) };
    for( std::size_t vertex { 0 }; vertex < binds.size(); ++vertex ) {
        if( Flex.owners[ vertex ] >= 0 ) { continue; }
        auto const &bind { binds[ vertex ] };
        if( bones::behind_root( bend, bind ) ) { continue; }
        Flex.owners[ vertex ] = static_cast<int>( Slot );
        Flex.binds[ vertex ] = bind;
        if( bend.head_from >= 0 && spine.size() >= 2 && glm::distance( Points[ vertex ], spine.back() ) < coupling_head_reach ) {
            // the coupling head is metal: all of it, whichever piece of the spine its vertices lie nearest, is held to the
            // head as a whole, rather than turning partly with the rubber and coming apart
            Flex.binds[ vertex ] = { spine.size() - 2, 1.0, Points[ vertex ] - spine.back() };
        }
    }
}

namespace {

// the turn of a coupling head from as made (its line along the vehicle, the model's up its up) to its line now with the
// given up, both kept square to the line
glm::dquat coupling_turn( glm::dvec3 const &RestLine, glm::dvec3 const &NowLine, glm::dvec3 const &NowUp, glm::dvec3 const &RestUp = { 0.0, 0.0, 1.0 } ) {

    if( glm::length( RestLine ) < 1e-9 || glm::length( NowLine ) < 1e-9 ) {
        return { 1.0, 0.0, 0.0, 0.0 };
    }
    auto const frame = []( glm::dvec3 const &Line, glm::dvec3 const &Up ) {
        auto const forward { glm::normalize( Line ) };
        auto side { glm::cross( forward, Up ) };
        if( glm::length( side ) < 1e-9 ) {
            side = glm::cross( forward, glm::dvec3 { 1.0, 0.0, 0.0 } );
        }
        side = glm::normalize( side );
        return glm::dmat3 { forward, side, glm::cross( side, forward ) };
    };
    auto const rest { frame( RestLine, RestUp ) };
    auto const now { frame( NowLine, NowUp ) };
    return glm::quat_cast( now * glm::transpose( rest ) );
}

// whether the spines of a bent submodel are where they were when it was last posed, give or take a tenth of a millimetre
// and as little of a turn: a bellows of a train standing, or running on a straight track or a curve of one radius
bool held_still( std::vector<glm::vec3> const &Wasnodes, std::vector<glm::quat> const &Wasturns, std::vector<glm::vec3> const &Nodes, std::vector<glm::quat> const &Turns ) {

    if( Wasnodes.size() != Nodes.size() || Wasturns.size() != Turns.size() ) { return false; }
    for( std::size_t index { 0 }; index < Nodes.size(); ++index ) {
        if( glm::distance( Wasnodes[ index ], Nodes[ index ] ) > 1e-4f ) { return false; }
    }
    for( std::size_t index { 0 }; index < Turns.size(); ++index ) {
        if( std::abs( glm::dot( Wasturns[ index ], Turns[ index ] ) ) < 1.f - 1e-7f ) { return false; }
    }
    return true;
}

} // namespace

// the turn of the head of a bend: held to the line between its two points and the point over them, the next car turned
// as a whole; without that point to the line and the vertical of the world, which the next vehicle takes too, so the
// coupling heads of two hoses stay together, on one plane
glm::dquat TDynamicObject::head_turn( bones::bend const &Bend, std::vector<glm::dvec3> const &Now, glm::dvec3 const &Upwards ) const {

    auto const &from { m_rig.points[ Bend.head_from ].rest };
    auto const restline { m_rig.points[ Bend.head_to ].rest - from };
    auto const nowline { Now[ Bend.head_to ] - Now[ Bend.head_from ] };
    if( Bend.head_up < 0 ) {
        return coupling_turn( restline, nowline, Upwards );
    }
    return coupling_turn( restline, nowline, Now[ Bend.head_up ] - Now[ Bend.head_from ], m_rig.points[ Bend.head_up ].rest - from );
}

void TDynamicObject::pose_flexes( std::vector<glm::dvec3> const &Now ) {

    // the vertical of the world in the frame of the model file
    auto const upwards { glm::normalize( bones::model_file_frame() * glm::dvec3( glm::inverse( mMatrix ) * glm::dvec4( 0.0, 1.0, 0.0, 0.0 ) ) ) };

    for( auto &flex : m_flexes ) {
        // the nodes and their turns of each bend of the submodel, in single precision for the thousands of vertices
        std::vector<std::vector<glm::vec3>> nodes;
        std::vector<std::vector<glm::quat>> nodeturns;
        std::vector<glm::vec3> allnodes;
        std::vector<glm::quat> allturns;
        for( auto const index : flex.bends ) {
            auto const &bend { m_rig.bends[ index ] };
            std::vector<glm::dvec3> rest;
            std::vector<glm::dvec3> now;
            for( auto const point : bend.spine ) {
                rest.push_back( m_rig.points[ point ].rest );
                now.push_back( Now[ point ] );
            }
            auto turns { bones::spine_turns( rest, now ) };
            if( bend.head_from >= 0 && false == turns.empty() ) {
                turns.back() = head_turn( bend, Now, upwards );
                if( bend.rooted && bend.head_up >= 0 ) {
                    // the joint of two cars as stiff as its bellows: it turns round a curve, and with as much of the pitch
                    // and the roll of the next car on uneven track as its sway gives
                    turns.back() = glm::slerp( bones::yaw_only( turns.back() ), turns.back(), bend.sway );
                }
            }
            // the root held to the body as made
            bones::hold_root( bend, turns );
            if( bend.rooted && bend.head_up >= 0 ) {
                // the joint of two cars: the turn spread evenly from the body to the next car, as the next car spreads it
                // the other way, so the parts of the two that overlap (the bellows, the roof cables) stay together
                bones::spread_turns( rest, turns );
                // and as long and as level as made: the bellows and the cables turn with the cars, not stretched by
                // the play of the coupling of the articulated joint as the train brakes and pulls, nor bent up and down
                auto level { now };
                bones::keep_level( rest, level );
                bones::keep_lengths( rest, now );
                for( std::size_t node = 0; node < now.size(); ++node ) {
                    now[ node ] = glm::mix( level[ node ], now[ node ], bend.sway );
                }
            }
            nodes.emplace_back( now.begin(), now.end() );
            nodeturns.emplace_back( turns.begin(), turns.end() );
            allnodes.insert( allnodes.end(), nodes.back().begin(), nodes.back().end() );
            allturns.insert( allturns.end(), nodeturns.back().begin(), nodeturns.back().end() );
        }
        if( held_still( flex.posednodes, flex.posedturns, allnodes, allturns ) ) { continue; }
        flex.posednodes = std::move( allnodes );
        flex.posedturns = std::move( allturns );
        for( auto const vertex : flex.moving ) {
            pose_flex_vertex( flex, vertex, nodes[ flex.owners[ vertex ] ], nodeturns[ flex.owners[ vertex ] ] );
        }
        flex.changed = true;
    }
}

// a vertex as bones::pose_skin() works it out, in single precision: turned by the mixed and normalised quaternions of the
// nodes of its piece rather than by a matrix made for it
void TDynamicObject::pose_flex_vertex( flex_data &Flex, std::uint32_t const Vertex, std::vector<glm::vec3> const &Nodes, std::vector<glm::quat> const &Turns ) {

    auto const &bind { Flex.binds[ Vertex ] };
    if( bind.piece + 1 >= Nodes.size() || bind.piece + 1 >= Turns.size() ) { return; }
    auto const along { static_cast<float>( bind.along ) };
    auto other { Turns[ bind.piece + 1 ] };
    if( glm::dot( Turns[ bind.piece ], other ) < 0.f ) {
        other = -other;
    }
    auto const turn { glm::normalize( Turns[ bind.piece ] * ( 1.f - along ) + other * along ) };
    auto &posed { Flex.posed[ Vertex ] };
    auto const &rest { Flex.rest[ Vertex ] };
    posed.position = glm::mix( Nodes[ bind.piece ], Nodes[ bind.piece + 1 ], along ) + turn * glm::vec3( bind.offset );
    // a turn keeps the length: the normal stays a unit one
    posed.normal = turn * rest.normal;
    posed.tangent = glm::vec4( turn * glm::vec3( rest.tangent ), rest.tangent.w );
}

void TDynamicObject::hide_flexes() {

    if( false == m_flexesnear ) {
        for( auto &flex : m_flexes ) {
            flex.visible = false;
        }
        return;
    }
    for( auto &flex : m_flexes ) {
        flex.originalvisible = flex.original->iVisible;
        flex.visible = flex.original->iVisible != 0;
        flex.original->iVisible = 0;
        flex.hidden = true;
    }
}

void TDynamicObject::restore_flexes() {

    for( auto &flex : m_flexes ) {
        if( false == flex.hidden ) { continue; }
        flex.original->iVisible = flex.originalvisible;
        flex.hidden = false;
    }
}

void TDynamicObject::upload_flexes() {

    for( auto &flex : m_flexes ) {
        if( false == flex.changed || flex.skin == nullptr ) { continue; }
        gfx::walk_sync::change change;
        gfx::userdata_array userdata;
        GfxRenderer->Replace( flex.posed, userdata, flex.skin->m_geometry.handle, GL_TRIANGLES );
        flex.changed = false;
    }
}

std::optional<glm::dvec3> TDynamicObject::coupler_shift( bones::point const &Point ) const {

    auto const &neighbour { physics->Neighbours[ Point.end ] };
    if( neighbour.vehicle == nullptr
     || false == physics->Couplers[ Point.end ].CouplingFlag.HasAll( Coupling::coupler ) ) {
        return std::nullopt;
    }
    // the point is where the next vehicle's hook stands with the two straight in line: as far past our end as it is
    // inside theirs. find it in their frame, the vehicles facing each other end to end (front of the model file +y),
    // and bring it into ours
    auto const frame { bones::model_file_frame() };
    auto const ours { EndOf( Point.end ) == VehicleEnd::front ? 1.0 : -1.0 };
    auto const theirs { neighbour.FacingEnd() == VehicleEnd::front ? 1.0 : -1.0 };
    auto const beyond { Point.rest - glm::dvec3 { 0.0, ours * 0.5 * physics->Dim.L, 0.0 } };
    auto const inside { glm::dvec3 { -ours * theirs * beyond.x, -ours * theirs * beyond.y, beyond.z } };
    auto const there { glm::dvec3 { 0.0, theirs * 0.5 * neighbour.vehicle->physics->Dim.L, 0.0 } + inside };
    auto const world { neighbour.vehicle->GetWorldPosition( frame * there ) };
    auto const here { frame * glm::dvec3( glm::inverse( mMatrix ) * glm::dvec4( world - vPosition, 0.0 ) ) };
    return here - Point.rest;
}

bones::drive TDynamicObject::bone_drive( bool const Future ) const {

    bones::drive drive;
    drive.wheels.resize( m_rig.points.size() );
    drive.couplers.resize( m_rig.points.size() );
    for( std::size_t index { 0 }; index < m_rig.points.size(); ++index ) {
        auto const &point { m_rig.points[ index ] };
        if( point.kind == bones::point_kind::coupler ) {
            drive.couplers[ index ] = coupler_shift( point );
        }
        if( point.kind != bones::point_kind::crank || m_bonewheels[ index ].animation < 0 ) { continue; }
        auto const wheelid { pAnimations[ m_bonewheels[ index ].animation ].dWheelAngle };
        drive.wheels[ index ] = m_bonewheels[ index ].turn;
        drive.wheels[ index ].angle = dWheelAngle[ wheelid ] + ( Future ? m_future_wheels_angle[ wheelid ] : 0.0 );
    }
    return drive;
}

namespace {

bones::animation bone_animation( bones::rig const &Rig, bones::bone const &Bone, bones::binding const &Binding, std::vector<glm::dvec3> const &Positions ) {

    std::optional<glm::dvec3> aimrest;
    std::optional<glm::dvec3> aimnow;
    if( Bone.aim >= 0 ) {
        aimrest = Rig.points[ Bone.aim ].rest;
        aimnow = Positions[ Bone.aim ];
    }
    auto const motion { bones::bone_motion( Rig.points[ Bone.anchor ].rest, Positions[ Bone.anchor ], aimrest, aimnow ) };
    return bones::localise( motion, Binding.origin, Binding.rotation );
}

} // namespace

// the chains swing in the world, their ends where the points of the vehicle are; their nodes are brought back to the
// frame of the model file for the bones, the same for the pose a frame ahead
namespace {

// m, how near the ends of the chains of two coupled vehicles are to each other's for the two to be one hose
constexpr double shared_chain_reach { 0.1 };

} // namespace

// the chain of the next vehicle the given chain is one with: one from the point the given chain ends at, coupled to
// this vehicle, back to the point the given chain starts at, with as many nodes. a hose from cock to cock, which both
// vehicles of the coupling have
TDynamicObject::shared_chain TDynamicObject::find_shared_chain( std::size_t const Index, std::vector<glm::dvec3> const &Now ) const {

    auto const &chain { m_rig.chains[ Index ] };
    auto const &endpoint { m_rig.points[ chain.end ] };
    if( endpoint.kind != bones::point_kind::coupler ) { return {}; }
    auto const &neighbour { physics->Neighbours[ endpoint.end ] };
    auto *vehicle { neighbour.vehicle };
    if( vehicle == nullptr
     || vehicle->m_rig.empty()
     || false == physics->Couplers[ endpoint.end ].CouplingFlag.HasAll( Coupling::coupler ) ) {
        return {};
    }
    auto const frame { bones::model_file_frame() };
    auto const ourstart { GetWorldPosition( frame * Now[ chain.start ] ) };
    auto const ourend { GetWorldPosition( frame * Now[ chain.end ] ) };
    for( std::size_t index { 0 }; index < vehicle->m_rig.chains.size(); ++index ) {
        auto const &theirs { vehicle->m_rig.chains[ index ] };
        auto const &theirstart { vehicle->m_rig.points[ theirs.start ] };
        auto const &theirend { vehicle->m_rig.points[ theirs.end ] };
        if( theirs.nodes.size() != chain.nodes.size()
         || theirstart.kind != bones::point_kind::fixed
         || theirend.kind != bones::point_kind::coupler
         || theirend.end != neighbour.vehicle_end ) {
            continue;
        }
        auto const shift { vehicle->coupler_shift( theirend ) };
        if( false == shift.has_value() ) { continue; }
        if( glm::distance( vehicle->GetWorldPosition( frame * theirstart.rest ), ourend ) < shared_chain_reach
         && glm::distance( vehicle->GetWorldPosition( frame * ( theirend.rest + *shift ) ), ourstart ) < shared_chain_reach ) {
            return { vehicle, index };
        }
    }
    return {};
}

// whether the chain shared with the next vehicle is moved by that one, and this one takes it from there. one of the two
// moves it, so both draw the very same hose
bool TDynamicObject::follows( shared_chain const &Shared ) const {

    return Shared.vehicle != nullptr && std::less<TDynamicObject const *> {}( Shared.vehicle, this );
}

// moves the chains by the simulation time since they moved last, once a frame, all but those the next vehicle moves: the
// time the vehicle itself moves by, sped up (the time acceleration) or held (the pause) with it, so the ends of a hose don't
// leap a time faster than its nodes swing
void TDynamicObject::advance_chains( std::vector<glm::dvec3> const &Now, bool const Needed ) {

    auto const clock { Timer::GetTime() };
    if( clock == m_chainclock || ( false == m_chainsnear && false == Needed ) ) { return; }
    auto const elapsed { m_chainclock < 0.0 ? 0.0 : std::max( clock - m_chainclock, 0.0 ) };
    // the time as it went, so the nodes keep up with their ends: a step cut short while the ends moved all the way would
    // be a jolt. after a long gap (the vehicle left alone while far, the game held up, or a frame of the time sped up
    // far) the chains start again where made instead, going along with the vehicle
    auto const restart { elapsed > max_chain_gap };
    auto const deltatime { restart ? 0.0 : elapsed };
    m_chainclock = clock;
    auto const frame { bones::model_file_frame() };
    auto const toworld = [ this, &frame ]( glm::dvec3 const &Point ) { return GetWorldPosition( frame * Point ); };
    m_chainstates.resize( m_rig.chains.size() );
    m_chainshared.assign( m_rig.chains.size(), {} );
    for( std::size_t index { 0 }; index < m_rig.chains.size(); ++index ) {
        m_chainshared[ index ] = find_shared_chain( index, Now );
        if( follows( m_chainshared[ index ] ) ) { continue; }
        auto const &chain { m_rig.chains[ index ] };
        auto &state { m_chainstates[ index ] };
        auto const start { toworld( Now[ chain.start ] ) };
        auto const end { toworld( Now[ chain.end ] ) };
        if( restart || false == state.started ) {
            std::vector<glm::dvec3> nodes;
            for( auto const node : chain.nodes ) {
                nodes.emplace_back( toworld( m_rig.points[ node ].rest ) );
            }
            bones::start_chain( state, nodes, start, end );
        }
        bones::simulate( chain.lengths, chain.bends, state, bones::chain_ends { start, end, chain_clamp( chain, true ), chain_clamp( chain, false ) }, deltatime );
    }
}

// the clamp of an end of a chain in the world: where the node next to the end is as made, held to the vehicle the end
// is fixed to or, for a coupler point, to the next vehicle. none for an end of another kind
std::optional<glm::dvec3> TDynamicObject::chain_clamp( bones::chain const &Chain, bool const AtStart ) const {

    if( Chain.nodes.empty() ) { return std::nullopt; }
    auto const &endpoint { m_rig.points[ AtStart ? Chain.start : Chain.end ] };
    auto const &node { m_rig.points[ AtStart ? Chain.nodes.front() : Chain.nodes.back() ] };
    auto clamp { endpoint };
    clamp.rest = node.rest;
    auto const frame { bones::model_file_frame() };
    if( endpoint.kind == bones::point_kind::fixed ) {
        return GetWorldPosition( frame * clamp.rest );
    }
    if( endpoint.kind == bones::point_kind::coupler ) {
        auto const shift { coupler_shift( clamp ) };
        return GetWorldPosition( frame * ( clamp.rest + shift.value_or( glm::dvec3 { 0.0 } ) ) );
    }
    return std::nullopt;
}

// the same, for the next vehicle whose chain this one shares: with this vehicle's pose of the moment
void TDynamicObject::advance_chains() {

    if( m_rig.empty() || Timer::GetTime() == m_chainclock ) { return; }
    // the next vehicle needs the chain it shares with this one: moved however far this one is, or out of sight
    advance_chains( bones::pose( m_rig, bone_drive( false ) ), true );
}

bool TDynamicObject::simulate_chains( std::vector<glm::dvec3> &Now, std::vector<glm::dvec3> &Next ) {

    advance_chains( Now );
    auto const frame { bones::model_file_frame() };
    auto const inverse { glm::inverse( mMatrix ) };
    auto const tomodel = [ this, &frame, &inverse ]( glm::dvec3 const &Point ) { return frame * glm::dvec3( inverse * glm::dvec4( Point - vPosition, 0.0 ) ); };
    for( std::size_t index { 0 }; index < m_rig.chains.size() && index < m_chainstates.size(); ++index ) {
        auto const &chain { m_rig.chains[ index ] };
        auto const *state { &m_chainstates[ index ] };
        auto const shared { index < m_chainshared.size() ? m_chainshared[ index ] : shared_chain {} };
        auto const followed { follows( shared ) };
        if( followed ) {
            // the hose as the next vehicle moved it, from its end
            shared.vehicle->advance_chains();
            if( shared.chain >= shared.vehicle->m_chainstates.size() ) { continue; }
            state = &shared.vehicle->m_chainstates[ shared.chain ];
        }
        if( false == state->started || state->now.size() != chain.nodes.size() ) { continue; }
        auto const count { chain.nodes.size() };
        for( std::size_t node { 0 }; node < count; ++node ) {
            auto const world { bones::drawn( *state, followed ? count - 1 - node : node ) };
            Now[ chain.nodes[ node ] ] = tomodel( world );
            Next[ chain.nodes[ node ] ] = Now[ chain.nodes[ node ] ];
        }
    }
    // whether the nodes moved since they were last taken into the pose: once a frame, also where the next vehicle moved
    // the chains of this one
    auto const moved { m_chainposed != m_chainclock };
    m_chainposed = m_chainclock;
    return moved;
}

void TDynamicObject::update_bones() {

    if( m_rig.empty() || mdModel == nullptr ) { return; }
    if( false == m_bonesbound ) {
        bind_bones();
    }
    auto now { bones::pose( m_rig, bone_drive( false ) ) };
    auto next { bones::pose( m_rig, bone_drive( true ) ) };
    if( simulate_chains( now, next ) && false == m_flexes.empty() && m_flexesnear ) {
        pose_flexes( now );
    }
    for( std::size_t index { 0 }; index < m_bonebindings.size(); ++index ) {
        auto const &binding { m_bonebindings[ index ] };
        if( binding.submodel == nullptr ) { continue; }
        auto const &bone { m_rig.bones[ index ] };
        auto const current { bone_animation( m_rig, bone, binding, now ) };
        auto const future { bone_animation( m_rig, bone, binding, next ) };
        binding.submodel->SetTranslate( current.translation );
        binding.submodel->SetRotateXYZ( current.angles );
        binding.submodel->future_transform = glm::inverse( current.matrix ) * future.matrix;
    }
}

std::optional<std::array<double, 2>> TDynamicObject::buffers_pressed( int const End ) const {

    auto const &neighbour { physics->Neighbours[ End ] };
    if( neighbour.vehicle == nullptr
     || false == physics->Couplers[ End ].CouplingFlag.HasAll( Coupling::coupler ) ) {
        return std::nullopt;
    }
    auto const &ours { m_bufferheads[ End ] };
    auto const &theirs { neighbour.vehicle->m_bufferheads[ neighbour.vehicle_end ] };
    if( !ours[ 0 ] || !ours[ 1 ] || !theirs[ 0 ] || !theirs[ 1 ] ) {
        return std::nullopt;
    }
    auto const frame { bones::model_file_frame() };
    auto const head = [ &frame ]( TDynamicObject const &Vehicle, int const Vehicleend, glm::dvec2 const &Head ) {
        auto const along { ( EndOf( Vehicleend ) == VehicleEnd::front ? 0.5 : -0.5 ) * Vehicle.physics->Dim.L };
        return Vehicle.GetWorldPosition( frame * glm::dvec3 { Head.x, along, Head.y } ); };
    // outwards from our end
    auto const outwards { glm::normalize( head( *this, End, { 0.0, 0.0 } ) - GetWorldPosition( glm::dvec3 { 0.0 } ) ) };
    auto const &coupler { physics->Couplers[ End ] };
    auto const first { head( *neighbour.vehicle, neighbour.vehicle_end, *theirs[ 0 ] ) };
    auto const second { head( *neighbour.vehicle, neighbour.vehicle_end, *theirs[ 1 ] ) };
    // the gap of the two ends on their axis, as the gaps of the buffers are measured
    auto const centre { glm::dot( head( *neighbour.vehicle, neighbour.vehicle_end, { 0.0, 0.0 } ) - head( *this, End, { 0.0, 0.0 } ), outwards ) };
    std::array<double, 2> pressed {};
    for( std::size_t side = 0; side < pressed.size(); ++side ) {
        auto const here { head( *this, End, *ours[ side ] ) };
        auto const &facing { ( glm::distance( here, first ) < glm::distance( here, second ) ? first : second ) };
        // the deflection of our end as the coupling has it (half the distance of the couplers, or ours of the physical
        // model of the coupling), and half of what this buffer stands nearer to or farther from its pair than the axis
        // does: on a curve the inside presses in more, the outside less or not at all
        auto const gap { glm::dot( facing - here, outwards ) };
        pressed[ side ] = safe_clamp( coupler.Dist / 2.0 + ( gap - centre ) / 2.0, -coupler.DmaxB, 0.0 );
    }
    return pressed;
}

// whether the control cables of the given end are modelled whole from socket to socket by both coupled vehicles (each
// has cctrl<n>_xon there), so that only the coupling owner draws them
bool TDynamicObject::control_cables_shared( int const End ) const {

    auto const *other { physics->Neighbours[ End ].vehicle };
    if( other == nullptr ) { return false; }
    auto const &ours { ( EndOf( End ) == VehicleEnd::front ? btCCtrl1 : btCCtrl2 ) };
    auto const &theirs { ( physics->Neighbours[ End ].FacingEnd() == VehicleEnd::front ? other->btCCtrl1 : other->btCCtrl2 ) };
    return ours.has_xon() && theirs.has_xon();
}
