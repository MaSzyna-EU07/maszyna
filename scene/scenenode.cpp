/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "scene/scenenode.h"

#include "model/Model3d.h"
#include "rendering/renderer.h"
#include "rendering/compactmesh.h"
#include "utilities/parser.h"
#include "utilities/Logs.h"
#include "utilities/Globals.h"
#include "scene/sn_utils.h"

#include <chrono>
#include <format>
#include <map>

// stores content of the struct in provided output stream
void
lighting_data::serialize( std::ostream &Output ) const {

    sn_utils::s_vec4( Output, diffuse );
    sn_utils::s_vec4( Output, ambient );
    sn_utils::s_vec4( Output, specular );
}

// restores content of the struct from provided input stream
void
lighting_data::deserialize( std::istream &Input ) {

    diffuse = sn_utils::d_vec4( Input );
    ambient = sn_utils::d_vec4( Input );
    specular = sn_utils::d_vec4( Input );
}

namespace scene {

// stores content of the struct in provided output stream
void
bounding_area::serialize( std::ostream &Output ) const {
    // center
    sn_utils::s_dvec3( Output, center );
    // radius
    sn_utils::ls_float32( Output, radius );
}

// restores content of the struct from provided input stream
void
bounding_area::deserialize( std::istream &Input, bool const Preserveradius ) {

    center = sn_utils::d_dvec3( Input );
    radius = Preserveradius ? std::max(radius, sn_utils::ld_float32(Input)) : sn_utils::ld_float32(Input);
}



// sends content of the struct to provided stream
void
shape_node::shapenode_data::serialize( std::ostream &Output ) const {
    // bounding area
    area.serialize( Output );
	bool has_userdata = !userdata.empty();
    // visibility
    sn_utils::ls_float64( Output, rangesquared_min );
    sn_utils::ls_float64( Output, rangesquared_max );
    sn_utils::s_bool( Output, visible );
    // material
    sn_utils::s_bool( Output, translucent );
	sn_utils::s_bool( Output, has_userdata );
    // NOTE: material handle is created dynamically on load
    sn_utils::s_str(
        Output,
        material != null_handle ? GfxRenderer->Material(material)->GetName() : "" );
    lighting.serialize( Output );
    // geometry
    sn_utils::s_dvec3( Output, origin );
    // NOTE: geometry handle is created dynamically on load
    // vertex count, followed by vertex data
    sn_utils::ls_uint32( Output, static_cast<std::uint32_t>( vertices.size() ) );
    for( int i = 0; i < vertices.size(); ++i ) {
        gfx::basic_vertex::convert(vertices[i], origin)
                .serialize( Output, false );
		if(has_userdata){
			userdata[i].serialize(Output);
		}
    }
}

// legacy scenery shapes frequently come with all-zero normals (e.g. pkp/szafa-przek1.inc).
// the shaders normalize the interpolated normal, which turns a zero vector into NaN; with the gl46
// lighting (ambient sh, envmap, sky occlusion all depend on the normal) that blackens the whole surface.
// replace missing normals with the flat normal of the triangle, using the same winding as authored data
void
fill_missing_normals( std::vector<world_vertex> &Vertices ) {

    for( std::size_t idx = 0; idx + 2 < Vertices.size(); idx += 3 ) {
        auto *triangle { &Vertices[ idx ] };
        if( ( glm::length2( triangle[ 0 ].normal ) > 1e-12f )
         && ( glm::length2( triangle[ 1 ].normal ) > 1e-12f )
         && ( glm::length2( triangle[ 2 ].normal ) > 1e-12f ) ) {
            continue;
        }
        auto const facenormal { glm::cross(
            triangle[ 1 ].position - triangle[ 0 ].position,
            triangle[ 2 ].position - triangle[ 0 ].position ) };
        auto const normal { (
            glm::length2( facenormal ) > 0.0 ?
                glm::vec3{ glm::normalize( facenormal ) } :
                glm::vec3{ 0.f, 1.f, 0.f } ) };
        for( int vertexidx = 0; vertexidx < 3; ++vertexidx ) {
            if( glm::length2( triangle[ vertexidx ].normal ) <= 1e-12f ) {
                triangle[ vertexidx ].normal = normal;
            }
        }
    }
}

// restores content of the struct from provided input stream
void
shape_node::shapenode_data::deserialize( std::istream &Input ) {
    // bounding area
    area.deserialize( Input );
    // visibility
    rangesquared_min = sn_utils::ld_float64( Input );
    rangesquared_max = sn_utils::ld_float64( Input );
    visible = sn_utils::d_bool( Input );
    // material
    translucent = sn_utils::d_bool( Input );
	bool has_userdata = sn_utils::d_bool( Input );
    if( auto const materialname { sn_utils::d_str( Input ) }; false == materialname.empty() ) {
        material = GfxRenderer->Fetch_Material( materialname );
    }
    lighting.deserialize( Input );
    // geometry
    origin = sn_utils::d_dvec3( Input );
    // NOTE: geometry handle is acquired during geometry creation
    // vertex data
    auto const vertexcount { sn_utils::ld_uint32( Input ) };
    if( vertexcount > sn_utils::remaining( Input ) / ( 8 * sizeof( float ) ) ) {
        // each vertex takes 8 floats of the data at least: a count the rest of it can't hold comes from a damaged file
        Input.setstate( std::ios::failbit );
        return;
    }
    vertices.resize( vertexcount );
	if(has_userdata)
		userdata.resize(vertices.size());
    gfx::basic_vertex localvertex;
    for( int i = 0; i < vertices.size(); ++i ) {
        localvertex.deserialize( Input, false );
		vertices[i] = localvertex.to_world(origin);
		if(has_userdata)
			userdata[i].deserialize( Input );
    }
    // binary caches created by older builds may still hold the zero normals
    fill_missing_normals( vertices );
}


// sends content of the class to provided stream
void
shape_node::serialize( std::ostream &Output ) const {
    // name
    sn_utils::s_str( Output, m_name );
    // node data
    m_data.serialize( Output );
}

// restores content of the node from provided input stream
shape_node &
shape_node::deserialize( std::istream &Input ) {
    // name
    m_name = sn_utils::d_str( Input );
    // node data
    m_data.deserialize( Input );

    return *this;
}

namespace {

// one of the colours of the material of a node: three numbers of 0-255
void
importColour( cParser &input, glm::vec4 &colour ) {
    input.getTokens( 3 );
    input
        >> colour.r
        >> colour.g
        >> colour.b;
    colour /= 255.f;
    colour.a = 1.f;
}

// the colours of the material of a node, up to its endmaterial. the token is the one read last, and on return
// the one that follows the material
void
importLighting( cParser &input, lighting_data &lighting, std::string &token ) {
    // lighting settings
    token = input.getToken<std::string>();
    while( token != "endmaterial" ) {

        if( token == "ambient:" ) {
            importColour( input, lighting.ambient );
        }
        else if( token == "diffuse:" ) {
            importColour( input, lighting.diffuse );
        }
        else if( token == "specular:" ) {
            importColour( input, lighting.specular );
        }
        token = input.getToken<std::string>();
    }
    token = input.getToken<std::string>();
}

// the next vertex of a node
void
importVertex( cParser &input, world_vertex &vertex, bool const clamps, bool const clampt ) {
    input.getTokens( 8, false );
    input
        >> vertex.position.x
        >> vertex.position.y
        >> vertex.position.z
        >> vertex.normal.x
        >> vertex.normal.y
        >> vertex.normal.z
        >> vertex.texture.s
        >> vertex.texture.t;
    // clamp texture coordinates if texture wrapping is off
    if( true == clamps ) { vertex.texture.s = std::clamp( vertex.texture.s, 0.001f, 0.999f ); }
    if( true == clampt ) { vertex.texture.t = std::clamp( vertex.texture.t, 0.001f, 0.999f ); }
}

// makes separate triangles of the vertices of a node, whichever way the node lists them
struct TriangleAssembler {
    std::vector<world_vertex> &vertices;
    std::string const &name; // of the node, for the log
    std::size_t vertexcount{ 0 };
    world_vertex vertex1;
    world_vertex vertex2;

    void
    reportDegenerate( world_vertex const &vertex ) const {
        ErrorLog(
            "Bad geometry: degenerate triangle encountered"
            + ( name != "" ? " in node \"" + name + "\"" : "" )
            + " (vertices: " + to_string( vertex1.position ) + " + " + to_string( vertex2.position ) + " + " + to_string( vertex.position ) + ")" );
    }

    // a vertex of a list of triangles
    void
    addTriangle( world_vertex const &vertex ) {

             if( vertexcount == 0 ) { vertex1 = vertex; }
        else if( vertexcount == 1 ) { vertex2 = vertex; }
        else if( vertexcount >= 2 ) {
            if( false == degenerate( vertex1.position, vertex2.position, vertex.position ) ) {
                vertices.emplace_back( vertex1 );
                vertices.emplace_back( vertex2 );
                vertices.emplace_back( vertex );
            }
            else {
                reportDegenerate( vertex );
            }
        }
        ++vertexcount;
        if( vertexcount > 2 ) { vertexcount = 0; } // start new triangle if needed
    }

    // a vertex of a fan of triangles
    void
    addToFan( world_vertex const &vertex ) {

             if( vertexcount == 0 ) { vertex1 = vertex; }
        else if( vertexcount == 1 ) { vertex2 = vertex; }
        else if( vertexcount >= 2 ) {
            if( false == degenerate( vertex1.position, vertex2.position, vertex.position ) ) {
                vertices.emplace_back( vertex1 );
                vertices.emplace_back( vertex2 );
                vertices.emplace_back( vertex );
                vertex2 = vertex;
            }
            else {
                reportDegenerate( vertex );
            }
        }
        ++vertexcount;
    }

    // a vertex of a strip of triangles
    void
    addToStrip( world_vertex const &vertex ) {

             if( vertexcount == 0 ) { vertex1 = vertex; }
        else if( vertexcount == 1 ) { vertex2 = vertex; }
        else if( vertexcount >= 2 ) {
            if( false == degenerate( vertex1.position, vertex2.position, vertex.position ) ) {
                // swap order every other triangle, to maintain consistent winding
                if( vertexcount % 2 == 0 ) {
                    vertices.emplace_back( vertex1 );
                    vertices.emplace_back( vertex2 );
                }
                else {
                    vertices.emplace_back( vertex2 );
                    vertices.emplace_back( vertex1 );
                }
                vertices.emplace_back( vertex );

                vertex1 = vertex2;
                vertex2 = vertex;
            }
            else {
                reportDegenerate( vertex );
            }
        }
        ++vertexcount;
    }
};

} // namespace

// restores content of the node from provided input stream
shape_node &
shape_node::import_from( cParser &Input, scene::node_data const &Nodedata ) {

    // import common data
    m_name = Nodedata.name;
    m_data.rangesquared_min = Nodedata.range_min * Nodedata.range_min;
    m_data.rangesquared_max = Nodedata.range_max >= 0.0 ? Nodedata.range_max * Nodedata.range_max : std::numeric_limits<double>::max();

    std::string token = Input.getToken<std::string>();
    if( token == "material" ) {
        importLighting( Input, m_data.lighting, token );
    }

    // assigned material
	replace_slashes(token);
	m_data.material = GfxRenderer->Fetch_Material( token );

    // determine way to proceed from the assigned diffuse texture
    // TBT, TODO: add methods to material manager to access these simpler
    auto const texturehandle = m_data.material != null_handle ? GfxRenderer->Material(m_data.material)->GetTexture(0) : null_handle;
    auto const &texture = texturehandle ? GfxRenderer->Texture(texturehandle) : *ITexture::null_texture(); // dirty workaround for lack of better api
    bool const clamps = texturehandle ? contains(texture.get_traits(), 's') : false;
    bool const clampt = texturehandle ? contains(texture.get_traits(), 't') : false;

    // remainder of legacy 'problend' system -- geometry assigned a texture with '@' in its name is treated as translucent, opaque otherwise
    if( texturehandle != null_handle ) {
        m_data.translucent = contains(texture.get_name(), '@') && true == texture.get_has_alpha() ? true : false;
    }
    else {
        m_data.translucent = false;
    }

    // geometry
    enum subtype {
        triangles,
        triangle_strip,
        triangle_fan
    };

    subtype const nodetype = [ &Nodedata ]() {
        if( Nodedata.type == "triangles" ) { return triangles; }
        if( Nodedata.type == "triangle_strip" ) { return triangle_strip; }
        return triangle_fan;
    }();
    TriangleAssembler assembler{ m_data.vertices, m_name };
    world_vertex vertex;
    do {
        importVertex( Input, vertex, clamps, clampt );
        // convert all data to gl_triangles to allow data merge for matching nodes
        switch( nodetype ) {
            case triangles: {
                assembler.addTriangle( vertex );
                break;
            }
            case triangle_fan: {
                assembler.addToFan( vertex );
                break;
            }
            case triangle_strip: {
                assembler.addToStrip( vertex );
                break;
            }
            default: { break; }
        }
        token = Input.getToken<std::string>();

    } while( token != "endtri"
          && false == token.empty() ); // data which ends without closing the node would otherwise keep the loop going forever

    fill_missing_normals( m_data.vertices );

    return *this;
}

namespace {

// world space vertices of the triangles of a submodel, with their user data if it has any
struct SubmodelTriangles {
    std::vector<world_vertex> vertices;
    gfx::userdata_array userdata;

    // of the geometry which lists its vertices by their indices
    void
    addIndexed( gfx::geometry_handle const &geometry ) {

        auto const &source { GfxRenderer->Vertices( geometry ) };
        auto const &sourcedata { GfxRenderer->UserData( geometry ) };
        for( auto const index : GfxRenderer->Indices( geometry ) ) {
            vertices.emplace_back( source[ index ].to_world() );
            if( false == sourcedata.empty() ) { userdata.emplace_back( sourcedata[ index ] ); }
        }
    }

    // of the geometry which holds every triangle in full
    void
    addListed( gfx::geometry_handle const &geometry ) {

        auto const &source { GfxRenderer->Vertices( geometry ) };
        auto const &sourcedata { GfxRenderer->UserData( geometry ) };
        for( std::size_t first { 0 }; first + 2 < source.size(); first += 3 ) {
            auto const vertex1 { source[ first ].to_world() };
            auto const vertex2 { source[ first + 1 ].to_world() };
            auto const vertex3 { source[ first + 2 ].to_world() };
            if( degenerate( vertex1.position, vertex2.position, vertex3.position ) ) { continue; }

            vertices.emplace_back( vertex1 );
            vertices.emplace_back( vertex2 );
            vertices.emplace_back( vertex3 );
            if( false == sourcedata.empty() ) {
                userdata.emplace_back( sourcedata[ first ] );
                userdata.emplace_back( sourcedata[ first + 1 ] );
                userdata.emplace_back( sourcedata[ first + 2 ] );
            }
        }
    }
};

} // namespace

// imports data from provided submodel
shape_node &
shape_node::convert( TSubModel const *Submodel ) {

    m_name = Submodel->pName;
    m_data.lighting.ambient = Submodel->f4Ambient;
    m_data.lighting.diffuse = Submodel->f4Diffuse;
    m_data.lighting.specular = Submodel->f4Specular;
    m_data.material = Submodel->m_material;
    m_data.translucent = GfxRenderer->Material(m_data.material)->get_or_guess_opacity() == 0.0f;
    // NOTE: we set unlimited view range typical for terrain, because we don't expect to convert any other 3d models
    m_data.rangesquared_max = std::numeric_limits<double>::max();

    if( Submodel->m_geometry.handle == null_handle ) { return *this; }

    SubmodelTriangles imported;
    if( false == GfxRenderer->Indices( Submodel->m_geometry.handle ).empty() ) {
        imported.addIndexed( Submodel->m_geometry.handle );
    }
    else {
        imported.addListed( Submodel->m_geometry.handle );
    }

    if( true == imported.vertices.empty() ) { return *this; }

    // assign imported geometry to the node...
    m_data.vertices.swap( imported.vertices );
    m_data.userdata.swap( imported.userdata );
    // ...and calculate center...
    for( auto const &vertex : m_data.vertices ) {
        m_data.area.center += vertex.position;
    }
    m_data.area.center /= m_data.vertices.size();
    // ...and bounding area
    double squareradius { 0.0 };
    for( auto const &vertex : m_data.vertices ) {
        squareradius = std::max(
            squareradius,
            glm::length2( vertex.position - m_data.area.center ) );
    }
    m_data.area.radius = std::max(
        m_data.area.radius,
        static_cast<float>( std::sqrt( squareradius ) ) );

    return *this;
}

// builds an opaque, always-visible shape from a world-space GL_TRIANGLES vertex list
shape_node &
shape_node::make_terrain( material_handle const Material, std::vector<world_vertex> Vertices, glm::dvec3 const Origin ) {

    m_data.material = Material;
    m_data.translucent = false;
    m_data.visible = true;
    m_data.rangesquared_min = 0.0;
    m_data.rangesquared_max = std::numeric_limits<double>::max();
    m_data.origin = Origin;
    m_data.vertices = std::move( Vertices );

    // bounding area from the supplied geometry
    m_data.area.center = glm::dvec3( 0.0 );
    if( false == m_data.vertices.empty() ) {
        for( auto const &vertex : m_data.vertices ) {
            m_data.area.center += vertex.position;
        }
        m_data.area.center /= static_cast<double>( m_data.vertices.size() );
    }
    invalidate_radius();
    radius(); // force recompute now, while vertices are still present

    return *this;
}

// adds content of provided node to already enclosed geometry. returns: true if merge could be performed
bool
shape_node::merge( shape_node &Shape ) {

    if( m_data.material != Shape.m_data.material
     || m_data.lighting != Shape.m_data.lighting
     || m_data.terrainfile != Shape.m_data.terrainfile
     || m_data.terrain != Shape.m_data.terrain
     || m_data.clumpPlanes != Shape.m_data.clumpPlanes ) {
        // (shapes of different terrain files are kept apart, so the editor can tell which file the geometry comes from, and those of
        // the terrain files from the others, so that the height layer is made of those alone. the planes of the clumps of grass are
        // left out near the camera, so nothing else goes in with them)
        // can't merge nodes with different appearance
        return false;
    }
    // add geometry from provided node
    m_data.area.center =
        glm::mix(
            m_data.area.center, Shape.m_data.area.center,
            static_cast<double>( Shape.m_data.vertices.size() ) / static_cast<double>( Shape.m_data.vertices.size() + m_data.vertices.size() ) );
    // the shapes of template instances it holds go along, after the vertices there are
    for( auto piece : Shape.m_data.pieces ) {
        piece.first += static_cast<std::uint32_t>( m_data.vertices.size() );
        m_data.pieces.push_back( piece );
    }
    m_data.vertices.insert(
        std::end( m_data.vertices ),
        std::begin( Shape.m_data.vertices ), std::end( Shape.m_data.vertices ) );
	invalidate_radius();

    return true;
}

// generates renderable version of held non-instanced geometry in specified geometry bank
void
shape_node::create_geometry( gfx::geometrybank_handle const &Bank ) {

    if( m_data.geometry != null_handle ) {
        // made already, from the block of the cache of the shapes (basic_section::create_geometry())
        return;
    }
    if( CompactGeometry() ) {
        auto const start { std::chrono::steady_clock::now() };
        if( gfx::CompactMesh mesh; MakeCompactMesh( mesh ) ) {
            auto &stats { gfx::CompactShapeStats() };
            stats.microseconds += static_cast<std::uint64_t>( std::chrono::duration_cast<std::chrono::microseconds>( std::chrono::steady_clock::now() - start ).count() );
            ++stats.meshes;
            stats.vertices += m_data.vertices.size();
            stats.welded += mesh.positions.size();
            stats.indices += mesh.indices.size();
            CreateGeometry( Bank, mesh );
            return;
        }
    }
    gfx::vertex_array vertices; vertices.reserve( m_data.vertices.size() );

    for( auto const &vertex : m_data.vertices ) {
        vertices.emplace_back(gfx::basic_vertex::convert(vertex, m_data.origin));
    }
    m_data.geometry = GfxRenderer->Insert(vertices, m_data.userdata, Bank, GL_TRIANGLES);
    std::vector<world_vertex>().swap( m_data.vertices ); // hipster shrink_to_fit
}

shape_node &
shape_node::Restore( std::string Name, shapenode_data Data ) {

    m_name = std::move( Name );
    m_data = std::move( Data );
    restored = true;
    return *this;
}

bool
shape_node::MakeCompactMesh( gfx::CompactMesh &Mesh ) const {

    gfx::vertex_array vertices; vertices.reserve( m_data.vertices.size() );
    for( auto const &vertex : m_data.vertices ) {
        vertices.emplace_back( gfx::basic_vertex::convert( vertex, m_data.origin ) );
    }
    // the tangents of the triangles apart, as the renderer makes them of basic_vertex, so the welding changes nothing drawn
    gfx::calculate_tangents( vertices, gfx::index_array(), GL_TRIANGLES );
    return gfx::MakeCompactMesh( vertices, m_data.userdata, m_data.translucent, Mesh );
}

void
shape_node::CreateGeometry( gfx::geometrybank_handle const &Bank, gfx::CompactMesh &Mesh ) {

    m_data.geometry = GfxRenderer->Insert_Compact( Mesh.indices, Mesh.positions, Mesh.attributes, Mesh.userdata, Bank, GL_TRIANGLES );
    gfx::userdata_array().swap( m_data.userdata );
    std::vector<world_vertex>().swap( m_data.vertices );
}

void
shape_node::CreateStreamedGeometry( gfx::geometrybank_handle const &Bank ) {

    m_data.geometry = GfxRenderer->Insert_Streamed( Bank, GL_TRIANGLES );
    gfx::userdata_array().swap( m_data.userdata );
    std::vector<world_vertex>().swap( m_data.vertices );
}

bool
shape_node::CompactGeometry() {

    return Global.gfx_geometry_compact && GfxRenderer->Keeps_Compact();
}

// calculates shape's bounding radius
void
shape_node::compute_radius() {

    auto squaredradius { 0.0 };
    for( auto const &vertex : m_data.vertices ) {
        squaredradius = std::max(
            squaredradius,
            glm::length2( vertex.position - m_data.area.center ) );
    }
    m_data.area.radius = static_cast<float>( std::sqrt( squaredradius ) );
}

namespace {

// the middle of the vertices, the centre of the area of a shape
glm::dvec3
middleOfVertices( std::vector<world_vertex> const &vertices ) {

    glm::dvec3 middle { 0.0 };
    for( auto const &vertex : vertices ) {
        middle += vertex.position;
    }
    return vertices.empty() ? middle : middle / static_cast<double>( vertices.size() );
}

} // namespace

std::vector<shape_node>
shape_node::SplitOff( std::function<std::optional<std::int64_t>( world_vertex const *triangle )> const &keyOf ) {

    std::vector<shape_node> parts;
    if( ( m_data.geometry != null_handle ) || ( false == m_data.userdata.empty() ) ) { return parts; }
    // the vertices aside, so the parts copy the rest of the data without them
    auto vertices { std::move( m_data.vertices ) };
    m_data.vertices.clear();
    std::vector<world_vertex> kept;
    std::map<std::int64_t, std::size_t> partOf;
    auto const triangles { vertices.size() / 3 * 3 };
    for( std::size_t first = 0; first < triangles; first += 3 ) {
        auto const begin { vertices.begin() + static_cast<std::ptrdiff_t>( first ) };
        auto const group { keyOf( &vertices[ first ] ) };
        if( false == group.has_value() ) {
            kept.insert( kept.end(), begin, begin + 3 );
            continue;
        }
        auto const [ entry, added ] { partOf.try_emplace( *group, parts.size() ) };
        if( added ) {
            auto &part { parts.emplace_back() };
            part.m_name = m_name;
            part.m_data = m_data;
        }
        auto &target { parts[ entry->second ].m_data.vertices };
        target.insert( target.end(), begin, begin + 3 );
    }
    if( true == parts.empty() ) {
        m_data.vertices = std::move( vertices );
        return parts;
    }
    kept.insert( kept.end(), vertices.begin() + static_cast<std::ptrdiff_t>( triangles ), vertices.end() );
    m_data.vertices = std::move( kept );
    m_data.area.center = middleOfVertices( m_data.vertices );
    invalidate_radius();
    for( auto &part : parts ) {
        part.m_data.area.center = middleOfVertices( part.m_data.vertices );
        part.compute_radius();
    }
    return parts;
}

void shape_node::invalidate_radius() {
	m_data.area.radius = -1.0f;
}

float shape_node::radius() {
	if (m_data.area.radius == -1.0f)
		compute_radius();

	return m_data.area.radius;
}

// sends content of the struct to provided stream
void
lines_node::linesnode_data::serialize( std::ostream &Output ) const {
    // bounding area
    area.serialize( Output );
    // visibility
    sn_utils::ls_float64( Output, rangesquared_min );
    sn_utils::ls_float64( Output, rangesquared_max );
    sn_utils::s_bool( Output, visible );
    // material
    sn_utils::ls_float32( Output, line_width );
    lighting.serialize( Output );
    // geometry
    sn_utils::s_dvec3( Output, origin );
    // NOTE: geometry handle is created dynamically on load
    // vertex count, followed by vertex data
    sn_utils::ls_uint32( Output, static_cast<std::uint32_t>( vertices.size() ) );
    for( auto const &vertex : vertices ) {
        gfx::basic_vertex(
            glm::vec3{ vertex.position - origin },
            vertex.normal,
            vertex.texture )
                .serialize( Output );
    }
}

// restores content of the struct from provided input stream
void
lines_node::linesnode_data::deserialize( std::istream &Input ) {
    // bounding area
    area.deserialize( Input );
    // visibility
    rangesquared_min = sn_utils::ld_float64( Input );
    rangesquared_max = sn_utils::ld_float64( Input );
    visible = sn_utils::d_bool( Input );
    // material
    line_width = sn_utils::ld_float32( Input );
    lighting.deserialize( Input );
    // geometry
    origin = sn_utils::d_dvec3( Input );
    // NOTE: geometry handle is acquired during geometry creation
    // vertex data
    auto const vertexcount { sn_utils::ld_uint32( Input ) };
    if( vertexcount > sn_utils::remaining( Input ) / ( 8 * sizeof( float ) ) ) {
        // each vertex takes 8 floats of the data at least: a count the rest of it can't hold comes from a damaged file
        Input.setstate( std::ios::failbit );
        return;
    }
    vertices.resize( vertexcount );
    gfx::basic_vertex localvertex;
    for( auto &vertex : vertices ) {
        localvertex.deserialize( Input );
        vertex.position = origin + glm::dvec3{ localvertex.position };
        vertex.normal = localvertex.normal;
        vertex.texture = localvertex.texture;
    }
}



// sends content of the class to provided stream
void
lines_node::serialize( std::ostream &Output ) const {
    // name
    sn_utils::s_str( Output, m_name );
    // node data
    m_data.serialize( Output );
}

// restores content of the node from provided input stream
lines_node &
lines_node::deserialize( std::istream &Input ) {
    // name
    m_name = sn_utils::d_str( Input );
    // node data
    m_data.deserialize( Input );

    return *this;
}

// restores content of the node from provded input stream
lines_node &
lines_node::import_from( cParser &Input, scene::node_data const &Nodedata ) {

    // import common data
    m_name = Nodedata.name;
    m_data.rangesquared_min = Nodedata.range_min * Nodedata.range_min;
    m_data.rangesquared_max = Nodedata.range_max >= 0.0 ? Nodedata.range_max * Nodedata.range_max : std::numeric_limits<double>::max();

    // material
    Input.getTokens( 3, false );
    Input
        >> m_data.lighting.diffuse.r
        >> m_data.lighting.diffuse.g
        >> m_data.lighting.diffuse.b;
    m_data.lighting.diffuse /= 255.f;
    m_data.lighting.diffuse.a = 1.f;
    Input.getTokens( 1, false );
    Input
        >> m_data.line_width;
    m_data.line_width = std::min( 30.f, m_data.line_width ); // 30 pix equals rougly width of a signal pole viewed from ~1m away

    // geometry
    enum subtype {
        lines,
        line_strip,
        line_loop
    };
    
    subtype const nodetype = [ &Nodedata ]() {
        if( Nodedata.type == "lines" ) { return lines; }
        if( Nodedata.type == "line_strip" ) { return line_strip; }
        return line_loop;
    }();
    std::size_t vertexcount { 0 };
    world_vertex vertex;
    world_vertex vertex0;
    world_vertex vertex1;
    std::string token = Input.getToken<std::string>();
    do {
        vertex.position.x = std::atof( token.c_str() );
        Input.getTokens( 2, false );
        Input
            >> vertex.position.y
            >> vertex.position.z;
            // convert all data to gl_lines to allow data merge for matching nodes
            switch( nodetype ) {
                case lines: {
                    m_data.vertices.emplace_back( vertex );
                    break;
                }
                case line_strip: {
                    if( vertexcount > 0 ) {
                        m_data.vertices.emplace_back( vertex1 );
                        m_data.vertices.emplace_back( vertex );
                    }
                    vertex1 = vertex;
                    ++vertexcount;
                    break;
                }
                case line_loop: {
                    if( vertexcount == 0 ) {
                        vertex0 = vertex;
                        vertex1 = vertex;
                    }
                    else {
                        m_data.vertices.emplace_back( vertex1 );
                        m_data.vertices.emplace_back( vertex );
                    }
                    vertex1 = vertex;
                    ++vertexcount;
                    break;
                }
                default: { break; }
            }
        token = Input.getToken<std::string>();

    } while( token != "endline" );
    // add closing line for the loop
    if( nodetype == line_loop
     && vertexcount > 2 ) {
        m_data.vertices.emplace_back( vertex1 );
        m_data.vertices.emplace_back( vertex0 );
    }
    if( m_data.vertices.size() % 2 != 0 ) {
        ErrorLog( std::format( "Lines node specified odd number of vertices, defined in file \"{}\" (line {})", Input.Name(), Input.Line() - 1 ) );
        m_data.vertices.pop_back();
    }

    return *this;
}

// adds content of provided node to already enclosed geometry. returns: true if merge could be performed
bool
lines_node::merge( lines_node &Lines ) {

    if( m_data.line_width != Lines.m_data.line_width
     || m_data.lighting != Lines.m_data.lighting ) {
        // can't merge nodes with different appearance
        return false;
    }
    // add geometry from provided node
    m_data.area.center =
        glm::mix(
            m_data.area.center, Lines.m_data.area.center,
            static_cast<double>( Lines.m_data.vertices.size() ) / static_cast<double>( Lines.m_data.vertices.size() + m_data.vertices.size() ) );
    m_data.vertices.insert(
        std::end( m_data.vertices ),
        std::begin( Lines.m_data.vertices ), std::end( Lines.m_data.vertices ) );
    // NOTE: we could recalculate radius with something other than brute force, but it'll do
    compute_radius();

    return true;
}

// generates renderable version of held non-instanced geometry in specified geometry bank
void
lines_node::create_geometry( gfx::geometrybank_handle const &Bank ) {

    gfx::vertex_array vertices; vertices.reserve( m_data.vertices.size() );

    for( auto const &vertex : m_data.vertices ) {
        vertices.emplace_back(
            vertex.position - m_data.origin,
            vertex.normal,
            vertex.texture );
    }
    m_data.geometry = GfxRenderer->Insert( vertices, m_data.userdata, Bank, GL_LINES );
    std::vector<world_vertex>().swap( m_data.vertices ); // hipster shrink_to_fit
}

// calculates node's bounding radius
void
lines_node::compute_radius() {

    auto squaredradius { 0.0 };
    for( auto const &vertex : m_data.vertices ) {
        squaredradius = std::max(
            squaredradius,
            glm::length2( vertex.position - m_data.area.center ) );
    }
    m_data.area.radius = static_cast<float>( std::sqrt( squaredradius ) );
}



basic_node::basic_node( scene::node_data const &Nodedata ) :
    node_type( Nodedata.type ),
    m_rangesquaredmin( Nodedata.range_min * Nodedata.range_min ),
    m_rangesquaredmax( Nodedata.range_max >= 0.0 ? Nodedata.range_max * Nodedata.range_max : std::numeric_limits<double>::max() ),
    m_name( Nodedata.name ),
    m_layer( Nodedata.layer ),
    m_instance( Nodedata.instance )
{
    uuid = UID::random();
}

// sends content of the class to provided stream
void
basic_node::serialize( std::ostream &Output ) const {
    // bounding area
    m_area.serialize( Output );
    // visibility
    sn_utils::ls_float64( Output, m_rangesquaredmin );
    sn_utils::ls_float64( Output, m_rangesquaredmax );
    sn_utils::s_bool( Output, m_visible );
    // name
    sn_utils::s_str( Output, m_name );
    // template method implementation
    serialize_( Output );
}

// restores content of the class from provided stream
void
basic_node::deserialize( std::istream &Input ) {
    // bounding area
    m_area.deserialize( Input );
    // visibility
    m_rangesquaredmin = sn_utils::ld_float64( Input );
    m_rangesquaredmax = sn_utils::ld_float64( Input );
    m_visible = sn_utils::d_bool( Input );
    // name
    m_name = sn_utils::d_str( Input );
    // template method implementation
    deserialize_( Input );
}

// sends basic content of the class in legacy (text) format to provided stream
void
basic_node::export_as_text( std::ostream &Output ) const {

    // what the game made while it runs isn't a part of the scenery
    if( m_generated ) { return; }
    Output
        // header
        << "node"
        // visibility
        << ' ' << ( m_rangesquaredmax < std::numeric_limits<double>::max() ? std::sqrt( m_rangesquaredmax ) : -1 )
        << ' ' << std::sqrt( m_rangesquaredmin )
        // name
        << ' ' << ( m_name.empty() ? "none" : m_name ) << ' ';
    // template method implementation
    export_as_text_( Output );
}

void
basic_node::export_as_text( std::string &Output ) const {

    std::stringstream converter;
    export_as_text( converter );
    Output += converter.str();
}

float const &
basic_node::radius() {

    if( m_area.radius == -1.0 ) {
        // calculate if needed
        m_area.radius = radius_();
    }
    return m_area.radius;
}

// the radius as worked out already, or worked out anew and not kept
float
basic_node::radius() const {

    if( m_area.radius == -1.0 ) {
        return radius_();
    }
    return m_area.radius;
}

// radius() subclass details, calculates node's bounding radius
// by default nodes are 'virtual don't extend from their center point
float
basic_node::radius_() const {

    return 0.f;
}

} // scene

//---------------------------------------------------------------------------
