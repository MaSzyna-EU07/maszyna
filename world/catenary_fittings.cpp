/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Osprzęt przęseł sieci trakcyjnej z modeli (Jan 2026-12-04, uchwyty wieszaków 5420): siatki części wczytane jak zwykłe modele,
// zlepiane przez przęsło w jedną bryłę z teksturą (world/catenary_span.cpp) zamiast tysięcy osobnych modeli w scenerii.
// Osobno od catenary_span.cpp, bo potrzebuje menedżera modeli i renderera (testy poza symulatorem go nie mają)

#include "stdafx.h"

#include "world/catenary_span.h"
#include "model/MdlMngr.h"
#include "model/Model3d.h"
#include "rendering/renderer.h"
#include "utilities/Logs.h"

#include <array>
#include <filesystem>
#include <format>
#include <map>
#include <string>
#include <string_view>

#include <glm/gtc/type_ptr.hpp>

namespace {

int constexpr kFittingLods { 4 };

// część z modelu: trójkąty każdego LOD-u w układzie modelu silnika (po obrocie z Blendera: x = -X, y = Z w górę, z = Y wzdłuż
// przewodu) i ucho (pusty obiekt "eye"), jeśli jest
struct loaded_fitting {
    bool good { false };
    std::array<gfx::vertex_array, kFittingLods> lods;
    TModel3d *model { nullptr };
    std::map<std::string, glm::dvec3, std::less<>> points;  // puste obiekty już odczytane
};

std::map<std::string, loaded_fitting, std::less<>> &
Fittings() {
    static std::map<std::string, loaded_fitting, std::less<>> instance;
    return instance;
}

// trójkąty submodelu w układzie modelu (macierze submodelu i rodziców złożone), bez indeksów
gfx::vertex_array
submodel_triangles( TSubModel const &Submodel ) {
    gfx::vertex_array result;
    if( Submodel.m_geometry.handle == null_handle ) { return result; }
    auto const &vertices { GfxRenderer->Vertices( Submodel.m_geometry.handle ) };
    auto const &indices { GfxRenderer->Indices( Submodel.m_geometry.handle ) };
    float4x4 parent;
    Submodel.ParentMatrix( &parent );
    auto const matrix { glm::make_mat4( parent.readArray() ) };
    auto const rotation { glm::mat3( matrix ) };
    auto const place = [ &matrix, &rotation ]( gfx::basic_vertex Vertex ) {
        Vertex.position = glm::vec3( matrix * glm::vec4( Vertex.position, 1.f ) );
        Vertex.normal = glm::normalize( rotation * Vertex.normal );
        auto const tangent { rotation * glm::vec3( Vertex.tangent ) };
        Vertex.tangent = glm::vec4( glm::length( tangent ) > 1e-6f ? glm::normalize( tangent ) : tangent, Vertex.tangent.w );
        return Vertex;
    };
    if( false == indices.empty() ) {
        result.reserve( indices.size() );
        for( auto const index : indices ) {
            if( index < vertices.size() ) { result.push_back( place( vertices[ index ] ) ); }
        }
    }
    else {
        result.reserve( vertices.size() );
        for( auto const &vertex : vertices ) { result.push_back( place( vertex ) ); }
    }
    return result;
}

// wczytuje część raz (dalej z pamięci); good = false, gdy modelu nie ma albo nie ma w nim LOD0
loaded_fitting &
fitting( std::string const &Model ) {
    if( auto const found { Fittings().find( Model ) }; found != Fittings().end() ) { return found->second; }
    auto &entry { Fittings()[ Model ] };
    auto *model { TModelsManager::GetModel( Model, false, false ) };
    if( model == nullptr ) {
        WriteLog( std::format( "Catenary: fitting model \"{}\" is missing, the stand-in solids stay", Model ) );
        return entry;
    }
    auto stem { std::filesystem::path( Model ).stem().string() };
    for( int lod = 0; lod < kFittingLods; ++lod ) {
        if( auto const *submodel { model->GetFromName( std::format( "{}_LOD{}", stem, lod ) ) }; submodel != nullptr ) { entry.lods[ static_cast<std::size_t>( lod ) ] = submodel_triangles( *submodel ); }
        // brakujący LOD - poprzedni
        if( entry.lods[ static_cast<std::size_t>( lod ) ].empty() && lod > 0 ) { entry.lods[ static_cast<std::size_t>( lod ) ] = entry.lods[ static_cast<std::size_t>( lod - 1 ) ]; }
    }
    entry.model = model;
    entry.good = false == entry.lods[ 0 ].empty();
    if( false == entry.good ) { WriteLog( std::format( "Catenary: fitting model \"{}\" has no submodel {}_LOD0, the stand-in solids stay", Model, stem ) ); }
    return entry;
}

bool
fitting_point( std::string const &Model, std::string const &Name, glm::dvec3 &Point ) {
    auto &entry { fitting( Model ) };
    if( false == entry.good ) { return false; }
    if( auto const found { entry.points.find( Name ) }; found != entry.points.end() ) { Point = found->second; return true; }
    auto const *submodel { entry.model->GetFromName( Name ) };
    Point = submodel != nullptr ? glm::dvec3( submodel->offset() ) : glm::dvec3 { 0.0 };
    entry.points.try_emplace( Name, Point );
    return true;
}

// trójkąty części w miejscach Places, względem Origin; układ części: z modelu wzdłuż przewodu (Along), y w górę, x = y × z
bool
fitting_build( std::string const &Model, int const Lod, std::vector<catenary_fitting_place> const &Places, glm::dvec3 const &Origin, gfx::vertex_array &Out ) {
    auto const &entry { fitting( Model ) };
    if( false == entry.good ) { return false; }
    auto const &mesh { entry.lods[ static_cast<std::size_t>( std::clamp( Lod, 0, kFittingLods - 1 ) ) ] };
    Out.reserve( Out.size() + mesh.size() * Places.size() );
    for( auto const &place : Places ) {
        // "up" pionowo (zwykłe części) - "along" rzutowane na poziom jak dotąd; inny (kausze wieszaków) - na płaszczyznę prostopadłą
        auto const up { glm::normalize( place.up ) };
        auto along { place.along - up * glm::dot( place.along, up ) };
        if( glm::length( along ) < 1e-9 ) { continue; }
        along = glm::normalize( along );
        auto const across { glm::cross( up, along ) };
        glm::mat3 const turn { glm::vec3( across ), glm::vec3( up ), glm::vec3( along ) };
        auto const offset { place.position - Origin };
        for( auto vertex : mesh ) {
            vertex.position = glm::vec3( offset ) + turn * vertex.position;
            vertex.normal = turn * vertex.normal;
            vertex.tangent = glm::vec4( turn * glm::vec3( vertex.tangent ), vertex.tangent.w );
            Out.push_back( vertex );
        }
    }
    return true;
}

// tekstura osprzętu wg stanu przewodów przęsła (bity jak w TTraction::DamageFlag: 1 zaśniedziałe, 2 przejściowe, 4 czarne), jak
// reszta osprzętu (wire_state_skin w catenary_scene.cpp): zaśniedziałe - old, przejściowe i czarne - used, inaczej new. Bez pliku
// .mat w danych - 0 (części zostają bryłami zastępczymi)
int
fitting_material( unsigned int const Damage ) {
    static std::array<int, 3> materials { -1, -1, -1 };
    static std::array<std::string_view, 3> constexpr names { "siec_trakcyjna/druty_osprzet_new", "siec_trakcyjna/druty_osprzet_used", "siec_trakcyjna/druty_osprzet_old" };
    std::size_t index { 0 };
    if( ( Damage & 1 ) != 0 ) { index = 2; }
    else if( ( Damage & 6 ) != 0 ) { index = 1; }
    auto &material { materials[ index ] };
    if( material < 0 ) {
        material = 0;
        std::error_code error;
        auto const file { std::format( "textures/{}.mat", names[ index ] ) };
        if( std::filesystem::exists( file, error ) ) { material = GfxRenderer->Fetch_Material( std::string( names[ index ] ) ); }
        else { WriteLog( std::format( "Catenary: \"{}\" is missing, the hanger clamps stay stand-in solids", file ) ); }
    }
    return material;
}

} // namespace

void
catenary_fittings_register() {
    CatenaryFittings.point = &fitting_point;
    CatenaryFittings.build = &fitting_build;
    CatenaryFittings.material = &fitting_material;
}
