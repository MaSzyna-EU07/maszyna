/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "scene/scene.h"

#include "simulation/simulation.h"
#include "audio/sound.h"
#include "world/Traction.h"
#include "utilities/Globals.h"
#include "vehicle/Camera.h"
#include "model/AnimModel.h"
#include "world/Event.h"
#include "world/EvLaunch.h"
#include "utilities/Timer.h"
#include "utilities/Logs.h"
#include "utilities/transparenthash.h"
#include "utilities/utilities.h"
#include "utilities/workerpool.h"
#include "scene/sn_utils.h"
#include "scene/regionfile.h"
#include "scene/sceneterrain.h"
#include "scene/shapeblocks.h"
#include "scene/placedblocks.h"
#include "scene/heightlayer.h"
#include "scene/sharedcache.h"
#include "scene/grassclumps.h"
#include "scene/grassground.h"
#include "scene/ownednodes.h"
#include "world/TrackRails.h"
#include "rendering/renderer.h"
#include "rendering/geometrystreamer.h"
#include "rendering/common/walksync.h"
#include "rendering/common/fieldinsects.h"
#include "widgets/map_objects.h"
#include "vehicle/aiwire.h"
#include "physics/vehicle.h"
#include "vehicle/DynObj.h"
#include "world/worldcache.h"
#include "world/worldgeometry.h"
#include "world/worldtiles.h"
#include "world/worldimport.h"
#include "vehicle/Train.h"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <format>
#include <iterator>
#include <ranges>
#include <span>
#include <stdexcept>
#include <set>
#include <tuple>

namespace scene {

namespace {

// world.planet: the vertices of a shape or of lines go onto the body, and the normals turn with the axes of the scenery at its middle
// (the shape is small against the body, so one turn for all of it). false, with nothing changed, when the scenery stays on the plane
bool place_on_body( std::vector<world_vertex> &Vertices ) {

    auto const *placement { world_geometry::current_scenery_placement() };
    if( ( placement == nullptr ) || Vertices.empty() ) {
        return false;
    }
    glm::dvec3 middle { 0.0 };
    for( auto const &vertex : Vertices ) {
        middle += vertex.position;
    }
    middle /= static_cast<double>( Vertices.size() );
    glm::mat3 const frame { placement->frame( middle ) };
    for( auto &vertex : Vertices ) {
        vertex.position = placement->place( vertex.position );
        vertex.normal = frame * vertex.normal;
    }
    return true;
}

// the middle of the vertices
glm::dvec3 middle_of( std::vector<world_vertex> const &Vertices ) {

    glm::dvec3 middle { 0.0 };
    for( auto const &vertex : Vertices ) {
        middle += vertex.position;
    }
    return middle / static_cast<double>( Vertices.size() );
}

} // namespace

std::string const EU07_FILEEXTENSION_REGION { ".sbt" };
std::uint32_t const EU07_FILEHEADER { MAKE_ID4( 'E','U','0','7' ) };
std::uint32_t const EU07_FILEVERSION_REGION { MAKE_ID4( 'S', 'B', 'T', '2' ) };
std::map<std::string, basic_node *, std::less<>> Hierarchy;

// name of the region file kept for specified scenario file, with the extension of the region's own files or the one given
std::string
region_file_name( std::string const &Scenariofile, std::string_view const Extension ) {

    auto filename { Scenariofile };
    while( filename[ 0 ] == '$' ) {
        // trim leading $ char rainsted utility may add to the base name for modified .scn files
        filename.erase( 0, 1 );
    }
    erase_extension( filename );
    filename = Global.asCurrentSceneryPath + filename;
    filename += Extension;

    return filename;
}

namespace {

// reads the next section of a region file into the provided list. returns: the empty string on success, the reason
// of the failure otherwise
std::string
read_region_section( std::istream &Input, std::uint32_t const Sectionlimit, std::vector<std::pair<std::uint32_t, std::unique_ptr<basic_section>>> &Sections ) {

    // section index, followed by section data size (counted from the start of the index), followed by section data
    std::uint32_t sectionindex;
    std::uint32_t sectionsize;
    if( auto const error { region_file::read_section_header( Input, Sectionlimit, sectionindex, sectionsize ) }; false == error.empty() ) {
        return error;
    }
    // the section is read out of its own data, it can't reach into the next one
    std::string data( sectionsize - region_file::section_header_size, '\0' );
    Input.read( data.data(), static_cast<std::streamsize>( data.size() ) );
    if( false == Input.good() ) {
        return std::format( "ends inside section {}", sectionindex );
    }
    std::istringstream sectioninput { std::move( data ) };
    auto section { std::make_unique<basic_section>() };
    section->deserialize( sectioninput );
    std::string error;
    if( true == sectioninput.fail() ) {
        error = std::format( "has section {} shorter than its content", sectionindex );
    }
    else if( sectioninput.peek() != std::char_traits<char>::eof() ) {
        error = std::format( "has section {} longer than its content", sectionindex );
    }
    Sections.emplace_back( sectionindex, std::move( section ) );
    return error;
}

} // namespace
 
// potentially activates event handler with the same name as provided node, and within handler activation range
void
basic_cell::on_click( TAnimModel const *Instance ) const {

    for( auto *launcher : m_eventlaunchers ) {
        if( launcher->name() == Instance->name()
         && glm::length2(launcher->location() - Instance->location()) < launcher->range_squared()
         && true == launcher->check_conditions() ) {
            launch_event( launcher, true );
        }
    }
}

namespace {

// the wire was met too low, on the slide: the pantograph is broken
void break_pantograph( TDynamicObject const &Vehicle, TAnimPant &Pantograph, glm::dvec3 const &Position ) {

    // 0.635 dla AKP-1 AKP-4E
    Vehicle.physics->DamageFlag.Set(VehicleDamage::pantograph);
    Pantograph.PantWys = -1.0; // ujemna liczba oznacza połamanie
    Pantograph.hvPowerWire = nullptr; // bo inaczej się zasila w nieskończoność z połamanego
    if( Vehicle.physics->EnginePowerSource.CollectorParameters.CollectorsNo > 0 ) {
        // liczba pantografów teraz będzie mniejsza
        --Vehicle.physics->EnginePowerSource.CollectorParameters.CollectorsNo;
    }
    ErrorLog( "Bad traction: " + Vehicle.name() + " broke pantograph at " + to_string( Position ), logtype::traction );
}

// the wire is over the pantograph and lower than the one found for it before: taken, if it's on the slide or on its horn
void take_wire( TAnimPant &Pantograph, TTraction *Wire, ai_wire::contact const &Contact ) {

    if( Contact.horizontal <= 0.0 ) {
        // 0.635 dla AKP-1 AKP-4E
        // to się musi mieścić w przedziale zaleznym od szerokości pantografu
        Pantograph.hvPowerWire = Wire; // jakiś znaleziony
        Pantograph.PantTraction = Contact.vertical; // zapamiętanie nowej wysokości
    }
    else if( Contact.horizontal < Pantograph.fWidthExtra ) {
        // czy zmieścił się w zakresie nabieżnika? problem jest, gdy nowy drut jest wyżej,
        // wtedy pantograf odłącza się od starego, a na podniesienie do nowego potrzebuje czasu
        // korekta wysokości o nabieżnik - drut nad nabieżnikiem jest geometrycznie jakby nieco wyżej
        auto fVertical = Contact.vertical;
        fVertical += 0.15 * Contact.horizontal / Pantograph.fWidthExtra;
        if( fVertical < Pantograph.PantTraction ) {
            // gdy po korekcie jest niżej, niż poprzednio znaleziony
            // gdyby to wystarczyło, to możemy go uznać
            Pantograph.hvPowerWire = Wire; // może być
            Pantograph.PantTraction = fVertical; // na razie liniowo na nabieżniku, dokładność poprawi się później
        }
    }
}

} // namespace

// legacy method, finds and assigns traction piece to specified pantograph of provided vehicle
void
basic_cell::update_traction( TDynamicObject *Vehicle, int const Pantographindex, ai_wire::pantograph_place const &Place ) const {
    // Winger 170204 - szukanie trakcji nad pantografami
    auto pantograph = Vehicle->pants[ Pantographindex ].fParamPants;

    for( auto *traction : m_directories.traction ) {

        // the span against the pantograph, the geometry the AI uses to find the wire as well
        auto const contact = ai_wire::span_contact(
            traction->pPoint1, traction->vParametric, Place.base, Place.front, Place.up, Place.left, pantograph->fWidth );
        // jeśli tylko jest w przedziale, wyznaczyć odległość wzdłuż wektorów vUp i vLeft
        if( false == contact.within ) { continue; }
        // where the wind blows the wire to (TTraction::sway_at(), drawn so by traction.vert): the crossing moved with it,
        // against the pantograph; with no wind it is the crossing as found
        auto const swayed = ai_wire::moved( contact, traction->sway_at( contact.parameter ), Place.up, Place.left, pantograph->fWidth );
        // jeśli ponad pantografem (bo może łapać druty spod wiaduktu)
        if( false == ( swayed.vertical >= 0.0 ) ) { continue; }

        if (Global.bEnableTraction
         && swayed.vertical < pantograph->PantWys - 0.15 ) {
            // jeśli drut jest niżej niż 15cm pod ślizgiem przełączamy w tryb połamania, o ile jedzie;
            // (bEnableTraction) aby dało się jeździć na koślawych sceneriach
            // i do tego jeszcze wejdzie pod ślizg
            if( swayed.horizontal <= 0.0 ) {
                break_pantograph( *Vehicle, *pantograph, Place.base );
            }
        }
        else if( swayed.vertical < pantograph->PantTraction ) {
            // ale niżej, niż poprzednio znaleziony
            take_wire( *pantograph, traction, swayed );
        }
    }
}

// the lowest wire of the cell over the pantograph, when it's lower than the one found already
void
basic_cell::wire_above( ai_wire::pantograph_place const &Place, double const Halfwidth, found_wire &Found ) const {

    for( auto *traction : m_directories.traction ) {
        auto const contact { ai_wire::span_contact( traction->pPoint1, traction->vParametric, Place.base, Place.front, Place.up, Place.left, Halfwidth ) };
        if( false == contact.within ) { continue; }
        auto const swayed { ai_wire::moved( contact, traction->sway_at( contact.parameter ), Place.up, Place.left, Halfwidth ) };
        if( ( swayed.horizontal <= 0.0 ) && ( swayed.vertical >= 0.0 ) && ( swayed.vertical < Found.height ) ) {
            Found = { traction, swayed.vertical };
        }
    }
}

// checks whether a wire of the cell, not broken, is within reach of a pantograph at specified point
bool
basic_cell::wire_over( glm::dvec3 const &Point, glm::dvec3 const &Front, glm::dvec3 const &Up, glm::dvec3 const &Left, double const Halfwidth, double const Minheight, double const Maxheight ) const {

    return std::ranges::any_of( m_directories.traction, [ &Point, &Front, &Up, &Left, Halfwidth, Minheight, Maxheight ]( TTraction const *Traction ) {
        if( ( Traction->DamageFlag & 128 ) != 0 ) {
            // a broken wire powers nothing
            return false;
        }
        // the wire where the wind blows it to, as the pantographs meet it (update_traction()); where it hangs still without the wind
        auto const contact { ai_wire::span_contact( Traction->pPoint1, Traction->vParametric, Point, Front, Up, Left, Halfwidth ) };
        return contact.within
            && ai_wire::reaches( ai_wire::moved( contact, Traction->sway_at( contact.parameter ), Up, Left, Halfwidth ), Minheight, Maxheight );
    } );
}

// legacy method, updates sounds and polls event launchers within radius around specified point
void
basic_cell::update_events() const {

    // event launchers
    for( auto *launcher : m_eventlaunchers ) {
        glm::dvec3 campos = Global.pCamera.Pos;
        double radius = launcher->range_squared();
        if (launcher->is_train_triggered() && simulation::Train) {
            campos = simulation::Train->Dynamic()->HeadPosition();
            radius *= Timer::GetDeltaTime() * simulation::Train->Dynamic()->GetVelocity() * 0.277;
        }

        if( launcher->check_conditions()
            && ( radius < 0.0
                || glm::distance2( launcher->location(), campos ) < launcher->range_squared() ) ) {
            if( launcher->check_activation() )
                launch_event( launcher, true );
            if( launcher->check_activation_key() )
                launch_event( launcher, true );
        }
    }
}

// legacy method, updates sounds and polls event launchers within radius around specified point
void
basic_cell::update_sounds() const {

    for( auto *sound : m_sounds ) {
        sound->play_event();
    }
    // TBD, GE#670: move to sound renderer
    for( auto const *path : m_paths ) {
        // dźwięki pojazdów, również niewidocznych
        path->RenderDynSounds();
    }
}

// legacy method, triggers radio-stop procedure for all vehicles located on paths in the cell
void
basic_cell::radio_stop() const {

    for( auto const *path : m_paths ) {
        path->RadioStop();
    }
}

// legacy method, adds specified path to the list of pieces undergoing state change
bool
basic_cell::RaTrackAnimAdd( TTrack *Track ) {

    if( false == made.geometry ) {
        // nie ma animacji, gdy nie widać
        return true;
    }
    if (tTrackAnim)
        tTrackAnim->RaAnimListAdd(Track);
    else
        tTrackAnim = Track;
    return false; // będzie animowane...
}

// legacy method, updates geometry for pieces in the animation list
void
basic_cell::RaAnimate( unsigned int const Framestamp ) {

    if( tTrackAnim == nullptr
     || Framestamp == m_framestamp ) {
        // nie ma nic do animowania
        return;
    }
    tTrackAnim = tTrackAnim->RaAnimate(); // przeliczenie animacji kolejnego

    m_framestamp = Framestamp;
}

// sends content of the class to provided stream
void
basic_cell::serialize( std::ostream &Output ) const {

    // region file version 0, cell data
    // bounding area
    m_area.serialize( Output );
    // NOTE: cell activation flag is set dynamically on load
    // cell shapes
    // shape count followed by opaque shape data
    sn_utils::ls_uint32( Output, static_cast<std::uint32_t>( m_shapesopaque.size() ) );
    for( auto const &shape : m_shapesopaque ) {
        shape.serialize( Output );
    }
    // shape count followed by translucent shape data
    sn_utils::ls_uint32( Output, static_cast<std::uint32_t>( m_shapestranslucent.size() ) );
    for( auto const &shape : m_shapestranslucent ) {
        shape.serialize( Output );
    }
    // cell lines
    // line count followed by lines data
    sn_utils::ls_uint32( Output, static_cast<std::uint32_t>( m_lines.size() ) );
    for( auto const &lines : m_lines ) {
        lines.serialize( Output );
    }
}

// restores content of the class from provided stream
void
basic_cell::deserialize( std::istream &Input ) {

    // region file version 0, cell data
    // bounding area
    m_area.deserialize( Input );
    // cell shapes
    // shape count followed by opaque shape data
    // NOTE: a damaged count is cut short by the end of the data rather than followed
    auto itemcount { sn_utils::ld_uint32( Input ) };
    while( ( itemcount-- ) && ( true == Input.good() ) ) {
        m_shapesopaque.emplace_back( shape_node().deserialize( Input ) );
    }
    itemcount = sn_utils::ld_uint32( Input );
    while( ( itemcount-- ) && ( true == Input.good() ) ) {
        m_shapestranslucent.emplace_back( shape_node().deserialize( Input ) );
    }
    itemcount = sn_utils::ld_uint32( Input );
    while( ( itemcount-- ) && ( true == Input.good() ) ) {
        m_lines.emplace_back( lines_node().deserialize( Input ) );
    }
    // cell activation flag
    m_active = true == m_active || false == m_shapesopaque.empty() || false == m_shapestranslucent.empty() || false == m_lines.empty();
}

// takes over the content restored from a file into another cell, as deserialize() would have added it to this one
void
basic_cell::merge( basic_cell &&Other ) {

    m_area.center = Other.m_area.center;
    m_area.radius = std::max( m_area.radius, Other.m_area.radius );
    m_shapesopaque.insert( m_shapesopaque.end(), std::make_move_iterator( Other.m_shapesopaque.begin() ), std::make_move_iterator( Other.m_shapesopaque.end() ) );
    m_shapestranslucent.insert( m_shapestranslucent.end(), std::make_move_iterator( Other.m_shapestranslucent.begin() ), std::make_move_iterator( Other.m_shapestranslucent.end() ) );
    m_lines.insert( m_lines.end(), std::make_move_iterator( Other.m_lines.begin() ), std::make_move_iterator( Other.m_lines.end() ) );
    m_active = true == m_active || true == Other.m_active;
    Other.m_shapesopaque.clear();
    Other.m_shapestranslucent.clear();
    Other.m_lines.clear();
}

// sends content of the class in legacy (text) format to provided stream
void
basic_cell::export_as_text( std::ostream &Output ) const {

    // text format export dumps only relevant basic objects
    // sounds
    for( auto const *sound : m_sounds ) {
        sound->export_as_text( Output );
    }
}

void
basic_cell::Stretch( shape_node &Shape ) {

    m_active = true;

    // re-calculate cell radius, in case shape geometry extends outside the cell's boundaries
    m_area.radius = std::max<float>(
        m_area.radius,
	    static_cast<float>( glm::length( m_area.center - Shape.data().area.center ) + Shape.radius() ) );
}

// adds provided shape to the cell
void
basic_cell::insert( shape_node Shape, shape_spill::MergeCandidates *Candidates ) {

    Stretch( Shape );

    auto const &shapedata { Shape.data() };
    auto &shapes = shapedata.translucent ? m_shapestranslucent : m_shapesopaque;
    if( Candidates != nullptr ) {
        // the first shape of the list the loop below would merge it into
        if( auto const target { Candidates->First( shape_spill::MergeKey::Of( shapedata ), shapedata.area.center ) }; target.has_value() ) {
            auto &targetshape { shapes[ *target ] };
            targetshape.merge( Shape );
            Candidates->Move( *target, targetshape.data().area.center );
            return;
        }
        Candidates->Add( shape_spill::MergeKey::Of( shapedata ), shapedata.area.center );
        Shape.origin( m_area.center );
        shapes.emplace_back( std::move( Shape ) );
        return;
    }
    for( auto &targetshape : shapes ) {
        // try to merge shapes with matching view ranges...
        auto const &targetshapedata { targetshape.data() };
        if( shapedata.rangesquared_min == targetshapedata.rangesquared_min
         && shapedata.rangesquared_max == targetshapedata.rangesquared_max
        // ...and located close to each other (within arbitrary limit of 25m)
         && shape_spill::MergeReach( shapedata.area.center, targetshapedata.area.center )
         && ( true == targetshape.merge( Shape ) ) ) {
            // if the shape was merged there's nothing left to do
            return;
        }
    }
    // otherwise add the shape to the relevant list
    Shape.origin( m_area.center );
    shapes.emplace_back( std::move( Shape ) );
}

// adds provided lines to the cell
void
basic_cell::insert( lines_node Lines ) {

    m_active = true;

    auto const &linesdata { Lines.data() };
    for( auto &targetlines : m_lines ) {
        // try to merge shapes with matching view ranges...
        auto const &targetlinesdata { targetlines.data() };
        if( linesdata.rangesquared_min == targetlinesdata.rangesquared_min
         && linesdata.rangesquared_max == targetlinesdata.rangesquared_max
        // ...and located close to each other (within arbitrary limit of 10m)
		    // length2 is better than length for comparing because it does not require sqrt function
         && glm::length2(linesdata.area.center - targetlinesdata.area.center) < sq(10.0)
         && ( true == targetlines.merge( Lines ) ) ) {
            // if the shape was merged there's nothing left to do
            return;
        }
    }
    // otherwise add the shape to the relevant list
    Lines.origin( m_area.center );
    m_lines.emplace_back( Lines );
}

namespace {

// what's kept of the rails of the tracks (their crossings, the shapes of the blades) goes as a track with rails comes in or leaves. the
// roads streamed with the scenery come in a few times a second, and have no part in it
void forget_rails_around( TTrack const &Path ) {

    if( ( Path.iCategoryFlag & 15 ) == 1 ) {
        track_rails::forget();
    }
}

} // namespace

// adds provided path to the cell
void
basic_cell::insert( TTrack *Path ) {

    m_active = true;
    forget_rails_around( *Path );

    Path->origin( m_area.center );
    m_paths.emplace_back( Path );
    // animation hook
    Path->RaOwnerSet( this );
    // re-calculate cell radius, in case track extends outside the cell's boundaries
    m_area.radius = std::max(
        m_area.radius,
        static_cast<float>( glm::length( m_area.center - Path->location() ) + Path->radius() + 25.f ) ); // extra margin to prevent driven vehicle from flicking
}

// adds provided traction piece to the cell
void
basic_cell::insert( TTraction *Traction ) {

    m_active = true;

    Traction->origin( m_area.center );
    m_traction.emplace_back( Traction );
    // re-calculate cell bounding area, in case traction piece extends outside the cell's boundaries
    enclose_area( Traction );
}

namespace {

// the bucket of the instances an instance goes with: of its model and its skins
basic_cell::instance_bucket_key
bucket_key_of( TAnimModel const &Instance ) {

    basic_cell::instance_bucket_key key;
    key.pModel = Instance.Model();
    if( auto const *mat = Instance.Material(); mat != nullptr ) {
        for( int i = 0; i < 5; ++i ) { key.skins[i] = mat->replacable_skins[i]; }
    }
    return key;
}

} // namespace

// adds provided model instance to the cell
void
basic_cell::insert( TAnimModel *Instance ) {

    m_active = true;

    auto const flags = Instance->Flags();
    auto alpha =
        Instance->Material() != nullptr ? Instance->Material()->textures_alpha : 0x30300030;

    // assign model to appropriate render phases
    if( alpha & flags & 0x2F2F002F ) {
        // translucent pieces
        m_instancetranslucent.emplace_back( Instance );
    }
    alpha ^= 0x0F0F000F; // odwrócenie flag tekstur, aby wyłapać nieprzezroczyste
    if( alpha & flags & 0x1F1F001F ) {
        // opaque pieces
        m_instancesopaque.emplace_back( Instance );
        if( false == Instance->m_instanceable ) {
            // one drawn on its own (gfx::scene_walk::Single_Instances())
            ++m_instancechanges;
        }
        // additionally route instanceable nodes into a per-(pModel, skins) bucket so
        // the renderer can amortise material/state setup across many instances of the
        // same TModel3d AND issue a single GPU-instanced draw call per submodel.
        // Sub-bucketing on skin set ensures every batch has consistent textures —
        // instances of the same pModel with different replacable skins land in
        // different buckets and render via separate (correct) instanced draws.
        if( Instance->m_instanceable && Instance->Model() != nullptr ) {
            auto &bucket { m_instancebuckets_opaque[ bucket_key_of( *Instance ) ] };
            bucket.instances.emplace_back( Instance );
            bucket.cache->records.clear();
        }
    }
   // re-calculate cell bounding area, in case model extends outside the cell's boundaries
    enclose_area( Instance );
}

// adds provided sound instance to the cell
void
basic_cell::insert( sound_source *Sound ) {

    m_active = true;

    m_sounds.emplace_back( Sound );
    // NOTE: sound sources are virtual 'points' hence they don't ever expand cell range
}

// adds provided sound instance to the cell
void
basic_cell::insert( TEventLauncher *Launcher ) {

    m_active = true;

    m_eventlaunchers.emplace_back( Launcher );
    // re-calculate cell bounding area, in case launcher range extends outside the cell's boundaries
    enclose_area( Launcher );
}

// adds provided memory cell to the cell
void
basic_cell::insert( TMemCell *Memorycell ) {

    m_active = true;

    m_memorycells.emplace_back( Memorycell );
    // NOTE: memory cells are virtual 'points' hence they don't ever expand cell range
}

void
basic_cell::erase( TTrack *Path ) {

    // a path made ahead of the rest of the cell made in part leaves the count of those made (MakeGeometry())
    if( auto const found { std::ranges::find( m_paths, Path ) };
        ( false == made.all ) && ( static_cast<std::size_t>( found - m_paths.begin() ) < made.paths ) ) {
        --made.paths;
    }
    std::erase( m_paths, Path );
    if( tTrackAnim == Path ) {
        tTrackAnim = Path->SwitchExtension->pNextAnim;
        Path->SwitchExtension->pNextAnim = nullptr;
    }
    else {
        for( auto const *track = tTrackAnim; track != nullptr; track = track->SwitchExtension->pNextAnim ) {
            if( track->SwitchExtension->pNextAnim == Path ) {
                track->SwitchExtension->pNextAnim = Path->SwitchExtension->pNextAnim;
                Path->SwitchExtension->pNextAnim = nullptr;
                break;
            }
        }
    }
    Path->RaOwnerSet( nullptr );
    // NOTE: the bounding area of the cell isn't shrunk here, it only ever grows. too large an area costs some culling and nothing
    // else, as what's still in the cell stays inside it. it can't be worked out again from the nodes the cell holds: the shapes
    // let go of (basic_section::ReleaseShapes()), streamed or not made yet (the blocks of the cache of the shapes) stretched it too,
    // and aren't there to be counted
}

void
basic_cell::unregister_end( TTrack *Path ) {

    forget_rails_around( *Path );
    std::erase( m_directories.paths, Path );
}

// removes provided model instance from the cell
void
basic_cell::erase( TAnimModel *Instance ) {

    auto const flags = Instance->Flags();
    auto alpha =
        Instance->Material() != nullptr ? Instance->Material()->textures_alpha : 0x30300030;

    if( alpha & flags & 0x2F2F002F ) {
        // instance has translucent pieces
        std::erase( m_instancetranslucent, Instance );
    }
    alpha ^= 0x0F0F000F; // odwrócenie flag tekstur, aby wyłapać nieprzezroczyste
    if( alpha & flags & 0x1F1F001F ) {
        // instance has opaque pieces
        if( false == Instance->m_instanceable ) {
            ++m_instancechanges;
        }
        std::erase( m_instancesopaque, Instance );
        // also remove from the per-(pModel, skins) instance bucket if present.
        // NOTE: searched by pointer rather than by key: the instance may have lost its instanceable
        // status or changed its skins since it was inserted, which would leave a dangling pointer behind
        // only the records of the bucket it was in are made again
        std::erase_if( m_instancebuckets_opaque, [ Instance ]( instance_bucketdata_map::value_type &Entry ) {
            auto &bucket { Entry.second };
            if( std::erase( bucket.instances, Instance ) > 0 ) {
                bucket.cache->records.clear();
            }
            return bucket.instances.empty(); } );
    }
    // NOTE: the bounding area of the cell isn't shrunk here, it only ever grows. too large an area costs some culling and nothing
    // else, as what's still in the cell stays inside it. it can't be worked out again from the nodes the cell holds: the shapes
    // let go of (basic_section::ReleaseShapes()), streamed or not made yet (the blocks of the cache of the shapes) stretched it too,
    // and aren't there to be counted
}

// removes provided memory cell from the cell
void
basic_cell::erase( TMemCell const *Memorycell ) {

    std::erase( m_memorycells, Memorycell );
}

void
basic_cell::erase( TTraction *Traction ) {

    std::erase( m_traction, Traction );
}

void
basic_cell::unregister_end( TTraction *Traction ) {

    std::erase( m_directories.traction, Traction );
}

void
basic_cell::erase( TEventLauncher *Launcher ) {

    std::erase( m_eventlaunchers, Launcher );
}

void
basic_cell::erase( sound_source *Sound ) {

    std::erase( m_sounds, Sound );
}

// registers provided path in the lookup directory of the cell
void
basic_cell::register_end( TTrack *Path ) {

    forget_rails_around( *Path );
    m_directories.paths.emplace_back( Path );
    // eliminate potential duplicates
    auto const duplicates { std::ranges::unique( m_directories.paths ) };
    m_directories.paths.erase( duplicates.begin(), duplicates.end() );
}

// registers provided traction piece in the lookup directory of the cell
void
basic_cell::register_end( TTraction *Traction ) {

    m_directories.traction.emplace_back( Traction );
    // eliminate potential duplicates
    auto const duplicates { std::ranges::unique( m_directories.traction ) };
    m_directories.traction.erase( duplicates.begin(), duplicates.end() );
}

// find a vehicle located nearest to specified point, within specified radius, optionally ignoring vehicles without drivers. reurns: located vehicle and distance
std::tuple<TDynamicObject *, float>
basic_cell::find( glm::dvec3 const &Point, float const Radius, bool const Onlycontrolled, bool const Findbycoupler ) const {

    TDynamicObject *vehiclenearest { nullptr };
    float leastdistance { std::numeric_limits<float>::max() };
    float distance;
    float const distancecutoff { Radius * Radius }; // we'll ignore vehicles farther than this

    for( auto const *path : m_paths ) {
        for( auto *vehicle : path->Dynamics ) {
            if( true == Onlycontrolled
             && vehicle->Mechanik == nullptr ) {
                continue;
            }
            if( false == Findbycoupler ) {
                // basic search, checks vehicles' center points
                distance = static_cast<float>( glm::length2( glm::dvec3{ vehicle->GetPosition() } - Point ) );
            }
            else {
                // alternative search, checks positions of vehicles' couplers
                distance = static_cast<float>( std::min(
                    glm::length2( glm::dvec3{ vehicle->HeadPosition() } - Point ),
                    glm::length2( glm::dvec3{ vehicle->RearPosition() } - Point ) ) );
            }
            if( distance > distancecutoff
             || distance > leastdistance ){
                continue;
            }
            std::tie( vehiclenearest, leastdistance ) = std::tie( vehicle, distance );
        }
    }
    return { vehiclenearest, leastdistance };
}

// finds a path with one of its ends located in specified point. returns: located path and id of the matching endpoint
std::tuple<TTrack *, int>
basic_cell::find( glm::dvec3 const &Point, TTrack const *Exclude ) const {
    int endpointid;

    for( auto *path : m_directories.paths ) {

        if( path == Exclude ) { continue; }

        endpointid = path->TestPoint( &Point );
        if( endpointid >= 0 ) {

            return { path, endpointid };
        }
    }
    return { nullptr, -1 };
}

// finds a traction piece with one of its ends located in specified point. returns: located traction piece and id of the matching endpoint
std::tuple<TTraction *, int>
basic_cell::find( glm::dvec3 const &Point, TTraction const *Exclude ) const {

    int endpointid;

    for( auto *traction : m_directories.traction ) {

        if( traction == Exclude ) { continue; }

        endpointid = traction->TestPoint( Point );
        if( endpointid >= 0 ) {

            return { traction, endpointid };
        }
    }
    return { nullptr, -1 };
}

// finds a traction piece located nearest to specified point, sharing section with specified other piece and powered in specified direction. returns: located traction piece
std::tuple<TTraction *, int, float>
basic_cell::find( glm::dvec3 const &Point, TTraction const *Other, int const Currentdirection ) const {

    TTraction
        *tractionnearest { nullptr };
    float distance;
    float distancenearest { std::numeric_limits<float>::max() };
    int endpoint;
    int endpointnearest { -1 };

    for( auto *traction : m_directories.traction ) {

        if( traction == Other
         || traction->psSection != Other->psSection
         || traction == Other->hvNext[0]
         || traction == Other->hvNext[1] ) {
            // ignore pieces from different sections, and ones connected to the other piece
            continue;
        }
        endpoint = glm::dot(traction->vParametric, Other->vParametric) >= 0.0 ? Currentdirection ^ 1 : Currentdirection;
        if( traction->psPower[endpoint] == nullptr
         || traction->fResistance[endpoint] < 0.0 ) {
            continue;
        }
        distance = static_cast<float>( glm::length2( traction->location() - Point ) );
        if( distance < distancenearest ) {
            std::tie( tractionnearest, endpointnearest, distancenearest ) = std::tie( traction, endpoint, distance );
        }
    }
    return { tractionnearest, endpointnearest, distancenearest };
}

// sets center point of the section
void
basic_cell::center( glm::dvec3 Center ) {

    m_area.center = Center;
    // NOTE: we should also update origin point for the contained nodes, but in practice we can skip this
    // as all nodes will be added only after the proper center point was set, and won't change
}

// generates renderable version of held non-instanced geometry
void
basic_cell::create_geometry( gfx::geometrybank_handle const &Bank, gfx::geometrybank_handle const &shapeBank ) {

    MakeGeometry( Bank, shapeBank, std::chrono::steady_clock::time_point::max() );
}

bool
basic_cell::MakeGeometry( gfx::geometrybank_handle const &Bank, gfx::geometrybank_handle const &shapeBank, std::chrono::steady_clock::time_point const Deadline ) {

    if( made.all ) { return true; }
    if( false == m_active ) {
        // nothing to do here; what comes to the cell later makes its own geometry
        made.all = true;
        return true;
    }

    if( false == made.shapes ) {
        made.shapes = true;
        if( true == ClassicGrassClumps::Wanted() ) {
            TakeGrassClumps();
        }
        for( auto &shape : m_shapesopaque )      { shape.create_geometry( shapeBank ); }
        for( auto &shape : m_shapestranslucent ) { shape.create_geometry( shapeBank ); }
    }
    // the paths in their order, each once; a path counts among those made from the moment it's begun (PathMade())
    auto const paced { Deadline != std::chrono::steady_clock::time_point::max() };
    while( made.paths < m_paths.size() ) {
        auto *path { m_paths[ made.paths ] };
        // made a little at a time: what the planning of its rails takes from the tracks around it first, a piece a call
        while( paced && track_rails::PlanAheadStep( *path ) ) {
            if( std::chrono::steady_clock::now() >= Deadline ) {
                return false;
            }
        }
        ++made.paths;
        path->create_geometry( Bank );
        if( ( made.paths < m_paths.size() ) && paced && ( std::chrono::steady_clock::now() >= Deadline ) ) {
            return false;
        }
    }
    for( auto *traction : m_traction )       { traction->create_geometry( Bank ); }
    for( auto &lines : m_lines )             { lines.create_geometry( Bank ); }
    // arrange content by assigned materials to minimize state switching
    std::sort(
        std::begin( m_paths ), std::end( m_paths ),
        TTrack::sort_by_material );

    made.geometry = true; // helper for legacy animation code, get rid of it after refactoring
    made.all = true;
    return true;
}

namespace {

// lets go of the geometry of a shape or lines let go of (owned_nodes::Drop())
void
eraseGeometry( gfx::geometry_handle const &Geometry ) {

    GfxRenderer->Erase( Geometry );
}

// the geometry of the nodes which have none yet made in the Bank
template <class Node_>
void
makeLateNodes( std::vector<Node_> &Nodes, gfx::geometrybank_handle const &Bank ) {

    for( auto &node : Nodes ) {
        if( node.data().geometry == null_handle && false == node.data().vertices.empty() ) {
            node.create_geometry( Bank );
        }
    }
}

// whether a shape of a cell may merge into the Target: the same ranges, close to each other (basic_cell::insert())
bool
cellShapesJoin( shape_node::shapenode_data const &Target, shape_node::shapenode_data const &Shape ) {

    return Shape.rangesquared_min == Target.rangesquared_min
        && Shape.rangesquared_max == Target.rangesquared_max
        && shape_spill::MergeReach( Shape.area.center, Target.area.center );
}

// whether lines of a cell may merge into the Target: the same ranges, within 10 m (basic_cell::insert())
bool
cellLinesJoin( lines_node::linesnode_data const &Target, lines_node::linesnode_data const &Lines ) {

    return Lines.rangesquared_min == Target.rangesquared_min
        && Lines.rangesquared_max == Target.rangesquared_max
        && glm::length2( Lines.area.center - Target.area.center ) < sq( 10.0 );
}

} // namespace

std::size_t
basic_cell::DropOwned( std::uint32_t const Owner ) {

    return owned_nodes::Drop( m_shapesopaque, Owner, eraseGeometry ) + owned_nodes::Drop( m_shapestranslucent, Owner, eraseGeometry )
         + owned_nodes::Drop( m_lines, Owner, eraseGeometry );
}

void
basic_cell::Adopt( std::uint32_t const From, std::uint32_t const To ) {

    owned_nodes::Adopt( m_shapesopaque, From, To, cellShapesJoin );
    owned_nodes::Adopt( m_shapestranslucent, From, To, cellShapesJoin );
    owned_nodes::Adopt( m_lines, From, To, cellLinesJoin );
}

void
basic_cell::MakeLateGeometry( gfx::geometrybank_handle const &Bank, gfx::geometrybank_handle const &shapeBank ) {

    // the shapes are made first, the lines last (MakeGeometry())
    if( made.shapes || made.all ) {
        makeLateNodes( m_shapesopaque, shapeBank );
        makeLateNodes( m_shapestranslucent, shapeBank );
    }
    if( made.all ) {
        makeLateNodes( m_lines, Bank );
    }
}

bool
basic_cell::PathMade( TTrack const &Path ) const {

    if( made.all ) { return true; }
    auto const found { std::ranges::find( m_paths, &Path ) };
    // a path the cell doesn't hold goes by the cell, as GeometryMadeAt() does
    return ( found == m_paths.end() ) || ( static_cast<std::size_t>( found - m_paths.begin() ) < made.paths );
}

namespace {

// the kind of the clumps of grass a shape may hold, by its material: gfx::ModelKind()
int
clumpKind( shape_node const &shape ) {

    auto const *material { ( shape.data().material != null_handle ) ? GfxRenderer->Material( shape.data().material ) : nullptr };
    if( material == nullptr ) { return -1; }
    auto name { material->GetName() };
    std::ranges::transform( name, name.begin(), []( unsigned char const Character ) { return static_cast<char>( std::tolower( Character ) ); } );
    return gfx::ModelKind( name );
}

// the planes of the clumps of grass of the shape moved into planes, one shape for each square of the clumps, drawn beyond the reach
// of the blades (scene_walk), and the places of the clumps kept. returns: whether the shape has nothing left
bool
takeClumpsOf( shape_node &shape, std::vector<shape_node> &planes ) {

    auto const kind { clumpKind( shape ) };
    if( kind < 0 ) { return false; }
    auto parts { shape.SplitOff( [ kind ]( world_vertex const *triangle ) -> std::optional<std::int64_t> {
        auto const plane { ClassicGrassClumps::PlaneOf( triangle ) };
        if( false == plane.has_value() ) { return std::nullopt; }
        GrassClumps().Add( plane->foot, kind );
        return ClassicGrassClumps::Square( plane->foot ); } ) };
    if( true == parts.empty() ) { return false; }
    for( auto &part : parts ) {
        part.ClumpPlanes();
        planes.push_back( std::move( part ) );
    }
    return shape.data().vertices.empty();
}

} // namespace

void
basic_cell::TakeGrassClumps() {

    for( auto *shapes : { &m_shapesopaque, &m_shapestranslucent } ) {
        std::vector<shape_node> planes;
        std::vector<std::size_t> emptied;
        for( std::size_t index = 0; index < shapes->size(); ++index ) {
            if( takeClumpsOf( ( *shapes )[ index ], planes ) ) {
                emptied.push_back( index );
            }
        }
        for( auto const index : emptied | std::views::reverse ) {
            shapes->erase( shapes->begin() + static_cast<std::ptrdiff_t>( index ) );
        }
        std::ranges::move( planes, std::back_inserter( *shapes ) );
    }
}

void basic_cell::create_map_geometry(std::vector<gfx::basic_vertex> &Bank, const gfx::geometrybank_handle Extra) const
{
    if (!m_active)
        return;

    for (auto *path : m_paths)
		path->create_map_geometry(Bank, Extra);
}

void basic_cell::get_map_active_paths(map_colored_paths &handles) const
{
	for (auto const *path : m_paths)
		path->get_map_active_paths(handles);
}

glm::vec3 basic_cell::find_nearest_track_point(const glm::dvec3 &pos) const
{
	float minDistance = std::numeric_limits<float>::max();
	TTrack const *nearest = nullptr;
	glm::vec3 point;

	for (auto const *path : m_paths) {
		glm::dvec3 ep = path->get_nearest_point(pos);

		auto const dist2 = static_cast<float>(glm::distance2(ep, pos));
		if (dist2 < minDistance) {
			point = ep;
			minDistance = dist2;
			nearest = path;
		}
	}

	if (!nearest)
		return glm::vec3(NAN);
	return point;
}

// executes event assigned to specified launcher
void
basic_cell::launch_event( TEventLauncher const *Launcher, bool local_only ) const {
	WriteLog( "Eventlauncher: " + Launcher->name() );
	if (!local_only) {
		if( Launcher->first_event() ) {
			simulation::Events.AddToQuery( Launcher->first_event(), nullptr );
		}
	} else {
        command_relay commandrelay;
        if (Global.shiftState && Launcher->second_event() != nullptr)
			commandrelay.post(user_command::queueevent, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &Launcher->second_event()->name());
		else if (Launcher->first_event())
			commandrelay.post(user_command::queueevent, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &Launcher->first_event()->name());
	}
}

// adjusts cell bounding area to enclose specified node
void
basic_cell::enclose_area( scene::basic_node *Node ) {

    m_area.radius = std::max(
        m_area.radius,
        static_cast<float>( glm::length( m_area.center - Node->location() ) + Node->radius() ) );
}
// potentially activates event handler with the same name as provided node, and within handler activation range
void
basic_section::on_click( TAnimModel const *Instance ) {

    cell( Instance->location() ).on_click( Instance );
}

// legacy method, finds and assigns traction piece(s) to pantographs of provided vehicle
void
basic_section::update_traction( TDynamicObject *Vehicle, int const Pantographindex, ai_wire::pantograph_place const &Place ) const {

    auto const radius { EU07_CELLSIZE * 0.5 }; // redius around point of interest

    for( auto const &cell : m_cells ) {
        // we reject early cells which aren't within our area of interest
        if( glm::length2( cell.area().center - Place.base ) < sq(cell.area().radius + radius) ) {
            cell.update_traction( Vehicle, Pantographindex, Place );
        }
    }
}

// the lowest wire of the section's cells around the pantograph over it, when it's lower than the one found already
void
basic_section::wire_above( ai_wire::pantograph_place const &Place, double const Halfwidth, found_wire &Found ) const {

    auto const radius { EU07_CELLSIZE * 0.5 }; // the same area of interest the pantographs look for their wire in

    for( auto const &cell : m_cells ) {
        if( glm::length2( cell.area().center - Place.base ) < sq( cell.area().radius + radius ) ) {
            cell.wire_above( Place, Halfwidth, Found );
        }
    }
}

// checks whether a wire of the section's cells around specified point is within reach of a pantograph at the point
bool
basic_section::wire_over( glm::dvec3 const &Point, glm::dvec3 const &Front, glm::dvec3 const &Up, glm::dvec3 const &Left, double const Halfwidth, double const Minheight, double const Maxheight ) const {

    auto const radius { EU07_CELLSIZE * 0.5 }; // the same area of interest the pantographs look for their wire in

    return std::ranges::any_of( m_cells, [ &Point, &Front, &Up, &Left, Halfwidth, Minheight, Maxheight, radius ]( basic_cell const &Cell ) {
        // we reject early cells which aren't within our area of interest
        return glm::length2( Cell.area().center - Point ) < sq( Cell.area().radius + radius )
            && Cell.wire_over( Point, Front, Up, Left, Halfwidth, Minheight, Maxheight );
    } );
}

// legacy method, polls event launchers within radius around specified point
void
basic_section::update_events( glm::dvec3 const &Location, float const Radius ) const {

    for( auto const &cell : m_cells ) {

        if( glm::length2( cell.area().center - Location ) < sq(cell.area().radius + Radius) ) {
            // we reject cells which aren't within our area of interest
            cell.update_events();
        }
    }
}

// legacy method, updates sounds within radius around specified point
void
basic_section::update_sounds( glm::dvec3 const &Location, float const Radius ) const {

    for( auto const &cell : m_cells ) {

        if( glm::length2( cell.area().center - Location ) < sq(cell.area().radius + Radius) ) {
            // we reject cells which aren't within our area of interest
            cell.update_sounds();
        }
    }
}

// legacy method, triggers radio-stop procedure for all vehicles in 2km radius around specified location
void
basic_section::radio_stop( glm::dvec3 const &Location, float const Radius ) const {

    for( auto const &cell : m_cells ) {

        if( glm::length2( cell.area().center - Location ) < sq(cell.area().radius + Radius) ) {
            // we reject cells which aren't within our area of interest
            cell.radio_stop();
        }
    }
}

// sends content of the class to provided stream
void
basic_section::serialize( std::ostream &Output ) const {

    auto const sectionstartpos { Output.tellp() };

    // region file version 0, section data
    // section size
    sn_utils::ls_uint32( Output, 0 );
    // bounding area
    m_area.serialize( Output );
    // section shapes: shape count followed by shape data
    sn_utils::ls_uint32( Output, static_cast<std::uint32_t>( m_shapes.size() ) );
    for( auto const &shape : m_shapes ) {
        shape.serialize( Output );
    }
    // partitioned data
    for( auto const &cell : m_cells ) {
        cell.serialize( Output );
    }
    // all done; calculate and record section size
    auto const sectionendpos { Output.tellp() };
    Output.seekp( sectionstartpos );
    sn_utils::ls_uint32( Output, static_cast<uint32_t>( sizeof(uint32_t) + (sectionendpos - sectionstartpos) ) );
    Output.seekp( sectionendpos );
}

// restores content of the class from provided stream
void
basic_section::deserialize( std::istream &Input ) {

    // region file version 0, section data
    // bounding area
    m_area.deserialize( Input );
    // section shapes: shape count followed by shape data
    auto shapecount { sn_utils::ld_uint32( Input ) };
    while( ( shapecount-- ) && ( true == Input.good() ) ) {
        m_shapes.emplace_back( shape_node().deserialize( Input ) );
    }
    // partitioned data
    for( auto &cell : m_cells ) {
        cell.deserialize( Input );
    }
}

// takes over the content restored from a file into another section, as deserialize() would have added it to this one
void
basic_section::merge( basic_section &&Other ) {

    m_area.center = Other.m_area.center;
    m_area.radius = std::max( m_area.radius, Other.m_area.radius );
    note_radius( m_area.radius );
    m_shapes.insert( m_shapes.end(), std::make_move_iterator( Other.m_shapes.begin() ), std::make_move_iterator( Other.m_shapes.end() ) );
    Other.m_shapes.clear();
    for( std::size_t index { 0 }; index < m_cells.size(); ++index ) {
        m_cells[ index ].merge( std::move( Other.m_cells[ index ] ) );
    }
}

// sends content of the class in legacy (text) format to provided stream
void
basic_section::export_as_text( std::ostream &Output ) const {

    // text format export dumps only relevant basic objects from non-empty cells
    for( auto const &cell : m_cells ) {
        cell.export_as_text( Output );
    }
}

namespace {

// whether the shape goes to a cell of its section: small, translucent or not always visible shapes are placed in the sub-cells
bool
goesToCell( shape_node::shapenode_data const &Shape ) {

    return true == Shape.translucent
        || Shape.rangesquared_max <= 90000.0
        || Shape.rangesquared_min > 0.0;
}

} // namespace

void
basic_section::Stretch( shape_node &Shape ) {

    // re-calculate section radius, in case shape geometry extends outside the section's boundaries
    m_area.radius = std::max<float>(
        m_area.radius,
	    static_cast<float>( glm::length( m_area.center - Shape.data().area.center ) + Shape.radius() ) );
    note_radius( m_area.radius );
}

// adds provided shape to the section
void
basic_section::insert( shape_node Shape ) {

    std::vector<shape_spill::MergeCandidates> noCandidates;
    insert( std::move( Shape ), noCandidates );
}

void
basic_section::insert( shape_node Shape, std::vector<shape_spill::MergeCandidates> &Candidates ) {

    auto const &shapedata = Shape.data();

    Stretch( Shape );

    if( goesToCell( shapedata ) ) {
        // small, translucent or not always visible shapes are placed in the sub-cells
        auto &target { cell( shapedata.area.center ) };
        auto const list { 2 * static_cast<std::size_t>( &target - m_cells.data() ) + ( shapedata.translucent ? 1 : 0 ) };
        target.insert( std::move( Shape ), list < Candidates.size() ? &Candidates[ list ] : nullptr );
    }
    else if( Candidates.size() > 2 * m_cells.size() ) {
        // large, opaque shapes are placed on section level, merged into the first shape the loop below would merge them into
        auto &candidates { Candidates[ 2 * m_cells.size() ] };
        if( auto const target { candidates.First( shape_spill::MergeKey::OfSection( shapedata ), shapedata.area.center ) }; target.has_value() ) {
            m_shapes[ *target ].merge( Shape );
            return;
        }
        candidates.Add( shape_spill::MergeKey::OfSection( shapedata ), shapedata.area.center );
        Shape.origin( m_area.center );
        m_shapes.emplace_back( std::move( Shape ) );
    }
    else {
        // large, opaque shapes are placed on section level
        for( auto &shape : m_shapes ) {
            // check first if the shape can't be merged with one of the shapes already present in the section
            if( true == shape.merge( Shape ) ) {
                // if the shape was merged there's nothing left to do
                return;
            }
        }
        // otherwise add the shape to the section's list
        Shape.origin( m_area.center );
        m_shapes.emplace_back( std::move( Shape ) );
    }
}

void
basic_section::Spill( shape_node &Shape, shape_spill::Spill &File ) {

    Stretch( Shape );
    auto const &data { Shape.data() };
    shape_spill::Record record;
    record.material = data.material;
    record.translucent = data.translucent;
    if( goesToCell( data ) ) {
        auto &target { cell( data.area.center ) };
        target.Stretch( Shape );
        record.cell = static_cast<std::uint32_t>( &target - m_cells.data() );
    }
    record.place = File.Add( Shape.Name(), data );
    spilledShapes.push_back( record );
}

bool
basic_section::Unspill( shape_spill::Spill const &File ) {

    // the shapes a shape coming to a cell may merge into, found among those near it rather than by going through the lists of the
    // cell, with those the lists hold already
    std::vector<shape_spill::MergeCandidates> candidates( 2 * m_cells.size() );
    // and the section's own, which merge whatever their places
    auto &own { candidates.emplace_back( false ) };
    for( auto const &shape : m_shapes ) {
        own.Add( shape_spill::MergeKey::OfSection( shape.data() ), shape.data().area.center );
    }
    for( std::size_t index = 0; index < m_cells.size(); ++index ) {
        for( auto const &shape : m_cells[ index ].m_shapesopaque ) {
            candidates[ 2 * index ].Add( shape_spill::MergeKey::Of( shape.data() ), shape.data().area.center );
        }
        for( auto const &shape : m_cells[ index ].m_shapestranslucent ) {
            candidates[ 2 * index + 1 ].Add( shape_spill::MergeKey::Of( shape.data() ), shape.data().area.center );
        }
    }
    for( auto const &record : spilledShapes ) {
        std::string name;
        shape_node::shapenode_data data;
        if( false == File.Read( record.place, name, data ) ) { return false; }
        shape_node shape;
        shape.Unspill( std::move( name ), std::move( data ) );
        insert( std::move( shape ), candidates );
    }
    return true;
}

// adds provided lines to the section
void
basic_section::insert( lines_node const &Lines ) {

    cell( Lines.data().area.center ).insert( Lines );
}

// find a vehicle located nearest to specified point, within specified radius, optionally ignoring vehicles without drivers. reurns: located vehicle and distance
std::tuple<TDynamicObject *, float>
basic_section::find( glm::dvec3 const &Point, float const Radius, bool const Onlycontrolled, bool const Findbycoupler ) const {

    // go through sections within radius of interest, and pick the nearest candidate
    TDynamicObject *vehiclefound;
    TDynamicObject *vehiclenearest { nullptr };
    float distancefound;
    float distancenearest { std::numeric_limits<float>::max() };

    for( auto &cell : m_cells ) {
        // we reject early cells which aren't within our area of interest
        if( glm::length2( cell.area().center - Point ) > sq(cell.area().radius + Radius) ) {
            continue;
        }
        std::tie( vehiclefound, distancefound ) = cell.find( Point, Radius, Onlycontrolled, Findbycoupler );
        if( vehiclefound != nullptr
         && distancefound < distancenearest ) {

            std::tie( vehiclenearest, distancenearest ) = std::tie( vehiclefound, distancefound );
        }
    }
    return { vehiclenearest, distancenearest };
}

// finds a path with one of its ends located in specified point. returns: located path and id of the matching endpoint
std::tuple<TTrack *, int>
basic_section::find( glm::dvec3 const &Point, TTrack const *Exclude ) {

    return cell( Point ).find( Point, Exclude );
}

// finds a traction piece with one of its ends located in specified point. returns: located traction piece and id of the matching endpoint
std::tuple<TTraction *, int>
basic_section::find( glm::dvec3 const &Point, TTraction const *Exclude ) {

    return cell( Point ).find( Point, Exclude );
}

// finds a traction piece located nearest to specified point, sharing section with specified other piece and powered in specified direction. returns: located traction piece
std::tuple<TTraction *, int, float>
basic_section::find( glm::dvec3 const &Point, TTraction const *Other, int const Currentdirection ) const {

    // go through sections within radius of interest, and pick the nearest candidate
    TTraction *tractionfound;
    TTraction *tractionnearest { nullptr };
    float distancefound;
    float distancenearest { std::numeric_limits<float>::max() };
    int endpointfound;
    int endpointnearest { -1 };

    auto const radius { 0.0 }; // { EU07_CELLSIZE * 0.5 }; // experimentally limited, check if it has any negative effect

    for( auto &cell : m_cells ) {
        // we reject early cells which aren't within our area of interest
        if( glm::length2( cell.area().center - Point ) > sq(cell.area().radius + radius) ) {
            continue;
        }
        std::tie( tractionfound, endpointfound, distancefound ) = cell.find( Point, Other, Currentdirection );
        if( tractionfound != nullptr
         && distancefound < distancenearest ) {

            std::tie( tractionnearest, endpointnearest, distancenearest ) = std::tie( tractionfound, endpointfound, distancefound );
        }
    }
    return { tractionnearest, endpointnearest, distancenearest };
}

// sets center point of the section
void
basic_section::center( glm::dvec3 Center ) {

    m_area.center = Center;
    note_radius( m_area.radius );
    // set accordingly center points of the section's partitioning cells
    // NOTE: we should also update origin point for the contained nodes, but in practice we can skip this
    // as all nodes will be added only after the proper center point was set, and won't change
    auto const centeroffset = -( EU07_SECTIONSIZE / EU07_CELLSIZE / 2 * EU07_CELLSIZE ) + EU07_CELLSIZE / 2;
    // on a curved body the cells are laid out in the local axes of the body at the middle of the section (its tile), and in the axes of
    // the scenery in a section of its plane (KeepFlat())
    auto const tiled { sections_on_tiles() && false == flatOnBody };
    auto const toworld { tiled ? glm::transpose( world_geometry::local_frame( world_geometry::current_body(), Center ) ) : glm::dmat3 { 1.0 } };
    glm::dvec3 sectioncornercenter { m_area.center + glm::dvec3{ centeroffset, 0, centeroffset } };
    auto row { 0 };
    auto column { 0 };
    for( auto &cell : m_cells ) {
        if( tiled ) {
            cell.center( m_area.center + toworld * glm::dvec3 { centeroffset + column * EU07_CELLSIZE, 0.0, centeroffset + row * EU07_CELLSIZE } );
        }
        else {
            cell.center( sectioncornercenter + glm::dvec3{ column * EU07_CELLSIZE, 0.0, row * EU07_CELLSIZE } );
        }
        if( ++column >= EU07_SECTIONSIZE / EU07_CELLSIZE ) {
            ++row;
            column = 0;
        }
    }
}

void
basic_section::PlaceOnBody( world_geometry::block_frame const &Frame ) {

    bodyFrame = Frame;
    m_area.center = Frame.point( m_area.center );
    for( auto &cell : m_cells ) {
        cell.center( Frame.point( cell.m_area.center ) );
    }
}

// generates renderable version of held non-instanced geometry
void
basic_section::create_geometry() {

    MakeGeometry( std::chrono::steady_clock::time_point::max() );
}

bool
basic_section::MakeGeometry( std::chrono::steady_clock::time_point const Deadline ) {

    MakeShapeGeometry();
    // the cells in their order, each once; a cell is left made in part when the Deadline passes in it (basic_cell::MakeGeometry()),
    // and the next call goes on where this one stopped. a cell counts among those made from the moment it's begun (GeometryMadeAt())
    if( ( cellsMade > 0 ) && ( false == m_cells[ cellsMade - 1 ].MakeGeometry( m_geometrybank, ShapeBank(), Deadline ) ) ) {
        return false;
    }
    while( cellsMade < m_cells.size() ) {
        auto &cell { m_cells[ cellsMade ] };
        ++cellsMade;
        if( false == cell.MakeGeometry( m_geometrybank, ShapeBank(), Deadline ) ) {
            return false;
        }
        if( ( Deadline != std::chrono::steady_clock::time_point::max() ) && ( std::chrono::steady_clock::now() >= Deadline ) ) {
            break;
        }
    }
    return cellsMade == m_cells.size();
}

std::size_t
basic_section::DropOwned( std::uint32_t const Owner ) {

    auto dropped { owned_nodes::Drop( m_shapes, Owner, eraseGeometry ) };
    for( auto &cell : m_cells ) {
        dropped += cell.DropOwned( Owner );
    }
    return dropped;
}

void
basic_section::Adopt( std::uint32_t const From, std::uint32_t const To ) {

    // the large shapes of the section merge into any they can (insert())
    owned_nodes::Adopt( m_shapes, From, To, []( shape_node::shapenode_data const &, shape_node::shapenode_data const & ) { return true; } );
    for( auto &cell : m_cells ) {
        cell.Adopt( From, To );
    }
}

void
basic_section::MakeLateGeometry() {

    if( false == m_geometrycreated ) { return; }
    makeLateNodes( m_shapes, ShapeBank() );
    for( std::size_t index = 0; index < cellsMade; ++index ) {
        m_cells[ index ].MakeLateGeometry( m_geometrybank, ShapeBank() );
    }
}

void
basic_section::MakeShapeGeometry() {

    // this is the first thing done with a section about to be drawn or modified, which makes it the moment for the geometry kept in
    // the region file and in binary terrain files to arrive
    load_region_blocks();
    if( false == m_terrain.empty() ) {
        load_terrain();
    }

    if( false == m_geometrycreated ) {
        // mark it done for future checks
        m_geometrycreated = true;

        // since sections can be empty, we're doing lazy initialization of the geometry bank, when something may actually use it
        if( m_geometrybank == null_handle ) {
            m_geometrybank = GfxRenderer->Create_Bank();
        }
        // the shapes made of a block which holds them whole come in the compact layout whatever the renderer keeps (world.terrain)
        if( ( shapeBank == null_handle ) && ( shape_node::CompactGeometry() || ( shapeBlock.has_value() && shapeBlock->whole ) ) ) {
            shapeBank = GfxRenderer->Create_Bank();
        }

        CreateShapesFromBlock();
        for( auto &shape : m_shapes ) {
            shape.create_geometry( ShapeBank() );
        }
    }
}

std::vector<shape_node *>
basic_section::ShapesInOrder() {

    std::vector<shape_node *> shapes;
    for( auto &shape : m_shapes ) {
        shapes.push_back( &shape );
    }
    for( auto &cell : m_cells ) {
        if( false == cell.m_active ) { continue; }
        for( auto &shape : cell.m_shapesopaque ) {
            shapes.push_back( &shape );
        }
        for( auto &shape : cell.m_shapestranslucent ) {
            shapes.push_back( &shape );
        }
    }
    return shapes;
}

namespace {

static_assert( EU07_SECTIONTILELEVEL == 14, "the blocks of the cache of the shapes are kept under the tiles of the sections (scene/shapeblocks.cpp)" );

// the name of the material, as the blocks of the cache of the shapes keep it
std::string
materialName( material_handle const Material ) {

    return ( Material != null_handle ? GfxRenderer->Material( Material )->GetName() : std::string {} );
}

// the name of the material of the shape, as the blocks of the cache of the shapes keep it
std::string
shapeMaterial( shape_node const &Shape ) {

    return materialName( Shape.data().material );
}

// what the shape is made of, as the blocks of the cache of the shapes keep it (its vertices, their user data and its origin hashed)
shape_blocks::ShapeSource
shapeSource( shape_node const &Shape ) {

    auto const &data { Shape.data() };
    return {
        shapeMaterial( Shape ),
        static_cast<std::uint32_t>( data.vertices.size() ),
        data.translucent,
        false == data.userdata.empty(),
        shape_blocks::SourceHash( data.vertices, data.userdata, data.origin ) };
}

// whether the block was made of the shapes loaded, in their order
bool
blockMatches( shape_blocks::SectionBlock const &Block, std::vector<shape_node *> const &Shapes, shape_blocks::Reader const &Reader ) {

    if( Block.shapes.size() != Shapes.size() ) { return false; }
    std::vector<shape_blocks::ShapeSource> sources;
    sources.reserve( Shapes.size() );
    for( auto const *shape : Shapes ) {
        sources.emplace_back( shapeSource( *shape ) );
    }
    return shape_blocks::BlockMatches( Block, sources, Reader );
}

} // namespace

void
basic_section::CreateShapesFromBlock() {

    if( false == shapeBlock.has_value() ) { return; }
    auto const source { std::move( *shapeBlock ) };
    shapeBlock.reset();
    if( source.whole ) {
        RestoreShapes( source );
        return;
    }
    if( false == shape_node::CompactGeometry() ) { return; }

    auto const start { std::chrono::steady_clock::now() };
    shape_blocks::SectionBlock block;
    if(std::string reason; false == source.reader->Read( source.tile, block, reason ) ) {
        // a block the file says it has, which can't be read: the file is damaged. the shapes are made as always
        if(static std::atomic<bool> told { false }; false == told.exchange( true ) ) {
            WriteLog( "Shape cache: a block can't be read (" + reason + "), the shapes of its section are made from the scenery" );
        }
        return;
    }
    auto const shapes { ShapesInOrder() };
    if( false == blockMatches( block, shapes, *source.reader ) ) { return; }
    auto &stats { gfx::CompactShapeStats() };
    for( std::size_t index = 0; index < shapes.size(); ++index ) {
        auto const &record { block.shapes[ index ] };
        if( record.vertexCount == 0 ) { continue; }
        auto mesh { block.Mesh( index ) };
        ++stats.meshes;
        ++stats.cached;
        stats.vertices += record.sourceVertices;
        stats.welded += mesh.positions.size();
        stats.indices += mesh.indices.size();
        shapes[ index ]->CreateGeometry( ShapeBank(), mesh );
    }
    stats.cachedMicroseconds += static_cast<std::uint64_t>( std::chrono::duration_cast<std::chrono::microseconds>( std::chrono::steady_clock::now() - start ).count() );
}

namespace {

// removes a region file which turned out to be damaged, so the next start writes it anew
void
remove_damaged_region_file( std::string const &Filename ) {

    std::error_code error;
    if( true == std::filesystem::remove( Filename, error ) ) {
        WriteLog( "Bad file: \"" + Filename + "\" removed, it will be made anew from the scenery on the next start" );
    }
    else if( error ) {
        ErrorLog( "Bad file: \"" + Filename + "\" can't be removed, " + error.message() + ". Remove it to have it made anew from the scenery" );
    }
}

// the game's own region files found damaged at a section during the session. they're removed with the region, when no section
// waits on them any more: removed at once, the sections still to load from the file would lose their geometry too
std::set<std::string, std::less<>> &
damaged_region_files() {

    static std::set<std::string, std::less<>> files;
    return files;
}

// notes a region file found damaged at a section: the game's own goes with the region, a file a scenery names stays
void
note_damaged_region_file( region_block const &Block ) {

    if( false == Block.own ) {
        ErrorLog( "Bad file: \"" + *Block.file + "\" is named by the scenery and stays; remove or replace it to have the section back" );
        return;
    }
    damaged_region_files().insert( *Block.file );
}

// reads the section kept in the block of the region file and adds it to Section. returns: the empty string on success, what is wrong
// with the file otherwise
std::string
readRegionBlock( region_block const &Block, basic_section &Section ) {

    std::ifstream input( *Block.file, std::ios::binary );
    std::string data( Block.size, '\0' );
    input.seekg( static_cast<std::streamoff>( Block.offset ) );
    input.read( data.data(), static_cast<std::streamsize>( data.size() ) );
    if( false == input.good() ) {
        return "can't be read at a section";
    }
    std::istringstream sectioninput { std::move( data ) };
    basic_section section;
    section.deserialize( sectioninput );
    if( true == sectioninput.fail() ) {
        return "has a section shorter than its content";
    }
    Section.merge( std::move( section ) );
    return {};
}

} // namespace

// loads the geometry of the section kept in the region file, if it waits there. a damaged block of the game's own region file has the
// file removed with the region, as a damaged file is at a whole load, so the next start writes it anew rather than missing the
// section on every start
void
basic_section::load_region_blocks() {

    if( true == m_regionblocks.empty() ) { return; }
    // the list is emptied first, as loading can lead back here
    auto const blocks { std::move( m_regionblocks ) };
    m_regionblocks.clear();
    for( auto const &block : blocks ) {
        if( auto const failure { readRegionBlock( block, *this ) }; false == failure.empty() ) {
            ErrorLog( "Bad file: \"" + *block.file + "\" " + failure + ", the geometry it holds is missing" );
            note_damaged_region_file( block );
        }
    }
}

namespace {

// a shape of a block which holds the shapes of its section whole, without its geometry
shape_node
restoredShape( shape_blocks::ShapeRecord const &Record, shape_blocks::ShapeNode const &Node, std::string const &Material ) {

    shape_node::shapenode_data data;
    data.area = { Node.center, Node.radius };
    data.rangesquared_min = Node.rangeMinSquared;
    data.rangesquared_max = Node.rangeMaxSquared;
    data.visible = Node.visible;
    data.translucent = Record.translucent;
    data.material = ( Material.empty() ? null_handle : GfxRenderer->Fetch_Material( Material ) );
    data.lighting.diffuse = Node.diffuse;
    data.lighting.ambient = Node.ambient;
    data.lighting.specular = Node.specular;
    data.origin = Node.origin;
    shape_node shape;
    shape.Restore( Node.name, std::move( data ) );
    return shape;
}

// the shapes of a block put ahead of those of a list, in their order
void
putAhead( std::vector<shape_node> &Shapes, std::vector<shape_node> &&Restored ) {

    Shapes.insert( Shapes.begin(), std::make_move_iterator( Restored.begin() ), std::make_move_iterator( Restored.end() ) );
}

} // namespace

// world.streaming: the made shapes of a section whose shapes stream (basic_section::StreamsShapes())
struct basic_section::StreamedShapes {
    basic_section *section { nullptr };
    ShapeBlockSource source; // the block they're made of
    // the bank of their meshes, made with them; none when the block couldn't be read. written by the main thread while no walk draws,
    // before made
    gfx::geometrybank_handle bank;
    std::atomic<bool> made { false };
    std::shared_ptr<gfx::streamer_job> job; // the first make
    // the round of the prefetch which last found the section in the ring: its geometry is made ahead then (basic_region::PrefetchShapes())
    std::atomic<std::uint64_t> ringRound { 0 };
};

namespace {

// the block of the source, read by Read() of its reader, or by ReadApart() (Apart), and put onto the body with its section (world.planet)
bool
readBlock( basic_section::ShapeBlockSource const &Source, shape_blocks::SectionBlock &Block, std::string &Reason, bool const Apart ) {

    auto const read { Apart ? Source.reader->ReadApart( Source.tile, Block, Reason ) : Source.reader->Read( Source.tile, Block, Reason ) };
    if( read && Source.frame.has_value() ) {
        placed_blocks::Place( Block, *Source.frame );
    }
    return read;
}

// the bytes of the meshes of a streamed bank
std::size_t
meshBytes( gfx::bank_data const &Meshes ) {

    std::size_t bytes { 0 };
    for( auto const &chunk : Meshes ) {
        bytes += chunk.indices.size() * sizeof( gfx::basic_index ) + chunk.positions.size() * sizeof( glm::vec3 ) + chunk.attributes.size() * sizeof( gfx::compact_attributes )
               + chunk.vertices.size() * sizeof( gfx::basic_vertex ) + chunk.userdata.size() * sizeof( gfx::vertex_userdata );
    }
    return bytes;
}

// the first make of the streaming shapes of a section: the block read and decoded on a thread of the geometry streamer, the shapes made
// of it by the main thread (basic_section::MakeStreamedShapes())
class StreamedShapesJob final : public gfx::streamer_job {

public:
    StreamedShapesJob( std::weak_ptr<basic_section::StreamedShapes> Shapes, basic_section::ShapeBlockSource Source ) :
        shapes( std::move( Shapes ) ), source( std::move( Source ) ) {}

    void run() override {
        read = readBlock( source, block, reason, true );
        if( read ) {
            // as RestoreShapes() gives them to the bank: the compact streams, which the bank decodes itself when it can't keep them
            meshes = shape_blocks::BankData( block );
        }
    }
    std::size_t finish() override {
        auto const owner { shapes.lock() };
        auto const bytes { ( owner != nullptr ) ? owner->section->MakeStreamedShapes( block, meshes, read, reason ) : 0 };
        // what was read isn't held for the rest of the session
        block = shape_blocks::SectionBlock {};
        gfx::bank_data().swap( meshes );
        return bytes;
    }

private:
    std::weak_ptr<basic_section::StreamedShapes> shapes;
    basic_section::ShapeBlockSource source;
    shape_blocks::SectionBlock block;
    gfx::bank_data meshes;
    bool read { false };
    std::string reason;
};

// where the streamed bank of the shapes of a section takes its meshes from after it let go of them: the block of the cache of the shapes
class StreamedShapesSource final : public gfx::geometry_source {

public:
    explicit StreamedShapesSource( basic_section::ShapeBlockSource Source ) :
        source( std::move( Source ) ), label( std::format( "{} (the shapes of a section)", source.reader->FileName() ) ) {}

    auto load( gfx::bank_data &Data, bool const Plain, std::string &Error ) const -> bool override {
        shape_blocks::SectionBlock block;
        if( false == readBlock( source, block, Error, true ) ) { return false; }
        Data = shape_blocks::BankData( block );
        if( Plain ) {
            // the basic_vertex the bank would make of the compact streams itself when it's drawn
            for( auto &chunk : Data ) {
                chunk.vertices = gfx::decode_compact( chunk.positions, chunk.attributes );
                gfx::position_array().swap( chunk.positions );
                gfx::compact_array().swap( chunk.attributes );
            }
        }
        return true;
    }
    auto name() const -> std::string const & override {
        return label; }
    // the ring around the camera holds them, whatever the models take
    auto Budgeted() const -> bool override {
        return false; }

private:
    basic_section::ShapeBlockSource source;
    std::string label;
};

// the range of the sections the main view draws (basic_section::NoteDrawRange()); 0 before it's drawn first
std::atomic<float> &
mainDrawRange() {

    static std::atomic<float> mainRange { 0.f };
    return mainRange;
}

// the rounds of the prefetch of the ring, one a frame (basic_region::PrefetchShapes())
std::atomic<std::uint64_t> &
prefetchRound() {

    static std::atomic<std::uint64_t> round { 0 };
    return round;
}

// the frames of the main view which left out a section in view and the sections left out (basic_section::NoteWaiting())
std::atomic<std::uint64_t> &
waitingFrames() {

    static std::atomic<std::uint64_t> frames { 0 };
    return frames;
}

std::atomic<std::uint64_t> &
waitingSections() {

    static std::atomic<std::uint64_t> sections { 0 };
    return sections;
}

// the sections of the square of the grid the walks of the main view go through within Range of Point (queue_grid_sections() of the
// renderer), and a section further on every side: its corners reach further than a circle of the range
void
ringSquare( basic_region const &Region, glm::dvec3 const &Point, float const Range, std::vector<basic_section *> &Found ) {

    Found.clear();
    auto const square { RingSquare( Point, Range, EU07_SECTIONSIZE, EU07_REGIONSIDESECTIONCOUNT ) };
    for( auto z = square.rowFirst; z <= square.rowLast; ++z ) {
        for( auto x = square.columnFirst; x <= square.columnLast; ++x ) {
            if( false == section_in_region( z, x ) ) { continue; }
            if( auto *section { Region.find_section( z, x ) }; section != nullptr ) {
                Found.emplace_back( section );
            }
        }
    }
}

// the geometry of the sections of the ring whose shapes are made, the nearest first, within the Deadline
void
makeGeometryAhead( std::vector<std::pair<double, basic_section *>> &Sections, std::chrono::steady_clock::time_point const Deadline ) {

    if( Sections.empty() ) { return; }
    std::ranges::sort( Sections, {}, &std::pair<double, basic_section *>::first );
    // made while no walk of the passes draws (gfx::walk_sync)
    gfx::walk_sync::change change;
    for( auto *section : Sections | std::views::values ) {
        if( ( false == section->MakeGeometry( Deadline ) ) || ( std::chrono::steady_clock::now() >= Deadline ) ) {
            return;
        }
    }
}

} // namespace

bool
basic_section::StreamsShapes() {

    return Global.world_streaming && Global.world_binary && Global.world_terrain && ( false == Global.editor_session ) && ( GfxRenderer != nullptr ) && GfxRenderer->Streams_Banks();
}

void
basic_section::NoteDrawRange( float const Range ) {

    mainDrawRange().store( Range );
}

bool
basic_section::ShapesReady( float const Priority ) const {

    if( streamedShapes == nullptr ) { return true; }
    auto const &shapes { *streamedShapes };
    if( false == shapes.made.load() ) {
        gfx::geometry_streamer::instance().request( shapes.job, Priority );
        return false;
    }
    // a bank whose block couldn't be read again leaves the section drawn without its shapes, as the first make does (PlaceShapes())
    if( ( shapes.bank != null_handle ) && ( false == GfxRenderer->Bank_Settled( shapes.bank, Priority ) ) ) {
        return false;
    }
    // the tracks, the traction and the lines of a section of the ring are made ahead between frames (basic_region::PrefetchShapes()),
    // not by the walks; a section a walk reaches outside the ring (the debug camera, a view reaching farther than the main one) has
    // them made by that walk, as before
    return ( false == geometry_pending() ) || ( shapes.ringRound.load() != prefetchRound().load() );
}

bool
basic_section::GeometryMadeAt( glm::dvec3 const &Location ) {

    if( false == m_geometrycreated ) { return false; }
    auto const index { static_cast<std::size_t>( &cell( Location ) - m_cells.data() ) };
    return index < cellsMade;
}

bool
basic_section::GeometryMadeFor( TTrack const &Path ) {

    return GeometryMadeAt( Path.location() ) && cell( Path.location() ).PathMade( Path );
}

void
basic_section::NoteWaiting( std::size_t const Count ) {

    if( Count == 0 ) { return; }
    waitingFrames().fetch_add( 1 );
    waitingSections().fetch_add( Count );
}

std::pair<std::uint64_t, std::uint64_t>
basic_section::Waiting() {

    return { waitingFrames().load(), waitingSections().load() };
}

void
basic_section::PrefetchShapes( float const Priority ) const {

    if( streamedShapes == nullptr ) { return; }
    auto const &shapes { *streamedShapes };
    if( false == shapes.made.load() ) {
        gfx::geometry_streamer::instance().request( shapes.job, Priority );
    }
    else if( shapes.bank != null_handle ) {
        GfxRenderer->Touch_Bank( shapes.bank, Priority );
    }
}

bool
basic_section::ShapesMade() const {

    return ( streamedShapes == nullptr ) || streamedShapes->made.load();
}

void
basic_section::MakeShapesNow() {

    if( ( streamedShapes == nullptr ) || streamedShapes->made.load() ) { return; }
    auto const &source { streamedShapes->source };
    shape_blocks::SectionBlock block;
    std::string reason;
    gfx::bank_data meshes;
    auto const read { readBlock( source, block, reason, true ) };
    if( read ) {
        meshes = shape_blocks::BankData( block );
    }
    // made while no walk of the passes draws (gfx::walk_sync)
    gfx::walk_sync::change change;
    MakeStreamedShapes( block, meshes, read, reason );
}

std::size_t
basic_section::MakeStreamedShapes( shape_blocks::SectionBlock const &Block, gfx::bank_data &Meshes, bool const Read, std::string const &Reason ) {

    auto &shapes { *streamedShapes };
    if( shapes.made.load() ) { return 0; }
    auto const start { std::chrono::steady_clock::now() };
    std::size_t bytes { 0 };
    if( PlaceShapes( shapes.source, Block, Read, Reason, &shapes ) ) {
        bytes = meshBytes( Meshes );
        // the bank takes them as it was made; one which didn't (it can't, the counts differ) reads them when it's drawn
        GfxRenderer->Supply_Bank( shapes.bank, Meshes );
    }
    shapes.made.store( true );
    gfx::CompactShapeStats().cachedMicroseconds += static_cast<std::uint64_t>( std::chrono::duration_cast<std::chrono::microseconds>( std::chrono::steady_clock::now() - start ).count() );
    return bytes;
}

void
basic_section::RestoreShapes( ShapeBlockSource const &Source ) {

    auto const start { std::chrono::steady_clock::now() };
    shape_blocks::SectionBlock block;
    std::string reason;
    auto const read { readBlock( Source, block, reason, false ) };
    PlaceShapes( Source, block, read, reason, nullptr );
    gfx::CompactShapeStats().cachedMicroseconds += static_cast<std::uint64_t>( std::chrono::duration_cast<std::chrono::microseconds>( std::chrono::steady_clock::now() - start ).count() );
}

namespace {

// whether each shape of the block goes to the section or to one of its cells
bool shapesInSection( shape_blocks::SectionBlock const &Block, std::size_t const Cells ) {

    return ( Block.nodes.size() == Block.shapes.size() )
        && std::ranges::all_of( Block.nodes, [ Cells ]( shape_blocks::ShapeNode const &Node ) {
            return ( Node.cell == shape_blocks::ShapeNode::sectionLevel ) || ( Node.cell < Cells ); } )
        && std::ranges::all_of( Block.cells, [ Cells ]( shape_blocks::CellArea const &Cell ) { return Cell.cell < Cells; } );
}

// the file is damaged: the section is without its shapes this session, and the file goes with the region, so that the next
// start reads the scenery and writes it anew
void reportDamagedShapes( std::string const &File, bool const Read, std::string const &Reason ) {

    if( static std::atomic<bool> told { false }; false == told.exchange( true ) ) {
        ErrorLog( std::format( "Bad shape cache: \"{}\" {}, the shapes of its section are missing", File, ( Read ? std::string { "places a shape outside its section" } : Reason ) ) );
    }
    damaged_region_files().insert( File );
}

// the shapes restored for the cell put ahead of the ones it holds
void placeCellShapes( basic_cell &Cell, std::vector<shape_node> &&Opaque, std::vector<shape_node> &&Translucent ) {

    if( Opaque.empty() && Translucent.empty() ) { return; }
    Cell.m_active = true;
    putAhead( Cell.m_shapesopaque, std::move( Opaque ) );
    putAhead( Cell.m_shapestranslucent, std::move( Translucent ) );
}

} // namespace

bool
basic_section::PlaceShapes( ShapeBlockSource const &Source, shape_blocks::SectionBlock const &Block, bool const Read, std::string const &Reason, StreamedShapes *Streamed ) {

    if( auto const placed { shapesInSection( Block, m_cells.size() ) }; ( false == Read ) || ( false == placed ) ) {
        reportDamagedShapes( Source.reader->FileName(), Read, Reason );
        return false;
    }
    if( Streamed != nullptr ) {
        Streamed->bank = GfxRenderer->Create_Bank();
        GfxRenderer->Stream_Bank( Streamed->bank, std::make_shared<StreamedShapesSource>( Source ) );
    }
    for( auto const &cell : Block.cells ) {
        auto &area { m_cells[ cell.cell ].m_area };
        area.radius = std::max( area.radius, cell.radius );
    }
    std::vector<shape_node> own;
    std::vector<std::vector<shape_node>> opaque( m_cells.size() );
    std::vector<std::vector<shape_node>> translucent( m_cells.size() );
    auto &stats { gfx::CompactShapeStats() };
    for( std::size_t index = 0; index < Block.shapes.size(); ++index ) {
        auto const &record { Block.shapes[ index ] };
        if( record.vertexCount == 0 ) {
            // not whole finite triangles, nothing the gpu can be given
            continue;
        }
        auto const &node { Block.nodes[ index ] };
        auto shape { restoredShape( record, node, Source.reader->Name( record.material ) ) };
        ++stats.meshes;
        ++stats.cached;
        stats.vertices += record.sourceVertices;
        stats.welded += record.vertexCount;
        stats.indices += record.indexCount;
        if( Streamed != nullptr ) {
            // the mesh goes with the data of the bank, in the order of the block (shape_blocks::BankData())
            shape.CreateStreamedGeometry( Streamed->bank );
        }
        else {
            auto mesh { Block.Mesh( index ) };
            shape.CreateGeometry( ShapeBank(), mesh );
        }
        if( node.cell == shape_blocks::ShapeNode::sectionLevel ) {
            own.push_back( std::move( shape ) );
        }
        else {
            ( record.translucent ? translucent : opaque )[ node.cell ].push_back( std::move( shape ) );
        }
    }
    putAhead( m_shapes, std::move( own ) );
    for( std::size_t index = 0; index < m_cells.size(); ++index ) {
        placeCellShapes( m_cells[ index ], std::move( opaque[ index ] ), std::move( translucent[ index ] ) );
    }
    return true;
}

void
basic_section::ReleaseShapes() {

    shapenode_sequence().swap( m_shapes );
    for( auto &cell : m_cells ) {
        basic_cell::shapenode_sequence().swap( cell.m_shapesopaque );
        basic_cell::shapenode_sequence().swap( cell.m_shapestranslucent );
    }
}

std::vector<shape_blocks::GroundShape> const *
basic_section::StoredGround() {

    if( false == groundBlock.has_value() ) { return nullptr; }
    if( false == storedGround.has_value() ) {
        std::vector<shape_blocks::GroundShape> ground;
        if( std::string reason; false == groundBlock->reader->ReadGround( groundBlock->tile, ground, reason ) ) {
            // the file is damaged: the section is without its ground this session, and the file goes with the region
            if(static std::atomic<bool> told { false }; false == told.exchange( true ) ) {
                ErrorLog( std::format( "Bad shape cache: \"{}\" {}, the ground of its section is missing", groundBlock->reader->FileName(), reason ) );
            }
            damaged_region_files().insert( groundBlock->reader->FileName() );
        }
        else if( groundBlock->frame.has_value() ) {
            placed_blocks::Place( ground, *groundBlock->frame );
        }
        storedGround = std::move( ground );
    }
    return &*storedGround;
}

bool
basic_section::ReadDeferredGeometry( basic_section &Apart ) const {

    if( auto const holdsshapes {
        ( false == m_shapes.empty() )
     || std::ranges::any_of( m_cells, []( basic_cell const &Cell ) { return ( false == Cell.m_shapesopaque.empty() ) || ( false == Cell.m_shapestranslucent.empty() ); } ) };
        ( m_regionblocks.empty() && m_terrain.empty() ) || holdsshapes ) { return false; }
    // the binary terrain places its shapes by the middle of the section and of its cells, as they are when it's loaded: after the
    // blocks of the region file, which bring their own
    Apart.m_area = m_area;
    for( std::size_t index = 0; index < m_cells.size(); ++index ) {
        Apart.m_cells[ index ].center( m_cells[ index ].m_area.center );
    }
    // a damaged block is left to the load of the section, which tells of it
    if( false == std::ranges::all_of( m_regionblocks, [ &Apart ]( region_block const &Block ) { return readRegionBlock( Block, Apart ).empty(); } ) ) {
        return false;
    }
    // a damaged terrain block is told here and again at the load. the load leaves out the same shapes, so the block of the section,
    // made of the shapes read here, matches the section loaded and serves the shapes it has
    for( auto const &block : m_terrain ) {
        terrain_file::load( Apart, block );
    }
    return true;
}

void
basic_section::defer( region_block Block, bounding_area const &Area ) {

    m_area.center = Area.center;
    m_area.radius = std::max( m_area.radius, Area.radius );
    note_radius( m_area.radius );
    m_regionblocks.emplace_back( std::move( Block ) );
}

namespace {

std::atomic<float> &
largest_section_radius() {

    static std::atomic<float> radius { 0.f };
    return radius;
}

} // namespace

float
basic_section::largest_radius() {

    return largest_section_radius().load();
}

void
basic_section::note_radius( float const Radius ) {

    auto &largest { largest_section_radius() };
    auto seen { largest.load() };
    // another thread may have raised it meanwhile: compare_exchange_weak takes in seen what it holds now
    while( Radius > seen ) {
        if( largest.compare_exchange_weak( seen, Radius ) ) {
            break;
        }
    }
}

// loads geometry of the section kept in binary terrain files, if any is waiting
void
basic_section::load_terrain() {

    // the list is emptied first, as loading can lead back here
    auto const blocks { std::move( m_terrain ) };
    m_terrain.clear();
    for( auto const &block : blocks ) {
        terrain_file::load( *this, block );
    }
}

void basic_section::create_map_geometry(const gfx::geometrybank_handle handle)
{
    std::vector<gfx::basic_vertex> lines;
	gfx::userdata_array userdata{};
    for (auto const &cell : m_cells)
		cell.create_map_geometry(lines, handle);

    m_map_geometryhandle = GfxRenderer->Insert(lines, userdata, handle, GL_LINES);
}

void basic_section::get_map_active_paths(map_colored_paths &handles) const
{
	for (auto const &cell : m_cells)
		cell.get_map_active_paths(handles);
}

glm::vec3 basic_section::find_nearest_track_point(const glm::dvec3 &point)
{
	glm::vec3 nearest(NAN);
	float minDistance = std::numeric_limits<float>::max();

	for (int x = -1; x < 2; x++)
		for (int y = -1; y < 2; y++) {
			glm::vec3 p = cell(point, glm::ivec2(x, y)).find_nearest_track_point(point);
			float dist2 = glm::distance2(p, (glm::vec3)point);
			if (dist2 < minDistance) {
				minDistance = dist2;
				nearest = p;
			}
		}

	return nearest;
}

// provides access to section enclosing specified point
basic_cell &
basic_section::cell( glm::dvec3 const &Location, const glm::ivec2 &offset ) {

	auto const local { cellLocal( Location ) };
	// a section of the plane put onto the body lays them out about its middle in the axes of the scenery
	auto const &middle { bodyFrame.has_value() ? bodyFrame->centre : m_area.center };
	auto const column = static_cast<int>( std::floor( ( local.x - ( middle.x - EU07_SECTIONSIZE / 2 ) ) / EU07_CELLSIZE ) ) + offset.x;
	auto const row = static_cast<int>( std::floor( ( local.z - ( middle.z - EU07_SECTIONSIZE / 2 ) ) / EU07_CELLSIZE ) ) + offset.y;

    return
        m_cells[
              std::clamp( row,    0, EU07_SECTIONSIZE / EU07_CELLSIZE - 1 ) * ( EU07_SECTIONSIZE / EU07_CELLSIZE )
            + std::clamp( column, 0, EU07_SECTIONSIZE / EU07_CELLSIZE - 1 ) ] ;
}

glm::dvec3
basic_section::cellLocal( glm::dvec3 const &Location ) const {

    if( bodyFrame.has_value() ) {
        return bodyFrame->local( Location );
    }
    if( sections_on_tiles() && false == flatOnBody ) {
        // on a curved body the cells are laid out in the local axes of the body at the middle of the section
        return world_geometry::local_frame( world_geometry::current_body(), m_area.center ) * ( Location - m_area.center ) + m_area.center;
    }
    return Location;
}



static_assert( section_key {}.face == world_geometry::plane_face, "a key of the plane has the face of the plane" );

namespace {

// the section of the plane under the point
section_key
plane_section_key( glm::dvec3 const &Location ) {

    return {
        static_cast<std::int32_t>( std::floor( Location.z / EU07_SECTIONSIZE + EU07_REGIONSIDESECTIONCOUNT / 2 ) ),
        static_cast<std::int32_t>( std::floor( Location.x / EU07_SECTIONSIZE + EU07_REGIONSIDESECTIONCOUNT / 2 ) ) };
}

} // namespace

section_key
section_key_at( glm::dvec3 const &Location ) {

    if( sections_on_tiles() ) {
        // the tile of the cube under the point, as seen from the centre of the body
        auto const tile { world_geometry::tile_at( Location, EU07_SECTIONTILELEVEL ) };
        auto const place { tile.to_face_ij() };
        return { static_cast<std::int32_t>( place.j ), static_cast<std::int32_t>( place.i ), place.face };
    }
    return plane_section_key( Location );
}

glm::dvec3
section_center( section_key const Key ) {

    if( Key.face != world_geometry::plane_face ) {
        // the middle of the tile on the surface of the body
        auto const tile { world_geometry::tile_id::from_face_ij( Key.face, EU07_SECTIONTILELEVEL, static_cast<std::uint32_t>( Key.column ), static_cast<std::uint32_t>( Key.row ) ) };
        return world_geometry::current_body().surface_along( world_geometry::centre_direction( tile ) );
    }
    auto const centeroffset = -( EU07_REGIONSIDESECTIONCOUNT / 2 * EU07_SECTIONSIZE ) + EU07_SECTIONSIZE / 2;
    glm::dvec3 const regioncornercenter { centeroffset, 0, centeroffset };
    return regioncornercenter + glm::dvec3{ Key.column * EU07_SECTIONSIZE, 0.0, Key.row * EU07_SECTIONSIZE };
}

section_key
classic_section_key( std::uint32_t const Index ) {

    return {
        static_cast<std::int32_t>( Index / EU07_REGIONSIDESECTIONCOUNT ),
        static_cast<std::int32_t>( Index % EU07_REGIONSIDESECTIONCOUNT ) };
}

std::uint32_t
classic_section_index( section_key const Key ) {

    return static_cast<std::uint32_t>( Key.row * EU07_REGIONSIDESECTIONCOUNT + Key.column );
}

bool
classic_section( section_key const Key ) {

    return Key.face == world_geometry::plane_face
        && Key.row >= 0 && Key.row < EU07_REGIONSIDESECTIONCOUNT && Key.column >= 0 && Key.column < EU07_REGIONSIDESECTIONCOUNT;
}

std::string
region_file_extension() {

    return region_bounded() ? EU07_FILEEXTENSION_REGION : ".unbounded" + EU07_FILEEXTENSION_REGION;
}

std::string
binary_terrain_extension() {

    return region_bounded() ? ".btf" : ".unbounded.btf";
}

std::string
classic_region_file_extension() {

    return EU07_FILEEXTENSION_REGION;
}

bool
region_bounded() {

    // a curved body has no square around a zero: its sections are the tiles of the cube
    return false == Global.world_binary && false == sections_on_tiles();
}

bool
sections_on_tiles() {

    return world_geometry::current_body().curved();
}

namespace {

glm::i64vec3
tile_cube_corner( glm::dvec3 const &Point ) {

    return glm::i64vec3 { glm::floor( Point / EU07_TILECUBESIZE ) };
}

std::uint64_t
tile_cube_key( glm::i64vec3 const &Corner ) {

    // 21 bits a coordinate: +-2^20 cubes of 2 km, more than any body reaches
    constexpr std::int64_t bias { std::int64_t { 1 } << 20 };
    constexpr std::uint64_t mask { ( std::uint64_t { 1 } << 21 ) - 1 };
    return ( ( static_cast<std::uint64_t>( Corner.x + bias ) & mask ) << 42 )
         | ( ( static_cast<std::uint64_t>( Corner.y + bias ) & mask ) << 21 )
         | ( static_cast<std::uint64_t>( Corner.z + bias ) & mask );
}

} // namespace

int
region_index_low( int const Index ) {

    return region_bounded() ? std::max( 0, Index ) : Index;
}

int
region_index_high( int const Index ) {

    return region_bounded() ? std::min( EU07_REGIONSIDESECTIONCOUNT - 1, Index ) : Index;
}

bool
section_in_region( int const Row, int const Column ) {

    return false == region_bounded() || classic_section( section_key { Row, Column } );
}

basic_region::basic_region() = default;

basic_region::~basic_region() {

    GrassClumps().Clear();
    GrassGround().Clear();

    m_sections.clear();
    // no section waits on a damaged file any more, and the next start writes it anew
    for( auto const &file : damaged_region_files() ) {
        remove_damaged_region_file( file );
    }
    damaged_region_files().clear();
}

basic_section *
basic_region::find_section( section_key const Key ) const {

    auto const found { m_sections.find( Key ) };
    return found != m_sections.end() ? found->second.get() : nullptr;
}

// potentially activates event handler with the same name as provided node, and within handler activation range
void
basic_region::on_click( TAnimModel const *Instance ) {

    if( Instance->name().empty() || Instance->name() == "none" ) { return; }

    auto const& location { Instance->location() };

    if( point_inside( location ) ) {
        section( location ).on_click( Instance );
    }
}

// legacy method, polls event launchers around camera
void
basic_region::update_events() {

    if( false == simulation::is_ready ) { return; }

    // render events and sounds from sectors near enough to the viewer
    auto const sectionRange = EU07_SECTIONSIZE; // arbitrary range
    auto const &sectionlist = sections( Global.pCamera.Pos, sectionRange );
    for( auto const *section : sectionlist ) {
        section->update_events( Global.pCamera.Pos, sectionRange );
    }
}

// legacy method, updates sounds and polls event launchers around camera
void
basic_region::update_sounds() {
    // render events and sounds from sectors near enough to the viewer
    auto const audibleRange = 2750.f; // audible range of 100 db sound
    auto const &sectionlist = sections( Global.pCamera.Pos, audibleRange );
    for( auto const *section : sectionlist ) {
        section->update_sounds( Global.pCamera.Pos, audibleRange );
    }
}

// legacy method, finds and assigns traction piece(s) to pantographs of provided vehicle
void
basic_region::update_traction( TDynamicObject *Vehicle, int const Pantographindex ) {

    auto p = Vehicle->pants[ Pantographindex ].fParamPants;
    // where the pantograph is, worked out once and handed down to the sections and their cells
    auto const place = ai_wire::place_on_vehicle( Vehicle->GetPosition(), Vehicle->VectorFront(), Vehicle->VectorUp(), Vehicle->VectorLeft(), p->vPos );
    p->PantTraction = std::numeric_limits<double>::max(); // taka za duża wartość

    auto const &sectionlist = sections( place.base, EU07_CELLSIZE * 0.5 );
    for( auto const *section : sectionlist ) {
        section->update_traction( Vehicle, Pantographindex, place );
    }
}

// the lowest wire over the pantograph, nullptr with none
TTraction *
basic_region::wire_above( ai_wire::pantograph_place const &Place, double const Halfwidth ) const {

    // a list of its own, not the shared scratchpad of the region
    std::vector<basic_section *> sectionlist;
    sections( Place.base, EU07_CELLSIZE * 0.5, sectionlist );
    found_wire found;
    for( auto const *section : sectionlist ) {
        section->wire_above( Place, Halfwidth, found );
    }
    return found.wire;
}

// checks whether there's a contact wire over specified point, within reach of a pantograph there
bool
basic_region::wire_over( glm::dvec3 const &Point, glm::dvec3 const &Front, double const Halfwidth, double const Minheight, double const Maxheight ) const {

    // the vertical up and the horizontal left of the heading. the tilt of the track in curves is left out
    auto const up { glm::dvec3 { 0.0, 1.0, 0.0 } };
    auto const left { glm::cross( up, Front ) };
    auto const leftlength { glm::length( left ) };
    if( leftlength <= 0.0 ) {
        // no heading along the ground
        return false;
    }
    // a list of its own, not the shared scratchpad of the region
    std::vector<basic_section *> sectionlist;
    sections( Point, EU07_CELLSIZE * 0.5, sectionlist );
    return std::ranges::any_of( sectionlist, [ &Point, &Front, &up, &left, leftlength, Halfwidth, Minheight, Maxheight ]( basic_section const *Section ) {
        return Section->wire_over( Point, Front, up, left / leftlength, Halfwidth, Minheight, Maxheight ); } );
}

namespace {

// the region file to read the geometry of the scenario from, as it's named on the disk: the region's own, or with world.binary on
// the plane, while the file of the unbounded region isn't there, the file of the classic square, made by a load without world.binary
// or brought with the scenery. the two hold the same sections for a scenery within the square; a file with anything in the
// sections along the edge of the square isn't taken for one
std::string
region_file_to_read( std::string const &Scenariofile ) {

    // the names the scenery includes come in lowercase
    auto const own { FileOnDisk( region_file_name( Scenariofile ) ) };
    if( true == region_bounded() || true == sections_on_tiles() ) {
        return own;
    }
    return region_file::FileToRead(
        own, FileOnDisk( region_file_name( Scenariofile, EU07_FILEEXTENSION_REGION ) ), EU07_FILEHEADER, EU07_FILEVERSION_REGION, EU07_REGIONSIDESECTIONCOUNT );
}

} // namespace

// checks whether specified file is a valid region data file
bool
basic_region::is_scene( std::string const &Scenariofile ) const {

    auto const filename { region_file_to_read( Scenariofile ) };

    if( false == FileExists( filename ) ) {
        return false;
    }
    // file type and version check, and whether the sections add up to the whole file. a file cut short (by a write
    // interrupted with an older version, or a copy) is caught here, while the scenery can still be loaded from the text
    std::ifstream input( filename, std::ios::binary );
    if( auto const layout { region_file::check_layout( input, EU07_FILEHEADER, EU07_FILEVERSION_REGION, classic_section_count ) };
        false == layout.empty() ) {
        WriteLog( "Bad file: \"" + filename + "\" " + layout + ", ignored" );
        return false;
    }

    return true;
}

// stores content of the class in file with specified name. returns: true if the file was written, false otherwise
bool
basic_region::serialize( std::string const &Scenariofile ) const {

    if( std::ranges::any_of( m_sections, []( auto const &Entry ) { return false == classic_section( Entry.first ); } ) ) {
        // the indices of the file reach only as far as the classic square
        WriteLog( "Binary version of the scenery not made: the scenery reaches beyond the square of +-250 km the file can hold" );
        return false;
    }
    // a file there in another case is written over, not joined by a second one next to it
    auto const filename { FileOnDiskToWrite( region_file_name( Scenariofile ) ) };

    // the file is written under a temporary name and takes the final one only when complete, so a write cut short
    // (a crash, the process killed) leaves no partial file to be read on the next start
    if( auto const error { region_file::write_through_temporary( filename, [ this ]( std::ostream &output ) {
        // region file version 1
        // header: EU07SBT + version (0-255)
        sn_utils::ls_uint32( output, EU07_FILEHEADER );
        sn_utils::ls_uint32( output, EU07_FILEVERSION_REGION );
        // sections
        auto const sectioncount { static_cast<std::uint32_t>( m_sections.size() ) };
        // section count, followed by section data
        sn_utils::ls_uint32( output, sectioncount );
        for( auto const &[ key, section ] : m_sections ) {
            // section data: section index, followed by length of section data, followed by section data
            sn_utils::ls_uint32( output, classic_section_index( key ) );
            section->serialize( output );
        } } ) };
        false == error.empty() ) {
        ErrorLog( "Bad file: binary version of the scenery wasn't written, " + error );
        return false;
    }
    return true;
}

// restores content of the class from file with specified name. returns: true on success, false otherwise
bool
basic_region::deserialize( std::string const &Scenariofile, bool const Ownfile ) {

    auto const filename { region_file_to_read( Scenariofile ) };
    if( filename != FileOnDisk( region_file_name( Scenariofile ) ) ) {
        WriteLog( "Region file: \"" + filename + "\" of the classic square stands in for the missing \"" + region_file_name( Scenariofile ) + "\"" );
    }

    if( false == FileExists( filename ) ) {
		Global.file_binary_terrain_state = false;
        return false;
    }
    // region file version 1
    // file type and version check, and whether the sections add up to the whole file
    std::ifstream input( filename, std::ios::binary );
    auto const sectionlimit { classic_section_count };
    auto error { region_file::check_layout( input, EU07_FILEHEADER, EU07_FILEVERSION_REGION, sectionlimit ) };
    if( false == error.empty() ) {
        ErrorLog( "Bad file: \"" + filename + "\" " + error + ", the geometry it holds is missing" );
        return false;
    }
    if( true == Global.world_binary ) {
        // the new world format: the file is only looked through, and each section takes its geometry when it comes into use
        return defer_sections( input, filename, sectionlimit, Ownfile );
    }
    // sections
    // the sections are restored apart from the region, which takes them over only once the whole file was read
    // without a fault: a damaged file leaves nothing of itself behind
    std::vector<std::pair<std::uint32_t, std::unique_ptr<basic_section>>> sections;
    try {
        input.clear();
        input.seekg( 2 * sizeof( std::uint32_t ), std::ios::beg );
        // section count
        auto sectioncount { sn_utils::ld_uint32( input ) };
        sections.reserve( sectioncount );
        while( ( sectioncount-- ) && ( true == error.empty() ) ) {
            error = read_region_section( input, sectionlimit, sections );
        }
    }
    catch( std::exception const &Exception ) {
        error = std::string( "can't be read, " ) + Exception.what();
    }
    if( false == error.empty() ) {
        ErrorLog( "Bad file: \"" + filename + "\" " + error + ", the geometry it holds is missing" );
        return false;
    }
    for( auto &[ sectionindex, section ] : sections ) {
        auto const key { classic_section_key( sectionindex ) };
        auto &target { m_sections[ key ] };
        if( target == nullptr ) {
            target = std::move( section );
            index_section( key, target.get() );
        }
        else {
            target->merge( std::move( *section ) );
        }
    }

    return true;
}

namespace {

// the names of the materials of the blocks of the cache of the shapes, each once
struct MaterialNames {
    std::vector<std::string> names;
    std::unordered_map<std::string, std::uint32_t, transparent_string_hash, std::equal_to<>> index;

    std::uint32_t of( std::string const &Name ) {
        auto const [ entry, added ] { index.try_emplace( Name, static_cast<std::uint32_t>( names.size() ) ) };
        if( added ) { names.push_back( Name ); }
        return entry->second;
    }
};

// the block of the shapes of a section, the meshes as create_geometry() makes them
shape_blocks::SectionBlock
makeShapeBlock( std::span<shape_node *const> const Shapes, MaterialNames &Names, std::size_t &Welded ) {

    shape_blocks::SectionBlock block;
    for( auto const *shape : Shapes ) {
        auto const source { shapeSource( *shape ) };
        shape_blocks::ShapeRecord record;
        record.material = Names.of( source.material );
        record.sourceVertices = source.vertices;
        record.translucent = source.translucent;
        record.source = source.source;
        gfx::CompactMesh mesh;
        if( false == shape->MakeCompactMesh( mesh ) ) {
            // made as it always was, when its section's geometry is made
            mesh = {};
        }
        Welded += mesh.positions.size();
        block.Add( record, mesh );
    }
    return block;
}

// the cache of the shapes made of the shapes of all the sections. those whose geometry waits in the region and the terrain files are
// read apart and go on waiting, so their vertices aren't kept for the rest of the session; the others (which hold shapes of their
// own already) have their waiting geometry loaded for it. returns: whether it was written
bool
writeShapeBlocks( std::map<section_key, std::unique_ptr<basic_section>> const &Sections, std::string const &Filename, std::uint64_t const Engine, std::uint64_t const Source ) {

    auto const start { std::chrono::steady_clock::now() };
    std::vector<std::pair<world_geometry::tile_id, shape_blocks::SectionBlock>> blocks;
    MaterialNames names;
    std::size_t shapecount { 0 };
    std::size_t welded { 0 };
    for( auto const &[ key, section ] : Sections ) {
        auto const tile { shape_blocks::SectionTile( key.face, key.row, key.column ) };
        if( ( false == tile.has_value() ) || ( true == section->m_geometrycreated ) ) { continue; }
        basic_section apart;
        auto *source { section.get() };
        if( section->ReadDeferredGeometry( apart ) ) {
            source = &apart;
        }
        else {
            section->load_region_blocks();
            if( false == section->m_terrain.empty() ) {
                section->load_terrain();
            }
        }
        auto const shapes { source->ShapesInOrder() };
        if( true == shapes.empty() ) { continue; }
        shapecount += shapes.size();
        blocks.emplace_back( *tile, makeShapeBlock( shapes, names, welded ) );
    }
    if( auto const error { region_file::write_through_temporary( FileOnDiskToWrite( Filename ), [ &blocks, &names, Engine, Source ]( std::ostream &Output ) {
        if( auto const failure { shape_blocks::Write( Output, blocks, names.names, Engine, Source ) }; false == failure.empty() ) {
            throw world_cache::write_failure( failure );
        } } ) };
        false == error.empty() ) {
        ErrorLog( "Bad shape cache: \"" + Filename + "\" couldn't be written: " + error );
        return false;
    }
    WriteLog( std::format( "Shape cache written: \"{}\", {} sections, {} shapes welded into {} vertices, in {} ms", Filename, blocks.size(), shapecount, welded,
        std::chrono::duration_cast<std::chrono::milliseconds>( std::chrono::steady_clock::now() - start ).count() ) );
    return true;
}

} // namespace

void
basic_region::AttachShapeBlocks( std::string const &Filename, std::uint64_t const Engine, std::uint64_t const Source ) const {

    auto reader { std::make_shared<shape_blocks::Reader>() };
    if( auto const reason { reader->Open( FileOnDisk( Filename ), Engine, Source ) }; false == reason.empty() ) {
        WriteLog( "Shape cache not used (" + reason + "), made of the shapes of the scenery" );
        if( false == writeShapeBlocks( m_sections, Filename, Engine, Source ) ) { return; }
        reader = std::make_shared<shape_blocks::Reader>();
        if( auto const reopened { reader->Open( FileOnDisk( Filename ), Engine, Source ) }; false == reopened.empty() ) {
            ErrorLog( "Bad shape cache: \"" + Filename + "\" written can't be read: " + reopened );
            return;
        }
    }
    std::size_t attached { 0 };
    for( auto &[ key, section ] : m_sections ) {
        auto const tile { shape_blocks::SectionTile( key.face, key.row, key.column ) };
        if( ( false == tile.has_value() ) || ( true == section->m_geometrycreated ) || ( false == reader->HasBlock( *tile ) ) ) { continue; }
        section->shapeBlock = basic_section::ShapeBlockSource { reader, *tile };
        ++attached;
    }
    WriteLog( std::format( "Shape cache: \"{}\", the shapes of {} sections made from it", Filename, attached ) );
}

namespace {

// whether the section holds any shape, of its own or in its cells, or has any waiting in the spill of the first load
bool
holdsShapes( basic_section const &Section ) {

    return ( false == Section.m_shapes.empty() ) || ( false == Section.spilledShapes.empty() )
        || std::ranges::any_of( Section.m_cells, []( basic_cell const &Cell ) { return ( false == Cell.m_shapesopaque.empty() ) || ( false == Cell.m_shapestranslucent.empty() ); } );
}

// what the blocks of the shapes held whole by their sections came to
struct StoredCounts {
    std::size_t shapes { 0 };
    std::size_t welded { 0 };
    std::size_t refused { 0 };
    std::size_t placed { 0 }; // the prefabs placed in the shapes (world.terrain.prefabs)
};

// world.terrain.prefabs: the prefabs of the cache of the shapes, made of the geometries of the library placed more than once, and the
// prefab of each geometry of the library (Segment::own for none)
struct PrefabNumbers {
    prefab_blocks::Library const &library;
    std::vector<std::uint32_t> byGeometry;
    std::vector<gfx::CompactMesh> meshes;

    explicit PrefabNumbers( prefab_blocks::Library const &Library ) :
        library { Library },
        byGeometry( Library.Size(), shape_blocks::Segment::own ) {
        for( std::uint32_t geometry = 0; geometry < Library.Size(); ++geometry ) {
            if( Library.Uses( geometry ) < 2 ) { continue; }
            if( gfx::CompactMesh mesh; prefab_blocks::MakePrefab( Library.Vertices( geometry ), mesh ) ) {
                byGeometry[ geometry ] = static_cast<std::uint32_t>( meshes.size() );
                meshes.push_back( std::move( mesh ) );
            }
        }
    }
};

// the numbers of the materials of the shapes held whole, by their handles. they're given on one thread in the order the blocks meet
// the shapes, before the blocks are made on the threads of the pool, so the file is the same made on one thread or on many
struct MaterialNumbers {
    MaterialNames names;
    std::unordered_map<material_handle, std::uint32_t> byHandle;

    void add( material_handle const Material ) {
        if( false == byHandle.contains( Material ) ) {
            byHandle.emplace( Material, names.of( materialName( Material ) ) );
        }
    }
};

// whether the block which holds the shapes of a section whole keeps the shapes of its cell: an active one with shapes
bool
keptCell( basic_cell const &Cell ) {

    return Cell.m_active && ( ( false == Cell.m_shapesopaque.empty() ) || ( false == Cell.m_shapestranslucent.empty() ) );
}

// visits the shapes the block which holds the shapes of the section whole keeps, in its order, the order the section makes their
// geometry (ShapesInOrder()): its own (ShapeNode::sectionLevel), then those of its kept cells (keptCell()), opaque before
// translucent, each with the index of its cell. the one walk of both the gathering of the materials and the making of the block, so
// a shape the block takes always has its material numbered
template <typename Section_, typename Visitor_>
void
forEachWholeShape( Section_ &Section, Visitor_ const &Visit ) {

    for( auto &shape : Section.m_shapes ) {
        Visit( shape, shape_blocks::ShapeNode::sectionLevel );
    }
    for( std::size_t index = 0; index < Section.m_cells.size(); ++index ) {
        auto &cell { Section.m_cells[ index ] };
        if( false == keptCell( cell ) ) { continue; }
        for( auto &shape : cell.m_shapesopaque ) {
            Visit( shape, static_cast<std::uint32_t>( index ) );
        }
        for( auto &shape : cell.m_shapestranslucent ) {
            Visit( shape, static_cast<std::uint32_t>( index ) );
        }
    }
}

// the materials of the shapes the section holds whole, each once, in the order wholeShapeBlock() meets them
std::vector<material_handle>
wholeShapeMaterials( basic_section const &Section ) {

    if( false == Section.spilledShapes.empty() ) {
        // the shapes wait in the spill of the first load (world.streaming), and the section holds none of them
        return shape_spill::MaterialsInBlockOrder( Section.spilledShapes );
    }
    std::vector<material_handle> materials;
    forEachWholeShape( Section, [ &materials ]( shape_node const &Shape, std::uint32_t ) {
        if( std::ranges::find( materials, Shape.data().material ) == materials.end() ) { materials.push_back( Shape.data().material ); } } );
    return materials;
}

// adds the run of the shape's own triangles from its vertex First to its vertex Last to the parts of its mesh, welded as the shape's
// would be (shape_node::MakeCompactMesh()). returns: false when they can't be made compact
bool
addRun( shape_node::shapenode_data const &Data, std::size_t const First, std::size_t const Last, std::vector<shape_blocks::MeshPart> &Parts ) {

    gfx::vertex_array vertices;
    vertices.reserve( Last - First );
    for( auto index { First }; index < Last; ++index ) {
        vertices.emplace_back( gfx::basic_vertex::convert( Data.vertices[ index ], Data.origin ) );
    }
    gfx::calculate_tangents( vertices, gfx::index_array(), GL_TRIANGLES );
    return gfx::MakeCompactMesh( vertices, {}, Data.translucent, Parts.emplace_back().own );
}

// the parts of the mesh of the shape: the prefabs it holds, each where its vertices give what it gives placed, and the runs of its
// own triangles between them. returns: false when it holds no such prefab, or a run can't be made compact: its mesh is made whole then
bool
meshParts( shape_node::shapenode_data const &Data, PrefabNumbers const &Prefabs, std::vector<shape_blocks::MeshPart> &Parts, std::size_t &Placed ) {

    std::size_t next { 0 }; // the first vertex not in a part yet
    std::size_t placed { 0 };
    for( auto const &piece : Data.pieces ) {
        if( ( piece.geometry >= Prefabs.byGeometry.size() ) || ( piece.first < next ) ) { continue; }
        auto const prefab { Prefabs.byGeometry[ piece.geometry ] };
        auto const &geometry { Prefabs.library.Vertices( piece.geometry ) };
        if( ( prefab == shape_blocks::Segment::own ) || ( false == prefab_blocks::Matches( piece, geometry, Data.vertices ) ) ) { continue; }
        if( ( piece.first > next ) && ( false == addRun( Data, next, piece.first, Parts ) ) ) { return false; }
        auto &part { Parts.emplace_back() };
        part.prefab = prefab;
        part.rotation = piece.rotation;
        part.offset = glm::vec3 { piece.offset - Data.origin };
        next = piece.first + geometry.size();
        ++placed;
    }
    if( placed == 0 ) { return false; }
    if( ( next < Data.vertices.size() ) && ( false == addRun( Data, next, Data.vertices.size(), Parts ) ) ) { return false; }
    Placed += placed;
    return true;
}

// adds the shape to the block which holds the shapes of its section whole: its record, its mesh and its node. Prefabs: those of the
// file (world.terrain.prefabs), none without them
void
addWholeShape( shape_node const &Shape, std::uint32_t const Cell, shape_blocks::SectionBlock &Block, MaterialNumbers const &Materials, PrefabNumbers const *Prefabs, StoredCounts &Counts ) {

    auto const &data { Shape.data() };
    shape_blocks::ShapeRecord record;
    record.material = Materials.byHandle.at( data.material );
    record.sourceVertices = static_cast<std::uint32_t>( data.vertices.size() );
    record.translucent = data.translucent;
    ++Counts.shapes;
    if( std::vector<shape_blocks::MeshPart> parts; ( Prefabs != nullptr ) && ( false == data.pieces.empty() ) && data.userdata.empty() && meshParts( data, *Prefabs, parts, Counts.placed ) ) {
        Block.Add( record, parts, Prefabs->meshes );
        Counts.welded += Block.shapes.back().vertexCount;
    }
    else {
        gfx::CompactMesh mesh;
        if( false == Shape.MakeCompactMesh( mesh ) ) {
            // no whole finite triangles: nothing the gpu can be given, left out
            mesh = {};
            ++Counts.refused;
        }
        Counts.welded += mesh.positions.size();
        Block.Add( record, mesh );
    }
    shape_blocks::ShapeNode node;
    node.cell = Cell;
    node.name = Shape.Name();
    node.center = data.area.center;
    node.radius = data.area.radius;
    node.rangeMinSquared = data.rangesquared_min;
    node.rangeMaxSquared = data.rangesquared_max;
    node.visible = data.visible;
    node.diffuse = data.lighting.diffuse;
    node.ambient = data.lighting.ambient;
    node.specular = data.lighting.specular;
    node.origin = data.origin;
    Block.nodes.push_back( std::move( node ) );
}

// the block which holds the shapes of the section whole, in the order the section makes their geometry (ShapesInOrder())
shape_blocks::SectionBlock
wholeShapeBlock( basic_section &Section, MaterialNumbers const &Materials, PrefabNumbers const *Prefabs, StoredCounts &Counts ) {

    shape_blocks::SectionBlock block;
    for( std::size_t index = 0; index < Section.m_cells.size(); ++index ) {
        if( auto const &cell { Section.m_cells[ index ] }; keptCell( cell ) ) {
            block.cells.emplace_back( static_cast<std::uint32_t>( index ), cell.m_area.radius );
        }
    }
    forEachWholeShape( Section, [ &block, &Materials, Prefabs, &Counts ]( shape_node &Shape, std::uint32_t const Cell ) {
        Shape.radius(); // the radius is worked out when it's first asked for
        addWholeShape( Shape, Cell, block, Materials, Prefabs, Counts ); } );
    return block;
}

// a section whose shapes go to the cache, and the tile of its block
struct StoredSection {
    world_geometry::tile_id tile;
    basic_section *section;
};

// the block of a section made and packed, with what it came to
struct PackedSection {
    shape_blocks::PackedBlock packed;
    std::string failure;
    StoredCounts counts;
    shape_spill::TerrainShapes terrain; // the shapes of the terrain files of the section, for the terrain of the spill (SpillShapes())
};

// visits the shapes of the terrain files the section holds, in the order the height layer takes them (basic_region::StoreHeights()):
// its own, then those of its cells, opaque before translucent
template <typename Visitor_>
void
forEachTerrainShape( basic_section const &Section, Visitor_ const &Visit ) {

    auto const visitList = [ &Visit ]( std::vector<shape_node> const &Shapes ) {
        for( auto const &shape : Shapes ) {
            if( shape.data().terrain && ( false == shape.data().vertices.empty() ) ) {
                Visit( shape );
            }
        }
    };
    visitList( Section.m_shapes );
    for( auto const &cell : Section.m_cells ) {
        visitList( cell.m_shapesopaque );
        visitList( cell.m_shapestranslucent );
    }
}

// numbers the materials of the sections, in the order of the sections and of their shapes. the materials are gathered on the
// threads of the pool and numbered on one thread, so the numbers are the same gathered on one thread or on many
void
numberWholeShapeMaterials( std::vector<StoredSection> const &Sections, MaterialNumbers &Materials ) {

    std::vector<std::vector<material_handle>> materials( Sections.size() );
    Workers().run( Sections.size(), worker_pool::capacity(), [ &materials, &Sections ]( std::size_t const Index ) {
        materials[ Index ] = wholeShapeMaterials( *Sections[ Index ].section ); } );
    for( auto const &section : materials ) {
        for( auto const material : section ) { Materials.add( material ); }
    }
}

// makes, encodes and packs the block of the section. the shapes of a section waiting in the spill of the first load (world.streaming)
// are put into it for the block and let go of again, but by a section whose geometry is made already, which keeps them as it does
// without the spill (basic_region::ReleaseStoredShapes()). Terrain: its terrain shapes are copied for the terrain of the spill.
// Prefabs: those of the file (world.terrain.prefabs), none without them
PackedSection
packWholeShapeBlock( StoredSection const &Stored, MaterialNumbers const &Materials, PrefabNumbers const *Prefabs, shape_spill::Spill const *Spill, bool const Terrain ) {

    PackedSection result;
    auto &section { *Stored.section };
    auto const spilled { ( Spill != nullptr ) && ( false == section.spilledShapes.empty() ) };
    if( spilled && ( false == section.Unspill( *Spill ) ) ) {
        section.ReleaseShapes();
        result.failure = std::format( "a shape of the spill \"{}\" can't be read back", Spill->Path().string() );
        return result;
    }
    shape_blocks::PlacedBlock placed { Stored.tile, section.area().radius, shape_blocks::Encode( wholeShapeBlock( section, Materials, Prefabs, result.counts ) ) };
    result.failure = shape_blocks::Pack( std::move( placed ), result.packed );
    if( Terrain ) {
        forEachTerrainShape( section, [ &result ]( shape_node const &Shape ) {
            result.terrain.Add( Shape.data().material, Shape.data().vertices ); } );
    }
    if( spilled && ( false == section.m_geometrycreated ) ) {
        section.ReleaseShapes();
    }
    return result;
}

// packs the blocks of the sections for shape_blocks::Write(), which asks for them in the order given to both: the next blocks of
// the file are made and packed a batch at a time on the threads of the pool, each section's shapes being its own, and each is let
// go of once the file takes it. a large scenery holds one batch of blocks packed, rather than all of them, besides its shapes
class WholeShapeBlockPacker {

public:
    // Spill: the spill of the first load the shapes of the sections wait in (world.streaming), or none. Terrain: the terrain of the
    // spill the terrain shapes of the sections go to, by the numbers of the sections, or none
    WholeShapeBlockPacker( std::vector<StoredSection> const &Sections, std::vector<std::size_t> const &Order, MaterialNumbers const &Materials, PrefabNumbers const *Prefabs, shape_spill::Spill const *Spill, shape_spill::TerrainSpill *Terrain ) :
        sections { Sections },
        materials { Materials },
        prefabs { Prefabs },
        fileOrder { Order },
        spill { Spill },
        terrain { Terrain } {}
    // hands over the packed block of the section Index. returns: the empty string on success, the reason of the failure otherwise
    std::string Pack( std::size_t const Index, world_cache::PackedTile &Packed ) {
        if( false == packed.contains( Index ) ) { packBatch(); }
        if( false == packed.contains( Index ) ) { packed.try_emplace( Index, packWholeShapeBlock( sections[ Index ], materials, prefabs, spill, terrain != nullptr ) ); }
        auto node { packed.extract( Index ) };
        auto &section { node.mapped() };
        if( terrain != nullptr ) {
            terrain->Add( Index, section.terrain );
        }
        counts.shapes += section.counts.shapes;
        counts.welded += section.counts.welded;
        counts.refused += section.counts.refused;
        counts.placed += section.counts.placed;
        Packed = std::move( section.packed.tile );
        failure = std::move( section.failure );
        return failure;
    }
    StoredCounts const &Counts() const { return counts; }
    // the failure of the last block handed over
    std::string const &Failure() const { return failure; }

private:
    // makes and packs the next batch of the blocks of the file
    void packBatch() {
        auto const threads { std::min( worker_pool::capacity(), packingThreads ) };
        auto const count { std::min( threads * batchPerThread, fileOrder.size() - nextInOrder ) };
        std::vector<PackedSection> batch( count );
        Workers().run( count, threads, [ this, &batch ]( std::size_t const Index ) {
            batch[ Index ] = packWholeShapeBlock( sections[ fileOrder[ nextInOrder + Index ] ], materials, prefabs, spill, terrain != nullptr ); } );
        for( std::size_t index = 0; index < count; ++index ) {
            packed.try_emplace( fileOrder[ nextInOrder + index ], std::move( batch[ index ] ) );
        }
        nextInOrder += count;
    }

    // the blocks a thread makes in a batch: enough for the threads to share out blocks of different sizes evenly
    static constexpr std::size_t batchPerThread { 4 };
    // the threads which make blocks at once at most: each holds the copies of the shapes of its section it packs, tens of MB for the
    // large sections of the terrain, over all the shapes still held. on line 107 the peak of the first load is in this write with 16
    // threads, ~360 MB above that with 8, which take about a second more
    static constexpr std::size_t packingThreads { 8 };
    std::vector<StoredSection> const &sections;
    MaterialNumbers const &materials;
    PrefabNumbers const *prefabs;
    std::vector<std::size_t> const &fileOrder; // the sections in the order of the file (shape_blocks::FileOrder())
    shape_spill::Spill const *spill;
    shape_spill::TerrainSpill *terrain;
    std::size_t nextInOrder { 0 }; // the place in fileOrder of the next batch
    std::unordered_map<std::size_t, PackedSection> packed; // the blocks of the batch not handed over yet
    StoredCounts counts;
    std::string failure;
};

} // namespace

bool
basic_region::StoreShapes( std::string const &Filename, std::uint64_t const Engine, std::uint64_t const Source ) {

    auto const start { std::chrono::steady_clock::now() };
    for( auto const &[ key, section ] : m_sections ) {
        if( ( false == shape_blocks::SectionTile( key.face, key.row, key.column ).has_value() ) && holdsShapes( *section ) ) {
            // the cache can't hold it, so it holds none: the shapes stay with their sections and the next start reads the scenery again
            WriteLog( "Shape cache not written: the shapes of the scenery reach beyond the 16384 km the cache keeps, they are made from the scenery" );
            return false;
        }
        if( ( key.face != world_geometry::plane_face ) && holdsShapes( *section ) ) {
            // world.planet: the cache holds the shapes in the axes of the scenery, those placed on the body aren't for it
            WriteLog( "Shape cache not written: shapes of the scenery were placed on the body, they are made from the scenery" );
            return false;
        }
    }
    // the sections with shapes and the names of their materials, in the order of the region, all known ahead of the blocks. the
    // blocks are made and packed a batch at a time as the file takes them, and let go of once written: a large scenery holds one batch
    // of blocks besides its shapes, which stay with their sections until the file is written and read back. with the spill of the
    // first load (world.streaming) they wait in the spill instead, and a section holds them only while its block is made
    if( shapeSpill != nullptr ) {
        shapeSpill->Finish();
    }
    std::vector<StoredSection> sections;
    std::vector<std::pair<world_geometry::tile_id, float>> table;
    for( auto const &[ key, section ] : m_sections ) {
        auto const tile { shape_blocks::SectionTile( key.face, key.row, key.column ) };
        if( ( false == tile.has_value() ) || ( false == holdsShapes( *section ) ) ) { continue; }
        sections.emplace_back( *tile, section.get() );
        table.emplace_back( *tile, section->area().radius );
    }
    MaterialNumbers materials;
    numberWholeShapeMaterials( sections, materials );
    // world.terrain.prefabs: the library holds the shapes of template instances noted while the tape was recorded, none without it
    std::optional<PrefabNumbers> prefabs;
    if( prefabLibrary.Size() > 0 ) {
        prefabs.emplace( prefabLibrary );
    }
    auto const *usedPrefabs { prefabs.has_value() ? &*prefabs : nullptr };
    auto const order { shape_blocks::FileOrder( table ) };
    WholeShapeBlockPacker packer { sections, order, materials, usedPrefabs, shapeSpill.get(), terrainSpill.get() };
    auto const pack = [ &packer ]( std::size_t const Index, world_cache::PackedTile &Packed ) { return packer.Pack( Index, Packed ); };
    std::vector<gfx::CompactMesh> const noPrefabs;
    // kept in a file shared by the scenarios which make the same one (scene/sharedcache.h), stamped with its key there rather than with
    // the source hash, which the file of the scenario, its index, holds
    shape_blocks::FileHead const head { materials.names.names, Engine, 0, ( usedPrefabs != nullptr ? usedPrefabs->meshes : noPrefabs ) };
    std::string shared;
    auto const error { shared_cache::Write( FileOnDiskToWrite( Filename ), Source, [ &table, &order, &head, &pack ]( std::ostream &Output ) {
        if( auto const failure { shape_blocks::Write( Output, table, order, head, pack ) }; false == failure.empty() ) {
            throw world_cache::write_failure( failure );
        } }, shared ) };
    if( false == packer.Failure().empty() ) {
        ErrorLog( std::format( "Bad shape cache: \"{}\" couldn't be written: {}", Filename, packer.Failure() ) );
        return false;
    }
    if( false == error.empty() ) {
        ErrorLog( std::format( "Bad shape cache: \"{}\" couldn't be written: {}", Filename, error ) );
        return false;
    }
    WriteLog( std::format( "Shape cache written: \"{}\", {} sections, {} shapes welded into {} vertices, {} left out as not whole finite triangles, in {} ms",
        Filename, sections.size(), packer.Counts().shapes, packer.Counts().welded, packer.Counts().refused,
        std::chrono::duration_cast<std::chrono::milliseconds>( std::chrono::steady_clock::now() - start ).count() ) );
    WriteLog( std::format( R"(Shape cache: "{}" stands for the shared file "{}")", Filename, shared ) );
    if( usedPrefabs != nullptr ) {
        WriteLog( std::format( "Shape cache: {} prefabs of the {} geometries of template instances, placed {} times (world.terrain.prefabs)",
            usedPrefabs->meshes.size(), prefabLibrary.Size(), packer.Counts().placed ) );
    }
    if( shapeSpill != nullptr ) {
        std::size_t spilled { 0 };
        for( auto const &[ key, section ] : m_sections ) {
            spilled += section->spilledShapes.size();
        }
        WriteLog( std::format( "Shape spill: {} shapes, {:.1f} MB, read back from \"{}\" into the blocks of the cache (world.streaming)",
            spilled, static_cast<double>( shapeSpill->Size() ) / ( 1024.0 * 1024.0 ), shapeSpill->Path().string() ) );
    }
    return true;
}

void
basic_region::ReleaseStoredShapes() {

    prefabLibrary.Clear();
    // the cache holds them now, and the sections make them of it as they're drawn; one drawn already wouldn't, so it keeps its own
    for( auto const &[ key, section ] : m_sections ) {
        if( shape_blocks::SectionTile( key.face, key.row, key.column ).has_value() && ( false == section->m_geometrycreated ) ) {
            section->ReleaseShapes();
        }
    }
    if( shapeSpill == nullptr ) { return; }
    // nor are they put back from the spill any more
    for( auto const &[ key, section ] : m_sections ) {
        std::vector<shape_spill::Record>().swap( section->spilledShapes );
    }
    shapeSpill.reset();
    terrainSpill.reset();
}

bool
basic_region::SpillShapes( std::string const &Cachefile, std::string const &Heightsfile ) {

    shape_spill::RemoveStaleFiles( Cachefile );
    std::unique_ptr<shape_spill::TerrainSpill> terrain;
    if( false == Heightsfile.empty() ) {
        shape_spill::RemoveStaleFiles( Heightsfile );
        terrain = std::make_unique<shape_spill::TerrainSpill>( shape_spill::FileName( Heightsfile ) );
        if( false == terrain->Ok() ) {
            ErrorLog( std::format( "Bad file: the spill \"{}\" can't be opened, the shapes are held in their sections while the scenery loads", terrain->Path().string() ) );
            return false;
        }
    }
    auto spill { std::make_unique<shape_spill::Spill>( shape_spill::FileName( Cachefile ) ) };
    if( false == spill->Ok() ) {
        ErrorLog( std::format( "Bad file: the spill \"{}\" can't be opened, the shapes are held in their sections while the scenery loads", spill->Path().string() ) );
        return false;
    }
    WriteLog( std::format( "Shape spill: the shapes go to \"{}\" while the scenery loads (world.streaming)", spill->Path().string() ) );
    if( terrain != nullptr ) {
        WriteLog( std::format( "Shape spill: the terrain of the height layer goes to \"{}\" as the blocks of the cache of the shapes are made (world.streaming)", terrain->Path().string() ) );
    }
    shapeSpill = std::move( spill );
    terrainSpill = std::move( terrain );
    return true;
}

void
basic_region::RestoreSpilledShapes() {

    if( shapeSpill == nullptr ) { return; }
    // the height layer is made of the shapes held then
    terrainSpill.reset();
    shapeSpill->Finish();
    std::size_t sections { 0 };
    std::size_t shapes { 0 };
    std::size_t lost { 0 };
    for( auto const &[ key, section ] : m_sections ) {
        if( section->spilledShapes.empty() ) { continue; }
        // what a block being made left in the section goes first, so the shapes come back whole, in the order they came
        section->ReleaseShapes();
        if( false == section->Unspill( *shapeSpill ) ) {
            ++lost;
        }
        ++sections;
        shapes += section->spilledShapes.size();
        std::vector<shape_spill::Record>().swap( section->spilledShapes );
    }
    if( lost > 0 ) {
        ErrorLog( std::format( "Bad file: the spill \"{}\" can't be read back whole, {} sections are without some of their shapes", shapeSpill->Path().string(), lost ) );
    }
    WriteLog( std::format( "Shape spill: {} shapes put back into {} sections, held there as without world.streaming", shapes, sections ) );
    shapeSpill.reset();
}

basic_region::HeightsStored
basic_region::StoreHeights( std::string const &Filename, std::uint64_t const Engine, std::uint64_t const Source, height_layer::Heightmap const &Terrain ) {

    auto const start { std::chrono::steady_clock::now() };
    std::vector<height_layer::Surface> surfaces;
    MaterialNames names;
    if( terrainSpill != nullptr ) {
        // the terrain shapes StoreShapes() wrote to the spill, in the order of the sections and of their shapes, as they're held without it
        terrainSpill->Finish();
        if( auto const whole { terrainSpill->Visit( [ &surfaces, &names ]( material_handle const Material, std::span<world_vertex const> const Vertices ) {
            surfaces.emplace_back( Vertices, names.of( materialName( Material ) ) ); } ) };
            false == whole ) {
            ErrorLog( std::format( R"(Bad height layer: "{}" couldn't be written: the terrain of the spill "{}" can't be read back)", Filename, terrainSpill->Path().string() ) );
            return HeightsStored::failed;
        }
        WriteLog( std::format( "Shape spill: the height layer made of {} terrain shapes, {:.1f} MB, read back from \"{}\" (world.streaming)",
            surfaces.size(), static_cast<double>( terrainSpill->Size() ) / ( 1024.0 * 1024.0 ), terrainSpill->Path().string() ) );
    }
    else {
        for( auto const &[ key, section ] : m_sections ) {
            forEachTerrainShape( *section, [ &surfaces, &names ]( shape_node const &Shape ) {
                surfaces.emplace_back( std::span<world_vertex const> { Shape.data().vertices }, names.of( shapeMaterial( Shape ) ) ); } );
        }
    }
    if( surfaces.empty() && Terrain.chunks.empty() ) {
        WriteLog( "Height layer not written: the scenery has neither terrain files nor heightmap terrain" );
        return HeightsStored::nothing;
    }
    height_layer::Summary summary;
    // shared as the cache of the shapes is (scene/sharedcache.h)
    std::string shared;
    if( auto const error { shared_cache::Write( FileOnDiskToWrite( Filename ), Source, [ &surfaces, &Terrain, &names, Engine, &summary ]( std::ostream &Output ) {
        if( auto const failure { height_layer::Write( Output, surfaces, Terrain, names.names, Engine, 0, summary ) }; false == failure.empty() ) {
            throw world_cache::write_failure( failure );
        } }, shared ) };
        false == error.empty() ) {
        ErrorLog( std::format( "Bad height layer: \"{}\" couldn't be written: {}", Filename, error ) );
        return HeightsStored::failed;
    }
    std::string levels;
    for( std::size_t lod = 0; lod < summary.tiles.size(); ++lod ) {
        levels += std::format( "{}{}", lod == 0 ? "" : "/", summary.tiles[ lod ] );
    }
    WriteLog( std::format( "Height layer written: \"{}\", {} shapes of terrain files, {} heightmap chunks; tiles of the levels {} to {}: {}, {} of the finest with holes; {:.1f} km² covered, {:.1f} MB, in {} ms",
        Filename, surfaces.size(), Terrain.chunks.size(), height_layer::finestLevel, height_layer::coarsestLevel, levels, summary.holes, summary.area,
        static_cast<double>( summary.bytes ) / ( 1024.0 * 1024.0 ), std::chrono::duration_cast<std::chrono::milliseconds>( std::chrono::steady_clock::now() - start ).count() ) );
    WriteLog( std::format( R"(Height layer: "{}" stands for the shared file "{}")", Filename, shared ) );
    return HeightsStored::written;
}

void
basic_region::AttachStoredShapes( std::shared_ptr<shape_blocks::Reader> const &Reader ) {

    std::size_t attached { 0 };
    auto const streams { basic_section::StreamsShapes() };
    for( auto const &[ tile, radius ] : Reader->Sections() ) {
        auto const place { tile.to_face_ij() };
        section_key const key { static_cast<std::int32_t>( place.j ), static_cast<std::int32_t>( place.i ), place.face };
        auto &target { m_sections[ key ] };
        // world.planet: a section of the plane of the scenery goes onto the body whole (scene/placedblocks.h)
        auto const flat { sections_on_tiles() && ( key.face == world_geometry::plane_face ) };
        if( target == nullptr ) {
            target = std::make_unique<basic_section>();
            if( flat ) {
                target->KeepFlat();
            }
            target->center( section_center( key ) );
            if( false == flat ) {
                index_section( key, target.get() );
            }
        }
        if( flat ) {
            placeFlatSection( key, *target );
        }
        // a section drawn before kept its shapes (ReleaseStoredShapes()), which are its ground then, as without world.terrain
        if( ( true == target->m_geometrycreated ) && holdsShapes( *target ) ) { continue; }
        // the ground of the logic is read of the block whatever is drawn
        target->groundBlock = basic_section::ShapeBlockSource { Reader, tile, true, target->BodyFrame() };
        if( true == target->m_geometrycreated ) { continue; }
        target->m_area.radius = std::max( target->m_area.radius, radius );
        basic_section::note_radius( target->m_area.radius );
        if( streams ) {
            auto shapes { std::make_shared<basic_section::StreamedShapes>() };
            shapes->section = target.get();
            shapes->source = basic_section::ShapeBlockSource { Reader, tile, true, target->BodyFrame() };
            shapes->job = std::make_shared<StreamedShapesJob>( shapes, shapes->source );
            target->streamedShapes = std::move( shapes );
        }
        else {
            target->shapeBlock = basic_section::ShapeBlockSource { Reader, tile, true, target->BodyFrame() };
        }
        ++attached;
    }
    storesGround = true;
    WriteLog( std::format( "Shape cache: \"{}\", the shapes of {} sections made from it alone (world.terrain)", Reader->FileName(), attached ) );
    if( streams ) {
        WriteLog( "Shape cache: the shapes of the sections are made and let go of by the geometry streamer (world.streaming)" );
    }
}

// looks through the region file whose layout was checked, and gives each section its place in the file to load its geometry from when
// it comes into use, with its bounding area at once so it can be culled before. returns: true on success, false otherwise
bool
basic_region::defer_sections( std::ifstream &Input, std::string const &Filename, std::uint32_t const Sectionlimit, bool const Ownfile ) {

    auto const file { std::make_shared<std::string const>( Filename ) };
    Input.clear();
    Input.seekg( 2 * sizeof( std::uint32_t ), std::ios::beg );
    auto sectioncount { sn_utils::ld_uint32( Input ) };
    std::size_t deferred { 0 };
    while( sectioncount-- > 0 ) {
        std::uint32_t sectionindex { 0 };
        std::uint32_t sectionsize { 0 };
        if( auto const error { region_file::read_section_header( Input, Sectionlimit, sectionindex, sectionsize ) }; false == error.empty() ) {
            ErrorLog( "Bad file: \"" + Filename + "\" " + error + ", the geometry it holds is missing" );
            return false;
        }
        auto const dataoffset { static_cast<std::uint64_t>( Input.tellg() ) };
        auto const datasize { sectionsize - region_file::section_header_size };
        // the section data, after the index and the size its header holds, begins with its bounding area
        bounding_area area;
        area.deserialize( Input );
        if( false == Input.good() ) {
            ErrorLog( "Bad file: \"" + Filename + "\" ends inside a section, the geometry it holds is missing" );
            return false;
        }
        auto const key { classic_section_key( sectionindex ) };
        auto &target { m_sections[ key ] };
        if( target == nullptr ) {
            target = std::make_unique<basic_section>();
            target->center( section_center( key ) );
            index_section( key, target.get() );
        }
        target->defer( region_block { file, dataoffset, datasize, Ownfile }, area );
        ++deferred;
        Input.seekg( static_cast<std::streamoff>( dataoffset + datasize ) );
    }
    WriteLog( std::format( R"(Region file: "{}" looked through, {} sections load their geometry as they come into use)", Filename, deferred ) );
    return true;
}

// removes the region file of specified scenario file, which turned out to be damaged, so the next start writes it anew
void
basic_region::discard_scene( std::string const &Scenariofile ) const {

    remove_damaged_region_file( region_file_name( Scenariofile ) );
}

// sends content of the class in legacy (text) format to provided stream
void
basic_region::export_as_text( std::ostream &Output ) const {

    for( auto const &[ key, section ] : m_sections ) {
        // text format export dumps only relevant basic objects from non-empty sections
        section->export_as_text( Output );
    }
}

// legacy method, links specified path piece with potential neighbours
void
basic_region::TrackJoin( TTrack *Track ) {
    // wyszukiwanie sąsiednich torów do podłączenia (wydzielone na użytek obrotnicy)
    TTrack *matchingtrack;
    int endpointid;
    if( Track->CurrentPrev() == nullptr ) {
        std::tie( matchingtrack, endpointid ) = find_path( Track->CurrentSegment()->FastGetPoint_0(), Track );
        switch( endpointid ) {
            case 0:
                Track->ConnectPrevPrev( matchingtrack, 0 );
                break;
            case 1:
                Track->ConnectPrevNext( matchingtrack, 1 );
                break;
            default:
                // no track there
                break;
        }
    }
    if( Track->CurrentNext() == nullptr ) {
        std::tie( matchingtrack, endpointid ) = find_path( Track->CurrentSegment()->FastGetPoint_1(), Track );
        switch( endpointid ) {
            case 0:
                Track->ConnectNextPrev( matchingtrack, 0 );
                break;
            case 1:
                Track->ConnectNextNext( matchingtrack, 1 );
                break;
            default:
                // no track there
                break;
        }
    }
}

// legacy method, triggers radio-stop procedure for all vehicles in 2km radius around specified location
void
basic_region::RadioStop( glm::dvec3 const &Location ) {

    auto const soundRange = 2000.f;
    auto const &sectionlist = sections( Location, soundRange );
    for( auto const *section : sectionlist ) {
        section->radio_stop( Location, soundRange );
    }
}

bool
OldSwitchTrackbedTexture( std::string_view const Name ) {

    static std::vector<std::string> const textures {
        "rkpd34r190-tpd1",
        "rkpd34r190-tpd2",
        "rkpd34r190-tpd-oil2",
        "rozkrz8r150-1pods-new",
        "rozkrz8r150-2pods-new",
        "rozkrz34r150-tpbps-new2",
        "rozkrz34r150-tpd1",
        "rz-1200-185",
        "zwr41r500",
        "zwrot-tpd-oil1",
        "zwrot34r300pods",
        "zwrot34r300pods-new",
        "zwrot34r300pods-old",
        "zwrotl65r1200pods-new",
        "zwrotp65r1200pods-new" };
    return std::ranges::any_of( textures, [ Name ]( std::string_view const Texture ) { return contains( Name, Texture ); } );
}

namespace {

// whether the shape has a blacklisted texture, part of old switch trackbed
bool
old_switch_trackbed( shape_node const &Shape ) {

    auto const materialname { GfxRenderer->Material( Shape.data().material )->GetName() };
    return OldSwitchTrackbedTexture( materialname );
}

} // namespace

void
basic_region::insert( shape_node const &Shape, scratch_data &Scratchpad, bool const Transform ) {

    if( Global.CreateSwitchTrackbeds && old_switch_trackbed( Shape ) ) { return; }
    // shape might need to be split into smaller pieces, so we create list of nodes instead of just single one
    // using deque so we can do single pass iterating and addding generated pieces without invalidating anything
    std::deque<shape_node> shapes { Shape };
    auto &shape = shapes.front();
    if( shape.m_data.vertices.empty() ) { return; }
    // world.planet with world.terrain: the shape for the cache of the shapes stays in the axes of the scenery (KeepShapesFlat())
    auto const flat { shapesFlat && Scratchpad.binary.terrainBlocks };

    // adjust input if necessary:
    if( true == Transform ) {
        // shapes generated from legacy terrain come with world space coordinates and don't need processing
        // world.terrain.prefabs: the shape of a template instance in its own frame, for its prefab
        auto const prefab { Scratchpad.binary.prefabs && Scratchpad.binary.templateShape && shape.m_data.userdata.empty() };
        std::vector<world_vertex> local;
        if( prefab ) {
            local = shape.m_data.vertices;
        }
        auto const offset { Scratchpad.location.offset.empty() ? glm::dvec3 { 0.0 } : Scratchpad.location.offset.top() };
        prefab_blocks::PlaceVertices( shape.m_data.vertices, Scratchpad.location.rotation, offset );
        auto moved { false };
        if( false == flat ) {
            moved = place_on_body( shape.m_data.vertices );
        }
        // calculate bounding area
        for( auto const &vertex : shape.m_data.vertices ) {
            shape.m_data.area.center += vertex.position;
        }
        shape.m_data.area.center /= shape.m_data.vertices.size();
        // trim the shape if needed. trimmed parts will be added to list as separate nodes
        // a part just trimmed is checked again before the next one
        std::size_t index { 0 };
        while( index < shapes.size() ) {
            if( false == RaTriangleDivider( shapes[ index ], shapes, flat ) ) {
                ++index;
            }
        }
        if( prefab && ( false == moved ) && ( shapes.size() == 1 ) ) {
            // placed whole, as its prefab placed would be
            shape.m_data.pieces.assign( 1, { prefabLibrary.Add( local ), 0, Scratchpad.location.rotation, offset } );
        }
    }
    else if( ( false == flat ) && place_on_body( shape.m_data.vertices ) ) {
        // the shapes of the terrain models come in the coordinates of the scenery, and go onto the body as well
        shape.m_data.area.center = middle_of( shape.m_data.vertices );
    }
    // move the data into appropriate section(s)
    for( auto &piece : shapes ) {
        insert_piece( piece, flat );
    }
}

void
basic_region::insert_piece( shape_node &Piece, bool const Flat ) {

    // with the potential splitting done we can calculate each chunk's bounding radius
    Piece.invalidate_radius();
    // a shape kept flat is where the placement puts it, for the region of its statement
    auto const &center { Piece.m_data.area.center };
    note_insert( Flat ? world_geometry::scenery_point( center ) : center );
    if( false == point_inside( center ) ) {
        // NOTE: nodes placed outside of region boundaries are discarded
        ErrorLog(
            "Bad scenario: shape node" + (
                Piece.m_name.empty() ?
                    "" :
                    " \"" + Piece.m_name + "\"" )
            + " placed in location outside region bounds (" + to_string( center ) + ")" );
        return;
    }
    if( shapesLeftOut ) {
        // only where it went was wanted (LeaveShapesOut())
        return;
    }
    auto &target { Flat ? flatSection( center ) : section( center ) };
    if( shapeSpill == nullptr ) {
        Piece.Owner( shapeOwner );
        noteOwned( target );
        target.insert( Piece );
    }
    else {
        SpillShape( Piece, target );
    }
}

void
basic_region::SpillShape( shape_node &Shape, basic_section &Section ) {

    Section.Spill( Shape, *shapeSpill );
    if( true == shapeSpill->Failed() ) {
        // a full disk: the shapes spilled so far go back into their sections, and the rest goes there as it comes
        ErrorLog( std::format( "Bad file: the spill \"{}\" can't be written, the shapes are held in their sections while the scenery loads", shapeSpill->Path().string() ) );
        RestoreSpilledShapes();
    }
}

void
basic_region::AdoptShapes( std::uint32_t const From, std::uint32_t const To ) {

    auto const found { ownedSections.find( From ) };
    if( found == ownedSections.end() ) { return; }
    auto const sections { std::move( found->second ) };
    ownedSections.erase( found );
    for( auto *section : sections ) {
        section->Adopt( From, To );
        if( To == 0 ) {
            section->MakeLateGeometry();
            continue;
        }
        if( auto &owned { ownedSections[ To ] }; std::ranges::find( owned, section ) == owned.end() ) {
            owned.push_back( section );
        }
    }
}

void
basic_region::MakeOwnedGeometry( std::uint32_t const Owner ) {

    if( auto const found { ownedSections.find( Owner ) }; found != ownedSections.end() ) {
        for( auto *section : found->second ) {
            section->MakeLateGeometry();
        }
    }
}

std::size_t
basic_region::DropShapes( std::uint32_t const Owner ) {

    auto const found { ownedSections.find( Owner ) };
    if( found == ownedSections.end() ) { return 0; }
    std::size_t dropped { 0 };
    for( auto *section : found->second ) {
        dropped += section->DropOwned( Owner );
    }
    ownedSections.erase( found );
    return dropped;
}

void
basic_region::noteOwned( basic_section &Section ) {

    if( shapeOwner == 0 ) { return; }
    ++ownedInserted;
    if( auto &owned { ownedSections[ shapeOwner ] }; std::ranges::find( owned, &Section ) == owned.end() ) {
        owned.push_back( &Section );
    }
}

// inserts provided lines in the region
void
basic_region::insert( lines_node Lines, scratch_data &Scratchpad ) {

    if( Lines.m_data.vertices.empty() ) { return; }
    // transform point coordinates if needed
    if( Scratchpad.location.rotation != glm::vec3( 0, 0, 0 ) ) {
        // rotate...
        auto const rotation = glm::radians( Scratchpad.location.rotation );
        for( auto &vertex : Lines.m_data.vertices ) {
            vertex.position = glm::rotateZ<double>( vertex.position, rotation.z );
            vertex.position = glm::rotateX<double>( vertex.position, rotation.x );
            vertex.position = glm::rotateY<double>( vertex.position, rotation.y );
        }
    }
    if( false == Scratchpad.location.offset.empty()
     && Scratchpad.location.offset.top() != glm::dvec3(0, 0, 0) ) {
        // ...and move
        auto const &offset = Scratchpad.location.offset.top();
        for( auto &vertex : Lines.m_data.vertices ) {
            vertex.position += offset;
        }
    }
    place_on_body( Lines.m_data.vertices );
    // calculate bounding area
    for( auto const &vertex : Lines.m_data.vertices ) {
        Lines.m_data.area.center += vertex.position;
    }
    Lines.m_data.area.center /= Lines.m_data.vertices.size();
    Lines.compute_radius();
    // move the data into appropriate section
    note_insert( Lines.m_data.area.center );
    if( point_inside( Lines.m_data.area.center ) ) {
        // NOTE: nodes placed outside of region boundaries are discarded
        auto &target { section( Lines.m_data.area.center ) };
        Lines.Owner( shapeOwner );
        noteOwned( target );
        target.insert( Lines );
    }
    else {
        ErrorLog(
            "Bad scenario: lines node" + (
                Lines.m_name.empty() ?
                    "" :
                    " \"" + Lines.m_name + "\"" )
            + " placed in location outside region bounds (" + to_string( Lines.m_data.area.center ) + ")" );
    }
}

bool
basic_region::works_outside( sound_source const &Sound ) {

    return Sound.range() <= 0.f;
}

void
basic_region::note_outside( void const *Node, std::string const &Name, glm::dvec3 const &Location ) {

    std::size_t constexpr limit { 50 };
    if( outsideNodes.size() >= limit || false == outsideNodes.insert( Node ).second ) { return; }
    ErrorLog( std::format(
        "Bad scenario: node{} placed in location outside region bounds ({})",
        Name.empty() ? std::string{} : " \"" + Name + "\"", to_string( Location ) ) );
    if( outsideNodes.size() == limit ) {
        ErrorLog( std::format( "Bad scenario: {} nodes outside region bounds, further ones aren't listed", limit ) );
    }
}

// find a vehicle located neares to specified location, within specified radius, optionally discarding vehicles without drivers
std::tuple<TDynamicObject *, float>
basic_region::find_vehicle( glm::dvec3 const &Point, float const Radius, bool const Onlycontrolled, bool const Findbycoupler ) {

    auto const &sectionlist = sections( Point, Radius );
    // go through sections within radius of interest, and pick the nearest candidate
    TDynamicObject *foundvehicle;
    TDynamicObject *nearestvehicle { nullptr };
    float founddistance;
    float nearestdistance { std::numeric_limits<float>::max() };

    for( auto const *section : sectionlist ) {
        std::tie( foundvehicle, founddistance ) = section->find( Point, Radius, Onlycontrolled, Findbycoupler );
        if( foundvehicle != nullptr
         && founddistance < nearestdistance ) {

            std::tie( nearestvehicle, nearestdistance ) = std::tie( foundvehicle, founddistance );
        }
    }
    return { nearestvehicle, nearestdistance };
}

// finds a path with one of its ends located in specified point. returns: located path and id of the matching endpoint
std::tuple<TTrack *, int>
basic_region::find_path( glm::dvec3 const &Point, TTrack const *Exclude ) {

    // TBD: throw out of bounds exception instead of checks all over the place..?
    if( point_inside( Point ) ) {

        return section( Point ).find( Point, Exclude );
    }

    return { nullptr, -1 };
}

// finds a traction piece with one of its ends located in specified point. returns: located traction piece and id of the matching endpoint
std::tuple<TTraction *, int>
basic_region::find_traction( glm::dvec3 const &Point, TTraction const *Exclude ) {

    // TBD: throw out of bounds exception instead of checks all over the place..?
    if( point_inside( Point ) ) {

        return section( Point ).find( Point, Exclude );
    }

    return { nullptr, -1 };
}

// finds a traction piece located nearest to specified point, sharing section with specified other piece and powered in specified direction. returns: located traction piece
std::tuple<TTraction *, int>
basic_region::find_traction( glm::dvec3 const &Point, TTraction const *Other, int const Currentdirection ) {

    auto const &sectionlist = sections( Point, 0.f );
    // go through sections within radius of interest, and pick the nearest candidate
    TTraction *tractionfound;
    TTraction *tractionnearest { nullptr };
    float distancefound;
    float distancenearest { std::numeric_limits<float>::max() };
    int endpointfound;
    int endpointnearest { -1 };

    for( auto const *section : sectionlist ) {
        std::tie( tractionfound, endpointfound, distancefound ) = section->find( Point, Other, Currentdirection );
        if( tractionfound != nullptr
         && distancefound < distancenearest ) {

            std::tie( tractionnearest, endpointnearest, distancenearest ) = std::tie( tractionfound, endpointfound, distancefound );
        }
    }
    return { tractionnearest, endpointnearest };
}

namespace {

// the place of the middle of a cell in centimetres, to find the cell a reach names
std::tuple<long long, long long, long long> centreKey( glm::dvec3 const &Centre ) {

    return { std::llround( Centre.x * 100.0 ), std::llround( Centre.y * 100.0 ), std::llround( Centre.z * 100.0 ) };
}

} // namespace

std::vector<basic_cell *>
basic_section::TractionEndCells() {

    std::vector<basic_cell *> cells;
    for( auto &cell : m_cells ) {
        if( cell.holds_traction_end() ) { cells.push_back( &cell ); }
    }
    return cells;
}

void
basic_section::RaiseCellReach( basic_cell &Cell, float const Radius ) {

    Cell.reach( Radius );
    m_area.radius = std::max(
        m_area.radius,
        static_cast<float>( glm::length( m_area.center - Cell.area().center ) + Cell.area().radius ) );
    note_radius( m_area.radius );
}

std::vector<basic_region::cell_reach>
basic_region::TractionCellReach() {

    std::vector<cell_reach> reach;
    for( auto const &section : m_sections | std::views::values ) {
        if( section == nullptr ) { continue; }
        for( auto const *cell : section->TractionEndCells() ) {
            reach.emplace_back( cell->area().center, cell->area().radius );
        }
    }
    return reach;
}

std::size_t
basic_region::RaiseCellReach( std::span<cell_reach const> const Reach ) {

    std::map<std::tuple<long long, long long, long long>, std::pair<basic_section *, basic_cell *>> cells;
    for( auto const &section : m_sections | std::views::values ) {
        if( section == nullptr ) { continue; }
        for( auto *cell : section->TractionEndCells() ) {
            cells.try_emplace( centreKey( cell->area().center ), section.get(), cell );
        }
    }
    std::size_t refused { 0 };
    for( auto const &reach : Reach ) {
        auto const found { traction_reach::Sane( reach ) ? cells.find( centreKey( reach.centre ) ) : cells.end() };
        if( found == cells.end() ) {
            ++refused;
            continue;
        }
        auto const &[ section, cell ] { found->second };
        section->RaiseCellReach( *cell, reach.radius );
    }
    return refused;
}

// finds sections inside specified sphere. returns: list of sections
std::vector<basic_section *> const &
basic_region::sections( glm::dvec3 const &Point, float const Radius ) {

    sections( Point, Radius, m_scratchpad.sections );
    return m_scratchpad.sections;
}

void
basic_region::PrefetchShapes( glm::dvec3 const &Point, std::vector<route_prefetch::RoutePoint> const &Route, std::chrono::steady_clock::duration const Budget ) const {

    auto const deadline { std::chrono::steady_clock::now() + Budget };
    auto drawRange { mainDrawRange().load() };
    if( drawRange <= 0.f ) {
        // the main view wasn't drawn yet (the loading screen): as far as it reaches without the fog
        drawRange = Global.BaseDrawRange * Global.fDistanceFactor;
    }
    auto const ring { static_cast<double>( drawRange ) + EU07_SECTIONSIZE };
    auto const edgeDistance = [ &Point ]( basic_section const &Section ) {
        return std::max( 0.0, glm::length( Section.area().center - Point ) - static_cast<double>( Section.area().radius ) ); };
    std::vector<basic_section *> inRing;
    if( sections_on_tiles() ) {
        sections( Point, static_cast<float>( ring ), inRing );
    }
    else {
        ringSquare( *this, Point, drawRange, inRing );
    }
    std::vector<std::pair<double, basic_section *>> geometry;
    auto const round { prefetchRound().fetch_add( 1 ) + 1 };
    for( auto *section : inRing ) {
        if( section->streamedShapes != nullptr ) {
            section->streamedShapes->ringRound.store( round );
        }
        auto const distance { edgeDistance( *section ) };
        section->PrefetchShapes( static_cast<float>( distance ) );
        // a section without streaming shapes has none to wait for, so its tracks and traction are made ahead at once
        if( section->ShapesMade() && section->geometry_pending() ) {
            geometry.emplace_back( distance, section );
        }
    }
    // the route ahead of the ring: the sections it meets, each looked for at the points of the route
    std::vector<route_prefetch::Hit<basic_section>> hits;
    std::vector<basic_section *> found;
    for( auto const &point : Route ) {
        sections( point.position, 0.f, found );
        for( auto *section : found ) {
            hits.emplace_back( section, point.distance, std::ranges::find( inRing, section ) != inRing.end(), section->ShapesMade() );
        }
    }
    for( auto const &hit : route_prefetch::Requests( std::move( hits ), route_prefetch::inFlight ) ) {
        hit.section->PrefetchShapes( static_cast<float>( hit.distance ) );
    }
    makeGeometryAhead( geometry, deadline );
}

void
basic_region::MakeCellsAhead( glm::dvec3 const &Point, std::chrono::steady_clock::duration const Budget ) const {

    auto const drawRange { mainDrawRange().load() };
    if( drawRange <= 0.f ) { return; }
    auto const deadline { std::chrono::steady_clock::now() + Budget };
    std::vector<basic_section *> inRing;
    if( sections_on_tiles() ) {
        sections( Point, drawRange + static_cast<float>( EU07_SECTIONSIZE ), inRing );
    }
    else {
        ringSquare( *this, Point, drawRange, inRing );
    }
    std::vector<std::pair<double, basic_section *>> started;
    for( auto *section : inRing ) {
        if( section->m_geometrycreated && section->geometry_pending() ) {
            started.emplace_back( glm::length( section->area().center - Point ), section );
        }
    }
    makeGeometryAhead( started, deadline );
}

std::vector<route_prefetch::RoutePoint>
basic_region::RouteAhead( TDynamicObject *Vehicle ) {

    if( Vehicle == nullptr ) {
        routeHeading.Reset();
        return {};
    }
    auto const position { Vehicle->GetPosition() };
    auto const heading { routeHeading.Update( Vehicle, position ) };
    auto const reach { route_prefetch::Reach( Vehicle->GetVelocity() / 3.6 ) };
    auto *track { Vehicle->GetTrack() };
    if( ( reach <= 0.0 ) || ( glm::length( heading ) < 0.5 ) || ( track == nullptr ) ) {
        return {};
    }
    return route_prefetch::Follow( track, position, heading, reach );
}

namespace {

// the sections within the radius of the point put on the list, each section looked at once
void take_sections_near( std::map<section_key, std::unique_ptr<basic_section>> const &All, glm::dvec3 const &Point, float const Radius, std::vector<basic_section *> &Sections ) {

    for( auto const &[ key, section ] : All ) {
        if( glm::length2( section->area().center - Point ) <= sq( section->area().radius + Radius ) ) {
            Sections.emplace_back( section.get() );
        }
    }
}

} // namespace

// finds sections inside specified sphere, put in the list given in place of what it held
void
basic_region::sections( glm::dvec3 const &Point, float const Radius, std::vector<basic_section *> &Sections ) const {

    Sections.clear();

    if( sections_on_tiles() ) {
        // the tiles of the cube have no rows and columns across the edges of its faces: the sections near the point are looked for in
        // the cubes of space their centres can lie in, as far as the radius and the largest section reach
        auto const reach { static_cast<double>( Radius ) + basic_section::largest_radius() };
        auto const low { tile_cube_corner( Point - reach ) };
        auto const high { tile_cube_corner( Point + reach ) };
        auto const span { high - low + glm::i64vec3 { 1 } };
        auto const cubes { span.x * span.y * span.z };
        if( cubes > static_cast<std::int64_t>( m_sections.size() ) ) {
            // more cubes than sections
            take_sections_near( m_sections, Point, Radius, Sections );
            return;
        }
        std::vector<std::pair<section_key, basic_section *>> found;
        for( std::int64_t index = 0; index < cubes; ++index ) {
            gather_tile_sections(
                tile_cube_key( low + glm::i64vec3 { index / ( span.y * span.z ), index / span.z % span.y, index % span.z } ),
                Point, Radius, found );
        }
        // in the order of their keys, as the whole region gives them
        std::ranges::sort( found, {}, &std::pair<section_key, basic_section *>::first );
        for( auto const &[ key, section ] : found ) {
            Sections.emplace_back( section );
        }
        return;
    }

    auto const centerx { static_cast<int>( std::floor( Point.x / EU07_SECTIONSIZE + EU07_REGIONSIDESECTIONCOUNT / 2 ) ) };
    auto const centerz { static_cast<int>( std::floor( Point.z / EU07_SECTIONSIZE + EU07_REGIONSIDESECTIONCOUNT / 2 ) ) };
    auto const sectioncount { 2 * static_cast<int>( std::ceil( Radius / EU07_SECTIONSIZE ) ) };

    int const originx = centerx - sectioncount / 2;
    int const originz = centerz - sectioncount / 2;

    auto const padding { 0.0 }; // { EU07_SECTIONSIZE * 0.25 }; // TODO: check if we can get away with padding of 0

    for( int row = originz; row <= originz + sectioncount; ++row ) {
        for( int column = originx; column <= originx + sectioncount; ++column ) {
            if( false == section_in_region( row, column ) ) { continue; }

            auto *section { find_section( row, column ) };
            if( section != nullptr
             && glm::length2(section->area().center - Point) <= sq(section->area().radius + padding + Radius) ) {

                Sections.emplace_back( section );
            }
        }
    }
}

// checks whether specified point is within boundaries of the region
bool
basic_region::point_inside( glm::dvec3 const &Location ) const {

    if( false == region_bounded() ) {
        // as far as the nodes reach; a broken point still stays out, and so does one far beyond any world (a typo such as 1e13),
        // whose section key wouldn't fit in its integers: a million kilometres, past the Moon
        constexpr double sanity_bound { 1e9 };
        return std::isfinite( Location.x ) && std::isfinite( Location.z )
            && std::abs( Location.x ) < sanity_bound && std::abs( Location.z ) < sanity_bound;
    }
    double const regionboundary = EU07_REGIONSIDESECTIONCOUNT / 2 * EU07_SECTIONSIZE;
    return Location.x > -regionboundary && Location.x < regionboundary && Location.z > -regionboundary && Location.z < regionboundary;
}

namespace {

// the lines of the grid of the sections around a triangle
struct grid_square {
    double x0;
    double x1;
    double z0;
    double z1;
};

bool
within_square( std::vector<world_vertex> const &Triangle, grid_square const &Square ) {

    return std::ranges::all_of( Triangle, [ &Square ]( world_vertex const &Vertex ) {
        return Vertex.position.x >= Square.x0 && Vertex.position.x <= Square.x1
            && Vertex.position.z >= Square.z0 && Vertex.position.z <= Square.z1; } );
}

// the side of the triangle a line of the grid cuts the deepest: 0=AB, 1=BC, 2=CA; +4=podział po OZ; +8 na x1/z1. -1 where none cuts it
int
side_to_divide( std::vector<world_vertex> const &Triangle, grid_square const &Square ) {

    int divide { -1 };
    double min { 0.0 };
    auto const consider = [ &Triangle, &divide, &min ]( int const Axis, double const Line, int const Code ) {
        for( int side = 0; side < 3; ++side ) {
            // jeśli przechodzi przez oś, iloczyn będzie ujemny
            auto const mul { ( Triangle[ side ].position[ Axis ] - Line ) * ( Triangle[ ( side + 1 ) % 3 ].position[ Axis ] - Line ) };
            if( mul < min ) {
                min = mul;
                divide = Code + side;
            }
        }
    };
    consider( 0, Square.x0, 0 ); // na wschodzie
    consider( 0, Square.x1, 8 ); // na zachodzie
    consider( 2, Square.z0, 4 ); // na południu
    consider( 2, Square.z1, 12 ); // na północy
    return divide;
}

// puts the point where the line of the grid told by Divide (side_to_divide()) cuts the side. the point may be the end of the side itself
void
cut_side( world_vertex &Point, world_vertex const &Begin, world_vertex const &End, int const Divide, grid_square const &Square ) {

    auto const further { ( Divide & 8 ) != 0 };
    if( Divide & 4 ) {
        Point.set_from_z( Begin, End, further ? Square.z1 : Square.z0 );
    }
    else {
        Point.set_from_x( Begin, End, further ? Square.x1 : Square.x0 );
    }
}

} // namespace

// trims provided shape to fit into a section, adds trimmed part at the end of provided list
// NOTE: legacy function. TBD, GE#670: clean it up?
bool
basic_region::RaTriangleDivider( shape_node &Shape, std::deque<shape_node> &Shapes, bool const Plane ) {

    if( Shape.m_data.vertices.size() != 3 ) {
        // tylko gdy jeden trójkąt
        return false;
    }
    if( sections_on_tiles() && false == Plane ) {
        // the squares of the plane cut nothing on a curved body: the triangle goes to the tile of its middle
        return false;
    }

    auto const margin { 200.0 };
    auto const west { EU07_SECTIONSIZE * std::floor( 0.001 * Shape.m_data.area.center.x ) - margin };
    auto const south { EU07_SECTIONSIZE * std::floor( 0.001 * Shape.m_data.area.center.z ) - margin };
    grid_square square { west, west + EU07_SECTIONSIZE + margin * 2, south, south + EU07_SECTIONSIZE + margin * 2 };
    if( within_square( Shape.m_data.vertices, square ) ) {
        // trójkąt wystający mniej niż 200m z kw. kilometrowego jest do przyjęcia
        return false;
    }
    // Ra: przerobić na dzielenie na 2 trójkąty, podział w przecięciu z siatką kilometrową
    // Ra: i z rekurencją będzie dzielić trzy trójkąty, jeśli będzie taka potrzeba
    square.x0 += margin;
    square.x1 -= margin; // przestawienie na siatkę
    square.z0 += margin;
    square.z1 -= margin;
    auto const divide { side_to_divide( Shape.m_data.vertices, square ) };

    // tworzymy jeden dodatkowy trójkąt, dzieląc jeden bok na przecięciu siatki kilometrowej
    Shapes.emplace_back( Shape ); // copy current shape
    auto &newshape = Shapes.back();

    switch (divide & 3) {
        // podzielenie jednego z boków, powstaje wierzchołek D
        case 0: {
            // podział AB (0-1) -> ADC i DBC
            newshape.m_data.vertices[ 2 ] = Shape.m_data.vertices[ 2 ]; // wierzchołek C jest wspólny
            newshape.m_data.vertices[ 1 ] = Shape.m_data.vertices[ 1 ]; // wierzchołek B przechodzi do nowego
            cut_side( Shape.m_data.vertices[ 1 ], Shape.m_data.vertices[ 0 ], Shape.m_data.vertices[ 1 ], divide, square );
            newshape.m_data.vertices[ 0 ] = Shape.m_data.vertices[ 1 ]; // wierzchołek D jest wspólny
            break;
        }
        case 1: {
            // podział BC (1-2) -> ABD i ADC
            newshape.m_data.vertices[ 0 ] = Shape.m_data.vertices[ 0 ]; // wierzchołek A jest wspólny
            newshape.m_data.vertices[ 2 ] = Shape.m_data.vertices[ 2 ]; // wierzchołek C przechodzi do nowego
            cut_side( Shape.m_data.vertices[ 2 ], Shape.m_data.vertices[ 1 ], Shape.m_data.vertices[ 2 ], divide, square );
            newshape.m_data.vertices[ 1 ] = Shape.m_data.vertices[ 2 ]; // wierzchołek D jest wspólny
            break;
        }
        case 2: {
            // podział CA (2-0) -> ABD i DBC
            newshape.m_data.vertices[ 1 ] = Shape.m_data.vertices[ 1 ]; // wierzchołek B jest wspólny
            newshape.m_data.vertices[ 2 ] = Shape.m_data.vertices[ 2 ]; // wierzchołek C przechodzi do nowego
            cut_side( Shape.m_data.vertices[ 2 ], Shape.m_data.vertices[ 2 ], Shape.m_data.vertices[ 0 ], divide, square );
            newshape.m_data.vertices[ 0 ] = Shape.m_data.vertices[ 2 ]; // wierzchołek D jest wspólny
            break;
        }
        default:
            // divide is never 3, 7, 11 or 15
            break;
    }
    // przeliczenie środków ciężkości obu
       Shape.m_data.area.center = (    Shape.m_data.vertices[ 0 ].position +    Shape.m_data.vertices[ 1 ].position +    Shape.m_data.vertices[ 2 ].position ) / 3.0;
    newshape.m_data.area.center = ( newshape.m_data.vertices[ 0 ].position + newshape.m_data.vertices[ 1 ].position + newshape.m_data.vertices[ 2 ].position ) / 3.0;

    return true;
}

// provides access to section enclosing specified point
basic_section &
basic_region::section( glm::dvec3 const &Location ) {

    auto const located { section_key_at( Location ) };
    // a point beyond the classic square goes to the section at its edge, as it always did, unless the region is unbounded (world.binary)
    section_key const key {
        region_index_high( region_index_low( located.row ) ),
        region_index_high( region_index_low( located.column ) ),
        located.face };

    auto &section { m_sections[ key ] };

    if( section == nullptr ) {
        // there's no guarantee the section exists at this point, so check and if needed, create it
        section = std::make_unique<basic_section>();
        // assign center of the section. NOTE: the column and the row before the clamp, as it always was
        section->center( section_center( located ) );
        index_section( key, section.get() );
    }

    return *section;
}

basic_section &
basic_region::flatSection( glm::dvec3 const &Location ) {

    auto const key { plane_section_key( Location ) };
    auto &section { m_sections[ key ] };
    if( section == nullptr ) {
        section = std::make_unique<basic_section>();
        section->KeepFlat();
        section->center( section_center( key ) );
    }
    return *section;
}

void
basic_region::placeFlatSection( section_key const &Key, basic_section &Section ) {

    auto const *placement { world_geometry::session_scenery_placement() };
    if( ( placement == nullptr ) || Section.BodyFrame().has_value() ) { return; }
    auto const frame { placement->block( Section.area().center ) };
    Section.PlaceOnBody( frame );
    // what it holds goes with it: the shapes the cache of the shapes didn't take (it couldn't be written), put onto the body whole
    auto const place = [ &frame ]( shape_node &Shape ) {
        placed_blocks::Place( Shape.m_data.vertices, frame );
        Shape.m_data.area.center = frame.point( Shape.m_data.area.center );
        Shape.m_data.origin = frame.point( Shape.m_data.origin );
    };
    std::ranges::for_each( Section.m_shapes, place );
    for( auto &cell : Section.m_cells ) {
        std::ranges::for_each( cell.m_shapesopaque, place );
        std::ranges::for_each( cell.m_shapestranslucent, place );
    }
    index_section( Key, &Section );
}

void
basic_region::PlaceFlatSections() {

    if( false == shapesFlat ) { return; }
    shapesFlat = false;
    std::size_t placed { 0 };
    for( auto const &[ key, section ] : m_sections ) {
        if( ( false == section->Flat() ) || section->BodyFrame().has_value() ) { continue; }
        placeFlatSection( key, *section );
        ++placed;
    }
    if( placed == 0 ) { return; }
    WriteLog( std::format( "world.planet: {} sections of the plane of the scenery put onto the body whole, with the shapes they hold", placed ) );
}

void
basic_region::index_section( section_key const &Key, basic_section *Section ) {

    if( false == sections_on_tiles() ) {
        return;
    }
    m_tilecubes[ tile_cube_key( tile_cube_corner( Section->area().center ) ) ].emplace_back( Key, Section );
}

void
basic_region::gather_tile_sections( std::uint64_t const Cube, glm::dvec3 const &Point, float const Radius, std::vector<std::pair<section_key, basic_section *>> &Found ) const {

    auto const lookup { m_tilecubes.find( Cube ) };
    if( lookup == m_tilecubes.end() ) {
        return;
    }
    for( auto const &[ key, section ] : lookup->second ) {
        if( glm::length2( section->area().center - Point ) <= sq( section->area().radius + Radius ) ) {
            Found.emplace_back( key, section );
        }
    }
}

void basic_region::create_map_geometry()
{
    // made once, when the map is first drawn: until then it would only take memory, and a renderer without the map never draws it
    if( m_map_geometrybank != null_handle ) { return; }
    m_map_geometrybank = GfxRenderer->Create_Bank();

    for( auto const &[ key, section ] : m_sections ) {
        section->create_map_geometry( m_map_geometrybank );
    }
}

// loads all geometry kept in binary terrain files which wasn't needed so far
void basic_region::load_terrain() const
{
    for( auto const &[ key, section ] : m_sections ) {
        section->load_region_blocks();
    }
    for( auto const &[ key, section ] : m_sections ) {
        section->load_terrain();
    }
}

void basic_region::update_poi_geometry()
{
	std::vector<gfx::basic_vertex> vertices;
	gfx::userdata_array userdata;
	for (const auto &sem : map::Objects.entries)
		vertices.push_back(sem->vertex());

	if (!m_map_poipoints) {
        gfx::geometrybank_handle poibank = GfxRenderer->Create_Bank();
        m_map_poipoints = GfxRenderer->Insert(vertices, userdata, poibank, GL_POINTS);
	}
	else {
		GfxRenderer->Replace(vertices, userdata, m_map_poipoints, GL_POINTS);
	}
}

} // scene

//---------------------------------------------------------------------------
