/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/memoryreport.h"
#include "simulation/simulation.h"
#include "simulation/simulationsounds.h"
#include "simulation/scenerychunks.h"
#include "simulation/logicregions.h"
#include "rendering/common/memoryreport.h"
#include "model/MdlMngr.h"
#include "model/AnimModel.h"
#include "audio/audiorenderer.h"
#include "audio/sound.h"
#include "world/Track.h"
#include "world/Traction.h"
#include "world/MemCell.h"
#include "vehicle/DynObj.h"
#include "scene/scene.h"
#include "rendering/renderer.h"
#include "utilities/Logs.h"

#include <array>
#include <format>

namespace {

// classes of the blocks up to last (see heap_memory), shown together
struct size_range {
    std::size_t last;
    std::string_view name;
};

constexpr std::array size_ranges {
    size_range { 6, "below 64 B" }, size_range { 8, "64-255 B" }, size_range { 10, "256 B-1 KB" }, size_range { 12, "1-4 KB" },
    size_range { 16, "4-64 KB" }, size_range { 20, "64 KB-1 MB" }, size_range { 24, "1-16 MB" }, size_range { heap_memory::CLASSES - 1, "16 MB and more" } };

std::string block_size_line( heap_memory const &Heap ) {

    std::string text { " by block size:" };
    std::size_t first { 0 };
    for( auto const &sizeRange : size_ranges ) {
        std::uint64_t bytes { 0 };
        std::uint64_t blocks { 0 };
        for( auto index { first }; index <= sizeRange.last; ++index ) {
            bytes += Heap.classbytes[ index ];
            blocks += Heap.classblocks[ index ];
        }
        first = sizeRange.last + 1;
        if( blocks == 0 ) {
            continue;
        }
        text += std::format( " {}: {} in {};", sizeRange.name, memory_megabytes( bytes ), blocks );
    }
    return text + "\n";
}

std::string large_blocks_lines( std::size_t const Shown ) {

    auto const large { query_large_blocks() };
    auto text { std::format( " blocks of {} KB and more by the place which took them:\n", large_blocks::LARGE_BLOCK / 1024 ) };
    std::uint64_t restbytes { 0 };
    std::uint64_t restblocks { 0 };
    for( std::size_t index = 0; index < large.sites.size(); ++index ) {
        auto const &site { large.sites[ index ] };
        if( index >= Shown ) {
            restbytes += site.bytes;
            restblocks += site.blocks;
            continue;
        }
        text += std::format( "  {} in {}: {}\n", memory_megabytes( site.bytes ), site.blocks, site.place );
    }
    if( restblocks > 0 ) {
        text += std::format( "  {} in {}: {} other places\n", memory_megabytes( restbytes ), restblocks, large.sites.size() - Shown );
    }
    if( large.untracked > 0 ) {
        text += std::format( "  {} blocks not followed, the table of them was full\n", large.untracked );
    }
    return text;
}

// the world space vertices the shapes and lines of the scenery keep, the transforms of the sleepers, the model instances
struct scenery_memory {
    memory_count shapes;
    memory_count lines;
    memory_count sleepers;
    std::uint64_t instances { 0 };

    void add_shape( scene::shape_node const &Shape ) {
        ++shapes.count;
        shapes.bytes += memory_of( Shape.data().vertices ) + memory_of( Shape.data().userdata );
    }

    void add_cell( scene::basic_cell const &Cell ) {
        for( auto const &item : Cell.m_shapesopaque ) {
            add_shape( item );
        }
        for( auto const &item : Cell.m_shapestranslucent ) {
            add_shape( item );
        }
        for( auto const &item : Cell.m_lines ) {
            ++lines.count;
            lines.bytes += memory_of( item.data().vertices );
        }
        for( auto const *track : Cell.m_paths ) {
            if( track->m_sleeper_local_transforms.empty() ) {
                continue;
            }
            ++sleepers.count;
            sleepers.bytes += memory_of( track->m_sleeper_local_transforms );
        }
        instances += Cell.m_instancesopaque.size() + Cell.m_instancetranslucent.size();
    }

    void add_region( scene::basic_region const &Region ) {
        for( auto const &[ key, section ] : Region.all_sections() ) {
            for( auto const &item : section->m_shapes ) {
                add_shape( item );
            }
            for( auto const &cell : section->m_cells ) {
                add_cell( cell );
            }
        }
    }
};

// a table of the simulation: its objects, without what they hold
std::string table_text( std::string_view const Name, std::size_t const Count, std::size_t const Size ) {

    return std::format( "{} {} ({})", Name, Count, memory_megabytes( static_cast<std::uint64_t>( Count ) * Size ) );
}

} // namespace

std::string
memory_megabytes( std::uint64_t const Bytes ) {

    return std::format( "{:.1f} MB", static_cast<double>( Bytes ) / ( 1024.0 * 1024.0 ) );
}

std::string
process_memory_line( process_memory const &Process ) {

    if( false == Process.valid ) {
        return {};
    }
    return std::format(
        "process: {} resident (peak {}){}\n",
        memory_megabytes( Process.resident ), memory_megabytes( Process.peak ),
        Process.committed > 0 ? ", " + memory_megabytes( Process.committed ) + " private" : std::string {} );
}

memory_report
heap_memory_report( process_memory const &Process, std::size_t const Shown ) {

    memory_report result;
    if( false == heap_counting() ) {
        return result;
    }
    // what the program took with new: the rest of the private memory is of the drivers, libraries and the c runtime
    auto const heap { query_heap_memory() };
    result.text = std::format( "taken with new: {} in {} blocks", memory_megabytes( heap.bytes ), heap.blocks );
    if( Process.valid && ( Process.committed > heap.bytes ) ) {
        result.text += std::format( ", the rest of the private memory {} (drivers, libraries)", memory_megabytes( Process.committed - heap.bytes ) );
    }
    result.text += "\n";
    result.text += block_size_line( heap );
    result.text += large_blocks_lines( Shown );
    return result;
}

memory_report
program_memory_report() {

    memory_report result;
    // models: the geometry their submodels keep of their own
    auto const models { TModelsManager::memory() };
    result.accounted += models.submodels.bytes;
    result.text += std::format(
        "models: {}, {} submodels, their own geometry {}\n", models.models, models.submodels.count, memory_megabytes( models.submodels.bytes ) );
    // scenery: the world space vertices the shapes and lines keep, the transforms of the sleepers, the model instances
    scenery_memory scenery;
    if( simulation::Region != nullptr ) {
        scenery.add_region( *simulation::Region );
    }
    result.accounted += scenery.shapes.bytes + scenery.lines.bytes + scenery.sleepers.bytes;
    result.text += std::format(
        "scenery: {} shapes {}, {} lines {}, sleepers of {} tracks {}\n",
        scenery.shapes.count, memory_megabytes( scenery.shapes.bytes ), scenery.lines.count, memory_megabytes( scenery.lines.bytes ),
        scenery.sleepers.count, memory_megabytes( scenery.sleepers.bytes ) );
    // the objects of the model instances themselves, without the strings and the containers they hold
    result.accounted += scenery.instances * sizeof( TAnimModel );
    result.text += std::format(
        "model instances: {}, their objects {} ({} bytes each)\n", scenery.instances, memory_megabytes( scenery.instances * sizeof( TAnimModel ) ),
        sizeof( TAnimModel ) );
    // sounds: the data of the buffers, which the AL keeps in the process
    auto const sounds { audio::renderer.buffers_memory() };
    result.accounted += sounds.bytes;
    result.text += std::format( "sounds: {} buffers {}\n", sounds.count, memory_megabytes( sounds.bytes ) );
    result.text += std::format( "vehicles: {}\n", simulation::Vehicles.sequence().size() );
    // the objects of the tables of the simulation, without what they hold
    result.text += std::format(
        "tables: {}, {}, {}, {}, {}\n",
        table_text( "tracks", simulation::Paths.sequence().size(), sizeof( TTrack ) ),
        table_text( "traction", simulation::Traction.sequence().size(), sizeof( TTraction ) ),
        table_text( "memory cells", simulation::Memory.sequence().size(), sizeof( TMemCell ) ),
        table_text( "instances in the table", simulation::Instances.sequence().size(), sizeof( TAnimModel ) ),
        table_text( "sounds", simulation::Sounds.sequence().size(), sizeof( sound_source ) ) );
    // with world.chunks: the tiles of the surroundings, and how many of their instances are made
    if( auto const chunks { simulation::chunks_report() }; false == chunks.empty() ) {
        result.text += chunks + "\n";
    }
    return result;
}

std::string
accounted_memory_line( process_memory const &Process, std::uint64_t const Accounted ) {

    if( false == Process.valid ) {
        return {};
    }
    auto const total { Process.committed > 0 ? Process.committed : Process.resident };
    return std::format(
        "counted above: {} of {}{}, the rest {} (other data, the heaps, the driver)\n", memory_megabytes( Accounted ), memory_megabytes( total ),
        Process.committed > 0 ? " private" : " resident", memory_megabytes( total > Accounted ? total - Accounted : 0 ) );
}

void
log_memory_report( std::string_view const When ) {

    if( false == heap_counting() ) {
        return;
    }
    auto const process { query_process_memory() };
    auto const heap { heap_memory_report( process, 25 ) };
    // the textures and the geometry banks, where the renderer counts them
    auto const renderer { GfxRenderer != nullptr ? GfxRenderer->Memory_Report() : memory_report {} };
    auto const program { program_memory_report() };
    // with world.binary: the regions of the logic, which it is to be loaded by. only here, as the panel's report every 2 s would walk
    // all the tracks and events each time
    // the shapes in the compact layout, those from the cache of the shapes among them
    std::string compact;
    for( auto const &line : gfx::CompactShapeLines() ) {
        compact += line + "\n";
    }
    WriteLog( std::format(
        "memory {}:\n{}{}{}{}{}{}{}", When, process_memory_line( process ), heap.text, renderer.text, program.text, compact,
        simulation::logic_regions_report(), accounted_memory_line( process, renderer.accounted + program.accounted ) ) );
}
