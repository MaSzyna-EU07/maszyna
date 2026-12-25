#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

#include "scene/cachestamp.h"
#include "scene/shapeblocks.h"
#include "scene/sharedcache.h"
#include "world/worldcache.h"

#include <chrono>
#include <cstddef>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

// the caches of the shapes and of the heights shared by the scenarios which make the same ones (scene/sharedcache.h): the whole file
// kept once under the hash of its bytes, and the file of each scenario an index of it with the source hash of its own logic cache
using namespace scene;

namespace {

constexpr std::uint64_t engine { 0x1122'3344'5566'7788ULL };
constexpr std::uint64_t sourceA { 0x0123'4567'89AB'CDEFULL };
constexpr std::uint64_t sourceB { 0x0FED'CBA9'8765'4321ULL };
constexpr std::uint64_t sourceNew { 0xFEDC'BA98'7654'3210ULL };

// the cache of a test couldn't be written
struct cache_not_written : std::runtime_error {
    using std::runtime_error::runtime_error;
};

// a cache of the shapes of one section whose only shape has as many source vertices as the variant, with the source hash given
void writeShapes( std::ostream &output, std::uint32_t const variant, std::uint64_t const source ) {
    shape_blocks::SectionBlock block;
    block.Add( { 0, variant, false, false, 0x0123'4567'89AB'CDEFULL }, gfx::CompactMesh {} );
    std::vector<std::pair<world_geometry::tile_id, shape_blocks::SectionBlock>> blocks;
    blocks.emplace_back( *shape_blocks::SectionTile( 6, 250, 250 ), std::move( block ) );
    if( auto const failure { shape_blocks::Write( output, blocks, { "grass" }, engine, source ) }; false == failure.empty() ) {
        throw cache_not_written( failure );
    }
}

std::function<void( std::ostream & )> shapes( std::uint32_t const variant ) {
    return [ variant ]( std::ostream &output ) { writeShapes( output, variant, 0 ); };
}

std::string read( std::string const &file ) {
    std::ifstream input { std::filesystem::path { file }, std::ios::binary };
    return { std::istreambuf_iterator<char> { input }, std::istreambuf_iterator<char> {} };
}

world_cache::file_header header( std::string const &file ) {
    std::ifstream input { std::filesystem::path { file }, std::ios::binary };
    world_cache::reader reader;
    REQUIRE( reader.open( input ).empty() );
    return reader.header();
}

// the names of the files in the folder of the shared files
std::vector<std::string> sharedFiles( test::scratch_folder const &folder ) {
    std::vector<std::string> names;
    for( auto const &entry : std::filesystem::directory_iterator { folder.root() / shared_cache::sharedFolder } ) {
        names.push_back( entry.path().filename().string() );
    }
    return names;
}

// the file made older than a removal of the files no index names spares
void age( std::string const &file ) {
    std::filesystem::last_write_time( std::filesystem::path { file }, std::filesystem::file_time_type::clock::now() - 2 * shared_cache::staleAge );
}

// whether the cache of the scenario opens as current for the source and holds the shape of the variant
bool holds( std::string const &file, std::uint64_t const source, std::uint32_t const variant ) {
    shape_blocks::Reader reader;
    if( false == reader.Open( file, engine, source ).empty() ) { return false; }
    shape_blocks::SectionBlock block;
    std::string reason;
    return reader.Read( *shape_blocks::SectionTile( 6, 250, 250 ), block, reason ) && ( block.shapes.size() == 1 ) && ( block.shapes[ 0 ].sourceVertices == variant );
}

} // namespace

TEST_SUITE( "shared cache" ) {

TEST_CASE( "shared cache: the cache of a scenario is written once into the shared folder, the file of the scenario an index of it" ) {
    test::scratch_folder folder { "shared_cache_write" };
    auto const file { folder.path( "a.shapes.eu07" ) };
    std::string shared;
    REQUIRE( shared_cache::Write( file, sourceA, shapes( 3 ), shared ).empty() );
    // named by its key, which it holds as its source hash, with no temporary file left
    auto const key { header( shared ).source_hash };
    CHECK( shared == shared_cache::SharedName( file, key ) );
    CHECK( shared == folder.path( std::format( "shapes/{:016x}.shapes.eu07", key ) ) );
    CHECK( sharedFiles( folder ) == std::vector<std::string> { std::filesystem::path { shared }.filename().string() } );
    // the bytes of the whole file but the source hash
    std::ostringstream whole;
    writeShapes( whole, 3, key );
    CHECK( read( shared ) == whole.str() );
    // the index: the header of the shared file with the source hash of the scenario, and small
    auto const index { header( file ) };
    CHECK( index.engine_hash == engine );
    CHECK( index.source_hash == sourceA );
    CHECK( index.layer == header( shared ).layer );
    CHECK( read( file ).size() <= 2 * world_cache::block_alignment );
    auto const content { shared_cache::Resolve( file, engine, sourceA ) };
    CHECK( content.file == shared );
    CHECK( content.source == key );
    CHECK( holds( file, sourceA, 3 ) );
    // an index of another build or of other sources is read as it is, and refused then
    CHECK( shared_cache::Resolve( file, engine + 1, sourceA ).file == file );
    CHECK( shared_cache::Resolve( file, engine, sourceB ).file == file );
    CHECK_FALSE( holds( file, sourceB, 3 ) );
    CHECK_FALSE( shape_blocks::Reader {}.Open( file, engine + 1, sourceA ).empty() );
    // the shared file gone, the index isn't current
    std::filesystem::remove( shared );
    CHECK_FALSE( holds( file, sourceA, 3 ) );
    // the trainsets chosen keep the extension of the shared file
    CHECK( shared_cache::SharedName( folder.path( "a.trainsets.shapes.eu07" ), 0x1F ) == folder.path( "shapes/000000000000001f.shapes.eu07" ) );
    CHECK( shared_cache::SharedName( folder.path( "$a.heights.eu07" ), 0x1F ) == folder.path( "shapes/000000000000001f.heights.eu07" ) );
}

TEST_CASE( "shared cache: two scenarios which make the same cache share one file, each with its own source hash" ) {
    test::scratch_folder folder { "shared_cache_two" };
    auto const fileA { folder.path( "a.shapes.eu07" ) };
    auto const fileB { folder.path( "b.shapes.eu07" ) };
    std::string sharedA;
    std::string sharedB;
    REQUIRE( shared_cache::Write( fileA, sourceA, shapes( 3 ), sharedA ).empty() );
    auto const before { read( sharedA ) };
    REQUIRE( shared_cache::Write( fileB, sourceB, shapes( 3 ), sharedB ).empty() );
    CHECK( sharedA == sharedB );
    CHECK( read( sharedA ) == before );
    CHECK( sharedFiles( folder ).size() == 1 );
    CHECK( holds( fileA, sourceA, 3 ) );
    CHECK( holds( fileB, sourceB, 3 ) );
    CHECK_FALSE( holds( fileA, sourceB, 3 ) );
    // the second scenario made anew of other shapes gets a file of its own; the first keeps the one it names
    std::string changed;
    REQUIRE( shared_cache::Write( fileB, sourceB, shapes( 4 ), changed ).empty() );
    CHECK( changed != sharedA );
    CHECK( sharedFiles( folder ).size() == 2 );
    CHECK( holds( fileA, sourceA, 3 ) );
    CHECK( holds( fileB, sourceB, 4 ) );
    // and once no index names the first one, it goes, being older than one another game may have just put in place
    age( sharedA );
    std::string same;
    REQUIRE( shared_cache::Write( fileA, sourceA, shapes( 4 ), same ).empty() );
    CHECK( same == changed );
    CHECK( sharedFiles( folder ) == std::vector<std::string> { std::filesystem::path { changed }.filename().string() } );
    CHECK( holds( fileA, sourceA, 4 ) );
}

TEST_CASE( "shared cache: scenarios written at once each write their own temporary file, and the shared one is kept whole" ) {
    test::scratch_folder folder { "shared_cache_parallel" };
    std::vector<std::string> failures( 8 );
    std::vector<std::string> shared( 8 );
    {
        std::vector<std::jthread> writers;
        for( std::size_t index = 0; index < failures.size(); ++index ) {
            writers.emplace_back( [ &folder, &failures, &shared, index ]() {
                // the sixth writes a cache of its own
                auto const variant { index == 5 ? 7u : 3u };
                failures[ index ] = shared_cache::Write( folder.path( std::format( "s{}.shapes.eu07", index ) ), sourceA + index, shapes( variant ), shared[ index ] );
            } );
        }
    }
    for( std::size_t index = 0; index < failures.size(); ++index ) {
        CHECK_MESSAGE( failures[ index ].empty(), failures[ index ] );
        CHECK( holds( folder.path( std::format( "s{}.shapes.eu07", index ) ), sourceA + index, index == 5 ? 7u : 3u ) );
    }
    CHECK( sharedFiles( folder ).size() == 2 );
    // a shared file another game holds open is kept, the same bytes for the same key
    std::ifstream open { std::filesystem::path { shared[ 0 ] }, std::ios::binary };
    std::string again;
    REQUIRE( shared_cache::Write( folder.path( "s0.shapes.eu07" ), sourceA, shapes( 3 ), again ).empty() );
    CHECK( again == shared[ 0 ] );
    CHECK( sharedFiles( folder ).size() == 2 );
    CHECK( holds( folder.path( "s0.shapes.eu07" ), sourceA, 3 ) );
}

TEST_CASE( "shared cache: the temporary files left by a write cut short and the shared files no index names go once they're old, and the shared files of any build an index names stay" ) {
    test::scratch_folder folder { "shared_cache_remove" };
    std::string shared;
    REQUIRE( shared_cache::Write( folder.path( "a.shapes.eu07" ), sourceA, shapes( 3 ), shared ).empty() );
    auto const old { folder.write( "shapes/00000000000000aa.tmp", "cut short" ) };
    auto const young { folder.write( "shapes/00000000000000bb.tmp", "being written" ) };
    auto const orphan { folder.write( "shapes/00000000000000cc.shapes.eu07", "named by none" ) };
    // put in place just now by another game, whose index was written after this removal listed the indexes
    auto const placed { folder.write( "shapes/00000000000000ee.shapes.eu07", "named by an index written meanwhile" ) };
    age( old );
    age( orphan );
    // an index in a folder below, of another build, names the file still
    world_cache::file_contents index;
    index.header = header( shared );
    index.header.engine_hash = engine + 1;
    world_cache::package_block block;
    block.tag = shared_cache::sharedTag;
    for( std::size_t at = 0; at < 8; ++at ) {
        block.data.push_back( static_cast<std::byte>( ( 0xDDULL >> ( 8 * at ) ) & 0xFF ) );
    }
    index.package.push_back( block );
    std::ostringstream indexBytes;
    REQUIRE( world_cache::write( indexBytes, index ).empty() );
    folder.write( "sub/b.heights.eu07", indexBytes.str() );
    auto const named { folder.write( "shapes/00000000000000dd.heights.eu07", "named by an index of another build" ) };
    shared_cache::RemoveUnlisted( folder.root() );
    CHECK_FALSE( std::filesystem::exists( old ) );
    CHECK( std::filesystem::exists( young ) );
    CHECK_FALSE( std::filesystem::exists( orphan ) );
    CHECK( std::filesystem::exists( placed ) );
    CHECK( std::filesystem::exists( named ) );
    CHECK( std::filesystem::exists( shared ) );
}

TEST_CASE( "shared cache: a whole cache of a scenario, as written before the caches were shared, is still read" ) {
    test::scratch_folder folder { "shared_cache_old" };
    auto const file { folder.path( "a.shapes.eu07" ) };
    {
        std::ofstream output { std::filesystem::path { file }, std::ios::binary };
        writeShapes( output, 3, sourceA );
    }
    auto const content { shared_cache::Resolve( file, engine, sourceA ) };
    CHECK( content.file == file );
    CHECK( content.source == sourceA );
    CHECK( holds( file, sourceA, 3 ) );
    CHECK_FALSE( holds( file, sourceB, 3 ) );
    // and a scenario without a cache
    CHECK( shared_cache::Resolve( folder.path( "none.shapes.eu07" ), engine, sourceA ).file == folder.path( "none.shapes.eu07" ) );
    CHECK_FALSE( shape_blocks::Reader {}.Open( folder.path( "none.shapes.eu07" ), engine, sourceA ).empty() );
}

TEST_CASE( "shared cache: the editor re-stamps the index of the scenario saved, never the shared file the others read too" ) {
    test::scratch_folder folder { "shared_cache_restamp" };
    auto const shapesA { folder.path( "a.shapes.eu07" ) };
    auto const shapesB { folder.path( "b.shapes.eu07" ) };
    auto const heightsA { folder.path( "a.heights.eu07" ) };
    std::string shared;
    REQUIRE( shared_cache::Write( shapesA, sourceA, shapes( 3 ), shared ).empty() );
    REQUIRE( shared_cache::Write( shapesB, sourceB, shapes( 3 ), shared ).empty() );
    // a height layer shared alike: a cache file of the layer whose bytes are its own
    std::string sharedHeights;
    REQUIRE( shared_cache::Write( heightsA, sourceA, []( std::ostream &output ) {
        world_cache::file_contents contents;
        contents.header.body = world_geometry::body::plane();
        contents.header.layer = world_cache::layer_kind::terrain_heights;
        contents.header.engine_hash = engine;
        if( auto const failure { world_cache::write( output, contents ) }; false == failure.empty() ) {
            throw cache_not_written( failure );
        } }, sharedHeights ).empty() );
    auto const sharedBytes { read( shared ) };
    auto const heightsBytes { read( sharedHeights ) };
    auto const after { cache_stamp::RestampTied( { shapesA, engine, heightsA, engine }, sourceA, sourceNew ) };
    CHECK( after.shapes.outcome == cache_stamp::Outcome::restamped );
    CHECK( after.heights.outcome == cache_stamp::Outcome::restamped );
    CHECK( header( shapesA ).source_hash == sourceNew );
    CHECK( header( heightsA ).source_hash == sourceNew );
    CHECK( read( shared ) == sharedBytes );
    CHECK( read( sharedHeights ) == heightsBytes );
    CHECK( holds( shapesA, sourceNew, 3 ) );
    CHECK_FALSE( holds( shapesA, sourceA, 3 ) );
    CHECK( holds( shapesB, sourceB, 3 ) );
    CHECK( shared_cache::Resolve( heightsA, engine, sourceNew ).file == sharedHeights );
    // the shared file holds its key, never the source hash of a logic cache: given to the re-stamp, it's refused and left as it is
    auto const refused { cache_stamp::Restamp( shared, engine, sourceB, sourceNew ) };
    CHECK( refused.outcome == cache_stamp::Outcome::foreign );
    CHECK( read( shared ) == sharedBytes );
}

}
