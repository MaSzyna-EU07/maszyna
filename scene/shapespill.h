/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the spill of the first load (world.streaming, docs/world-streaming.md): while the scenery is read and its cache of the shapes is to
// be written (world.terrain), each shape put into its section is written to a scratch file next to that cache rather than held in
// memory. the section keeps a record of it, and the shapes of a section are read back and put into it, in the order they came, when
// its block of the cache is made (basic_region::StoreShapes()). the file is the game's own, for the one load: its bytes are those of
// the memory of the shape, as this build has it, and it goes with the load

#include "scene/scenenode.h"
#include "utilities/mappedfile.h"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace scene::shape_spill {

// where a shape lies in the spill
struct Place {
    std::uint64_t offset { 0 };
    std::uint32_t size { 0 };

    friend bool operator==( Place const &, Place const & ) = default;
};

// a shape of a section waiting in the spill, with what the block of its section needs of it before the shape is read back
struct Record {
    // the cell of the shapes kept by the section itself (as shape_blocks::ShapeNode::sectionLevel)
    static constexpr std::uint32_t sectionLevel { 0xFFFF'FFFFu };
    Place place;
    material_handle material { null_handle };
    std::uint32_t cell { sectionLevel }; // the index of the cell of the section the shape goes to, or sectionLevel
    bool translucent { false };
};

// the materials of the shapes of a section, each once, in the order the block of the section meets them: the shapes of the section
// itself, then those of its cells by their index, opaque before translucent. the order of the records of a list is the order the
// shapes came in, and a shape merged into another has its material (shape_node::merge()), so this is the order of the shapes the
// section holds once they're put into it
std::vector<material_handle> MaterialsInBlockOrder( std::vector<Record> const &Records );

// appends the shape to Output, every field of it as it is in memory but the handle of its geometry, which it has none of yet
void Encode( std::string_view Name, shape_node::shapenode_data const &Data, std::string &Output );
// the shape of the bytes Encode() made. returns: false when they aren't one whole shape
bool Decode( std::string_view Bytes, std::string &Name, shape_node::shapenode_data &Data );

// the scratch file of name Filename(): shapes appended through a buffer, and read back once the writing is finished
class Spill {
public:
    // the bytes appended in memory before they're written to the file
    static constexpr std::size_t defaultBuffer { 4u << 20 };
    // opens the file anew. Ok() tells whether it was
    explicit Spill( std::filesystem::path Path, std::size_t Buffer = defaultBuffer );
    // the file goes with the spill
    ~Spill();
    Spill( Spill const & ) = delete;
    Spill &operator=( Spill const & ) = delete;

    bool Ok() const {
        return opened; }
    // appends the shape. returns: its place. after a write that failed (Failed()) the shapes stay in the buffer
    Place Add( std::string_view Name, shape_node::shapenode_data const &Data );
    // appends the bytes as they are. returns: their place
    Place Append( std::string_view Bytes );
    // whether a write to the file failed: what was appended since is in the buffer, and nothing more is to be appended
    bool Failed() const {
        return failed; }
    // ends the writing: the buffer written when it can be, the file opened for reading. the shapes are read back after it
    void Finish();
    // the shape at the place, from the file or from the buffer not written. any thread, after Finish(). returns: false when it can't
    // be read whole
    bool Read( Place const &Where, std::string &Name, shape_node::shapenode_data &Data ) const;
    // the bytes at the place, as Read() reads them. returns: false when they can't be read whole
    bool Read( Place const &Where, std::string &Bytes ) const;
    // the bytes at the place where they lie, in the file mapped or in the buffer not written, valid while the spill lives. any thread,
    // after Finish(). returns: none when the place isn't in either
    std::optional<std::string_view> View( Place const &Where ) const;
    // the bytes of all the shapes appended
    std::uint64_t Size() const {
        return written + buffer.size(); }
    std::filesystem::path const &Path() const {
        return path; }
    // the next write to the file fails, as on a full disk
    void FailWritesForTest() {
        output.setstate( std::ios::badbit ); }

private:
    // the place of what was appended from the offset on, the buffer written when it's full
    Place placed( std::uint64_t Offset );
    // writes the buffer to the file. a failure keeps it
    void flush();

    std::filesystem::path path;
    std::size_t bufferSize;
    std::ofstream output;
    std::string buffer; // the shapes appended and not written, from the offset written
    std::uint64_t written { 0 }; // the bytes in the file
    bool opened { false };
    bool failed { false };
    bool finished { false };
    // the file read back: mapped, or read under the lock where it can't be
    std::optional<MappedFile> mapped;
    mutable std::mutex readLock;
    mutable std::ifstream input;
};

// the terrain shapes of a section, as the section holds them once its shapes are read back for its block: the material and the count of
// the vertices of each, in the order the section holds them, and their vertices one after another
struct TerrainShapes {
    struct Shape {
        material_handle material { null_handle };
        std::uint32_t vertices { 0 };
    };
    std::vector<Shape> shapes;
    std::vector<world_vertex> vertices;

    void Add( material_handle const Material, std::span<world_vertex const> const Vertices ) {
        shapes.emplace_back( Material, static_cast<std::uint32_t>( Vertices.size() ) );
        vertices.insert( vertices.end(), Vertices.begin(), Vertices.end() ); }
};

// the terrain of the spill (world.terrain.heights): the shapes of the terrain files of the sections, written to a scratch file of their
// own as the blocks of the cache are made, for the height layer to be made of them once those are written
// (basic_region::StoreHeights()). the vertices are given back where they lie in the file mapped, so holding them takes no private memory
class TerrainSpill {
public:
    explicit TerrainSpill( std::filesystem::path Path, std::size_t Buffer = Spill::defaultBuffer ) :
        file { std::move( Path ), Buffer } {}

    bool Ok() const {
        return file.Ok(); }
    // the terrain shapes of the section of the number Section, the sections numbered in the order the height layer takes them. any
    // order of the sections, each once, on one thread
    void Add( std::size_t Section, TerrainShapes const &Shapes );
    // ends the writing. the shapes are given back after it
    void Finish() {
        file.Finish(); }
    // gives each shape to Visit, with its material and its vertices, in the order of the sections and of their shapes. the vertices
    // stay where they are given while the spill lives: in the file mapped, in the buffer a failed write left them in, or in a copy the
    // spill keeps where neither holds them. returns: false when one can't be read back, and nothing more is given then
    bool Visit( std::function<void( material_handle, std::span<world_vertex const> )> const &Visitor );
    // the bytes of all the vertices added
    std::uint64_t Size() const {
        return file.Size(); }
    std::filesystem::path const &Path() const {
        return file.Path(); }
    // the next write to the file fails, as on a full disk
    void FailWritesForTest() {
        file.FailWritesForTest(); }

private:
    // the terrain shapes of a section and the place of their vertices in the file
    struct Section {
        std::uint64_t offset { 0 };
        std::vector<TerrainShapes::Shape> shapes;
    };

    Spill file;
    std::vector<Section> sections;
    std::deque<std::vector<world_vertex>> copies; // the vertices the file can't give in place, see Visit()
};

// whether a shape with its centre at Shape may be merged into one with its centre at Target, as near as basic_cell::insert() asks
inline bool MergeReach( glm::dvec3 const &Shape, glm::dvec3 const &Target ) {
    return glm::length2( Shape - Target ) < 25.0 * 25.0; }

// what of a shape decides which shapes of a list of a cell it may be merged into, besides how near they are (MergeReach()): the same
// view ranges (basic_cell::insert()), material, lighting, terrain file and kind (shape_node::merge())
struct MergeKey {
    double rangeMin { 0.0 };
    double rangeMax { 0.0 };
    material_handle material { null_handle };
    lighting_data lighting;
    std::uint16_t terrainFile { 0 };
    bool terrain { false };

    static MergeKey Of( shape_node::shapenode_data const &Shape );
    // the key of a shape of the section itself, which merges into one of the section whatever their view ranges
    // (basic_section::insert())
    static MergeKey OfSection( shape_node::shapenode_data const &Shape );
    // whether the shapes of the keys may be merged; never with a value that isn't a number
    friend bool operator==( MergeKey const &Left, MergeKey const &Right ) {
        return Left.rangeMin == Right.rangeMin && Left.rangeMax == Right.rangeMax && Left.material == Right.material && Left.lighting == Right.lighting
            && Left.terrainFile == Right.terrainFile && Left.terrain == Right.terrain; }
};

// the shapes of a list of a cell, for the shapes coming to it to be merged into the first of them they may be merged into, as
// basic_cell::insert() goes through the list for it, found among the shapes of the same key near the shape rather than by going
// through the list: a section of the terrain holds thousands of shapes, which merge with none of them. or the shapes of the section
// itself, which merge into the first of the same key wherever it is. for the shapes put back into a section from the spill
// (basic_section::Unspill())
class MergeCandidates {
public:
    // Reach: whether a shape merges only into those within the reach of a merge (MergeReach()), as in a cell
    explicit MergeCandidates( bool const Reach = true ) :
        reach { Reach } {}
    // the index of the first shape of the list the shape of the key and the centre may be merged into, none when there's none
    std::optional<std::size_t> First( MergeKey const &Key, glm::dvec3 const &Center ) const;
    // the shape appended to the list, of the next index
    void Add( MergeKey const &Key, glm::dvec3 const &Center );
    // the centre of the shape of the index moved, as it does when another is merged into it
    void Move( std::size_t Index, glm::dvec3 const &Center );

private:
    // the side of the cubes the shapes are sorted into by their centres, wider than the reach of a merge
    static constexpr double bucketSide { 32.0 };
    // beyond it, or not a number, a centre is kept with the shapes looked at for any centre
    static constexpr double bucketLimit { 1e15 };

    struct Bucket {
        std::size_t group { 0 };
        std::int64_t x { 0 };
        std::int64_t y { 0 };
        std::int64_t z { 0 };

        friend bool operator==( Bucket const &, Bucket const & ) = default;
    };
    struct BucketHash {
        std::size_t operator()( Bucket const &Bucket ) const;
    };
    struct KeyHash {
        std::size_t operator()( MergeKey const &Key ) const;
    };
    static constexpr std::size_t noGroup { static_cast<std::size_t>( -1 ) };
    struct Entry {
        std::size_t group { noGroup }; // of the key; none for a key that merges with none
        glm::dvec3 center { 0.0 };
    };

    static std::optional<Bucket> bucketOf( std::size_t Group, glm::dvec3 const &Center );
    // the shape of the index into the bucket of its centre, or among the loose ones of its group
    void place( std::size_t Index );
    // the shape of the index out of where place() put it
    void unplace( std::size_t Index );
    // the first of the shapes of the indices the shape of the centre may be merged into, if before Best
    void firstOf( std::vector<std::size_t> const &Indices, glm::dvec3 const &Center, std::size_t &Best ) const;

    bool reach { true };
    std::vector<Entry> entries; // of the shapes of the list, by their indices
    std::unordered_map<MergeKey, std::size_t, KeyHash> groups; // of the keys of the list
    std::vector<std::vector<std::size_t>> loose; // of each group, the shapes whose centres are in no bucket; without the reach, the first
    std::unordered_map<Bucket, std::vector<std::size_t>, BucketHash> buckets;
};

// the name of the spill of the cache of the shapes Cachefile: <cache>.<hex>.spill.tmp, a number of its own for each load
std::string FileName( std::string const &Cachefile );
// removes the spills of the cache left by a load the game ended during
void RemoveStaleFiles( std::string const &Cachefile );

} // namespace scene::shape_spill
