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
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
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
    // whether a write to the file failed: what was appended since is in the buffer, and nothing more is to be appended
    bool Failed() const {
        return failed; }
    // ends the writing: the buffer written when it can be, the file opened for reading. the shapes are read back after it
    void Finish();
    // the shape at the place, from the file or from the buffer not written. any thread, after Finish(). returns: false when it can't
    // be read whole
    bool Read( Place const &Where, std::string &Name, shape_node::shapenode_data &Data ) const;
    // the bytes of all the shapes appended
    std::uint64_t Size() const {
        return written + buffer.size(); }
    std::filesystem::path const &Path() const {
        return path; }
    // the next write to the file fails, as on a full disk
    void FailWritesForTest() {
        output.setstate( std::ios::badbit ); }

private:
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

// the name of the spill of the cache of the shapes Cachefile: <cache>.<hex>.spill.tmp, a number of its own for each load
std::string FileName( std::string const &Cachefile );
// removes the spills of the cache left by a load the game ended during
void RemoveStaleFiles( std::string const &Cachefile );

} // namespace scene::shape_spill
