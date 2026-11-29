/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the geometry shared by the models of a family (the variants of a vehicle): blocks of the geometry of primitives kept once in the
// store of the folder (geometry.eu07mpack) and referred to by the models (GREF) instead of being repeated in each of them

#include "model/eu07m/eu07m_model.h"

#include <array>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace eu07m {

using block_id = std::array<std::uint64_t, 2>;

// the name of the store in the folder of the models
constexpr char const *store_file_name{"geometry.eu07mpack"};

// the streams a block carries, in this order after its header
namespace block_streams {
constexpr std::uint32_t positions{0x1};
constexpr std::uint32_t attributes{0x2};
constexpr std::uint32_t weights{0x4};
constexpr std::uint32_t weights_wide{0x8};
constexpr std::uint32_t userdata{0x10};
constexpr std::uint32_t bindings{0x20};
} // namespace block_streams

// the head of a block: the streams it has, its vertices and indices, and the size of an index (0, 2 or 4)
struct block_header {
	std::uint32_t streams{0};
	std::uint32_t vertex_count{0};
	std::uint32_t index_count{0};
	std::uint32_t index_size{0};
};
static_assert(sizeof(block_header) == 16);

// whether the geometry of the primitive can go to the store: it has vertices, and its vertex and index ranges are its own
bool shareable(model const &Model, std::uint32_t Primitive);
// the block of the primitive: its vertices in every vertex stream the model has and its indices
std::vector<std::byte> make_block(model const &Model, primitive_record const &Primitive);
// 128 bits of the block: two FNV-1a 64 of its bytes with different seeds
block_id block_hash(std::span<std::byte const> Block);

// gives the block of a reference; false when there's none
using block_source = std::function<bool(geometry_reference_record const &Reference, std::vector<std::byte> &Block)>;
// the blocks of the references of the model put back in the places of their primitives in the streams, which the file has without
// them. false with the reason when a block is missing or doesn't fit. Verify: the bytes of each block hashed again against the
// reference (the tools); the game finds the block by the hash and checks its counts only
bool insert_blocks(model &Model, block_source const &Source, std::string &Error, bool Verify = true);
// the streams of the model without the ranges of the primitives it refers to, as the file keeps them
model remove_referenced(model const &Model);

// the file of a store holding the blocks, each once (by its hash and its bytes), sorted by their hash
std::vector<std::byte> write_store(std::vector<std::vector<std::byte>> const &Blocks);

// an entry of the index of a store: the hash of the block, where it lies, its sizes in the file and unpacked
struct store_entry {
	block_id hash{};
	std::uint64_t offset{0};
	std::uint32_t stored_size{0};
	std::uint32_t size{0};
	std::uint32_t flags{0}; // 0x1 zstd
	std::uint32_t reserved{0};
};
static_assert(sizeof(store_entry) == 40);

class geometry_store {
  public:
	// the index of a store file; the blocks are read from the file when asked for
	bool open(std::filesystem::path const &Path, std::string &Error);
	// a store held in memory
	bool open(std::vector<std::byte> Data, std::string &Error);
	// the block with the hash, unpacked; false when the store hasn't it
	bool block(block_id const &Hash, std::vector<std::byte> &Block) const;
	std::vector<block_id> blocks() const;
	std::size_t size() const {
		return m_index.size();
	}

  private:
	bool stored(store_entry const &Entry, std::vector<std::byte> &Bytes) const;

	std::filesystem::path m_path;
	std::vector<std::byte> m_data; // a store in memory
	std::vector<store_entry> m_index;
};

// the store of the folder of the model file, opened once in a process and kept; nullptr when the folder has none
std::shared_ptr<geometry_store const> family_store(std::filesystem::path const &ModelFile);
// the blocks of the store, for read_options::blocks; none without a store
block_source store_source(std::shared_ptr<geometry_store const> Store);

} // namespace eu07m
