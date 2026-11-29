/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// writing, reading and checking of EU07M files

#include "model/eu07m/eu07m_model.h"
#include "model/eu07m/eu07m_store.h"

#include <string>
#include <vector>

namespace eu07m {

struct write_options {
	bool compress{true}; // zstd for the sections where it saves at least an eighth
	int level{9};
	bool codec{true}; // the codecs of meshoptimizer for the vertex and index streams, which unpack several times faster than zstd
	// zstd also over the streams in a codec: the smallest file (for an archive), which loads slower. measured on a vehicle of
	// 580 thousand vertices: 7.8 MB and 47 ms with it, 12.2 MB and 37 ms without it
	bool compress_streams{false};
};

// the file of the model. the model is written as it is, the ranges of the primitives it refers to in the geometry store (GREF) left out
// of its streams; validate() it first
std::vector<std::byte> write(model const &Model, write_options const &Options = {});

struct read_options {
	bool verify_hash{false}; // the hash of the content, which costs a pass over the whole file
	bool keep_unknown{true}; // the sections the reader doesn't know, for the tools to write back
	// the blocks of the geometry store a model refers to (GREF), put back in its streams; a model with references and no source
	// is refused
	block_source blocks;
	// the vertex and index streams (VPOS VATT VSKN VSKW VUSR VBND IDX2 IDX4) and the blocks of the store. without them the model
	// has the rest, its structure, checked without what needs the streams (validate_scope::structure); the game reads the
	// streams of a streamed model later (modelstreaming)
	bool streams{true};
};

struct read_result {
	bool ok{false};
	std::string error; // what is wrong with the file, when not ok
	std::uint64_t content_hash{0}; // from the header: the same file read again has the same one
	std::uint64_t stream_bytes{0}; // the vertex and index streams unpacked, as the file has them (without the blocks of the store)
};

// reads the file into the model and checks it with validate(). a file which fails leaves the model empty
read_result read(std::span<std::byte const> File, model &Model, read_options const &Options = {});
// the same from the file at Path, reading only the parts of the file the options ask for: without the streams the structure
// alone, a small part of a large model. the hash of the content isn't verified
read_result read_file(std::string const &Path, model &Model, read_options const &Options = {});

enum class validate_scope {
	whole,
	structure, // what can be checked without the streams: their counts and ranges aren't
};

// the faults of the model, each a line of text; empty when it can be used. stops after Limit faults
std::vector<std::string> validate(model const &Model, std::size_t Limit = 16, validate_scope Scope = validate_scope::whole);

} // namespace eu07m
