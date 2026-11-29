/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the geometry store of a folder of EU07M models made and taken apart (-eu07m pack / unpack)

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <ostream>

namespace eu07m {

struct pack_result {
	bool ok{false};
	std::size_t models{0};
	std::size_t blocks{0}; // in the store
	std::size_t references{0}; // of all the models
	std::uintmax_t bytes_before{0}; // the models and the store there was
	std::uintmax_t bytes_after{0};
};

// the geometry of the primitives of at least MinBytes which occur more than once in the models of the folder moved to its store
// (geometry.eu07mpack), made anew from all of them; the models are written again referring to it. every model is read back and
// compared with what it was before it's replaced. what was done goes to Log
pack_result pack_folder(std::filesystem::path const &Folder, std::size_t MinBytes, std::ostream &Log);
// the models of the folder written again with their whole geometry; the store is left for the user to delete
pack_result unpack_folder(std::filesystem::path const &Folder, std::ostream &Log);

} // namespace eu07m
