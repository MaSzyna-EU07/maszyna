/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <filesystem>
#include <string_view>

// a file mapped into memory to be read. its bytes are the pages of the file, which the system reads in as they are touched and can
// drop again, so a file of gigabytes read through takes none of the private memory of the process
class MappedFile {
public:
	// a temporary file is removed with the object, or with the process if it ends first
	explicit MappedFile(std::filesystem::path const &Path, bool Temporary = false);
	~MappedFile();
	MappedFile(MappedFile const &) = delete;
	MappedFile &operator=(MappedFile const &) = delete;

	// whether the file was mapped; an empty file is, with no bytes
	bool IsMapped() const { return mapped; }
	// the bytes of the file, valid while the object lives
	std::string_view Bytes() const { return {static_cast<char const *>(view), size}; }

private:
	void *view{nullptr};
	std::size_t size{0};
	bool mapped{false};
#ifdef _WIN32
	void *file{nullptr};
	void *mapping{nullptr};
#else
	int descriptor{-1};
#endif
};
