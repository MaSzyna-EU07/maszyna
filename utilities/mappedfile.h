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
class mapped_file {
public:
	// a temporary file is removed with the object, or with the process if it ends first
	explicit mapped_file(std::filesystem::path const &Path, bool Temporary = false);
	~mapped_file();
	mapped_file(mapped_file const &) = delete;
	mapped_file &operator=(mapped_file const &) = delete;

	// whether the file was mapped; an empty file is, with no bytes
	bool ok() const { return m_ok; }
	// the bytes of the file, valid while the object lives
	std::string_view bytes() const { return {static_cast<char const *>(m_view), m_size}; }

private:
	void *m_view{nullptr};
	std::size_t m_size{0};
	bool m_ok{false};
#ifdef _WIN32
	void *m_file{nullptr};
	void *m_mapping{nullptr};
#else
	int m_descriptor{-1};
#endif
};
