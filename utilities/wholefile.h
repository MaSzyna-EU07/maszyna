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
#include <cstdint>
#include <cstdio>
#include <memory>
#include <span>
#include <string>

// the content of a whole file, kept in memory
struct whole_file
{
	std::unique_ptr<char[]> data;
	std::size_t size{0};
};

// reads the whole file with one large read. a file stream reads a file which isn't in the system's cache yet from a
// hard disk in small pieces, slower (2026-11, .e3d files of a scenario: about 24 MB/s against 38 MB/s for one read).
// a file which can't be opened or is empty gives no data, nor does what isn't a regular file (a folder); a read which
// stops early gives what was read
whole_file read_whole_file(std::string const &Path);

// a file opened for reads of its parts, each with one unbuffered read, as read_whole_file() reads the whole
class file_parts
{
  public:
	explicit file_parts(std::string const &Path);
	~file_parts();
	file_parts(file_parts const &) = delete;
	file_parts &operator=(file_parts const &) = delete;

	bool is_open() const
	{
		return m_file != nullptr;
	}
	std::uint64_t size() const
	{
		return m_size;
	}
	// fills Output with the bytes from Offset on. false when the file hasn't them all
	bool read(std::uint64_t Offset, std::span<std::byte> Output);

  private:
	std::FILE *m_file{nullptr};
	std::uint64_t m_size{0};
};
