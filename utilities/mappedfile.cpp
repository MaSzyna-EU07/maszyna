/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "utilities/mappedfile.h"

#ifndef _WIN32
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

#ifdef _WIN32

mapped_file::mapped_file(std::filesystem::path const &Path, bool const Temporary) {
	// a temporary file goes as its last handle closes, the mapping's included
	auto const file{Temporary ? CreateFileW(Path.c_str(), GENERIC_READ | DELETE, FILE_SHARE_READ | FILE_SHARE_DELETE, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL | FILE_FLAG_DELETE_ON_CLOSE, nullptr)
	                          : CreateFileW(Path.c_str(), GENERIC_READ, FILE_SHARE_READ, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL | FILE_FLAG_SEQUENTIAL_SCAN, nullptr)};
	if (file == INVALID_HANDLE_VALUE)
		return;
	m_file = file;
	LARGE_INTEGER size{};
	if (GetFileSizeEx(file, &size) == 0)
		return;
	if (size.QuadPart == 0) {
		// a file of no bytes can't be mapped, and needn't be
		m_ok = true;
		return;
	}
	m_mapping = CreateFileMappingW(file, nullptr, PAGE_READONLY, 0, 0, nullptr);
	if (m_mapping == nullptr)
		return;
	m_view = MapViewOfFile(m_mapping, FILE_MAP_READ, 0, 0, 0);
	if (m_view == nullptr)
		return;
	m_size = static_cast<std::size_t>(size.QuadPart);
	m_ok = true;
}

mapped_file::~mapped_file() {
	if (m_view != nullptr)
		UnmapViewOfFile(m_view);
	if (m_mapping != nullptr)
		CloseHandle(m_mapping);
	if (m_file != nullptr)
		CloseHandle(m_file);
}

#else

mapped_file::mapped_file(std::filesystem::path const &Path, bool const Temporary) {
	m_descriptor = open(Path.c_str(), O_RDONLY);
	if (m_descriptor < 0)
		return;
	if (Temporary) {
		// the open descriptor and the mapping keep the bytes; the name goes at once
		unlink(Path.c_str());
	}
	struct stat status {};
	if (fstat(m_descriptor, &status) != 0)
		return;
	if (status.st_size == 0) {
		// a file of no bytes can't be mapped, and needn't be
		m_ok = true;
		return;
	}
	auto *const view{mmap(nullptr, static_cast<std::size_t>(status.st_size), PROT_READ, MAP_PRIVATE, m_descriptor, 0)};
	if (view == MAP_FAILED)
		return;
	m_view = view;
	m_size = static_cast<std::size_t>(status.st_size);
	m_ok = true;
}

mapped_file::~mapped_file() {
	if (m_view != nullptr)
		munmap(m_view, m_size);
	if (m_descriptor >= 0)
		close(m_descriptor);
}

#endif
