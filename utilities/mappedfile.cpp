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

MappedFile::MappedFile(std::filesystem::path const &Path, bool const Temporary) {
	// a temporary file goes as its last handle closes, the mapping's included
	auto const handle{Temporary ? CreateFileW(Path.c_str(), GENERIC_READ | DELETE, FILE_SHARE_READ | FILE_SHARE_DELETE, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL | FILE_FLAG_DELETE_ON_CLOSE, nullptr)
	                            : CreateFileW(Path.c_str(), GENERIC_READ, FILE_SHARE_READ, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL | FILE_FLAG_SEQUENTIAL_SCAN, nullptr)};
	if (handle == INVALID_HANDLE_VALUE)
		return;
	file = handle;
	LARGE_INTEGER length{};
	if (GetFileSizeEx(handle, &length) == 0)
		return;
	if (length.QuadPart == 0) {
		// a file of no bytes can't be mapped, and needn't be
		mapped = true;
		return;
	}
	mapping = CreateFileMappingW(handle, nullptr, PAGE_READONLY, 0, 0, nullptr);
	if (mapping == nullptr)
		return;
	view = MapViewOfFile(mapping, FILE_MAP_READ, 0, 0, 0);
	if (view == nullptr)
		return;
	size = static_cast<std::size_t>(length.QuadPart);
	mapped = true;
}

MappedFile::~MappedFile() {
	if (view != nullptr)
		UnmapViewOfFile(view);
	if (mapping != nullptr)
		CloseHandle(mapping);
	if (file != nullptr)
		CloseHandle(file);
}

#else

MappedFile::MappedFile(std::filesystem::path const &Path, bool const Temporary) {
	descriptor = open(Path.c_str(), O_RDONLY);
	if (descriptor < 0)
		return;
	if (Temporary) {
		// the open descriptor and the mapping keep the bytes; the name goes at once
		unlink(Path.c_str());
	}
	struct stat status {};
	if (fstat(descriptor, &status) != 0)
		return;
	if (status.st_size == 0) {
		// a file of no bytes can't be mapped, and needn't be
		mapped = true;
		return;
	}
	auto *const bytes{mmap(nullptr, static_cast<std::size_t>(status.st_size), PROT_READ, MAP_PRIVATE, descriptor, 0)};
	if (bytes == MAP_FAILED)
		return;
	view = bytes;
	size = static_cast<std::size_t>(status.st_size);
	mapped = true;
}

MappedFile::~MappedFile() {
	if (view != nullptr)
		munmap(view, size);
	if (descriptor >= 0)
		close(descriptor);
}

#endif
