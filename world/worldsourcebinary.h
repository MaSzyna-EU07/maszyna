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
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "world/worldcache.h"

// the binary form of the files of a package of the source (docs/world-format-eu07.md, section 13, "The binary form"): a header of 24
// bytes, then the fields of the file packed with zstd, in frames of a fixed size of the fields. the header and the fields are written
// byte by byte, little-endian, never as a struct, so the same fields give the same bytes with any compiler, on any system
namespace world_source_binary {

// as EU07_FILEHEADER of .sbt and .btf, then the kind of the file
inline constexpr std::uint32_t file_magic{world_cache::four_cc('E', 'U', '0', '7')};
// the package file, and the file of a region of the logic or a tile of the surroundings
inline constexpr std::uint32_t package_type{world_cache::four_cc('E', 'S', 'P', 'K')};
inline constexpr std::uint32_t region_type{world_cache::four_cc('E', 'S', 'R', 'G')};
// a stored file: a template, a file of the catenary or another file the packages and the scenario read as a file
inline constexpr std::uint32_t file_type{world_cache::four_cc('E', 'S', 'F', 'L')};
// the stored scenario: the text of a scenario file, the runs its packages stand for named by their packages (world_source::StoreScenario())
inline constexpr std::uint32_t scenario_type{world_cache::four_cc('E', 'S', 'S', 'C')};
// the index of a scenario for the starters (world/scenarioindex.h), its fields with a layout version of their own
inline constexpr std::uint32_t index_type{world_cache::four_cc('E', 'S', 'I', 'X')};
// the versions of the package, after those of the text (3 and 4): 5, its first binary form, 6, which adds the instance records of
// the prefabs to the files of its regions and the definitions of the prefabs (world/worldsourceprefab.h), 7, which adds the records
// of the statements (world/worldsourcerecord.h), and 8, a definition of a prefab whose body is records with slots, without the text
// of its template, and 9, which adds the budget categories (world/budgetcategory.h) to a package file and to a definition of a prefab,
// each only where it has them. a file is written in the first version which holds what it holds, so a package without records is of version 5 or
// 6, byte for byte as before. a reader reads every version from 5 up to its own, and refuses a newer one
inline constexpr std::uint32_t first_version{5};
inline constexpr std::uint32_t prefab_version{6};
inline constexpr std::uint32_t record_version{7};
inline constexpr std::uint32_t prefab_record_version{8};
inline constexpr std::uint32_t category_version{9};
// the newest version of the fields
inline constexpr std::uint32_t version{category_version};
// version 10: a package file, a stored scenario or a stored file with the model of its tracks (editor/project/projectFile.hpp), which the editor keeps
// in the file its tracks are in and the simulator passes over. it wraps the fields of the versions above, with nothing of them changed:
// the fields, the bytes of the model, their count (8 bytes) and the version of the fields (4 bytes). written only with a model
inline constexpr std::uint32_t model_version{10};
// the newest version this build writes a file of the kind (its four letters) in, where it holds what that version brought: a package,
// a region, a definition of a prefab, a stored scenario and a stored file 8 (typed values of instances, definitions and templates as
// records with slots), the others, which no version changed, 5. version 9 isn't among them: it only adds what a file may hold, so a file
// of version 8 without it isn't out of date
constexpr std::uint32_t NewestVersion(std::uint32_t const type) {
	if (type == package_type || type == region_type || type == scenario_type || type == file_type || type == world_cache::four_cc('E', 'S', 'P', 'F'))
		return prefab_record_version;
	return first_version;
}
inline constexpr std::size_t header_size{24};

// whether the bytes start as a file of the binary form does, of either kind
bool IsBinary(std::string_view bytes);
// whether the bytes start as a file of the binary form of the kind does (its header, without the fields)
bool IsKind(std::string_view bytes, std::uint32_t type);
// the version its header gives a file of the binary form of the kind, from its first bytes (header_size of them do) or from its file;
// none for a file of another kind or form, or none there
std::optional<std::uint32_t> HeaderVersion(std::string_view bytes, std::uint32_t type);
std::optional<std::uint32_t> FileHeaderVersion(std::filesystem::path const &file, std::uint32_t type);
// the bytes of a file of the kind and the version holding the fields, which are the parts one after another (the text of a large
// region isn't copied into one string first); empty if zstd failed
std::string Pack(std::uint32_t type, std::vector<std::string_view> const &parts, std::uint32_t fileVersion = first_version);
// the same with the model of the tracks (model_version); with an empty one the bytes of Pack()
std::string PackWithModel(std::uint32_t type, std::vector<std::string_view> parts, std::uint32_t fileVersion, std::string_view model);
// the fields of a file of the kind: returns the empty string on success, the reason why the file can't be read otherwise (another
// kind, a newer version, broken). FileVersion: given, the version of its fields; Model: given, the model of its tracks, empty for none
std::string Unpack(std::string_view bytes, std::uint32_t type, std::string &fields, std::uint32_t *fileVersion = nullptr, std::string *model = nullptr);

// the fields of a file as they are written: integers little-endian, floats by their bits, a text as its length (8 bytes) and its bytes
class FieldWriter {
public:
	void U8(std::uint8_t value);
	void U32(std::uint32_t value);
	void U64(std::uint64_t value);
	void F32(float value);
	void F64(double value);
	void Text(std::string_view value);
	std::string const &Bytes() const { return m_bytes; }
	std::string &Bytes() { return m_bytes; }

private:
	std::string m_bytes;
};

// the fields of a file as they are read; once a field runs past the end, it and all after it read as zero or empty, and Failed() says so
class FieldReader {
public:
	explicit FieldReader(std::string_view bytes) : m_bytes{bytes} {}
	std::uint8_t U8();
	std::uint32_t U32();
	std::uint64_t U64();
	float F32();
	double F64();
	std::string_view Text();
	bool Failed() const { return m_failed; }
	// how many of the bytes are read
	std::size_t Position() const { return m_position; }
	// every field read, nothing left after them
	bool Done() const { return false == m_failed && m_position == m_bytes.size(); }

private:
	std::uint64_t Unsigned(std::size_t size);

	std::string_view m_bytes;
	std::size_t m_position{0};
	bool m_failed{false};
};

} // namespace world_source_binary
