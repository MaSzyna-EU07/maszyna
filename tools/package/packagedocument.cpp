/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "tools/package/packagedocument.h"
#include "tools/package/packagenames.h"
#include "tools/package/packagescript.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <exception>
#include <format>
#include <fstream>
#include <iterator>
#include <optional>
#include <random>
#include <ranges>
#include <set>
#include <system_error>
#include <unordered_map>
#include <utility>

#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "world/scenarioindex.h"
#include "world/worldsourcebinary.h"
#include "world/worldsourcechecks.h"
#include "world/worldsourcepaths.h"
#include "world/worldsourceprefab.h"
#include "world/worldsourceprefabrecords.h"

namespace package_tool {

namespace {

// the points of the text of a profile of the rails, as the game reads it: the empty string on success, the reason why the text isn't a
// profile otherwise
bool hasLongLine(std::string_view const text) {
	return std::ranges::any_of(text | std::views::split('\n'), [](auto const &line) {
		cParser words{std::string{line.begin(), line.end()}, cParser::buffer_TEXT};
		auto count{0};
		while (count <= 5 && false == words.getToken<std::string>(true, rail_profile::text_breaks).empty())
			++count;
		return count > 5;
	});
}

std::string profilePoints(std::string_view const text, std::vector<rail_profile::Point> &points) {
	cParser words{std::string{text}, cParser::buffer_TEXT};
	std::size_t count{0};
	for (auto word{words.getToken<std::string>(true, rail_profile::text_breaks)}; false == word.empty(); word = words.getToken<std::string>(true, rail_profile::text_breaks)) {
		if (double number{0.}; false == cParser::parseNumber(word, number))
			return std::format("\"{}\" isn't a number", word);
		++count;
	}
	if (count % 5 != 0)
		return "a point of fewer than five numbers: x, y, the normal x and y, and the coordinate of the texture";
	// the table of the window reads a point of each line
	if (hasLongLine(text))
		return "a line of more than five numbers: each point needs a line of its own";
	cParser input{std::string{text}, cParser::buffer_TEXT};
	points = rail_profile::ReadText(input);
	if (points.size() < 2)
		return "a profile needs two points at least";
	return {};
}

namespace fs = std::filesystem;

constexpr std::string_view packageFileName{"package.eu07"};
constexpr std::string_view standsForFileName{"stands_for.scm"};
constexpr std::string_view indexExtension{".scenario.eu07"};
// the backups of the files a save replaces: beside the folder of the package (<folder>.backup), outside of it, so that a repository
// which keeps the folders of the packages whole doesn't take them along, each with .bak after its name, so that the folder holds no
// package file which the editor (world_source_patch::ScenarioPackages()) would take for a package
constexpr std::string_view backupSuffix{".backup"};
// a text larger than this isn't edited in the window: the text control of the window holds and measures it whole each frame
constexpr std::size_t editableSize{16u << 20};

// the characters of the bytes 0x80 to 0xff of Windows-1250; the five bytes it doesn't define stand for the control characters of their
// numbers, so that every byte comes back as it was
constexpr std::array<char32_t, 128> cp1250{
	0x20AC, 0x0081, 0x201A, 0x0083, 0x201E, 0x2026, 0x2020, 0x2021, 0x0088, 0x2030, 0x0160, 0x2039, 0x015A, 0x0164, 0x017D, 0x0179,
	0x0090, 0x2018, 0x2019, 0x201C, 0x201D, 0x2022, 0x2013, 0x2014, 0x0098, 0x2122, 0x0161, 0x203A, 0x015B, 0x0165, 0x017E, 0x017A,
	0x00A0, 0x02C7, 0x02D8, 0x0141, 0x00A4, 0x0104, 0x00A6, 0x00A7, 0x00A8, 0x00A9, 0x015E, 0x00AB, 0x00AC, 0x00AD, 0x00AE, 0x017B,
	0x00B0, 0x00B1, 0x02DB, 0x0142, 0x00B4, 0x00B5, 0x00B6, 0x00B7, 0x00B8, 0x0105, 0x015F, 0x00BB, 0x013D, 0x02DD, 0x013E, 0x017C,
	0x0154, 0x00C1, 0x00C2, 0x0102, 0x00C4, 0x0139, 0x0106, 0x00C7, 0x010C, 0x00C9, 0x0118, 0x00CB, 0x011A, 0x00CD, 0x00CE, 0x010E,
	0x0110, 0x0143, 0x0147, 0x00D3, 0x00D4, 0x0150, 0x00D6, 0x00D7, 0x0158, 0x016E, 0x00DA, 0x0170, 0x00DC, 0x00DD, 0x0162, 0x00DF,
	0x0155, 0x00E1, 0x00E2, 0x0103, 0x00E4, 0x013A, 0x0107, 0x00E7, 0x010D, 0x00E9, 0x0119, 0x00EB, 0x011B, 0x00ED, 0x00EE, 0x010F,
	0x0111, 0x0144, 0x0148, 0x00F3, 0x00F4, 0x0151, 0x00F6, 0x00F7, 0x0159, 0x016F, 0x00FA, 0x0171, 0x00FC, 0x00FD, 0x0163, 0x02D9};

void appendUtf8(std::string &text, char32_t const character) {
	if (character < 0x80) {
		text += static_cast<char>(character);
	}
	else if (character < 0x800) {
		text += static_cast<char>(0xC0 | (character >> 6));
		text += static_cast<char>(0x80 | (character & 0x3F));
	}
	else {
		text += static_cast<char>(0xE0 | (character >> 12));
		text += static_cast<char>(0x80 | ((character >> 6) & 0x3F));
		text += static_cast<char>(0x80 | (character & 0x3F));
	}
}

// the length of the UTF-8 sequence the byte starts, 0 for a byte no sequence starts with
std::size_t sequenceLength(unsigned char const lead) {
	if (lead < 0x80)
		return 1;
	if (lead >= 0xC2 && lead <= 0xDF)
		return 2;
	if (lead >= 0xE0 && lead <= 0xEF)
		return 3;
	if (lead >= 0xF0 && lead <= 0xF4)
		return 4;
	return 0;
}

// the character of the sequence of the length at the place (a valid one, IsUtf8())
char32_t decodeUtf8(std::string_view const text, std::size_t const place, std::size_t const length) {
	constexpr std::array<unsigned, 5> leadMask{0, 0x7F, 0x1F, 0x0F, 0x07};
	auto character{static_cast<char32_t>(static_cast<unsigned char>(text[place]) & leadMask[length])};
	for (std::size_t next = 1; next < length; ++next)
		character = (character << 6) | (static_cast<unsigned char>(text[place + next]) & 0x3F);
	return character;
}

// the path as the game's functions take it: in the code page of the system on Windows, as the game's paths are
std::string native(fs::path const &path) {
	return path.string();
}

bool readBytes(fs::path const &path, std::string &bytes) {
	std::ifstream file{path, std::ios_base::binary};
	if (false == file.is_open())
		return false;
	bytes.assign(std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{});
	return false == file.bad();
}

std::string fourCc(std::string_view const bytes, std::size_t const place) {
	std::string text{bytes.substr(place, 4)};
	std::ranges::replace_if(text, [](char const letter) { return letter < 0x20 || letter > 0x7E; }, '?');
	return text;
}

std::uint64_t littleEndian(std::string_view const bytes, std::size_t const place, std::size_t const size) {
	std::uint64_t value{0};
	for (std::size_t index = 0; index < size; ++index)
		value |= static_cast<std::uint64_t>(static_cast<unsigned char>(bytes[place + index])) << (8 * index);
	return value;
}

std::size_t lineCount(std::string_view const text) {
	auto const ends{static_cast<std::size_t>(std::ranges::count(text, '\n'))};
	return ends + ((text.empty() || text.ends_with('\n')) ? 0 : 1);
}

// a name the tape gave (the files of a package), for the window
std::string shown(std::string_view const bytes) {
	return IsDataUtf8(bytes) ? std::string{bytes} : Cp1250ToUtf8(bytes);
}

std::string sizeText(std::uint64_t const bytes) {
	if (bytes < 10'000)
		return std::format("{} B", bytes);
	if (bytes < 10'000'000)
		return std::format("{} KB", (bytes + 512) / 1024);
	return std::format("{} MB", (bytes + (1u << 19)) >> 20);
}

std::string headerText(BinaryHeader const &header) {
	return std::format("binary header: magic {}, kind {}, version {}, flags {}, fields {} bytes, file {} bytes\n", header.magic, header.kind, header.version, header.flags,
	                   header.fieldsSize, header.fileSize);
}

// a folder of its own in the folder of the temporary files, removed with its contents when it goes
class TemporaryFolder {
public:
	TemporaryFolder() {
		std::random_device random;
		std::error_code error;
		auto const base{fs::temp_directory_path(error)}; // NOSONAR(cpp:S5443): the folder is made anew below, never one found there, and only its owner may use it
		// a new folder of a random name, made by this call (an existing one, which someone else may have made, is never taken)
		for (auto attempt{0}; attempt < 16 && m_path.empty(); ++attempt) {
			auto const candidate{base / std::format("eu07-package-{:08x}{:08x}", random(), random())};
			if (fs::create_directory(candidate, error))
				m_path = candidate;
		}
		if (false == m_path.empty())
			fs::permissions(m_path, fs::perms::owner_all, fs::perm_options::replace, error);
	}
	TemporaryFolder(TemporaryFolder const &) = delete;
	TemporaryFolder &operator=(TemporaryFolder const &) = delete;
	~TemporaryFolder() {
		std::error_code error;
		if (false == m_path.empty())
			fs::remove_all(m_path, error);
	}
	fs::path const &Path() const { return m_path; }

private:
	fs::path m_path;
};

// the fields of a file of the binary form of the kind, empty with the reason when it can't be unpacked
std::string fieldsOf(std::string_view const bytes, std::uint32_t const type, std::string &reason) {
	std::string fields;
	reason = world_source_binary::Unpack(bytes, type, fields);
	return fields;
}

// whether the files hold the same: the same fields of a file of the binary form (an update of zstd may pack them into other bytes), the
// same bytes of a text
bool sameContent(std::string const &left, std::string const &right, std::uint32_t const type) {
	if (world_source_binary::IsBinary(left) != world_source_binary::IsBinary(right))
		return false;
	if (false == world_source_binary::IsBinary(left))
		return left == right;
	std::string leftReason;
	std::string rightReason;
	auto const leftFields{fieldsOf(left, type, leftReason)};
	auto const rightFields{fieldsOf(right, type, rightReason)};
	return leftReason.empty() && rightReason.empty() && leftFields == rightFields;
}

// what of a package file the writer of this build writes the same: all but the key of a run, which it no longer writes, and the line
// ends of the text the package stands for, which it writes with "\n" (both since 22.12.2026)
bool samePackageFile(std::string_view const left, std::string_view const right) {
	world_source::PackageFile one;
	world_source::PackageFile other;
	if (false == world_source::ReadPackageFile(left, one).empty() || false == world_source::ReadPackageFile(right, other).empty())
		return false;
	auto const &a{one.header};
	auto const &b{other.header};
	return one.version == other.version && one.runs == other.runs && one.regions == other.regions && a.binary == b.binary && a.files == b.files && a.stamps == b.stamps
	       && a.source == b.source && a.rotation == b.rotation && a.origin == b.origin && a.scale == b.scale && a.layers == b.layers && a.categories == b.categories
	       && world_source::LfLineEnds(a.stands_for) == world_source::LfLineEnds(b.stands_for);
}

// whether the two reads of a package hold the same package, the key aside (a save clears it)
bool samePackage(world_source::package const &a, world_source::package const &b) {
	// the texts of the runs, whose pieces are read beside them for one of the two only
	auto const sameRun{[](world_source::run const &one, world_source::run const &other) { return one.region == other.region && one.surroundings == other.surroundings && one.layer == other.layer && one.text == other.text; }};
	return a.binary == b.binary && std::ranges::equal(a.runs, b.runs, sameRun) && a.files == b.files && a.stamps == b.stamps && a.source == b.source && a.rotation == b.rotation && a.origin == b.origin
	       && a.scale == b.scale && a.layers == b.layers && a.categories == b.categories && a.stands_for == b.stands_for;
}

// the bytes of the file, none if it isn't there
std::optional<std::string> bytesIfThere(fs::path const &path) {
	std::error_code error;
	if (std::string bytes; fs::exists(path, error) && readBytes(path, bytes))
		return bytes;
	return std::nullopt;
}

// the file with the bytes, through a file beside it renamed over it; none: the file removed
std::string putBack(fs::path const &path, std::optional<std::string> const &bytes) {
	// a file the write didn't get to is as it was
	if (bytesIfThere(path) == bytes)
		return {};
	std::error_code error;
	if (false == bytes.has_value()) {
		fs::remove(path, error);
		return error ? std::format("\"{}\" can't be removed", PathText(path)) : std::string{};
	}
	return WriteFileWhole(path, *bytes) ? std::string{} : std::format("\"{}\" can't be written", PathText(path));
}

fs::path keyFileOf(fs::path const &folder) {
	std::error_code error;
	auto const absolute{fs::absolute(folder, error).lexically_normal()};
	for (auto place{absolute}; place.has_relative_path(); place = place.parent_path()) {
		if (place.filename() == "source") {
			auto const scenery{place.parent_path().generic_string() + "/"};
			return fs::path{world_source::KeyFile(scenery, absolute.generic_string())};
		}
	}
	return {};
}

// the folder of the game of a package in the folder source/ of its folder of sceneries; empty otherwise
fs::path gameFolderOf(fs::path const &folder) {
	std::error_code error;
	auto const absolute{fs::absolute(folder, error).lexically_normal()};
	for (auto place{absolute}; place.has_relative_path(); place = place.parent_path()) {
		if (place.filename() == "source")
			return place.parent_path().parent_path();
	}
	return {};
}

// the file's name with .bak after it, beside it
fs::path withBak(fs::path path) {
	path += ".bak";
	return path;
}

// what follows the name of the files a save in another version replaces, before the suffix of the backups: the version they are of
std::string versionTag(int const version) {
	return std::format(".format{}", version);
}

// whether the text has a byte past ASCII
bool hasNonAscii(std::string_view const text) {
	return std::ranges::any_of(text, [](char const byte) { return static_cast<unsigned char>(byte) >= 0x80; });
}

// the package file of the folder of the package, of a file of a region in it (logic/ or surroundings/), empty if there's none
fs::path packageOfRegion(fs::path const &file) {
	auto const parent{file.parent_path()};
	if (auto const name{parent.filename()}; name != "logic" && name != "surroundings")
		return {};
	auto const folder{parent.parent_path()};
	std::error_code error;
	return fs::is_regular_file(folder / packageFileName, error) ? folder : fs::path{};
}

std::optional<std::uint64_t> notedDefinition(std::string const &file) {
	return world_source_prefab::Noted(file);
}

// the writes of a package of version 6 or 7 make its instance records and its records again, as the load which wrote it made them:
// of the templates whose definitions the records of the package named (world_source_prefab::Noted()), and of the statements of the
// types of records where the package has records. a package of an older version is written as it was. the same for a stored file of
// version 8 (Document::m_storedVersion); one older is written as it was, without them
class PiecedWrites {
public:
	explicit PiecedWrites(int const version) {
		if (version >= static_cast<int>(world_source_binary::prefab_version))
			world_source_prefab::MakeDefinitions(&notedDefinition);
		if (version >= static_cast<int>(world_source_binary::record_version))
			world_source_record::MakeRecords(true);
	}
	PiecedWrites(PiecedWrites const &) = delete;
	PiecedWrites &operator=(PiecedWrites const &) = delete;
	~PiecedWrites() {
		world_source_prefab::MakeDefinitions(m_maker);
		world_source_record::MakeRecords(m_making);
		// the census of what the writes made is the load's or the compile's, which logs it, not the tool's: taken, so that it isn't
		// left to the next of them
		static_cast<void>(world_source_prefab::TakeCensus());
		static_cast<void>(world_source_record::TakeCensus());
	}

private:
	// what was set before, put back after the writes
	world_source_prefab::DefinitionMaker m_maker{world_source_prefab::Maker()};
	bool m_making{world_source_record::Making()};
};
// the version whose writes make both
constexpr int recordWrites{static_cast<int>(world_source_binary::record_version)};

} // namespace

bool HoldsStatements(std::string_view const name) {
	auto const extension{world_source_record::Lowered(name.substr(std::min(name.rfind('.'), name.size())))};
	return extension == ".scn" || extension == ".scm" || extension == ".ctr" || extension == ".inc";
}

namespace {

// a line without its end, and whether it ends in "\r\n"
struct EndedLine {
	std::string_view text;
	bool carriage{false};
};

// the lines of the text; the last one is what follows the last line end, and may be empty
std::vector<EndedLine> endedLines(std::string_view const text) {
	std::vector<EndedLine> lines;
	std::size_t begin{0};
	auto end{text.find('\n')};
	while (end != std::string_view::npos) {
		auto const carriage{end > begin && text[end - 1] == '\r'};
		lines.emplace_back(text.substr(begin, end - begin - (carriage ? 1 : 0)), carriage);
		begin = end + 1;
		end = text.find('\n', begin);
	}
	lines.emplace_back(text.substr(begin), false);
	return lines;
}

} // namespace

std::string WithLineEndsOf(std::string_view const original, std::string_view const text) {
	auto const before{endedLines(original)};
	auto now{endedLines(text)};
	auto const both{static_cast<std::size_t>(std::ranges::count(before, true, &EndedLine::carriage))};
	if (both == 0)
		return std::string{text};
	// the lines ahead of the edit and those after it are the ones which were there, one by one
	auto const shorter{std::min(before.size(), now.size())};
	std::size_t first{0};
	for (; first < shorter && now[first].text == before[first].text; ++first)
		now[first].carriage = before[first].carriage;
	std::size_t last{0};
	for (; last < shorter - first && now[now.size() - 1 - last].text == before[before.size() - 1 - last].text; ++last)
		now[now.size() - 1 - last].carriage = before[before.size() - 1 - last].carriage;
	// between them a line which was there gets the end it had, where all like it had the same
	std::unordered_map<std::string_view, std::optional<bool>> ends;
	for (auto index{first}; index + last < before.size(); ++index) {
		auto const [line, added]{ends.try_emplace(before[index].text, before[index].carriage)};
		if (false == added && line->second != before[index].carriage)
			line->second.reset();
	}
	auto const usual{both * 2 >= before.size() - 1};
	for (auto index{first}; index + last < now.size(); ++index) {
		auto const known{ends.find(now[index].text)};
		now[index].carriage = known == ends.end() ? usual : known->second.value_or(usual);
	}
	std::string result;
	result.reserve(text.size() + now.size());
	for (std::size_t index = 0; index < now.size(); ++index) {
		result += now[index].text;
		if (index + 1 < now.size())
			result += now[index].carriage ? "\r\n" : "\n";
	}
	return result;
}

bool GameReads(std::string_view const text) {
	cParser words{std::string{text}, cParser::buffer_TEXT};
	words.expandIncludes = false;
	return false == words.getToken<std::string>(false).empty();
}

std::optional<BinaryHeader> ReadBinaryHeader(std::string_view const bytes) {
	if (bytes.size() < world_source_binary::header_size || false == world_source_binary::IsBinary(bytes))
		return std::nullopt;
	BinaryHeader header;
	header.magic = fourCc(bytes, 0);
	header.kind = fourCc(bytes, 4);
	header.version = static_cast<std::uint32_t>(littleEndian(bytes, 8, 4));
	header.flags = static_cast<std::uint32_t>(littleEndian(bytes, 12, 4));
	header.fieldsSize = littleEndian(bytes, 16, 8);
	header.fileSize = bytes.size();
	return header;
}

bool IsUtf8(std::string_view const bytes) {
	std::size_t place{0};
	while (place < bytes.size()) {
		auto const lead{static_cast<unsigned char>(bytes[place])};
		auto const length{sequenceLength(lead)};
		if (length == 0 || place + length > bytes.size())
			return false;
		for (std::size_t next = 1; next < length; ++next) {
			if ((static_cast<unsigned char>(bytes[place + next]) & 0xC0) != 0x80)
				return false;
		}
		// the overlong sequences of three and four bytes, the surrogates and what lies past U+10FFFF
		if (auto const second{length > 1 ? static_cast<unsigned char>(bytes[place + 1]) : 0u}; (lead == 0xE0 && second < 0xA0) || (lead == 0xED && second >= 0xA0) || (lead == 0xF0 && second < 0x90) || (lead == 0xF4 && second >= 0x90))
			return false;
		place += length;
	}
	return true;
}

fs::path FreePath(fs::path const &base, std::string_view const suffix) {
	std::error_code error;
	auto path{base};
	path += suffix;
	auto number{2};
	while (fs::exists(path, error)) {
		path = base;
		path += std::format("-{}{}", number, suffix);
		++number;
	}
	return path;
}

bool IsDataUtf8(std::string_view const bytes) {
	// in valid UTF-8 a byte of C6 to DF is the lead of a letter of U+0180 to U+07FF
	return IsUtf8(bytes) && std::ranges::none_of(bytes, [](char const byte) { return static_cast<unsigned char>(byte) >= 0xC6 && static_cast<unsigned char>(byte) <= 0xDF; });
}

fs::path KeyFileOf(fs::path const &folder) {
	return keyFileOf(folder);
}

std::string Cp1250ToUtf8(std::string_view const bytes) {
	std::string text;
	text.reserve(bytes.size() + bytes.size() / 8);
	for (auto const letter : bytes) {
		auto const byte{static_cast<unsigned char>(letter)};
		appendUtf8(text, byte < 0x80 ? char32_t{byte} : cp1250[byte - 0x80]);
	}
	return text;
}

bool Utf8ToCp1250(std::string_view const text, std::string &bytes) {
	bytes.clear();
	if (false == IsUtf8(text))
		return false;
	std::size_t place{0};
	while (place < text.size()) {
		auto const length{sequenceLength(static_cast<unsigned char>(text[place]))};
		auto const character{decodeUtf8(text, place, length)};
		place += length;
		if (character < 0x80) {
			bytes += static_cast<char>(character);
			continue;
		}
		auto const found{std::ranges::find(cp1250, character)};
		if (found == cp1250.end())
			return false;
		bytes += static_cast<char>(0x80 + (found - cp1250.begin()));
	}
	return true;
}

std::string PathText(fs::path const &path) {
	auto const text{path.generic_u8string()};
	return {text.begin(), text.end()};
}

std::string Document::Open(fs::path const &path) {
	*this = Document{};
	m_path = path;
	// the records are made by the game's own reading of their statements
	world_source_checks::Register();
	// a name the code page of the system hasn't, which the game's functions take the paths in
	try {
		return open(path);
	}
	catch (std::exception const &failure) {
		return std::format("\"{}\" can't be opened: {}", PathText(path), failure.what());
	}
}

std::string Document::open(fs::path const &path) {
	if (std::error_code error; fs::is_directory(path, error)) {
		if (false == fs::is_regular_file(path / packageFileName, error))
			return std::format("\"{}\" is a folder without a package file", PathText(path));
		return openPackage(path, path / packageFileName, {});
	}
	if (auto const folder{packageOfRegion(path)}; false == folder.empty())
		return openPackage(folder, folder / packageFileName, path);
	std::string bytes;
	if (false == readBytes(path, bytes))
		return std::format("\"{}\" can't be read", PathText(path));
	if (world_source_binary::IsBinary(bytes))
		return openBinary(bytes);
	if (path.filename() == packageFileName)
		return openPackage(path.parent_path(), path, {});
	m_fileBytes = bytes;
	m_bytes = std::move(bytes);
	m_nodes.emplace_back(NodeType::file, 0, PathText(path.filename()), 0);
	if (PathText(path.filename()).ends_with(indexExtension)) {
		m_kind = FileKind::scenarioIndex;
		scenario_index::Index index;
		// an index of the old text form holds the statements and the texts a starter reads (StarterText()), which a save leaves out
		std::string fields;
		if (auto const failure{scenario_index::Parse(m_bytes, index, &fields)}; false == failure.empty())
			m_readOnly = std::format("the index can't be read: {}", failure);
		else if (scenario_index::Text(index) != fields)
			m_readOnly = "the index isn't as the writer of this build writes it, so a save would change more than the edit";
		return {};
	}
	m_kind = FileKind::text;
	m_readOnly = "a text file, which can only be viewed";
	return {};
}

std::string Document::openBinary(std::string const &bytes) {
	m_binary = ReadBinaryHeader(bytes);
	auto const type{littleEndian(bytes, 4, 4)};
	if (type == world_source_binary::package_type)
		return openPackage(m_path.parent_path(), m_path, {});
	if (type == world_source_binary::region_type) {
		openRegionFile(bytes);
		return {};
	}
	if (type == world_source_binary::index_type) {
		openScenarioIndex(bytes);
		return {};
	}
	if (type == world_source_binary::file_type) {
		m_kind = FileKind::stored;
		m_fileBytes = bytes;
		if (std::string fields; false == world_source_binary::Unpack(bytes, world_source_binary::file_type, fields, &m_storedVersion).empty())
			m_storedVersion = 0;
		// the definitions its instance records name, not those of a package read before
		world_source_prefab::Forget();
		if (auto const failure{world_source::UnpackStoredFile(bytes, m_storedName, m_bytes, &m_storedRecords)}; false == failure.empty()) {
			m_problem = std::format("the stored file can't be read: {}", failure);
			m_readOnly = m_problem;
			m_nodes.emplace_back(NodeType::header, 0, PathText(m_path.filename()), 0);
			return {};
		}
		m_nodes.emplace_back(NodeType::header, 0, PathText(m_path.filename()), 0);
		m_nodes.emplace_back(NodeType::file, 1, shown(m_storedName), 0);
		m_firstNode = 1;
		// the writer of this build stores the same name and bytes in the same fields; the records made by the game's own reading of
		// their statements, as a load makes them
		if (m_storedRecords == world_source::StoredRecords::made)
			world_source_checks::Register();
		TemporaryFolder temporary;
		if (temporary.Path().empty()) {
			m_readOnly = "no temporary folder can be made, which the check that this build writes the file the same needs";
			return {};
		}
		world_source::write_counts counts;
		auto const copy{temporary.Path() / "stored.eu07"};
		std::string written;
		PiecedWrites const pieced{storedWrites()};
		// one which keeps records is of the newest version though it may hold none (a file whose every statement has a fault)
		auto const records{m_storedRecords == world_source::StoredRecords::made ? world_source::StoredRecords::newest : m_storedRecords};
		if (auto const failure{world_source::StoreFile(native(copy), m_storedName, m_bytes, counts, records)}; false == failure.empty() || false == readBytes(copy, written)
		    || false == sameContent(bytes, written, world_source_binary::file_type))
			m_readOnly = storedNotWritten();
		return {};
	}
	if (type == world_source_prefab::definition_type) {
		openPrefab(bytes);
		return {};
	}
	if (type == world_source_binary::scenario_type) {
		openStoredScenario(bytes);
		return {};
	}
	if (type == rail_profile::file_type) {
		openRailProfile(bytes);
		return {};
	}
	m_kind = FileKind::otherBinary;
	m_readOnly = "a file of the binary form of a kind this tool doesn't show";
	m_nodes.emplace_back(NodeType::header, 0, PathText(m_path.filename()), 0);
	return {};
}

void Document::openRegionFile(std::string const &bytes) {
	m_kind = FileKind::region;
	m_readOnly = "a region file away from its package: open the package file of its folder to edit it";
	if (auto const failure{world_source::ReadRegionFile(bytes, m_regionFile)}; false == failure.empty()) {
		m_problem = std::format("the region file can't be read: {}", failure);
		m_nodes.emplace_back(NodeType::header, 0, PathText(m_path.filename()), 0);
		return;
	}
	m_nodes.emplace_back(NodeType::regionFile, 0, PathText(m_path.filename()), 0);
	for (std::size_t run = 0; run < m_regionFile.runs.size(); ++run) {
		auto const &part{m_regionFile.runs[run]};
		m_nodes.emplace_back(NodeType::run, 1, std::format("run {}  {}  ({})", part.index, shown(part.layer), sizeText(part.text.size())), run);
	}
}

// shown and edited in its text form, written back in the binary one
void Document::openScenarioIndex(std::string const &bytes) {
	m_kind = FileKind::scenarioIndex;
	m_fileBytes = bytes;
	m_nodes.emplace_back(NodeType::file, 0, PathText(m_path.filename()), 0);
	scenario_index::Index index;
	std::uint32_t layout{0};
	if (auto const failure{scenario_index::Decode(bytes, index, &layout)}; false == failure.empty()) {
		m_readOnly = std::format("the index can't be read: {}", failure);
		return;
	}
	m_bytes = scenario_index::Text(index);
	// one of an earlier layout is saved in the current one
	if (layout == scenario_index::layoutVersion && scenario_index::Bytes(index) != bytes)
		m_readOnly = "the index isn't as the writer of this build writes it, so a save would change more than the edit";
}

void Document::openRailProfile(std::string const &bytes) {
	m_kind = FileKind::railProfile;
	m_fileBytes = bytes;
	m_cp1250Default = false;
	m_nodes.emplace_back(NodeType::header, 0, PathText(m_path.filename()), 0);
	std::vector<rail_profile::Point> points;
	if (auto const failure{rail_profile::Unpack(bytes, points)}; false == failure.empty()) {
		m_problem = std::format("the profile can't be read: {}", failure);
		m_readOnly = m_problem;
		return;
	}
	m_bytes = rail_profile::Text(points);
	m_nodes.emplace_back(NodeType::file, 1, "the points: x y, normal x y, u", 0);
	m_firstNode = 1;
	// the writer of this build packs the same points to the same bytes
	if (rail_profile::Pack(points) != bytes)
		m_readOnly = "the profile isn't as the writer of this build writes it, so a save would change more than the edit";
}

std::vector<rail_profile::Point> Document::ProfilePoints() const {
	std::vector<rail_profile::Point> points;
	if (m_kind != FileKind::railProfile || false == profilePoints(m_fileEdit.value_or(m_bytes), points).empty())
		return {};
	return points;
}

void Document::openPrefab(std::string const &bytes) {
	m_kind = FileKind::prefab;
	m_fileBytes = bytes;
	m_nodes.emplace_back(NodeType::header, 0, PathText(m_path.filename()), 0);
	// its name is the one its file has in the store, which the bytes are checked against
	std::uint64_t name{0};
	auto const stem{PathText(m_path.stem())};
	if (auto const [end, error]{std::from_chars(stem.data(), stem.data() + stem.size(), name, 16)}; error != std::errc{} || end != stem.data() + stem.size() || stem.size() != 16) {
		m_readOnly = "a definition of a prefab is named by its bytes";
		m_problem = "the name of the file isn't that of a definition (16 hexadecimal digits), which its bytes are checked against";
		return;
	}
	world_source_prefab::Definition definition;
	if (auto const failure{world_source_prefab::Unpack(bytes, name, definition)}; false == failure.empty()) {
		m_readOnly = "a definition of a prefab is named by its bytes";
		m_problem = std::format("the definition can't be read: {}", failure);
		return;
	}
	m_bytes = world_source_prefab_records::TextOf(definition);
	auto body{world_source_prefab_records::BodyOf(definition)};
	m_declared = std::move(body.parameters);
	m_definitionPieces = std::move(body.pieces);
	// the templates it includes, for the definition made of an edit
	m_nested = definition.nested;
	noteNested();
	if (SceneryFolder().empty())
		m_readOnly = "the definition isn't in the store of the prefabs of a folder of sceneries, which an edited one is written into";
	m_nodes.emplace_back(NodeType::file, 1, "the template", 0);
	m_firstNode = 1;
	m_prefabFacts = std::format("parameters: {}, in {} places\nstatements: {}\n", definition.parameters, definition.places.size(), definition.statements.size());
	for (auto const &statement : definition.statements)
		m_prefabFacts += std::format("  {}  {}\n", shown(statement.keyword), shown(statement.name));
	m_prefabFacts += std::format("nested templates: {}\n", definition.nested.size());
	for (auto const &nested : definition.nested)
		m_prefabFacts += std::format("  {}  {:016x}\n", shown(nested.file), nested.definition);
	if (definition.leavesRotation)
		m_prefabFacts += "its last rotate carries over to what follows its instances\n";
}

std::string Document::openPackage(fs::path const &folder, fs::path const &packageFile, fs::path const &selected) {
	m_kind = FileKind::package;
	m_folder = folder;
	m_path = packageFile;
	std::string bytes;
	if (false == readBytes(packageFile, bytes))
		return std::format("\"{}\" can't be read", PathText(packageFile));
	m_binary = ReadBinaryHeader(bytes);
	m_nodes.emplace_back(NodeType::header, 0, PathText(packageFile.filename()), 0);
	if (auto const failure{world_source::ReadPackageFile(bytes, m_packageFile)}; false == failure.empty()) {
		m_problem = std::format("the package file can't be read: {}", failure);
		m_readOnly = m_problem;
		return {};
	}
	// a package file away from its folder: a copy, or the file a diff gives
	if (packageFile.filename() != packageFileName) {
		m_readOnly = "a package file away from the folder of its package";
		return {};
	}
	if (false == m_packageFile.header.binary)
		readBytes(folder / standsForFileName, m_packageFile.header.stands_for);
	// a package of records keeps the directives it stands for as records too: no text of them to show
	if (false == HoldsRecords())
		m_nodes.emplace_back(NodeType::standsFor, 0, "stands for", 0);
	// the definitions its instance records name, not those of a package read before (world_source_prefab::Noted(), one for the process)
	world_source_prefab::Forget();
	if (auto const failure{world_source::ReadPackage(native(folder), m_package)}; false == failure.empty()) {
		m_problem = std::format("the package can't be read whole: {}", failure);
		m_readOnly = m_problem;
		return {};
	}
	if (auto const failure{readPieces()}; false == failure.empty()) {
		m_problem = std::format("the package can't be read whole: {}", failure);
		m_readOnly = m_problem;
		return {};
	}
	groupRegions(folder);
	if (m_packageFile.version >= static_cast<int>(world_source_binary::prefab_version) && false == HoldsRecords()) {
		if (auto const failure{readDefinitions()}; false == failure.empty()) {
			m_problem = std::format("the package can't be read whole: {}", failure);
			m_readOnly = m_problem;
			return {};
		}
	}
	auto const selectedName{selected.empty() ? std::string{} : std::format("{}/{}", PathText(selected.parent_path().filename()), PathText(selected.filename()))};
	for (std::size_t region = 0; region < m_regions.size(); ++region) {
		if (m_regions[region].name == selectedName) {
			m_firstNode = m_nodes.size();
			m_openedRegion = region;
		}
		addRunNodes(region);
	}
	// the encoding a run of ASCII takes edited: that of the package, Windows-1250 if any of its texts is of it or none is past ASCII
	auto const utf8Only{std::ranges::all_of(m_package.runs, [](world_source::run const &part) { return IsDataUtf8(part.text); }) && IsDataUtf8(m_package.stands_for)};
	auto const anyNonAscii{std::ranges::any_of(m_package.runs, [](world_source::run const &part) { return hasNonAscii(part.text); })};
	m_cp1250Default = false == utf8Only || false == anyNonAscii;
	// a package of an older version is written whole anyway, in the newest one
	if (Outdated())
		return {};
	if (auto reason{writtenOtherwise(folder, bytes)}; false == reason.empty())
		m_readOnly = std::move(reason);
	return {};
}

void Document::groupRegions(fs::path const &folder) {
	auto const binary{m_package.binary};
	std::map<std::pair<bool, std::uint64_t>, std::size_t> places;
	for (std::size_t index = 0; index < m_package.runs.size(); ++index) {
		auto const &part{m_package.runs[index]};
		auto const [place, added]{places.try_emplace({part.surroundings, part.region}, m_regions.size())};
		if (added) {
			auto const name{part.surroundings ? world_source::surroundings_file_name(part.region, binary) : world_source::region_file_name(part.region, binary)};
			m_regions.emplace_back(name, part.surroundings, part.region, std::vector<std::size_t>{}, std::nullopt);
			if (std::string head; binary && readBytes(folder / name, head))
				m_regions.back().binary = ReadBinaryHeader(head);
		}
		m_regions[place->second].runs.push_back(index);
	}
}

std::string Document::writtenOtherwise(fs::path const &folder, std::string const &bytes) {
	// the writer of this build writes the package file of the package as it is, so that a save changes only what was edited
	TemporaryFolder temporary;
	if (temporary.Path().empty())
		return "no temporary folder can be made, which the check that this build writes the package the same needs";
	std::error_code error;
	fs::copy_file(folder / packageFileName, temporary.Path() / packageFileName, error);
	if (false == m_package.binary && !error)
		fs::copy_file(folder / standsForFileName, temporary.Path() / standsForFileName, error);
	std::set<std::pair<bool, std::uint64_t>> const none;
	PiecedWrites const pieced{m_packageFile.version};
	m_package.newest = true;
	if (std::string written; error || false == world_source::write(native(temporary.Path()), m_package, nullptr, &none).empty() || false == readBytes(temporary.Path() / packageFileName, written)
	    || false == samePackageFile(bytes, written))
		return "the package file isn't as the writer of this build writes it, so a save would change more than the edit";
	return {};
}

void Document::addRunNodes(std::size_t const region) {
	auto const &entry{m_regions[region]};
	std::uint64_t size{0};
	for (auto const run : entry.runs)
		size += m_package.runs[run].text.size();
	m_nodes.emplace_back(NodeType::regionFile, 0, std::format("{}  ({} runs, {})", entry.name, entry.runs.size(), sizeText(size)), region);
	for (auto const run : entry.runs) {
		auto const &part{m_package.runs[run]};
		auto const layer{part.layer.empty() ? std::string{"(the scenario)"} : shown(part.layer)};
		m_nodes.emplace_back(NodeType::run, 1, std::format("run {}  {}  ({})", run, layer, sizeText(part.text.size())), run);
	}
}

std::string const &Document::originalRun(std::size_t const index) const {
	return m_kind == FileKind::region ? m_regionFile.runs[index].text : m_package.runs[index].text;
}

std::string const &Document::runText(std::size_t const index) const {
	if (auto const edit{m_runEdits.find(index)}; edit != m_runEdits.end())
		return edit->second;
	return originalRun(index);
}

std::string Document::NodeBytes(Node const &node) const {
	switch (node.type) {
	case NodeType::header:
		return Describe();
	case NodeType::standsFor:
		return m_packageFile.header.stands_for;
	case NodeType::regionFile: {
		if (m_kind == FileKind::region) {
			auto runs{m_regionFile.runs};
			for (std::size_t run = 0; run < runs.size(); ++run)
				runs[run].text = runText(run);
			return world_source::RegionFileText(runs);
		}
		std::vector<world_source::RegionRun> runs;
		for (auto const run : m_regions[node.index].runs)
			runs.emplace_back(run, m_package.runs[run].layer, runText(run));
		return world_source::RegionFileText(runs);
	}
	case NodeType::run:
		return runText(node.index);
	case NodeType::file:
		return m_fileEdit.value_or(m_bytes);
	}
	return {};
}

bool Document::isCp1250(std::string_view const bytes) const {
	if (false == IsDataUtf8(bytes))
		return true;
	// a text of ASCII is either; it takes the encoding of its package, Windows-1250 where nothing tells
	return false == hasNonAscii(bytes) && m_cp1250Default;
}

bool Document::NodeIsCp1250(Node const &node) const {
	return node.type != NodeType::header && isCp1250(NodeBytes(node));
}

std::string Document::NodeText(Node const &node) const {
	auto const bytes{NodeBytes(node)};
	return IsDataUtf8(bytes) ? bytes : Cp1250ToUtf8(bytes);
}

std::string Document::runReadOnly(std::size_t const index) const {
	auto const &text{originalRun(index)};
	if (text.find('\0') != std::string::npos)
		return "the text holds a NUL byte, which the text control can't";
	if (text.size() > editableSize)
		return std::format("the text is too large to edit here ({}): unpack the package, edit its text form and pack it", sizeText(text.size()));
	return {};
}

std::string Document::NodeReadOnly(Node const &node) const {
	using enum NodeType;
	if (node.type == header)
		return "what the package file says follows from the runs; edit the runs";
	if (node.type == standsFor)
		return "the text the package stands for is that of the scenario: a package is found by it";
	if (node.type == regionFile)
		return "a region file is its runs: edit a run";
	if (false == m_readOnly.empty())
		return m_readOnly;
	if (node.type == run)
		return runReadOnly(node.index);
	if (m_bytes.find('\0') != std::string::npos)
		return "the text holds a NUL byte, which the text control can't";
	if (m_bytes.size() > editableSize)
		return std::format("the text is too large to edit here ({})", sizeText(m_bytes.size()));
	return {};
}

bool Document::Edited(Node const &node) const {
	if (node.type == NodeType::run)
		return m_runEdits.contains(node.index);
	if (node.type == NodeType::regionFile && m_kind == FileKind::package)
		return std::ranges::any_of(m_regions[node.index].runs, [this](std::size_t const run) { return m_runEdits.contains(run); });
	return node.type == NodeType::file && m_fileEdit.has_value();
}

std::string Document::Edit(Node const &node, std::string_view const text) {
	if (auto const reason{NodeReadOnly(node)}; false == reason.empty())
		return reason;
	auto const &original{node.type == NodeType::run ? originalRun(node.index) : m_bytes};
	std::string bytes;
	if (auto const failure{editedBytes(original, text, bytes)}; false == failure.empty()) {
		// the edit isn't taken: the text counts as not saved, and isn't saved, until an edit of the node is taken or the edits are
		// dropped
		m_refusedEdits.insert_or_assign({node.type, node.index}, failure);
		return failure;
	}
	m_refusedEdits.erase({node.type, node.index});
	if (node.type == NodeType::run) {
		if (HoldsRecords()) {
			world_source_prefab::OnlyDefinitions const own{ownDefinitions()};
			setPieces(node.index, piecesOf(bytes, m_package.runs[node.index].layer));
		}
		else
			setRun(node.index, std::move(bytes));
		return {};
	}
	if (bytes == original)
		m_fileEdit.reset();
	else
		m_fileEdit = std::move(bytes);
	return {};
}

std::string Document::editedBytes(std::string_view const original, std::string_view const text, std::string &bytes) const {
	bytes.assign(text);
	if (isCp1250(original) && false == Utf8ToCp1250(text, bytes))
		return "the text is of Windows-1250, which has no character of the edit";
	if (m_kind == FileKind::railProfile) {
		std::vector<rail_profile::Point> points;
		return profilePoints(bytes, points);
	}
	if (m_kind != FileKind::scenarioIndex)
		return {};
	// the index is written from what it reads: a line it doesn't read (a comment, a key mistyped) would be gone without a word
	scenario_index::Index index;
	if (auto const failure{scenario_index::Parse(bytes, index)}; false == failure.empty())
		return std::format("the index wouldn't read back: {}", failure);
	if (scenario_index::Text(index) != bytes)
		return "the index is written from what it reads, and a line of the edit isn't read (a comment, a key mistyped)";
	return {};
}

void Document::Revert() {
	for (auto const &[file, definition] : m_repointed)
		world_source_prefab::Unnote(file, definition);
	m_repointed.clear();
	m_runEdits.clear();
	m_pieceEdits.clear();
	m_events.reset();
	m_records.reset();
	m_prefabs.reset();
	m_fileEdit.reset();
	m_refusedEdits.clear();
	m_originalTexts.reset();
}

std::string Document::checkRunEdits() const {
	for (auto const &[index, text] : m_runEdits) {
		if (world_source::HoldsRunMark(text))
			return std::format("the run {} would hold a line starting with //$x, the mark of the runs: read from the text form, it would start a run", index);
		if (m_package.runs[index].text.ends_with('\n') && false == text.ends_with('\n'))
			return std::format("the run {} has to end with a line end, so that the run after it starts on a line of its own", index);
	}
	return {};
}

int Document::FormatVersion() const {
	// of a package the oldest among its files: a region written before the records keeps its texts, whatever the package file says
	if (m_kind == FileKind::package) {
		auto version{m_packageFile.version};
		for (auto const &region : m_regions) {
			if (region.binary.has_value())
				version = std::min(version, static_cast<int>(region.binary->version));
		}
		return version;
	}
	return m_binary.has_value() ? static_cast<int>(m_binary->version) : 0;
}

int Document::LatestVersion() const {
	auto version{FormatVersion()};
	if (m_kind == FileKind::package) {
		version = std::max(version, m_packageFile.version);
		for (auto const &region : m_regions) {
			if (region.binary.has_value())
				version = std::max(version, static_cast<int>(region.binary->version));
		}
	}
	return version;
}

int Document::NewestVersion() const {
	auto const newest{[](std::uint32_t const type) { return static_cast<int>(world_source_binary::NewestVersion(type)); }};
	switch (m_kind) {
	case FileKind::package:
		return newest(world_source_binary::package_type);
	case FileKind::region:
		return newest(world_source_binary::region_type);
	default:
		// the others are only shown, or written in the first version which holds what they hold: no save raises them
		return FormatVersion();
	}
}

Document::Contents Document::Count() const {
	Contents contents;
	auto const count{[&contents](world_source_record::Piece const &piece) {
		if (piece.record.has_value())
			++contents.records;
		else if (piece.instance.has_value())
			++contents.instances;
		else if (GameReads(piece.text))
			++contents.texts;
		else if (piece.text.find_first_not_of(" \t\r\n") != std::string::npos)
			++contents.comments;
	}};
	if (HoldsRecords()) {
		for (std::size_t run = 0; run < m_package.runs.size(); ++run)
			std::ranges::for_each(runPieces(run), count);
		return contents;
	}
	contents.records = Records().Records().size();
	return contents;
}

std::string Document::StoredRegion(std::size_t const region, world_source::StoredRegion &result) const {
	std::string bytes;
	if (auto const file{m_kind == FileKind::region ? m_path : m_folder / fs::path{m_regions[region].name}}; false == readBytes(file, bytes))
		return std::format("\"{}\" can't be read", PathText(file));
	return world_source::ReadStoredRegion(bytes, result);
}

void Document::keepDefinition(world_source_record::Piece const &piece) {
	if (piece.instance.has_value())
		m_definitions.try_emplace(world_source_prefab::NotedName(piece.instance->file), piece.instance->definition);
}

std::string Document::readDefinitions() {
	for (std::size_t region = 0; region < m_regions.size(); ++region) {
		world_source::StoredRegion stored;
		if (auto const failure{StoredRegion(region, stored)}; false == failure.empty())
			return failure;
		for (auto const &run : stored.runs)
			std::ranges::for_each(run.pieces, [this](auto const &piece) { keepDefinition(piece.piece); });
	}
	return {};
}

void Document::takePieces(world_source::StoredRunPieces &run, std::vector<world_source_record::Piece> &pieces) {
	for (auto &piece : run.pieces) {
		keepDefinition(piece.piece);
		// a text which holds statements of types of records, of an earlier version or an older build: as the save writes it
		if (piece.piece.record.has_value() || piece.piece.instance.has_value() || false == GameReads(piece.piece.text)) {
			pieces.push_back(std::move(piece.piece));
			continue;
		}
		auto made{piecesOf(piece.piece.text, run.layer, &m_made)};
		std::ranges::move(made, std::back_inserter(pieces));
	}
}

std::string Document::readPieces() {
	if (m_kind != FileKind::package || false == HoldsRecords())
		return {};
	for (auto const &name : m_packageFile.regions) {
		std::string bytes;
		if (false == readBytes(m_folder / fs::path{name}, bytes))
			return std::format("\"{}\" can't be read", name);
		world_source::StoredRegion stored;
		if (auto const failure{world_source::ReadStoredRegion(bytes, stored)}; false == failure.empty())
			return failure;
		for (auto &run : stored.runs) {
			if (run.index >= m_package.runs.size())
				return std::format("the run {} is missing", run.index);
			takePieces(run, m_package.runs[run.index].pieces);
		}
	}
	for (std::size_t index = 0; index < m_package.runs.size(); ++index) {
		auto &run{m_package.runs[index]};
		auto text{world_source_record::Text(run.pieces)};
		if (text != run.text)
			m_storedTexts[index] = std::exchange(run.text, std::move(text));
	}
	return {};
}

std::vector<world_source_record::Piece> Document::piecesOf(std::string_view const text, std::string_view const layer, SaveNotes *const notes) {
	static_cast<void>(world_source_record::TakeCensus());
	PiecedWrites const pieced{recordWrites};
	auto pieces{world_source_record::Pieces(text, layer)};
	if (notes != nullptr)
		takeNotes(*notes);
	return pieces;
}

void Document::takeNotes(SaveNotes &notes) {
	for (auto &note : world_source_record::TakeCensus().notes) {
		if (note.find("which the game reads to no effect") != std::string::npos)
			notes.passed.push_back(std::move(note));
		else if (note.find("which the game reads as") != std::string::npos)
			notes.readOtherwise.push_back(std::move(note));
		else
			notes.texts.push_back(std::move(note));
	}
}

std::string Document::SaveNewest() {
	if (Dirty() || false == Outdated())
		return Save();
	return saveChanges();
}

std::string Document::Save() {
	if (false == m_refusedEdits.empty()) {
		auto const &[node, reason]{*m_refusedEdits.begin()};
		auto const what{node.first == NodeType::run ? std::format("an edit of the run {}", node.second) : std::string{"an edit"}};
		return std::format("{} isn't taken ({}): change it or drop it first", what, reason);
	}
	return Dirty() ? saveChanges() : std::string{};
}

std::string Document::saveChanges() {
	if (false == m_readOnly.empty())
		return m_readOnly;
	// no statement goes into a file of the binary form as text
	if (auto const texts{NewTexts()}; false == texts.empty())
		return std::format("{} entries are to be put right first, as they can't be saved as objects: {}", texts.size(), texts.front());
	if (auto const failure{changedOnDisk()}; false == failure.empty())
		return failure;
	// the notes of the objects a package of an earlier version is made into: those of its opening, or of this write
	static_cast<void>(world_source_record::TakeCensus());
	auto const made{m_made};
	std::string failure;
	try {
		failure = saveFile();
	}
	catch (std::exception const &error) {
		failure = error.what();
	}
	if (false == failure.empty()) {
		m_made = made;
		return failure;
	}
	auto notes{std::move(m_made)};
	// read anew, as the game reads it now; the backups of this session stay the first ones
	Document saved;
	if (auto const reopened{saved.Open(m_path)}; false == reopened.empty()) {
		Revert();
		m_readOnly = std::format("saved, but it can't be read again: {}", reopened);
		return {};
	}
	saved.m_backedUp = std::move(m_backedUp);
	saved.m_stored = std::move(m_stored);
	saved.m_templateName = std::move(m_templateName);
	*this = std::move(saved);
	m_notes = std::move(notes);
	return {};
}

void Document::noteRepointed() const {
	for (auto const &[file, definition] : m_repointed)
		world_source_prefab::Note(file, definition);
}

void Document::noteNested() const {
	world_source_prefab::Forget();
	for (auto const &nested : m_nested)
		world_source_prefab::Note(nested.file, nested.definition);
}

std::map<std::string, std::uint64_t, std::less<>> Document::ownDefinitions() const {
	auto definitions{m_definitions};
	for (auto const &[file, definition] : m_repointed)
		definitions.try_emplace(world_source_prefab::NotedName(file), definition);
	return definitions;
}

std::string Document::StoreDefinition(world_source_prefab_records::Body const &body, std::uint64_t &name) const {
	world_source_prefab::OnlyDefinitions const own{ownDefinitions()};
	return package_tool::StoreDefinition(SceneryFolder(), body, name);
}

std::string Document::changedOnDisk() const {
	auto constexpr changed{"the file changed on the disk since it was opened (another program wrote it): open it again, the edits aren't saved"};
	if (m_kind != FileKind::package)
		return bytesIfThere(m_path) == m_fileBytes ? std::string{} : std::string{changed};
	world_source::package current;
	// read right before the save, which names the definitions noted by this read
	world_source_prefab::Forget();
	if (auto const failure{world_source::ReadPackage(native(m_folder), current)}; false == failure.empty())
		return std::format("the package can't be read again before the save: {}", failure);
	noteRepointed();
	// what the pieces read are made of, not the text they give
	for (auto const &[index, text] : m_storedTexts) {
		if (index < current.runs.size() && current.runs[index].text == text)
			current.runs[index].text = m_package.runs[index].text;
	}
	return samePackage(current, m_package) && current.key == m_package.key ? std::string{} : std::string{changed};
}

fs::path Document::fileBackup() const {
	return Outdated() ? FreePath(m_path, std::format("{}.bak", versionTag(FormatVersion()))) : withBak(m_path);
}

std::string Document::UnsavedText() const {
	std::string text;
	for (auto const &[run, bytes] : m_runEdits)
		text += std::format("// {}\n{}\n", RunLabel(run), IsDataUtf8(bytes) ? bytes : Cp1250ToUtf8(bytes));
	if (m_fileEdit.has_value())
		text += IsDataUtf8(*m_fileEdit) ? *m_fileEdit : Cp1250ToUtf8(*m_fileEdit);
	return text;
}

std::string Document::backUpOnce(fs::path const &file, fs::path const &backup, std::optional<std::string> const &bytes) {
	if (m_backedUp.contains(file) || false == bytes.has_value())
		return {};
	std::error_code error;
	fs::create_directories(backup.parent_path(), error);
	if (error || false == WriteFileWhole(backup, *bytes))
		return std::format("the backup \"{}\" can't be written", PathText(backup));
	m_backedUp.insert(file);
	return {};
}

std::string Document::saveFile() {
	using enum FileKind;
	switch (m_kind) {
	case package:
		return savePackage();
	case stored:
		return saveStored();
	case scenarioIndex:
		return saveIndex();
	case railProfile:
		return saveRailProfile();
	case prefab:
		return saveDefinition();
	default:
		return "this file isn't written by this tool";
	}
}

std::vector<std::pair<fs::path, std::optional<std::string>>> Document::replacedFiles(bool const whole, std::set<std::pair<bool, std::uint64_t>> const &regions) const {
	std::vector<std::pair<fs::path, std::optional<std::string>>> replaced{{m_folder / packageFileName, bytesIfThere(m_folder / packageFileName)}};
	if (whole && fs::exists(m_folder / standsForFileName))
		replaced.emplace_back(m_folder / standsForFileName, bytesIfThere(m_folder / standsForFileName));
	for (auto const &entry : m_regions) {
		auto const older{false == entry.binary.has_value() || entry.binary->version < world_source_binary::NewestVersion(world_source_binary::region_type)};
		if (older || whole || regions.contains({entry.surroundings, entry.region}))
			replaced.emplace_back(m_folder / fs::path{entry.name}, bytesIfThere(m_folder / fs::path{entry.name}));
	}
	return replaced;
}

std::string Document::savePackage() {
	if (auto const failure{checkRunEdits()}; false == failure.empty())
		return failure;
	auto edited{m_package};
	std::set<std::pair<bool, std::uint64_t>> regions;
	for (auto const &[index, text] : m_runEdits) {
		edited.runs[index].text = text;
		if (HoldsRecords())
			edited.runs[index].pieces = runPieces(index);
		regions.emplace(edited.runs[index].surroundings, edited.runs[index].region);
	}
	// always the newest version, and one of an older version whole (world_source::package::newest)
	edited.binary = true;
	edited.newest = true;
	auto const whole{Outdated()};
	// as the editor's patch of a package (world/worldsourcepatch.h): a package with no key isn't taken over by the next split, which
	// would take its run of statements for the one it was made of
	edited.key = 0;
	// the bytes of the files the write replaces, takes away or makes, to put back if it fails; the first of them in this session kept
	// beside the folder
	auto replaced{replacedFiles(whole, regions)};
	// a package of an older version goes into a folder of its own, which no later save writes over: older builds read that one alone
	auto backups{m_folder};
	if (whole)
		backups = FreePath(m_folder, std::format("{}{}", versionTag(FormatVersion()), backupSuffix));
	else
		backups += backupSuffix;
	for (auto const &[file, bytes] : replaced) {
		// the files of the package are there: one which can't be read now couldn't be put back
		if (false == bytes.has_value())
			return std::format("\"{}\" can't be read for its backup: nothing is written", PathText(file));
		if (auto const failure{backUpOnce(file, withBak(backups / file.lexically_relative(m_folder)), bytes)}; false == failure.empty())
			return failure;
	}
	// the files of the binary form a package of texts hasn't yet go away again if the write fails
	for (auto const &entry : m_regions) {
		auto const name{entry.surroundings ? world_source::surroundings_file_name(entry.region, true) : world_source::region_file_name(entry.region, true)};
		if (name != entry.name)
			replaced.emplace_back(m_folder / fs::path{name}, std::nullopt);
	}
	world_source::write_counts counts;
	PiecedWrites const pieced{recordWrites};
	if (auto const failure{world_source::write(native(m_folder), edited, &counts, whole ? nullptr : &regions)}; false == failure.empty())
		return restoredAfter(std::format("the package couldn't be written: {}", failure), replaced);
	takeNotes(m_made);
	// the key of its run kept apart (world_source::KeyFile()) goes too, as the key of the package file
	if (auto const key{keyFileOf(m_folder)}; false == key.empty()) {
		std::error_code error;
		fs::remove(key, error);
	}
	return {};
}

std::string Document::restoredAfter(std::string const &failure, std::vector<std::pair<fs::path, std::optional<std::string>>> const &replaced) const {
	// the package file last, over the files of its regions as they were
	std::string unrestored;
	for (auto file{replaced.rbegin()}; file != replaced.rend(); ++file) {
		if (auto const problem{putBack(file->first, file->second)}; false == problem.empty())
			unrestored += std::format("; {}", problem);
	}
	if (unrestored.empty())
		return std::format("{}; the files are as they were before the save", failure);
	return std::format("{}; the files can't all be put back{} (the first copies of this session are beside the file)", failure, unrestored);
}

int Document::storedWrites() const {
	return m_storedVersion >= world_source_binary::prefab_record_version ? static_cast<int>(m_storedVersion) : 0;
}

void Document::noteStored() const {
	if (storedWrites() == 0)
		return;
	world_source_prefab::Forget();
	std::string name;
	std::string bytes;
	static_cast<void>(world_source::UnpackStoredFile(m_fileBytes, name, bytes));
}

std::string Document::storedNotWritten() const {
	// a template of version 8 which includes another: its body is made with the definition of that one, which only a record read names
	if (m_storedVersion >= world_source_binary::prefab_record_version && m_bytes.find("(p") != std::string::npos) {
		world_source_prefab::Definition definition;
		if (auto const failure{world_source_prefab::MakeDefinition(world_source::LfLineEnds(m_bytes), &notedDefinition, definition)}; false == failure.empty())
			return std::format("the stored file is a template whose definition can't be made without those of the templates it includes, which "
			                   "no record read names ({}), so a save couldn't write it as the compile did",
			                   failure);
	}
	return "the stored file isn't as the writer of this build writes it, so a save would change more than the edit";
}

std::string Document::saveStored() {
	if (auto const failure{backUpOnce(m_path, fileBackup(), m_fileBytes)}; false == failure.empty())
		return failure;
	// the statements as records whatever version the file was of; a template as it was, with its parameters as text
	auto const statements{HoldsStatements(m_storedName) && false == world_source_record::Lowered(m_storedName).ends_with(".inc")};
	auto const records{statements ? world_source::StoredRecords::newest : m_storedRecords};
	world_source::write_counts counts;
	noteStored();
	PiecedWrites const pieced{storedWrites()};
	if (auto const failure{world_source::StoreFile(native(m_path), m_storedName, *m_fileEdit, counts, records)}; false == failure.empty())
		return restoredAfter(failure, {{m_path, m_fileBytes}});
	return {};
}

std::string Document::saveDefinition() {
	// a definition is named by its bytes: the edit is another one, and this one stays for what uses it
	world_source_prefab_records::Body body;
	noteNested();
	if (auto const failure{BodyOfText(*m_fileEdit, m_declared, body)}; false == failure.empty())
		return std::format("no definition can be made of it: {}", failure);
	auto const file{TemplateName()};
	std::uint64_t name{0};
	if (auto failure{package_tool::StoreDefinition(SceneryFolder(), body, name)}; false == failure.empty())
		return failure;
	// it goes by the name of the one before until something uses it by its own (NameTemplate()); so what uses the one before is asked
	// about after each save until then
	std::uint64_t opened{0};
	auto const stem{PathText(m_path.stem())};
	std::from_chars(stem.data(), stem.data() + stem.size(), opened, 16);
	m_stored = StoredTemplate{file, name, m_stored.has_value() ? m_stored->before : opened};
	m_templateName = file;
	m_path = m_path.parent_path() / std::format("{:016x}.eu07", name);
	return {};
}

namespace {

// the instances of the package which are of the template
std::vector<std::size_t> instancesOf(Document const &document, std::string_view const file) {
	std::vector<std::size_t> uses;
	auto const wanted{world_source_record::Lowered(file)};
	auto const &instances{document.Prefabs().Instances()};
	for (std::size_t instance = 0; instance < instances.size(); ++instance) {
		if (world_source_record::Lowered(instances[instance].file) == wanted)
			uses.push_back(instance);
	}
	return uses;
}

} // namespace

RepointedUses RepointUses(std::string_view const file, std::string_view const name, std::uint64_t const definition, std::vector<fs::path> const &packages) {
	RepointedUses result;
	for (auto const &folder : packages) {
		Document document;
		auto failure{document.Open(folder / "package.eu07")};
		std::vector<std::size_t> uses;
		if (failure.empty()) {
			uses = instancesOf(document, file);
			failure = document.RepointInstances(uses, definition, name);
		}
		if (failure.empty())
			failure = document.Save();
		if (false == failure.empty()) {
			result.failures.push_back(std::format("{}: {}", PathText(folder.filename()), failure));
			result.failed.push_back(folder);
			continue;
		}
		result.notes.Add(document.Notes());
		result.instances += uses.size();
		++result.packages;
	}
	return result;
}

namespace {

// the words of the statement with one space between them, as a statement moved or laid out anew is still the same
std::string wordsOf(Script const &script, ScriptPart const &part) {
	std::string words;
	for (std::size_t word = 0; word < part.words.size(); ++word)
		words += std::format("{}{}", word == 0 ? "" : " ", script.Word(part, word));
	return words;
}

// what a file has records of: a map of everything; a stored file has none of an include, which stays a text there, and a stored
// template of a version before 8 none of a statement with a parameter
enum class RecordsOf { map, storedFile, storedTemplate };

bool staysText(Script const &script, ScriptPart const &part, RecordsOf const records) {
	if (records == RecordsOf::map || part.shape != ScriptShape::whole)
		return false;
	if (world_source_record::Lowered(script.Word(part, 0)) == "include")
		return true;
	return records == RecordsOf::storedTemplate && std::string_view{script.Text()}.substr(part.begin, part.end - part.begin).find("(p") != std::string_view::npos;
}

// the statements which are text among the pieces though there are records of such, sorted
std::vector<std::string> textsOf(std::vector<world_source_record::Piece> const &pieces, RecordsOf const records) {
	std::vector<std::string> texts;
	for (auto const &piece : pieces) {
		if (piece.record.has_value() || piece.instance.has_value() || false == GameReads(piece.text))
			continue;
		Script script;
		script.SetText(piece.text);
		for (auto const &part : script.Parts()) {
			if (false == part.words.empty() && false == staysText(script, part, records))
				texts.push_back(wordsOf(script, part));
		}
	}
	std::ranges::sort(texts);
	return texts;
}

bool isTemplate(std::string_view const name) {
	return world_source_record::Lowered(name).ends_with(".inc");
}

RecordsOf recordsOf(std::string_view const storedName) {
	return isTemplate(storedName) ? RecordsOf::storedTemplate : RecordsOf::storedFile;
}

std::vector<world_source_record::Piece> storedPieces(std::string const &bytes, std::string const &name) {
	auto text{bytes};
	std::erase(text, '\r');
	auto pieces{world_source_record::RecordPieces(text, name, world_source_record::TextEnd::file)};
	static_cast<void>(world_source_record::TakeCensus());
	return pieces;
}

// the statements which stay text in a stored file: those of its pieces, and the words which begin none (a keyword mistyped), which the
// pieces have as a comment (world_source_record::RecordPieces()) and the game would read no more. of a template of version 8 (Slots) those
// of the body of its definition, whose records have the parameters too
std::vector<std::string> storedTexts(std::string const &bytes, std::string const &name, bool const slots) {
	std::vector<std::string> texts;
	if (world_source_prefab::Definition definition; slots && isTemplate(name) && world_source_prefab::MakeDefinition(world_source::LfLineEnds(bytes), &notedDefinition, definition).empty()) {
		texts = textsOf(world_source_prefab_records::MakeBody(definition).pieces, RecordsOf::storedFile);
		static_cast<void>(world_source_record::TakeCensus());
	}
	else
		texts = textsOf(storedPieces(bytes, name), recordsOf(name));
	Script script;
	script.SetText(bytes);
	for (auto const &part : script.Parts()) {
		if (part.shape == ScriptShape::loose && false == part.words.empty())
			texts.push_back(wordsOf(script, part));
	}
	std::ranges::sort(texts);
	// a piece may have such words as text too
	auto const twice{std::ranges::unique(texts)};
	texts.erase(twice.begin(), twice.end());
	return texts;
}

} // namespace

std::vector<std::string> NewTextsOf(std::vector<world_source_record::Piece> const &before, std::vector<world_source_record::Piece> const &now) {
	std::vector<std::string> added;
	std::ranges::set_difference(textsOf(now, RecordsOf::map), textsOf(before, RecordsOf::map), std::back_inserter(added));
	return added;
}

std::vector<std::string> const &Document::originalTexts() const {
	if (m_originalTexts.has_value())
		return *m_originalTexts;
	std::vector<std::string> texts;
	if (m_kind == FileKind::stored) {
		noteStored();
		texts = storedTexts(m_bytes, m_storedName, storedWrites() != 0);
	}
	else if (m_kind == FileKind::prefab)
		texts = textsOf(m_definitionPieces, RecordsOf::map);
	else if (m_kind == FileKind::package) {
		// of a package of texts those of the runs edited alone: the others would all have to be read for them
		for (std::size_t index = 0; index < m_package.runs.size(); ++index) {
			auto const &run{m_package.runs[index]};
			if (run.pieces.empty() && false == m_runEdits.contains(index))
				continue;
			std::ranges::move(textsOf(run.pieces.empty() ? piecesOf(run.text, run.layer) : run.pieces, RecordsOf::map), std::back_inserter(texts));
		}
		std::ranges::sort(texts);
	}
	return m_originalTexts.emplace(std::move(texts));
}

bool Document::WasText(std::string_view const statement) const {
	Script script;
	script.SetText(std::string{statement});
	return false == script.Parts().empty() && std::ranges::binary_search(originalTexts(), wordsOf(script, script.Parts().front()));
}

std::vector<std::string> Document::NewTexts() const {
	std::vector<std::string> texts;
	if (m_kind == FileKind::stored && m_fileEdit.has_value() && HoldsStatements(m_storedName)) {
		noteStored();
		texts = storedTexts(*m_fileEdit, m_storedName, storedWrites() != 0);
	}
	else if (m_kind == FileKind::package) {
		for (auto const &[index, text] : m_runEdits)
			std::ranges::move(textsOf(HoldsRecords() ? runPieces(index) : piecesOf(text, m_package.runs[index].layer), RecordsOf::map), std::back_inserter(texts));
		std::ranges::sort(texts);
	}
	else if (m_kind == FileKind::prefab && m_fileEdit.has_value()) {
		noteNested();
		if (world_source_prefab_records::Body body; BodyOfText(*m_fileEdit, m_declared, body).empty())
			texts = textsOf(body.pieces, RecordsOf::map);
	}
	std::vector<std::string> added;
	std::ranges::set_difference(texts, originalTexts(), std::back_inserter(added));
	return added;
}

std::string ConversionRefusal(fs::path const &file) {
	auto const extension{world_source_record::Lowered(PathText(file.extension()))};
	if (extension == ".scn")
		return "A scenario is converted by the game, with all of its scenery.";
	if (extension == ".inc")
		return "A template is converted by the game, with the scenery which uses it.";
	return extension == ".ctr" || extension == ".scm" ? std::string{} : std::string{"Only the files of a scenery can be converted."};
}

fs::path StoredFileOf(fs::path const &file) {
	for (auto folder{file.parent_path()}; folder.has_relative_path() && folder != folder.parent_path(); folder = folder.parent_path()) {
		if (world_source_record::Lowered(PathText(folder.filename())) != "scenery")
			continue;
		auto stored{folder / "source" / "files" / file.lexically_relative(folder)};
		stored += ".eu07";
		return stored;
	}
	return {};
}

std::string ConvertTextFile(fs::path const &file, fs::path &stored) {
	if (auto refusal{ConversionRefusal(file)}; false == refusal.empty())
		return refusal;
	stored = StoredFileOf(file);
	if (stored.empty())
		return "The file isn't in a folder of sceneries (scenery), where its converted file would go.";
	std::string bytes;
	if (false == readBytes(file, bytes))
		return std::format("\"{}\" can't be read", PathText(file));
	if (auto const before{bytesIfThere(stored)}; before.has_value()) {
		// a copy of its own for each one replaced: <file>.bak, .bak2, ...
		auto backup{withBak(stored)};
		auto number{2};
		while (bytesIfThere(backup).has_value()) {
			backup = withBak(stored);
			backup += std::to_string(number);
			++number;
		}
		if (false == WriteFileWhole(backup, *before))
			return std::format("\"{}\" can't be written", PathText(backup));
	}
	// the name the scenarios include it by
	auto name{PathText(stored.lexically_relative(stored.parent_path()))};
	for (auto folder{stored.parent_path()}; folder.filename() != "files"; folder = folder.parent_path())
		name = PathText(folder.filename()) + "/" + name;
	name.resize(name.size() - std::string_view{".eu07"}.size());
	world_source::write_counts counts;
	return world_source::StoreFile(native(stored), name, bytes, counts, world_source::StoredRecords::newest);
}

std::vector<std::size_t> Document::RegionRuns(std::size_t const region) const {
	if (m_kind != FileKind::region)
		return m_regions[region].runs;
	std::vector<std::size_t> runs;
	for (auto const &node : m_nodes) {
		if (node.type == NodeType::run)
			runs.push_back(node.index);
	}
	return runs;
}

std::string Document::RegionReadOnly(std::size_t const region) const {
	for (auto const run : RegionRuns(region)) {
		if (auto reason{runReadOnly(run)}; false == reason.empty())
			return reason;
	}
	return {};
}

std::vector<ScriptRun> Document::RegionScript(std::size_t const region) const {
	std::vector<ScriptRun> runs;
	auto const all{RegionRuns(region)};
	for (auto const &node : m_nodes) {
		if (node.type != NodeType::run || std::ranges::find(all, node.index) == all.end())
			continue;
		auto text{NodeText(node)};
		std::erase(text, '\r');
		auto const layer{m_kind == FileKind::region ? m_regionFile.runs[node.index].layer : m_package.runs[node.index].layer};
		// the layer goes by the name of the map file it was read from, without its extension
		auto file{layer.substr(layer.find_last_of('/') + 1)};
		file.resize(std::min(file.rfind('.'), file.size()));
		runs.emplace_back(layer.empty() ? std::format("the scenario, part {}", node.index) : std::format("from the layer {}, part {}", shown(file), node.index), std::move(text));
	}
	return runs;
}

std::string Document::EditRegionScript(std::size_t const region, std::vector<std::string> const &texts) {
	auto const all{RegionRuns(region)};
	if (texts.size() != all.size())
		return "a heading of a part of the map is missing";
	std::size_t run{0};
	for (auto const &node : m_nodes) {
		if (node.type != NodeType::run || std::ranges::find(all, node.index) == all.end())
			continue;
		auto const &text{texts[run++]};
		auto const now{NodeText(node)};
		auto shown{now};
		std::erase(shown, '\r');
		if (shown == text) {
			// what was refused of it before is taken back
			m_refusedEdits.erase({node.type, node.index});
			continue;
		}
		if (auto failure{Edit(node, WithLineEndsOf(now, text))}; false == failure.empty())
			return failure;
	}
	return {};
}

std::size_t Document::shownLength(std::size_t const run, std::size_t const place) const {
	std::string_view const text{runText(run)};
	auto ahead{std::string{text.substr(0, place)}};
	if (false == IsDataUtf8(text))
		ahead = Cp1250ToUtf8(ahead);
	return ahead.size() - static_cast<std::size_t>(std::ranges::count(ahead, '\r'));
}

std::size_t Document::ScriptPlace(std::size_t const record) const {
	auto const &entry{Records().Records()[record]};
	return shownLength(entry.source, entry.end - std::min<std::size_t>(entry.end, 1));
}

std::optional<std::size_t> Document::RecordAt(std::size_t const run, std::size_t const place) const {
	auto const &records{Records().Records()};
	auto const ofRun{std::ranges::equal_range(records, run, {}, &RecordEntry::source)};
	// the first one which ends past the place
	auto const found{std::ranges::partition_point(ofRun, [this, run, place](RecordEntry const &entry) { return shownLength(run, entry.end) <= place; })};
	if (found == ofRun.end() || shownLength(run, found->begin) > place)
		return std::nullopt;
	return static_cast<std::size_t>(std::to_address(found) - records.data());
}

fs::path Document::SceneryFolderOfScript() const {
	return SceneryFolderOfFile(m_kind == FileKind::package ? m_folder / "package.eu07" : m_path);
}

std::string Document::SceneryFile() const {
	using enum FileKind;
	auto const folder{SceneryFolderOfScript()};
	if (folder.empty())
		return {};
	if (m_kind == stored)
		return m_storedName;
	if (m_kind == text)
		return PathText(m_path.lexically_relative(folder));
	if (m_kind != package)
		return {};
	// as the game names it, from its own folder
	auto file{m_package.file};
	std::ranges::replace(file, '\\', '/');
	auto const root{file.find('/')};
	std::string_view const name{file};
	return world_source_record::Lowered(name.substr(0, root)) == "scenery" ? shown(name.substr(root + 1)) : shown(name);
}

TemplateNames Document::TakenTemplateNames() const {
	auto names{ReadTemplateNames(SceneryFolder())};
	for (auto const &[file, definition] : m_repointed)
		names[world_source_record::Lowered(file)].push_back(definition);
	return names;
}

namespace {

// the name a definition of the store has for the one it includes; none where the file isn't a definition
std::optional<std::string> nameInDefinition(std::string const &bytes, fs::path const &file, std::uint64_t const name, bool &isDefinition) {
	std::uint64_t other{0};
	auto const stem{PathText(file.stem())};
	world_source_prefab::Definition definition;
	isDefinition = std::from_chars(stem.data(), stem.data() + stem.size(), other, 16).ec == std::errc{} && world_source_prefab::Unpack(bytes, other, definition).empty();
	if (false == isDefinition)
		return std::nullopt;
	auto const nested{std::ranges::find(definition.nested, name, &world_source_prefab::Nested::definition)};
	return nested != definition.nested.end() ? std::optional{shown(nested->file)} : std::nullopt;
}

// the name the text of a stored file or a scenario includes the template by
std::optional<std::string> nameInText(fs::path const &file, fs::path const &sceneries, std::uint64_t const name) {
	std::string text;
	if (false == world_source::ReadStoredFile(native(file), text))
		return std::nullopt;
	EventSource const source{.text = text};
	for (auto const &instance : ScanInstances({source})) {
		if (FindTemplate(sceneries, instance.file).name == name)
			return shown(instance.file);
	}
	return std::nullopt;
}

// the name an instance of a region has the template by
std::optional<std::string> nameInRegion(world_source::StoredRegion const &region, std::uint64_t const name) {
	for (auto const &run : region.runs) {
		for (auto const &piece : run.pieces) {
			if (piece.piece.instance.has_value() && piece.piece.instance->definition == name)
				return shown(piece.piece.instance->file);
		}
	}
	return std::nullopt;
}

// the name a file of the sceneries has for the template, whose definition is in the store
std::optional<std::string> nameInFile(std::string const &bytes, fs::path const &file, fs::path const &store, std::uint64_t const name) {
	// a definition names those its text includes
	if (file.parent_path() == store) {
		auto isDefinition{false};
		if (auto found{nameInDefinition(bytes, file, name, isDefinition)}; isDefinition)
			return found;
	}
	if (world_source::StoredRegion region; world_source::ReadStoredRegion(bytes, region).empty())
		return nameInRegion(region, name);
	return nameInText(file, store.parent_path().parent_path(), name);
}
// the same of an entry of their folder; none for a folder and for a file which has no names of templates
std::optional<std::string> nameInEntry(fs::directory_entry const &entry, fs::path const &store, std::uint64_t const name) {
	auto const &file{entry.path()};
	// the region of the number 0 has the name of the file of a package too, in the folder logic/
	auto const isPackageFile{file.filename() == "package.eu07" && file.parent_path().filename() != "logic"};
	std::error_code error;
	std::string bytes;
	if (isPackageFile || false == entry.is_regular_file(error) || file.extension() != ".eu07" || false == readBytes(file, bytes))
		return std::nullopt;
	return nameInFile(bytes, file, store, name);
}

} // namespace

std::string Document::TemplateName() const {
	if (false == m_templateName.empty())
		return m_templateName;
	std::uint64_t name{0};
	if (auto const stem{PathText(m_path.stem())}; m_kind != FileKind::prefab || std::from_chars(stem.data(), stem.data() + stem.size(), name, 16).ec != std::errc{})
		return {};
	// the store is <sceneries>/source/prefabs/, the packages are beside it
	std::error_code error;
	fs::recursive_directory_iterator entry{m_path.parent_path().parent_path(), fs::directory_options::skip_permission_denied, error};
	while (false == static_cast<bool>(error) && entry != fs::recursive_directory_iterator{}) {
		if (auto const found{nameInEntry(*entry, m_path.parent_path(), name)}; found.has_value())
			return *found;
		entry.increment(error);
	}
	return {};
}

bool Document::HoldsScript() const {
	using enum FileKind;
	return m_problem.empty() && (m_kind == prefab || (m_kind == text && HoldsStatements(PathText(m_path.filename()))) || (m_kind == stored && HoldsStatements(m_storedName)));
}

std::string Document::ScriptText() const {
	auto text{NodeText(m_nodes.back())};
	std::erase(text, '\r');
	return text;
}

std::string Document::EditScript(std::string_view const text) {
	auto const original{IsDataUtf8(m_bytes) ? m_bytes : Cp1250ToUtf8(m_bytes)};
	return Edit(m_nodes.back(), WithLineEndsOf(original, text));
}

std::string Document::saveIndex() {
	scenario_index::Index index;
	if (auto const failure{scenario_index::Parse(*m_fileEdit, index)}; false == failure.empty())
		return std::format("the index wouldn't read back: {}", failure);
	if (auto const failure{backUpOnce(m_path, fileBackup(), m_fileBytes)}; false == failure.empty())
		return failure;
	if (auto const failure{scenario_index::Write(m_path, index)}; false == failure.empty())
		return restoredAfter(failure, {{m_path, m_fileBytes}});
	return {};
}

std::string Document::saveRailProfile() {
	std::vector<rail_profile::Point> points;
	if (auto const failure{profilePoints(*m_fileEdit, points)}; false == failure.empty())
		return failure;
	if (auto const failure{backUpOnce(m_path, fileBackup(), m_fileBytes)}; false == failure.empty())
		return failure;
	world_source::write_counts counts;
	if (auto const failure{world_source::StorePacked(native(m_path), rail_profile::Pack(points), counts)}; false == failure.empty())
		return restoredAfter(failure, {{m_path, m_fileBytes}});
	return {};
}

bool Document::MapFilesThere() const {
	auto const game{gameFolderOf(m_folder)};
	std::error_code error;
	return m_kind == FileKind::package && false == game.empty()
	       && std::ranges::any_of(m_package.files, [&game, &error](std::string const &file) {
		       auto const path{world_source_paths::In(game, file)};
		       return path.has_value() && fs::exists(*path, error);
	       });
}

void Document::openStoredScenario(std::string const &bytes) {
	m_kind = FileKind::stored;
	m_fileBytes = bytes;
	m_readOnly = "a stored scenario is made by the store of the scenario, its runs named by their packages: shown as the game puts its text together";
	m_nodes.emplace_back(NodeType::header, 0, PathText(m_path.filename()), 0);
	std::string fields;
	if (auto const failure{world_source_binary::Unpack(bytes, world_source_binary::scenario_type, fields)}; false == failure.empty()) {
		m_problem = std::format("the stored scenario can't be read: {}", failure);
		return;
	}
	world_source_binary::FieldReader reader{fields};
	m_storedName.assign(reader.Text());
	// as the parser reads it (cParser::ReadStoredFiles()): the runs put back from the packages of the folder of the sceneries
	if (false == world_source::ReadStoredFile(native(m_path), m_bytes)) {
		m_problem = "the stored scenario can't be put together from the packages of its folder of sceneries (the log says why)";
		return;
	}
	m_nodes.emplace_back(NodeType::file, 1, shown(m_storedName), 0);
	m_firstNode = 1;
}

std::string Document::describePackage() const {
	auto const &header{m_packageFile.header};
	std::string text{std::format("form: {} (version {})\nbody: plane\nsource: {:016x}\nruns: {}\nrotation: {} {} {}\n", header.binary ? "binary" : "text", m_packageFile.version,
	                             header.source, m_packageFile.runs, header.rotation[0], header.rotation[1], header.rotation[2])};
	if (header.origin.has_value())
		text += std::format("origin: {} {} {}\n", (*header.origin)[0], (*header.origin)[1], (*header.origin)[2]);
	if (header.scale.has_value())
		text += std::format("scale: {} {} {}\n", (*header.scale)[0], (*header.scale)[1], (*header.scale)[2]);
	text += header.key == 0 ? std::string{"key: none (a split makes the package anew)\n"} : std::format("key: {:016x}\n", header.key);
	text += std::format("stands for: {} bytes, {} lines\nfiles: {}\n", header.stands_for.size(), lineCount(header.stands_for), header.files.size());
	for (std::size_t file = 0; file < header.files.size(); ++file) {
		text += std::format("  {}", shown(header.files[file]));
		if (file < header.stamps.size())
			text += std::format("  (size {}, time {:x}, hash {:016x})", header.stamps[file].size, header.stamps[file].time, header.stamps[file].content);
		text += '\n';
	}
	text += std::format("layers: {}\n", header.layers.size());
	for (auto const &layer : header.layers)
		text += std::format("  {}\n", shown(layer));
	text += std::format("regions: {}\n", m_packageFile.regions.size());
	for (auto const &region : m_packageFile.regions)
		text += std::format("  {}\n", region);
	return text;
}

std::string Document::describeOpenedRegion() const {
	auto const &entry{m_regions[*m_openedRegion]};
	auto text{std::format("file: {}\n", PathText(m_folder / fs::path{entry.name}))};
	if (entry.binary.has_value())
		text += headerText(*entry.binary);
	text += std::format("kind: region file of the package {}\nlayer: {}\nregion: {:016x}\nruns: {}\n", PathText(m_path), entry.surroundings ? "surroundings" : "logic", entry.region,
	    entry.runs.size());
	for (auto const run : entry.runs)
		text += std::format("  run {}  {}  {} bytes\n", run, shown(m_package.runs[run].layer), m_package.runs[run].text.size());
	if (false == m_readOnly.empty())
		text += std::format("read only: {}\n", m_readOnly);
	return text;
}

std::string Document::Describe() const {
	if (m_kind == FileKind::package && m_openedRegion.has_value())
		return describeOpenedRegion();
	std::string text{std::format("file: {}\n", PathText(m_path))};
	if (m_binary.has_value())
		text += headerText(*m_binary);
	switch (m_kind) {
	case FileKind::package:
		text += "kind: package file\n";
		if (m_packageFile.version != 0)
			text += describePackage();
		break;
	case FileKind::region:
		text += std::format("kind: region file\nlayer: {}\nregion: {:016x}\nruns: {}\n", m_regionFile.surroundings ? "surroundings" : "logic", m_regionFile.region, m_regionFile.runs.size());
		for (auto const &part : m_regionFile.runs)
			text += std::format("  run {}  {}  {} bytes\n", part.index, shown(part.layer), part.text.size());
		break;
	case FileKind::stored:
		text += std::format("kind: stored file\nname: {}\nsize: {} bytes, {} lines\n", shown(m_storedName), m_bytes.size(), lineCount(m_bytes));
		break;
	case FileKind::prefab:
		text += std::format("kind: definition of a prefab\n{}size of the template: {} bytes, {} lines\n", m_prefabFacts, m_bytes.size(), lineCount(m_bytes));
		break;
	case FileKind::scenarioIndex:
		text += std::format("kind: index of a scenario\nsize: {} bytes, {} lines\n", m_bytes.size(), lineCount(m_bytes));
		break;
	case FileKind::railProfile:
		text += std::format("kind: profile of the rails\npoints: {} (the rail, then the blade of a switch, half each)\n", ProfilePoints().size());
		break;
	case FileKind::otherBinary:
		text += "kind: a file of the binary form of another kind\n";
		break;
	case FileKind::text:
		text += std::format("kind: text\nsize: {} bytes\n", m_bytes.size());
		break;
	}
	if (false == m_problem.empty())
		text += std::format("problem: {}\n", m_problem);
	if (false == m_readOnly.empty())
		text += std::format("read only: {}\n", m_readOnly);
	return text;
}

std::string Document::Cat() const {
	using enum FileKind;
	switch (m_kind) {
	case package:
		if (m_openedRegion.has_value())
			return NodeBytes(m_nodes[m_firstNode]);
		return std::format("{}// the text the package stands for:\n{}", describePackage(), m_packageFile.header.stands_for);
	case region:
		return world_source::RegionFileText(m_regionFile.runs);
	case stored:
	case prefab:
	case scenarioIndex:
	case railProfile:
	case text:
		return m_bytes;
	case otherBinary:
		return Describe();
	}
	return {};
}

} // namespace package_tool
