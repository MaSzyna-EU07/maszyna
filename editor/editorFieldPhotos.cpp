/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorFieldPhotos.hpp"
#include "stb/stb_image.h"
#include "world/worldimport.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <cmath>
#include <exception>
#include <fstream>
#include <format>
#include <iterator>
#include <memory>
#include <numbers>
#include <system_error>
#include <tuple>
#include <utility>

#include <nlohmann/json.hpp>

namespace fs = std::filesystem;

namespace
{

double constexpr filmHalfDiagonal{21.6333}; // mm, of a 36 x 24 frame
double constexpr phoneFocalLength{26.0}; // mm, of the main camera of most phones, for a photo which doesn't tell its own
std::size_t constexpr exifReach{256u << 10}; // bytes of a file its EXIF is looked for in

// the TIFF block of the EXIF; whatever lies outside of it reads as nothing
class TiffReader
{
  public:
	explicit TiffReader(std::span<std::uint8_t const> const Data) : m_data{Data}, m_little{Data.size() > 1 && Data[0] == 'I'} {}

	struct Entry
	{
		std::uint32_t type{0};
		std::uint32_t count{0};
		std::size_t at{0}; // of the value
	};

	std::uint32_t Number(std::size_t const At, std::size_t const Bytes) const
	{
		if (At > m_data.size() || m_data.size() - At < Bytes)
			return 0;
		std::uint32_t value{0};
		for (std::size_t i = 0; i < Bytes; ++i)
			value |= static_cast<std::uint32_t>(m_data[At + i]) << (8 * (m_little ? i : Bytes - 1 - i));
		return value;
	}

	std::optional<Entry> Find(std::size_t const Directory, std::uint32_t const Tag) const
	{
		if (Directory == 0)
			return std::nullopt;
		auto const count{Number(Directory, 2)};
		for (std::size_t i = 0; i < count; ++i)
		{
			auto const at{Directory + 2 + i * 12};
			if (at + 12 > m_data.size())
				return std::nullopt;
			if (Number(at, 2) != Tag)
				continue;
			Entry entry{Number(at + 2, 2), Number(at + 4, 4), at + 8};
			if (static_cast<std::uint64_t>(entry.count) * sizeOf(entry.type) > 4)
				entry.at = Number(at + 8, 4);
			return entry;
		}
		return std::nullopt;
	}

	// a whole number, short or long
	std::optional<std::uint32_t> Whole(std::size_t const Directory, std::uint32_t const Tag) const
	{
		auto const entry{Find(Directory, Tag)};
		if (false == entry.has_value() || (entry->type != 3 && entry->type != 4))
			return std::nullopt;
		return Number(entry->at, sizeOf(entry->type));
	}

	std::optional<double> Fraction(std::size_t const Directory, std::uint32_t const Tag, std::size_t const Index = 0) const
	{
		auto const entry{Find(Directory, Tag)};
		if (false == entry.has_value() || entry->type != 5 || Index >= entry->count)
			return std::nullopt;
		auto const at{entry->at + Index * 8};
		auto const below{Number(at + 4, 4)};
		if (below == 0)
			return std::nullopt;
		return static_cast<double>(Number(at, 4)) / below;
	}

	// a fraction which may be negative
	std::optional<double> SignedFraction(std::size_t const Directory, std::uint32_t const Tag, std::size_t const Index) const
	{
		auto const entry{Find(Directory, Tag)};
		if (false == entry.has_value() || entry->type != 10 || Index >= entry->count)
			return std::nullopt;
		auto const at{entry->at + Index * 8};
		auto const below{static_cast<std::int32_t>(Number(at + 4, 4))};
		if (below == 0)
			return std::nullopt;
		return static_cast<double>(static_cast<std::int32_t>(Number(at, 4))) / below;
	}

	std::string Text(std::size_t const Directory, std::uint32_t const Tag) const
	{
		auto const entry{Find(Directory, Tag)};
		if (false == entry.has_value() || (entry->type != 2 && entry->type != 7) || entry->at > m_data.size())
			return {};
		auto const part{m_data.subspan(entry->at, std::min<std::size_t>(entry->count, m_data.size() - entry->at))};
		return {part.begin(), part.end()};
	}

  private:
	static std::size_t sizeOf(std::uint32_t const Type)
	{
		static constexpr std::array<std::size_t, 13> sizes{1, 1, 1, 2, 4, 8, 1, 1, 2, 4, 8, 4, 8};
		return Type < sizes.size() ? sizes[Type] : 1;
	}

	std::span<std::uint8_t const> m_data;
	bool m_little;
};

// the TIFF block of the EXIF of a JPEG; empty when it has none
std::span<std::uint8_t const> exifBlock(std::span<std::uint8_t const> const Jpeg)
{
	static constexpr std::array<std::uint8_t, 6> mark{'E', 'x', 'i', 'f', 0, 0};
	std::size_t at{2};
	while (at + 4 <= Jpeg.size() && Jpeg[at] == 0xFF && Jpeg[at + 1] != 0xDA)
	{
		auto const length{static_cast<std::size_t>(Jpeg[at + 2]) << 8 | Jpeg[at + 3]};
		if (length < 2)
			return {};
		if (auto const body{Jpeg.subspan(at + 4, std::min(length - 2, Jpeg.size() - at - 4))}; Jpeg[at + 1] == 0xE1 && body.size() > mark.size() && std::ranges::equal(body.first(mark.size()), mark))
			return body.subspan(mark.size());
		at += 2 + length;
	}
	return {};
}

// degrees, minutes and seconds with the letter of the hemisphere; the minutes and the seconds may be missing
std::optional<double> coordinate(TiffReader const &Tiff, std::size_t const Directory, std::uint32_t const Tag, char const Negative)
{
	auto const degrees{Tiff.Fraction(Directory, Tag, 0)};
	if (false == degrees.has_value())
		return std::nullopt;
	auto const value{*degrees + Tiff.Fraction(Directory, Tag, 1).value_or(0.0) / 60.0 + Tiff.Fraction(Directory, Tag, 2).value_or(0.0) / 3600.0};
	return Tiff.Text(Directory, Tag - 1).starts_with(Negative) ? -value : value;
}

// the number after the word in the comment, as "Pitch:-3.5"
std::optional<double> numberAfter(std::string_view const Text, std::string_view const Word)
{
	auto const found{Text.find(Word)};
	if (found == std::string_view::npos)
		return std::nullopt;
	auto const from{Text.find_first_not_of(" :=", found + Word.size())};
	if (from == std::string_view::npos)
		return std::nullopt;
	double value{0.0};
	if (auto const *const end{Text.data() + Text.size()}; std::from_chars(Text.data() + from, end, value).ec != std::errc{} || false == std::isfinite(value))
		return std::nullopt;
	return value;
}

// how far up an iPhone looked, from the pull of the gravity in the maker's notes (tag 8, in the axes of the phone: z comes out of the
// screen, so away from what the camera sees). the notes are a block of their own, "MM" with a directory after a short header
std::optional<double> applePitch(std::string_view const Notes)
{
	if (constexpr std::string_view mark{"Apple iOS\0", 10}; Notes.size() < 16 || false == Notes.starts_with(mark) || Notes.substr(12, 2) != "MM")
		return std::nullopt;
	std::vector<std::uint8_t> const bytes(Notes.begin(), Notes.end());
	TiffReader const reader{bytes};
	auto const x{reader.SignedFraction(14, 8, 0)};
	auto const y{reader.SignedFraction(14, 8, 1)};
	auto const z{reader.SignedFraction(14, 8, 2)};
	if (false == (x.has_value() && y.has_value() && z.has_value()))
		return std::nullopt;
	auto const pull{std::hypot(*x, *y, *z)};
	// a phone shaken at the moment tells nothing of the level
	if (pull < 0.8 || pull > 1.2)
		return std::nullopt;
	return glm::degrees(std::asin(*z / pull));
}

double wrapped(double const Degrees)
{
	auto const turn{std::fmod(Degrees, 360.0)};
	return turn < 0.0 ? turn + 360.0 : turn;
}

std::vector<std::uint8_t> readBytes(fs::path const &File, std::size_t const Most)
{
	std::ifstream input{File, std::ios::binary};
	std::error_code fault;
	auto const size{fs::file_size(File, fault)};
	if (fault || false == input.is_open())
		return {};
	std::vector<std::uint8_t> bytes(static_cast<std::size_t>(std::min<std::uintmax_t>(size, Most)));
	input.read(reinterpret_cast<char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
	bytes.resize(static_cast<std::size_t>(input.gcount()));
	return bytes;
}

std::string extensionOf(fs::path const &File)
{
	auto extension{field_photos::TextOf(File.extension())};
	std::ranges::transform(extension, extension.begin(), [](unsigned char const Letter) { return static_cast<char>(std::tolower(Letter)); });
	return extension;
}

std::string_view folderOf(std::string_view const File)
{
	auto const slash{File.rfind('/')};
	return slash == std::string_view::npos ? std::string_view{} : File.substr(0, slash);
}

// tells a folder from the others without naming it
std::string markOf(std::string_view const Folder)
{
	std::uint64_t mark{14695981039346656037ULL}; // FNV-1a
	for (auto const letter : Folder)
		mark = (mark ^ static_cast<unsigned char>(letter)) * 1099511628211ULL;
	return std::format("{:016x}", mark);
}

// each pixel the mean of a square of Step by Step, the rest of the picture past the last whole square left out
field_photos::Picture means(std::uint8_t const *const Pixels, glm::ivec2 const &Size, int const Step)
{
	field_photos::Picture result{std::max(1, Size.x / Step), std::max(1, Size.y / Step), {}};
	result.rgba.reserve(static_cast<std::size_t>(result.width) * result.height * 4);
	auto const mean = [Pixels, &Size, Step](int const X, int const Y, int const Channel) {
		unsigned sum{0};
		unsigned count{0};
		for (int y = Y * Step; y < std::min((Y + 1) * Step, Size.y); ++y)
			for (int x = X * Step; x < std::min((X + 1) * Step, Size.x); ++x, ++count)
				sum += Pixels[(static_cast<std::size_t>(y) * Size.x + x) * 4 + Channel];
		return static_cast<std::uint8_t>(sum / std::max(count, 1u));
	};
	for (int y = 0; y < result.height; ++y)
		for (int x = 0; x < result.width; ++x)
			for (int channel = 0; channel < 4; ++channel)
				result.rgba.push_back(mean(x, y, channel));
	return result;
}

// how many times smaller the picture has to be made
int stepFor(glm::ivec2 const &Size, int const Most)
{
	return (std::max(Size.x, Size.y) + Most - 1) / std::max(Most, 1);
}

std::string_view nameOf(std::string_view const File)
{
	return File.substr(File.rfind('/') + 1);
}

nlohmann::json jsonOf(field_photos::Pose const &Pose)
{
	nlohmann::json json{{"azimuth", Pose.azimuth}, {"pitch", Pose.pitch}, {"height", Pose.height}};
	if (Pose.place.has_value())
	{
		json["east"] = Pose.place->x;
		json["north"] = Pose.place->y;
	}
	return json;
}

field_photos::Pose poseOf(nlohmann::json const &Json)
{
	field_photos::Pose pose;
	pose.azimuth = Json.at("azimuth").get<double>();
	pose.pitch = Json.at("pitch").get<double>();
	pose.height = Json.at("height").get<double>();
	if (Json.contains("east") && Json.contains("north"))
		pose.place = glm::dvec2{Json.at("east").get<double>(), Json.at("north").get<double>()};
	return pose;
}

} // namespace

namespace field_photos
{

fs::path PathOf(std::string_view const Utf8)
{
	return fs::path{std::u8string{Utf8.begin(), Utf8.end()}};
}

std::string TextOf(fs::path const &Path)
{
	auto const text{Path.generic_u8string()};
	return {text.begin(), text.end()};
}

std::optional<Exif> ReadExif(std::span<std::uint8_t const> const Jpeg)
{
	if (Jpeg.size() < 4 || Jpeg[0] != 0xFF || Jpeg[1] != 0xD8)
		return std::nullopt;
	Exif exif;
	auto const block{exifBlock(Jpeg)};
	if (block.size() < 8)
		return exif;
	TiffReader const tiff{block};
	std::size_t const main{tiff.Number(4, 4)};
	std::size_t const camera{tiff.Whole(main, 0x8769).value_or(0)};
	std::size_t const gps{tiff.Whole(main, 0x8825).value_or(0)};

	if (auto const orientation{tiff.Whole(main, 0x0112).value_or(1)}; orientation >= 1 && orientation <= 8)
		exif.orientation = static_cast<int>(orientation);
	exif.taken = tiff.Text(camera, 0x9003);
	exif.taken.resize(std::min(exif.taken.size(), exif.taken.find('\0')));
	if (auto const length{tiff.Whole(camera, 0xA405).value_or(0)}; length > 0)
		exif.focalLength = length;
	exif.pitch = numberAfter(tiff.Text(camera, 0x9286), "Pitch");
	if (false == exif.pitch.has_value())
		exif.pitch = applePitch(tiff.Text(camera, 0x927C));

	auto const latitude{coordinate(tiff, gps, 2, 'S')};
	auto const longitude{coordinate(tiff, gps, 4, 'W')};
	// a phone without a fix may write zeros, a broken file anything
	if (latitude.has_value() && longitude.has_value() && (*latitude != 0.0 || *longitude != 0.0) && std::abs(*latitude) < 85.0 && std::abs(*longitude - 19.0) < 60.0)
		exif.degrees = glm::dvec2{*latitude, *longitude};
	exif.direction = tiff.Fraction(gps, 17);
	exif.magnetic = tiff.Text(gps, 16).starts_with('M');
	return exif;
}

double Declination(glm::dvec2 const &Degrees)
{
	return 6.9 + 0.3 * (Degrees.y - 21.0);
}

Photo FromExif(std::string File, Exif const &Of)
{
	Photo photo;
	photo.file = std::move(File);
	photo.taken = Of.taken;
	photo.focalLength = Of.focalLength.value_or(phoneFocalLength);
	photo.orientation = Of.orientation;
	photo.directed = Of.direction.has_value();
	photo.measured.pitch = std::clamp(Of.pitch.value_or(0.0), -89.0, 89.0);
	auto azimuth{Of.direction.value_or(0.0)};
	if (Of.degrees.has_value())
	{
		using namespace world_geometry;
		auto const place{GeodeticToGrid(puwg1992_projection, glm::radians(Of.degrees->x), glm::radians(Of.degrees->y))};
		photo.measured.place = place;
		if (photo.directed)
		{
			if (Of.magnetic)
				azimuth += Declination(*Of.degrees);
			azimuth -= glm::degrees(GridToGeodetic(puwg1992_projection, place.x, place.y).convergence);
		}
	}
	photo.measured.azimuth = wrapped(azimuth);
	photo.pose = photo.measured;
	return photo;
}

double FieldOfView(double const FocalLength, double const Width, double const Height)
{
	auto const diagonal{std::hypot(Width, Height)};
	if (false == (FocalLength > 0.0) || false == (diagonal > 0.0))
		return 45.0;
	return glm::degrees(2.0 * std::atan(filmHalfDiagonal / FocalLength * Height / diagonal));
}

double YawOf(double const Azimuth)
{
	return std::remainder(std::numbers::pi - glm::radians(Azimuth), 2.0 * std::numbers::pi);
}

double AzimuthOf(double const Yaw)
{
	return wrapped(180.0 - glm::degrees(Yaw));
}

std::size_t Merge(std::vector<Photo> &Kept, std::vector<Photo> Found)
{
	std::size_t added{0};
	for (auto &found : Found)
	{
		if (std::ranges::any_of(Kept, [&found](Photo const &Photo) { return Photo.file == found.file; }))
			continue;
		if (auto const moved{std::ranges::find_if(Kept, [&found](Photo const &Photo) {
			    std::error_code fault;
			    return nameOf(Photo.file) == nameOf(found.file) && Photo.taken == found.taken && false == fs::exists(PathOf(Photo.file), fault);
		    })};
		    moved != Kept.end())
		{
			moved->file = std::move(found.file);
			continue;
		}
		Kept.push_back(std::move(found));
		++added;
	}
	return added;
}

namespace
{

void scanFile(fs::path const &Path, Scan &Into)
{
	auto const extension{extensionOf(Path)};
	auto const jpeg{extension == ".jpg" || extension == ".jpeg"};
	if (false == jpeg && extension != ".heic" && extension != ".heif")
		return;
	auto const exif{jpeg ? ReadExif(readBytes(Path, exifReach)) : std::nullopt};
	if (false == exif.has_value())
		++Into.unreadable;
	else if (false == exif->degrees.has_value())
		Into.placeless.push_back(TextOf(Path.filename()));
	else
		Into.photos.push_back(FromExif(TextOf(Path), *exif));
}

} // namespace

Scan ScanFolder(std::string const &Folder)
{
	Scan scan;
	std::error_code fault;
	fs::directory_iterator files{PathOf(Folder), fs::directory_options::skip_permission_denied, fault};
	if (fault)
		return scan;
	scan.opened = true;
	for (fs::directory_iterator const end; files != end && false == static_cast<bool>(fault); files.increment(fault))
	{
		try
		{
			scanFile(files->path(), scan);
		}
		catch (std::exception const &) // a name which isn't proper Unicode, no memory: the others are read
		{
			++scan.unreadable;
		}
	}
	std::ranges::sort(scan.placeless);
	std::ranges::sort(scan.photos, [](Photo const &Left, Photo const &Right) { return std::tie(Left.taken, Left.file) < std::tie(Right.taken, Right.file); });
	return scan;
}

std::string Write(std::vector<Photo> const &Photos)
{
	auto list = nlohmann::json::array(); // in braces GCC puts it into another array
	for (auto const &photo : Photos)
	{
		nlohmann::json json{{"file", nameOf(photo.file)}, {"taken", photo.taken}, {"focal", photo.focalLength}, {"orientation", photo.orientation}, {"directed", photo.directed}, {"measured", jsonOf(photo.measured)}};
		if (photo.Corrected())
			json["corrected"] = jsonOf(photo.pose);
		if (auto const folder{folderOf(photo.file)}; false == folder.empty())
			json["folder"] = markOf(folder);
		else if (false == photo.folder.empty())
			json["folder"] = photo.folder;
		list.push_back(std::move(json));
	}
	// a name which isn't proper UTF-8 mustn't stop the rest from being written
	return nlohmann::json{{"version", 1}, {"photos", std::move(list)}}.dump(1, '\t', false, nlohmann::json::error_handler_t::replace) + '\n';
}

std::vector<std::string> FoldersOf(std::vector<Photo> const &Photos)
{
	std::vector<std::string> folders;
	for (auto const &photo : Photos)
		if (auto const folder{folderOf(photo.file)}; false == folder.empty() && std::ranges::find(folders, folder) == folders.end())
			folders.emplace_back(folder);
	return folders;
}

std::optional<std::vector<Photo>> Read(std::string_view const Text, std::vector<std::string> const &Folders)
{
	try
	{
		auto const json = nlohmann::json::parse(Text); // not in braces, as above
		if (json.at("version").get<int>() != 1)
			return std::nullopt;
		std::vector<Photo> photos;
		for (auto const &entry : json.at("photos"))
		{
			Photo photo;
			photo.file = entry.at("file").get<std::string>();
			if (entry.contains("folder"))
				photo.folder = entry.at("folder").get<std::string>();
			if (auto const folder{std::ranges::find(Folders, photo.folder, markOf)}; folder != Folders.end())
				photo.file = *folder + "/" + photo.file;
			photo.taken = entry.at("taken").get<std::string>();
			photo.focalLength = entry.at("focal").get<double>();
			photo.orientation = entry.at("orientation").get<int>();
			photo.directed = entry.at("directed").get<bool>();
			photo.measured = poseOf(entry.at("measured"));
			photo.pose = entry.contains("corrected") ? poseOf(entry.at("corrected")) : photo.measured;
			if (photo.measured.place.has_value() && photo.pose.place.has_value())
				photos.push_back(std::move(photo));
		}
		return photos;
	}
	catch (nlohmann::json::exception const &)
	{
		return std::nullopt;
	}
}

bool Save(fs::path const &File, std::vector<Photo> const &Photos)
{
	auto temporary{File};
	temporary += ".part";
	std::error_code fault;
	{
		std::ofstream output{temporary, std::ios::binary | std::ios::trunc};
		output << Write(Photos);
		output.close();
		if (output.fail())
		{
			fs::remove(temporary, fault);
			return false;
		}
	}
	fs::rename(temporary, File, fault);
	if (false == static_cast<bool>(fault))
		return true;
	std::error_code ignored;
	fs::remove(temporary, ignored);
	return false;
}

Picture Upright(Picture const &Source, int const Orientation)
{
	if (Orientation <= 1 || Orientation > 8)
		return Source;
	auto const turned{Orientation >= 5};
	Picture result{turned ? Source.height : Source.width, turned ? Source.width : Source.height, std::vector<std::uint8_t>(Source.rgba.size())};
	auto const right{Source.width - 1};
	auto const bottom{Source.height - 1};
	for (int y = 0; y < result.height; ++y)
	{
		for (int x = 0; x < result.width; ++x)
		{
			// the pixel of the source seen at x, y, for the orientations 2 to 8
			std::array<glm::ivec2, 7> const from{glm::ivec2{right - x, y}, glm::ivec2{right - x, bottom - y}, glm::ivec2{x, bottom - y}, glm::ivec2{y, x}, glm::ivec2{y, bottom - x}, glm::ivec2{right - y, bottom - x}, glm::ivec2{right - y, x}};
			auto const &pixel{from[static_cast<std::size_t>(Orientation) - 2]};
			auto const source{(static_cast<std::ptrdiff_t>(pixel.y) * Source.width + pixel.x) * 4};
			std::copy_n(Source.rgba.begin() + source, 4, result.rgba.begin() + (static_cast<std::ptrdiff_t>(y) * result.width + x) * 4);
		}
	}
	return result;
}

Picture Shrunk(Picture Source, int const Most)
{
	glm::ivec2 const size{Source.width, Source.height};
	auto const step{stepFor(size, Most)};
	return step <= 1 ? Source : means(Source.rgba.data(), size, step);
}

Picture LoadPicture(Photo const &Of, int const Most)
try
{
	auto const bytes{readBytes(PathOf(Of.file), std::size_t{512} << 20)};
	if (bytes.empty())
		return {};
	stbi_set_flip_vertically_on_load_thread(0); // the texture loader flips them for the whole program
	glm::ivec2 size{0};
	int components{0};
	std::unique_ptr<stbi_uc, decltype(&stbi_image_free)> const pixels{stbi_load_from_memory(bytes.data(), static_cast<int>(bytes.size()), &size.x, &size.y, &components, 4), &stbi_image_free};
	if (pixels == nullptr)
		return {};
	// made smaller straight from what was unpacked: a large one isn't held twice
	return Upright(means(pixels.get(), size, std::max(1, stepFor(size, Most))), Of.orientation);
}
catch (std::exception const &)
{
	return {};
}

} // namespace field_photos
