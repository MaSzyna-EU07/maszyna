/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#ifndef EDITOR_FOREIGN_STANDALONE
#include "stdafx.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#endif
#include "editor/editorForeign.hpp"
#include "editor/editorKruger.hpp"
#include "stb/stb_image.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <bit>
#include <cstring>
#include <format>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <mutex>
#include <numbers>
#include <optional>
#include <sstream>
#include <string_view>
#include <thread>

#ifdef EDITOR_FOREIGN_STANDALONE
inline void WriteLog(std::string const &) {}
#endif

namespace editor_foreign
{

namespace
{

namespace fs = std::filesystem;

// ---------------------------------------------------------------------------------------------
// the systems of coordinates

double constexpr pi{std::numbers::pi};
using editor_kruger::degree;
double constexpr mercator_radius{6378137.0}; // of the spherical Web Mercator

struct system_of_coordinates
{
	enum class type
	{
		transverse,
		web_mercator,
		geographic // X: longitude, Y: latitude, degrees
	};
	type kind{type::transverse};
	double meridian{0.0}; // radians
	double scale{1.0};
	double false_east{0.0};
	double false_north{0.0};
};

system_of_coordinates transverse(double const Meridian, double const Scale, double const FalseEast, double const FalseNorth)
{
	system_of_coordinates result;
	result.meridian = Meridian * degree;
	result.scale = Scale;
	result.false_east = FalseEast;
	result.false_north = FalseNorth;
	return result;
}

bool system_by_code(int const Epsg, system_of_coordinates &Out)
{
	if (Epsg == 2180)
	{
		Out = transverse(19.0, 0.9993, 500000.0, -5300000.0); // PUWG 1992
		return true;
	}
	if (Epsg >= 2176 && Epsg <= 2179)
	{
		auto const zone{Epsg - 2171}; // PUWG 2000, zones 5-8
		Out = transverse(3.0 * zone, 0.999923, zone * 1000000.0 + 500000.0, 0.0);
		return true;
	}
	auto const utm = [&](int const Zone) {
		Out = transverse(6.0 * Zone - 183.0, 0.9996, 500000.0, 0.0);
		return true;
	};
	if (Epsg >= 25828 && Epsg <= 25838)
		return utm(Epsg - 25800); // ETRS89 / UTM
	if (Epsg >= 3040 && Epsg <= 3051)
		return utm(Epsg - 3012); // ETRS-TM26..39 (the axes named north first, the numbers the same)
	if (Epsg >= 32628 && Epsg <= 32638)
		return utm(Epsg - 32600); // WGS84 / UTM
	if (Epsg == 3067)
		return utm(35); // ETRS-TM35FIN
	if (Epsg == 3346)
	{
		Out = transverse(24.0, 0.9998, 500000.0, 0.0); // LKS-94
		return true;
	}
	if (Epsg == 4026)
	{
		Out = transverse(28.4, 0.99994, 200000.0, -5000000.0); // MOLDREF99 / Moldova TM
		return true;
	}
	if (Epsg == 3857 || Epsg == 900913)
	{
		Out = {};
		Out.kind = system_of_coordinates::type::web_mercator;
		return true;
	}
	if (Epsg == 4326 || Epsg == 4258)
	{
		Out = {};
		Out.kind = system_of_coordinates::type::geographic;
		return true;
	}
	return false;
}

// latitude, longitude in radians
void to_grid(system_of_coordinates const &System, double const Latitude, double const Longitude, double &X, double &Y)
{
	switch (System.kind)
	{
	case system_of_coordinates::type::geographic:
		X = Longitude / degree;
		Y = Latitude / degree;
		return;
	case system_of_coordinates::type::web_mercator:
		X = mercator_radius * Longitude;
		Y = mercator_radius * std::log(std::tan(pi / 4.0 + Latitude / 2.0));
		return;
	default:
		break;
	}
	editor_kruger::to_grid(System, Latitude, Longitude, X, Y);
}

void to_geographic(system_of_coordinates const &System, double const X, double const Y, double &Latitude, double &Longitude)
{
	switch (System.kind)
	{
	case system_of_coordinates::type::geographic:
		Longitude = X * degree;
		Latitude = Y * degree;
		return;
	case system_of_coordinates::type::web_mercator:
		Longitude = X / mercator_radius;
		Latitude = 2.0 * std::atan(std::exp(Y / mercator_radius)) - pi / 2.0;
		return;
	default:
		break;
	}
	editor_kruger::to_geographic(System, X, Y, Latitude, Longitude);
}

system_of_coordinates const &puwg()
{
	static system_of_coordinates const value{transverse(19.0, 0.9993, 500000.0, -5300000.0)};
	return value;
}

void puwg_to(system_of_coordinates const &System, double const East, double const North, double &X, double &Y)
{
	double latitude;
	double longitude;
	to_geographic(puwg(), East, North, latitude, longitude);
	to_grid(System, latitude, longitude, X, Y);
}

// ---------------------------------------------------------------------------------------------
// the sources

enum class service
{
	wms,
	wcs,
	xyz
};

struct source
{
	kind what{kind::ortho};
	std::string name;
	service type{service::wms};
	int epsg{0};
	system_of_coordinates system;
	std::string url;
	double resolution{0.0}; // finest pixel worth asking for, metres of the system (0: as fine as asked)
	int max_pixels{2048};   // width and height a request may ask for
	int priority{50};       // lower first
	bool bounded{false};    // the area below is set
	double west{-180.0};    // degrees
	double south{-85.0};    // degrees
	double east{180.0};     // degrees
	double north{85.0};     // degrees
	int zoom{18};           // xyz: the deepest level (imagery) or the level used (terrain)
	bool terrarium{false};  // xyz terrain: heights in the colours as in the Mapzen tiles
	bool automatic{true};   // terrain: the shift of the heights worked out at the edge of the data before it
	double offset{0.0};     // terrain: the shift of the heights when it isn't, or until it is
	double blend{30.0};     // terrain: metres over which the heights are pulled onto the edge of the data before them
	double feather{10.0};   // imagery: metres over which the edge of the imagery before them fades into theirs
	std::string credit;
	std::string title; // map: the name shown in the list of the layers
	int tile{1};       // map: the tiles of the editor this many times larger
	int magnify{1};    // the map asked for at a pixel this many times larger: its lettering and signs that much larger on the ground
	bool has_nodata{false}; // terrain: a value meaning no data, besides the one the GeoTIFF names (nodata=)
	double nodata{0.0};
};

char const *const file_name{"editor/foreign_sources.txt"};

// nothing is built in: without the file there are no other sources and no map layers

struct registry
{
	std::mutex mutex;
	bool loaded{false};
	std::atomic<int> generation{0};
	std::vector<source> sources; // by priority
	std::string status;
	std::map<std::string, std::pair<double, double>, std::less<>> shifts; // terrain: sum and weight of the differences seen at the edges, by name
};

registry &sources_registry()
{
	static registry value;
	return value;
}

bool read_number(std::string_view const Text, double &Out)
{
	auto const parsed{std::from_chars(Text.data(), Text.data() + Text.size(), Out)};
	return parsed.ec == std::errc{} && parsed.ptr == Text.data() + Text.size();
}

// the first word of a line: what the source gives
bool parseKind(std::string const &What, source &Out, std::string &Problem)
{
	using enum kind;
	if (What == "ortho")
		Out.what = ortho;
	else if (What == "terrain")
		Out.what = terrain;
	else if (What == "map")
		Out.what = map;
	else
	{
		Problem = "not ortho, terrain or map: " + What;
		return false;
	}
	return true;
}

// the third word of a line: the service the source is
bool parseService(std::string const &Type, source &Out, std::string &Problem)
{
	using enum service;
	if (Type == "wms")
		Out.type = wms;
	else if (Type == "wcs")
		Out.type = wcs;
	else if (Type == "xyz")
		Out.type = xyz;
	else
	{
		Problem = "not wms, wcs or xyz: " + Type;
		return false;
	}
	return true;
}

// area=west,south,east,north
bool parseArea(std::string const &Value, source &Out, std::string &Problem)
{
	std::array<double, 4> values;
	std::istringstream parts{Value};
	std::string part;
	int count{0};
	while (count < 4 && std::getline(parts, part, ',') && read_number(part, values[count]))
		++count;
	if (count != 4)
	{
		Problem = "area isn't west,south,east,north";
		return false;
	}
	Out.bounded = true;
	Out.west = values[0];
	Out.south = values[1];
	Out.east = values[2];
	Out.north = values[3];
	return true;
}

// the keys given as text (but the area); false if the key isn't one of them
bool textKey(std::string_view const Key, std::string_view const Value, source &Out)
{
	if (Key == "url")
		Out.url = Value;
	else if (Key == "credit")
	{
		Out.credit = Value;
		std::ranges::replace(Out.credit, '_', ' ');
	}
	else if (Key == "title")
	{
		Out.title = Value;
		std::ranges::replace(Out.title, '_', ' ');
	}
	else if (Key == "encoding")
		Out.terrarium = Value == "terrarium";
	else if (Key == "offset" && Value == "auto")
		Out.automatic = true;
	else
		return false;
	return true;
}

// the keys given as numbers; false if the key isn't one of them
bool numberKey(std::string_view const Key, double const Number, source &Out)
{
	if (Key == "crs")
		Out.epsg = static_cast<int>(Number);
	else if (Key == "resolution")
		Out.resolution = Number;
	else if (Key == "max")
		Out.max_pixels = std::clamp(static_cast<int>(Number), 16, 8192);
	else if (Key == "priority")
		Out.priority = static_cast<int>(Number);
	else if (Key == "zoom")
		Out.zoom = std::clamp(static_cast<int>(Number), 0, 22);
	else if (Key == "offset")
	{
		Out.automatic = false;
		Out.offset = Number;
	}
	else if (Key == "blend")
		Out.blend = std::max(0.0, Number);
	else if (Key == "feather")
		Out.feather = std::max(0.0, Number);
	else if (Key == "nodata")
	{
		Out.has_nodata = true;
		Out.nodata = Number;
	}
	else if (Key == "tile")
		Out.tile = std::clamp(static_cast<int>(Number), 1, 16);
	else if (Key == "magnify")
	{
		// a power of two, the levels of the tiles go by twos
		Out.magnify = 1;
		while (Out.magnify * 2 <= std::clamp(static_cast<int>(Number), 1, 64))
			Out.magnify *= 2;
	}
	else
		return false;
	return true;
}

// one key=value word of a line
bool parseKey(std::string const &Word, source &Out, std::string &Problem)
{
	auto const equals{Word.find('=')};
	if (equals == std::string::npos)
	{
		Problem = "no = in " + Word;
		return false;
	}
	auto const key{Word.substr(0, equals)};
	auto const value{Word.substr(equals + 1)};
	double number{0.0};
	auto const numeric{read_number(value, number)};
	if (textKey(key, value, Out))
		return true;
	if (key == "area")
		return parseArea(value, Out, Problem);
	if (false == numeric)
	{
		Problem = "not a number: " + Word;
		return false;
	}
	if (numberKey(key, number, Out))
		return true;
	Problem = "unknown key " + key;
	return false;
}

bool parse_line(std::string const &Line, source &Out, std::string &Problem)
{
	std::istringstream words{Line};
	std::string what;
	std::string name;
	std::string type;
	if (!(words >> what >> name >> type))
	{
		Problem = "too few words";
		return false;
	}
	if (false == parseKind(what, Out, Problem))
		return false;
	Out.name = name;
	if (false == parseService(type, Out, Problem))
		return false;
	if (Out.what == kind::terrain)
		Out.blend = Out.type == service::xyz ? 150.0 : 30.0;
	if (Out.type == service::xyz)
		Out.epsg = 3857;
	std::string word;
	while (words >> word)
		if (false == parseKey(word, Out, Problem))
			return false;
	if (Out.url.empty())
	{
		Problem = "no url=";
		return false;
	}
	if (false == system_by_code(Out.epsg, Out.system))
	{
		Problem = std::format("crs={} isn't known", Out.epsg);
		return false;
	}
	return true;
}

void load(registry &Registry)
{
	Registry.loaded = true;
	++Registry.generation;
	Registry.sources.clear();
	std::string text;
	if (std::ifstream in{file_name, std::ios::binary}; in.is_open())
		text.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
	else
	{
		Registry.status = std::string{"no "} + file_name + ": only geoportal.gov.pl";
		return;
	}
	std::ostringstream status;
	std::istringstream lines{text};
	std::string line;
	int number{0};
	while (std::getline(lines, line))
	{
		++number;
		if (false == line.empty() && line.back() == '\r')
			line.pop_back();
		auto const first{line.find_first_not_of(" \t")};
		if (first == std::string::npos || line[first] == '#')
			continue;
		source item;
		std::string problem;
		if (parse_line(line.substr(first), item, problem))
			Registry.sources.push_back(std::move(item));
		else
		{
			status << "line " << number << ": " << problem << "\n";
			WriteLog(std::format("Editor: {}, line {} skipped: {}", file_name, number, problem));
		}
	}
	std::ranges::stable_sort(Registry.sources, [](source const &Left, source const &Right) { return Left.priority < Right.priority; });
	std::array<int, 3> counts{0, 0, 0};
	for (auto const &item : Registry.sources)
		++counts[static_cast<int>(item.what)];
	Registry.status = std::format("{} imagery, {} terrain, {} map layers\n{}", counts[0], counts[1], counts[2], status.str());
}

// the sources of the kind reaching into the rectangle, by priority
std::vector<source> sources_for(kind const Kind, area const &Area)
{
	// the rectangle in degrees, from its edges
	double west{1e9};
	double south{1e9};
	double east{-1e9};
	double north{-1e9};
	for (int i = 0; i <= 4; ++i)
		for (int j = 0; j <= 4; ++j)
		{
			if (i != 0 && i != 4 && j != 0 && j != 4)
				continue;
			double latitude;
			double longitude;
			to_geographic(puwg(), Area.west + (Area.east - Area.west) * i / 4.0, Area.south + (Area.north - Area.south) * j / 4.0, latitude, longitude);
			west = std::min(west, longitude / degree);
			east = std::max(east, longitude / degree);
			south = std::min(south, latitude / degree);
			north = std::max(north, latitude / degree);
		}
	auto &registry{sources_registry()};
	std::scoped_lock lock{registry.mutex};
	if (false == registry.loaded)
		load(registry);
	std::vector<source> result;
	for (auto const &item : registry.sources)
		if (item.what == Kind && (false == item.bounded || (item.west < east && item.east > west && item.south < north && item.north > south)))
			result.push_back(item);
	return result;
}

// ---------------------------------------------------------------------------------------------
// downloads

std::uint64_t fnv(std::string const &Text)
{
	std::uint64_t hash{1469598103934665603ULL};
	for (unsigned char const letter : Text)
	{
		hash ^= letter;
		hash *= 1099511628211ULL;
	}
	return hash;
}

std::string hex(std::uint64_t const Value)
{
	return std::format("{:016x}", Value);
}

bool read_file(fs::path const &Path, std::vector<std::uint8_t> &Out)
{
	std::ifstream file{Path, std::ios::binary};
	if (false == file.is_open())
		return false;
	Out.assign(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
	return true;
}

void write_file(fs::path const &Path, std::vector<std::uint8_t> const &Data)
{
	std::error_code fault;
	fs::create_directories(Path.parent_path(), fault);
	std::ostringstream suffix;
	suffix << ".part" << std::this_thread::get_id();
	auto temporary{Path};
	temporary += suffix.str();
	{
		std::ofstream file{temporary, std::ios::binary | std::ios::trunc};
		if (false == file.is_open())
			return;
		file.write(reinterpret_cast<char const *>(Data.data()), static_cast<std::streamsize>(Data.size()));
		if (false == file.good())
		{
			file.close();
			fs::remove(temporary, fault);
			return;
		}
	}
	RenameHeld(temporary, Path, fault);
	if (fault)
		fs::remove(temporary, fault);
}

bool is_image(std::vector<std::uint8_t> const &Data)
{
	if (Data.size() >= 3 && Data[0] == 0xFF && Data[1] == 0xD8 && Data[2] == 0xFF)
		return true;
	return Data.size() >= 4 && Data[0] == 0x89 && Data[1] == 'P' && Data[2] == 'N' && Data[3] == 'G';
}

bool is_tiff(std::vector<std::uint8_t> const &Data)
{
	return Data.size() >= 4 && ((Data[0] == 'I' && Data[1] == 'I' && Data[2] == 42) || (Data[0] == 'M' && Data[1] == 'M' && Data[3] == 42));
}

enum class fetched
{
	data,
	nothing, // the place has nothing (a tile not there): kept, so it isn't asked again
	failed
};

// the address for the log, with the keys of the services hidden
std::string loggable(std::string Url)
{
	for (std::string_view const name : {"api-key=", "api_key=", "apikey=", "key=", "token="})
		for (std::size_t at{0}; (at = Url.find(name, at)) != std::string::npos;)
		{
			at += name.size();
			auto const end{Url.find('&', at)};
			Url.replace(at, (end == std::string::npos ? Url.size() : end) - at, "***");
		}
	return Url;
}

// a few times per host at most, so a source answering 404 everywhere shows in the log without flooding it
void log_nothing(std::string const &Url)
{
	static std::mutex mutex;
	static std::map<std::string, int, std::less<>> counts;
	auto const start{Url.find("://")};
	auto const host{Url.substr(0, Url.find('/', start == std::string::npos ? 0 : start + 3))};
	{
		std::scoped_lock lock{mutex};
		if (++counts[host] > 5)
			return;
	}
	WriteLog("Editor: other sources, nothing there (HTTP 404): " + loggable(Url));
}

// from the cache or the service. an empty file in the cache: nothing there
fetched download(editor_http::client &Client, std::string const &Url, fs::path const &Path, bool const Tiff, std::vector<std::uint8_t> &Out, std::string &Error,
                 editor_http::stop_check const &Stop)
{
	auto const valid = [&](std::vector<std::uint8_t> const &Data) { return Tiff ? is_tiff(Data) : is_image(Data) || is_tiff(Data); };
	if (read_file(Path, Out))
	{
		if (Out.empty())
			return fetched::nothing;
		if (valid(Out))
			return fetched::data;
	}
	for (int attempt = 0; attempt < 3; ++attempt)
	{
		if (Stop())
		{
			Error = "cancelled";
			return fetched::failed;
		}
		if (attempt > 0)
			for (int wait = 0; wait < attempt * 5 && false == Stop(); ++wait)
				std::this_thread::sleep_for(std::chrono::milliseconds(100));
		if (false == Client.get(Url, Out, Error, Stop))
		{
			if (Error == "HTTP 404")
			{
				log_nothing(Url);
				write_file(Path, {});
				Out.clear();
				return fetched::nothing;
			}
			continue;
		}
		if (false == valid(Out))
		{
			Error = "unexpected response: " + std::string(Out.begin(), Out.begin() + std::min<std::size_t>(Out.size(), 300)) + " from " + loggable(Url);
			continue;
		}
		write_file(Path, Out);
		return fetched::data;
	}
	if (Error.find(" from ") == std::string::npos)
		Error += " from " + loggable(Url);
	return fetched::failed;
}

std::string replace_all(std::string Text, std::string_view const What, std::string_view const With)
{
	auto at{Text.find(What)};
	while (at != std::string::npos)
	{
		Text.replace(at, What.size(), With);
		at = Text.find(What, at + With.size());
	}
	return Text;
}

// ---------------------------------------------------------------------------------------------
// rasters

// a grid in the system of a source: the outer corner of its north-west pixel at X, Y, the pixels Step wide, rows from the north
struct raster
{
	double x{0.0};
	double y{0.0};
	double step_x{1.0};
	double step_y{1.0};
	int width{0};
	int height{0};
	std::vector<std::uint8_t> rgba; // imagery
	std::vector<float> heights;     // terrain, NaN: no data
};

bool decode(std::vector<std::uint8_t> const &Data, int &Width, int &Height, std::vector<std::uint8_t> &Out)
{
	int components{0};
	stbi_set_flip_vertically_on_load_thread(0);
	auto *pixels{stbi_load_from_memory(Data.data(), static_cast<int>(Data.size()), &Width, &Height, &components, 4)};
	if (pixels == nullptr)
		return false;
	Out.assign(pixels, pixels + static_cast<std::size_t>(Width) * Height * 4);
	stbi_image_free(pixels);
	return true;
}

// a GeoTIFF of one band: 32/64-bit floats or 16/32-bit integers, in strips or in tiles, not compressed or deflated with no
// predictor; placed by the tie point and the scale or by the transformation. its nodata and anything past 1e30 is NaN
// the longest side of a raster taken, pixels
constexpr int kMaxRasterSide{16384};

// one entry of the directory of a TIFF: where its values are
struct tiff_entry
{
	std::uint32_t type{0};
	std::uint32_t count{0};
	std::size_t at{0};
};

// what a TIFF says about its pixels
struct tiff_layout
{
	int width{0};
	int height{0};
	int bits{0};
	std::uint32_t format{1}; // 1 unsigned, 2 signed, 3 float
	std::uint32_t compression{1};
	// samples per pixel: 1 for heights, 3 or 4 of 8 bits for imagery (RGB, RGBA), interleaved
	int samples{1};
	bool colour{false};
	int size{0}; // bytes of a pixel
};

// a GeoTIFF taken apart, into the raster it holds
class geotiff_reader
{
  public:
	explicit geotiff_reader(std::vector<std::uint8_t> const &Data) : m_data(Data), m_little(Data[0] == 'I') {}
	bool read(raster &Out);

  private:
	std::uint32_t byte_of(std::size_t const At) const { return m_data[At]; }
	std::uint32_t u16(std::size_t const At) const
	{
		if (At + 2 > m_data.size())
			return 0;
		return m_little ? byte_of(At) | (byte_of(At + 1) << 8) : (byte_of(At) << 8) | byte_of(At + 1);
	}
	std::uint32_t u32(std::size_t const At) const
	{
		if (At + 4 > m_data.size())
			return 0;
		return m_little ? byte_of(At) | (byte_of(At + 1) << 8) | (byte_of(At + 2) << 16) | (byte_of(At + 3) << 24) :
		                  (byte_of(At) << 24) | (byte_of(At + 1) << 16) | (byte_of(At + 2) << 8) | byte_of(At + 3);
	}
	static std::uint64_t bytes_at(std::uint8_t const *Bytes, int const Size, bool const Little)
	{
		std::uint64_t bits{0};
		for (int i = 0; i < Size; ++i)
			bits |= static_cast<std::uint64_t>(Bytes[Little ? i : Size - 1 - i]) << (8 * i);
		return bits;
	}
	double f64(std::size_t const At) const
	{
		if (At + 8 > m_data.size())
			return 0.0;
		auto const bits{bytes_at(m_data.data() + At, 8, m_little)};
		auto const value{std::bit_cast<double>(bits)};
		return value;
	}
	std::uint32_t number(std::uint32_t const Tag, std::uint32_t const Index) const
	{
		auto const found{m_entries.find(Tag)};
		if (found == m_entries.end() || Index >= found->second.count)
			return 0;
		return found->second.type == 3 ? u16(found->second.at + Index * 2) : u32(found->second.at + Index * 4);
	}
	double real(std::uint32_t const Tag, std::uint32_t const Index) const
	{
		auto const found{m_entries.find(Tag)};
		return found == m_entries.end() || Index >= found->second.count ? 0.0 : f64(found->second.at + Index * 8);
	}
	void read_entries();
	bool supported_structure() const;
	bool supported_pixels() const;
	bool read_layout();
	bool place(raster &Out) const;
	double nodata_of() const;
	float value_of(std::uint8_t const *Bytes) const;
	void put(raster &Out, std::size_t Index, std::uint8_t const *Bytes) const;
	std::uint8_t const *block(std::size_t Offset, std::size_t Length, std::size_t Expected, std::vector<std::uint8_t> &Buffer) const;
	bool read_tiles(raster &Out);
	bool read_strips(raster &Out);

	std::vector<std::uint8_t> const &m_data;
	bool m_little;
	std::map<std::uint32_t, tiff_entry> m_entries;
	tiff_layout m_layout;
	double m_nodata{std::numeric_limits<double>::quiet_NaN()};
};

// the bytes of one value of a field of a TIFF of the type
std::uint32_t type_unit(std::uint32_t const Type)
{
	if (Type == 3 || Type == 8)
		return 2u;
	if (Type == 12 || Type == 5)
		return 8u;
	if (Type == 1 || Type == 2 || Type == 7)
		return 1u;
	return 4u;
}

void geotiff_reader::read_entries()
{
	auto const ifd{static_cast<std::size_t>(u32(4))};
	auto const count{u16(ifd)};
	for (std::uint32_t i = 0; i < count; ++i)
	{
		auto const at{ifd + 2 + i * 12};
		tiff_entry value{u16(at + 2), u32(at + 4), at + 8};
		if (auto const unit{type_unit(value.type)}; unit * value.count > 4)
			value.at = u32(at + 8);
		m_entries[u16(at)] = value;
	}
}

// the size of the picture and how it is stored: what this can read
bool geotiff_reader::supported_structure() const
{
	auto const &layout{m_layout};
	return layout.width >= 1 && layout.height >= 1 && (layout.samples == 1 || layout.colour) && std::max(1u, number(284, 0)) == 1 &&
	       (layout.compression == 1 || layout.compression == 8 || layout.compression == 32946) && std::max(1u, number(317, 0)) == 1;
}

// the pixels: heights of 16 or 32 bits, or 32 or 64 of floats, or colours of 8 bits
bool geotiff_reader::supported_pixels() const
{
	auto const &layout{m_layout};
	if (layout.colour)
		return layout.bits == 8 && layout.format != 3;
	return (layout.format == 3 && (layout.bits == 32 || layout.bits == 64)) || (layout.format != 3 && (layout.bits == 16 || layout.bits == 32));
}

bool geotiff_reader::read_layout()
{
	auto &layout{m_layout};
	layout.width = static_cast<int>(number(256, 0));
	layout.height = static_cast<int>(number(257, 0));
	layout.bits = static_cast<int>(number(258, 0));
	layout.format = std::max(1u, number(339, 0));
	layout.compression = std::max(1u, number(259, 0));
	layout.samples = static_cast<int>(std::max(1u, number(277, 0)));
	layout.colour = layout.samples == 3 || layout.samples == 4;
	if (false == supported_structure())
		return false;
	// a picture no service is asked for: the size comes from the answer, which may be anything
	if (layout.width > kMaxRasterSide || layout.height > kMaxRasterSide)
		return false;
	if (false == supported_pixels())
		return false;
	layout.size = layout.colour ? layout.samples : layout.bits / 8;
	return true;
}

bool geotiff_reader::place(raster &Out) const
{
	if (m_entries.contains(33550) && m_entries.contains(33922))
	{
		Out.step_x = real(33550, 0);
		Out.step_y = real(33550, 1);
		Out.x = real(33922, 3) - real(33922, 0) * Out.step_x;
		Out.y = real(33922, 4) + real(33922, 1) * Out.step_y;
	}
	else if (m_entries.contains(34264))
	{
		// no rotation is taken
		Out.step_x = real(34264, 0);
		Out.step_y = -real(34264, 5);
		Out.x = real(34264, 3);
		Out.y = real(34264, 7);
	}
	else
		return false;
	return Out.step_x > 0.0 && Out.step_y > 0.0;
}

// GDAL's nodata: the number as text
double geotiff_reader::nodata_of() const
{
	double nodata{std::numeric_limits<double>::quiet_NaN()};
	if (auto const found{m_entries.find(42113)}; found != m_entries.end() && found->second.at + found->second.count <= m_data.size())
	{
		std::string text(reinterpret_cast<char const *>(m_data.data() + found->second.at), found->second.count);
		text.erase(std::ranges::find(text, '\0'), text.end());
		nodata = std::strtod(text.c_str(), nullptr);
	}
	return nodata;
}

float geotiff_reader::value_of(std::uint8_t const *Bytes) const
{
	auto const &layout{m_layout};
	auto const nan{std::numeric_limits<float>::quiet_NaN()};
	auto const raw{bytes_at(Bytes, layout.size, m_little)};
	double value;
	if (layout.format == 3 && layout.size == 4)
	{
		auto const narrow{static_cast<std::uint32_t>(raw)};
		auto const single{std::bit_cast<float>(narrow)};
		value = single;
	}
	else if (layout.format == 3)
		value = std::bit_cast<double>(raw);
	else if (layout.format == 2)
		value = layout.size == 2 ? static_cast<double>(static_cast<std::int16_t>(raw)) : static_cast<double>(static_cast<std::int32_t>(raw));
	else
		value = static_cast<double>(raw);
	if (false == std::isfinite(value) || std::abs(value) > 1e30 || (std::isfinite(m_nodata) && std::abs(value - m_nodata) < 1e-6 * std::max(1.0, std::abs(m_nodata))))
		return nan;
	return static_cast<float>(value);
}

// a pixel into the raster: a height, or the colour (black with no alpha band is taken as there being nothing)
void geotiff_reader::put(raster &Out, std::size_t const Index, std::uint8_t const *Bytes) const
{
	if (false == m_layout.colour)
	{
		Out.heights[Index] = value_of(Bytes);
		return;
	}
	auto *pixel{&Out.rgba[Index * 4]};
	pixel[0] = Bytes[0];
	pixel[1] = Bytes[1];
	pixel[2] = Bytes[2];
	pixel[3] = m_layout.samples == 4 ? Bytes[3] : 255;
}

// a block (strip or tile) as its bytes, inflated when it has to be
std::uint8_t const *geotiff_reader::block(std::size_t const Offset, std::size_t const Length, std::size_t const Expected, std::vector<std::uint8_t> &Buffer) const
{
	if (Offset + Length > m_data.size())
		return nullptr;
	if (m_layout.compression == 1)
		return Length >= Expected ? m_data.data() + Offset : nullptr;
	int length{0};
	auto *inflated{stbi_zlib_decode_malloc_guesssize_headerflag(reinterpret_cast<char const *>(m_data.data() + Offset), static_cast<int>(Length), static_cast<int>(Expected), &length, 1)};
	if (inflated == nullptr)
		return nullptr;
	Buffer.assign(inflated, inflated + length);
	stbi_image_free(inflated);
	return Buffer.size() >= Expected ? Buffer.data() : nullptr;
}

bool geotiff_reader::read_tiles(raster &Out)
{
	auto const &layout{m_layout};
	auto const tile_width{static_cast<int>(number(322, 0))};
	auto const tile_height{static_cast<int>(number(323, 0))};
	if (tile_width < 1 || tile_height < 1)
		return false;
	auto const across{(layout.width + tile_width - 1) / tile_width};
	auto const tiles{m_entries[324].count};
	std::vector<std::uint8_t> buffer;
	for (std::uint32_t tile = 0; tile < tiles; ++tile)
	{
		auto const expected{static_cast<std::size_t>(tile_width) * tile_height * layout.size};
		auto const *bytes{block(number(324, tile), number(325, tile), expected, buffer)};
		if (bytes == nullptr)
			return false;
		auto const left{static_cast<int>(tile % across) * tile_width};
		auto const top{static_cast<int>(tile / across) * tile_height};
		for (int row = 0; row < tile_height && top + row < layout.height; ++row)
			for (int column = 0; column < tile_width && left + column < layout.width; ++column)
				put(Out, static_cast<std::size_t>(top + row) * layout.width + left + column, bytes + (static_cast<std::size_t>(row) * tile_width + column) * layout.size);
	}
	return true;
}

bool geotiff_reader::read_strips(raster &Out)
{
	auto const &layout{m_layout};
	auto const rows{std::max(1u, number(278, 0))};
	auto const strips{m_entries[273].count};
	std::vector<std::uint8_t> buffer;
	for (std::uint32_t strip = 0; strip < strips; ++strip)
	{
		auto const first{strip * rows};
		if (first >= static_cast<std::uint32_t>(layout.height))
			break;
		auto const in_strip{std::min<std::uint32_t>(rows, layout.height - first)};
		auto const expected{static_cast<std::size_t>(in_strip) * layout.width * layout.size};
		auto const length{m_entries.contains(279) ? number(279, strip) : static_cast<std::uint32_t>(expected)};
		auto const *bytes{block(number(273, strip), length, expected, buffer)};
		if (bytes == nullptr)
			return false;
		for (std::uint32_t row = 0; row < in_strip; ++row)
			for (int column = 0; column < layout.width; ++column)
				put(Out, static_cast<std::size_t>(first + row) * layout.width + column, bytes + (static_cast<std::size_t>(row) * layout.width + column) * layout.size);
	}
	return true;
}

bool geotiff_reader::read(raster &Out)
{
	read_entries();
	if (false == read_layout() || false == place(Out))
		return false;
	m_nodata = nodata_of();
	auto const &layout{m_layout};
	Out.width = layout.width;
	Out.height = layout.height;
	if (layout.colour)
	{
		Out.heights.clear();
		Out.rgba.assign(static_cast<std::size_t>(layout.width) * layout.height * 4, 255);
	}
	else
		Out.heights.assign(static_cast<std::size_t>(layout.width) * layout.height, std::numeric_limits<float>::quiet_NaN());
	if (m_entries.contains(322))
		return read_tiles(Out);
	if (m_entries.contains(273))
		return read_strips(Out);
	return false;
}

bool read_geotiff(std::vector<std::uint8_t> const &Data, raster &Out)
{
	if (false == is_tiff(Data))
		return false;
	return geotiff_reader{Data}.read(Out);
}

// the place of a pixel of the target grid in the system of a source: worked out exactly on a net of knots and between them
// along straight lines (over 32 px the curvature of the systems bends nothing worth a pixel)
struct target_grid
{
	double west;
	double north;
	double pixel;
	int width;
	int height;
};

class placer
{
  public:
	placer(target_grid const &Grid, system_of_coordinates const &System) : m_grid{Grid}
	{
		m_across = Grid.width / knots + 2;
		m_down = Grid.height / knots + 2;
		m_places.resize(static_cast<std::size_t>(m_across) * m_down);
		for (int j = 0; j < m_down; ++j)
			for (int i = 0; i < m_across; ++i)
			{
				auto const east{Grid.west + std::min(i * knots, Grid.width) * Grid.pixel};
				auto const north{Grid.north - std::min(j * knots, Grid.height) * Grid.pixel};
				auto &place{m_places[static_cast<std::size_t>(j) * m_across + i]};
				puwg_to(System, east, north, place[0], place[1]);
			}
	}
	// of the middle of the pixel
	void place(int const Column, int const Row, double &X, double &Y) const
	{
		auto const u{(Column + 0.5) / knots};
		auto const v{(Row + 0.5) / knots};
		auto const i{std::min(static_cast<int>(u), m_across - 2)};
		auto const j{std::min(static_cast<int>(v), m_down - 2)};
		auto const spanu{std::min((i + 1) * knots, m_grid.width) - i * knots};
		auto const spanv{std::min((j + 1) * knots, m_grid.height) - j * knots};
		auto const fu{(Column + 0.5 - i * knots) / std::max(1, spanu)};
		auto const fv{(Row + 0.5 - j * knots) / std::max(1, spanv)};
		auto const &a{m_places[static_cast<std::size_t>(j) * m_across + i]};
		auto const &b{m_places[static_cast<std::size_t>(j) * m_across + i + 1]};
		auto const &c{m_places[static_cast<std::size_t>(j + 1) * m_across + i]};
		auto const &d{m_places[static_cast<std::size_t>(j + 1) * m_across + i + 1]};
		X = (a[0] * (1.0 - fu) + b[0] * fu) * (1.0 - fv) + (c[0] * (1.0 - fu) + d[0] * fu) * fv;
		Y = (a[1] * (1.0 - fu) + b[1] * fu) * (1.0 - fv) + (c[1] * (1.0 - fu) + d[1] * fu) * fv;
	}

  private:
	static int constexpr knots{32};
	target_grid m_grid;
	int m_across{0};
	int m_down{0};
	std::vector<std::array<double, 2>> m_places;
};

// the rectangle of the system of a source covering the target grid, with a margin of Margin of its units
void native_bounds(target_grid const &Grid, system_of_coordinates const &System, double const Margin, double &MinX, double &MinY, double &MaxX, double &MaxY)
{
	MinX = 1e300;
	MinY = 1e300;
	MaxX = -1e300;
	MaxY = -1e300;
	int constexpr steps{8};
	for (int i = 0; i <= steps; ++i)
		for (int j = 0; j <= steps; ++j)
		{
			if (i != 0 && i != steps && j != 0 && j != steps)
				continue;
			double x;
			double y;
			puwg_to(System, Grid.west + Grid.width * Grid.pixel * i / steps, Grid.north - Grid.height * Grid.pixel * j / steps, x, y);
			MinX = std::min(MinX, x);
			MaxX = std::max(MaxX, x);
			MinY = std::min(MinY, y);
			MaxY = std::max(MaxY, y);
		}
	MinX -= Margin;
	MinY -= Margin;
	MaxX += Margin;
	MaxY += Margin;
}

std::string format_bbox(double const MinX, double const MinY, double const MaxX, double const MaxY, bool const Degrees)
{
	if (Degrees)
		return std::format("{:.8f},{:.8f},{:.8f},{:.8f}", MinX, MinY, MaxX, MaxY);
	return std::format("{:.3f},{:.3f},{:.3f},{:.3f}", MinX, MinY, MaxX, MaxY);
}

// the heights equal to the nodata of the source made unknown
void blank_nodata(std::vector<float> &Heights, double const Nodata)
{
	for (auto &value : Heights)
		if (std::abs(value - Nodata) < 1e-3)
			value = std::numeric_limits<float>::quiet_NaN();
}

// a response which is a GeoTIFF, put into the raster by its own tags; none where it's an image to decode
std::optional<fetched> read_georeferenced(std::vector<std::uint8_t> const &data, fs::path const &path, source const &Source, bool const terrain, raster &Out, std::string &Error)
{
	if (false == terrain && is_tiff(data))
	{
		// imagery as a GeoTIFF (WCS): placed by its own tags
		if (read_geotiff(data, Out) && false == Out.rgba.empty())
			return fetched::data;
		std::error_code fault;
		fs::remove(path, fault);
		Error = "the imagery of " + Source.name + " is a TIFF this can't read (8-bit RGB/RGBA, not compressed or deflated)";
		return fetched::failed;
	}
	if (terrain)
	{
		if (false == read_geotiff(data, Out) || Out.heights.empty())
		{
			std::error_code fault;
			fs::remove(path, fault);
			Error = "the terrain of " + Source.name + " isn't a GeoTIFF this can read";
			return fetched::failed;
		}
		if (Source.has_nodata)
			blank_nodata(Out.heights, Source.nodata);
		return fetched::data;
	}
	return std::nullopt;
}

// a WMS or WCS asked for the target grid, at its pixel or the finest of the source if that's coarser
fetched fetch_service(editor_http::client &Client, source const &Source, target_grid const &Grid, fs::path const &Cache, raster &Out, std::string &Error,
                      editor_http::stop_check const &Stop)
{
	auto const degrees{Source.system.kind == system_of_coordinates::type::geographic};
	// the pixel of the target in units of the system of the source
	auto pixel{Grid.pixel};
	if (degrees)
		pixel /= 111320.0;
	pixel *= Source.magnify;
	if (Source.resolution > 0.0)
		pixel = std::max(pixel, Source.resolution);
	double minx;
	double miny;
	double maxx;
	double maxy;
	native_bounds(Grid, Source.system, 2.0 * pixel, minx, miny, maxx, maxy);
	// on the pixels of the source, so the same place asks the same each time
	minx = std::floor(minx / pixel) * pixel;
	miny = std::floor(miny / pixel) * pixel;
	maxx = std::ceil(maxx / pixel) * pixel;
	maxy = std::ceil(maxy / pixel) * pixel;
	auto width{static_cast<int>(std::lround((maxx - minx) / pixel))};
	auto height{static_cast<int>(std::lround((maxy - miny) / pixel))};
	if (width > Source.max_pixels || height > Source.max_pixels)
	{
		auto const shrink{std::max(width, height) / static_cast<double>(Source.max_pixels)};
		width = std::max(1, static_cast<int>(std::ceil(width / shrink)));
		height = std::max(1, static_cast<int>(std::ceil(height / shrink)));
	}
	if (width < 1 || height < 1)
		return fetched::nothing;
	auto url{replace_all(Source.url, "{bbox}", format_bbox(minx, miny, maxx, maxy, degrees))};
	// the corners one by one, for WCS 2.0 (SUBSET=E({minx},{maxx})&SUBSET=N({miny},{maxy}))
	auto const number = [&](double const Value) {
		std::array<char, 48> buffer;
		std::snprintf(buffer.data(), sizeof(buffer), degrees ? "%.8f" : "%.3f", Value);
		return std::string{buffer.data()};
	};
	url = replace_all(url, "{minx}", number(minx));
	url = replace_all(url, "{miny}", number(miny));
	url = replace_all(url, "{maxx}", number(maxx));
	url = replace_all(url, "{maxy}", number(maxy));
	url = replace_all(url, "{width}", std::to_string(width));
	url = replace_all(url, "{height}", std::to_string(height));
	auto const terrain{Source.what == kind::terrain};
	auto const path{Cache / Source.name / (hex(fnv(url)) + (terrain ? ".tif" : ".img"))};
	std::vector<std::uint8_t> data;
	if (auto const result{download(Client, url, path, terrain, data, Error, Stop)}; result != fetched::data)
		return result;
	if (auto const done{read_georeferenced(data, path, Source, terrain, Out, Error)}; done.has_value())
		return *done;
	if (false == decode(data, Out.width, Out.height, Out.rgba))
	{
		std::error_code fault;
		fs::remove(path, fault);
		Error = std::string{"image decoding failed: "} + stbi_failure_reason();
		return fetched::failed;
	}
	Out.x = minx;
	Out.y = maxy;
	Out.step_x = (maxx - minx) / Out.width;
	Out.step_y = (maxy - miny) / Out.height;
	return fetched::data;
}

// the level of the tiles: imagery as fine as the target pixel (on the ground: the Mercator scale is 1/cos of the latitude), terrain as set
int tile_zoom(source const &Source, target_grid const &Grid, double const MinX, double const MinY, double const MaxX, double const MaxY, double const World)
{
	if (Source.what == kind::terrain)
		return Source.zoom;
	double latitude;
	double longitude;
	to_geographic(Source.system, 0.5 * (MinX + MaxX), 0.5 * (MinY + MaxY), latitude, longitude);
	auto const ground{Grid.pixel * Source.magnify / std::max(0.05, std::cos(latitude))}; // the target pixel in Mercator metres
	return std::clamp(static_cast<int>(std::ceil(std::log2(World / 256.0 / ground))), 0, Source.zoom);
}

// the tiles of one level covering an area
struct tile_span
{
	int zoom;
	int first_x;
	int last_x;
	int first_y;
	int last_y;
};

// the span of tiles over the area, no more than 8 x 8 of them in one go (the level lowered till they are)
tile_span span_of_tiles(int Zoom, double const MinX, double const MinY, double const MaxX, double const MaxY, double const World)
{
	tile_span span{Zoom, 0, 0, 0, 0};
	while (true)
	{
		auto const tiles{static_cast<double>(1 << span.zoom)};
		auto const size{World / tiles};
		span.first_x = static_cast<int>(std::floor((MinX + World / 2.0) / size));
		span.last_x = static_cast<int>(std::floor((MaxX + World / 2.0) / size));
		span.first_y = static_cast<int>(std::floor((World / 2.0 - MaxY) / size));
		span.last_y = static_cast<int>(std::floor((World / 2.0 - MinY) / size));
		if ((span.last_x - span.first_x + 1) * (span.last_y - span.first_y + 1) <= 64 || span.zoom == 0)
			break;
		--span.zoom;
	}
	auto const count{1 << span.zoom};
	span.first_x = std::clamp(span.first_x, 0, count - 1);
	span.last_x = std::clamp(span.last_x, 0, count - 1);
	span.first_y = std::clamp(span.first_y, 0, count - 1);
	span.last_y = std::clamp(span.last_y, 0, count - 1);
	return span;
}

// a tile of Pixels square, its corner at Left, Top of the raster
void paint_tile(source const &Source, bool const Terrain, std::vector<std::uint8_t> const &Pixels, int const TilePixels, int const Left, int const Top, raster &Out)
{
	for (int row = 0; row < TilePixels; ++row)
		for (int column = 0; column < TilePixels; ++column)
		{
			auto const *pixel{&Pixels[(static_cast<std::size_t>(row) * TilePixels + column) * 4]};
			auto const index{static_cast<std::size_t>(Top + row) * Out.width + Left + column};
			if (false == Terrain)
				std::memcpy(&Out.rgba[index * 4], pixel, 4);
			else if (Source.terrarium)
				Out.heights[index] = static_cast<float>(pixel[0] * 256.0 + pixel[1] + pixel[2] / 256.0 - 32768.0);
		}
}

// the raster made when the first tile is in, at its size
void start_raster(tile_span const &Span, int const TilePixels, bool const Terrain, double const World, raster &Out)
{
	auto const size{World / (1 << Span.zoom)};
	Out.width = (Span.last_x - Span.first_x + 1) * TilePixels;
	Out.height = (Span.last_y - Span.first_y + 1) * TilePixels;
	Out.x = Span.first_x * size - World / 2.0;
	Out.y = World / 2.0 - Span.first_y * size;
	Out.step_y = size / TilePixels;
	Out.step_x = Out.step_y;
	if (Terrain)
		Out.heights.assign(static_cast<std::size_t>(Out.width) * Out.height, std::numeric_limits<float>::quiet_NaN());
	else
		Out.rgba.assign(static_cast<std::size_t>(Out.width) * Out.height * 4, 0);
}

// the tiles of an XYZ service covering the target grid, put together into one raster of Web Mercator
fetched fetch_tiles(editor_http::client &Client, source const &Source, target_grid const &Grid, fs::path const &Cache, raster &Out, std::string &Error,
                    editor_http::stop_check const &Stop)
{
	double minx;
	double miny;
	double maxx;
	double maxy;
	native_bounds(Grid, Source.system, 0.0, minx, miny, maxx, maxy);
	auto const world{2.0 * pi * mercator_radius};
	auto const span{span_of_tiles(tile_zoom(Source, Grid, minx, miny, maxx, maxy, world), minx, miny, maxx, maxy, world)};
	auto const terrain{Source.what == kind::terrain};
	int tile_pixels{256};
	bool any{false};
	for (int ty = span.first_y; ty <= span.last_y; ++ty)
		for (int tx = span.first_x; tx <= span.last_x; ++tx)
		{
			auto url{replace_all(Source.url, "{z}", std::to_string(span.zoom))};
			url = replace_all(url, "{x}", std::to_string(tx));
			url = replace_all(url, "{y}", std::to_string(ty));
			auto const path{Cache / Source.name / std::to_string(span.zoom) / std::to_string(tx) / std::format("{}.img", ty)};
			std::vector<std::uint8_t> data;
			auto const result{download(Client, url, path, false, data, Error, Stop)};
			if (result == fetched::failed)
				return result;
			if (result == fetched::nothing)
				continue;
			int width;
			int height;
			std::vector<std::uint8_t> pixels;
			if (false == decode(data, width, height, pixels) || width != height || width < 1)
			{
				std::error_code fault;
				fs::remove(path, fault);
				Error = "a tile of " + Source.name + " couldn't be decoded";
				return fetched::failed;
			}
			if (false == any)
			{
				any = true;
				tile_pixels = width;
				start_raster(span, tile_pixels, terrain, world, Out);
			}
			if (width != tile_pixels)
				continue; // tiles of one service are all of a size
			paint_tile(Source, terrain, pixels, tile_pixels, (tx - span.first_x) * tile_pixels, (ty - span.first_y) * tile_pixels, Out);
		}
	return any ? fetched::data : fetched::nothing;
}

fetched fetch(editor_http::client &Client, source const &Source, target_grid const &Grid, fs::path const &Cache, raster &Out, std::string &Error,
              editor_http::stop_check const &Stop)
{
	return Source.type == service::xyz ? fetch_tiles(Client, Source, Grid, Cache, Out, Error, Stop) : fetch_service(Client, Source, Grid, Cache, Out, Error, Stop);
}

// the four pixels of a raster around a point: their columns and rows, and how far the point is from the first to the second
struct sample_place
{
	int c0;
	int r0;
	int c1;
	int r1;
	double fc;
	double fr;
};

// the pixels of the raster around the middle of a pixel of the target grid, none outside of the raster
std::optional<sample_place> samples_at(raster const &Raster, placer const &Places, int const Column, int const Row)
{
	double x;
	double y;
	Places.place(Column, Row, x, y);
	auto const c{(x - Raster.x) / Raster.step_x - 0.5};
	auto const r{(Raster.y - y) / Raster.step_y - 0.5};
	if (c < -0.5 || r < -0.5 || c > Raster.width - 0.5 || r > Raster.height - 0.5)
		return std::nullopt;
	auto const c0{std::clamp(static_cast<int>(std::floor(c)), 0, std::max(0, Raster.width - 2))};
	auto const r0{std::clamp(static_cast<int>(std::floor(r)), 0, std::max(0, Raster.height - 2))};
	return sample_place{c0, r0, std::min(c0 + 1, Raster.width - 1), std::min(r0 + 1, Raster.height - 1), std::clamp(c - c0, 0.0, 1.0), std::clamp(r - r0, 0.0, 1.0)};
}

// a pixel of the target: the four pixels of the raster around the point put together, their colours weighted by their alpha
// (so the transparent ones don't darken the edge); left as it is when there's no alpha at all
void blend_rgba(raster const &Raster, sample_place const &Place, std::uint8_t *Pixel)
{
	auto const &[c0, r0, c1, r1, fc, fr]{Place};
	auto const at = [&](int const C, int const R) { return &Raster.rgba[(static_cast<std::size_t>(R) * Raster.width + C) * 4]; };
	std::array<std::uint8_t const *, 4> const corners{at(c0, r0), at(c1, r0), at(c0, r1), at(c1, r1)};
	std::array<double, 4> const weights{(1.0 - fc) * (1.0 - fr), fc * (1.0 - fr), (1.0 - fc) * fr, fc * fr};
	double alpha{0.0};
	std::array<double, 3> colour{0.0, 0.0, 0.0};
	for (int k = 0; k < 4; ++k)
	{
		auto const a{weights[k] * corners[k][3]};
		alpha += a;
		for (int ch = 0; ch < 3; ++ch)
			colour[ch] += a * corners[k][ch];
	}
	if (alpha <= 0.0)
		return;
	for (int ch = 0; ch < 3; ++ch)
		Pixel[ch] = static_cast<std::uint8_t>(std::clamp(colour[ch] / alpha + 0.5, 0.0, 255.0));
	Pixel[3] = static_cast<std::uint8_t>(std::clamp(alpha + 0.5, 0.0, 255.0));
}

// the raster of a source sampled at the pixels of the target grid
void sample_rgba(raster const &Raster, source const &Source, target_grid const &Grid, std::vector<std::uint8_t> &Out)
{
	Out.assign(static_cast<std::size_t>(Grid.width) * Grid.height * 4, 0);
	if (Raster.width < 1 || Raster.height < 1)
		return;
	placer const places{Grid, Source.system};
	for (int row = 0; row < Grid.height; ++row)
		for (int column = 0; column < Grid.width; ++column)
		{
			auto const found{samples_at(Raster, places, column, row)};
			if (false == found.has_value())
				continue;
			blend_rgba(Raster, *found, &Out[(static_cast<std::size_t>(row) * Grid.width + column) * 4]);
		}
}

void sample_heights(raster const &Raster, source const &Source, target_grid const &Grid, std::vector<float> &Out)
{
	auto const nan{std::numeric_limits<float>::quiet_NaN()};
	Out.assign(static_cast<std::size_t>(Grid.width) * Grid.height, nan);
	if (Raster.width < 1 || Raster.height < 1)
		return;
	placer const places{Grid, Source.system};
	for (int row = 0; row < Grid.height; ++row)
		for (int column = 0; column < Grid.width; ++column)
		{
			auto const found{samples_at(Raster, places, column, row)};
			if (false == found.has_value())
				continue;
			auto const &[c0, r0, c1, r1, fc, fr]{*found};
			auto const at = [&](int const C, int const R) { return Raster.heights[static_cast<std::size_t>(R) * Raster.width + C]; };
			std::array<float, 4> const corners{at(c0, r0), at(c1, r0), at(c0, r1), at(c1, r1)};
			auto &value{Out[static_cast<std::size_t>(row) * Grid.width + column]};
			if (std::ranges::all_of(corners, [](float const V) { return std::isfinite(V); }))
				value = static_cast<float>((corners[0] * (1.0 - fc) + corners[1] * fc) * (1.0 - fr) + (corners[2] * (1.0 - fc) + corners[3] * fc) * fr);
			else
				value = corners[(fr > 0.5 ? 2 : 0) + (fc > 0.5 ? 1 : 0)];
		}
}

// the distance (pixels, chamfer 3-4 / 3) of each pixel to the nearest seed, and what that seed carries; up to Limit pixels
void spread(int const Width, int const Height, std::vector<char> const &Seeds, std::vector<float> const &Carried, float const Limit, std::vector<float> &Distance,
            std::vector<float> &Value)
{
	auto const farthest{std::numeric_limits<float>::max()};
	Distance.assign(Seeds.size(), farthest);
	Value.assign(Seeds.size(), 0.f);
	for (std::size_t i = 0; i < Seeds.size(); ++i)
		if (Seeds[i])
		{
			Distance[i] = 0.f;
			Value[i] = Carried.empty() ? 0.f : Carried[i];
		}
	auto const relax = [&](int const X, int const Y, int const NX, int const NY, float const Step) {
		if (NX < 0 || NY < 0 || NX >= Width || NY >= Height)
			return;
		auto const from{static_cast<std::size_t>(NY) * Width + NX};
		auto const to{static_cast<std::size_t>(Y) * Width + X};
		if (Distance[from] + Step < Distance[to] && Distance[from] + Step <= Limit)
		{
			Distance[to] = Distance[from] + Step;
			Value[to] = Value[from];
		}
	};
	float constexpr straight{1.f};
	float constexpr diagonal{4.f / 3.f};
	for (int y = 0; y < Height; ++y)
		for (int x = 0; x < Width; ++x)
		{
			relax(x, y, x - 1, y, straight);
			relax(x, y, x, y - 1, straight);
			relax(x, y, x - 1, y - 1, diagonal);
			relax(x, y, x + 1, y - 1, diagonal);
		}
	for (int y = Height - 1; y >= 0; --y)
		for (int x = Width - 1; x >= 0; --x)
		{
			relax(x, y, x + 1, y, straight);
			relax(x, y, x, y + 1, straight);
			relax(x, y, x + 1, y + 1, diagonal);
			relax(x, y, x - 1, y + 1, diagonal);
		}
}

} // namespace

// ---------------------------------------------------------------------------------------------

bool known_system(int const Epsg)
{
	system_of_coordinates unused;
	return system_by_code(Epsg, unused);
}

bool to_puwg(int const Epsg, double const X, double const Y, double &East, double &North)
{
	system_of_coordinates system;
	if (false == system_by_code(Epsg, system))
		return false;
	double latitude;
	double longitude;
	to_geographic(system, X, Y, latitude, longitude);
	to_grid(puwg(), latitude, longitude, East, North);
	return true;
}

bool from_puwg(int const Epsg, double const East, double const North, double &X, double &Y)
{
	system_of_coordinates system;
	if (false == system_by_code(Epsg, system))
		return false;
	puwg_to(system, East, North, X, Y);
	return true;
}

std::string sources_file()
{
	auto &registry{sources_registry()};
	std::scoped_lock lock{registry.mutex};
	if (false == registry.loaded)
		load(registry);
	return file_name;
}

void reload()
{
	auto &registry{sources_registry()};
	std::scoped_lock lock{registry.mutex};
	load(registry);
}

int generation()
{
	auto &registry{sources_registry()};
	{
		std::scoped_lock lock{registry.mutex};
		if (false == registry.loaded)
			load(registry);
	}
	return registry.generation;
}

std::string status()
{
	auto &registry{sources_registry()};
	std::scoped_lock lock{registry.mutex};
	if (false == registry.loaded)
		load(registry);
	return registry.status;
}

std::string credits(kind const Kind)
{
	auto &registry{sources_registry()};
	std::scoped_lock lock{registry.mutex};
	if (false == registry.loaded)
		load(registry);
	std::string result;
	for (auto const &item : registry.sources)
		if (item.what == Kind && false == item.credit.empty() && result.find(item.credit) == std::string::npos)
			result += (result.empty() ? "" : ", ") + item.credit;
	return result;
}

fs::path terrain_cache()
{
	return "editor/cache/foreign";
}

namespace
{
int constexpr black_level{12};  // the brightest channel of a pixel taken as black
int constexpr dark_edge{60};    // the brightest channel of a pixel at the edge of a black patch going with it
int constexpr edge_pixels{3};   // how far from the black core its edge goes

bool nearly_black(std::uint8_t const *Pixel, int const Level)
{
	return Pixel[3] != 0 && Pixel[0] <= Level && Pixel[1] <= Level && Pixel[2] <= Level;
}

// sums of a mask over rectangles: Sum[(y)*(W+1)+x] over the pixels left of x and above y
std::vector<std::uint32_t> integral(std::vector<char> const &Mask, int const Width, int const Height)
{
	std::vector<std::uint32_t> sum(static_cast<std::size_t>(Width + 1) * (Height + 1), 0);
	for (int y = 0; y < Height; ++y)
	{
		std::uint32_t row{0};
		for (int x = 0; x < Width; ++x)
		{
			row += Mask[static_cast<std::size_t>(y) * Width + x] ? 1 : 0;
			sum[static_cast<std::size_t>(y + 1) * (Width + 1) + x + 1] = sum[static_cast<std::size_t>(y) * (Width + 1) + x + 1] + row;
		}
	}
	return sum;
}

std::uint32_t box(std::vector<std::uint32_t> const &Sum, int const Width, int const Height, int X0, int Y0, int X1, int Y1)
{
	X0 = std::clamp(X0, 0, Width);
	X1 = std::clamp(X1, 0, Width);
	Y0 = std::clamp(Y0, 0, Height);
	Y1 = std::clamp(Y1, 0, Height);
	if (X1 <= X0 || Y1 <= Y0)
		return 0;
	auto const at = [&](int const X, int const Y) { return Sum[static_cast<std::size_t>(Y) * (Width + 1) + X]; };
	return at(X1, Y1) - at(X0, Y1) - at(X1, Y0) + at(X0, Y0);
}
} // namespace

double black_share(std::vector<std::uint8_t> const &Rgba)
{
	if (Rgba.size() < 4)
		return 0.0;
	std::size_t black{0};
	for (std::size_t i = 0; i + 3 < Rgba.size(); i += 4)
		if (nearly_black(&Rgba[i], black_level))
			++black;
	return static_cast<double>(black) / (static_cast<double>(Rgba.size()) / 4.0);
}

std::size_t clear_black(std::vector<std::uint8_t> &Rgba, int const Width, int const Height, int const Block)
{
	auto const count{static_cast<std::size_t>(Width) * Height};
	if (Rgba.size() != count * 4 || Width < Block || Height < Block)
		return 0;
	std::vector<char> black(count, 0);
	bool any{false};
	for (std::size_t i = 0; i < count; ++i)
	{
		black[i] = nearly_black(&Rgba[i * 4], black_level);
		any = any || black[i];
	}
	if (false == any)
		return 0;
	// the core: pixels whose whole block around them is black
	auto const sums{integral(black, Width, Height)};
	auto const half{Block / 2};
	auto const full{static_cast<std::uint32_t>(Block * Block)};
	std::vector<char> core(count, 0);
	bool cores{false};
	for (int y = 0; y < Height; ++y)
		for (int x = 0; x < Width; ++x)
			if (black[static_cast<std::size_t>(y) * Width + x] && box(sums, Width, Height, x - half, y - half, x - half + Block, y - half + Block) == full)
			{
				core[static_cast<std::size_t>(y) * Width + x] = 1;
				cores = true;
			}
	if (false == cores)
		return 0;
	// the patch: the dark pixels close enough to the core (the core grown back to the size of the black, and its jpeg fringe)
	auto const cores_sum{integral(core, Width, Height)};
	auto const reach{half + edge_pixels};
	std::size_t cleared{0};
	for (int y = 0; y < Height; ++y)
		for (int x = 0; x < Width; ++x)
		{
			auto *pixel{&Rgba[(static_cast<std::size_t>(y) * Width + x) * 4]};
			if (pixel[3] == 0 || false == nearly_black(pixel, dark_edge))
				continue;
			if (box(cores_sum, Width, Height, x - reach, y - reach, x + reach + 1, y + reach + 1) == 0)
				continue;
			pixel[3] = 0;
			++cleared;
		}
	return cleared;
}

bool reaches(kind const Kind, area const &Area)
{
	return false == sources_for(Kind, Area).empty();
}

namespace
{
// a square picture to be filled: the area it shows, its side in pixels
struct picture
{
	area const &where;
	int pixels;
	std::vector<std::uint8_t> &rgba;
};

bool compose(editor_http::client &Client, std::vector<source> const &Sources, picture const &Picture, fs::path const &Cache, std::string &Error, editor_http::stop_check const &Stop);
}

bool ortho(editor_http::client &Client, area const &Area, int const Pixels, std::vector<std::uint8_t> &Rgba, fs::path const &Cache, std::string &Error,
           editor_http::stop_check const &Stop)
{
	return compose(Client, sources_for(kind::ortho, Area), {Area, Pixels, Rgba}, Cache, Error, Stop);
}

std::vector<layer_info> layers()
{
	auto &registry{sources_registry()};
	std::scoped_lock lock{registry.mutex};
	if (false == registry.loaded)
		load(registry);
	std::vector<layer_info> result;
	for (auto const &item : registry.sources)
		if (item.what == kind::map)
			result.emplace_back(item.name, item.title.empty() ? item.name : item.title, item.credit, item.tile);
	return result;
}

bool layer(editor_http::client &Client, std::string const &Name, area const &Area, int const Pixels, std::vector<std::uint8_t> &Rgba, fs::path const &Cache,
           std::string &Error, editor_http::stop_check const &Stop, bool const Plain)
{
	auto sources{sources_for(kind::map, Area)};
	std::erase_if(sources, [&Name](source const &Item) { return Item.name != Name; });
	if (Plain)
		for (auto &item : sources)
			item.magnify = 1;
	Rgba.clear();
	if (sources.empty())
	{
		Error = "no map layer " + Name;
		return false;
	}
	return compose(Client, sources, {Area, Pixels, Rgba}, Cache / "maps", Error, Stop);
}

namespace
{
bool opaque(std::vector<std::uint8_t> const &Image)
{
	for (std::size_t i = 3; i < Image.size(); i += 4)
		if (Image[i] != 255)
			return false;
	return true;
}

// the pixels of the source Index put under what the sources before it left; which source is on top where it is the first
void layUnder(std::vector<std::uint8_t> &Below, std::vector<std::uint8_t> const &Layer, std::vector<float> &Owner, std::size_t const Index, std::size_t const Count)
{
	for (std::size_t i = 0; i < Count; ++i)
	{
		auto *pixel{&Below[i * 4]};
		auto const *add{&Layer[i * 4]};
		if (pixel[3] == 255 || add[3] == 0)
			continue;
		if (Owner[i] < 0.f && add[3] >= 128)
			Owner[i] = static_cast<float>(Index);
		// what's there over what's added
		double const top{pixel[3] / 255.0};
		double const under{add[3] / 255.0 * (1.0 - top)};
		auto const alpha{top + under};
		for (int ch = 0; ch < 3; ++ch)
			pixel[ch] = static_cast<std::uint8_t>(std::clamp((pixel[ch] * top + add[ch] * under) / alpha + 0.5, 0.0, 255.0));
		pixel[3] = static_cast<std::uint8_t>(std::clamp(alpha * 255.0 + 0.5, 0.0, 255.0));
	}
}

// the source on top at each pixel, and how far the holes of what was there spread from its edge
struct Feathering
{
	std::vector<float> const &owner;
	std::vector<float> const &distance;
	std::vector<float> const &nearest;
	float limit;
};

// what was there over the sources, its edge faded into the source which fills the hole next to it
void layOver(std::vector<std::uint8_t> &Rgba, std::vector<std::uint8_t> const &Below, Feathering const &Feather, std::size_t const Count)
{
	for (std::size_t i = 0; i < Count; ++i)
	{
		auto *pixel{&Rgba[i * 4]};
		auto const *under{&Below[i * 4]};
		double top{pixel[3] / 255.0};
		if (top > 0.0 && Feather.limit > 0.f && under[3] == 255 && Feather.distance[i] <= Feather.limit && Feather.nearest[i] >= 0.f && Feather.nearest[i] == Feather.owner[i])
			top *= std::clamp(Feather.distance[i] / Feather.limit, 0.f, 1.f);
		double const rest{under[3] / 255.0 * (1.0 - top)};
		auto const alpha{top + rest};
		if (alpha <= 0.0)
			continue;
		for (int ch = 0; ch < 3; ++ch)
			pixel[ch] = static_cast<std::uint8_t>(std::clamp((pixel[ch] * top + under[ch] * rest) / alpha + 0.5, 0.0, 255.0));
		pixel[3] = static_cast<std::uint8_t>(std::clamp(alpha * 255.0 + 0.5, 0.0, 255.0));
	}
}

bool compose(editor_http::client &Client, std::vector<source> const &Sources, picture const &Picture, fs::path const &Cache, std::string &Error, editor_http::stop_check const &Stop)
{
	auto const &[Area, Pixels, Rgba]{Picture};
	auto const count{static_cast<std::size_t>(Pixels) * Pixels};
	if (Rgba.size() != count * 4)
		Rgba.assign(count * 4, 0);
	if (opaque(Rgba))
		return true;
	target_grid const grid{Area.west, Area.north, (Area.east - Area.west) / Pixels, Pixels, Pixels};
	// the sources one under the other: each fills what those before it left
	std::vector<std::uint8_t> below(count * 4, 0);
	// which of them is on top at each pixel, -1: none
	std::vector owner(count, -1.f);
	bool ok{true};
	auto const &sources{Sources};
	for (std::size_t index = 0; index < sources.size(); ++index)
	{
		auto const &item{sources[index]};
		raster native;
		std::string error;
		auto const result{fetch(Client, item, grid, Cache, native, error, Stop)};
		if (result == fetched::failed)
		{
			Error = item.name + ": " + error;
			ok = false;
			continue;
		}
		if (result == fetched::nothing)
			continue;
		std::vector<std::uint8_t> layer;
		sample_rgba(native, item, grid, layer);
		if (item.what != kind::map)
			clear_black(layer, grid.width, grid.height);
		layUnder(below, layer, owner, index, count);
		if (opaque(below))
			break;
	}
	// what was there over them, its edge faded into the source which fills the hole next to it, where that source lies under it
	// too (not into another one, which would show as a band along the edge)
	auto feather{0.0};
	for (auto const &item : sources)
		feather = std::max(feather, item.feather);
	auto const limit{static_cast<float>(feather / grid.pixel)};
	std::vector<char> holes(count, 0);
	for (std::size_t i = 0; i < count; ++i)
		holes[i] = Rgba[i * 4 + 3] < 255;
	std::vector<float> distance;
	std::vector<float> nearest;
	if (limit > 0.f)
		spread(Pixels, Pixels, holes, owner, limit, distance, nearest);
	layOver(Rgba, below, {owner, distance, nearest, limit}, count);
	return ok;
}

// the heights there are already, and which of them are next to a hole
struct known_heights
{
	std::vector<float> const &heights;
	std::vector<char> const &original;
	std::vector<char> const &edge;
	int width;
	int height;
};

// the pixels of the data there is which are next to a hole; whether there are any
bool mark_edge(std::vector<char> const &Original, int const Width, int const Height, std::vector<char> &Edge)
{
	bool any_edge{false};
	for (int y = 0; y < Height; ++y)
		for (int x = 0; x < Width; ++x)
		{
			auto const i{static_cast<std::size_t>(y) * Width + x};
			if (false == Original[i])
				continue;
			auto const hole = [&](int const X, int const Y) { return X >= 0 && Y >= 0 && X < Width && Y < Height && false == Original[static_cast<std::size_t>(Y) * Width + X]; };
			Edge[i] = hole(x - 1, y) || hole(x + 1, y) || hole(x, y - 1) || hole(x, y + 1);
			any_edge = any_edge || Edge[i];
		}
	return any_edge;
}

// the mean of the heights there are around a pixel (and in it); none where there are none
std::optional<double> mean_around(known_heights const &Known, int const X, int const Y)
{
	double around{0.0};
	int next{0};
	for (int dy = -1; dy <= 1; ++dy)
		for (int dx = -1; dx <= 1; ++dx)
		{
			auto const nx{X + dx};
			auto const ny{Y + dy};
			if (nx < 0 || ny < 0 || nx >= Known.width || ny >= Known.height)
				continue;
			auto const j{static_cast<std::size_t>(ny) * Known.width + nx};
			if (Known.original[j])
			{
				around += Known.heights[j];
				++next;
			}
		}
	if (next == 0)
		return std::nullopt;
	return around / next;
}

// how far a source is off the heights there are at a pixel; none where it has no heights or nothing to be compared to
std::optional<float> difference_at(known_heights const &Known, std::vector<float> const &Layer, std::size_t const I, int const X, int const Y)
{
	if (false == std::isfinite(Layer[I]))
		return std::nullopt;
	if (Known.edge[I])
		return Known.heights[I] - Layer[I]; // both there: the difference as it is
	if (Known.original[I])
		return std::nullopt;
	// the data of most countries ends at the border, as does the Polish one: there they're only next to each other,
	// so the heights of the pixel are set against those of the Polish pixels around it (an error of the slope over a
	// metre, which evens out along the edge)
	auto const mean{mean_around(Known, X, Y)};
	if (false == mean.has_value())
		return std::nullopt;
	return static_cast<float>(*mean - Layer[I]);
}

// the differences of a source from the heights there are, at the edge of them
struct seed_set
{
	std::vector<char> seeds;
	std::vector<float> differences;
	double sum{0.0};
	std::size_t seen{0};
};

seed_set collect_seeds(known_heights const &Known, std::vector<float> const &Layer)
{
	auto const count{static_cast<std::size_t>(Known.width) * Known.height};
	seed_set result{std::vector<char>(count, 0), std::vector<float>(count, 0.f)};
	for (int y = 0; y < Known.height; ++y)
		for (int x = 0; x < Known.width; ++x)
		{
			auto const i{static_cast<std::size_t>(y) * Known.width + x};
			auto const difference{difference_at(Known, Layer, i, x, y)};
			if (false == difference.has_value())
				continue;
			result.seeds[i] = 1;
			result.differences[i] = *difference;
			result.sum += result.differences[i];
			++result.seen;
		}
	return result;
}

// the shift of the whole source: as set, or as seen at the edges so far
double shift_of(source const &Source, double const Sum, std::size_t const Seen)
{
	double shift{Source.offset};
	if (false == Source.automatic)
		return shift;
	auto &registry{sources_registry()};
	std::scoped_lock lock{registry.mutex};
	auto &[sum, weights] = registry.shifts[Source.name];
	// a few hundred pixels of one edge count as much as one more edge
	if (Seen > 0)
	{
		auto const weight{std::min<double>(1.0, Seen / 200.0)};
		sum += weight * Sum / static_cast<double>(Seen);
		weights += weight;
	}
	if (weights > 0.0)
		shift = sum / weights;
	return shift;
}

// the heights of a source into the pixels still to fill: near the edge pulled onto the heights there, further away the shift of the source
void fill_from(std::vector<float> const &Layer, double const Shift, std::vector<float> const &Distance, std::vector<float> const &Carried, float const Limit, std::vector<char> &Filled,
               std::vector<float> &Heights)
{
	for (std::size_t i = 0; i < Heights.size(); ++i)
	{
		if (Filled[i] || false == std::isfinite(Layer[i]))
			continue;
		auto correction{Shift};
		if (false == Distance.empty() && Distance[i] <= Limit)
		{
			auto const t{Distance[i] / Limit};
			correction = Carried[i] * (1.0 - t) + Shift * t;
		}
		Heights[i] = static_cast<float>(Layer[i] + correction);
		Filled[i] = 1;
	}
}

} // namespace

bool terrain(editor_http::client &Client, double const West, double const North, double const Pixel, int const Width, int const Height, std::vector<float> &Heights,
             float const NoData, std::string &Error, editor_http::stop_check const &Stop)
{
	auto const count{static_cast<std::size_t>(Width) * Height};
	if (Heights.size() != count)
		Heights.assign(count, NoData - 1.f);
	auto const valid = [&](float const Value) { return std::isfinite(Value) && Value > NoData; };
	std::vector<char> original(count, 0);
	bool full{true};
	for (std::size_t i = 0; i < count; ++i)
	{
		original[i] = valid(Heights[i]);
		full = full && original[i];
	}
	if (full)
		return true;
	area const where{West, North - Height * Pixel, West + Width * Pixel, North};
	target_grid const grid{West, North, Pixel, Width, Height};
	// the edge of the data there is: its pixels next to a hole
	std::vector<char> edge(count, 0);
	auto const any_edge{mark_edge(original, Width, Height, edge)};
	bool ok{true};
	std::vector<char> filled(original);
	for (auto const &item : sources_for(kind::terrain, where))
	{
		raster native;
		std::string error;
		auto const result{fetch(Client, item, grid, terrain_cache(), native, error, Stop)};
		if (result == fetched::failed)
		{
			Error = item.name + ": " + error;
			ok = false;
			continue;
		}
		if (result == fetched::nothing)
			continue;
		std::vector<float> layer;
		sample_heights(native, item, grid, layer);
		// the differences at the edge of the data there is, where this source has its heights too
		seed_set seeds{std::vector<char>(count, 0), std::vector<float>(count, 0.f)};
		if (any_edge)
			seeds = collect_seeds({Heights, original, edge, Width, Height}, layer);
		auto const shift{shift_of(item, seeds.sum, seeds.seen)};
		// near the edge pulled onto the heights there, further away the shift of the source
		std::vector<float> distance;
		std::vector<float> carried;
		auto const limit{static_cast<float>(item.blend / Pixel)};
		if (seeds.seen > 0 && limit > 0.f)
			spread(Width, Height, seeds.seeds, seeds.differences, limit, distance, carried);
		fill_from(layer, shift, distance, carried, limit, filled, Heights);
		if (std::ranges::find(filled, 0) == filled.end())
			break;
	}
	return ok;
}

} // namespace editor_foreign
