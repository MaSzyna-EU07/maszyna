/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorOrthophoto.hpp"
#include "editor/editorHttp.hpp"
#include "editor/editorForeign.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorPhotoRules.hpp"
#include "editor/editorRecords.hpp"

#include "rendering/renderer.h"
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "model/vertex.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "imgui/imgui.h"
#include "stb/stb_image.h"
// the tiles cut out of the larger images are written with it, by the workers: a copy of its own, its settings (the flip of the rows
// for the screenshots) apart from those of the game's
#define STB_IMAGE_WRITE_STATIC
#define STB_IMAGE_WRITE_IMPLEMENTATION
#define STBI_WRITE_NO_STDIO
#include "stb/stb_image_write.h"


#include <format>
#include <algorithm>
#include <cctype>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <mutex>
#include <optional>
#include <semaphore>
#include <sstream>
#include <tuple>
#include <glad/glad.h>

namespace
{
namespace fs = std::filesystem;

constexpr int standard_pixels{1024}; // ~25 cm/px for a 256 m tile, matches the standard orthophoto
constexpr int hires_pixels{4096};    // ~6 cm/px, the WMS MaxWidth/MaxHeight of the geoportal services
constexpr int probe_pixels{64};      // coverage test of the high-resolution product
constexpr int worker_count{8};       // concurrent requests; the service is slow but shouldn't be hammered
// of the workers at most that many on the 4K tiles around the camera, each holding an image of 64 MB decoded; the standard tiles
// are taken by all of them, ahead of the download of the area to the disk cache
constexpr std::size_t camera_workers{3};
// of the workers at most that many on the download of the area, so that a tile the camera comes to doesn't wait for it
constexpr int area_workers{6};
// tiles along a side of the block of the area one request brings: the service takes about as long over it as over a single tile
constexpr int area_block{2};
constexpr int area_quality{90}; // of the jpeg the tiles cut out of a block are kept as
constexpr std::size_t upload_budget{16u << 20}; // bytes of texture data uploaded per frame (always at least one tile)
constexpr std::size_t vertex_budget{60000};     // ImGui uses 16-bit indices and not every backend supports vertex offsets
constexpr float near_w{0.5f};

using stop_check = editor_http::stop_check;
using http_client = editor_http::client;

double steady_seconds()
{
	return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}


} // namespace

namespace
{

// ---------------------------------------------------------------------------------------------
// geoportal requests and the disk cache

struct tile_request
{
	int ix{0}; // easting index
	int iy{0}; // northing index
	int level{standard_pixels};
	int year{0};
	bool hires{false};
	std::string layer; // a map layer instead of the orthophoto
	double size{editor_orthophoto::tile_size}; // of the tile, m: larger for some map layers
	bool fine{false}; // the 4K image is wanted as well: a smaller one is made of it rather than asked for
};

struct image
{
	int width{0};
	int height{0};
	std::vector<std::uint8_t> rgba;
};

// the archival services return the newest imagery taken up to TIME, but a TIME in the future yields a blank
// image, so the end of the requested year is clamped to the current month
std::string time_parameter(int Year)
{
	using namespace std::chrono;
	year_month_day const today{floor<days>(system_clock::now())};
	int year = Year;
	unsigned month = 12;
	if (auto const thisyear = static_cast<int>(today.year()); year >= thisyear)
	{
		year = thisyear;
		month = static_cast<unsigned>(today.month());
	}
	return std::format("{:04}-{:02}-01", year, month);
}

// Side: tiles along a side of the square asked for, the tile of the Request its south-western one
std::string wms_url(tile_request const &Request, bool Hires, int Pixels, bool Png, int const Side = 1)
{
	std::string const service = std::format("{}{}", Hires ? "HighResolution" : "StandardResolution", Request.year ? "Time" : "");
	std::string const layer = (Hires && Request.year) ? "Image" : "Raster";
	auto const size = static_cast<long long>(editor_orthophoto::tile_size);
	long long const minn = Request.iy * size;
	long long const mine = Request.ix * size;
	auto const span{size * Side};

	std::string url = "https://mapy.geoportal.gov.pl/wss/service/PZGIK/ORTO/WMS/" + service +
	                  "?SERVICE=WMS&VERSION=1.3.0&REQUEST=GetMap&CRS=EPSG:2180&STYLES=&LAYERS=" + layer;
	url += Png ? "&FORMAT=image/png&TRANSPARENT=TRUE" : "&FORMAT=image/jpeg";
	url += std::format("&WIDTH={0}&HEIGHT={0}", Pixels);
	// WMS 1.3.0 uses the axis order of the CRS, which for EPSG:2180 is northing first
	url += std::format("&BBOX={},{},{},{}", minn, mine, minn + span, mine + span);
	if (Request.year)
		url += "&TIME=" + time_parameter(Request.year);
	return url;
}

void moveOldCache(fs::path const &Root)
{
	auto const old{user_config_path(".cache")};
	std::error_code ec;
	if (old.empty() || false == fs::exists(old, ec))
		return;
	std::vector<fs::path> products;
	for (auto const &entry : fs::directory_iterator(old / "geoportal", ec))
	{
		auto const name{entry.path().filename().string()};
		if (entry.is_directory(ec) && (name.rfind("sr_", 0) == 0 || name.rfind("hr_", 0) == 0))
			products.push_back(entry.path());
	}
	if (false == products.empty() && false == fs::exists(Root, ec))
	{
		fs::create_directories(Root, ec);
		std::size_t count{0};
		for (auto const &product : products)
		{
			fs::rename(product, Root / product.filename(), ec);
			count += ec ? 0 : 1;
		}
		auto const path{Root.u8string()};
		WriteLog(std::format("Editor orthophoto: {} products of the orthophoto moved to {}", count, std::string(path.begin(), path.end())));
	}
	// only what the editor kept there; the folder itself where nothing else is left in it
	fs::remove_all(old / "geoportal", ec);
	if (fs::is_empty(old, ec) && !ec)
		fs::remove(old, ec);
}

// among the files kept to be fetched again faster, which don't roam with the profile. The orthophoto an older editor kept with the
// settings, the standard and the 4K imagery of each year, is moved there once, as the first tile is asked for; whatever else it
// kept there, the base maps of old among it, is deleted, and so is the orthophoto where it can't be moved or the new place has its own
fs::path cache_root()
{
	fs::path root = user_cache_path("geoportal");
	if (root.empty())
		root = fs::path{".cache"} / "geoportal";
	static std::once_flag moved;
	std::call_once(moved, [&root]() { moveOldCache(root); });
	return root;
}

fs::path cache_file(tile_request const &Request, bool Hires, std::string const &Suffix)
{
	std::string const product = std::string(Hires ? "hr_" : "sr_") + (Request.year ? std::to_string(Request.year) : std::string("latest"));
	std::string const name = std::format("{}_{}_{}_{}", static_cast<int>(editor_orthophoto::tile_size), Request.iy, Request.ix, Suffix);
	return cache_root() / product / name;
}

bool is_image(std::vector<std::uint8_t> const &Data)
{
	if (Data.size() >= 3 && Data[0] == 0xFF && Data[1] == 0xD8 && Data[2] == 0xFF)
		return true; // jpeg
	return Data.size() >= 4 && Data[0] == 0x89 && Data[1] == 'P' && Data[2] == 'N' && Data[3] == 'G';
}

bool read_file(fs::path const &Path, std::vector<std::uint8_t> &Out)
{
	// read whole, not a character at a time: a tile of the cache is megabytes
	std::ifstream file(Path, std::ios::binary | std::ios::ate);
	if (!file.is_open())
		return false;
	auto const size{static_cast<std::streamoff>(file.tellg())};
	if (size <= 0)
		return false;
	Out.resize(static_cast<std::size_t>(size));
	file.seekg(0);
	file.read(reinterpret_cast<char *>(Out.data()), size);
	return file.gcount() == size;
}

void write_file(fs::path const &Path, std::vector<std::uint8_t> const &Data)
{
	std::error_code ec;
	fs::create_directories(Path.parent_path(), ec);
	// write under a per-thread name and rename, so an interrupted write never leaves a truncated tile behind
	std::ostringstream suffix;
	suffix << ".part" << std::this_thread::get_id();
	fs::path temporary = Path;
	temporary += suffix.str();
	{
		std::ofstream file(temporary, std::ios::binary | std::ios::trunc);
		if (!file.is_open())
			return;
		file.write(reinterpret_cast<char const *>(Data.data()), static_cast<std::streamsize>(Data.size()));
		if (!file)
		{
			file.close();
			fs::remove(temporary, ec);
			return;
		}
	}
	RenameHeld(temporary, Path, ec);
	if (ec)
		fs::remove(temporary, ec);
}

// the requests made of the services, the disk cache left out
std::atomic<int> requests_made{0};

// cached file if present, otherwise downloads (with a few retries, the service drops connections and answers 404 now and then);
// with no path nothing is read from the disk nor written to it. One which didn't answer in time isn't asked again at once
bool fetch(http_client &Client, std::string const &Url, fs::path const &Path, std::vector<std::uint8_t> &Out, std::string &Error, stop_check const &Stop)
{
	if (false == Path.empty() && read_file(Path, Out) && is_image(Out))
		return true;

	for (int attempt = 0; attempt < 4; ++attempt)
	{
		++requests_made;
		if (Stop())
		{
			Error = "cancelled";
			return false;
		}
		if (attempt > 0)
		{
			// back off, but stay responsive to shutdown
			for (int wait = 0; wait < attempt * 5 && !Stop(); ++wait)
				std::this_thread::sleep_for(std::chrono::milliseconds(100));
		}
		if (!Client.get(Url, Out, Error, Stop))
		{
			if (editor_download::fault_of(Error) == editor_download::fault::timeout)
				return false;
			continue;
		}
		if (!is_image(Out))
		{
			// service exception report (xml) or similar
			Error = "unexpected response: " + std::string(Out.begin(), Out.begin() + std::min<std::size_t>(Out.size(), 200));
			continue;
		}
		if (false == Path.empty())
			write_file(Path, Out);
		return true;
	}
	return false;
}

bool decode(std::vector<std::uint8_t> const &Data, image &Out, std::string &Error)
{
	int width{0};
	int height{0};
	int components{0};
	// WMS GetMap is north-up. the texture loader sets a process-wide stb flip for OpenGL;
	// pin this thread to no flip immediately before load so the first row stays north
	stbi_set_flip_vertically_on_load_thread(0);
	stbi_uc *pixels = stbi_load_from_memory(Data.data(), static_cast<int>(Data.size()), &width, &height, &components, 4);
	if (pixels == nullptr)
	{
		Error = std::string("image decoding failed: ") + stbi_failure_reason();
		return false;
	}
	Out.width = width;
	Out.height = height;
	Out.rgba.assign(pixels, pixels + static_cast<std::size_t>(width) * height * 4);
	stbi_image_free(pixels);
	return true;
}

// the luma of each pixel, for the axes of the tracks seen on the photo
std::vector<std::uint8_t> grey_of(image const &Image)
{
	std::vector<std::uint8_t> grey(Image.rgba.size() / 4);
	for (std::size_t i = 0; i < grey.size(); ++i)
	{
		auto const *rgba{Image.rgba.data() + 4 * i};
		grey[i] = static_cast<std::uint8_t>((77u * rgba[0] + 150u * rgba[1] + 29u * rgba[2] + 128u) >> 8);
	}
	return grey;
}

// 2x2 box filter
void halve(image &Image)
{
	int const width = std::max(1, Image.width / 2);
	int const height = std::max(1, Image.height / 2);
	std::vector<std::uint8_t> out(static_cast<std::size_t>(width) * height * 4);
	for (int y = 0; y < height; ++y)
		for (int x = 0; x < width; ++x)
			for (int c = 0; c < 4; ++c)
			{
				auto const at = [&](int X, int Y) { return static_cast<unsigned>(Image.rgba[(static_cast<std::size_t>(std::min(Y, Image.height - 1)) * Image.width + std::min(X, Image.width - 1)) * 4 + c]); };
				out[(static_cast<std::size_t>(y) * width + x) * 4 + c] = static_cast<std::uint8_t>((at(2 * x, 2 * y) + at(2 * x + 1, 2 * y) + at(2 * x, 2 * y + 1) + at(2 * x + 1, 2 * y + 1) + 2) / 4);
			}
	Image.width = width;
	Image.height = height;
	Image.rgba = std::move(out);
}

// areas without imagery come back plain white (jpeg) or fully transparent (png)
bool is_blank(image const &Image)
{
	for (std::size_t i = 0; i + 3 < Image.rgba.size(); i += 4)
		if (Image.rgba[i + 3] != 0 && (Image.rgba[i] < 250 || Image.rgba[i + 1] < 250 || Image.rgba[i + 2] < 250))
			return false;
	return true;
}

// a file of no content standing for a place the standard imagery came blank for twice: none there, not asked for again
fs::path blank_file(tile_request const &Request)
{
	return cache_file(Request, false, std::format("{}.blank", standard_pixels));
}

bool load_standard(http_client &Client, tile_request const &Request, image &Out, std::string &Error, stop_check const &Stop)
{
	std::error_code ec;
	if (fs::exists(blank_file(Request), ec))
	{
		Out = image{};
		return true;
	}
	std::vector<std::uint8_t> data;
	auto const path{cache_file(Request, false, std::format("{}.jpg", standard_pixels))};
	for (int attempt = 0; attempt < 2; ++attempt)
	{
		if (!fetch(Client, wms_url(Request, false, standard_pixels, false), path, data, Error, Stop) || !decode(data, Out, Error))
			return false;
		if (!is_blank(Out))
			return true;
		fs::remove(path, ec);
	}
	write_file(blank_file(Request), {});
	return true;
}

bool standard_stored(tile_request const &Request)
{
	std::error_code ec;
	return fs::exists(cache_file(Request, false, std::format("{}.jpg", standard_pixels)), ec) || fs::exists(blank_file(Request), ec);
}

// a part of the block, Side pixels a side, the column and the row of it from the north-west
image cut_tile(image const &Block, int const Column, int const Row, int const Side)
{
	image tile{Side, Side, {}};
	auto const line{static_cast<std::size_t>(Side) * 4};
	tile.rgba.resize(line * Side);
	for (int y = 0; y < Side; ++y)
	{
		auto const from{(static_cast<std::size_t>(Row * Side + y) * Block.width + static_cast<std::size_t>(Column) * Side) * 4};
		std::copy_n(Block.rgba.begin() + static_cast<std::ptrdiff_t>(from), line, tile.rgba.begin() + static_cast<std::ptrdiff_t>(line * y));
	}
	return tile;
}

std::vector<std::uint8_t> encode(image const &Image, bool const Png)
{
	std::vector<std::uint8_t> out;
	auto const write = [](void *Context, void *Data, int const Size) {
		auto const *bytes{static_cast<std::uint8_t const *>(Data)};
		auto *into{static_cast<std::vector<std::uint8_t> *>(Context)};
		into->insert(into->end(), bytes, bytes + Size);
	};
	auto const written{Png ? stbi_write_png_to_func(write, &out, Image.width, Image.height, 4, Image.rgba.data(), Image.width * 4) :
	                         stbi_write_jpg_to_func(write, &out, Image.width, Image.height, 4, Image.rgba.data(), area_quality)};
	if (written == 0)
		out.clear();
	return out;
}

// what's asked of the service for a block, Pixels a side of each of its tiles
struct block_image
{
	bool hires{false};
	int pixels{standard_pixels};
	bool png{false};
};

// one image over the block of the grid the tiles are in, the pixels a side for each of them, cut into theirs: Keep(tile, its image)
template <typename Keep_>
bool fetch_block(http_client &Client, std::vector<tile_request> const &Tiles, block_image const &Kind, std::string &Error, stop_check const &Stop, Keep_ const &Keep)
{
	tile_request block{Tiles.front()};
	std::tie(block.ix, block.iy) = editor_download::queue::block_of({block.ix, block.iy}, area_block);
	std::vector<std::uint8_t> data;
	image whole;
	if (!fetch(Client, wms_url(block, Kind.hires, Kind.pixels * area_block, Kind.png, area_block), {}, data, Error, Stop) || !decode(data, whole, Error))
		return false;
	if (whole.width != Kind.pixels * area_block || whole.height != Kind.pixels * area_block)
	{
		Error = "unexpected size of the image";
		return false;
	}
	// the rows go from the north
	for (auto const &tile : Tiles)
		Keep(tile, cut_tile(whole, tile.ix - block.ix, area_block - 1 - (tile.iy - block.iy), Kind.pixels));
	return true;
}

// the standard images of the tiles, all of one block of the grid, fetched with one request and kept as each of them is on its own.
// The ones which came blank aren't kept: a blank tile is asked for once more by itself, before it's taken for one with no imagery
bool prefetch_block(http_client &Client, std::vector<tile_request> const &Tiles, std::string &Error, stop_check const &Stop)
{
	return fetch_block(Client, Tiles, {false, standard_pixels, false}, Error, Stop, [](tile_request const &Tile, image const &Image) {
		if (false == is_blank(Image))
			write_file(cache_file(Tile, false, std::format("{}.jpg", standard_pixels)), encode(Image, false));
	});
}

// the high-resolution product covers only parts of the country; a tiny transparent png tells whether a tile is covered
fs::path probe_file(tile_request const &Request)
{
	return cache_file(Request, true, "probe.png");
}

// the probes of the tiles, all of one block, with one request: the service takes as long over the tiny image as over a large one
bool prefetch_probes(http_client &Client, std::vector<tile_request> const &Tiles, std::string &Error, stop_check const &Stop)
{
	return fetch_block(Client, Tiles, {true, probe_pixels, true}, Error, Stop, [](tile_request const &Tile, image const &Image) { write_file(probe_file(Tile), encode(Image, true)); });
}

enum class hires_cover
{
	none,
	part,
	whole
};

std::optional<hires_cover> probe_hires(http_client &Client, tile_request const &Request, std::string &Error, stop_check const &Stop)
{
	std::vector<std::uint8_t> data;
	image probe;
	if (!fetch(Client, wms_url(Request, true, probe_pixels, true), probe_file(Request), data, Error, Stop) || !decode(data, probe, Error))
		return std::nullopt;
	std::size_t covered{0};
	for (std::size_t i = 3; i < probe.rgba.size(); i += 4)
		covered += probe.rgba[i] != 0 ? 1 : 0;
	using enum hires_cover;
	if (covered == probe.rgba.size() / 4)
		return whole;
	return covered > 0 ? part : none;
}

// the image of the standard size made of the 4K one, for a tile whose standard one isn't on the disk. Kept with the 4K ones: the
// standard product may be of another year
fs::path reduced_file(tile_request const &Request)
{
	return cache_file(Request, true, std::format("{}.jpg", standard_pixels));
}

// decoded at once, 64 MB each
std::counting_semaphore<camera_workers> large_images{camera_workers};

// the 4K image of a tile it covers whole put into the disk cache, and the smaller one made of it where there's no standard one: that
// one isn't asked for then
bool store_fine(http_client &Client, tile_request const &Request, std::string &Error, stop_check const &Stop)
{
	std::error_code ec;
	auto const path{cache_file(Request, true, std::format("{}.jpg", hires_pixels))};
	auto const has_smaller{fs::exists(reduced_file(Request), ec) || standard_stored(Request)};
	if (has_smaller && fs::exists(path, ec))
		return true;
	std::vector<std::uint8_t> data;
	if (!fetch(Client, wms_url(Request, true, hires_pixels, false), path, data, Error, Stop))
		return false;
	if (false == has_smaller)
	{
		image picture;
		large_images.acquire();
		auto const decoded{decode(data, picture, Error)};
		while (decoded && picture.width > standard_pixels)
			halve(picture);
		large_images.release();
		if (false == decoded)
		{
			// damaged: downloaded again the next time
			fs::remove(path, ec);
			return false;
		}
		write_file(reduced_file(Request), encode(picture, false));
	}
	if (fs::exists(path, ec) && (has_smaller || fs::exists(reduced_file(Request), ec)))
		return true;
	Error = editor_download::not_written;
	return false;
}

// the files of a tile the settings ask for put into the disk cache, downloaded where missing: where the 4K product covers the tile
// whole that one alone, elsewhere the standard one, with the 4K one over the part it covers. false on failure
bool prefetch_tile(http_client &Client, tile_request const &Request, std::string &Error, stop_check const &Stop)
{
	auto const covered{Request.hires ? probe_hires(Client, Request, Error, Stop) : hires_cover::none};
	if (false == covered.has_value())
		return false;
	if (*covered == hires_cover::whole)
		return store_fine(Client, Request, Error, Stop);
	if (false == standard_stored(Request))
	{
		if (image standard; !load_standard(Client, Request, standard, Error, Stop))
			return false;
		if (false == standard_stored(Request))
		{
			Error = editor_download::not_written;
			return false;
		}
	}
	if (*covered == hires_cover::none)
		return true;
	std::error_code ec;
	std::vector<std::uint8_t> data;
	auto const path{cache_file(Request, true, std::format("{}.png", hires_pixels))};
	return fs::exists(path, ec) || fetch(Client, wms_url(Request, true, hires_pixels, true), path, data, Error, Stop);
}

// the image of the standard size of a tile whose 4K one is wanted too, made of that one; Out left empty where the 4K product doesn't
// cover it whole, or there's a standard one on the disk already: the standard one is to be shown then. false on failure
bool load_reduced(http_client &Client, tile_request const &Request, image &Out, std::string &Error, stop_check const &Stop)
{
	std::vector<std::uint8_t> data;
	if (read_file(reduced_file(Request), data) && decode(data, Out, Error))
		return true;
	Out = image{};
	if (false == Request.fine || standard_stored(Request))
		return true;
	auto const covered{probe_hires(Client, Request, Error, Stop)};
	if (false == covered.has_value())
		return false;
	if (*covered != hires_cover::whole)
		return true;
	return store_fine(Client, Request, Error, Stop) && read_file(reduced_file(Request), data) && decode(data, Out, Error);
}

// of the tiles, all of one block, the ones whose standard image is to be downloaded: not those the 4K product covers whole
std::vector<tile_request> prefetch_missing(http_client &Client, std::vector<tile_request> const &Tiles, stop_check const &Stop)
{
	std::error_code ec;
	std::string ignored;
	std::vector<tile_request> unknown;
	if (Tiles.front().hires)
		std::ranges::copy_if(Tiles, std::back_inserter(unknown), [&ec](tile_request const &Tile) { return false == fs::exists(probe_file(Tile), ec); });
	if (unknown.size() > 1)
		prefetch_probes(Client, unknown, ignored, Stop);
	std::vector<tile_request> result;
	for (auto const &tile : Tiles)
	{
		if (standard_stored(tile))
			continue;
		// one whose probe didn't come is left to be told on its own
		if (tile.hires && false == fs::exists(probe_file(tile), ec))
			continue;
		if (auto const covered{tile.hires ? probe_hires(Client, tile, ignored, Stop) : hires_cover::none}; false == covered.has_value() || *covered == hires_cover::whole)
			continue;
		result.push_back(tile);
	}
	return result;
}

// the holes of the image, transparent, filled from the standard imagery
void fill_holes(image &Out, image const &Standard)
{
	for (int y = 0; y < Out.height; ++y)
		for (int x = 0; x < Out.width; ++x)
		{
			std::uint8_t *pixel = &Out.rgba[(static_cast<std::size_t>(y) * Out.width + x) * 4];
			if (pixel[3] == 255)
				continue;
			int const sx = std::min(Standard.width - 1, x * Standard.width / Out.width);
			int const sy = std::min(Standard.height - 1, y * Standard.height / Out.height);
			std::uint8_t const *source = &Standard.rgba[(static_cast<std::size_t>(sy) * Standard.width + sx) * 4];
			unsigned const alpha = pixel[3];
			for (int c = 0; c < 3; ++c)
				pixel[c] = static_cast<std::uint8_t>((pixel[c] * alpha + source[c] * (255u - alpha) + 127u) / 255u);
			pixel[3] = 255;
		}
}

// the high-resolution image of a tile covered by it, wholly or in a part
template <typename Superseded_>
bool load_hires(http_client &Client, tile_request const &Request, hires_cover const Cover, image &Out, std::string &Error, stop_check const &Stop, Superseded_ const &Superseded)
{
	// edge of the covered area: transparent png, holes filled from the standard imagery
	auto const png{Cover == hires_cover::part};
	std::vector<std::uint8_t> data;
	if (!fetch(Client, wms_url(Request, true, hires_pixels, png), cache_file(Request, true, std::format("{}{}", hires_pixels, png ? ".png" : ".jpg")), data, Error, Stop))
		return false;
	if (Superseded())
	{
		Error = "superseded";
		return false;
	}
	if (!decode(data, Out, Error))
		return false;
	image standard;
	if (!png)
		return true;
	if (std::string ignored; load_standard(Client, Request, standard, ignored, Stop) && standard.width > 0 && standard.height > 0)
		fill_holes(Out, standard);
	return true;
}

// returns false on failure (to be retried later); Empty is set when the place has no imagery. Superseded: the tile wants another image
// now, the large one downloaded isn't decoded for nothing
bool load_polish(http_client &Client, tile_request const &Request, image &Out, bool &Empty, std::string &Error, stop_check const &Stop, stop_check const &Superseded)
{
	Empty = false;
	if (Request.hires && Request.level >= hires_pixels)
	{
		auto const cover{probe_hires(Client, Request, Error, Stop)};
		if (false == cover.has_value())
			return false;
		if (*cover != hires_cover::none)
			return load_hires(Client, Request, *cover, Out, Error, Stop, Superseded);
		// not covered at all: fall back to the standard imagery
	}

	if (Request.hires && Request.level < hires_pixels && false == load_reduced(Client, Request, Out, Error, Stop))
		return false;
	if (Out.width == 0 && !load_standard(Client, Request, Out, Error, Stop))
		return false;
	if (is_blank(Out))
	{
		Empty = true;
		Out = image{};
		return true;
	}
	while (Out.width > Request.level && Out.width > 1)
		halve(Out);
	return true;
}

// a parameter of a request as an address carries it: the names of the layers keep their letters, digits, separators and colons
std::string url_encoded(std::string const &Text)
{
	std::string out;
	for (unsigned char const c : Text)
	{
		if (std::isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~' || c == ':' || c == ',')
			out += static_cast<char>(c);
		else
		{
			out += std::format("%{:02X}", c);
		}
	}
	return out;
}

// a tile of a WMS of the user's, in EPSG:2180 as the imagery: kept in memory only, never on the disk. Empty where it draws nothing
bool load_service(http_client &Client, editor_orthophoto::config const &Source, tile_request const &Request, image &Out, bool &Empty, std::string &Error, stop_check const &Stop)
{
	Empty = false;
	auto const size{static_cast<long long>(editor_orthophoto::tile_size)};
	auto const east{Request.ix * size};
	auto const north{Request.iy * size};
	auto url{Source.service};
	if (url.find('?') == std::string::npos)
		url += '?';
	else if (url.back() != '?' && url.back() != '&')
		url += '&';
	// a style for each layer, the default one
	auto const count{static_cast<std::size_t>(std::ranges::count(Source.layers, ',')) + 1};
	url += std::format("SERVICE=WMS&VERSION=1.1.1&REQUEST=GetMap&SRS=EPSG:2180&FORMAT=image/png&TRANSPARENT=TRUE&LAYERS={0}&STYLES={1}&WIDTH={2}&HEIGHT={2}&BBOX={3},{4},{5},{6}", url_encoded(Source.layers),
	                   std::string(count - 1, ','), Request.level, east, north, east + size, north + size);
	if (std::vector<std::uint8_t> data; !fetch(Client, url, {}, data, Error, Stop) || !decode(data, Out, Error))
		return false;
	for (std::size_t i = 3; i < Out.rgba.size(); i += 4)
		if (Out.rgba[i] != 0)
			return true;
	Empty = true;
	Out = image{};
	return true;
}

// the services cover Poland only (EPSG:2180 extent from their capabilities, plus a margin); no point asking about other places
bool in_service_area(int Ix, int Iy)
{
	double const east = (Ix + 0.5) * editor_orthophoto::tile_size;
	double const north = (Iy + 0.5) * editor_orthophoto::tile_size;
	return north > 100000.0 && north < 900000.0 && east > 100000.0 && east < 900000.0;
}

editor_foreign::area tile_area(int const Ix, int const Iy, double const Size = editor_orthophoto::tile_size)
{
	return {Ix * Size, Iy * Size, (Ix + 1) * Size, (Iy + 1) * Size};
}

// whether the services of other countries or the world-wide imagery reach the tile; asked once per tile (main thread only),
// again after the list of the sources was read anew
bool foreign_area(int const Ix, int const Iy)
{
	static std::map<std::pair<int, int>, bool> known;
	if (static int generation{-1}; generation != editor_foreign::generation())
	{
		known.clear();
		generation = editor_foreign::generation();
	}
	if (auto const found{known.find({Ix, Iy})}; found != known.end())
		return found->second;
	auto const reached{editor_foreign::reaches(editor_foreign::kind::ortho, tile_area(Ix, Iy))};
	known[{Ix, Iy}] = reached;
	return reached;
}

// a share of the pixels pure white: the jpeg of geoportal.gov.pl has its place without imagery like that (or there's snow or a
// white roof: then the png asked for to make sure costs one more request)
bool may_have_holes(image const &Image)
{
	std::size_t white{0};
	for (std::size_t i = 0; i + 3 < Image.rgba.size(); i += 4)
		white += (Image.rgba[i] >= 253 && Image.rgba[i + 1] >= 253 && Image.rgba[i + 2] >= 253) ? 1 : 0;
	return white * 500 > Image.rgba.size() / 4;
}

// along parts of the Slovak border the imagery of geoportal.gov.pl is solid black where it has none (opaque in the png too)
bool may_be_black(image const &Image)
{
	return editor_foreign::black_share(Image.rgba) > 0.002;
}

// a map layer: its tiles alone, anywhere (its larger tiles at larger textures)
bool load_layer(http_client &Client, tile_request const &Request, image &Out, bool &Empty, std::string &Error, stop_check const &Stop)
{
	Empty = false;
	auto const pixels{std::min(Request.level, hires_pixels)};
	Out.height = pixels;
	Out.width = Out.height;
	if (false == editor_foreign::layer(Client, Request.layer, {tile_area(Request.ix, Request.iy, Request.size), pixels, Out.rgba}, cache_root() / "foreign", Error, Stop))
		return false;
	if (std::ranges::none_of(Out.rgba, [](std::uint8_t const Value) { return Value != 0; }))
	{
		Empty = true;
		Out = image{};
	}
	return true;
}

// the imagery of geoportal.gov.pl with what it doesn't have told: transparent, or none at all. Whole: it has everything
bool load_national(http_client &Client, tile_request const &Request, image &Out, bool &Whole, std::string &Error, stop_check const &Stop, stop_check const &Superseded)
{
	Whole = false;
	bool none{false};
	if (false == load_polish(Client, Request, Out, none, Error, Stop, Superseded))
		return false;
	if (none)
	{
		Out = image{};
		return true;
	}
	if (false == may_have_holes(Out))
	{
		// inside the country: as it is, the high-resolution imagery included
		Whole = false == may_be_black(Out);
		return true;
	}
	// where it has nothing exactly: the png of the standard imagery is transparent there
	std::vector<std::uint8_t> data;
	return fetch(Client, wms_url(Request, false, standard_pixels, true), cache_file(Request, false, std::format("{}.png", standard_pixels)), data, Error, Stop) && decode(data, Out, Error);
}

// the imagery of geoportal.gov.pl made ready to be filled from the other sources: at the size asked for, let through where it has nothing
void prepare_national(image &Image, int const Pixels)
{
	if (Image.width > 0)
		while (Image.width > Pixels && Image.width > 1)
			halve(Image);
	// the black where it has nothing: let through, at the size it's shown at (the patch then needs 7 px of it)
	if (Image.width > 0 && may_be_black(Image))
		editor_foreign::clear_black(Image.rgba, Image.width, Image.height);
	if (Image.width != Pixels || Image.height != Pixels)
		Image = image{};
}

// the tile from geoportal.gov.pl, and where it has nothing from the sources of editor_foreign
bool load_tile(http_client &Client, tile_request const &Request, image &Out, bool &Empty, std::string &Error, stop_check const &Stop, stop_check const &Superseded)
{
	if (false == Request.layer.empty())
		return load_layer(Client, Request, Out, Empty, Error, Stop);
	auto const area{tile_area(Request.ix, Request.iy, Request.size)};
	if (false == editor_foreign::reaches(editor_foreign::kind::ortho, area))
		return load_polish(Client, Request, Out, Empty, Error, Stop, Superseded);
	Empty = false;
	// at the size asked for, at most the standard one
	auto const pixels{std::min(Request.level, standard_pixels)};
	image polish;
	if (in_service_area(Request.ix, Request.iy))
	{
		bool whole{false};
		if (false == load_national(Client, Request, polish, whole, Error, Stop, Superseded))
			return false;
		if (whole)
		{
			Out = std::move(polish);
			return true;
		}
	}
	prepare_national(polish, pixels);
	Out.width = pixels;
	Out.height = pixels;
	Out.rgba = std::move(polish.rgba);
	if (std::string error; false == editor_foreign::ortho(Client, area, pixels, Out.rgba, cache_root() / "foreign", error, Stop))
	{
		Error = error;
		return false;
	}
	bool any{false};
	for (std::size_t i = 3; i < Out.rgba.size() && false == any; i += 4)
		any = Out.rgba[i] != 0;
	if (false == any)
	{
		Empty = true;
		Out = image{};
	}
	return true;
}

// homogeneous clip-space vertex with texture coordinates
struct clip_vertex
{
	glm::vec4 position;
	glm::vec2 uv;
};

// Sutherland-Hodgman against a single clip plane; Distance(v) >= 0 is inside
template <typename Distance_> int clip_polygon(clip_vertex const *In, int Count, clip_vertex *Out, Distance_ const &Distance)
{
	int count{0};
	for (int i = 0; i < Count; ++i)
	{
		clip_vertex const &a = In[i];
		clip_vertex const &b = In[(i + 1) % Count];
		float const da = Distance(a.position);
		float const db = Distance(b.position);
		if (da >= 0.0f)
			Out[count++] = a;
		if ((da >= 0.0f) != (db >= 0.0f))
		{
			float const t = da / (da - db);
			Out[count++] = {glm::mix(a.position, b.position, t), glm::mix(a.uv, b.uv, t)};
		}
	}
	return count;
}

// ---------------------------------------------------------------------------------------------
// ground fit and in-scene geometry

constexpr int ground_grid{32};          // ground samples per tile side (8 m) for the draped overlay
constexpr double steepest_ground{0.3};  // minimal normal.y of ground triangles receiving the imagery
constexpr float no_height{-std::numeric_limits<float>::max()};

// a bank of its own for every geometry chunk: adding a chunk to a bank makes the renderer upload the whole bank again,
// and the tiles fitted onto a heightmap terrain carry its full grid (hundreds of thousands of vertices each)
std::vector<std::uint32_t> scene_banks;
// the textures made by all the layers, named apart: main thread only
int texture_slots{0};

std::string slot_name(int Index)
{
	// script-style generated resource: no file behind it, the content is supplied through update_from_memory()
	return std::format("internal_src:editor_orthophoto_{}", Index);
}

// clips a polygon in the XZ plane against Point[Axis] <= Limit (Below) or Point[Axis] >= Limit
int clip_xz(glm::dvec3 const *In, int Count, glm::dvec3 *Out, int Axis, double Limit, bool Below)
{
	auto const inside = [&](glm::dvec3 const &Point) { return Below ? Point[Axis] <= Limit : Point[Axis] >= Limit; };
	int count{0};
	for (int i = 0; i < Count; ++i)
	{
		glm::dvec3 const &a = In[i];
		glm::dvec3 const &b = In[(i + 1) % Count];
		bool const ina = inside(a);
		if (ina)
			Out[count++] = a;
		if (ina != inside(b))
			Out[count++] = a + (b - a) * ((Limit - a[Axis]) / (b[Axis] - a[Axis]));
	}
	return count;
}

// height of triangle abc above (X,Z), if the vertical line through it hits the triangle
bool triangle_height(glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C, double X, double Z, double &Out)
{
	double const ux = B.x - A.x;
	double const uz = B.z - A.z;
	double const vx = C.x - A.x;
	double const vz = C.z - A.z;
	double const den = ux * vz - vx * uz;
	if (std::abs(den) < 1e-9)
		return false;
	double const wx = X - A.x;
	double const wz = Z - A.z;
	double const s = (wx * vz - vx * wz) / den;
	double const t = (ux * wz - wx * uz) / den;
	if (double constexpr epsilon{1e-9}; s < -epsilon || t < -epsilon || s + t > 1.0 + epsilon)
		return false;
	Out = A.y + s * (B.y - A.y) + t * (C.y - A.y);
	return true;
}

// bilinear lookup in a tile heightfield; U runs west->east, V north->south, both 0..1
double sample_heights(std::vector<float> const &Heights, double U, double V)
{
	double const fx = std::clamp(U, 0.0, 1.0) * ground_grid;
	double const fy = std::clamp(V, 0.0, 1.0) * ground_grid;
	int const ix = std::min(static_cast<int>(fx), ground_grid - 1);
	int const iy = std::min(static_cast<int>(fy), ground_grid - 1);
	double const tx = fx - ix;
	double const ty = fy - iy;
	auto const at = [&](int X, int Y) { return static_cast<double>(Heights[static_cast<std::size_t>(Y) * (ground_grid + 1) + X]); };
	double const top = at(ix, iy) + (at(ix + 1, iy) - at(ix, iy)) * tx;
	double const bottom = at(ix, iy + 1) + (at(ix + 1, iy + 1) - at(ix, iy + 1)) * tx;
	return top + (bottom - top) * ty;
}

// smooth normal from the heightfield (u grows towards -x, v towards -z)
glm::vec3 heights_normal(std::vector<float> const &Heights, double U, double V, double const Tile)
{
	double constexpr delta{1.0 / ground_grid};
	double const dhdu = (sample_heights(Heights, U + delta, V) - sample_heights(Heights, U - delta, V)) / (2.0 * delta * Tile);
	double const dhdv = (sample_heights(Heights, U, V + delta) - sample_heights(Heights, U, V - delta)) / (2.0 * delta * Tile);
	return glm::normalize(glm::vec3(static_cast<float>(dhdu), 1.0f, static_cast<float>(dhdv)));
}
} // namespace

// ---------------------------------------------------------------------------------------------

editor_orthophoto::~editor_orthophoto()
{
	// the scene geometry is left alone: on shutdown the region may already be gone
	{
		std::scoped_lock lock(m_mutex);
		m_stop = true;
		m_queue.clear();
	}
	m_wakeup.notify_all();
	for (auto &worker : m_workers)
		if (worker.joinable())
			worker.join();
}

namespace
{

// a character given by its number, as UTF-8; carriage returns left out
std::string characterOf(unsigned long const Code)
{
	if (Code == 13)
		return {};
	if (Code < 0x80)
		return {static_cast<char>(Code)};
	if (Code < 0x800)
		return {static_cast<char>(0xC0 | (Code >> 6)), static_cast<char>(0x80 | (Code & 0x3F))};
	return {static_cast<char>(0xE0 | (Code >> 12)), static_cast<char>(0x80 | ((Code >> 6) & 0x3F)), static_cast<char>(0x80 | (Code & 0x3F))};
}

// the text of an entity, its name between & and ;
std::string entityText(std::string const &Entity)
{
	if (Entity == "amp")
		return "&";
	if (Entity == "lt")
		return "<";
	if (Entity == "gt")
		return ">";
	if (Entity == "quot")
		return "\"";
	if (Entity == "apos")
		return "'";
	if (false == Entity.starts_with('#'))
		return "&" + Entity + ";";
	bool const hexadecimal{Entity.size() > 1 && (Entity[1] == 'x' || Entity[1] == 'X')};
	return characterOf(hexadecimal ? std::strtoul(Entity.c_str() + 2, nullptr, 16) : std::strtoul(Entity.c_str() + 1, nullptr, 10));
}

// the text of an element of the capabilities, its entities read
std::string xml_text(std::string const &Text)
{
	std::string out;
	std::size_t i{0};
	while (i < Text.size())
	{
		if (Text[i] != '&')
		{
			out += Text[i];
			++i;
			continue;
		}
		auto const end{Text.find(';', i)};
		if (end == std::string::npos)
		{
			out += Text[i];
			++i;
			continue;
		}
		out += entityText(Text.substr(i + 1, end - i - 1));
		i = end + 1;
	}
	// the blanks at the ends of the text dropped
	auto const first{out.find_first_not_of(" \t\r\n")};
	if (first == std::string::npos)
		return {};
	return out.substr(first, out.find_last_not_of(" \t\r\n") - first + 1);
}

// the text of the first element of the tag between From and To, empty where there's none
std::string xml_element(std::string_view const Xml, std::string_view const Tag, std::size_t const From, std::size_t const To)
{
	auto const open{std::format("<{}>", Tag)};
	auto const start{Xml.find(open, From)};
	if (start == std::string::npos || start >= To)
		return {};
	auto const end{Xml.find(std::format("</{}>", Tag), start)};
	if (end == std::string::npos || end > To)
		return {};
	return xml_text(std::string{Xml.substr(start + open.size(), end - start - open.size())});
}
// what the service asks for the use of it: its fees and access constraints, a line each
std::string serviceTerms(std::string const &Xml, std::size_t const Service, std::size_t const Capability)
{
	std::string terms;
	auto const fees{xml_element(Xml, "Fees", Service, Capability)};
	auto const constraints{xml_element(Xml, "AccessConstraints", Service, Capability)};
	for (auto const &part : {fees, constraints})
		if (false == part.empty() && part != "none" && part != "None" && part != "NONE")
			terms += (terms.empty() ? "" : "\n") + part;
	return terms;
}

// the next layer of the capabilities
std::size_t layerAt(std::string const &Xml, std::size_t const From)
{
	for (auto at{Xml.find("<Layer", From)}; at != std::string::npos; at = Xml.find("<Layer", at + 6))
		if (at + 6 < Xml.size() && (Xml[at + 6] == '>' || std::isspace(static_cast<unsigned char>(Xml[at + 6]))))
			return at;
	return std::string::npos;
}


} // namespace

editor_orthophoto::service_info editor_orthophoto::describe(std::string const &Service, std::function<bool()> const &Stop)
{
	service_info info;
	auto url{Service};
	if (url.find('?') == std::string::npos)
		url += '?';
	else if (url.back() != '?' && url.back() != '&')
		url += '&';
	url += "SERVICE=WMS&REQUEST=GetCapabilities";
	// a few tries, the services drop connections and time out now and then
	std::vector<std::uint8_t> data;
	auto read{false};
	stop_check const stopping{Stop ? Stop : stop_check{[]() { return false; }}};
	thread_local http_client client;
	int attempt{0};
	while (attempt < 3 && false == read && false == stopping())
	{
		read = client.get(url, data, info.error, stopping);
		++attempt;
	}
	if (false == read)
		return info;
	info.error.clear();
	std::string const xml(data.begin(), data.end());
	auto const service{xml.find("<Service>")};
	auto const capability{xml.find("<Capability>")};
	if (service == std::string::npos || capability == std::string::npos)
	{
		info.error = "no WMS capabilities: " + xml.substr(0, std::min<std::size_t>(xml.size(), 200));
		return info;
	}
	info.title = xml_element(xml, "Title", service, capability);
	info.terms = serviceTerms(xml, service, capability);
	info.puwg = xml.find("EPSG:2180", capability) != std::string::npos;
	// each layer up to the next one or to its end: a name of its own makes it one to ask for
	for (auto at{layerAt(xml, capability)}; at != std::string::npos; at = layerAt(xml, at + 6))
	{
		auto const next{layerAt(xml, at + 6)};
		auto const close{xml.find("</Layer>", at)};
		auto const end{std::min(next, close)};
		auto const name{xml_element(xml, "Name", at, end)};
		if (false == name.empty())
			info.layers.emplace_back(name, xml_element(xml, "Title", at, end));
	}
	if (info.layers.empty())
		info.error = "the service has no layer to ask for";
	return info;
}

bool editor_orthophoto::can_download()
{
	// on Linux, whether the system has libcurl as well
	return editor_http::available();
}

std::string editor_orthophoto::cache_directory()
{
	auto const path = cache_root().u8string();
	return std::string(path.begin(), path.end());
}

bool editor_orthophoto::owns(gfx::geometry_handle const &Geometry)
{
	return Geometry.bank != 0 && std::ranges::find(scene_banks, Geometry.bank) != scene_banks.end();
}

// the line of the scenery and its format: editor_records::orthophoto_line() and read_orthophoto()
std::string editor_orthophoto::mark(config const &Config, bool const Enabled, bool const Origin)
{
	return editor_records::orthophoto_line(Enabled, Origin, Config.north, Config.east, Config.aligned, Config.layer);
}

bool editor_orthophoto::read_mark(std::string const &Text, config &Config, bool &Enabled)
{
	return editor_records::read_orthophoto(Text, Enabled, Config.north, Config.east, &Config.aligned, &Config.layer);
}

void editor_orthophoto::enabled(bool State)
{
	if (State == m_enabled)
		return;
	m_enabled = State;
	if (m_enabled)
	{
		start_workers();
		return;
	}
	cancel_pending();
	for (auto &[key, t] : m_tiles)
		release_tile(t);
	m_tiles.clear();
	++m_generation; // results still in flight are now stale
	std::scoped_lock lock(m_mutex);
	m_done.clear();
}

void editor_orthophoto::settings(config const &Config)
{
	bool const sourcechanged = (Config.year != m_config.year || Config.hires != m_config.hires || Config.layer != m_config.layer || Config.service != m_config.service ||
	                                 Config.layers != m_config.layers);
	bool const shapechanged = (Config.height != m_config.height || Config.drape != m_config.drape || Config.in_scene != m_config.in_scene || Config.lift != m_config.lift);
	// the surface of the ground is gathered only for the geometry in the scene, the overlay makes do with the heights
	bool const groundchanged = (Config.in_scene != m_config.in_scene);
	m_config = Config;
	if (groundchanged)
		refit();
	m_config.lift = std::clamp(m_config.lift, 0.0f, 50.0f);
	m_config.radius = std::clamp(m_config.radius, 0, max_radius);
	m_config.opacity = std::clamp(m_config.opacity, 0.0f, 1.0f);
	if (shapechanged)
		for (auto &[key, t] : m_tiles)
			t.scene_dirty = true;
	if (!sourcechanged)
		return;
	// some map layers have larger tiles: they reach further with the same number of tiles
	m_tile = tile_size;
	if (false == m_config.layer.empty())
		for (auto const &item : editor_foreign::layers())
			if (item.name == m_config.layer)
				m_tile = tile_size * std::clamp(item.tile, 1, 16);
	cancel_pending();
	for (auto &[key, t] : m_tiles)
		release_tile(t);
	m_tiles.clear();
	++m_generation;
	// the area in the cache once more, of the other product
	restart_prefetch();
}

void editor_orthophoto::area(std::vector<glm::dvec2> Polygon)
{
	if (Polygon.size() < 3)
		Polygon.clear();
	m_area = std::move(Polygon);
	m_area_tiles.clear();
	for (auto const &key : geometry::squares_in(m_area, tile_size))
		if (in_service_area(key.first, key.second))
			m_area_tiles.insert(key);
	if (false == m_area.empty() && m_config.layer.empty())
	{
		// the jobs for the tiles outside it forgotten, the tiles shown let go by the next update
		std::scoped_lock lock(m_mutex);
		std::erase_if(m_queue, [this](job const &Job) { return false == m_area_tiles.contains(Job.key); });
	}
	restart_prefetch();
}

void editor_orthophoto::area_download(bool const On)
{
	if (On == m_area_download)
		return;
	m_area_download = On;
	restart_prefetch();
}

void editor_orthophoto::area_paused(bool const Paused)
{
	{
		std::scoped_lock lock(m_mutex);
		m_prefetch_paused = Paused;
	}
	m_wakeup.notify_all();
}

void editor_orthophoto::restart_prefetch()
{
	std::vector<tile_key> keys;
	// a service of the user's is asked for no tile ahead. The photos of the area come also while a map layer is shown in their place
	if (m_area_download && can_download() && m_config.service.empty())
		keys.assign(m_area_tiles.begin(), m_area_tiles.end());
	{
		std::scoped_lock lock(m_mutex);
		source const wanted{m_config.year, m_config.hires, {}, tile_size, {}, {}};
		// the area grown, the photos the same: the tiles which failed go on waiting for their next try. Asked for anew, every growth
		// started the waiting over, offline over and over
		if (wanted == m_prefetch_source)
			m_prefetch.resize(keys);
		else
			m_prefetch.set(keys);
		m_prefetch_source = wanted;
	}
	if (false == keys.empty())
		start_workers();
	m_wakeup.notify_all();
}

// the lines of the scenery and their format: editor_records::area_lines() and read_area()
std::vector<std::string> editor_orthophoto::area_lines(std::vector<glm::dvec2> const &Polygon)
{
	return editor_records::area_lines(Polygon);
}

std::vector<glm::dvec2> editor_orthophoto::read_area(std::vector<std::string> const &Lines)
{
	return editor_records::read_area(Lines);
}

void editor_orthophoto::refit()
{
	// the current shapes stay until their tile is sampled again, so nothing blinks
	for (auto &[key, t] : m_tiles)
		t.grounded = false;
}

void editor_orthophoto::ground_arrived()
{
	if (!m_height)
		return;
	for (auto &[key, t] : m_tiles)
	{
		if (t.grounded && ground_came(key, t))
			t.grounded = false;
	}
}

bool editor_orthophoto::ground_came(tile_key const &Key, tile const &Tile) const
{
	glm::dvec2 const corner = tile_corner(Key);
	// a tile lying flat, with nothing to go by, also goes onto the model once it's in: the middle and the corners
	if (Tile.guessed && Tile.heights.empty() && m_guess)
		for (auto const &[u, v] : {std::pair{0.5, 0.5}, std::pair{0.0, 0.0}, std::pair{1.0, 0.0}, std::pair{0.0, 1.0}, std::pair{1.0, 1.0}})
			if (double y; m_guess(corner.x - u * tile_size, corner.y - v * tile_size, y))
				return true;
	// the points the ground didn't answer, every second one of the grid (16 m) and the edges: a chunk of the terrain is about as
	// large as a tile and comes over a part of it, often a band along a side; partly answered tiles count too, not only the guessed
	static_assert(ground_grid % 2 == 0, "the edges of the grid are among its even points");
	int constexpr samples{ground_grid + 1};
	double constexpr step{tile_size / ground_grid};
	for (auto const index : Tile.unanswered)
	{
		int const i{index % samples};
		int const j{index / samples};
		if (i % 2 != 0 || j % 2 != 0)
			continue;
		if (double y; m_height(corner.x - i * step, corner.y - j * step, y))
			return true;
	}
	return false;
}

void editor_orthophoto::detach_scene()
{
	for (auto &[key, t] : m_tiles)
	{
		remove_shape(t);
		release_geometry(t);
	}
}

void editor_orthophoto::cancel_pending()
{
	{
		std::scoped_lock lock(m_mutex);
		m_queue.clear();
	}
	// jobs already picked up by a worker still deliver their result, which is accepted if the tile is still wanted
	for (auto &[key, t] : m_tiles)
		t.requested = 0;
}

void editor_orthophoto::clear_cache()
{
	cancel_pending();
	for (auto &[key, t] : m_tiles)
		release_tile(t);
	m_tiles.clear();
	++m_generation;
	{
		std::scoped_lock lock(m_mutex);
		m_done.clear();
	}
	std::error_code ec;
	fs::remove_all(cache_root(), ec);
	// none of the area is there any more
	{
		std::scoped_lock lock(m_mutex);
		m_prefetch.set({});
	}
	restart_prefetch();
}

void editor_orthophoto::retry_failed()
{
	for (auto &[key, t] : m_tiles)
	{
		t.failures = 0;
		t.retry_at = 0.0;
	}
	// the tiles of the area which failed taken again
	{
		std::scoped_lock lock(m_mutex);
		m_prefetch.retry();
		m_last_error.clear();
	}
	m_wakeup.notify_all();
}

std::vector<std::pair<glm::dvec2, glm::dvec2>> editor_orthophoto::failed() const
{
	std::vector<std::pair<glm::dvec2, glm::dvec2>> result;
	if (false == m_enabled)
		return result;
	std::set<tile_key> keys;
	for (auto const &[key, t] : m_tiles)
		if (t.failures > 0 && t.level == 0 && false == t.empty)
			keys.insert(key);
	// the photos of the area aren't those of a map layer shown in their place
	if (m_config.layer.empty())
	{
		std::scoped_lock lock(m_mutex);
		std::ranges::copy(m_prefetch.failed(), std::inserter(keys, keys.end()));
	}
	for (auto const &key : keys)
	{
		glm::dvec2 const corner = tile_corner(key);
		result.emplace_back(corner - glm::dvec2{m_tile}, corner);
	}
	return result;
}

std::string editor_orthophoto::last_failure() const
{
	std::scoped_lock lock(m_mutex);
	auto const error{m_last_error.empty() ? m_prefetch.state(steady_seconds()).error : m_last_error};
	return error.empty() ? std::string{} : photo_rules::failure_reason(error);
}

editor_orthophoto::statistics editor_orthophoto::stats() const
{
	statistics out;
	out.area_tiles = static_cast<int>(m_area_tiles.size());
	out.requests = requests_made.load();
	out.uploads = m_uploads;
	out.stale = m_stale;
	{
		std::scoped_lock lock(m_mutex);
		out.area = m_prefetch.state(steady_seconds());
		out.area_paused = m_prefetch_paused;
	}
	auto const count = [&](tile const &t) {
		if (t.level > 0 && !t.empty && t.slot.texture != null_handle)
			++out.resident;
		if (t.requested != 0)
			++out.loading;
		else if (t.failures > 0 && t.level == 0)
			++out.failed;
	};
	for (auto const &[key, t] : m_tiles)
		count(t);
	return out;
}

int editor_orthophoto::first_level(tile const &Tile, int const Level)
{
	// a tile showing nothing yet takes the standard image first, from the disk cache at once mostly: the 4K one comes from a slow
	// service a few at a time, the tiles around the camera stayed blank meanwhile though their standard images lay on the disk
	if (Level > standard_pixels && Tile.level < standard_pixels)
		return standard_pixels;
	return Level;
}

bool editor_orthophoto::outside_area(tile_key const &Key) const
{
	return false == m_area.empty() && false == m_area_tiles.contains(Key);
}

int editor_orthophoto::level_for(int Distance, int HiresReach)
{
	// coarser imagery further away keeps the memory use of large radii in check
	if (Distance <= HiresReach)
		return hires_pixels;
	if (Distance <= 3)
		return standard_pixels;
	if (Distance <= 6)
		return standard_pixels / 2;
	return standard_pixels / 4;
}

int editor_orthophoto::hires_reach() const
{
	if (m_config.hires)
		return 1;
	return m_zoom_hires ? 0 : -1;
}

editor_orthophoto::tile_key editor_orthophoto::camera_tile(glm::dvec3 const &Camera) const
{
	double const east = m_config.east - Camera.x;
	double const north = m_config.north + Camera.z;
	return {static_cast<int>(std::floor(east / m_tile)), static_cast<int>(std::floor(north / m_tile))};
}

glm::dvec2 editor_orthophoto::tile_corner(tile_key const &Key) const
{
	// image u runs west->east (towards -x), v north->south (towards -z)
	return {m_config.east - Key.first * m_tile, (Key.second + 1) * m_tile - m_config.north};
}

void editor_orthophoto::start_workers()
{
	if (!m_workers.empty())
		return;
	// a service of the user's is asked fewer things at once than the orthophoto, which has the download of the area to do as well
	for (int i = 0; i < (m_config.service.empty() ? worker_count : 2); ++i)
		m_workers.emplace_back(&editor_orthophoto::worker, this);
}

editor_orthophoto::texture_slot editor_orthophoto::acquire_slot()
{
	if (!m_free_slots.empty())
	{
		texture_slot const slot = m_free_slots.back();
		m_free_slots.pop_back();
		return slot;
	}
	texture_slot slot;
	slot.index = texture_slots++;
	slot.texture = GfxRenderer->Fetch_Texture(slot_name(slot.index), true);
	return slot;
}

void editor_orthophoto::release_tile(tile &Tile)
{
	remove_shape(Tile);
	release_geometry(Tile);
	if (Tile.slot.texture == null_handle)
		return;
	// shrink to a single texel to give the gpu memory back; the slot is reused by the next tile
	std::array<std::uint8_t, 4> const texel{0, 0, 0, 0};
	GfxRenderer->Texture(Tile.slot.texture).update_from_memory(1, 1, texel.data());
	m_free_slots.push_back(Tile.slot);
	Tile.slot = texture_slot{};
}

void editor_orthophoto::schedule(tile_key const &Key, tile &Tile, int Level, std::uint8_t Alpha)
{
	{
		std::scoped_lock lock(m_mutex);
		std::erase_if(m_queue, [&Key](job const &Job) { return Job.key == Key; });
		m_queue.emplace_back(Key, Level, Alpha, source{m_config.year, m_config.hires || m_zoom_hires, m_config.layer, m_tile, m_config.service, m_config.layers}, m_generation.load(), wants_fine(Key));
	}
	Tile.requested = Level;
	Tile.requested_alpha = Alpha;
	m_wakeup.notify_one();
}

bool editor_orthophoto::wants_fine(tile_key const &Key) const
{
	if (false == m_config.hires || false == m_config.layer.empty())
		return false;
	return camera_distance(Key) <= 1 || (m_area_download && m_area_tiles.contains(Key));
}

std::uint8_t editor_orthophoto::texture_alpha() const
{
	// the overlay applies its opacity when drawing, the scene shapes can only take it from the texture
	return m_config.in_scene ? static_cast<std::uint8_t>(std::lround(m_config.opacity * 255.0f)) : 255;
}

std::size_t editor_orthophoto::apply(result &Result, double Now)
{
	if (Result.generation != m_generation.load())
		return 0;
	auto const found{m_tiles.find(Result.key)};
	if (found == m_tiles.end())
		return 0; // left the area in the meantime; the imagery stays in the disk cache
	tile &t = found->second;
	bool const current = (t.requested == Result.level && t.requested_alpha == Result.alpha);
	if (current)
		t.requested = 0;

	if (!Result.ok)
	{
		if (current)
		{
			// tried again later and later, never given up: the service comes back, or the connection does
			++t.failures;
			t.retry_at = Now + photo_rules::retry_delay(t.failures);
		}
		return 0;
	}
	// an image the tile no longer wants, as a 4K one it asked for before the camera moved on, isn't sent to the graphics card: the
	// one wanted now is on its way. A tile showing nothing yet takes it meanwhile
	if (false == current && t.level > 0)
	{
		++m_stale;
		return 0;
	}

	t.failures = 0;
	t.level = Result.level;
	if ((t.alpha < 255) != (Result.alpha < 255))
		t.scene_dirty = true; // the shape moves between the opaque and the translucent pass
	t.alpha = Result.alpha;
	t.empty = Result.empty;
	if (Result.empty)
	{
		release_tile(t);
		return 0;
	}
	if (t.slot.texture == null_handle)
		t.slot = acquire_slot();
	if (t.slot.texture == null_handle)
	{
		t.level = 0;
		return 0;
	}
	// a shape already in the scene shows the new content right away, it refers to the same texture
	GfxRenderer->Texture(t.slot.texture).update_from_memory(Result.width, Result.height, Result.pixels.data());
	++m_uploads;
	return Result.pixels.size();
}

photo_snap::raster editor_orthophoto::grey_patch(glm::dvec2 const &Centre, double const Half)
{
	if (false == m_enabled && false == m_grey_override.has_value())
		return {};
	if (m_grey == nullptr || false == m_grey->reads(m_config))
		m_grey = reader(9);
	m_grey->fixed(m_grey_override);
	return m_grey->patch(Centre, Half, false);
}

std::shared_ptr<editor_orthophoto::grey_reader> editor_orthophoto::reader(std::size_t const Tiles) const
{
	auto result{std::make_shared<grey_reader>(m_config, Tiles)};
	result->fixed(m_grey_override);
	return result;
}

editor_orthophoto::grey_reader::grey_reader(config const &Config, std::size_t const Tiles) : m_config{Config}, m_most{Tiles} {}

editor_orthophoto::grey_reader::~grey_reader()
{
	m_stop = true;
	m_loading.clear(); // waited for
}

bool editor_orthophoto::grey_reader::reads(config const &Config) const
{
	return m_config.north == Config.north && m_config.east == Config.east && m_config.year == Config.year && m_config.service == Config.service && m_config.layers == Config.layers && m_config.layer == Config.layer;
}

std::shared_ptr<editor_orthophoto::grey_reader::picture> editor_orthophoto::grey_reader::read(key const &Key) const
{
	stbi_set_flip_vertically_on_load_thread(0);
	http_client client;
	stop_check const stopping = [this]() { return m_stop.load(); };
	image photo;
	std::string error;
	bool empty{false};
	auto result{std::make_shared<picture>()};
	tile_request const request{Key.first, Key.second, hires_pixels, m_config.year, true, {}, tile_size};
	auto const ok{m_config.service.empty() ? load_tile(client, request, photo, empty, error, stopping, stopping) : load_service(client, m_config, request, photo, empty, error, stopping)};
	if (ok && false == empty && photo.width > 0 && photo.width == photo.height)
	{
		result->grey = grey_of(photo);
		result->size = photo.width;
	}
	return result;
}

void editor_orthophoto::grey_reader::keep(key const &Key, std::shared_ptr<picture> const &Picture)
{
	std::scoped_lock lock(m_mutex);
	Picture->used = ++m_use;
	m_pictures[Key] = Picture;
	m_asked.erase(Key);
	while (m_pictures.size() > m_most)
		m_pictures.erase(std::ranges::min_element(m_pictures, {}, [](auto const &Entry) { return Entry.second->used; }));
}

std::shared_ptr<editor_orthophoto::grey_reader::picture const> editor_orthophoto::grey_reader::get(key const &Key, bool const Wait)
{
	std::promise<std::shared_ptr<picture const>> reading;
	std::shared_future<std::shared_ptr<picture const>> read_by_another;
	{
		std::scoped_lock lock(m_mutex);
		if (auto const found{m_pictures.find(Key)}; found != m_pictures.end())
		{
			found->second->used = ++m_use;
			return found->second;
		}
		if (false == Wait)
		{
			// a tile or two at a time, each on a thread of its own
			if (m_asked.size() < 2 && m_asked.insert(Key).second)
			{
				std::erase_if(m_loading, [](std::future<void> const &One) { return One.wait_for(std::chrono::seconds{0}) == std::future_status::ready; });
				m_loading.push_back(std::async(std::launch::async, [this, Key]() { keep(Key, read(Key)); }));
			}
			return nullptr;
		}
		if (auto const found{m_reading.find(Key)}; found != m_reading.end())
			read_by_another = found->second;
		else
			m_reading[Key] = reading.get_future().share();
	}
	if (read_by_another.valid())
		return read_by_another.get();
	auto const picture{read(Key)};
	keep(Key, picture);
	{
		std::scoped_lock lock(m_mutex);
		m_reading.erase(Key);
	}
	reading.set_value(picture);
	return picture;
}

photo_snap::raster editor_orthophoto::grey_reader::patch(glm::dvec2 const &Centre, double const Half, bool const Wait)
{
	photo_snap::raster patch;
	if (m_fixed.has_value())
	{
		// the photo of the self-test, cut to the patch asked for
		auto const &photo{*m_fixed};
		patch.step = photo.step;
		auto const first{glm::max(glm::ivec2{0}, glm::ivec2{glm::floor((Centre - glm::dvec2{Half} - photo.origin) / photo.step)})};
		auto const last{glm::min(glm::ivec2{photo.width - 1, photo.height - 1}, glm::ivec2{glm::ceil((Centre + glm::dvec2{Half} - photo.origin) / photo.step)})};
		if (last.x <= first.x || last.y <= first.y)
			return {};
		patch.origin = photo.origin + glm::dvec2{first} * photo.step;
		patch.width = last.x - first.x + 1;
		patch.height = last.y - first.y + 1;
		patch.values.resize(static_cast<std::size_t>(patch.width) * patch.height);
		for (int row = 0; row < patch.height; ++row)
			for (int column = 0; column < patch.width; ++column)
				patch.at(column, row) = photo.values[static_cast<std::size_t>(first.y + row) * photo.width + first.x + column];
		return patch;
	}
	glm::dvec2 const puwg{m_config.east - Centre.x, m_config.north + Centre.y};
	auto const tile_of = [](double const Easting, double const Northing) { return key{static_cast<int>(std::floor(Easting / tile_size)), static_cast<int>(std::floor(Northing / tile_size))}; };
	auto const middle{get(tile_of(puwg.x, puwg.y), Wait)};
	if (middle == nullptr || middle->size <= 0)
		return patch;
	auto const pixel{tile_size / middle->size};
	auto const reach{static_cast<long long>(std::ceil(Half / pixel))};
	// the pixels of the world at that size counted from easting and northing 0, the patch around the one under the point: its columns
	// to the west (the world's x), its rows to the north (the world's z)
	auto const east0{static_cast<long long>(std::floor(puwg.x / pixel)) + reach};
	auto const north0{static_cast<long long>(std::floor(puwg.y / pixel)) - reach};
	patch.step = pixel;
	patch.width = static_cast<int>(2 * reach + 1);
	patch.height = patch.width;
	patch.origin = {m_config.east - (static_cast<double>(east0) + 0.5) * pixel, (static_cast<double>(north0) + 0.5) * pixel - m_config.north};
	patch.values.assign(static_cast<std::size_t>(patch.width) * patch.height, std::numeric_limits<float>::quiet_NaN());
	// at most four tiles of the patch
	std::map<key, std::shared_ptr<picture const>> pictures;
	for (int row = 0; row < patch.height; ++row)
	{
		auto const northing{(static_cast<double>(north0 + row) + 0.5) * pixel};
		key last_key{std::numeric_limits<int>::min(), 0};
		picture const *last{nullptr};
		for (int column = 0; column < patch.width; ++column)
		{
			auto const easting{(static_cast<double>(east0 - column) + 0.5) * pixel};
			if (auto const at{tile_of(easting, northing)}; at != last_key)
			{
				last_key = at;
				auto found{pictures.find(at)};
				if (found == pictures.end())
					found = pictures.try_emplace(at, get(at, Wait)).first;
				last = found->second != nullptr && found->second->size > 0 ? found->second.get() : nullptr;
			}
			if (last == nullptr)
				continue;
			// the pixel of that tile's image under the point: at its own size, which may be another
			auto const own{tile_size / last->size};
			auto const c{static_cast<int>(std::floor((easting - last_key.first * tile_size) / own))};
			auto const r{static_cast<int>(std::floor(((last_key.second + 1) * tile_size - northing) / own))};
			if (c >= 0 && r >= 0 && c < last->size && r < last->size)
				patch.at(column, row) = last->grey[static_cast<std::size_t>(r) * last->size + c];
		}
	}
	return patch;
}

std::pair<std::size_t, std::size_t> editor_orthophoto::grounded() const
{
	std::pair<std::size_t, std::size_t> result{0, 0};
	for (auto const &[key, t] : m_tiles)
		if (t.grounded && false == t.heights.empty())
		{
			++result.first;
			if (t.guessed)
				++result.second;
		}
	return result;
}

std::vector<std::pair<glm::dvec2, glm::dvec2>> editor_orthophoto::waiting() const
{
	std::vector<std::pair<glm::dvec2, glm::dvec2>> result;
	if (false == m_enabled)
		return result;
	for (auto const &[entryFirst, entrySecond] : m_tiles)
		if (entrySecond.level == 0 && entrySecond.requested > 0 && false == entrySecond.empty)
		{
			glm::dvec2 const corner = tile_corner(entryFirst);
			result.emplace_back(corner - glm::dvec2{tile_size}, corner);
		}
	return result;
}

std::vector<editor_orthophoto::area_square> editor_orthophoto::area_failed() const
{
	std::vector<tile_key> failed;
	{
		std::scoped_lock lock(m_mutex);
		failed = m_prefetch.failed();
	}
	std::vector<area_square> result;
	for (auto const &[ix, iy] : failed)
	{
		// the north-western corner, of the tiles of the photos whatever the layer shown
		auto const corner{to_world({ix * tile_size, (iy + 1) * tile_size})};
		result.emplace_back(corner - glm::dvec2{tile_size}, corner);
	}
	return result;
}

bool editor_orthophoto::sampled_height(tile_key const &Own, double const X, double const Z, float &Height) const
{
	auto const key{camera_tile({X, 0.0, Z})};
	if (key == Own)
		return false;
	auto const found{m_tiles.find(key)};
	if (found == m_tiles.end() || !found->second.grounded || found->second.guessed || found->second.heights.empty())
		return false;
	auto const &heights{found->second.heights};
	int constexpr samples{ground_grid + 1};
	double constexpr step{tile_size / ground_grid};
	glm::dvec2 const corner = tile_corner(key);
	auto const u{std::clamp((corner.x - X) / step, 0.0, static_cast<double>(ground_grid))};
	auto const v{std::clamp((corner.y - Z) / step, 0.0, static_cast<double>(ground_grid))};
	auto const i{std::min(static_cast<int>(u), ground_grid - 1)};
	auto const j{std::min(static_cast<int>(v), ground_grid - 1)};
	auto const at = [&](int const I, int const J) { return static_cast<double>(heights[static_cast<std::size_t>(J) * samples + I]); };
	auto const fu{u - i};
	auto const fv{v - j};
	Height = static_cast<float>((at(i, j) * (1.0 - fu) + at(i + 1, j) * fu) * (1.0 - fv) + (at(i, j + 1) * (1.0 - fu) + at(i + 1, j + 1) * fu) * fv);
	return true;
}

namespace
{

int constexpr samples{ground_grid + 1};

// the heights of the points of a tile being gathered: rows north->south, columns west->east
struct HeightGrid
{
	glm::dvec2 corner; // north-west
	double step;
	std::vector<float> heights = std::vector<float>(static_cast<std::size_t>(samples) * samples, no_height);

	float &at(int const I, int const J) { return heights[static_cast<std::size_t>(J) * samples + I]; }
	double x(int const I) const { return corner.x - I * step; }
	double z(int const J) const { return corner.y - J * step; }
	std::size_t missing() const { return std::ranges::count(heights, no_height); }
	bool none() const { return missing() == heights.size(); }
	template <typename Query_> void ask(Query_ const &Query);
	void raise(editor_orthophoto::world_triangle const &Triangle);
	std::size_t fillBeside();
	void spread();
};

// the points the query answers
template <typename Query_> void HeightGrid::ask(Query_ const &Query)
{
	for (int j = 0; j < samples; ++j)
		for (int i = 0; i < samples; ++i)
			if (double y; Query(x(i), z(j), y))
				at(i, j) = static_cast<float>(y);
}

// heightfield samples under the (whole) triangle, the highest surface wins
void HeightGrid::raise(editor_orthophoto::world_triangle const &Triangle)
{
	auto const &[a, b, c] {Triangle};
	double const xlo = std::min({a.x, b.x, c.x});
	double const xhi = std::max({a.x, b.x, c.x});
	double const zlo = std::min({a.z, b.z, c.z});
	double const zhi = std::max({a.z, b.z, c.z});
	int const i0 = std::clamp(static_cast<int>(std::ceil((corner.x - xhi) / step)), 0, samples - 1);
	int const i1 = std::clamp(static_cast<int>(std::floor((corner.x - xlo) / step)), 0, samples - 1);
	int const j0 = std::clamp(static_cast<int>(std::ceil((corner.y - zhi) / step)), 0, samples - 1);
	int const j1 = std::clamp(static_cast<int>(std::floor((corner.y - zlo) / step)), 0, samples - 1);
	for (int j = j0; j <= j1; ++j)
		for (int i = i0; i <= i1; ++i)
		{
			double y;
			if (triangle_height(a, b, c, x(i), z(j), y))
			{
				float &sample = at(i, j);
				sample = std::max(sample, static_cast<float>(y));
			}
		}
}

// the average of the neighbours of a point which have a height, no_height when none has
float neighboursMean(HeightGrid &Grid, int const I, int const J)
{
	double sum{0.0};
	int found{0};
	std::array<std::array<int, 2>, 4> constexpr offsets{{{-1, 0}, {1, 0}, {0, -1}, {0, 1}}};
	for (auto const &offset : offsets)
	{
		int const x = I + offset[0];
		int const y = J + offset[1];
		if (x < 0 || y < 0 || x >= samples || y >= samples)
			continue;
		float const neighbour = Grid.at(x, y);
		if (neighbour == no_height)
			continue;
		sum += neighbour;
		++found;
	}
	return found > 0 ? static_cast<float>(sum / found) : no_height;
}

// the points of the holes with a neighbour which has a height take the average of theirs; returns how many did
std::size_t HeightGrid::fillBeside()
{
	std::size_t filled{0};
	std::vector<float> next = heights;
	for (int j = 0; j < samples; ++j)
		for (int i = 0; i < samples; ++i)
		{
			if (at(i, j) != no_height)
				continue;
			auto const mean{neighboursMean(*this, i, j)};
			if (mean == no_height)
				continue;
			next[static_cast<std::size_t>(j) * samples + i] = mean;
			++filled;
		}
	heights.swap(next);
	return filled;
}

// holes (places without ground) take the average of their neighbours, spreading inwards
void HeightGrid::spread()
{
	auto left{missing()};
	while (left > 0)
		left -= fillBeside();
}

// the triangle facing up, with the winding the editor terrain uses; false for walls and the like, which don't receive the imagery
bool faceUp(editor_orthophoto::world_triangle &Triangle)
{
	auto &[a, b, c] {Triangle};
	glm::dvec3 normal = glm::cross(b - a, c - a);
	if (normal.y < 0.0)
	{
		std::swap(b, c);
		normal = -normal;
	}
	double const length = glm::length(normal);
	return false == (length < 1e-9 || normal.y / length < steepest_ground);
}

// the part of the triangle within the tile added to its surface
void addClipped(std::vector<glm::dvec3> &Surface, editor_orthophoto::world_triangle const &Triangle, glm::dvec2 const &Min, glm::dvec2 const &Max)
{
	std::array<glm::dvec3, 8> polygon{Triangle[0], Triangle[1], Triangle[2]};
	std::array<glm::dvec3, 8> scratch;
	int count = clip_xz(polygon.data(), 3, scratch.data(), 0, Max.x, true);
	count = clip_xz(scratch.data(), count, polygon.data(), 0, Min.x, false);
	count = clip_xz(polygon.data(), count, scratch.data(), 2, Max.y, true);
	count = clip_xz(scratch.data(), count, polygon.data(), 2, Min.y, false);
	for (int k = 1; k + 1 < count; ++k)
	{
		Surface.push_back(polygon[0]);
		Surface.push_back(polygon[k]);
		Surface.push_back(polygon[k + 1]);
	}
}

// how far a point of the edge of a tile is moved out of it, to lie on the tile beside
double outwardOf(int const Index)
{
	double constexpr outward{0.01};
	if (Index == 0)
		return outward;
	return Index == ground_grid ? -outward : 0.0;
}

} // namespace

// the points the ground didn't answer
std::vector<std::uint16_t> editor_orthophoto::unanswered_points(std::vector<float> const &Heights, glm::dvec2 const &Corner, bool const Surface) const
{
	std::vector<std::uint16_t> unanswered;
	double const step{m_tile / ground_grid};
	auto const columns{static_cast<std::size_t>(samples)};
	for (std::size_t index = 0; index < Heights.size(); ++index)
	{
		if (Heights[index] != no_height)
			continue;
		// in the scene the heights come from the triangles, and a steep spot (a wall, a quarry face) gives none: where the heightmap
		// terrain answers the point, its ground is there already, and ground_came() would find it again on every chunk that comes
		if (double y; Surface && m_height && m_height(Corner.x - static_cast<double>(index % columns) * step, Corner.y - static_cast<double>(index / columns) * step, y))
			continue;
		unanswered.push_back(static_cast<std::uint16_t>(index));
	}
	return unanswered;
}

// the heights of the tiles beside along the edges of the tile
void editor_orthophoto::borrow_heights(tile_key const &Key, glm::dvec2 const &Corner, std::vector<float> &Heights) const
{
	double const step{m_tile / ground_grid};
	for (int j = 0; j < samples; ++j)
		for (int i = 0; i < samples; ++i)
		{
			if (i != 0 && i != ground_grid && j != 0 && j != ground_grid)
				continue;
			auto const x{Corner.x - i * step + outwardOf(i)};
			auto const z{Corner.y - j * step + outwardOf(j)};
			if (float y; sampled_height(Key, x, z, y))
				Heights[static_cast<std::size_t>(j) * samples + i] = y;
		}
}

void editor_orthophoto::sample_ground(tile_key const &Key, tile &Tile)
{
	Tile.grounded = true;
	Tile.guessed = false;
	Tile.flat.reset();
	Tile.scene_dirty = true;
	Tile.heights.clear();
	Tile.surface.clear();
	Tile.unanswered.clear();

	glm::dvec2 const corner = tile_corner(Key);
	glm::dvec2 const tileMin(corner.x - m_tile, corner.y - m_tile);
	glm::dvec2 const tileMax(corner.x, corner.y);
	// the clipped surface is drawn only by the geometry in the scene. the overlay needs just the heights, and the heightmap
	// terrain gives these straight away: its triangles (hundreds of thousands in a tile) aren't gathered for it
	bool const surface = m_config.in_scene || !m_height;
	std::vector<world_triangle> triangles;
	m_ground(tileMin, tileMax, surface, triangles);

	HeightGrid grid{corner, m_tile / ground_grid};
	if (!surface)
		grid.ask(m_height);

	for (auto &triangle : triangles)
	{
		if (!faceUp(triangle))
			continue;
		if (surface)
			addClipped(Tile.surface, triangle, tileMin, tileMax);
		grid.raise(triangle);
	}

	// the points the ground didn't answer: the ground coming there later (the terrain loaded after the imagery, which comes from the
	// disk cache at once) has the tile sampled again, rather than left at the heights filled in or guessed now
	Tile.unanswered = unanswered_points(grid.heights, corner, surface);

	if (grid.none())
	{
		// no ground at all yet: the heights of the terrain model it waits for, else those of the tiles beside along its edges
		if (m_guess)
			grid.ask(m_guess);
		if (grid.none())
			borrow_heights(Key, corner, grid.heights);
		// nothing to go by yet: the tile lies flat at the height of the ground found last, or of the layer before any was, and is
		// sampled again when something comes
		Tile.guessed = true;
		if (grid.none())
		{
			Tile.flat = m_known_height;
			return;
		}
	}
	grid.spread();
	Tile.heights = std::move(grid.heights);
	auto const [lowest, highest]{std::ranges::minmax_element(Tile.heights)};
	Tile.height_min = *lowest;
	Tile.height_max = *highest;
	m_known_height = 0.5f * (Tile.height_min + Tile.height_max);
}

void editor_orthophoto::remove_shape(tile &Tile) const
{
	if (Tile.section == nullptr)
		return;
	if (m_region == simulation::Region)
	{
		auto &shapes = (Tile.cell != nullptr ? Tile.cell->m_shapestranslucent : Tile.section->m_shapes);
		auto const found = std::ranges::find_if(shapes, [&Tile](scene::shape_node const &Shape) {
			auto const &geometry = Shape.data().geometry;
			return geometry.bank == Tile.geometry.bank && geometry.chunk == Tile.geometry.chunk;
		});
		if (found != shapes.end())
			shapes.erase(found);
	}
	Tile.section = nullptr;
	Tile.cell = nullptr;
}

void editor_orthophoto::release_geometry(tile &Tile)
{
	// the chunk stays in the bank and is reused by a tile needing the same capacity
	if (Tile.geometry.chunk != 0)
		m_free_chunks.emplace(Tile.capacity, Tile.geometry);
	Tile.geometry = gfx::geometry_handle{0, 0};
	Tile.capacity = 0;
}

// the vertices put into the chunk of the tile, one freed by another tile of the same capacity or a new one; false when there's none
bool editor_orthophoto::store_geometry(gfx::vertex_array &Vertices, tile &Tile)
{
	auto const capacity{Vertices.size()};
	gfx::userdata_array userdata;

	if (Tile.geometry.chunk != 0 && Tile.capacity != capacity)
		release_geometry(Tile);
	if (Tile.geometry.chunk == 0)
	{
		auto const reusable = m_free_chunks.find(capacity);
		if (reusable != m_free_chunks.end())
		{
			Tile.geometry = reusable->second;
			Tile.capacity = capacity;
			m_free_chunks.erase(reusable);
		}
	}
	if (Tile.geometry.chunk != 0)
	{
		GfxRenderer->Replace(Vertices, userdata, Tile.geometry, GL_TRIANGLES);
		return true;
	}
	auto const bank = GfxRenderer->Create_Bank();
	scene_banks.push_back(bank.bank);
	Tile.geometry = GfxRenderer->Insert(Vertices, userdata, bank, GL_TRIANGLES);
	Tile.capacity = capacity;
	if (Tile.geometry.chunk != 0)
		return true;
	Tile.capacity = 0;
	return false;
}

void editor_orthophoto::build_shape(tile_key const &Key, tile &Tile)
{
	remove_shape(Tile);
	Tile.scene_dirty = false;
	if (Tile.level == 0 || Tile.empty || Tile.slot.texture == null_handle || simulation::Region == nullptr)
		return;
	if (Tile.slot.material == null_handle)
		Tile.slot.material = GfxRenderer->Fetch_Material(slot_name(Tile.slot.index), true);

	glm::dvec2 const corner = tile_corner(Key);
	bool const draped = m_config.drape && !Tile.surface.empty();
	auto const uv_of = [&](glm::dvec3 const &Point) { return glm::vec2((corner.x - Point.x) / m_tile, (corner.y - Point.z) / m_tile); };

	std::vector<world_vertex> vertices;
	auto const add = [&](glm::dvec3 const &Point, double Lift) {
		world_vertex vertex;
		vertex.position = Point + glm::dvec3(0.0, Lift, 0.0);
		vertex.texture = uv_of(Point);
		// smooth normals from the heightfield, the clipped triangles alone would look faceted
		vertex.normal = (draped && !Tile.heights.empty()) ? heights_normal(Tile.heights, vertex.texture.x, vertex.texture.y, m_tile) : glm::vec3(0.0f, 1.0f, 0.0f);
		vertices.push_back(vertex);
	};
	double ylo;
	double yhi;
	if (draped)
	{
		vertices.reserve(Tile.surface.size());
		for (auto const &point : Tile.surface)
			add(point, m_config.lift);
		ylo = Tile.height_min;
		yhi = Tile.height_max + m_config.lift;
	}
	else
	{
		// flat quad at the layer height, or at the height of the ground found last where there's none yet under it, triangles facing
		// up like the draped surface
		double const y = (m_config.drape && Tile.flat.has_value()) ? *Tile.flat : m_config.height;
		glm::dvec3 const nw(corner.x, y, corner.y);
		glm::dvec3 const ne(corner.x - m_tile, y, corner.y);
		glm::dvec3 const sw(corner.x, y, corner.y - m_tile);
		glm::dvec3 const se(corner.x - m_tile, y, corner.y - m_tile);
		for (auto const &point : {nw, sw, ne, se, ne, sw})
			add(point, 0.0);
		yhi = y;
		ylo = yhi;
	}

	glm::dvec3 const centre(corner.x - m_tile * 0.5, (ylo + yhi) * 0.5, corner.y - m_tile * 0.5);
	scene::basic_section &section = simulation::Region->section(centre);
	section.create_geometry(); // existing section geometry has to be in place before we add ours (idempotent)
	// opaque imagery goes with the section geometry; translucent one has to be drawn in the translucent pass,
	// which only covers the cells. shapes are drawn relative to the centre of their container
	bool const translucent = (Tile.alpha < 255);
	scene::basic_cell *cell = translucent ? &section.cell(centre) : nullptr;
	glm::dvec3 const origin = translucent ? cell->m_area.center : section.m_area.center;

	// chunks are padded to a few fixed sizes (whole triangles), so ones freed by other tiles can be refilled in place
	std::size_t capacity{6};
	while (capacity < vertices.size())
		capacity *= 2;
	gfx::vertex_array gpuvertices;
	gpuvertices.reserve(capacity);
	for (auto const &vertex : vertices)
		gpuvertices.emplace_back(gfx::basic_vertex::convert(vertex, origin));
	world_vertex padding; // degenerate triangles at the origin
	padding.position = origin;
	padding.normal = glm::vec3(0.0f, 1.0f, 0.0f);
	padding.texture = glm::vec2(0.0f);
	gpuvertices.resize(capacity, gfx::basic_vertex::convert(padding, origin));
	if (!store_geometry(gpuvertices, Tile))
		return;

	// the shape gets just two bounding vertices: they give it its area, and leave no triangles behind for
	// code which reads the source vertices of the section shapes (e.g. snapping nodes to the ground)
	std::vector bounds(2, padding);
	bounds[0].position = glm::dvec3(corner.x - m_tile, ylo, corner.y - m_tile);
	bounds[1].position = glm::dvec3(corner.x, yhi, corner.y);
	scene::shape_node shape;
	shape.make_terrain(Tile.slot.material, std::move(bounds), origin);
	// laid on the ground it's a copy of the ground's own triangles: the lift alone loses to the depth buffer further away
	shape.decal(draped);
	shape.geometry(Tile.geometry);
	// extend the bounds of the containers so the tile isn't culled at its edges
	double const reach = glm::length(glm::dvec3(m_tile * 0.5, (yhi - ylo) * 0.5, m_tile * 0.5));
	section.m_area.radius = std::max(section.m_area.radius, static_cast<float>(glm::length(section.m_area.center - centre) + reach));
	if (cell != nullptr)
	{
		cell->m_shapestranslucent.emplace_back(std::move(shape));
		cell->m_area.radius = std::max(cell->m_area.radius, static_cast<float>(glm::length(cell->m_area.center - centre) + reach));
		cell->m_active = true; // the renderer skips cells which held nothing so far
	}
	else
	{
		section.m_shapes.emplace_back(std::move(shape));
	}

	Tile.section = &section;
	Tile.cell = cell;
	m_region = simulation::Region;
}

void editor_orthophoto::update_scene()
{
	if (m_region != simulation::Region)
	{
		// another scenery was loaded: the sections holding our shapes are gone, forget them without touching
		for (auto &[key, t] : m_tiles)
			t.section = nullptr;
		m_region = simulation::Region;
	}
	if (!m_config.in_scene)
	{
		detach_scene();
		return;
	}
	if (simulation::Region == nullptr)
		return;

	// vertices handed to the renderer per frame; at least one tile goes in every frame however large it is
	std::size_t constexpr vertex_budget_scene{256u * 1024u};
	std::size_t built{0};
	for (auto &[entryFirst, entrySecond] : m_tiles)
	{
		tile &t = entrySecond;
		if (t.section != nullptr && !t.scene_dirty)
			continue;
		if (t.level == 0 || t.empty)
			continue;
		if (m_config.drape && !t.grounded && m_ground)
			continue; // wait for the ground fit; a shape already in place stays until then
		build_shape(entryFirst, t);
		built += std::max<std::size_t>(t.capacity, 1);
		if (built >= vertex_budget_scene)
			break; // the rest next frame
	}
}

// finished work, within a per-frame upload budget
void editor_orthophoto::take_results(double const Now)
{
	std::size_t uploaded{0};
	while (uploaded < upload_budget)
	{
		result done;
		{
			std::scoped_lock lock(m_mutex);
			// a 4K tile only in a frame of its own: two in one frame would stall it twice as long
			if (m_done.empty() || (uploaded > 0 && m_done.front().pixels.size() > upload_budget))
				break;
			done = std::move(m_done.front());
			m_done.pop_front();
		}
		if (m_enabled)
			uploaded += apply(done, Now);
	}
}

int editor_orthophoto::camera_distance(tile_key const &Key) const
{
	return std::max(std::abs(Key.first - m_camera_tile.first), std::abs(Key.second - m_camera_tile.second));
}

// opacity of the scene shapes: the tiles are read again with the new alpha once the slider stops moving
void editor_orthophoto::settle_alpha(double const Now)
{
	if (std::uint8_t const alpha = texture_alpha(); alpha != m_alpha_pending)
	{
		m_alpha_pending = alpha;
		m_alpha_changed = Now;
	}
	if (m_alpha != m_alpha_pending && Now - m_alpha_changed > 0.3)
		m_alpha = m_alpha_pending;
}

// the tiles which left the area around the camera
void editor_orthophoto::evict_tiles()
{
	int const radius = m_config.radius;
	bool evicted{false};
	for (auto it = m_tiles.begin(); it != m_tiles.end();)
	{
		if (camera_distance(it->first) > radius)
		{
			release_tile(it->second);
			it = m_tiles.erase(it);
			evicted = true;
		}
		else
			++it;
	}
	if (evicted)
	{
		std::scoped_lock lock(m_mutex);
		std::erase_if(m_queue, [this, radius](job const &Job) { return camera_distance(Job.key) > radius; });
	}
}

// the imagery of a tile asked for if it needs (different) one
void editor_orthophoto::request_tile(tile_key const &Key, double const Now)
{
	// outside the download area: nothing asked for, nothing shown (a map layer of the foreign sources has tiles of its own, the area
	// doesn't hold them back)
	if (m_config.layer.empty() && outside_area(Key))
	{
		if (auto const found{m_tiles.find(Key)}; found != m_tiles.end())
		{
			release_tile(found->second);
			m_tiles.erase(found);
		}
		return;
	}
	// laid out at once, whether its ground has come or not: it lies flat till it does, then goes onto it
	tile &t = m_tiles[Key];
	if (m_config.layer.empty() && !in_service_area(Key.first, Key.second) && !foreign_area(Key.first, Key.second))
		t.empty = true;
	int level = level_for(camera_distance(Key), hires_reach());
	// the larger tiles of a map layer get larger textures, so a metre of them has as many pixels as before (up to twice)
	if (false == m_config.layer.empty() && m_tile > tile_size)
		level = std::min(hires_pixels, level * 2);
	level = first_level(t, level);
	if (t.empty || (t.level == level && t.alpha == m_alpha) || (t.requested == level && t.requested_alpha == m_alpha) || Now < t.retry_at)
		return;
	schedule(Key, t, level, m_alpha);
}

// the tile nearest to the camera whose ground wasn't sampled yet, the end when there's none
std::map<editor_orthophoto::tile_key, editor_orthophoto::tile>::iterator editor_orthophoto::nearest_ungrounded()
{
	auto nearest{m_tiles.end()};
	int nearestdistance{INT_MAX};
	for (auto it{m_tiles.begin()}; it != m_tiles.end(); ++it)
	{
		if (it->second.grounded || it->second.empty)
			continue;
		if (int const d = camera_distance(it->first); d < nearestdistance)
		{
			nearestdistance = d;
			nearest = it;
		}
	}
	return nearest;
}

void editor_orthophoto::update(glm::dvec3 const &Camera)
{
	double const now = steady_seconds();

	// finished work first
	take_results(now);

	// the download of the area goes by the camera also while the layer isn't shown
	tile_key const centre = camera_tile(Camera);
	m_camera_tile = centre;
	{
		auto const at{to_puwg({Camera.x, Camera.z}) / tile_size};
		std::scoped_lock lock(m_mutex);
		m_focus = centre;
		m_area_focus = {static_cast<int>(std::floor(at.x)), static_cast<int>(std::floor(at.y))};
	}
	if (!m_enabled)
		return;
	int const radius = m_config.radius;
	settle_alpha(now);
	evict_tiles();

	// tiles which need (different) imagery
	for (int dy = -radius; dy <= radius; ++dy)
		for (int dx = -radius; dx <= radius; ++dx)
			request_tile({centre.first + dx, centre.second + dy}, now);

	// ground fit, nearest first, as many tiles a frame as 4 ms let walk the scene geometry, one at least: a tile not fitted yet lies
	// at the height of the layer, under the terrain of a scenery high above it, as if it hadn't come
	if (m_config.drape && m_ground && simulation::Region != nullptr)
	{
		auto const until{now + 0.004};
		auto nearest{nearest_ungrounded()};
		while (nearest != m_tiles.end())
		{
			sample_ground(nearest->first, nearest->second);
			if (steady_seconds() >= until)
				break;
			nearest = nearest_ungrounded();
		}
	}

	update_scene();
}

// the nearest tile first, of the ones no other worker is on; none while enough workers are on tiles around the camera
// NOTE: called with m_mutex held
std::deque<editor_orthophoto::job>::iterator editor_orthophoto::nearest_job()
{
	auto best = m_queue.end();
	if (m_running.size() >= static_cast<std::size_t>(worker_count))
		return best;
	long long bestdistance = LLONG_MAX;
	for (auto it = m_queue.begin(); it != m_queue.end(); ++it)
	{
		// a 4K image is 64 MB decoded: that many at most at once, the standard tiles by all the workers
		if (m_running.contains(it->key) || (it->level >= hires_pixels && m_running_hires >= camera_workers))
			continue;
		long long const dx = it->key.first - m_focus.first;
		long long const dy = it->key.second - m_focus.second;
		// the tiles hurried (Ctrl+~) before all the others, the nearest of them first
		long long const d = dx * dx + dy * dy - (m_urgent.contains(it->key) ? (1LL << 40) : 0LL);
		if (d < bestdistance)
		{
			bestdistance = d;
			best = it;
		}
	}
	return best;
}

// under m_mutex
bool editor_orthophoto::area_ready() const
{
	return false == m_prefetch_paused && m_prefetch_workers < area_workers && m_prefetch.ready(steady_seconds());
}

// waits for a job: a tile around the camera, or some of the area to put into the disk cache where none of these waits.
// false: the end of the work
bool editor_orthophoto::next_job(job &Current, editor_download::ticket &Area, source &AreaSource)
{
	std::unique_lock lock(m_mutex);
	Area.squares.clear();
	while (false == m_stop.load())
	{
		if (auto const best{nearest_job()}; best != m_queue.end())
		{
			Current = *best;
			m_queue.erase(best);
			m_urgent.erase(Current.key);
			m_running.insert(Current.key);
			if (Current.level >= hires_pixels)
				++m_running_hires;
			return true;
		}
		if (area_ready())
			Area = m_prefetch.take(m_area_focus, area_block, steady_seconds());
		if (false == Area.squares.empty())
		{
			AreaSource = m_prefetch_source;
			++m_prefetch_workers;
			return true;
		}
		// looked at every second also with nobody waking it: the tiles of the area which failed come up again with time
		m_wakeup.wait_for(lock, std::chrono::seconds(1));
	}
	return false;
}

void editor_orthophoto::fetch_area(http_client &Client, editor_download::ticket const &Ticket, source const &Source)
{
	// given up as soon as another area is drawn, or none is to be downloaded any more
	stop_check const stop = [this, &Ticket]() {
		if (m_stop.load())
			return true;
		std::scoped_lock lock{m_mutex};
		return Ticket.generation != m_prefetch.generation();
	};
	std::vector<tile_request> tiles;
	for (auto const &[ix, iy] : Ticket.squares)
		tiles.push_back({.ix = ix, .iy = iy, .year = Source.year, .hires = Source.hires, .fine = Source.hires});
	std::string error;
	// what one request brings for all of them first: which of them the 4K product covers, and the standard images of the others. A
	// probe which doesn't come this way is asked for with its tile
	auto const missing{prefetch_missing(Client, tiles, stop)};
	auto const report = [this, &Ticket, &error](tile_request const &Tile, bool const Ok) {
		std::scoped_lock lock{m_mutex};
		m_prefetch.report(Ticket, {Tile.ix, Tile.iy}, Ok ? editor_download::outcome::stored : editor_download::outcome::failed, steady_seconds(), error);
	};
	auto const request_failed = [this, &Ticket]() {
		std::scoped_lock lock{m_mutex};
		m_prefetch.request_failed(Ticket, steady_seconds());
	};
	if (missing.size() > 1 && false == prefetch_block(Client, missing, error, stop))
	{
		if (stop())
			return;
		ErrorLog(std::format("Editor orthophoto: tiles from {}_{} of the download area failed: {}", missing.front().iy, missing.front().ix, error));
		for (auto const &tile : missing)
			report(tile, false);
		request_failed();
		std::erase_if(tiles, [&missing](tile_request const &Tile) { return std::ranges::any_of(missing, [&Tile](tile_request const &Other) { return Other.ix == Tile.ix && Other.iy == Tile.iy; }); });
	}
	for (auto const &tile : tiles)
	{
		error.clear();
		auto const ok{prefetch_tile(Client, tile, error, stop)};
		if (stop())
			return;
		report(tile, ok);
		if (ok)
			continue;
		ErrorLog(std::format("Editor orthophoto: tile {}_{} of the download area failed: {}", tile.iy, tile.ix, error));
		request_failed();
	}
}

void editor_orthophoto::load(editor_http::client &Client, job const &Current, std::function<bool()> const &Stopping)
{
	result out;
	out.key = Current.key;
	out.level = Current.level;
	out.generation = Current.generation;
	out.alpha = Current.alpha;

	image picture;
	std::string error;
	tile_request const request{Current.key.first, Current.key.second, Current.level, Current.src.year, Current.src.hires, Current.src.layer, Current.src.tile, Current.fine};
	// a job of the same tile queued since: the tile wants another image now
	stop_check const superseded = [this, &Current]() {
		std::scoped_lock lock(m_mutex);
		return std::ranges::any_of(m_queue, [&Current](job const &Job) { return Job.key == Current.key; });
	};
	if (Current.src.service.empty())
		out.ok = load_tile(Client, request, picture, out.empty, error, Stopping, superseded);
	else
	{
		config service;
		service.service = Current.src.service;
		service.layers = Current.src.layers;
		out.ok = load_service(Client, service, request, picture, out.empty, error, Stopping);
	}
	if (m_stop)
		return;
	if (!out.ok && error != "superseded")
	{
		ErrorLog(std::format("Editor orthophoto: tile {}_{} failed: {}", Current.key.second, Current.key.first, error));
		if (error != "cancelled")
		{
			std::scoped_lock lock(m_mutex);
			m_last_error = error;
		}
	}
	if (out.ok && Current.alpha < 255)
		for (std::size_t i = 3; i < picture.rgba.size(); i += 4)
			picture.rgba[i] = static_cast<std::uint8_t>((picture.rgba[i] * Current.alpha + 127u) / 255u);
	out.width = picture.width;
	out.height = picture.height;
	out.pixels = std::move(picture.rgba);

	// a tile of the area which came this way needn't be downloaded for it again
	std::error_code ec;
	auto const photo{out.ok && Current.src.service.empty() && Current.src.layer.empty()};
	auto const stored{photo && (Current.src.hires ? fs::exists(cache_file(request, true, std::format("{}.jpg", hires_pixels)), ec) : standard_stored(request))};
	{
		std::scoped_lock lock(m_mutex);
		if (stored && Current.src.year == m_prefetch_source.year && Current.src.hires == m_prefetch_source.hires)
			m_prefetch.found(Current.key);
		m_done.push_back(std::move(out));
		m_running.erase(Current.key);
		if (Current.level >= hires_pixels)
			--m_running_hires;
	}
}

void editor_orthophoto::worker()
{
	stbi_set_flip_vertically_on_load_thread(0); // the texture loader flips globally; tiles keep the north edge in the first row
	http_client client{editor_http::geoportal_answer};
	stop_check const stopping = [this]() { return m_stop.load(); };
	job current;
	editor_download::ticket area;
	source areasource;
	while (next_job(current, area, areasource))
	{
		if (area.squares.empty())
			load(client, current, stopping);
		else
		{
			fetch_area(client, area, areasource);
			std::scoped_lock lock(m_mutex);
			--m_prefetch_workers;
		}
		// a job of the same tile may have waited for this one
		m_wakeup.notify_all();
	}
}

namespace
{

// slightly wider than the view so clipped edges never show on screen
float constexpr guard{1.02f};

// where the overlay is drawn
struct OverlayTarget
{
	ImDrawList *drawlist;
	float width; // of the screen
	float height;
	std::size_t vertexbudget;
	ImU32 color;

	void vertex(clip_vertex const &Vertex) const
	{
		ImVec2 const place{(Vertex.position.x / Vertex.position.w * 0.5f + 0.5f) * width, (0.5f - Vertex.position.y / Vertex.position.w * 0.5f) * height};
		drawlist->PrimWriteVtx(place, ImVec2(Vertex.uv.x, Vertex.uv.y), color);
	}
};

// the sides of the view the point is beyond, a bit each
std::uint8_t beyondSides(glm::vec4 const &Position)
{
	return static_cast<std::uint8_t>((Position.w < near_w ? 1 : 0) | (Position.x > Position.w * guard ? 2 : 0) | (Position.x < -Position.w * guard ? 4 : 0) |
	                                 (Position.y > Position.w * guard ? 8 : 0) | (Position.y < -Position.w * guard ? 16 : 0));
}

// all the corners beyond one side of the view
bool outsideView(std::array<glm::vec4, 8> const &Corners)
{
	std::byte all{0xFF};
	for (auto const &corner : Corners)
		all &= std::byte{beyondSides(corner)};
	return all != std::byte{0};
}

// the projection is linear before the divide, so clip positions interpolate exactly: c = c00 + du*u + dv*v + up*height
struct TilePlane
{
	glm::vec4 c00;
	glm::vec4 du;
	glm::vec4 dv;
	glm::vec4 up; // clip-space change per metre of height

	glm::vec4 at(float const U, float const V, double const Height) const { return c00 + du * U + dv * V + up * static_cast<float>(Height); }
};

// the world extent of the tile; u runs west->east (-x), v runs north->south (-z), matching the image rows
TilePlane tilePlane(glm::mat4 const &ViewProjection, glm::dvec3 const &CameraPos, glm::dvec2 const &Corner, double const Side)
{
	auto const relative = [&CameraPos, &Corner, Side](double const U, double const V) { return glm::vec3(glm::dvec3(Corner.x - U * Side, 0.0, Corner.y - V * Side) - CameraPos); };
	glm::vec4 const c00 = ViewProjection * glm::vec4(relative(0.0, 0.0), 1.0f);
	return {c00, ViewProjection * glm::vec4(relative(1.0, 0.0), 1.0f) - c00, ViewProjection * glm::vec4(relative(0.0, 1.0), 1.0f) - c00, ViewProjection * glm::vec4(0.0f, 1.0f, 0.0f, 0.0f)};
}

// ImGui interpolates texture coordinates affinely, so subdivide finer where the camera is close;
// draped tiles also need enough segments to follow the ground
int tileSegments(double const Distance, double const Side, bool const Draped)
{
	double const step = std::clamp(Distance * 0.2, 4.0, Side);
	int const segments = std::clamp(static_cast<int>(std::ceil(Side / step)), 1, 64);
	if (!Draped)
		return segments;
	if (Distance < 300.0)
		return std::max(segments, ground_grid);
	return std::max(segments, Distance < 800.0 ? ground_grid / 2 : ground_grid / 4);
}

// the heights of the points of the grid a tile is drawn by
struct TileHeights
{
	std::vector<float> const &heights; // of a draped tile
	bool draped;
	double base; // the height of a flat tile, the lift over the ground of a draped one
	int segments;

	double at(int const I, int const J) const
	{
		if (!draped)
			return base;
		// the grid points of the heights are taken as they are where the segments fall on them
		if (ground_grid % segments == 0)
		{
			int const stride = ground_grid / segments;
			return static_cast<double>(heights[static_cast<std::size_t>(J * stride) * (ground_grid + 1) + I * stride]) + base;
		}
		float const segmentsize = 1.0f / static_cast<float>(segments);
		return sample_heights(heights, static_cast<float>(I) * segmentsize, static_cast<float>(J) * segmentsize) + base;
	}
};

// a quad wholly inside the view
void drawWhole(OverlayTarget const &Target, std::array<clip_vertex, 4> const &Quad)
{
	auto *drawlist{Target.drawlist};
	drawlist->PrimReserve(6, 4);
	auto const base = static_cast<ImDrawIdx>(drawlist->_VtxCurrentIdx);
	drawlist->PrimWriteIdx(base);
	drawlist->PrimWriteIdx(static_cast<ImDrawIdx>(base + 1));
	drawlist->PrimWriteIdx(static_cast<ImDrawIdx>(base + 2));
	drawlist->PrimWriteIdx(base);
	drawlist->PrimWriteIdx(static_cast<ImDrawIdx>(base + 2));
	drawlist->PrimWriteIdx(static_cast<ImDrawIdx>(base + 3));
	for (auto const &corner : Quad)
		Target.vertex(corner);
}

// a quad across an edge: clipped against the near plane and the (slightly widened) sides of the view
void drawClipped(OverlayTarget const &Target, std::array<clip_vertex, 4> const &Quad)
{
	auto *drawlist{Target.drawlist};
	std::array<clip_vertex, 12> buffer0;
	std::array<clip_vertex, 12> buffer1;
	int count = clip_polygon(Quad.data(), 4, buffer0.data(), [](glm::vec4 const &v) { return v.w - near_w; });
	count = clip_polygon(buffer0.data(), count, buffer1.data(), [](glm::vec4 const &v) { return v.w * guard - v.x; });
	count = clip_polygon(buffer1.data(), count, buffer0.data(), [](glm::vec4 const &v) { return v.w * guard + v.x; });
	count = clip_polygon(buffer0.data(), count, buffer1.data(), [](glm::vec4 const &v) { return v.w * guard - v.y; });
	count = clip_polygon(buffer1.data(), count, buffer0.data(), [](glm::vec4 const &v) { return v.w * guard + v.y; });
	if (count < 3)
		return;

	drawlist->PrimReserve((count - 2) * 3, count);
	auto const base = static_cast<ImDrawIdx>(drawlist->_VtxCurrentIdx);
	for (int k = 1; k + 1 < count; ++k)
	{
		drawlist->PrimWriteIdx(base);
		drawlist->PrimWriteIdx(static_cast<ImDrawIdx>(base + k));
		drawlist->PrimWriteIdx(static_cast<ImDrawIdx>(base + k + 1));
	}
	for (int k = 0; k < count; ++k)
		Target.vertex(buffer0[k]);
}

// each point of the grid is projected once, with the sides of the view it's beyond: a quad wholly inside goes
// straight to the draw list, one wholly beyond a side is skipped, only the ones across an edge are clipped.
// false when the draw list can't hold any more
bool drawGrid(OverlayTarget const &Target, TilePlane const &Plane, TileHeights const &Heights)
{
	int const segments = Heights.segments;
	float const segmentsize = 1.0f / static_cast<float>(segments);
	int const side = segments + 1;
	static std::vector<clip_vertex> points;
	static std::vector<std::uint8_t> codes;
	points.resize(static_cast<std::size_t>(side) * side);
	codes.resize(points.size());
	for (int j = 0; j < side; ++j)
		for (int i = 0; i < side; ++i)
		{
			auto const index = static_cast<std::size_t>(j) * side + i;
			float const u = static_cast<float>(i) * segmentsize;
			float const v = static_cast<float>(j) * segmentsize;
			glm::vec4 const position = Plane.at(u, v, Heights.at(i, j));
			points[index] = {position, {u, v}};
			codes[index] = beyondSides(position);
		}

	for (int j = 0; j < segments; ++j)
		for (int i = 0; i < segments; ++i)
		{
			if (static_cast<std::size_t>(Target.drawlist->VtxBuffer.Size) + 16 > Target.vertexbudget)
				return false;
			std::array<std::size_t, 4> const corners{static_cast<std::size_t>(j) * side + i, static_cast<std::size_t>(j) * side + i + 1, static_cast<std::size_t>(j + 1) * side + i + 1,
			                                         static_cast<std::size_t>(j + 1) * side + i};
			if (auto const all = codes[corners[0]] & codes[corners[1]] & codes[corners[2]] & codes[corners[3]]; all != 0)
				continue; // beyond one side of the view
			std::array<clip_vertex, 4> const quad{points[corners[0]], points[corners[1]], points[corners[2]], points[corners[3]]};
			auto const any = codes[corners[0]] | codes[corners[1]] | codes[corners[2]] | codes[corners[3]];
			if (any == 0)
				drawWhole(Target, quad);
			else
				drawClipped(Target, quad);
		}
	return true;
}

// the texture of the tile for the draw list, 0 when it has none yet
std::size_t textureOf(texture_handle const Texture)
{
	std::size_t const id = GfxRenderer->Texture(Texture).get_id();
	return id == static_cast<std::size_t>(static_cast<std::uint32_t>(-1)) ? 0 : id;
}

} // namespace

void editor_orthophoto::draw(glm::mat4 const &ViewProjection, glm::dvec3 const &CameraPos, float ScreenWidth, float ScreenHeight) const
{
	if (!m_enabled || ScreenWidth <= 0.0f || ScreenHeight <= 0.0f || m_config.in_scene || m_config.opacity <= 0.0f)
		return;

	ImDrawList *drawlist = ImGui::GetBackgroundDrawList(ImGui::GetMainViewport());
	// without vertex offset support in the backend the whole list has to fit 16-bit indices
	std::size_t const vertexbudget = (ImGui::GetIO().BackendFlags & ImGuiBackendFlags_RendererHasVtxOffset) ? vertex_budget * 8 : vertex_budget;
	OverlayTarget const target{drawlist, ScreenWidth, ScreenHeight, vertexbudget, IM_COL32(255, 255, 255, static_cast<int>(m_config.opacity * 255.0f + 0.5f))};

	for (auto const &[key, t] : m_tiles)
	{
		if (t.level == 0 || t.empty || t.slot.texture == null_handle)
			continue;
		std::size_t const textureid = textureOf(t.slot.texture);
		if (textureid == 0)
			continue;

		bool const draped = m_config.drape && !t.heights.empty();
		// with no ground under it yet, laid onto the ground, at the height of the ground found last
		double const flat = (m_config.drape && t.flat.has_value()) ? *t.flat : m_config.height;
		double const lift = m_config.lift;
		double const ylo = draped ? t.height_min + lift : flat;
		double const yhi = draped ? t.height_max + lift : flat;

		glm::dvec2 const corner = tile_corner(key);
		TilePlane const plane{tilePlane(ViewProjection, CameraPos, corner, m_tile)};
		if (std::array<glm::vec4, 8> const box{plane.at(0, 0, ylo), plane.at(1, 0, ylo), plane.at(1, 1, ylo), plane.at(0, 1, ylo), plane.at(0, 0, yhi), plane.at(1, 0, yhi), plane.at(1, 1, yhi), plane.at(0, 1, yhi)};
		    outsideView(box))
			continue;

		double const nearestx = std::clamp(CameraPos.x, corner.x - m_tile, corner.x);
		double const nearestz = std::clamp(CameraPos.z, corner.y - m_tile, corner.y);
		double const nearesty = std::clamp(CameraPos.y, ylo, yhi);
		double const distance = glm::length(glm::dvec3(nearestx, nearesty, nearestz) - CameraPos);
		TileHeights const heights{t.heights, draped, draped ? lift : flat, tileSegments(distance, m_tile, draped)};
		drawlist->PushTextureID((ImTextureID)(intptr_t)(textureid));
		bool const whole{drawGrid(target, plane, heights)};
		drawlist->PopTextureID();
		if (!whole)
			return;
	}
}

bool editor_orthophoto::hurry_tile(tile_key const &Key, int const Distance)
{
	// as update() does: nothing asked for outside the download area, nor outside the area the service covers, where the requests
	// can't be answered
	if (m_config.layer.empty() && outside_area(Key))
		return false;
	auto &t{m_tiles[Key]};
	if (m_config.layer.empty() && false == in_service_area(Key.first, Key.second) && false == foreign_area(Key.first, Key.second))
		t.empty = true;
	if (t.empty)
		return false;
	auto level{level_for(Distance, hires_reach())};
	if (false == m_config.layer.empty() && m_tile > tile_size)
		level = std::min(hires_pixels, level * 2);
	level = first_level(t, level);
	t.retry_at = 0.0;
	if (t.level == level && t.alpha == m_alpha)
		return false; // already shown as it should be
	if (false == (t.requested == level && t.requested_alpha == m_alpha))
		schedule(Key, t, level, m_alpha);
	return true;
}

std::size_t editor_orthophoto::hurry(glm::dvec2 const &Min, glm::dvec2 const &Max, glm::dvec3 const &Camera)
{
	if (false == m_enabled)
		return 0;
	// the tile of the camera as it is now: it isn't followed while the layer is off
	m_camera_tile = camera_tile(Camera);
	{
		std::scoped_lock lock(m_mutex);
		m_focus = m_camera_tile;
	}
	auto const [ax, ay]{camera_tile(glm::dvec3{Min.x, 0.0, Min.y})};
	auto const [bx, by]{camera_tile(glm::dvec3{Max.x, 0.0, Max.y})};
	int const firstx{std::min(ax, bx)};
	int const firsty{std::min(ay, by)};
	int const lastx{std::max(ax, bx)};
	int const lasty{std::max(ay, by)};
	auto const [centrex, centrey]{m_camera_tile};
	int const radius = m_config.radius;
	std::vector<tile_key> keys;
	for (int y = firsty; y <= lasty; ++y)
		for (int x = firstx; x <= lastx; ++x)
		{
			tile_key const key{x, y};
			auto const distance{std::max(std::abs(x - centrex), std::abs(y - centrey))};
			if (distance <= radius && hurry_tile(key, distance))
				keys.push_back(key);
		}
	auto const count{keys.size()};
	{
		std::scoped_lock lock(m_mutex);
		m_urgent.clear();
		m_urgent.insert(keys.begin(), keys.end());
	}
	m_wakeup.notify_all();
	return count;
}
