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
#include "editor/editorGeometry.hpp"

#include "rendering/renderer.h"
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "model/vertex.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "imgui/imgui.h"
#include "stb/stb_image.h"
// the tiles cut out of the larger images are written with it
#define STB_IMAGE_WRITE_STATIC
#define STB_IMAGE_WRITE_IMPLEMENTATION
#define STBI_WRITE_NO_STDIO
#include "stb/stb_image_write.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <mutex>
#include <optional>
#include <semaphore>
#include <sstream>
#include <tuple>
#include <iterator>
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
	int const thisyear = static_cast<int>(today.year());
	if (year >= thisyear)
	{
		year = thisyear;
		month = static_cast<unsigned>(today.month());
	}
	char buffer[32];
	std::snprintf(buffer, sizeof(buffer), "%04d-%02u-01", year, month);
	return buffer;
}

// Side: tiles along a side of the square asked for, the tile of the Request its south-western one
std::string wms_url(tile_request const &Request, bool Hires, int Pixels, bool Png, int const Side = 1)
{
	std::string const service = Hires ? (Request.year ? "HighResolutionTime" : "HighResolution") : (Request.year ? "StandardResolutionTime" : "StandardResolution");
	std::string const layer = (Hires && Request.year) ? "Image" : "Raster";
	auto const size = static_cast<long long>(editor_orthophoto::tile_size);
	long long const minn = Request.iy * size;
	long long const mine = Request.ix * size;
	auto const span{size * Side};

	std::string url = "https://mapy.geoportal.gov.pl/wss/service/PZGIK/ORTO/WMS/" + service +
	                  "?SERVICE=WMS&VERSION=1.3.0&REQUEST=GetMap&CRS=EPSG:2180&STYLES=&LAYERS=" + layer;
	url += Png ? "&FORMAT=image/png&TRANSPARENT=TRUE" : "&FORMAT=image/jpeg";
	url += "&WIDTH=" + std::to_string(Pixels) + "&HEIGHT=" + std::to_string(Pixels);
	// WMS 1.3.0 uses the axis order of the CRS, which for EPSG:2180 is northing first
	url += "&BBOX=" + std::to_string(minn) + "," + std::to_string(mine) + "," + std::to_string(minn + span) + "," + std::to_string(mine + span);
	if (Request.year)
		url += "&TIME=" + time_parameter(Request.year);
	return url;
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
	std::call_once(moved, [&]() {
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
		if (false == products.empty() && false == fs::exists(root, ec))
		{
			fs::create_directories(root, ec);
			std::size_t count{0};
			for (auto const &product : products)
			{
				fs::rename(product, root / product.filename(), ec);
				count += ec ? 0 : 1;
			}
			auto const path{root.u8string()};
			WriteLog("Editor orthophoto: " + std::to_string(count) + " products of the orthophoto moved to " + std::string(path.begin(), path.end()));
		}
		// only what the editor kept there; the folder itself where nothing else is left in it
		fs::remove_all(old / "geoportal", ec);
		if (fs::is_empty(old, ec) && !ec)
			fs::remove(old, ec);
	});
	return root;
}

fs::path cache_file(tile_request const &Request, bool Hires, std::string const &Suffix)
{
	std::string const product = std::string(Hires ? "hr_" : "sr_") + (Request.year ? std::to_string(Request.year) : std::string("latest"));
	std::string const name = std::to_string(static_cast<int>(editor_orthophoto::tile_size)) + "_" + std::to_string(Request.iy) + "_" + std::to_string(Request.ix) + "_" + Suffix;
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
	fs::rename(temporary, Path, ec);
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
	int width{0}, height{0}, components{0};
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
	return cache_file(Request, false, std::to_string(standard_pixels) + ".blank");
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
	auto const path{cache_file(Request, false, std::to_string(standard_pixels) + ".jpg")};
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
	return fs::exists(cache_file(Request, false, std::to_string(standard_pixels) + ".jpg"), ec) || fs::exists(blank_file(Request), ec);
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

// one image over the block of the grid the tiles are in, Pixels a side for each of them, cut into theirs: Keep(tile, its image)
template <typename Keep_>
bool fetch_block(http_client &Client, std::vector<tile_request> const &Tiles, bool const Hires, int const Pixels, bool const Png, std::string &Error, stop_check const &Stop, Keep_ const &Keep)
{
	tile_request block{Tiles.front()};
	std::tie(block.ix, block.iy) = editor_download::queue::block_of({block.ix, block.iy}, area_block);
	std::vector<std::uint8_t> data;
	image whole;
	if (!fetch(Client, wms_url(block, Hires, Pixels * area_block, Png, area_block), {}, data, Error, Stop) || !decode(data, whole, Error))
		return false;
	if (whole.width != Pixels * area_block || whole.height != Pixels * area_block)
	{
		Error = "unexpected size of the image";
		return false;
	}
	// the rows go from the north
	for (auto const &tile : Tiles)
		Keep(tile, cut_tile(whole, tile.ix - block.ix, area_block - 1 - (tile.iy - block.iy), Pixels));
	return true;
}

// the standard images of the tiles, all of one block of the grid, fetched with one request and kept as each of them is on its own.
// The ones which came blank aren't kept: a blank tile is asked for once more by itself, before it's taken for one with no imagery
bool prefetch_block(http_client &Client, std::vector<tile_request> const &Tiles, std::string &Error, stop_check const &Stop)
{
	return fetch_block(Client, Tiles, false, standard_pixels, false, Error, Stop, [](tile_request const &Tile, image const &Image) {
		if (false == is_blank(Image))
			write_file(cache_file(Tile, false, std::to_string(standard_pixels) + ".jpg"), encode(Image, false));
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
	return fetch_block(Client, Tiles, true, probe_pixels, true, Error, Stop, [](tile_request const &Tile, image const &Image) { write_file(probe_file(Tile), encode(Image, true)); });
}

enum class coverage
{
	none,
	partial,
	full
};

bool probe_coverage(http_client &Client, tile_request const &Request, coverage &Out, std::string &Error, stop_check const &Stop)
{
	std::vector<std::uint8_t> data;
	image probe;
	if (!fetch(Client, wms_url(Request, true, probe_pixels, true), probe_file(Request), data, Error, Stop) || !decode(data, probe, Error))
		return false;
	std::size_t covered{0};
	for (std::size_t i = 3; i < probe.rgba.size(); i += 4)
		covered += (probe.rgba[i] != 0);
	Out = coverage::partial;
	if (covered == 0)
		Out = coverage::none;
	else if (covered == probe.rgba.size() / 4)
		Out = coverage::full;
	return true;
}

// the image of the standard size made of the 4K one, for a tile whose standard one isn't on the disk. Kept with the 4K ones: the
// standard product may be of another year
fs::path reduced_file(tile_request const &Request)
{
	return cache_file(Request, true, std::to_string(standard_pixels) + ".jpg");
}

// decoded at once, 64 MB each
std::counting_semaphore<camera_workers> large_images{camera_workers};

// the 4K image of a tile it covers whole put into the disk cache, and the smaller one made of it where there's no standard one: that
// one isn't asked for then
bool store_fine(http_client &Client, tile_request const &Request, std::string &Error, stop_check const &Stop)
{
	std::error_code ec;
	auto const path{cache_file(Request, true, std::to_string(hires_pixels) + ".jpg")};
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
	auto covered{coverage::none};
	if (Request.hires && false == probe_coverage(Client, Request, covered, Error, Stop))
		return false;
	if (covered == coverage::full)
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
	if (covered == coverage::none)
		return true;
	std::error_code ec;
	std::vector<std::uint8_t> data;
	auto const path{cache_file(Request, true, std::to_string(hires_pixels) + ".png")};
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
	auto covered{coverage::none};
	if (false == probe_coverage(Client, Request, covered, Error, Stop))
		return false;
	if (covered != coverage::full)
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
		auto covered{coverage::none};
		if (tile.hires && (false == fs::exists(probe_file(tile), ec) || false == probe_coverage(Client, tile, covered, ignored, Stop) || covered == coverage::full))
			continue;
		result.push_back(tile);
	}
	return result;
}

// returns false on failure (to be retried later); Empty is set when the place has no imagery. Superseded: the tile wants another image
// now, the large one downloaded isn't decoded for nothing
bool load_tile(http_client &Client, tile_request const &Request, image &Out, bool &Empty, std::string &Error, stop_check const &Stop, stop_check const &Superseded)
{
	Empty = false;
	if (Request.hires && Request.level >= hires_pixels)
	{
		std::vector<std::uint8_t> data;
		auto covered{coverage::none};
		if (false == probe_coverage(Client, Request, covered, Error, Stop))
			return false;

		auto const superseded = [&]() {
			if (false == Superseded())
				return false;
			Error = "superseded";
			return true;
		};
		if (covered == coverage::full)
		{
			return fetch(Client, wms_url(Request, true, hires_pixels, false), cache_file(Request, true, std::to_string(hires_pixels) + ".jpg"), data, Error, Stop) && false == superseded() && decode(data, Out, Error);
		}
		if (covered == coverage::partial)
		{
			// edge of the covered area: transparent png, holes filled from the standard imagery
			if (!fetch(Client, wms_url(Request, true, hires_pixels, true), cache_file(Request, true, std::to_string(hires_pixels) + ".png"), data, Error, Stop) || superseded() || !decode(data, Out, Error))
				return false;
			image standard;
			std::string ignored;
			if (load_standard(Client, Request, standard, ignored, Stop) && standard.width > 0 && standard.height > 0)
			{
				for (int y = 0; y < Out.height; ++y)
					for (int x = 0; x < Out.width; ++x)
					{
						std::uint8_t *pixel = &Out.rgba[(static_cast<std::size_t>(y) * Out.width + x) * 4];
						if (pixel[3] == 255)
							continue;
						int const sx = std::min(standard.width - 1, x * standard.width / Out.width);
						int const sy = std::min(standard.height - 1, y * standard.height / Out.height);
						std::uint8_t const *source = &standard.rgba[(static_cast<std::size_t>(sy) * standard.width + sx) * 4];
						unsigned const alpha = pixel[3];
						for (int c = 0; c < 3; ++c)
							pixel[c] = static_cast<std::uint8_t>((pixel[c] * alpha + source[c] * (255u - alpha) + 127u) / 255u);
						pixel[3] = 255;
					}
			}
			return true;
		}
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
			char hex[4];
			std::snprintf(hex, sizeof(hex), "%%%02X", c);
			out += hex;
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
	auto const count{static_cast<std::size_t>(std::count(Source.layers.begin(), Source.layers.end(), ',')) + 1};
	url += "SERVICE=WMS&VERSION=1.1.1&REQUEST=GetMap&SRS=EPSG:2180&FORMAT=image/png&TRANSPARENT=TRUE&LAYERS=" + url_encoded(Source.layers) + "&STYLES=" + std::string(count - 1, ',') +
	       "&WIDTH=" + std::to_string(Request.level) + "&HEIGHT=" + std::to_string(Request.level) + "&BBOX=" + std::to_string(east) + "," + std::to_string(north) + "," + std::to_string(east + size) + "," +
	       std::to_string(north + size);
	std::vector<std::uint8_t> data;
	if (!fetch(Client, url, {}, data, Error, Stop) || !decode(data, Out, Error))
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
	return "internal_src:editor_orthophoto_" + std::to_string(Index);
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
	double const ux = B.x - A.x, uz = B.z - A.z;
	double const vx = C.x - A.x, vz = C.z - A.z;
	double const den = ux * vz - vx * uz;
	if (std::abs(den) < 1e-9)
		return false;
	double const wx = X - A.x, wz = Z - A.z;
	double const s = (wx * vz - vx * wz) / den;
	double const t = (ux * wz - wx * uz) / den;
	double constexpr epsilon{1e-9};
	if (s < -epsilon || t < -epsilon || s + t > 1.0 + epsilon)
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
	double const tx = fx - ix, ty = fy - iy;
	auto const at = [&](int X, int Y) { return static_cast<double>(Heights[static_cast<std::size_t>(Y) * (ground_grid + 1) + X]); };
	double const top = at(ix, iy) + (at(ix + 1, iy) - at(ix, iy)) * tx;
	double const bottom = at(ix, iy + 1) + (at(ix + 1, iy + 1) - at(ix, iy + 1)) * tx;
	return top + (bottom - top) * ty;
}

// smooth normal from the heightfield (u grows towards -x, v towards -z)
glm::vec3 heights_normal(std::vector<float> const &Heights, double U, double V)
{
	double constexpr delta{1.0 / ground_grid};
	double const dhdu = (sample_heights(Heights, U + delta, V) - sample_heights(Heights, U - delta, V)) / (2.0 * delta * editor_orthophoto::tile_size);
	double const dhdv = (sample_heights(Heights, U, V + delta) - sample_heights(Heights, U, V - delta)) / (2.0 * delta * editor_orthophoto::tile_size);
	return glm::normalize(glm::vec3(static_cast<float>(dhdu), 1.0f, static_cast<float>(dhdv)));
}
} // namespace

// ---------------------------------------------------------------------------------------------

editor_orthophoto::~editor_orthophoto()
{
	// the scene geometry is left alone: on shutdown the region may already be gone
	{
		std::lock_guard<std::mutex> lock(m_mutex);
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

// the text of an element of the capabilities, its entities read
std::string xml_text(std::string const &Text)
{
	std::string out;
	for (std::size_t i = 0; i < Text.size(); ++i)
	{
		if (Text[i] != '&')
		{
			out += Text[i];
			continue;
		}
		auto const end{Text.find(';', i)};
		if (end == std::string::npos)
		{
			out += Text[i];
			continue;
		}
		auto const entity{Text.substr(i + 1, end - i - 1)};
		if (entity == "amp")
			out += '&';
		else if (entity == "lt")
			out += '<';
		else if (entity == "gt")
			out += '>';
		else if (entity == "quot")
			out += '"';
		else if (entity == "apos")
			out += '\'';
		else if (false == entity.empty() && entity[0] == '#')
		{
			auto const code{entity.size() > 1 && (entity[1] == 'x' || entity[1] == 'X') ? std::strtoul(entity.c_str() + 2, nullptr, 16) : std::strtoul(entity.c_str() + 1, nullptr, 10)};
			// carriage returns left out, the rest as UTF-8
			if (code == 13)
				;
			else if (code < 0x80)
				out += static_cast<char>(code);
			else if (code < 0x800)
			{
				out += static_cast<char>(0xC0 | (code >> 6));
				out += static_cast<char>(0x80 | (code & 0x3F));
			}
			else
			{
				out += static_cast<char>(0xE0 | (code >> 12));
				out += static_cast<char>(0x80 | ((code >> 6) & 0x3F));
				out += static_cast<char>(0x80 | (code & 0x3F));
			}
		}
		else
			out += Text.substr(i, end - i + 1);
		i = end;
	}
	// the blanks at the ends of the text dropped
	auto const first{out.find_first_not_of(" \t\r\n")};
	if (first == std::string::npos)
		return {};
	return out.substr(first, out.find_last_not_of(" \t\r\n") - first + 1);
}

// the text of the first element of the tag between From and To, empty where there's none
std::string xml_element(std::string const &Xml, std::string const &Tag, std::size_t const From, std::size_t const To)
{
	auto const open{"<" + Tag + ">"};
	auto const start{Xml.find(open, From)};
	if (start == std::string::npos || start >= To)
		return {};
	auto const end{Xml.find("</" + Tag + ">", start)};
	if (end == std::string::npos || end > To)
		return {};
	return xml_text(Xml.substr(start + open.size(), end - start - open.size()));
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
	for (int attempt = 0; attempt < 3 && false == read && false == stopping(); ++attempt)
		read = client.get(url, data, info.error, stopping);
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
	auto const fees{xml_element(xml, "Fees", service, capability)};
	auto const constraints{xml_element(xml, "AccessConstraints", service, capability)};
	for (auto const &part : {fees, constraints})
		if (false == part.empty() && part != "none" && part != "None" && part != "NONE")
			info.terms += (info.terms.empty() ? "" : "\n") + part;
	info.puwg = xml.find("EPSG:2180", capability) != std::string::npos;
	// each layer up to the next one or to its end: a name of its own makes it one to ask for
	auto const layer_at = [&](std::size_t From) {
		for (auto at{xml.find("<Layer", From)}; at != std::string::npos; at = xml.find("<Layer", at + 6))
			if (at + 6 < xml.size() && (xml[at + 6] == '>' || std::isspace(static_cast<unsigned char>(xml[at + 6]))))
				return at;
		return std::string::npos;
	};
	for (auto at{layer_at(capability)}; at != std::string::npos; at = layer_at(at + 6))
	{
		auto const next{layer_at(at + 6)};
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
#if defined(_WIN32) || defined(EU07_WITH_CURL)
	return true;
#else
	return false;
#endif
}

std::string editor_orthophoto::cache_directory()
{
	auto const path = cache_root().u8string();
	return std::string(path.begin(), path.end());
}

bool editor_orthophoto::owns(gfx::geometry_handle const &Geometry)
{
	return Geometry.bank != 0 && std::find(scene_banks.begin(), scene_banks.end(), Geometry.bank) != scene_banks.end();
}

std::string editor_orthophoto::mark(config const &Config, bool const Enabled, bool const Origin)
{
	// how the imagery is shown is the user's, kept with the editor (EditorSettings); the scenery keeps whether it's on and where the
	// scenery lies
	char text[256];
	std::snprintf(text, sizeof(text), "on %d", Enabled ? 1 : 0);
	std::string result{text};
	if (Origin)
	{
		std::snprintf(text, sizeof(text), " origin %.2f %.2f", Config.north, Config.east);
		result += text;
	}
	return result;
}

bool editor_orthophoto::read_mark(std::string const &Text, config &Config, bool &Enabled)
{
	std::istringstream words{Text};
	std::string key;
	auto found{false};
	// the year, opacity, radius and the rest the lines of the older sceneries carry are passed over: the user's settings stand
	while (words >> key)
	{
		if (key == "on")
			words >> Enabled;
		else if (key == "origin")
			words >> Config.north >> Config.east;
		else
			continue;
		if (words.fail())
			return found;
		found = true;
	}
	return found;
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
	for (auto &entry : m_tiles)
		release_tile(entry.second);
	m_tiles.clear();
	++m_generation; // results still in flight are now stale
	std::lock_guard<std::mutex> lock(m_mutex);
	m_done.clear();
}

void editor_orthophoto::settings(config const &Config)
{
	bool const sourcechanged = (Config.year != m_config.year || Config.hires != m_config.hires);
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
		for (auto &entry : m_tiles)
			entry.second.scene_dirty = true;
	if (!sourcechanged)
		return;
	cancel_pending();
	for (auto &entry : m_tiles)
		release_tile(entry.second);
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
	if (false == m_area.empty())
	{
		// the jobs for the tiles outside it forgotten, the tiles shown let go by the next update
		std::lock_guard<std::mutex> lock(m_mutex);
		m_queue.erase(std::remove_if(m_queue.begin(), m_queue.end(), [&](job const &Job) { return 0 == m_area_tiles.count(Job.key); }), m_queue.end());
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
		std::lock_guard<std::mutex> lock(m_mutex);
		m_prefetch_paused = Paused;
	}
	m_wakeup.notify_all();
}

void editor_orthophoto::restart_prefetch()
{
	std::vector<tile_key> keys;
	// a service of the user's is asked for no tile ahead
	if (m_area_download && can_download() && m_config.service.empty())
		keys.assign(m_area_tiles.begin(), m_area_tiles.end());
	{
		std::scoped_lock lock{m_mutex};
		m_prefetch.set(keys);
		m_prefetch_source = source{m_config.year, m_config.hires, m_config.service, m_config.layers};
	}
	if (false == keys.empty())
		start_workers();
	m_wakeup.notify_all();
}

std::vector<std::string> editor_orthophoto::area_lines(std::vector<glm::dvec2> const &Polygon)
{
	std::vector<std::string> lines;
	if (Polygon.size() < 3)
		return lines;
	lines.emplace_back("# the area the editor downloads the orthophoto and the terrain model in, PUWG 1992 easting northing");
	for (auto const &point : Polygon)
	{
		char text[64];
		std::snprintf(text, sizeof(text), "point %.2f %.2f", point.x, point.y);
		lines.emplace_back(text);
	}
	return lines;
}

std::vector<glm::dvec2> editor_orthophoto::read_area(std::vector<std::string> const &Lines)
{
	std::vector<glm::dvec2> polygon;
	for (auto const &line : Lines)
	{
		std::istringstream words{line};
		std::string keyword;
		glm::dvec2 point{0.0};
		if (words >> keyword && keyword == "point" && words >> point.x >> point.y)
			polygon.push_back(point);
	}
	if (polygon.size() < 3)
		polygon.clear();
	return polygon;
}

void editor_orthophoto::refit()
{
	// the current shapes stay until their tile is sampled again, so nothing blinks
	for (auto &entry : m_tiles)
		entry.second.grounded = false;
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

bool editor_orthophoto::waits_for_ground(tile_key const &Key) const
{
	// a tile laid out already stays, sampled again when its ground comes (ground_came)
	if (!m_coming || m_tiles.contains(Key))
		return false;
	glm::dvec2 const corner = tile_corner(Key);
	return m_coming(corner - glm::dvec2{tile_size}, corner);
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
	for (auto &entry : m_tiles)
	{
		remove_shape(entry.second);
		release_geometry(entry.second);
	}
}

void editor_orthophoto::cancel_pending()
{
	{
		std::lock_guard<std::mutex> lock(m_mutex);
		m_queue.clear();
	}
	// jobs already picked up by a worker still deliver their result, which is accepted if the tile is still wanted
	for (auto &entry : m_tiles)
		entry.second.requested = 0;
}

void editor_orthophoto::clear_cache()
{
	cancel_pending();
	for (auto &entry : m_tiles)
		release_tile(entry.second);
	m_tiles.clear();
	++m_generation;
	{
		std::lock_guard<std::mutex> lock(m_mutex);
		m_done.clear();
	}
	std::error_code ec;
	fs::remove_all(cache_root(), ec);
	// none of the area is there any more
	restart_prefetch();
}

void editor_orthophoto::retry_failed()
{
	for (auto &entry : m_tiles)
	{
		entry.second.failures = 0;
		entry.second.retry_at = 0.0;
	}
	// the tiles of the area which failed taken again
	{
		std::lock_guard<std::mutex> lock(m_mutex);
		m_prefetch.retry();
	}
	m_wakeup.notify_all();
}

editor_orthophoto::statistics editor_orthophoto::stats() const
{
	statistics out;
	out.area_tiles = static_cast<int>(m_area_tiles.size());
	out.requests = requests_made.load();
	out.uploads = m_uploads;
	out.stale = m_stale;
	{
		std::lock_guard<std::mutex> lock(m_mutex);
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
	for (auto const &entry : m_tiles)
		count(entry.second);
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
	return false == m_area.empty() && 0 == m_area_tiles.count(Key);
}

int editor_orthophoto::level_for(int Distance, bool Hires)
{
	// coarser imagery further away keeps the memory use of large radii in check
	if (Distance <= 1)
		return Hires ? hires_pixels : standard_pixels;
	if (Distance <= 3)
		return standard_pixels;
	if (Distance <= 6)
		return standard_pixels / 2;
	return standard_pixels / 4;
}

editor_orthophoto::tile_key editor_orthophoto::camera_tile(glm::dvec3 const &Camera) const
{
	double const east = m_config.east - Camera.x;
	double const north = m_config.north + Camera.z;
	return {static_cast<int>(std::floor(east / tile_size)), static_cast<int>(std::floor(north / tile_size))};
}

glm::dvec2 editor_orthophoto::tile_corner(tile_key const &Key) const
{
	// image u runs west->east (towards -x), v north->south (towards -z)
	return {m_config.east - Key.first * tile_size, (Key.second + 1) * tile_size - m_config.north};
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
	std::uint8_t const texel[4] = {0, 0, 0, 0};
	GfxRenderer->Texture(Tile.slot.texture).update_from_memory(1, 1, texel);
	m_free_slots.push_back(Tile.slot);
	Tile.slot = texture_slot{};
}

void editor_orthophoto::schedule(tile_key const &Key, tile &Tile, int Level, std::uint8_t Alpha)
{
	{
		std::lock_guard<std::mutex> lock(m_mutex);
		m_queue.erase(std::remove_if(m_queue.begin(), m_queue.end(), [&](job const &Job) { return Job.key == Key; }), m_queue.end());
		m_queue.push_back(job{Key, Level, Alpha, source{m_config.year, m_config.hires, m_config.service, m_config.layers}, m_generation.load(), wants_fine(Key)});
	}
	Tile.requested = Level;
	Tile.requested_alpha = Alpha;
	m_wakeup.notify_one();
}

bool editor_orthophoto::wants_fine(tile_key const &Key) const
{
	if (false == m_config.hires)
		return false;
	auto const near_camera{std::max(std::abs(Key.first - m_camera_tile.first), std::abs(Key.second - m_camera_tile.second)) <= 1};
	return near_camera || (m_area_download && m_area_tiles.contains(Key));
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
			++t.failures;
			// never given up for good: the service may be back in an hour
			t.retry_at = Now + std::min(300.0, 5.0 * std::pow(2.0, std::min(t.failures, 10) - 1));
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

std::pair<std::size_t, std::size_t> editor_orthophoto::grounded() const
{
	std::pair<std::size_t, std::size_t> result{0, 0};
	for (auto const &entry : m_tiles)
		if (entry.second.grounded && false == entry.second.heights.empty())
		{
			++result.first;
			if (entry.second.guessed)
				++result.second;
		}
	return result;
}

std::vector<std::pair<glm::dvec2, glm::dvec2>> editor_orthophoto::waiting() const
{
	std::vector<std::pair<glm::dvec2, glm::dvec2>> result;
	if (false == m_enabled)
		return result;
	for (auto const &entry : m_tiles)
		if (entry.second.level == 0 && entry.second.requested > 0 && false == entry.second.empty)
		{
			glm::dvec2 const corner = tile_corner(entry.first);
			result.emplace_back(corner - glm::dvec2{tile_size}, corner);
		}
	return result;
}

std::vector<editor_orthophoto::area_square> editor_orthophoto::area_failed() const
{
	std::vector<tile_key> failed;
	{
		std::scoped_lock lock{m_mutex};
		failed = m_prefetch.failed();
	}
	std::vector<area_square> result;
	for (auto const &key : failed)
	{
		glm::dvec2 const corner = tile_corner(key);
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

void editor_orthophoto::sample_ground(tile_key const &Key, tile &Tile)
{
	Tile.grounded = true;
	Tile.guessed = false;
	Tile.scene_dirty = true;
	Tile.heights.clear();
	Tile.surface.clear();
	Tile.unanswered.clear();

	glm::dvec2 const corner = tile_corner(Key);
	glm::dvec2 const min(corner.x - tile_size, corner.y - tile_size);
	glm::dvec2 const max(corner.x, corner.y);
	// the clipped surface is drawn only by the geometry in the scene. the overlay needs just the heights, and the heightmap
	// terrain gives these straight away: its triangles (hundreds of thousands in a tile) aren't gathered for it
	bool const surface = m_config.in_scene || !m_height;
	std::vector<world_triangle> triangles;
	m_ground(min, max, surface, triangles);

	int constexpr samples{ground_grid + 1};
	double constexpr step{tile_size / ground_grid};
	std::vector<float> heights(static_cast<std::size_t>(samples) * samples, no_height);
	if (!surface)
		for (int j = 0; j < samples; ++j)
			for (int i = 0; i < samples; ++i)
			{
				double y;
				if (m_height(corner.x - i * step, corner.y - j * step, y))
					heights[static_cast<std::size_t>(j) * samples + i] = static_cast<float>(y);
			}

	for (auto const &triangle : triangles)
	{
		glm::dvec3 a = triangle[0], b = triangle[1], c = triangle[2];
		glm::dvec3 normal = glm::cross(b - a, c - a);
		if (normal.y < 0.0)
		{
			// keep every triangle facing up, with the winding the editor terrain uses
			std::swap(b, c);
			normal = -normal;
		}
		double const length = glm::length(normal);
		if (length < 1e-9 || normal.y / length < steepest_ground)
			continue; // walls and the like don't receive the imagery

		if (surface)
		{
			glm::dvec3 polygon[8] = {a, b, c};
			glm::dvec3 scratch[8];
			int count = clip_xz(polygon, 3, scratch, 0, max.x, true);
			count = clip_xz(scratch, count, polygon, 0, min.x, false);
			count = clip_xz(polygon, count, scratch, 2, max.y, true);
			count = clip_xz(scratch, count, polygon, 2, min.y, false);
			for (int k = 1; k + 1 < count; ++k)
			{
				Tile.surface.push_back(polygon[0]);
				Tile.surface.push_back(polygon[k]);
				Tile.surface.push_back(polygon[k + 1]);
			}
		}

		// heightfield samples under the (whole) triangle, the highest surface wins
		double const xlo = std::min({a.x, b.x, c.x}), xhi = std::max({a.x, b.x, c.x});
		double const zlo = std::min({a.z, b.z, c.z}), zhi = std::max({a.z, b.z, c.z});
		int const i0 = std::clamp(static_cast<int>(std::ceil((corner.x - xhi) / step)), 0, samples - 1);
		int const i1 = std::clamp(static_cast<int>(std::floor((corner.x - xlo) / step)), 0, samples - 1);
		int const j0 = std::clamp(static_cast<int>(std::ceil((corner.y - zhi) / step)), 0, samples - 1);
		int const j1 = std::clamp(static_cast<int>(std::floor((corner.y - zlo) / step)), 0, samples - 1);
		for (int j = j0; j <= j1; ++j)
			for (int i = i0; i <= i1; ++i)
			{
				double y;
				if (triangle_height(a, b, c, corner.x - i * step, corner.y - j * step, y))
				{
					float &sample = heights[static_cast<std::size_t>(j) * samples + i];
					sample = std::max(sample, static_cast<float>(y));
				}
			}
	}

	// the points the ground didn't answer: the ground coming there later (the terrain loaded after the imagery, which comes from the
	// disk cache at once) has the tile sampled again, rather than left at the heights filled in or guessed now
	Tile.unanswered.clear();
	auto const columns{static_cast<std::size_t>(samples)};
	for (std::size_t index = 0; index < heights.size(); ++index)
	{
		if (heights[index] != no_height)
			continue;
		// in the scene the heights come from the triangles, and a steep spot (a wall, a quarry face) gives none: where the heightmap
		// terrain answers the point, its ground is there already, and ground_came() would find it again on every chunk that comes
		if (double y; surface && m_height && m_height(corner.x - static_cast<double>(index % columns) * step, corner.y - static_cast<double>(index / columns) * step, y))
			continue;
		Tile.unanswered.push_back(static_cast<std::uint16_t>(index));
	}

	// holes (places without ground) take the average of their neighbours, spreading inwards
	std::size_t missing = std::count(heights.begin(), heights.end(), no_height);
	if (missing == heights.size())
	{
		// no ground at all yet: the heights of the terrain model it waits for, else those of the tiles beside along its edges
		for (int j = 0; j < samples; ++j)
			for (int i = 0; i < samples; ++i)
				if (double y; m_guess && m_guess(corner.x - i * step, corner.y - j * step, y))
					heights[static_cast<std::size_t>(j) * samples + i] = static_cast<float>(y);
		if (std::count(heights.begin(), heights.end(), no_height) == static_cast<std::ptrdiff_t>(heights.size()))
		{
			double constexpr outward{0.01};
			for (int j = 0; j < samples; ++j)
				for (int i = 0; i < samples; ++i)
				{
					if (i != 0 && i != ground_grid && j != 0 && j != ground_grid)
						continue;
					auto const x{corner.x - i * step + (i == 0 ? outward : i == ground_grid ? -outward : 0.0)};
					auto const z{corner.y - j * step + (j == 0 ? outward : j == ground_grid ? -outward : 0.0)};
					if (float y; sampled_height(Key, x, z, y))
						heights[static_cast<std::size_t>(j) * samples + i] = y;
				}
		}
		// nothing to go by yet: the tile stays flat at the layer height, and is sampled again when something comes
		Tile.guessed = true;
		missing = std::count(heights.begin(), heights.end(), no_height);
		if (missing == heights.size())
			return;
	}
	while (missing > 0)
	{
		std::vector<float> next = heights;
		for (int j = 0; j < samples; ++j)
			for (int i = 0; i < samples; ++i)
			{
				if (heights[static_cast<std::size_t>(j) * samples + i] != no_height)
					continue;
				double sum{0.0};
				int found{0};
				int const offsets[4][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
				for (auto const &offset : offsets)
				{
					int const x = i + offset[0], y = j + offset[1];
					if (x < 0 || y < 0 || x >= samples || y >= samples)
						continue;
					float const neighbour = heights[static_cast<std::size_t>(y) * samples + x];
					if (neighbour == no_height)
						continue;
					sum += neighbour;
					++found;
				}
				if (found > 0)
				{
					next[static_cast<std::size_t>(j) * samples + i] = static_cast<float>(sum / found);
					--missing;
				}
			}
		heights.swap(next);
	}
	Tile.heights = std::move(heights);
	auto const range = std::minmax_element(Tile.heights.begin(), Tile.heights.end());
	Tile.height_min = *range.first;
	Tile.height_max = *range.second;
}

void editor_orthophoto::remove_shape(tile &Tile)
{
	if (Tile.section == nullptr)
		return;
	if (m_region == simulation::Region)
	{
		auto &shapes = (Tile.cell != nullptr ? Tile.cell->m_shapestranslucent : Tile.section->m_shapes);
		for (auto it = shapes.begin(); it != shapes.end(); ++it)
		{
			auto const &geometry = it->data().geometry;
			if (geometry.bank == Tile.geometry.bank && geometry.chunk == Tile.geometry.chunk)
			{
				shapes.erase(it);
				break;
			}
		}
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
	auto const uv_of = [&](glm::dvec3 const &Point) { return glm::vec2((corner.x - Point.x) / tile_size, (corner.y - Point.z) / tile_size); };

	std::vector<world_vertex> vertices;
	auto const add = [&](glm::dvec3 const &Point, double Lift) {
		world_vertex vertex;
		vertex.position = Point + glm::dvec3(0.0, Lift, 0.0);
		vertex.texture = uv_of(Point);
		// smooth normals from the heightfield, the clipped triangles alone would look faceted
		vertex.normal = (draped && !Tile.heights.empty()) ? heights_normal(Tile.heights, vertex.texture.x, vertex.texture.y) : glm::vec3(0.0f, 1.0f, 0.0f);
		vertices.push_back(vertex);
	};
	double ylo, yhi;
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
		// flat quad at the layer height, triangles facing up like the draped surface
		double const y = m_config.height;
		glm::dvec3 const nw(corner.x, y, corner.y), ne(corner.x - tile_size, y, corner.y);
		glm::dvec3 const sw(corner.x, y, corner.y - tile_size), se(corner.x - tile_size, y, corner.y - tile_size);
		for (auto const &point : {nw, sw, ne, se, ne, sw})
			add(point, 0.0);
		ylo = yhi = y;
	}

	glm::dvec3 const centre(corner.x - tile_size * 0.5, (ylo + yhi) * 0.5, corner.y - tile_size * 0.5);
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
		GfxRenderer->Replace(gpuvertices, userdata, Tile.geometry, GL_TRIANGLES);
	}
	else
	{
		auto const bank = GfxRenderer->Create_Bank();
		scene_banks.push_back(bank.bank);
		Tile.geometry = GfxRenderer->Insert(gpuvertices, userdata, bank, GL_TRIANGLES);
		Tile.capacity = capacity;
		if (Tile.geometry.chunk == 0)
		{
			Tile.capacity = 0;
			return;
		}
	}

	// the shape gets just two bounding vertices: they give it its area, and leave no triangles behind for
	// code which reads the source vertices of the section shapes (e.g. snapping nodes to the ground)
	std::vector<world_vertex> bounds(2, padding);
	bounds[0].position = glm::dvec3(corner.x - tile_size, ylo, corner.y - tile_size);
	bounds[1].position = glm::dvec3(corner.x, yhi, corner.y);
	scene::shape_node shape;
	shape.make_terrain(Tile.slot.material, std::move(bounds), origin);
	// laid on the ground it's a copy of the ground's own triangles: the lift alone loses to the depth buffer further away
	shape.decal(draped);
	shape.geometry(Tile.geometry);
	// extend the bounds of the containers so the tile isn't culled at its edges
	double const reach = glm::length(glm::dvec3(tile_size * 0.5, (yhi - ylo) * 0.5, tile_size * 0.5));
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
		for (auto &entry : m_tiles)
			entry.second.section = nullptr;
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
	for (auto &entry : m_tiles)
	{
		tile &t = entry.second;
		if (t.section != nullptr && !t.scene_dirty)
			continue;
		if (t.level == 0 || t.empty)
			continue;
		if (m_config.drape && !t.grounded && m_ground)
			continue; // wait for the ground fit; a shape already in place stays until then
		build_shape(entry.first, t);
		built += std::max<std::size_t>(t.capacity, 1);
		if (built >= vertex_budget_scene)
			break; // the rest next frame
	}
}

void editor_orthophoto::update(glm::dvec3 const &Camera)
{
	double const now = steady_seconds();

	// finished work first, within a per-frame upload budget
	std::size_t uploaded{0};
	while (uploaded < upload_budget)
	{
		result done;
		{
			std::lock_guard<std::mutex> lock(m_mutex);
			if (m_done.empty())
				break;
			// a 4K tile only in a frame of its own: two in one frame would stall it twice as long
			if (uploaded > 0 && m_done.front().pixels.size() > upload_budget)
				break;
			done = std::move(m_done.front());
			m_done.pop_front();
		}
		if (m_enabled)
			uploaded += apply(done, now);
	}

	// the download of the area goes by the camera also while the layer isn't shown
	tile_key const centre = camera_tile(Camera);
	if (centre != m_camera_tile)
	{
		m_camera_tile = centre;
		std::lock_guard<std::mutex> lock(m_mutex);
		m_focus = centre;
	}
	if (!m_enabled)
		return;
	int const radius = m_config.radius;
	auto const distance = [&](tile_key const &Key) { return std::max(std::abs(Key.first - centre.first), std::abs(Key.second - centre.second)); };

	// opacity of the scene shapes: the tiles are read again with the new alpha once the slider stops moving
	std::uint8_t const alpha = texture_alpha();
	if (alpha != m_alpha_pending)
	{
		m_alpha_pending = alpha;
		m_alpha_changed = now;
	}
	if (m_alpha != m_alpha_pending && now - m_alpha_changed > 0.3)
		m_alpha = m_alpha_pending;

	// tiles which left the area
	bool evicted{false};
	for (auto it = m_tiles.begin(); it != m_tiles.end();)
	{
		if (distance(it->first) > radius)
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
		std::lock_guard<std::mutex> lock(m_mutex);
		m_queue.erase(std::remove_if(m_queue.begin(), m_queue.end(), [&](job const &Job) { return distance(Job.key) > radius; }), m_queue.end());
	}

	// tiles which need (different) imagery
	for (int dy = -radius; dy <= radius; ++dy)
		for (int dx = -radius; dx <= radius; ++dx)
		{
			tile_key const key{centre.first + dx, centre.second + dy};
			// outside the download area: nothing asked for, nothing shown
			if (outside_area(key))
			{
				if (auto const found{m_tiles.find(key)}; found != m_tiles.end())
				{
					release_tile(found->second);
					m_tiles.erase(found);
				}
				continue;
			}
			if (waits_for_ground(key))
				continue;
			tile &t = m_tiles[key];
			if (!in_service_area(key.first, key.second))
				t.empty = true;
			int const level = first_level(t, level_for(std::max(std::abs(dx), std::abs(dy)), m_config.hires));
			if (t.empty || (t.level == level && t.alpha == m_alpha) || (t.requested == level && t.requested_alpha == m_alpha) || now < t.retry_at)
				continue;
			schedule(key, t, level, m_alpha);
		}

	// ground fit, nearest first, as many tiles a frame as 4 ms let walk the scene geometry, one at least: a tile not fitted yet lies
	// at the height of the layer, under the terrain of a scenery high above it, as if it hadn't come
	if (m_config.drape && m_ground && simulation::Region != nullptr)
	{
		auto const until{now + 0.004};
		for (;;)
		{
			tile *nearest{nullptr};
			tile_key nearestkey{0, 0};
			int nearestdistance{INT_MAX};
			for (auto &entry : m_tiles)
			{
				if (entry.second.grounded || entry.second.empty)
					continue;
				int const d = distance(entry.first);
				if (d < nearestdistance)
				{
					nearestdistance = d;
					nearest = &entry.second;
					nearestkey = entry.first;
				}
			}
			if (nearest == nullptr)
				break;
			sample_ground(nearestkey, *nearest);
			if (steady_seconds() >= until)
				break;
		}
	}

	update_scene();
}

std::deque<editor_orthophoto::job>::iterator editor_orthophoto::nearest_job()
{
	// the nearest tile first, of the ones no other worker is on; none while enough workers are on tiles around the camera
	auto best = m_queue.end();
	if (m_running.size() >= static_cast<std::size_t>(worker_count))
		return best;
	long long bestdistance = LLONG_MAX;
	for (auto it = m_queue.begin(); it != m_queue.end(); ++it)
	{
		// a 4K image is 64 MB decoded: that many at most at once, the standard tiles by all the workers
		if (m_running.count(it->key) > 0 || (it->level >= hires_pixels && m_running_hires >= camera_workers))
			continue;
		long long const dx = it->key.first - m_focus.first;
		long long const dy = it->key.second - m_focus.second;
		// the tiles hurried (Ctrl+~) before all the others, the nearest of them first
		long long const d = dx * dx + dy * dy - (m_urgent.count(it->key) > 0 ? (1LL << 40) : 0LL);
		if (d < bestdistance)
		{
			bestdistance = d;
			best = it;
		}
	}
	return best;
}

bool editor_orthophoto::area_ready() const
{
	return false == m_prefetch_paused && m_prefetch_workers < area_workers && m_prefetch.ready(steady_seconds());
}

bool editor_orthophoto::next_job(job &Job, editor_download::ticket &Area, source &Area_source)
{
	std::unique_lock lock{m_mutex};
	Area.squares.clear();
	while (false == m_stop.load())
	{
		if (auto const best{nearest_job()}; best != m_queue.end())
		{
			Job = *best;
			m_queue.erase(best);
			m_urgent.erase(Job.key);
			m_running.insert(Job.key);
			if (Job.level >= hires_pixels)
				++m_running_hires;
			return true;
		}
		if (area_ready())
			Area = m_prefetch.take(m_focus, area_block, steady_seconds());
		if (false == Area.squares.empty())
		{
			Area_source = m_prefetch_source;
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
		tiles.push_back({ix, iy, standard_pixels, Source.year, Source.hires, Source.hires});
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
		ErrorLog("Editor orthophoto: tiles from " + std::to_string(missing.front().iy) + "_" + std::to_string(missing.front().ix) + " of the download area failed: " + error);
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
		ErrorLog("Editor orthophoto: tile " + std::to_string(tile.iy) + "_" + std::to_string(tile.ix) + " of the download area failed: " + error);
		request_failed();
	}
}

void editor_orthophoto::worker()
{
	stbi_set_flip_vertically_on_load_thread(0); // the texture loader flips globally; tiles keep the north edge in the first row
	http_client client{editor_http::geoportal_answer};
	job current;
	editor_download::ticket area;
	source areasource;
	while (next_job(current, area, areasource))
	{
		if (area.squares.empty())
			load_job(client, current);
		else
		{
			fetch_area(client, area, areasource);
			std::scoped_lock lock{m_mutex};
			--m_prefetch_workers;
		}
		// a job of the same tile may have waited for this one
		m_wakeup.notify_all();
	}
}

void editor_orthophoto::load_job(http_client &Client, job const &Job)
{
	stop_check const stopping = [this]() { return m_stop.load(); };
	result out;
	out.key = Job.key;
	out.level = Job.level;
	out.generation = Job.generation;
	out.alpha = Job.alpha;

	image picture;
	std::string error;
	tile_request const request{Job.key.first, Job.key.second, Job.level, Job.src.year, Job.src.hires, Job.fine};
	// a job of the same tile queued since: the tile wants another image now
	stop_check const superseded = [this, &Job]() {
		std::scoped_lock lock{m_mutex};
		return std::ranges::any_of(m_queue, [&Job](job const &Other) { return Other.key == Job.key; });
	};
	if (Job.src.service.empty())
		out.ok = load_tile(Client, request, picture, out.empty, error, stopping, superseded);
	else
	{
		config service;
		service.service = Job.src.service;
		service.layers = Job.src.layers;
		out.ok = load_service(Client, service, request, picture, out.empty, error, stopping);
	}
	if (m_stop)
		return;
	if (!out.ok && error != "superseded")
		ErrorLog(std::string("Editor orthophoto: tile ") + std::to_string(Job.key.second) + "_" + std::to_string(Job.key.first) + " failed: " + error);
	if (out.ok && Job.alpha < 255)
		for (std::size_t i = 3; i < picture.rgba.size(); i += 4)
			picture.rgba[i] = static_cast<std::uint8_t>((picture.rgba[i] * Job.alpha + 127u) / 255u);
	out.width = picture.width;
	out.height = picture.height;
	out.pixels = std::move(picture.rgba);

	std::error_code ec;
	auto const whole{out.ok && Job.src.service.empty() && (Job.src.hires ? fs::exists(cache_file(request, true, std::to_string(hires_pixels) + ".jpg"), ec) : standard_stored(request))};
	std::scoped_lock lock{m_mutex};
	if (whole && Job.src.year == m_prefetch_source.year && Job.src.hires == m_prefetch_source.hires)
		m_prefetch.found(Job.key);
	m_done.push_back(std::move(out));
	m_running.erase(Job.key);
	if (Job.level >= hires_pixels)
		--m_running_hires;
}

void editor_orthophoto::draw(glm::mat4 const &ViewProjection, glm::dvec3 const &CameraPos, float ScreenWidth, float ScreenHeight) const
{
	if (!m_enabled || ScreenWidth <= 0.0f || ScreenHeight <= 0.0f)
		return;
	if (m_config.in_scene || m_config.opacity <= 0.0f)
		return;

	ImDrawList *drawlist = ImGui::GetBackgroundDrawList(ImGui::GetMainViewport());
	// without vertex offset support in the backend the whole list has to fit 16-bit indices
	std::size_t const vertexbudget = (ImGui::GetIO().BackendFlags & ImGuiBackendFlags_RendererHasVtxOffset) ? vertex_budget * 8 : vertex_budget;
	ImU32 const color = IM_COL32(255, 255, 255, static_cast<int>(m_config.opacity * 255.0f + 0.5f));
	auto const toscreen = [&](glm::vec4 const &Clip) { return ImVec2((Clip.x / Clip.w * 0.5f + 0.5f) * ScreenWidth, (0.5f - Clip.y / Clip.w * 0.5f) * ScreenHeight); };
	// slightly wider than the view so clipped edges never show on screen
	float constexpr guard{1.02f};
	auto const outside = [&](glm::vec4 const *Corners, int Count) {
		auto const all = [&](auto const &Test) {
			for (int i = 0; i < Count; ++i)
				if (!Test(Corners[i]))
					return false;
			return true;
		};
		return all([](glm::vec4 const &v) { return v.w < near_w; }) || all([&](glm::vec4 const &v) { return v.x > v.w * guard; }) ||
		       all([&](glm::vec4 const &v) { return v.x < -v.w * guard; }) || all([&](glm::vec4 const &v) { return v.y > v.w * guard; }) ||
		       all([&](glm::vec4 const &v) { return v.y < -v.w * guard; });
	};
	// clip-space change per metre of height
	glm::vec4 const up = ViewProjection * glm::vec4(0.0f, 1.0f, 0.0f, 0.0f);

	for (auto const &entry : m_tiles)
	{
		tile const &t = entry.second;
		if (t.level == 0 || t.empty || t.slot.texture == null_handle)
			continue;
		std::size_t const textureid = GfxRenderer->Texture(t.slot.texture).get_id();
		if (textureid == 0 || textureid == static_cast<std::size_t>(static_cast<std::uint32_t>(-1)))
			continue;

		bool const draped = m_config.drape && !t.heights.empty();
		double const flat = m_config.height;
		double const lift = m_config.lift;
		double const ylo = draped ? t.height_min + lift : flat;
		double const yhi = draped ? t.height_max + lift : flat;

		// world extent of the tile; u runs west->east (-x), v runs north->south (-z), matching the image rows
		glm::dvec2 const corner = tile_corner(entry.first);
		auto const relative = [&](double U, double V) { return glm::vec3(glm::dvec3(corner.x - U * tile_size, 0.0, corner.y - V * tile_size) - CameraPos); };
		// the projection is linear before the divide, so clip positions interpolate exactly: c = c00 + du*u + dv*v + up*height
		glm::vec4 const c00 = ViewProjection * glm::vec4(relative(0.0, 0.0), 1.0f);
		glm::vec4 const du = ViewProjection * glm::vec4(relative(1.0, 0.0), 1.0f) - c00;
		glm::vec4 const dv = ViewProjection * glm::vec4(relative(0.0, 1.0), 1.0f) - c00;
		auto const clip = [&](float U, float V, double Height) { return c00 + du * U + dv * V + up * static_cast<float>(Height); };
		glm::vec4 const box[8] = {clip(0, 0, ylo), clip(1, 0, ylo), clip(1, 1, ylo), clip(0, 1, ylo), clip(0, 0, yhi), clip(1, 0, yhi), clip(1, 1, yhi), clip(0, 1, yhi)};
		if (outside(box, 8))
			continue;

		// ImGui interpolates texture coordinates affinely, so subdivide finer where the camera is close;
		// draped tiles also need enough segments to follow the ground
		double const nearestx = std::clamp(CameraPos.x, corner.x - tile_size, corner.x);
		double const nearestz = std::clamp(CameraPos.z, corner.y - tile_size, corner.y);
		double const nearesty = std::clamp(CameraPos.y, ylo, yhi);
		double const distance = glm::length(glm::dvec3(nearestx, nearesty, nearestz) - CameraPos);
		double const step = std::clamp(distance * 0.2, 4.0, tile_size);
		int segments = std::clamp(static_cast<int>(std::ceil(tile_size / step)), 1, 64);
		if (draped)
			segments = std::max(segments, distance < 300.0 ? ground_grid : distance < 800.0 ? ground_grid / 2 : ground_grid / 4);
		float const segmentsize = 1.0f / static_cast<float>(segments);
		// the grid points of the heights are taken as they are where the segments fall on them
		int const stride = (draped && ground_grid % segments == 0) ? ground_grid / segments : 0;
		auto const height_at = [&](int I, int J) {
			if (!draped)
				return flat;
			if (stride > 0)
				return static_cast<double>(t.heights[static_cast<std::size_t>(J * stride) * (ground_grid + 1) + I * stride]) + lift;
			return sample_heights(t.heights, I * segmentsize, J * segmentsize) + lift;
		};

		// each point of the grid is projected once, with the sides of the view it's beyond: a quad wholly inside goes
		// straight to the draw list, one wholly beyond a side is skipped, only the ones across an edge are clipped
		int const side = segments + 1;
		static std::vector<clip_vertex> points;
		static std::vector<std::uint8_t> codes;
		points.resize(static_cast<std::size_t>(side) * side);
		codes.resize(points.size());
		for (int j = 0; j < side; ++j)
			for (int i = 0; i < side; ++i)
			{
				auto const index = static_cast<std::size_t>(j) * side + i;
				float const u = i * segmentsize, v = j * segmentsize;
				glm::vec4 const position = clip(u, v, height_at(i, j));
				points[index] = {position, {u, v}};
				codes[index] = static_cast<std::uint8_t>((position.w < near_w ? 1 : 0) | (position.x > position.w * guard ? 2 : 0) | (position.x < -position.w * guard ? 4 : 0) |
				                                         (position.y > position.w * guard ? 8 : 0) | (position.y < -position.w * guard ? 16 : 0));
			}

		drawlist->PushTextureID((ImTextureID)(intptr_t)(textureid));
		for (int j = 0; j < segments; ++j)
			for (int i = 0; i < segments; ++i)
			{
				if (static_cast<std::size_t>(drawlist->VtxBuffer.Size) + 16 > vertexbudget)
				{
					drawlist->PopTextureID();
					return;
				}
				std::size_t const corners[4] = {static_cast<std::size_t>(j) * side + i, static_cast<std::size_t>(j) * side + i + 1, static_cast<std::size_t>(j + 1) * side + i + 1,
				                                static_cast<std::size_t>(j + 1) * side + i};
				auto const all = codes[corners[0]] & codes[corners[1]] & codes[corners[2]] & codes[corners[3]];
				if (all != 0)
					continue; // beyond one side of the view
				auto const any = codes[corners[0]] | codes[corners[1]] | codes[corners[2]] | codes[corners[3]];
				if (any == 0)
				{
					drawlist->PrimReserve(6, 4);
					auto const base = static_cast<ImDrawIdx>(drawlist->_VtxCurrentIdx);
					drawlist->PrimWriteIdx(base);
					drawlist->PrimWriteIdx(static_cast<ImDrawIdx>(base + 1));
					drawlist->PrimWriteIdx(static_cast<ImDrawIdx>(base + 2));
					drawlist->PrimWriteIdx(base);
					drawlist->PrimWriteIdx(static_cast<ImDrawIdx>(base + 2));
					drawlist->PrimWriteIdx(static_cast<ImDrawIdx>(base + 3));
					for (auto const corner : corners)
						drawlist->PrimWriteVtx(toscreen(points[corner].position), ImVec2(points[corner].uv.x, points[corner].uv.y), color);
					continue;
				}

				// clip against the near plane and the (slightly widened) sides of the view
				clip_vertex quad[4] = {points[corners[0]], points[corners[1]], points[corners[2]], points[corners[3]]};
				clip_vertex buffer0[12], buffer1[12];
				int count = clip_polygon(quad, 4, buffer0, [](glm::vec4 const &v) { return v.w - near_w; });
				count = clip_polygon(buffer0, count, buffer1, [&](glm::vec4 const &v) { return v.w * guard - v.x; });
				count = clip_polygon(buffer1, count, buffer0, [&](glm::vec4 const &v) { return v.w * guard + v.x; });
				count = clip_polygon(buffer0, count, buffer1, [&](glm::vec4 const &v) { return v.w * guard - v.y; });
				count = clip_polygon(buffer1, count, buffer0, [&](glm::vec4 const &v) { return v.w * guard + v.y; });
				if (count < 3)
					continue;

				drawlist->PrimReserve((count - 2) * 3, count);
				auto const base = static_cast<ImDrawIdx>(drawlist->_VtxCurrentIdx);
				for (int k = 1; k + 1 < count; ++k)
				{
					drawlist->PrimWriteIdx(base);
					drawlist->PrimWriteIdx(static_cast<ImDrawIdx>(base + k));
					drawlist->PrimWriteIdx(static_cast<ImDrawIdx>(base + k + 1));
				}
				for (int k = 0; k < count; ++k)
					drawlist->PrimWriteVtx(toscreen(buffer0[k].position), ImVec2(buffer0[k].uv.x, buffer0[k].uv.y), color);
			}
		drawlist->PopTextureID();
	}
}

bool editor_orthophoto::hurry_tile(tile_key const &Key, int const Distance)
{
	// as update() does: nothing asked for outside the download area, nor outside the area the service covers, where the requests
	// can't be answered
	if (outside_area(Key))
		return false;
	auto &t{m_tiles[Key]};
	if (false == in_service_area(Key.first, Key.second))
		t.empty = true;
	if (t.empty)
		return false;
	auto const level{first_level(t, level_for(Distance, m_config.hires))};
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
		std::lock_guard<std::mutex> lock(m_mutex);
		m_focus = m_camera_tile;
	}
	auto const a{camera_tile(glm::dvec3{Min.x, 0.0, Min.y})};
	auto const b{camera_tile(glm::dvec3{Max.x, 0.0, Max.y})};
	tile_key const first{std::min(a.first, b.first), std::min(a.second, b.second)};
	tile_key const last{std::max(a.first, b.first), std::max(a.second, b.second)};
	auto const centre{m_camera_tile};
	int const radius = m_config.radius;
	std::vector<tile_key> keys;
	for (int y = first.second; y <= last.second; ++y)
		for (int x = first.first; x <= last.first; ++x)
		{
			tile_key const key{x, y};
			auto const distance{std::max(std::abs(x - centre.first), std::abs(y - centre.second))};
			if (distance <= radius && hurry_tile(key, distance))
				keys.push_back(key);
		}
	auto const count{keys.size()};
	{
		std::lock_guard<std::mutex> lock(m_mutex);
		m_urgent.clear();
		m_urgent.insert(keys.begin(), keys.end());
	}
	m_wakeup.notify_all();
	return count;
}
