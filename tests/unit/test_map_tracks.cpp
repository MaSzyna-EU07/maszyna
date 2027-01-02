// The tracks over the map of the editor (editor/editorMapTracks): what is asked of the service at which zoom, and the lines drawn
// again from its picture.

#include "stdafx.h"
#include "doctest.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "editor/editorMapTracks.hpp"

namespace
{

// a picture without a track, rgba
std::vector<std::uint8_t> clearPicture(map_tracks::Size const &Size)
{
	return std::vector<std::uint8_t>(static_cast<std::size_t>(Size.width) * Size.height * 4, 0);
}

// a track across the whole picture in one row of it
std::vector<std::uint8_t> trackInRow(map_tracks::Size const &Size, int const Row)
{
	auto picture{clearPicture(Size)};
	for (int x = 0; x < Size.width; ++x)
		picture[(static_cast<std::size_t>(Row) * Size.width + x) * 4 + 3] = 255;
	return picture;
}

struct Pixel
{
	int grey{0};
	int alpha{0};
	bool operator==(Pixel const &) const = default;
};

Pixel at(std::vector<std::uint8_t> const &Drawn, map_tracks::Size const &Size, int const X, int const Y)
{
	auto const place{(static_cast<std::size_t>(Y) * Size.width + X) * 4};
	return {Drawn[place], Drawn[place + 3]};
}

} // namespace

TEST_CASE("the tracks are asked for twice as fine as the map, and never coarser than their service draws them")
{
	map_tracks::Size const map{600, 400};
	CHECK(map_tracks::Asked(map, 2.0) == map_tracks::Size{1200, 800});
	CHECK(map_tracks::Asked(map, 25.0) == map_tracks::Size{1200, 800});
	CHECK(map_tracks::Asked(map, 50.0) == map_tracks::Size{2400, 1600});
	CHECK(map_tracks::Asked({2048, 1000}, 8.0) == map_tracks::Size{4096, 2000});
}

TEST_CASE("no tracks are asked for once the picture would be too big, nor for a map of no size")
{
	CHECK(map_tracks::Asked({600, 400}, 85.0).has_value());
	CHECK_FALSE(map_tracks::Asked({600, 400}, 86.0).has_value());
	CHECK_FALSE(map_tracks::Asked({400, 600}, 86.0).has_value());
	CHECK_FALSE(map_tracks::Asked({0, 400}, 8.0).has_value());
	CHECK_FALSE(map_tracks::Asked({600, 400}, 0.0).has_value());
}

TEST_CASE("the address asks for the railway without the trams, a style for each layer")
{
	auto const url{map_tracks::Url({500000.0, 300000.0}, {501200.0, 300800.0}, {1200, 800})};
	auto const valueOf = [&url](std::string const &Name) {
		auto const begin{url.find("&" + Name + "=")};
		REQUIRE(begin != std::string::npos);
		auto const from{begin + Name.size() + 2};
		return url.substr(from, url.find('&', from) - from);
	};
	CHECK(valueOf("BBOX") == "500000.0,300000.0,501200.0,300800.0");
	CHECK(valueOf("WIDTH") == "1200");
	CHECK(valueOf("HEIGHT") == "800");
	CHECK(valueOf("SRS") == "EPSG:2180");
	auto const layers{valueOf("LAYERS")};
	CHECK(layers.find("LKNelJ") != std::string::npos);
	CHECK(layers.find("LKZelD") != std::string::npos);
	CHECK(layers.find("LTra") == std::string::npos);
	CHECK(valueOf("STYLES") == std::string(static_cast<std::size_t>(std::ranges::count(layers, ',')), ','));
}

TEST_CASE("a track is a black line with a white edge, clear around it")
{
	map_tracks::Size const map{40, 30};
	map_tracks::Size const picture{80, 60};
	auto const drawn{map_tracks::Drawn(trackInRow(picture, 30), picture, map, 8.0)};
	REQUIRE(drawn.size() == 40u * 30u * 4u);
	CHECK(at(drawn, map, 20, 15) == Pixel{0, 255});
	CHECK(at(drawn, map, 20, 14) == Pixel{0, 255});
	CHECK(at(drawn, map, 20, 13) == Pixel{255, 255});
	CHECK(at(drawn, map, 20, 17) == Pixel{255, 127});
	CHECK(at(drawn, map, 20, 10) == Pixel{255, 0});
	CHECK(at(drawn, map, 20, 20) == Pixel{255, 0});
	// to both sides of the map
	CHECK(at(drawn, map, 0, 15) == Pixel{0, 255});
	CHECK(at(drawn, map, 39, 15) == Pixel{0, 255});
}

TEST_CASE("close in the line is thinner, so the tracks of a station stay apart")
{
	map_tracks::Size const map{40, 30};
	map_tracks::Size const picture{80, 60};
	auto const blackness = [&](double const Scale) {
		auto const drawn{map_tracks::Drawn(trackInRow(picture, 30), picture, map, Scale)};
		auto sum{0};
		for (int y = 0; y < map.height; ++y)
			sum += (255 - at(drawn, map, 20, y).grey) * at(drawn, map, 20, y).alpha / 255;
		return sum;
	};
	CHECK(blackness(2.0) < blackness(8.0));
	CHECK(blackness(2.0) > 255);
}

TEST_CASE("a track of a much finer picture isn't lost in the map")
{
	map_tracks::Size const map{40, 30};
	map_tracks::Size const picture{400, 300};
	auto const drawn{map_tracks::Drawn(trackInRow(picture, 155), picture, map, 125.0)};
	for (int x = 0; x < map.width; ++x)
		CHECK(at(drawn, map, x, 15) == Pixel{0, 255});
}

TEST_CASE("a picture without a track is clear, a damaged one gives nothing")
{
	map_tracks::Size const map{40, 30};
	map_tracks::Size const picture{80, 60};
	auto const drawn{map_tracks::Drawn(clearPicture(picture), picture, map, 8.0)};
	REQUIRE(drawn.size() == 40u * 30u * 4u);
	for (int y = 0; y < map.height; ++y)
		for (int x = 0; x < map.width; ++x)
			REQUIRE(at(drawn, map, x, y).alpha == 0);
	CHECK(map_tracks::Drawn(std::vector<std::uint8_t>(100, 255), picture, map, 8.0).empty());
}

TEST_CASE("a picture without transparency isn't taken for tracks all over the map")
{
	map_tracks::Size const map{40, 30};
	map_tracks::Size const picture{80, 60};
	CHECK(map_tracks::Drawn(std::vector<std::uint8_t>(80u * 60u * 4u, 255), picture, map, 8.0).empty());
}
