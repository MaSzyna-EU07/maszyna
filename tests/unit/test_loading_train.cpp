/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the train of the loading screen: the miniatures of the player's train and the signal ahead of it (application/loadingconsist.h)

#include "stdafx.h"
#include "doctest.h"
#include "application/loadingconsist.h"

#include <algorithm>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace
{

std::string const electric{"!=e,EP08\r\n*102E=?\r\n@102E=1\r\n102E-006-HIST.mat=102E,EP08,EP08-006//v2,EP08-006,PKPIC\r\n102E-007=102E_IC,EP08\r\n102E-008=102E_IC\r\n"};
std::string const coaches{"!=B,B10\nB11-1.mat=B91,b11,b11-1\n"};

std::string texturesOf(std::string const &folder)
{
	if (folder == "pkp\\ep08_v1")
		return electric;
	return folder == "pkp\\z2_v1" ? coaches : std::string{};
}

scenario_index::Vehicle vehicle(std::string const &name, std::string const &folder, std::string const &skin)
{
	scenario_index::Vehicle result;
	result.name = name;
	result.folder = folder;
	result.skin = skin;
	return result;
}

// a picture of the given rows, b for the background and x for the vehicle
std::vector<std::uint8_t> picture(std::string const &pixels)
{
	std::vector<std::uint8_t> result;
	for (auto const pixel : pixels)
	{
		if (pixel == 'b')
			result.insert(result.end(), {153, 178, 204, 255});
		else
			result.insert(result.end(), {20, 90, 40, 255});
	}
	return result;
}

} // namespace

TEST_CASE("the miniature of a vehicle is that of its skin, or of its kind")
{
	auto const own{MiniatureOf(electric, "102e-006-hist")};
	REQUIRE(own.has_value());
	CHECK(own->own == "ep08-006");
	CHECK(own->kind == "ep08");
	CHECK(own->drive == LoadingDrive::electric);
	auto const kind{MiniatureOf(electric, "102e-007")};
	REQUIRE(kind.has_value());
	CHECK(kind->own.empty());
	CHECK(kind->kind == "ep08");
	auto const nameless{MiniatureOf(electric, "102e-008")};
	REQUIRE(nameless.has_value());
	CHECK(nameless->kind.empty());
	CHECK(nameless->drive == LoadingDrive::electric);
	CHECK_FALSE(MiniatureOf(electric, "102e").has_value());
	CHECK_FALSE(MiniatureOf("", "102e-006-hist").has_value());
	auto const coach{MiniatureOf(coaches, "b11-1")};
	REQUIRE(coach.has_value());
	CHECK(coach->drive == LoadingDrive::none);
}

TEST_CASE("the train of the player is the one with their vehicle")
{
	scenario_index::FileContents scenario;
	scenario.trainsets.resize(2);
	scenario.trainsets[0].vehicles = {vehicle("other", "pkp\\z2_v1", "b11-1")};
	scenario.trainsets[1].vehicles = {vehicle("Posp_1", "pkp\\ep08_v1", "102E-006-HIST"), vehicle("coach", "pkp\\z2_v1", "B11-1"), vehicle("unknown", "none", "none")};
	auto const train{MiniaturesOf(scenario, "posp_1", texturesOf)};
	REQUIRE(train.size() == 3);
	CHECK(train[0].own == "ep08-006");
	CHECK(train[1].own == "b11-1");
	CHECK(train[2].own.empty());
	CHECK(train[2].kind.empty());
	// the free camera: a train with a driver, when there's one
	CHECK(MiniaturesOf(scenario, "ghostview", texturesOf).empty());
	scenario.trainsets[1].vehicles[0].driver = "headdriver";
	CHECK(MiniaturesOf(scenario, "ghostview", texturesOf).size() == 3);
}

TEST_CASE("the background of a miniature is cut out, its colour inside of the vehicle stays")
{
	// the one in the middle isn't reached from the edges
	auto rgba{picture("bbbbb"
	                  "bxxxb"
	                  "bxbxb"
	                  "bxxxb"
	                  "xxxxx")};
	CutOutMiniature(rgba, 5);
	CHECK(rgba[3] == 0);
	CHECK(rgba[(1 * 5 + 1) * 4 + 3] == 255);
	CHECK(rgba[(2 * 5 + 2) * 4 + 3] == 255);
	auto const top{TopOfPicture(rgba, 5)};
	CHECK(top.x == doctest::Approx(1.f));
	CHECK(top.y == doctest::Approx(1.f));
	// a transparent pixel takes the colour beside it, for the filtering
	CHECK(rgba[1 * 5 * 4] == 20);

	std::vector<std::uint8_t> none;
	CutOutMiniature(none, 0);
	CHECK(none.empty());
}

TEST_CASE("a roof painted almost as the background stays, an uneven background goes")
{
	auto roof{picture("bbbb"
	                  "xxxx"
	                  "xxxx")};
	for (std::size_t channel{4 * 4}; channel < 8 * 4; ++channel)
		roof[channel] = channel % 4 == 3 ? 255 : static_cast<std::uint8_t>(roof[channel % 4] - 11);
	CutOutMiniature(roof, 4);
	CHECK(roof[4 * 4 + 3] > 0);

	auto uneven{picture("bbbb"
	                    "bbbb"
	                    "xxxx")};
	uneven[2 * 4] -= 10;
	uneven[6 * 4] -= 9;
	CutOutMiniature(uneven, 4);
	CHECK(uneven[2 * 4 + 3] == 0);
	CHECK(uneven[6 * 4 + 3] == 0);
}

TEST_CASE("a few pixels over a flat roof are cut out, a pantograph stays")
{
	auto coach{picture("bbbbbb"
	                   "bxbxbb"
	                   "xxxxxx"
	                   "xxxxxx"
	                   "xxxxxx")};
	CutOutMiniature(coach, 6);
	CHECK(coach[(1 * 6 + 1) * 4 + 3] == 0);
	CHECK(coach[(1 * 6 + 3) * 4 + 3] == 0);
	CHECK(TopOfPicture(coach, 6).y == doctest::Approx(2.f));

	auto locomotive{picture("bbbbbb"
	                        "bxxbbb"
	                        "bxbbbb"
	                        "xxxxxx"
	                        "xxxxxx")};
	CutOutMiniature(locomotive, 6);
	CHECK(locomotive[(1 * 6 + 1) * 4 + 3] == 255);
}

TEST_CASE("a miniature is made twice as large, one colour stays even")
{
	auto const original{picture("bbb"
	                            "bbb")};
	auto const large{EnlargedMiniature(original, 3)};
	REQUIRE(large.size() == original.size() * 4);
	auto const pixels{std::span{large}};
	CHECK(std::ranges::equal(pixels.first(4), pixels.last(4)));
	CHECK(large[3] == original[3]);
}

TEST_CASE("the signal clears well ahead of the train")
{
	CHECK(AspectOf(0.f).name == "S1");
	CHECK(AspectOf(0.15f).name == "S13");
	CHECK(AspectOf(0.65f).name == "S3");
	CHECK(AspectOf(0.75f).name == "S2");
	CHECK(AspectOf(1.f).name == "S2");
	CHECK(DistantAspectOf(AspectOf(0.f)).name == "Os1");
	CHECK(DistantAspectOf(AspectOf(0.15f)).name == "Os4");
	CHECK(DistantAspectOf(AspectOf(0.5f)).name == "Os4");
	CHECK(DistantAspectOf(AspectOf(1.f)).name == "Os2");
	CHECK(DistantAspectOf(SubstituteAspect()).name == "Os1");
	CHECK(SubstituteAspect().red == SignalLight::steady);
	CHECK(SubstituteAspect().white == SignalLight::blinking);
}
