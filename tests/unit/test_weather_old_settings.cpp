#include "stdafx.h"
#include "doctest.h"

#include "environment/climate.h"
#include "environment/weather.h"

#include <array>
#include <optional>
#include <string>
#include <vector>

// what the old settings of the weather, one number of the overcast and the range of the fog, are taken for (environment/weather.cpp),
// and the names of the clouds and of the kinds of weather (environment/climate.cpp), as they work today

namespace {

void check_clouds(float const Overcast, std::vector<cloud_layer> const &Expected) {
	CAPTURE(Overcast);
	auto const clouds{clouds_from_overcast(Overcast)};
	REQUIRE(clouds.size() == Expected.size());
	for (std::size_t index{0}; index < clouds.size(); ++index) {
		CAPTURE(index);
		CHECK(clouds[index].type == Expected[index].type);
		CHECK(clouds[index].coverage == doctest::Approx(Expected[index].coverage));
		CHECK(clouds[index].base == doctest::Approx(Expected[index].base));
		CHECK(clouds[index].top == doctest::Approx(Expected[index].top));
		CHECK(clouds[index].density == doctest::Approx(Expected[index].density));
	}
}

} // namespace

TEST_CASE("weather of the old settings: the clouds of the overcast") {
	using enum cloud_type;
	// fair weather, its heaps growing with the cover, under a high veil
	check_clouds(0.f, {{cirrus, 0.15f, 8200.f, 9000.f, 1.f}, {cumulus, 0.05f, 1200.f, 2000.f, 1.f}});
	check_clouds(0.5f, {{cirrus, 0.3f, 8200.f, 9000.f, 1.f}, {cumulus, 0.45f, 1200.f, 2800.f, 1.f}});
	check_clouds(0.7f, {{cirrus, 0.36f, 8200.f, 9000.f, 1.f}, {stratocumulus, 0.69f, 1000.f, 1700.f, 1.f}, {altocumulus, 0.3f, 3600.f, 4000.f, 1.f}});
	check_clouds(0.93f, {{cirrus, 0.429f, 8200.f, 9000.f, 1.f}, {stratocumulus, 0.965f, 700.f, 1500.f, 1.f}, {altostratus, 0.6f, 3500.f, 5000.f, 1.f}});
	check_clouds(1.f, {{stratocumulus, 1.f, 700.f, 1500.f, 1.f}, {altostratus, 0.6f, 3500.f, 5000.f, 1.f}});
	// rain or snow: a sheet lower and denser the heavier it falls, with storms in the heaviest
	check_clouds(1.5f, {{nimbostratus, 1.f, 450.f, 3500.f, 1.25f}});
	check_clouds(2.f, {{nimbostratus, 1.f, 300.f, 3500.f, 1.5f}, {cumulonimbus, 0.3f, 600.f, 9000.f, 1.f}});
	// past the ends of the scale
	CHECK(clouds_from_overcast(-1.f) == clouds_from_overcast(0.f));
	CHECK(clouds_from_overcast(5.f) == clouds_from_overcast(2.f));
}

TEST_CASE("weather of the old settings: the visibility of the range of the fog") {
	CHECK(visibility_from_fog_range(2000.f, 0.f) == doctest::Approx(5000.f));
	// an overcast over a half thickens the fog
	CHECK(visibility_from_fog_range(2000.f, 0.5f) == doctest::Approx(5000.f));
	CHECK(visibility_from_fog_range(2000.f, 1.f) == doctest::Approx(2500.f));
	CHECK(visibility_from_fog_range(2000.f, 2.f) == doctest::Approx(1250.f));
	// from 10 m to 200 km
	CHECK(visibility_from_fog_range(1.f, 0.f) == doctest::Approx(10.f));
	CHECK(visibility_from_fog_range(1e6f, 0.f) == doctest::Approx(200000.f));
	// and back
	CHECK(fog_range_from_visibility(5000.f, 0.f) == doctest::Approx(2000.f));
	CHECK(fog_range_from_visibility(2500.f, 1.f) == doctest::Approx(2000.f));
}

TEST_CASE("weather: the clouds by their names") {
	for (auto index{0}; index < static_cast<int>(cloud_type::count); ++index) {
		auto const type{static_cast<cloud_type>(index)};
		auto const &genus{cloud_genus_info(type)};
		CAPTURE(genus.name);
		CHECK(cloud_type_from_name(genus.name) == std::optional{type});
		CHECK(cloud_type_from_name(genus.abbreviation) == std::optional{type});
	}
	CHECK(cloud_type_from_name("CumuloNimbus") == std::optional{cloud_type::cumulonimbus});
	CHECK(cloud_type_from_name("TCU") == std::optional{cloud_type::towering_cumulus});
	// also in one word
	CHECK(cloud_type_from_name("ToweringCumulus") == std::optional{cloud_type::towering_cumulus});
	CHECK_FALSE(cloud_type_from_name("fog").has_value());
	CHECK_FALSE(cloud_type_from_name("").has_value());
}

TEST_CASE("climate: the kinds of weather by their names") {
	std::array<std::string, 12> const names{"typical", "fair", "overcast", "precipitation", "showers", "storm", "fog", "frost", "thaw", "blizzard", "gale", "heat"};
	REQUIRE(static_cast<std::size_t>(climate::preset::count) == names.size());
	for (std::size_t index{0}; index < names.size(); ++index) {
		CAPTURE(index);
		auto const preset{static_cast<climate::preset>(index)};
		CHECK(climate::preset_name(preset) == names[index]);
		CHECK(climate::preset_from_name(names[index]) == std::optional{preset});
	}
	CHECK(climate::preset_from_name("BlizzARD") == std::optional{climate::preset::blizzard});
	CHECK_FALSE(climate::preset_from_name("hail").has_value());
	// a number which is none of them
	CHECK(climate::preset_name(climate::preset::count) == names[0]);
}
