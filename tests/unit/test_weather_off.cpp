#include "stdafx.h"
#include "doctest.h"

// the weather model turned off (the default) leaves the simulator as it was before the model: every place the model reaches into
// what is drawn or simulated gives, with the switches off, the value it had before, whatever the weather is like. each case here
// takes the worst weather (thick ice on the wires, a gale, deep snow) and checks that value, and then that the same weather with
// the switch on does change it, so the case can't pass by checking nothing.
// the last case keeps the renderers from reading the weather past the places checked here

#include "environment/liveweather.h"
#include "environment/psychrometry.h"
#include "physics/weatherphysics.h"
#include "rendering/common/wireice.h"
#include "rendering/geometrybank.h"
#include "utilities/Globals.h"
#include "vehicle/aiwire.h"
#include "world/tractionsway.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace {

using weather_mode = global_settings::weather_mode;

// the wires as iced as they get, seen by the colour pass of a 1080 lines high target
gfx::wire_ice_state iced_wires(float const Ice) {
	gfx::wire_ice_state state;
	state.weather = true;
	state.ice = Ice;
	state.kinds = glm::vec4{0.4f, 0.3f, 0.2f, 0.1f} * Ice;
	state.colour_pass = true;
	state.across = true;
	state.projection_y = 1.7f;
	state.target_height = 1080;
	return state;
}

// two wires along a span of 60 m from Point1 along x, their texture x a mark the cut would overwrite
gfx::vertex_array span_lines(glm::dvec3 const &Origin, glm::dvec3 const &Point1) {
	gfx::vertex_array lines;
	for (auto const height : {5.6f, 7.0f}) {
		auto const from{glm::vec3{Point1 - Origin} + glm::vec3{0.f, height, 0.f}};
		lines.emplace_back(from, glm::vec3{0.f, 1.f, 0.f}, glm::vec2{7.f, 3.f});
		lines.emplace_back(from + glm::vec3{60.f, 0.f, 0.f}, glm::vec3{0.f, 1.f, 0.f}, glm::vec2{7.f, 3.f});
	}
	return lines;
}

bool same(gfx::vertex_array const &Left, gfx::vertex_array const &Right) {
	if (Left.size() != Right.size())
		return false;
	for (std::size_t i = 0; i < Left.size(); ++i) {
		if ((Left[i].position != Right[i].position) || (Left[i].normal != Right[i].normal) || (Left[i].texture != Right[i].texture))
			return false;
	}
	return true;
}

std::string read_file(std::filesystem::path const &Path) {
	std::ifstream file{Path, std::ios::binary};
	return std::string{std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{}};
}

} // namespace

TEST_CASE("weather off: the settings before eu07.ini is read keep the whole weather model off") {
	auto const settings{std::make_unique<global_settings>()};
	CHECK_FALSE(settings->physics_weather.enabled);
	CHECK_FALSE(settings->physics_snow);
	CHECK(settings->gfx_snow == 0);
	CHECK_FALSE(settings->gfx_wetsurfaces);
	CHECK_FALSE(settings->gfx_precipitation_flakes);
	CHECK(settings->WeatherMode == weather_mode::scenery);
	CHECK_FALSE(settings->WeatherSceneryModel);
	CHECK_FALSE(settings->weather_model());
	CHECK_FALSE(weather_physics::wires_sway(settings->physics_weather));
	// the parts of the weather in the physics stay on, so physics.weather alone turns the whole of it on
	auto physics{settings->physics_weather};
	physics.enabled = true;
	CHECK(weather_physics::wires_sway(physics));
	physics.wire_wind = false;
	CHECK_FALSE(weather_physics::wires_sway(physics));
}

TEST_CASE("weather off: the weather section of a scenery is taken by the full model only when asked, the other modes always") {
	using enum global_settings::weather_mode;
	auto const settings{std::make_unique<global_settings>()};
	CHECK_FALSE(settings->weather_model());
	settings->WeatherSceneryModel = true;
	CHECK(settings->weather_model());
	settings->WeatherSceneryModel = false;
	for (auto const mode : {manual, automatic, preset, live}) {
		settings->WeatherMode = mode;
		CHECK(settings->weather_model());
	}
}

TEST_CASE("weather off: a network session and a test run turn the weather model off whatever eu07.ini says") {
	auto const everything_on{[](global_settings &Settings) {
		Settings.physics_weather.enabled = true;
		Settings.physics_snow = true;
		Settings.WeatherMode = weather_mode::live;
		Settings.WeatherSceneryModel = true;
		Settings.gfx_snow = 2;
		Settings.gfx_wetsurfaces = true;
		Settings.gfx_precipitation_flakes = true;
	}};
	enum class run { server, client, test };
	for (auto const kind : {run::server, run::client, run::test}) {
		CAPTURE(static_cast<int>(kind));
		auto const settings{std::make_unique<global_settings>()};
		everything_on(*settings);
		if (kind == run::server)
			settings->network_servers.emplace_back("tcp", "0.0.0.0:7424");
		else if (kind == run::client)
			settings->network_client.emplace("tcp", "127.0.0.1:7424");
		else
			settings->test.enabled = true;
		CHECK(settings->restrain_weather_model());
		CHECK_FALSE(settings->physics_weather.enabled);
		CHECK_FALSE(settings->physics_snow);
		CHECK(settings->WeatherMode == weather_mode::scenery);
		CHECK_FALSE(settings->WeatherSceneryModel);
		CHECK_FALSE(settings->weather_model());
		// what is only drawn is each machine's own
		CHECK(settings->gfx_snow == 2);
		CHECK(settings->gfx_wetsurfaces);
		CHECK(settings->gfx_precipitation_flakes);
		// nothing left to do the next time, as after the config block of a scenery which changes none of it
		CHECK_FALSE(settings->restrain_weather_model());
		// and a config block of a scenery turning one of them on again is undone as well
		settings->physics_weather.enabled = true;
		CHECK(settings->restrain_weather_model());
		CHECK_FALSE(settings->physics_weather.enabled);
	}
	// a plain session keeps what eu07.ini says
	auto const settings{std::make_unique<global_settings>()};
	everything_on(*settings);
	CHECK_FALSE(settings->restrain_weather_model());
	CHECK(settings->physics_weather.enabled);
	CHECK(settings->physics_snow);
	CHECK(settings->WeatherMode == weather_mode::live);
	CHECK(settings->WeatherSceneryModel);
}

TEST_CASE("weather off: iced wires are drawn as wires without any ice, once, in every pass") {
	for (auto const ice : {0.f, 0.0003f, 0.0019f, 0.002f, 0.0025f, 0.005f, 0.05f, std::numeric_limits<float>::infinity(), std::numeric_limits<float>::quiet_NaN()}) {
		for (auto const colourpass : {true, false}) {
			CAPTURE(ice);
			CAPTURE(colourpass);
			auto state{iced_wires(ice)};
			state.colour_pass = colourpass;
			state.weather = false;
			auto const draw{gfx::wire_ice_plan(state)};
			// the very values the draw of a span had before there was any ice
			CHECK(draw.thickness == 0.f);
			CHECK(draw.kinds_mm == glm::vec4{0.f});
			CHECK_FALSE(draw.wider);
			CHECK(draw.pixel == 0.f);
			CHECK(draw.opacity == 0.f);
		}
	}
	// the same wires with the weather in the physics are drawn iced and wider: the switch is what the case above checks
	auto const draw{gfx::wire_ice_plan(iced_wires(0.005f))};
	CHECK(draw.thickness == 0.005f);
	CHECK(draw.kinds_mm.x == doctest::Approx(2.f));
	CHECK(draw.wider);
}

TEST_CASE("wire ice: with the weather on the second pixel comes in between 1.5 and 2.5 mm, in the colour pass of the main view only") {
	// thinner than 1.5 mm: coloured and grown by the ice, a pixel wide
	auto const thin{gfx::wire_ice_plan(iced_wires(0.0015f))};
	CHECK(thin.thickness == 0.0015f);
	CHECK_FALSE(thin.wider);
	// half way at 2 mm, whole from 2.5 mm, never fainter with more ice
	auto const half{gfx::wire_ice_plan(iced_wires(0.002f))};
	CHECK(half.wider);
	CHECK(half.opacity == doctest::Approx(0.5f));
	auto previous{0.f};
	for (int tenth = 15; tenth <= 40; ++tenth) {
		// every tenth of a millimetre from 1.5 to 4 mm
		auto const draw{gfx::wire_ice_plan(iced_wires(static_cast<float>(tenth) * 0.0001f))};
		CHECK(draw.opacity >= previous);
		CHECK(draw.opacity <= 1.f);
		previous = draw.opacity;
	}
	CHECK(gfx::wire_ice_plan(iced_wires(0.0025f)).opacity == 1.f);
	CHECK(gfx::wire_ice_plan(iced_wires(0.05f)).opacity == 1.f);
	// the shadows, the reflections and the other passes draw the wires once; the ice still colours and thickens them
	auto pass{iced_wires(0.005f)};
	pass.colour_pass = false;
	CHECK_FALSE(gfx::wire_ice_plan(pass).wider);
	CHECK(gfx::wire_ice_plan(pass).thickness == 0.005f);
	// a span too short to have a horizontal across it: the second draw would land on the first
	auto shortspan{iced_wires(0.005f)};
	shortspan.across = false;
	CHECK_FALSE(gfx::wire_ice_plan(shortspan).wider);
	// the pixel is the one of the target drawn to: half the size on a target twice as high (gfx.buffer.percent), whatever the window
	auto const full{gfx::wire_ice_plan(iced_wires(0.005f))};
	auto doubled{iced_wires(0.005f)};
	doubled.target_height = 2160;
	CHECK(full.pixel == doctest::Approx(-2.f / (1.7f * 1080.f)));
	CHECK(gfx::wire_ice_plan(doubled).pixel == doctest::Approx(full.pixel * 0.5f));
	// the sign of the projection doesn't turn the shift round (a flipped projection of a renderer)
	auto flipped{iced_wires(0.005f)};
	flipped.projection_y = -1.7f;
	CHECK(gfx::wire_ice_plan(flipped).pixel == full.pixel);
	// no projection or no target: nothing to size the pixel by, one draw
	auto broken{iced_wires(0.005f)};
	broken.projection_y = 0.f;
	CHECK_FALSE(gfx::wire_ice_plan(broken).wider);
	broken = iced_wires(0.005f);
	broken.projection_y = std::numeric_limits<float>::quiet_NaN();
	CHECK_FALSE(gfx::wire_ice_plan(broken).wider);
	// a kind of the ice below zero (never, but it goes to a shader) colours nothing
	auto negative{iced_wires(0.005f)};
	negative.kinds = glm::vec4{-1.f, 0.001f, 0.f, 0.f};
	CHECK(gfx::wire_ice_plan(negative).kinds_mm == glm::vec4{0.f, 1.f, 0.f, 0.f});
}

TEST_CASE("weather off: the drawn lines and solids of a span are left exactly as they were made") {
	glm::dvec3 const origin{1000.0, 0.0, -2000.0};
	glm::dvec3 const point1{1010.0, 5.6, -1990.0};
	auto const point2{point1 + glm::dvec3{60.0, 0.0, 0.0}};
	auto const made{span_lines(origin, point1)};
	for (auto const lines : {true, false}) {
		CAPTURE(lines);
		auto vertices{made};
		traction_sway_vertices(vertices, lines, false, origin, point1, point2);
		CHECK(same(vertices, made));
	}
	// with the wind on the wires each of the two lines is cut into eight pieces, each vertex with its place along the span
	auto cut{made};
	traction_sway_vertices(cut, true, true, origin, point1, point2);
	REQUIRE(cut.size() == 2 * 8 * 2);
	CHECK(cut.front().texture.x == doctest::Approx(0.f));
	CHECK(cut[1].texture.x == doctest::Approx(0.125f));
	CHECK(cut[15].texture.x == doctest::Approx(1.f));
	CHECK(cut.front().position == made.front().position);
	CHECK(cut[15].position == made[1].position);
	// the triangles of the solids only get the places
	auto solid{made};
	traction_sway_vertices(solid, false, true, origin, point1, point2);
	REQUIRE(solid.size() == made.size());
	CHECK(solid[0].texture.x == doctest::Approx(0.f));
	CHECK(solid[1].texture.x == doctest::Approx(1.f));
	CHECK(solid[1].texture.y == 3.f);
	// a span shorter than a centimetre has no direction to cut along
	auto tiny{made};
	traction_sway_vertices(tiny, true, true, origin, point1, point1 + glm::dvec3{0.005, 0.0, 0.0});
	CHECK(same(tiny, made));
}

TEST_CASE("weather off: the adhesion in the rain and the snow is the float product the release works out, to the last bit") {
	// the friction of a track, the multiplier of the settings and the share of the weather name: every one with every other
	struct product {
		float track;
		float setting;
		float weather;
	};
	std::vector<product> products;
	for (auto const track : {0.15f, 0.25f, 0.33f, 0.2f, 0.1f, 0.4f, 0.17f}) {
		for (auto const setting : {1.f, 0.9f, 1.1f, 0.35f}) {
			for (auto const weather : {1.f, 0.85f, 0.75f})
				products.emplace_back(track, setting, weather);
		}
	}
	auto differing{0};
	for (auto const &[track, setting, weather] : products) {
		CAPTURE(track);
		CAPTURE(setting);
		CAPTURE(weather);
		// as the release has it: MyTrack->Friction() * Global.fFriction * Global.FrictionWeatherFactor, all float
		float const release{track * setting * weather};
		CHECK(weather_physics::plain_friction(track, setting, weather) == static_cast<double>(release));
		// the product finished in double, as the weather model first had it
		if (static_cast<double>(track * setting) * static_cast<double>(weather) != static_cast<double>(release))
			++differing;
	}
	// the two do differ, so the check above tells them apart
	CHECK(differing > 0);
}

TEST_CASE("weather off: without a dew point the snow is told from the rain by the air temperature alone, at 1 degree") {
	for (int eighth = -48; eighth <= 48; ++eighth) {
		// every eighth of a degree from -6 to 6
		auto const temperature{static_cast<float>(eighth) * 0.125f};
		CAPTURE(temperature);
		// as the release has it: rain above 1 degree, snow otherwise
		CHECK(psychrometry::is_snow(psychrometry::falling_kind(temperature, std::nullopt, std::nullopt)) == (false == (temperature > 1.f)));
		// and what a description says of the kind wins whatever the temperature
		CHECK_FALSE(psychrometry::is_snow(psychrometry::falling_kind(temperature, std::nullopt, true)));
		CHECK(psychrometry::is_snow(psychrometry::falling_kind(temperature, std::nullopt, false)));
	}
	// a dew point (weather.scenerymodel, or a mode other than scenery) does change it: dry air at 2 degrees snows
	CHECK(psychrometry::is_snow(psychrometry::falling_kind(2.f, 0.5f, std::nullopt)));
	CHECK_FALSE(psychrometry::is_snow(psychrometry::falling_kind(2.f, std::nullopt, std::nullopt)));
}

TEST_CASE("weather off: a wire that isn't blown aside is met where it was, to the last bit") {
	glm::dvec3 const front{0.0, 0.0, 1.0};
	glm::dvec3 const up{0.0, 1.0, 0.0};
	glm::dvec3 const left{1.0, 0.0, 0.0};
	glm::dvec3 const pantograph{3.0, 4.2, 10.0};
	// a span a little to the side of the slide and skewed against the track
	auto const contact{ai_wire::span_contact(glm::dvec3{3.3, 5.6, -20.0}, glm::dvec3{-0.4, 0.3, 60.0}, pantograph, front, up, left, 0.5)};
	REQUIRE(contact.within);
	auto const still{ai_wire::moved(contact, glm::dvec3{0.0}, up, left, 0.5)};
	CHECK(still.within == contact.within);
	CHECK(still.vertical == contact.vertical);
	CHECK(still.horizontal == contact.horizontal);
	CHECK(still.parameter == contact.parameter);
	CHECK(still.offset == contact.offset);
	CHECK(ai_wire::reaches(still, 0.5, 3.0) == ai_wire::reaches(contact, 0.5, 3.0));
	// a wire blown a metre and a half aside leaves the slide, for the pantograph and the AI alike
	auto const blown{ai_wire::moved(contact, glm::dvec3{1.5, 0.0, 0.0}, up, left, 0.5)};
	CHECK(ai_wire::reaches(contact, 0.5, 3.0));
	CHECK_FALSE(ai_wire::reaches(blown, 0.5, 3.0));
	CHECK(blown.horizontal == doctest::Approx(contact.horizontal + 1.5));
	CHECK(blown.vertical == doctest::Approx(contact.vertical));
	// a span the pantograph isn't under stays so
	ai_wire::contact const away{};
	CHECK_FALSE(ai_wire::moved(away, glm::dvec3{1.5, 0.0, 0.0}, up, left, 0.5).within);
}

TEST_CASE("live weather: the fetches go by the real clock, a minute to five apart, and a failed one is tried again in a minute") {
	live_weather::schedule schedule;
	// the first at once
	CHECK(schedule.due(0.0));
	schedule.fetched(10.0, 300.0);
	CHECK_FALSE(schedule.due(10.0));
	CHECK_FALSE(schedule.due(309.9));
	CHECK(schedule.due(310.0));
	// weather.live.interval kept within a minute and five
	schedule.fetched(1000.0, 5.0);
	CHECK_FALSE(schedule.due(1059.9));
	CHECK(schedule.due(1060.0));
	schedule.fetched(2000.0, 5000.0);
	CHECK_FALSE(schedule.due(2299.9));
	CHECK(schedule.due(2300.0));
	// a failed fetch: again in a minute, not sooner
	schedule.fetched(3000.0, 300.0);
	schedule.failed(3002.0);
	CHECK_FALSE(schedule.due(3061.9));
	CHECK(schedule.due(3062.0));
	// and not later than the next one was due anyway
	schedule.fetched(4000.0, 60.0);
	schedule.failed(4030.0);
	CHECK(schedule.due(4060.0));
	// a new scenery starts with a fetch
	schedule.reset();
	CHECK(schedule.due(0.0));
	// the clock of the fetches is the one of the wall: it doesn't go back and doesn't stop
	// (the time of the simulation, which stops in a pause and runs 60 times faster with the time sped up, has no part in it)
}

TEST_CASE("live weather: an absurd number in the answer is kept within what the weather can be") {
	auto const report{live_weather::read(R"({"current":{"temperature_2m":1e300,"dew_point_2m":-1e300,"weather_code":1e300,
		"cloud_cover":0,"wind_speed_10m":1e300,"wind_direction_10m":1e300,"wind_gusts_10m":-1e300,"visibility":1e300,
		"snow_depth":1e300}})",
	                                     {52.2, 21.0})};
	CAPTURE(report.metar);
	CHECK(report.error.empty());
	// the wind at the 75 m/s a report is taken with at most, from the north, the temperatures at their ends
	CHECK(report.metar.starts_with("36075MPS 9999 "));
	CHECK(report.metar.ends_with(" 60/M90"));
	REQUIRE(report.snow_depth.has_value());
	CHECK(*report.snow_depth == doctest::Approx(10.f));
	// a negative wind is none
	auto const calm{live_weather::read(R"({"current":{"temperature_2m":4.0,"dew_point_2m":1.0,"weather_code":-7,"wind_speed_10m":-30.0,
		"wind_direction_10m":-90.0,"wind_gusts_10m":2.0,"visibility":24000,"snow_depth":-1.0}})",
	                                   {50.0, 20.0})};
	CAPTURE(calm.metar);
	CHECK(calm.metar.starts_with("00000MPS 9999 "));
	REQUIRE(calm.snow_depth.has_value());
	CHECK(*calm.snow_depth == 0.f);
}

TEST_CASE("weather off: the renderers read the weather only through the places that have its switches") {
	// a renderer reading the snow cover, the rails or the described weather on its own is how the ice of the wires came to be drawn
	// with the weather off. the files below are the ones that may: each goes by a switch and is covered by a case above, or draws
	// only with a switch of its own. a new reader is added here, where the review sees it
	std::array<std::string_view, 4> const readers{
	    "rendering/common/snowdrifts.cpp", // the drifts of the lying snow, shared by both renderers: only with gfx.snow
	    "rendering/common/weatherstate.cpp", // the weather block of the shaders: gfx.snow, gfx.wetsurfaces
	    "rendering/common/wireice.cpp", // the ice of the wires: physics.weather (gfx::wire_ice_now())
	    "rendering/opengl46/opengl46snow.cpp"}; // the lying snow: drawn only with gfx.snow
	std::array<std::string_view, 4> const reads{".snow()", ".rails()", ".described()", ".wire_ice("};
	auto const root{std::filesystem::path{EU07_UNIT_TESTS_DATA}.parent_path().parent_path().parent_path()};
	auto const rendering{root / "rendering"};
	if (false == std::filesystem::is_directory(rendering)) {
		MESSAGE("the sources aren't next to the tests, the readers of the weather aren't checked");
		return;
	}
	auto checked{0};
	for (auto const &entry : std::filesystem::recursive_directory_iterator{rendering}) {
		if (auto const extension{entry.path().extension()}; (false == entry.is_regular_file()) || ((extension != ".cpp") && (extension != ".h")))
			continue;
		auto const name{std::filesystem::relative(entry.path(), root).generic_string()};
		if (std::ranges::find(readers, std::string_view{name}) != readers.end())
			continue;
		auto const text{read_file(entry.path())};
		++checked;
		for (auto const read : reads) {
			CAPTURE(name);
			CAPTURE(read);
			CHECK(text.find(read) == std::string::npos);
		}
	}
	// the folder was really gone through
	CHECK(checked > 50);
	// and the readers named are there, so the list doesn't keep a file long gone
	for (auto const reader : readers) {
		CAPTURE(reader);
		CHECK(std::filesystem::is_regular_file(root / reader));
	}
}
