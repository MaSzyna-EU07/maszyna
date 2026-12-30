/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "environment/weather.h"

#include "editor/editorGeoMap.hpp"
#include "editor/editorSettings.hpp"
#include "environment/climate.h"
#include "utilities/globalsimulation.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "simulation/simulationenvironment.h"
#include "simulation/simulationtime.h"
#include "simulation/simulation.h"
#include "environment/georeference.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"
#include "world/worldgeometry.h"

#include <algorithm>
#include <format>


namespace
{

// name, abbreviation, base, thickness, extinction, cell, spread, bottom, top, top variation, anvil, erosion, stretch, opacity, flat.
// the extinction of the volumetric genera is about what makes the visibility inside a cloud a few tens of metres (cumulus) to
// a few hundred (altostratus); of the flat ones it is the optical depth of the sheet
std::array<cloud_genus, static_cast<std::size_t>(cloud_type::count)> const GENERA{{
    {"cumulus", "Cu", 1100.f, 1200.f, 0.040f, 1400.f, 5000.f, 0.06f, 0.45f, 0.65f, 0.0f, 0.35f, 1.0f, 0.80f, false},
    {"towering_cumulus", "TCu", 900.f, 4000.f, 0.050f, 2500.f, 9000.f, 0.05f, 0.35f, 0.60f, 0.0f, 0.30f, 1.0f, 0.90f, false},
    {"cumulonimbus", "Cb", 800.f, 9000.f, 0.060f, 6000.f, 25000.f, 0.04f, 0.15f, 0.30f, 1.0f, 0.20f, 1.0f, 1.00f, false},
    {"stratocumulus", "Sc", 900.f, 600.f, 0.030f, 900.f, 3500.f, 0.15f, 0.50f, 0.30f, 0.0f, 0.30f, 1.0f, 0.85f, false},
    {"stratus", "St", 300.f, 450.f, 0.020f, 3000.f, 9000.f, 0.25f, 0.30f, 0.10f, 0.0f, 0.10f, 1.5f, 1.00f, false},
    {"nimbostratus", "Ns", 500.f, 3000.f, 0.030f, 4000.f, 15000.f, 0.10f, 0.30f, 0.15f, 0.0f, 0.10f, 1.0f, 1.00f, false},
    {"altocumulus", "Ac", 3500.f, 400.f, 0.020f, 450.f, 3000.f, 0.20f, 0.50f, 0.30f, 0.0f, 0.45f, 1.0f, 0.50f, false},
    {"altostratus", "As", 4000.f, 1500.f, 0.006f, 5000.f, 15000.f, 0.20f, 0.40f, 0.10f, 0.0f, 0.10f, 1.5f, 0.60f, false},
    {"cirrus", "Ci", 8000.f, 800.f, 0.50f, 3000.f, 12000.f, 0.0f, 0.0f, 0.0f, 0.0f, 0.50f, 5.0f, 0.15f, true},
    {"cirrostratus", "Cs", 8500.f, 700.f, 0.30f, 8000.f, 20000.f, 0.0f, 0.0f, 0.0f, 0.0f, 0.20f, 2.0f, 0.25f, true},
    {"cirrocumulus", "Cc", 7500.f, 300.f, 0.25f, 300.f, 3000.f, 0.0f, 0.0f, 0.0f, 0.0f, 0.60f, 1.0f, 0.20f, true},
}};

// the old fog (exp2 of the squared distance over the fog range) thinned out a dark object to 5% at 1.7 ranges and to a half at
// 0.83. the visibility is put where an exponential fog crosses the old one around a third
float const LEGACY_VISIBILITY_SCALE{2.5f};
float const FEET{0.3048f};
float const KNOTS{0.514444f};

std::string upper(std::string_view Text)
{
	std::string result{Text};
	for (auto &c : result)
		c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
	return result;
}

std::string lower(std::string_view Text)
{
	std::string result{Text};
	for (auto &c : result)
		c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
	return result;
}

// a whole number of up to 9 digits, which std::stoi() reads without going out of the range of int: the numbers of the report are read
// with it only after this test, and a longer one (99999999999SM) threw std::out_of_range out of the parsing. the report comes from
// a memory cell, the weather panel or the scenery
bool all_digits(std::string_view Text)
{
	return !Text.empty() && (Text.size() <= 9) && std::ranges::all_of(Text, [](char c) { return std::isdigit(static_cast<unsigned char>(c)) != 0; });
}

// a number in the C locale, the whole token
std::optional<float> number(std::string_view Text)
{
	if (Text.empty())
		return std::nullopt;
	std::istringstream stream{std::string{Text}};
	stream.imbue(std::locale::classic());
	float value;
	stream >> value;
	if (stream.fail())
		return std::nullopt;
	if (char rest; stream >> rest)
		return std::nullopt;
	return value;
}

std::vector<std::string> split(std::string_view Text)
{
	std::vector<std::string> tokens;
	std::string token;
	for (auto const c : Text)
	{
		// commas and semicolons separate as the spaces do: the text of a memory cell set by an event can't hold spaces
		if (std::isspace(static_cast<unsigned char>(c)) || c == ';' || c == '=' || c == ',')
		{
			if (!token.empty())
				tokens.push_back(token);
			token.clear();
		}
		else
			token += c;
	}
	if (!token.empty())
		tokens.push_back(token);
	return tokens;
}

std::string strip_quotes(std::string Text)
{
	if (!Text.empty() && Text.front() == '\"')
		Text.erase(0, 1);
	if (!Text.empty() && Text.back() == '\"')
		Text.pop_back();
	return Text;
}

// the genus of a layer of a report, which names only the convective ones: by the height, the amount and the precipitation
cloud_type report_genus(float const Base, float const Coverage, bool const Precipitation, bool const Showers)
{
	using enum cloud_type;
	if (Base < 2000.f)
	{
		if (Coverage >= 0.99f)
		{
			if (Precipitation)
				return nimbostratus;
			return Base < 600.f ? stratus : stratocumulus;
		}
		if (Coverage > 0.5f)
		{
			if (Showers)
				return cumulus;
			return Base < 400.f ? stratus : stratocumulus;
		}
		return cumulus;
	}
	if (Base < 6000.f)
		return (Coverage > 0.5f ? altostratus : altocumulus);
	return (Coverage > 0.5f ? cirrostratus : cirrus);
}

float coverage_from_amount(std::string_view Amount)
{
	if (Amount == "FEW")
		return 1.5f / 8.f;
	if (Amount == "SCT")
		return 3.5f / 8.f;
	if (Amount == "BKN")
		return 6.f / 8.f;
	if (Amount == "OVC")
		return 1.f;
	return -1.f;
}

// one layer of a typical depth of its genus, below the next height it may not reach
cloud_layer typical_layer(cloud_type const Type, float const Coverage, float const Base)
{
	auto const &genus{cloud_genus_info(Type)};
	cloud_layer layer;
	layer.type = Type;
	layer.coverage = Coverage;
	layer.base = Base;
	layer.top = Base + genus.thickness;
	return layer;
}

bool is_section_keyword(std::string const &Token);

// the wind at the ground of a description, with the wind at the clouds going the same way half as fast again
void describe_wind(weather_conditions &Conditions, float const Direction, float const Speed, float const Gust)
{
	Conditions.wind_described = true;
	Conditions.wind_direction = Direction;
	Conditions.wind_speed = std::max(Speed, 0.f);
	Conditions.wind_gust = std::max(Gust, 0.f);
	Conditions.cloud_wind_direction = Direction;
	Conditions.cloud_wind_speed = std::max(Conditions.wind_speed * 1.5f, 2.f);
}

// where the scenery lies: the place the editor keeps for it (the origin of its aerial photos, PUWG 1992), degrees of latitude and
// longitude
std::optional<glm::vec2> editor_location()
{
	auto scenery{Global.SceneryFile};
	if (auto const slash = scenery.find_last_of("/\\"); slash != std::string::npos)
		scenery = scenery.substr(slash + 1);
	if (auto const dot = scenery.find_last_of('.'); dot != std::string::npos)
		scenery = scenery.substr(0, dot);
	double north{0.0};
	double east{0.0};
	if (scenery.empty() || (false == std::as_const(EditorSettings).orthophoto_origin(scenery, north, east)))
		return std::nullopt;
	auto const degrees{editor_geo::to_degrees(glm::dvec2{east, north})};
	return glm::vec2{static_cast<float>(degrees.x), static_cast<float>(degrees.y)};
}

// the weather of a kind (a preset of environment/climate.h, random: one drawn as often as each comes) the climate of the place has
// in the month of the simulation, in place of what Conditions held; the place and the seed are kept. false for an unknown kind
bool describe_climate(weather_conditions &Conditions, std::string const &Kind)
{
	auto const location{Conditions.location ? Conditions.location : editor_location()};
	auto const &station{location ? climate::stations().nearest(location->x, location->y) : climate::default_station()};
	auto const month{std::clamp(static_cast<int>(simulation::Time.data().wMonth), 1, 12) - 1};
	// a seed of the description makes the same day each time, without one it's another day each time
	auto const seed{Conditions.seed != 0 ? Conditions.seed : static_cast<std::uint32_t>(Random(1, 1000000))};
	auto preset{climate::preset::typical};
	if (Kind == "random")
		preset = climate::pick(station, month, static_cast<float>(seed % 9973u) / 9973.f);
	else if (auto const named = climate::preset_from_name(Kind))
		preset = *named;
	else
		return false;
	auto const kept{Conditions.location};
	Conditions = climate::make(station, month, preset, seed);
	Conditions.location = kept;
	WriteLog(std::format("Weather: {} of month {} at {}", climate::preset_name(preset), month + 1, station.name));
	return true;
}

// the precipitation a section names, automatic for the words which stand for it
precipitation_type precipitation_from_name(std::string_view const Kind)
{
	using enum precipitation_type;
	if (Kind == "none")
		return none;
	if (Kind == "rain")
		return rain;
	if (Kind == "snow")
		return snow;
	return automatic;
}

// reads the entries of a weather section one by one: a keyword and the words after it
class section_reader
{
  public:
	section_reader(std::vector<std::string> const &Tokens, weather_conditions &Conditions, std::optional<float> *Elevation, float *Transition) : m_tokens{Tokens}, m_conditions{Conditions}, m_elevation{Elevation}, m_transition{Transition}
	{
	}
	void run();

  private:
	bool next_number(float &Value);
	bool read_atmosphere(std::string_view Keyword);
	bool read_description(std::string_view Keyword);
	void read_metar();
	void read_clouds();
	void read_precipitation();
	void read_wind();
	void read_temperature();
	void read_temperature_range();
	void read_humidity();
	void read_location();
	void read_climate();
	void read_elevation();
	void read_seed();
	void read_snowcover();
	void read_ice();
	void read_transition();

	std::vector<std::string> const &m_tokens;
	weather_conditions &m_conditions;
	std::optional<float> *m_elevation;
	float *m_transition;
	std::size_t m_next{0};
};

bool section_reader::next_number(float &Value)
{
	if (m_next < m_tokens.size())
	{
		if (auto const value = number(m_tokens[m_next]); value.has_value())
		{
			Value = *value;
			++m_next;
			return true;
		}
	}
	return false;
}

void section_reader::read_metar()
{
	// the report is a single quoted token, or the rest of the tokens up to the next keyword of the section
	if (m_next < m_tokens.size())
		parse_metar(strip_quotes(m_tokens[m_next++]), m_conditions);
}

void section_reader::read_clouds()
{
	if (m_next >= m_tokens.size())
		return;
	auto const type{cloud_type_from_name(m_tokens[m_next++])};
	if (!type)
	{
		WriteLog("Weather: unknown cloud genus \"" + m_tokens[m_next - 1] + "\"", logtype::file);
		return;
	}
	auto const &genus{cloud_genus_info(*type)};
	float coverage{0.f};
	if (m_next < m_tokens.size())
	{
		auto const amount{coverage_from_amount(upper(m_tokens[m_next]))};
		if (amount >= 0.f)
		{
			coverage = amount;
			++m_next;
		}
		else if (next_number(coverage))
			coverage /= 8.f; // oktas
	}
	auto layer{typical_layer(*type, coverage, genus.base)};
	if (next_number(layer.base))
	{
		layer.top = layer.base + genus.thickness;
		next_number(layer.top);
		next_number(layer.density);
	}
	m_conditions.clouds.push_back(layer);
}

void section_reader::read_precipitation()
{
	if (m_next >= m_tokens.size())
		return;
	auto const kind{lower(m_tokens[m_next])};
	if (auto const known{kind == "none" || kind == "rain" || kind == "snow" || kind == "auto" || kind == "automatic"}; known)
	{
		++m_next;
		m_conditions.precipitation = precipitation_from_name(kind);
	}
	m_conditions.precipitation_intensity = (m_conditions.precipitation == precipitation_type::none) ? 0.f : 0.5f;
	next_number(m_conditions.precipitation_intensity);
}

void section_reader::read_wind()
{
	// wind direction speed [gust]: at the ground
	auto direction{m_conditions.wind_direction};
	auto speed{m_conditions.wind_speed};
	auto gust{0.f};
	if (next_number(direction) && next_number(speed))
	{
		next_number(gust);
		describe_wind(m_conditions, direction, speed, gust);
	}
}

void section_reader::read_temperature()
{
	float temperature{0.f};
	if (next_number(temperature))
	{
		m_conditions.temperature = temperature;
		// a single temperature holds all day
		m_conditions.temperature_min.reset();
		m_conditions.temperature_max.reset();
	}
}

void section_reader::read_temperature_range()
{
	// temperaturerange lowest highest: of the day
	float lowest{0.f};
	float highest{0.f};
	if (next_number(lowest) && next_number(highest))
	{
		m_conditions.temperature_min = std::min(lowest, highest);
		m_conditions.temperature_max = std::max(lowest, highest);
		m_conditions.temperature = 0.5f * (lowest + highest);
	}
}

void section_reader::read_humidity()
{
	// relative humidity in percent, at the temperature given before it (or the one of the simulation)
	float humidity{0.f};
	if (next_number(humidity))
		m_conditions.dew_point = psychrometry::dew_point(m_conditions.temperature.value_or(Global.AirTemperature), std::clamp(humidity / 100.f, 0.01f, 1.f));
}

void section_reader::read_location()
{
	float latitude{0.f};
	float longitude{0.f};
	if (next_number(latitude) && next_number(longitude))
		m_conditions.location = glm::vec2{latitude, longitude};
}

void section_reader::read_climate()
{
	// climate [kind]: the weather the place has in this month; without a kind an average day
	std::string kind{"typical"};
	if ((m_next < m_tokens.size()) && (false == is_section_keyword(m_tokens[m_next])) && (false == number(m_tokens[m_next]).has_value()))
		kind = lower(m_tokens[m_next++]);
	if (false == describe_climate(m_conditions, kind))
		WriteLog("Weather: unknown kind of weather \"" + kind + "\"", logtype::file);
}

void section_reader::read_elevation()
{
	float elevation{0.f};
	if (next_number(elevation) && (m_elevation != nullptr))
		*m_elevation = elevation;
}

void section_reader::read_seed()
{
	float seed{0.f};
	if (next_number(seed))
		m_conditions.seed = static_cast<std::uint32_t>(std::max(seed, 0.f));
}

void section_reader::read_snowcover()
{
	// snowcover depth [drift [fresh [tracks]]]: the snow lying, m, how far it is worked into drifts and how loose it is, 0..1,
	// and the share of it lying on the tracks too, as before the first train went (without it the tracks are cleared)
	float depth{0.f};
	if (next_number(depth))
	{
		m_conditions.snow_depth = std::max(depth, 0.f);
		next_number(m_conditions.snow_drift);
		next_number(m_conditions.snow_fresh);
		next_number(m_conditions.snow_tracks);
	}
}

void section_reader::read_ice()
{
	// ice thickness [snow]: the ice on still water, m, and the snow lying on it, m
	float thickness{0.f};
	if (next_number(thickness))
	{
		m_conditions.ice_thickness = std::max(thickness, 0.f);
		// none unless given: not the snow of an entry before this one
		m_conditions.ice_snow = 0.f;
		next_number(m_conditions.ice_snow);
	}
}

void section_reader::read_transition()
{
	float transition{0.f};
	if (next_number(transition) && (m_transition != nullptr))
		*m_transition = std::max(transition, 0.f);
}

// the entries about the air and the sky. returns: false if the keyword isn't one of them
bool section_reader::read_atmosphere(std::string_view const Keyword)
{
	if (Keyword == "metar")
		read_metar();
	else if (Keyword == "visibility")
		next_number(m_conditions.visibility);
	else if (Keyword == "haze")
		next_number(m_conditions.haze_height);
	else if (Keyword == "groundfog")
	{
		next_number(m_conditions.groundfog_thickness);
		next_number(m_conditions.groundfog_visibility);
	}
	else if (Keyword == "fognoise")
		next_number(m_conditions.fog_noise);
	else if (Keyword == "noclouds" || Keyword == "clear")
		m_conditions.clouds.clear();
	else if (Keyword == "clouds")
		read_clouds();
	else if (Keyword == "precipitation")
		read_precipitation();
	else if (Keyword == "cloudwind")
	{
		next_number(m_conditions.cloud_wind_direction);
		next_number(m_conditions.cloud_wind_speed);
	}
	else
		return false;
	return true;
}

// the entries about the wind, the temperature, the place and the rest. returns: false if the keyword isn't one of them
bool section_reader::read_description(std::string_view const Keyword)
{
	if (Keyword == "wind")
		read_wind();
	else if (Keyword == "temperature")
		read_temperature();
	else if (Keyword == "temperaturerange")
		read_temperature_range();
	else if (Keyword == "dewpoint")
	{
		float dewpoint{0.f};
		if (next_number(dewpoint))
			m_conditions.dew_point = dewpoint;
	}
	else if (Keyword == "humidity")
		read_humidity();
	else if (Keyword == "location")
		read_location();
	else if (Keyword == "climate")
		read_climate();
	else if (Keyword == "elevation")
		read_elevation();
	else if (Keyword == "seed")
		read_seed();
	else if (Keyword == "snowcover")
		read_snowcover();
	else if (Keyword == "ice")
		read_ice();
	else if (Keyword == "transition")
		read_transition();
	else
		return false;
	return true;
}

void section_reader::run()
{
	while (m_next < m_tokens.size())
	{
		if (auto const keyword{lower(m_tokens[m_next++])}; read_atmosphere(keyword) || read_description(keyword))
			continue;
		WriteLog("Weather: unknown entry \"" + m_tokens[m_next - 1] + "\"", logtype::file);
	}
	m_conditions.normalize();
}

// reads the body of a weather section (or the text the scripting interface gives) into Conditions
void parse_section(std::vector<std::string> const &Tokens, weather_conditions &Conditions, std::optional<float> *Elevation, float *Transition)
{
	section_reader{Tokens, Conditions, Elevation, Transition}.run();
}

bool is_section_keyword(std::string const &Token)
{
	static std::array<char const *, 22> const keywords{"metar",     "visibility", "haze", "groundfog",  "fognoise",  "noclouds", "clear",            "clouds",   "precipitation", "cloudwind", "temperature",
	                                                   "elevation", "seed",       "transition", "snowcover", "wind",     "temperaturerange", "dewpoint", "humidity",      "location",  "climate",
	                                                   "ice"};
	auto const token{lower(Token)};
	return std::ranges::any_of(keywords, [&](char const *Keyword) { return token == Keyword; });
}

// the quoted report of a section given as a text is split by the reading of the text: glues it back up to the next keyword
std::vector<std::string> glue_quoted_reports(std::vector<std::string> const &Tokens)
{
	std::vector<std::string> glued;
	std::size_t i{0};
	while (i < Tokens.size())
	{
		glued.push_back(Tokens[i]);
		if (lower(Tokens[i]) == "metar")
		{
			std::string report;
			while (i + 1 < Tokens.size() && !is_section_keyword(Tokens[i + 1]))
				report += (report.empty() ? "" : " ") + strip_quotes(Tokens[++i]);
			glued.push_back(report);
		}
		++i;
	}
	return glued;
}

} // namespace

cloud_genus const &cloud_genus_info(cloud_type const Type)
{
	auto const index{std::clamp(static_cast<int>(Type), 0, static_cast<int>(cloud_type::count) - 1)};
	return GENERA[index];
}

std::optional<cloud_type> cloud_type_from_name(std::string_view const Name)
{
	auto const name{lower(Name)};
	for (int i = 0; i < static_cast<int>(cloud_type::count); ++i)
	{
		if (name == GENERA[i].name || name == lower(GENERA[i].abbreviation))
			return static_cast<cloud_type>(i);
	}
	if (name == "toweringcumulus")
		return cloud_type::towering_cumulus;
	return std::nullopt;
}

float weather_conditions::overcast() const
{
	float clear{1.f};
	for (auto const &layer : clouds)
	{
		auto const &genus{cloud_genus_info(layer.type)};
		clear *= 1.f - std::clamp(layer.coverage * genus.opacity * std::min(layer.density, 1.5f), 0.f, 1.f);
	}
	if ((precipitation != precipitation_type::none) && (precipitation_intensity > 0.f))
		return 1.f + std::clamp(precipitation_intensity, 0.f, 1.f);
	return std::clamp(1.f - clear, 0.f, 1.f);
}

void weather_conditions::normalize()
{
	for (auto &layer : clouds)
	{
		layer.coverage = std::clamp(layer.coverage, 0.f, 1.f);
		layer.base = std::clamp(layer.base, 0.f, 15000.f);
		layer.top = std::clamp(layer.top, layer.base + 50.f, 20000.f);
		layer.density = std::clamp(layer.density, 0.f, 4.f);
	}
	clouds.erase(std::ranges::remove_if(clouds, [](cloud_layer const &Layer) { return Layer.coverage <= 0.f; }).begin(), clouds.end());
	if (clouds.size() > max_cloud_layers)
	{
		// the ones which cover the most are kept
		std::ranges::stable_sort(clouds, [](cloud_layer const &Left, cloud_layer const &Right) { return Left.coverage > Right.coverage; });
		clouds.resize(max_cloud_layers);
	}
	std::ranges::stable_sort(clouds, [](cloud_layer const &Left, cloud_layer const &Right) { return Left.base < Right.base; });
	visibility = std::clamp(visibility, 10.f, 200000.f);
	haze_height = std::clamp(haze_height, 10.f, 10000.f);
	groundfog_thickness = std::clamp(groundfog_thickness, 0.f, 2000.f);
	groundfog_visibility = std::clamp(groundfog_visibility, 10.f, 100000.f);
	fog_noise = std::clamp(fog_noise, 0.f, 1.f);
	precipitation_intensity = std::clamp(precipitation_intensity, 0.f, 1.f);
	cloud_wind_direction = std::fmod(std::fmod(cloud_wind_direction, 360.f) + 360.f, 360.f);
	cloud_wind_speed = std::clamp(cloud_wind_speed, 0.f, 100.f);
}

namespace
{

struct report_layer
{
	float coverage;
	float base;
	std::string kind;
};

// what the groups of a report said, before it is put into the weather
struct metar_reading
{
	bool understood{false};
	bool cloudsgiven{false};
	std::vector<report_layer> layers;
	std::optional<float> visibility;
	bool fog{false};
	bool shallowfog{false};
	bool patchyfog{false};
	bool mist{false};
	bool haze{false};
	bool showers{false};
	bool thunder{false};
	std::optional<float> verticalvisibility;
	precipitation_type precipitation{precipitation_type::none};
	float intensity{0.f};
};

// the groups which end the part of the report that tells the weather now: forecasts and remarks
bool ends_report(std::string_view const Token)
{
	return Token == "TEMPO" || Token == "BECMG" || Token == "RMK" || Token == "NOSIG" || Token == "TREND";
}

bool is_report_label(std::string_view const Token)
{
	return Token == "METAR" || Token == "SPECI" || Token == "AUTO" || Token == "COR" || Token == "NIL";
}

// the length of the unit which ends a wind group: knots, metres per second or kilometres per hour; 0 if it isn't one
int wind_unit_length(std::string_view const Token)
{
	if (Token.ends_with("KT"))
		return 2;
	if (Token.ends_with("MPS") || Token.ends_with("KMH"))
		return 3;
	return 0;
}

// metres per second in the unit of a wind group
float wind_scale(std::string_view const Token)
{
	if (Token.ends_with("KT"))
		return KNOTS;
	if (Token.ends_with("KMH"))
		return 1.f / 3.6f;
	return 1.f;
}

// wind: dddssKT, dddssGggKT, VRBssKT, MPS or KMH. returns: true if the group was one
bool read_wind_group(std::string const &Token, weather_conditions &Conditions, metar_reading &Reading)
{
	auto const unit{wind_unit_length(Token)};
	if (unit <= 0 || Token.size() < 5 + static_cast<std::size_t>(unit))
		return false;
	auto const body{Token.substr(0, Token.size() - unit)};
	auto const direction{body.substr(0, 3)};
	auto speedtext{body.substr(3)};
	std::string gusttext;
	if (auto const gustmark = speedtext.find('G'); gustmark != std::string::npos)
	{
		gusttext = speedtext.substr(gustmark + 1);
		speedtext = speedtext.substr(0, gustmark);
	}
	if (false == ((all_digits(direction) || direction == "VRB") && all_digits(speedtext)))
		return false;
	auto const scale{wind_scale(Token)};
	auto const speed{static_cast<float>(std::stoi(speedtext)) * scale};
	auto const gust{all_digits(gusttext) ? static_cast<float>(std::stoi(gusttext)) * scale : 0.f};
	if (Global.weather_model())
	{
		// the wind at the ground, a variable one keeping its direction; the wind at the clouds is stronger
		describe_wind(Conditions, direction != "VRB" ? static_cast<float>(std::stoi(direction)) : Conditions.wind_direction, speed, gust);
	}
	else
	{
		// the weather section of a scenery without weather.scenerymodel: the wind group moves the clouds, as it
		// always did, and the wind at the ground stays the one of the simulation
		if (direction != "VRB")
			Conditions.cloud_wind_direction = static_cast<float>(std::stoi(direction));
		Conditions.cloud_wind_speed = std::max(speed * 1.5f, 2.f);
	}
	Reading.understood = true;
	return true;
}

// variable wind direction range, runway visual range, pressure
bool is_range_or_pressure_group(std::string_view const Token)
{
	return (Token.size() == 7 && Token[3] == 'V' && all_digits(Token.substr(0, 3)) && all_digits(Token.substr(4))) || (Token.size() > 1 && Token[0] == 'R' && Token.find('/') != std::string_view::npos) ||
	       (Token.size() == 5 && (Token[0] == 'Q' || Token[0] == 'A') && all_digits(Token.substr(1)));
}

// station and time
bool is_station_or_time_group(std::string_view const Token, std::size_t const Index)
{
	return (Token.size() == 4 && std::ranges::all_of(Token, [](char c) { return std::isalpha(static_cast<unsigned char>(c)) != 0; }) && Index == 0) ||
	       (Token.size() == 7 && Token.back() == 'Z' && all_digits(Token.substr(0, 6)));
}

// visibility in statute miles: P6SM, 10SM, 1/2SM, 1 1/2SM
void read_statute_miles(std::vector<std::string> const &Tokens, std::size_t const Index, metar_reading &Reading)
{
	auto const &token{Tokens[Index]};
	auto body{token.substr(0, token.size() - 2)};
	float miles{-1.f};
	if (!body.empty() && (body[0] == 'P' || body[0] == 'M'))
		body.erase(0, 1);
	if (auto const slash = body.find('/'); slash != std::string::npos)
	{
		if (std::array const parts{body.substr(0, slash), body.substr(slash + 1)}; all_digits(parts[0]) && all_digits(parts[1]) && std::stoi(parts[1]) > 0)
			miles = static_cast<float>(std::stoi(parts[0])) / static_cast<float>(std::stoi(parts[1]));
		// a whole number before the fraction
		if (Index > 0 && all_digits(Tokens[Index - 1]) && Tokens[Index - 1].size() <= 2 && Reading.visibility.has_value())
			miles += *Reading.visibility / 1609.34f;
	}
	else if (all_digits(body))
		miles = static_cast<float>(std::stoi(body));
	if (miles >= 0.f)
	{
		Reading.visibility = std::max(miles * 1609.34f, 50.f);
		Reading.understood = true;
	}
}

// the groups about the visibility: CAVOK, metres, the lowest one in a direction, statute miles. returns: true if the group was one
bool read_visibility_group(std::vector<std::string> const &Tokens, std::size_t const Index, metar_reading &Reading)
{
	auto const &token{Tokens[Index]};
	if (token == "CAVOK")
	{
		Reading.visibility = 15000.f;
		Reading.cloudsgiven = true;
		Reading.understood = true;
		return true;
	}
	// visibility in metres, 9999 being 10 km or more
	if (token.size() == 4 && all_digits(token))
	{
		auto const value{static_cast<float>(std::stoi(token))};
		Reading.visibility = (value >= 9999.f) ? 15000.f : std::max(value, 50.f);
		Reading.understood = true;
		return true;
	}
	if (token.size() > 4 && all_digits(std::string_view{token}.substr(0, 4)) && !all_digits(std::string_view{token}.substr(4)) && std::string_view{token}.substr(4).find_first_not_of("NESW") == std::string::npos)
		return true; // lowest visibility in a direction
	if (token.ends_with("SM"))
	{
		read_statute_miles(Tokens, Index, Reading);
		return true;
	}
	if (all_digits(token) && token.size() <= 2 && Index + 1 < Tokens.size() && Tokens[Index + 1].ends_with("SM"))
	{
		// whole miles before a fraction, added by the fraction
		Reading.visibility = static_cast<float>(std::stoi(token)) * 1609.34f;
		return true;
	}
	return false;
}

// the groups about the clouds: none, a layer, the vertical visibility. returns: true if the group was one
bool read_cloud_group(std::string const &Token, metar_reading &Reading)
{
	if (Token == "SKC" || Token == "CLR" || Token == "NSC" || Token == "NCD")
	{
		Reading.cloudsgiven = true;
		Reading.understood = true;
		return true;
	}
	if (Token.size() >= 6 && coverage_from_amount(std::string_view(Token).substr(0, 3)) >= 0.f)
	{
		auto const height{Token.substr(3, 3)};
		auto const kind{Token.substr(6)};
		Reading.cloudsgiven = true;
		Reading.understood = true;
		if (all_digits(height))
			Reading.layers.emplace_back(coverage_from_amount(std::string_view(Token).substr(0, 3)), static_cast<float>(std::stoi(height)) * 100.f * FEET, kind);
		return true;
	}
	if (Token.size() == 5 && Token.starts_with("VV"))
	{
		if (all_digits(std::string_view(Token).substr(2)))
			Reading.verticalvisibility = static_cast<float>(std::stoi(Token.substr(2))) * 100.f * FEET;
		Reading.understood = true;
		return true;
	}
	return false;
}

// temperature and dew point. returns: true if the group was one
bool read_temperature_group(std::string_view const Token, weather_conditions &Conditions, metar_reading &Reading)
{
	auto const slash = Token.find('/');
	if (slash == std::string_view::npos || slash == 0)
		return false;
	std::string temperature{Token.substr(0, slash)};
	auto const negative{temperature[0] == 'M'};
	if (negative)
		temperature.erase(0, 1);
	if (false == (all_digits(temperature) && temperature.size() <= 2))
		return false;
	Conditions.temperature = static_cast<float>(std::stoi(temperature)) * (negative ? -1.f : 1.f);
	Conditions.temperature_min.reset();
	Conditions.temperature_max.reset();
	std::string dewpoint{Token.substr(slash + 1)};
	auto const below{(false == dewpoint.empty()) && (dewpoint[0] == 'M')};
	if (below)
		dewpoint.erase(0, 1);
	// the dew point tells the snow from the rain (world_weather::falling()). the weather section of a scenery without
	// weather.scenerymodel goes by the air temperature alone, as it always did
	if (all_digits(dewpoint) && (dewpoint.size() <= 2) && Global.weather_model())
		Conditions.dew_point = static_cast<float>(std::stoi(dewpoint)) * (below ? -1.f : 1.f);
	Reading.understood = true;
	return true;
}

// the descriptors of a present weather group (MI, BC, PR, SH, TS, FZ, DR, BL). returns: true if the code was one
bool read_descriptor_code(std::string_view const Code, bool &Shallow, bool &Patches, metar_reading &Reading)
{
	if (Code == "MI")
		Shallow = true;
	else if (Code == "BC" || Code == "PR")
		Patches = true;
	else if (Code == "SH")
		Reading.showers = true;
	else if (Code == "TS")
	{
		Reading.thunder = true;
		Reading.showers = true;
	}
	else
		return Code == "FZ" || Code == "DR" || Code == "BL";
	return true;
}

// what falls: the rain, the drizzle, the snow, the ice. returns: true if the code was one
bool read_precipitation_code(std::string_view const Code, float const Strength, metar_reading &Reading)
{
	using enum precipitation_type;
	if (Code == "RA" || Code == "DZ" || Code == "UP")
	{
		if (Reading.precipitation != snow)
			Reading.precipitation = rain;
		Reading.intensity = std::max(Reading.intensity, Strength * (Code == "DZ" ? 0.4f : 1.f));
		return true;
	}
	if (Code == "SN" || Code == "SG" || Code == "IC")
	{
		Reading.precipitation = snow;
		Reading.intensity = std::max(Reading.intensity, Strength);
		return true;
	}
	if (Code == "GR" || Code == "GS" || Code == "PL")
	{
		// the hail and the ice pellets fall in a summer storm as well: they don't make it a snowfall. With the rain or the snow of the
		// same report they are that, alone the temperature tells
		if (Reading.precipitation == none)
			Reading.precipitation = automatic;
		Reading.intensity = std::max(Reading.intensity, Strength);
		return true;
	}
	return false;
}

// the fog, the mist and the haze. returns: true if the code was one
bool read_obscuration_code(std::string_view const Code, bool const Shallow, bool const Patches, metar_reading &Reading)
{
	if (Code == "FG")
	{
		Reading.fog = true;
		Reading.shallowfog = Reading.shallowfog || Shallow;
		Reading.patchyfog = Reading.patchyfog || Patches;
		return true;
	}
	if (Code == "BR")
	{
		Reading.mist = true;
		return true;
	}
	if (Code == "HZ" || Code == "FU" || Code == "DU" || Code == "SA" || Code == "VA")
	{
		Reading.haze = true;
		return true;
	}
	return false;
}

// present weather: intensity, descriptor, phenomena
void read_present_weather(std::string const &Token, metar_reading &Reading)
{
	std::string_view body{Token};
	float strength{0.6f};
	if (body.starts_with('-'))
	{
		strength = 0.3f;
		body.remove_prefix(1);
	}
	else if (body.starts_with('+'))
	{
		strength = 1.f;
		body.remove_prefix(1);
	}
	else if (body.starts_with("VC"))
	{
		// in the vicinity only
		return;
	}
	bool recognized{false};
	bool shallow{false};
	bool patches{false};
	while (body.size() >= 2)
	{
		auto const code{body.substr(0, 2)};
		body.remove_prefix(2);
		recognized = read_descriptor_code(code, shallow, patches, Reading) || read_precipitation_code(code, strength, Reading) || read_obscuration_code(code, shallow, patches, Reading);
		if (false == recognized)
			break;
	}
	if (recognized)
		Reading.understood = true;
}

// the fog the report has: the thickness of it, from the vertical visibility, the shallow fog or the ordinary one
float fog_thickness_of(metar_reading const &Reading)
{
	if (Reading.verticalvisibility.has_value())
		return std::max(*Reading.verticalvisibility, 30.f);
	return Reading.shallowfog ? 8.f : 120.f;
}

float fog_noise_of(metar_reading const &Reading)
{
	if (Reading.patchyfog)
		return 0.8f;
	return Reading.shallowfog ? 0.5f : 0.3f;
}

// the visibility, the fog and the haze, the precipitation of what the report said
void apply_air(metar_reading const &Reading, weather_conditions &Conditions)
{
	if (Reading.visibility.has_value())
		Conditions.visibility = *Reading.visibility;
	Conditions.groundfog_thickness = 0.f;
	if (Reading.fog || Reading.verticalvisibility.has_value())
	{
		// the reported visibility is the one in the fog; above it the air is clearer
		auto const infog{Reading.visibility.value_or(500.f)};
		Conditions.groundfog_visibility = infog;
		Conditions.groundfog_thickness = fog_thickness_of(Reading);
		Conditions.visibility = std::max(infog * 6.f, 4000.f);
		Conditions.fog_noise = fog_noise_of(Reading);
	}
	else if (Reading.mist || Reading.haze)
	{
		Conditions.haze_height = Reading.mist ? 300.f : 1200.f;
		Conditions.fog_noise = Reading.mist ? 0.4f : 0.2f;
	}
	else
		Conditions.haze_height = 800.f;
	if (Reading.precipitation != precipitation_type::none)
	{
		Conditions.precipitation = Reading.precipitation;
		Conditions.precipitation_intensity = std::clamp(Reading.intensity, 0.1f, 1.f);
	}
	else
	{
		Conditions.precipitation = precipitation_type::none;
		Conditions.precipitation_intensity = 0.f;
	}
}

// the genus of a layer of a report: the convective ones are named, the others are told by the height, the amount and the precipitation
cloud_type report_layer_type(report_layer const &Layer, bool const Precipitating, bool const Showers)
{
	if (Layer.kind == "CB")
		return cloud_type::cumulonimbus;
	if (Layer.kind == "TCU")
		return cloud_type::towering_cumulus;
	return report_genus(Layer.base, Layer.coverage, Precipitating, Showers);
}

// the layers of the clouds of what the report said
std::vector<cloud_layer> report_clouds(metar_reading const &Reading)
{
	std::vector<cloud_layer> clouds;
	auto const precipitating{Reading.precipitation != precipitation_type::none};
	for (std::size_t l = 0; l < Reading.layers.size(); ++l)
	{
		auto const &layer{Reading.layers[l]};
		auto const type{report_layer_type(layer, precipitating && l == 0, Reading.showers)};
		auto cloud{typical_layer(type, layer.coverage, layer.base)};
		// a layer doesn't reach into the next one reported above it, apart from the towers
		if ((l + 1 < Reading.layers.size()) && (type != cloud_type::cumulonimbus) && (type != cloud_type::towering_cumulus))
			cloud.top = std::max(cloud.base + 100.f, std::min(cloud.top, Reading.layers[l + 1].base - 100.f));
		clouds.push_back(cloud);
	}
	if (Reading.thunder && std::ranges::none_of(clouds, [](cloud_layer const &Layer) { return Layer.type == cloud_type::cumulonimbus; }))
		clouds.push_back(typical_layer(cloud_type::cumulonimbus, 0.3f, 900.f));
	return clouds;
}

} // namespace

bool parse_metar(std::string_view const Report, weather_conditions &Conditions)
{
	// underscores may stand for the spaces too, as in the text of a memory cell
	auto report{upper(Report)};
	std::ranges::replace(report, '_', ' ');
	auto const tokens{split(report)};
	metar_reading reading;
	for (std::size_t i = 0; i < tokens.size(); ++i)
	{
		auto const &token{tokens[i]};
		if (ends_report(token))
			break; // forecasts and remarks
		if (is_report_label(token) || read_wind_group(token, Conditions, reading) || is_range_or_pressure_group(token) || is_station_or_time_group(token, i) || read_visibility_group(tokens, i, reading) ||
		    read_cloud_group(token, reading) || read_temperature_group(token, Conditions, reading))
			continue;
		read_present_weather(token, reading);
	}
	if (!reading.understood)
		return false;

	apply_air(reading, Conditions);
	if (reading.cloudsgiven || reading.verticalvisibility.has_value())
		Conditions.clouds = report_clouds(reading);
	Conditions.normalize();
	return true;
}

namespace
{

// the group of the wind at the ground: the described one, or the one the clouds go with, slowed down
void write_metar_wind(std::ostringstream &Report, weather_conditions const &Conditions)
{
	auto const direction{Conditions.wind_described ? Conditions.wind_direction : Conditions.cloud_wind_direction};
	auto const knots{static_cast<int>(std::round((Conditions.wind_described ? Conditions.wind_speed : Conditions.cloud_wind_speed / 1.5f) / KNOTS))};
	auto const gust{static_cast<int>(std::round(Conditions.wind_gust / KNOTS))};
	Report << std::format("{:03}{:02}", static_cast<int>(std::round(direction / 10.f) * 10.f) % 360, std::min(knots, 99));
	if (Conditions.wind_described && (gust >= knots + 5))
		Report << std::format("G{:02}", std::min(gust, 99));
	Report << "KT ";
}

// the visibility, in the fog the one of the fog
void write_metar_visibility(std::ostringstream &Report, weather_conditions const &Conditions)
{
	auto const fogged{Conditions.groundfog_thickness > 0.f};
	if (auto const visibility{fogged ? Conditions.groundfog_visibility : Conditions.visibility}; visibility >= 10000.f)
		Report << "9999";
	else
		Report << std::format("{:04}", static_cast<int>(std::round(visibility / 50.f) * 50.f));
}

// the mark of the intensity of the precipitation: light, moderate (none) or heavy
char const *metar_intensity(float const Intensity)
{
	if (Intensity < 0.4f)
		return "-";
	if (Intensity > 0.8f)
		return "+";
	return "";
}

// the kind of the precipitation, from what falls at the temperature of the air
char const *metar_falling(psychrometry::falling const Kind)
{
	if (Kind == psychrometry::falling::freezing_rain)
		return "FZRA";
	if (Kind == psychrometry::falling::wet_snow)
		return "RASN";
	if (psychrometry::is_snow(Kind))
		return "SN";
	return "RA";
}

// the precipitation, when there is any
void write_metar_precipitation(std::ostringstream &Report, weather_conditions const &Conditions)
{
	if (!(Conditions.precipitation_intensity > 0.f && Conditions.precipitation != precipitation_type::none))
		return;
	Report << ' ' << metar_intensity(Conditions.precipitation_intensity);
	std::optional<bool> rain;
	if (Conditions.precipitation != precipitation_type::automatic)
		rain = (Conditions.precipitation == precipitation_type::rain);
	std::optional<float> wetbulb;
	if (Conditions.dew_point.has_value())
		wetbulb = psychrometry::wet_bulb(Global.AirTemperature, psychrometry::relative_humidity(Global.AirTemperature, *Conditions.dew_point));
	Report << metar_falling(psychrometry::falling_kind(Global.AirTemperature, wetbulb, rain));
}

// the kind of the fog lying on the ground
char const *metar_fog(weather_conditions const &Conditions)
{
	if (Conditions.groundfog_thickness < 30.f)
		return "MIFG";
	if (Conditions.groundfog_visibility < 1000.f)
		return "FG";
	return "BR";
}

// the amount of the sky a layer of clouds holds back
char const *metar_amount(float const Coverage)
{
	if (Coverage <= 0.25f)
		return "FEW";
	if (Coverage <= 0.5f)
		return "SCT";
	if (Coverage < 0.95f)
		return "BKN";
	return "OVC";
}

// the layers of the clouds, "no significant clouds" without them
void write_metar_clouds(std::ostringstream &Report, weather_conditions const &Conditions)
{
	bool any{false};
	for (auto const &layer : Conditions.clouds)
	{
		if (layer.coverage < 0.03f)
			continue;
		Report << std::format(" {}{:03}", metar_amount(layer.coverage), std::clamp(static_cast<int>(std::round(layer.base / FEET / 100.f)), 0, 999));
		if (layer.type == cloud_type::cumulonimbus)
			Report << "CB";
		else if (layer.type == cloud_type::towering_cumulus)
			Report << "TCU";
		any = true;
	}
	if (!any)
		Report << " NSC";
}

// the temperature and the dew point
void write_metar_temperature(std::ostringstream &Report, weather_conditions const &Conditions)
{
	if (!Conditions.temperature.has_value())
		return;
	auto const temperature{static_cast<int>(std::round(*Conditions.temperature))};
	Report << std::format(" {}{:02}/", temperature < 0 ? "M" : "", std::abs(temperature));
	if (Conditions.dew_point.has_value())
	{
		auto const dewpoint{static_cast<int>(std::round(std::min(*Conditions.dew_point, *Conditions.temperature)))};
		Report << std::format("{}{:02}", dewpoint < 0 ? "M" : "", std::abs(dewpoint));
	}
}

} // namespace

std::string to_metar(weather_conditions const &Conditions)
{
	std::ostringstream report;
	report.imbue(std::locale::classic());
	write_metar_wind(report, Conditions);
	write_metar_visibility(report, Conditions);
	write_metar_precipitation(report, Conditions);
	if (Conditions.groundfog_thickness > 0.f)
		report << ' ' << metar_fog(Conditions);
	else if (Conditions.visibility < 5000.f)
		report << " BR";
	write_metar_clouds(report, Conditions);
	write_metar_temperature(report, Conditions);
	return report.str();
}

std::vector<cloud_layer> clouds_from_overcast(float const Overcast)
{
	auto const overcast{std::clamp(Overcast, 0.f, 2.f)};
	auto const sky{std::min(overcast, 1.f)};
	std::vector<cloud_layer> clouds;
	auto const add = [&](cloud_type const Type, float const Coverage, float const Base, float const Top, float const Density = 1.f) {
		clouds.push_back(cloud_layer{Type, Coverage, Base, Top, Density});
	};
	// the high veil is there on most days, hidden once the low clouds close up
	if (sky < 0.95f)
		add(cloud_type::cirrus, 0.15f + 0.3f * sky, 8200.f, 9000.f);
	if (sky <= 0.5f)
		// fair weather cumulus, growing taller with the cover
		add(cloud_type::cumulus, std::max(0.05f, sky * 0.9f), 1200.f, 2000.f + 1600.f * sky);
	else if (sky < 0.9f)
	{
		add(cloud_type::stratocumulus, 0.45f + (sky - 0.5f) * 1.2f, 1000.f, 1700.f);
		add(cloud_type::altocumulus, 0.3f, 3600.f, 4000.f);
	}
	else if (overcast <= 1.f)
	{
		add(cloud_type::stratocumulus, 0.95f + (sky - 0.9f) * 0.5f, 700.f, 1500.f);
		add(cloud_type::altostratus, 0.6f, 3500.f, 5000.f);
	}
	else
	{
		// rain or snow: a thick, low sheet, lower and denser the heavier it falls, with storms in the heaviest
		auto const precipitation{overcast - 1.f};
		add(cloud_type::nimbostratus, 1.f, 600.f - 300.f * precipitation, 3500.f, 1.f + 0.5f * precipitation);
		if (precipitation > 0.6f)
			add(cloud_type::cumulonimbus, 0.3f * (precipitation - 0.6f) / 0.4f, 600.f, 9000.f);
	}
	return clouds;
}

float visibility_from_fog_range(float const Fogend, float const Overcast)
{
	auto const range{Fogend / std::max(1.f, Overcast * 2.f)};
	return std::clamp(range * LEGACY_VISIBILITY_SCALE, 10.f, 200000.f);
}

float fog_range_from_visibility(float const Visibility, float const Overcast)
{
	return Visibility / LEGACY_VISIBILITY_SCALE * std::max(1.f, Overcast * 2.f);
}

void world_weather::reset()
{
	m_start = kept{};
	m_section.conditions.reset();
	m_section.tokens.clear();
	m_surfacewind = glm::vec2{0.f};
	m_snowing = false;
	m_section.elevation.reset();
	m_described.clouds = false;
	m_described.fog = false;
	m_known.overcast = -1.f;
	m_known.fog_end = -1.f;
	m_change.length = 0.0;
	m_change.done = 0.0;
	m_ground_set = false;
	m_ground = 0.f;
	m_cloud_offset = glm::dvec2{0.0};
	m_snow.reset();
	m_rails.reset();
	m_puddles.Reset();
	m_water.reset();
	m_wateryearday = 0;
	m_waterfog.reset();
	m_live.source.reset();
	m_live.schedule.reset();
	m_live.applied = false;
	m_live.status.clear();
	m_time = 0.0;
}

void world_weather::deserialize(cParser &Input)
{
	std::vector<std::string> tokens;
	auto token{Input.getToken<std::string>(false)};
	while (!token.empty() && lower(token) != "endweather")
	{
		tokens.push_back(token);
		token = Input.getToken<std::string>(false);
	}
	// a later section adds to an earlier one. they're read in init(), once the date of the simulation is known: the weather a
	// section takes from the climate depends on the month
	m_section.tokens.insert(m_section.tokens.end(), tokens.begin(), tokens.end());
}

void world_weather::init()
{
	m_change.length = 0.0;
	m_change.done = 0.0;
	// the weather of the settings over the one of the scenery (weather.mode): what they say is read after the section of the
	// scenery, so it wins where both say something, and a preset of the climate replaces it all but the place and the ground
	auto tokens{m_section.tokens};
	if (Global.WeatherMode == GlobalSimulation::weather_mode::manual)
		tokens.insert(tokens.end(), Global.WeatherManual.begin(), Global.WeatherManual.end());
	else if (Global.WeatherMode == GlobalSimulation::weather_mode::automatic)
	{
		// the climate only where the place of the scenery is known (its location entry, or the place the editor keeps for it);
		// elsewhere the weather the starter set (atmo, the temperature and the date of the config of the scenery) stands, as
		// without the setting, rather than the climate of a stand-in station
		auto const located{std::ranges::any_of(m_section.tokens, [](std::string const &Token) { return lower(Token) == "location"; })};
		if (located || editor_location().has_value())
		{
			tokens.emplace_back("climate");
			tokens.emplace_back("random");
		}
		else
			WriteLog("Weather: the place of the scenery isn't known, the weather of the starter stands (weather.mode auto)");
	}
	else if (Global.WeatherMode == GlobalSimulation::weather_mode::preset)
	{
		// a preset of the climate by its name, or one drawn as often as each comes in the month; the climate of the place where it's
		// known, of the stand-in station elsewhere
		auto preset{lower(Global.WeatherPreset)};
		if ((preset != "random") && (false == climate::preset_from_name(preset).has_value()))
		{
			WriteLog("Weather: unknown preset \"" + Global.WeatherPreset + "\" of weather.preset, one drawn instead");
			preset = "random";
		}
		tokens.emplace_back("climate");
		tokens.emplace_back(preset);
	}
	if (false == tokens.empty())
	{
		weather_conditions conditions;
		parse_section(tokens, conditions, &m_section.elevation, nullptr);
		m_section.conditions = conditions;
	}
	if (m_section.conditions)
	{
		// the description wins over the atmo section, wherever it was in the scenery
		m_target = *m_section.conditions;
		if (m_target.temperature.has_value())
			Global.AirTemperature = *m_target.temperature;
		m_described.clouds = true;
		m_described.fog = true;
		m_current = m_target;
		write_globals();
	}
	else
	{
		m_target = weather_conditions{};
		follow_overcast();
		follow_fog_range();
		m_current = m_target;
	}
	m_from = m_current;
	apply_snow();
	if (m_section.elevation.has_value())
	{
		// the elevation is in the axes of the scenery, the ground is kept as a height above the body: the same on the plane
		m_ground = static_cast<float>(world_geometry::height_above_body(world_geometry::plan_world_point(glm::dvec3{0.0, *m_section.elevation, 0.0})));
		m_ground_set = true;
	}
	// the live weather: the weather of the scenery stands until the first report comes, fetched at once
	m_live.source.reset();
	m_live.schedule.reset();
	m_live.applied = false;
	m_live.status.clear();
	if (Global.WeatherMode == GlobalSimulation::weather_mode::live)
	{
		if (false == georeference::scenery_origin().has_value())
		{
			m_live.status = "the scenery isn't laid on the map: the weather of the scenery";
			WriteLog("Weather: the scenery isn't laid on the map (no //$g line, no place in the editor), the weather of the scenery stands (weather.mode live)");
		}
		else if (false == live_weather::available())
		{
			m_live.status = "this build can't fetch anything: the weather of the scenery";
			WriteLog("Weather: no https in this build, the weather of the scenery stands (weather.mode live)");
		}
		else
			m_live.status = "waiting for the first report";
	}
	// the rails as the weather of the start left them: wet in the rain, iced in a freezing rain, with the leaves of the autumn
	m_rails.reset();
	m_rails.settle(surface_weather(), rails_daylight(), rails_leaves());
	m_puddles.Settle(surface_weather());
	// the ice the winter so far left on the water, unless the description says what there is
	settle_water();
	apply_ice();
	// and the fog the air of the start makes over the water
	settle_water_fog();
	m_start = state();
	WriteLog("Weather: " + to_metar(m_current) + (m_section.conditions ? " (described)" : " (from the overcast and the fog range)"));
}

bool world_weather::described_look() const
{
	return m_described.clouds && Global.weather_model();
}

void world_weather::follow_overcast()
{
	m_target.clouds = clouds_from_overcast(Global.Overcast);
	m_target.precipitation = precipitation_type::automatic;
	m_target.precipitation_intensity = std::clamp(Global.Overcast - 1.f, 0.f, 1.f);
	m_target.normalize();
	m_known.overcast = Global.Overcast;
	m_described.clouds = false;
}

void world_weather::follow_fog_range()
{
	m_target.visibility = visibility_from_fog_range(Global.fFogEnd, Global.Overcast);
	m_target.groundfog_thickness = 0.f;
	m_target.haze_height = 800.f;
	m_target.normalize();
	m_known.fog_end = Global.fFogEnd;
	m_described.fog = false;
}

void world_weather::write_globals()
{
	auto changed{false};
	if (m_described.clouds)
	{
		if (auto const overcast{m_current.overcast()}; overcast != Global.Overcast)
		{
			Global.Overcast = overcast;
			changed = true;
		}
		m_known.overcast = Global.Overcast;
	}
	if (m_described.fog)
	{
		// the fog the old renderers draw, and the scripting interface reads
		auto const fogend{std::clamp(fog_range_from_visibility(std::min(m_current.visibility, m_current.groundfog_thickness > 0.f ? m_current.groundfog_visibility : m_current.visibility), Global.Overcast), 10.f, 50000.f)};
		Global.fFogEnd = fogend;
		m_known.fog_end = Global.fFogEnd;
	}
	if (changed)
	{
		// the weather name, the turbidity and the precipitation follow the overcast. the name drives the precipitation renderer,
		// which picks it up by the change of the overcast
		simulation::Environment.compute_weather();
	}
}

namespace
{

// a value on its way From to To, the share T of it
float blend(float const From, float const To, float const T)
{
	return (To - From) * T + From;
}

// what falls: nothing where the precipitation is off
float falling_intensity(weather_conditions const &Conditions)
{
	return Conditions.precipitation == precipitation_type::none ? 0.f : Conditions.precipitation_intensity;
}

// a direction on its way From to To the shorter way round, the share T of it
float blend_direction(float const From, float const To, float const T)
{
	auto turn{To - From};
	turn -= 360.f * std::round(turn / 360.f);
	return From + turn * T;
}

// the wind of a change in progress: the one of the clouds, and the one at the ground when both sides describe it
void mix_wind(weather_conditions &Mixed, weather_conditions const &From, weather_conditions const &Target, float const T)
{
	Mixed.cloud_wind_speed = blend(From.cloud_wind_speed, Target.cloud_wind_speed, T);
	Mixed.cloud_wind_direction = blend_direction(From.cloud_wind_direction, Target.cloud_wind_direction, T);
	if (From.wind_described && Target.wind_described)
	{
		Mixed.wind_speed = blend(From.wind_speed, Target.wind_speed, T);
		Mixed.wind_gust = blend(From.wind_gust, Target.wind_gust, T);
		Mixed.wind_direction = blend_direction(From.wind_direction, Target.wind_direction, T);
	}
}

// the air of a change in progress: from what it was when the change began
void mix_air(weather_conditions &Mixed, weather_conditions const &From, weather_conditions const &Target, float const T)
{
	if (Target.dew_point.has_value())
		Mixed.dew_point = blend(From.dew_point.value_or(*Target.dew_point), *Target.dew_point, T);
	if (Target.temperature_min.has_value() && Target.temperature_max.has_value())
	{
		Mixed.temperature_min = blend(From.temperature_min.value_or(From.temperature.value_or(*Target.temperature_min)), *Target.temperature_min, T);
		Mixed.temperature_max = blend(From.temperature_max.value_or(From.temperature.value_or(*Target.temperature_max)), *Target.temperature_max, T);
	}
}

// the clouds of a change in progress: the same layers change their sizes; different ones fade out and in
void mix_clouds(weather_conditions &Mixed, weather_conditions const &From, weather_conditions const &Target, float const T)
{
	if (auto const same{(From.clouds.size() == Target.clouds.size()) &&
	                    std::equal(From.clouds.begin(), From.clouds.end(), Target.clouds.begin(), [](cloud_layer const &Left, cloud_layer const &Right) { return Left.type == Right.type; })};
	    same)
	{
		for (std::size_t i = 0; i < Mixed.clouds.size(); ++i)
		{
			auto &layer{Mixed.clouds[i]};
			auto const &from{From.clouds[i]};
			layer.coverage = blend(from.coverage, layer.coverage, T);
			layer.base = blend(from.base, layer.base, T);
			layer.top = blend(from.top, layer.top, T);
			layer.density = blend(from.density, layer.density, T);
		}
	}
	else if (T < 0.5f)
	{
		Mixed.clouds = From.clouds;
		for (auto &layer : Mixed.clouds)
			layer.coverage *= 1.f - 2.f * T;
	}
	else
	{
		for (auto &layer : Mixed.clouds)
			layer.coverage *= 2.f * T - 1.f;
	}
	Mixed.clouds.erase(std::ranges::remove_if(Mixed.clouds, [](cloud_layer const &Layer) { return Layer.coverage <= 0.f; }).begin(), Mixed.clouds.end());
}

// the weather in the middle of a change from From to Target, the share T of it
weather_conditions mix_conditions(weather_conditions const &From, weather_conditions const &Target, float const T)
{
	auto mixed{Target};
	mixed.visibility = std::exp(blend(std::log(From.visibility), std::log(Target.visibility), T));
	mixed.haze_height = blend(From.haze_height, Target.haze_height, T);
	mixed.groundfog_thickness = blend(From.groundfog_thickness, Target.groundfog_thickness, T);
	mixed.groundfog_visibility = std::exp(blend(std::log(From.groundfog_visibility), std::log(Target.groundfog_visibility), T));
	mixed.fog_noise = blend(From.fog_noise, Target.fog_noise, T);
	mixed.precipitation_intensity = blend(falling_intensity(From), falling_intensity(Target), T);
	if (mixed.precipitation == precipitation_type::none && mixed.precipitation_intensity > 0.f)
		mixed.precipitation = From.precipitation;
	mix_wind(mixed, From, Target, T);
	mix_air(mixed, From, Target, T);
	mix_clouds(mixed, From, Target, T);
	return mixed;
}

} // namespace

world_weather::kept world_weather::state() const
{
	kept now;
	now.sky.described_clouds = m_described.clouds;
	now.sky.described_fog = m_described.fog;
	now.sky.from = m_from;
	now.sky.target = m_target;
	now.sky.transition = m_change.length;
	now.sky.transition_time = m_change.done;
	now.sky.live_applied = m_live.applied;
	now.sky.cloud_offset = m_cloud_offset;
	now.sky.time = m_time;
	if (m_ground_set)
		now.sky.ground = m_ground;
	now.snow = m_snow.state();
	now.rails = m_rails.state();
	now.ice = m_water.state();
	return now;
}

void world_weather::restore(weather_progress const &Progress)
{
	m_described.clouds = Progress.described_clouds;
	m_described.fog = Progress.described_fog;
	m_from = Progress.from;
	m_target = Progress.target;
	m_change.length = Progress.transition;
	m_change.done = Progress.transition_time;
	m_current = m_change.length > 0.0 ? mix_conditions(m_from, m_target, static_cast<float>(std::clamp(m_change.done / m_change.length, 0.0, 1.0))) : m_target;
	// the overcast and the fog range of the snapshot are of this weather: nothing else set them (update())
	m_known.overcast = Global.Overcast;
	m_known.fog_end = Global.fFogEnd;
	// the next live report changes the weather as any but the first, and leaves the snow and the ice as they are
	m_live.applied = Progress.live_applied;
	m_cloud_offset = Progress.cloud_offset;
	m_time = Progress.time;
	if (Progress.ground.has_value())
	{
		m_ground = *Progress.ground;
		m_ground_set = true;
	}
}

void world_weather::restore(water_ice::surfaces const &Ice)
{
	m_water.state(Ice);
	// the ice of this day, not to be worked out anew for the date of the snapshot being another than that of the scenery
	m_wateryearday = simulation::Time.year_day();
	settle_water_fog();
}

void world_weather::update(double const Deltatime, glm::dvec3 const &Camera)
{
	update_live(Camera, Deltatime > 0.0);
	if (!m_ground_set)
	{
		// the ground below the place the simulation starts at, for want of anything better: the camera is in the cab
		m_ground = static_cast<float>(world_geometry::height_above_body(Camera)) - 3.f;
		m_ground_set = true;
	}
	// something set the old overcast or fog range: the scenery atmo, the sliders, a script, the network. tiny changes are the way
	// the precipitation is made to update after a change of the season, which keeps the description
	auto const overcastchanged{std::abs(Global.Overcast - m_known.overcast) > 1e-3f};
	if (overcastchanged)
	{
		follow_overcast();
		m_current.clouds = m_target.clouds;
		m_current.precipitation = m_target.precipitation;
		m_current.precipitation_intensity = m_target.precipitation_intensity;
		m_from = m_current;
	}
	else
		m_known.overcast = Global.Overcast;
	// the old fog thickened with the overcast, so it is followed with every change of either
	if ((std::abs(Global.fFogEnd - m_known.fog_end) > 0.5f) || (false == m_described.fog && overcastchanged))
	{
		follow_fog_range();
		m_current.visibility = m_target.visibility;
		m_current.groundfog_thickness = m_target.groundfog_thickness;
		m_current.haze_height = m_target.haze_height;
		m_from = m_current;
	}

	// a change in progress
	if (m_change.length > 0.0)
	{
		m_change.done += Deltatime;
		auto const t{static_cast<float>(std::clamp(m_change.done / m_change.length, 0.0, 1.0))};
		m_current = mix_conditions(m_from, m_target, t);
		if (t >= 1.f)
		{
			m_change.length = 0.0;
			m_current = m_target;
		}
	}
	else
		m_current = m_target;

	write_globals();

	// the clouds go with the wind
	m_time += Deltatime;
	m_cloud_offset += glm::dvec2{cloud_velocity()} * Deltatime;
	// kept small, the shaders take it in single precision; the noise of the clouds repeats long before this
	auto const period{1024.0 * 1024.0};
	m_cloud_offset = glm::mod(m_cloud_offset, glm::dvec2{period});

	update_air();
	update_snow(Deltatime);
}

glm::vec2 world_weather::ground_wind() const
{
	if (false == m_current.wind_described)
		return cloud_velocity() / 1.5f;
	// where the wind goes to, as cloud_velocity() has it
	auto const to{glm::radians(m_current.wind_direction + 180.f)};
	return glm::vec2{-std::sin(to), std::cos(to)} * m_current.wind_speed;
}

float world_weather::dew_point() const
{
	if (m_current.dew_point.has_value())
		return std::min(*m_current.dew_point, Global.AirTemperature);
	return psychrometry::dew_point(Global.AirTemperature, humidity());
}

float world_weather::humidity() const
{
	if (m_current.dew_point.has_value())
		return psychrometry::relative_humidity(Global.AirTemperature, *m_current.dew_point);
	// what the weather is likely to have: saturated in a fog, nearly so while something falls, drier the clearer the sky
	if ((m_current.groundfog_thickness > 0.f) || (m_current.visibility < 1000.f))
		return 0.98f;
	if (Global.Overcast > 1.f)
		return 0.92f;
	return 0.55f + 0.3f * std::clamp(Global.Overcast, 0.f, 1.f);
}

float world_weather::wet_bulb() const
{
	return psychrometry::wet_bulb(Global.AirTemperature, humidity());
}

psychrometry::falling world_weather::falling() const
{
	if (Global.Overcast <= 1.f)
		return psychrometry::falling::nothing;
	std::optional<bool> rain;
	if (auto const kind{precipitation_override()})
		rain = (*kind == precipitation_type::rain);
	// without a described moisture the air temperature decides, as it always did
	std::optional<float> wetbulb;
	if (m_current.dew_point.has_value())
		wetbulb = wet_bulb();
	return psychrometry::falling_kind(Global.AirTemperature, wetbulb, rain);
}

std::optional<glm::vec2> world_weather::location() const
{
	return m_current.location ? m_current.location : editor_location();
}

void world_weather::update_air()
{
	if (m_current.temperature_min.has_value() && m_current.temperature_max.has_value())
	{
		auto const &time{simulation::Time.data()};
		auto const hour{static_cast<float>(time.wHour) + static_cast<float>(time.wMinute) / 60.f + static_cast<float>(time.wSecond) / 3600.f};
		Global.AirTemperature = psychrometry::diurnal_temperature(*m_current.temperature_min, *m_current.temperature_max, hour);
	}
	// the weather name tells the snow from the rain; it follows the air as the day goes
	if (auto const snowing{psychrometry::is_snow(falling())}; snowing != m_snowing)
	{
		m_snowing = snowing;
		simulation::Environment.compute_weather();
	}
}

void world_weather::apply_snow()
{
	if (false == m_target.snow_depth.has_value())
		return;
	m_snow.set(*m_target.snow_depth, m_target.snow_drift, ground_wind(), m_target.snow_fresh, m_target.snow_tracks);
	WriteLog(std::format("Weather: snow cover {:f} m", *m_target.snow_depth));
	// applied once; a later change of the weather keeps the snow as it lies then
	m_target.snow_depth.reset();
	m_current.snow_depth.reset();
}

void world_weather::apply_ice()
{
	if (!m_target.ice_thickness.has_value())
		return;
	m_water.set(*m_target.ice_thickness, m_target.ice_snow);
	WriteLog(std::format("Weather: ice on still water {:.2f} m", *m_target.ice_thickness));
	// applied once; a later change of the weather keeps the ice as it is then
	m_target.ice_thickness.reset();
	m_current.ice_thickness.reset();
}

void world_weather::settle_water()
{
	// the normals of the months at the station of the place, or of the stand-in one
	auto const place{location()};
	auto const &station{place ? climate::stations().nearest(place->x, place->y) : climate::default_station()};
	std::array<water_ice::day, 12> months;
	std::ranges::transform(station.months, months.begin(), [](climate::month const &Month) { return water_ice::day{Month.temperature_min, Month.temperature_max}; });
	m_wateryearday = simulation::Time.year_day();
	auto days{water_ice::season_days(months, m_wateryearday)};
	// the warm months leave no ice, but the water is as warm as their last weeks made it
	if (days.empty())
		days = water_ice::last_days(months, m_wateryearday);
	// the last days were as today is: a frost colder than the normals, a thaw milder
	auto today{water_ice::day{Global.AirTemperature, Global.AirTemperature}};
	if (m_current.temperature_min.has_value() && m_current.temperature_max.has_value())
		today = water_ice::day{*m_current.temperature_min, *m_current.temperature_max};
	water_ice::recent_days(days, today);
	m_water.settle(days, m_snow.depth());
	if (auto const thickness{m_water.state(water_ice::water_kind::still).thickness}; thickness > 0.f)
		WriteLog(std::format("Weather: ice on still water {:.2f} m, by the climate of {} up to this day", thickness, station.name));
}

void world_weather::settle_water(std::span<water_ice::day const> const Days)
{
	if (Days.empty())
		return;
	m_water.settle(Days, m_snow.depth());
	WriteLog(std::format("Weather: ice on still water {:.2f} m, by the last {} days at the place", m_water.state(water_ice::water_kind::still).thickness, Days.size()));
}

void world_weather::settle_water_fog()
{
	// the wind of the simulation takes its time to follow the weather, and isn't set at all before the first frame: the wind
	// of the weather itself, as the snow of the start has it
	auto air{water_air()};
	air.wind = glm::length(ground_wind());
	m_waterfog.settle(air, m_water);
}

void world_weather::update_water(double const Deltatime, snow_weather const &Weather)
{
	// a date set by hand is another winter, or none: the ice of the days before it
	if (auto const today{simulation::Time.year_day()}; today != m_wateryearday)
	{
		if (auto const days{(today - m_wateryearday + 365) % 365}; (m_wateryearday != 0) && (days > 1))
			settle_water();
		m_wateryearday = today;
	}
	m_water.set_time_scale(m_snow.time_scale());
	m_water.update(Deltatime, Weather, rails_daylight());
	m_waterfog.set_time_scale(m_snow.time_scale());
	m_waterfog.update(Deltatime, water_air(), m_water);
}

water_fog::air world_weather::water_air() const
{
	water_fog::air air;
	air.temperature = Global.AirTemperature;
	// the dew point the weather describes, though the night cooled the air past it; without one the likely one of the weather
	air.dew_point = m_current.dew_point.value_or(dew_point());
	air.wind = glm::length(m_surfacewind);
	air.cloudiness = std::clamp(m_current.overcast(), 0.f, 1.f);
	air.precipitation = std::clamp(Global.Overcast - 1.f, 0.f, 1.f);
	return air;
}

std::optional<glm::dvec2> world_weather::live_place(glm::dvec3 const &Camera)
{
	auto const origin{georeference::scenery_origin()};
	if (false == origin.has_value())
		return std::nullopt;
	// the vehicle driven, else the camera
	auto const *vehicle{(simulation::Train != nullptr) ? simulation::Train->Dynamic() : nullptr};
	return georeference::to_degrees(*origin, vehicle != nullptr ? vehicle->GetPosition() : Camera);
}

void world_weather::take_live_report(live_weather::report const &Report)
{
	if (false == Report.error.empty())
	{
		m_live.status = "the fetch failed: " + Report.error;
		WriteLog(std::format("Weather: live weather of {:f}, {:f} not fetched: {}", Report.place.x, Report.place.y, Report.error));
		// tried again in a minute
		m_live.schedule.failed(live_weather::wall_clock());
		return;
	}
	// the report read as any other; the place kept for the climate and the sun
	auto conditions{m_target};
	auto const place{conditions.location};
	conditions = weather_conditions{};
	conditions.location = place;
	if (false == parse_metar(Report.metar, conditions))
	{
		m_live.status = "the report wasn't understood: " + Report.metar;
		return;
	}
	// the first report comes with the snow lying there and goes at once; the next ones change the weather over two minutes
	// and leave the snow as the simulation keeps it
	auto const first{false == m_live.applied};
	if (first)
		conditions.snow_depth = Report.snow_depth;
	apply(conditions, m_live.applied ? 120.f : 0.f, m_live.applied);
	m_live.applied = true;
	// and with the ice the days before it left there, and the fog its air makes over the water
	if (first)
	{
		settle_water(Report.past_days);
		settle_water_fog();
		m_puddles.Settle(surface_weather());
	}
	auto const place_text{std::format("{:.4f}, {:.4f}", Report.place.x, Report.place.y)};
	m_live.status = std::string{"Open-Meteo at "} + place_text + ": " + Report.metar;
	WriteLog("Weather: live weather of " + std::string{place_text} + " (Open-Meteo): " + Report.metar);
}

void world_weather::update_live(glm::dvec3 const &Camera, bool const Running)
{
	if ((Global.WeatherMode != GlobalSimulation::weather_mode::live) || EditorModeFlag || (false == live_weather::available()))
		return;
	if (auto const report{m_live.source.take()})
		take_live_report(*report);
	// no new fetch while the simulation stands in a pause; one that became due meanwhile goes out as it runs again
	if (false == Running)
		return;
	auto const now{live_weather::wall_clock()};
	if ((false == m_live.schedule.due(now)) || m_live.source.busy())
		return;
	auto const place{live_place(Camera)};
	if (false == place.has_value())
		return;
	// the days before are for the first report only
	m_live.source.request(*place, false == m_live.applied);
	m_live.schedule.fetched(now, static_cast<double>(Global.WeatherLiveInterval));
}

snow_weather world_weather::surface_weather() const
{
	snow_weather weather;
	weather.temperature = Global.AirTemperature;
	weather.humidity = humidity();
	weather.wet_bulb = psychrometry::wet_bulb(weather.temperature, weather.humidity);
	weather.wind = m_surfacewind;
	// what falls: the overcast past 1 is the precipitation (weather_conditions::overcast()), as the renderers draw it
	auto const intensity{std::clamp(Global.Overcast - 1.f, 0.f, 1.f)};
	auto const snow{psychrometry::is_snow(falling())};
	weather.snowfall = (snow ? intensity : 0.f);
	weather.rainfall = (snow ? 0.f : intensity);
	// a fog thick enough to leave rime on the wires
	weather.fog = std::clamp(1.f - m_current.visibility / 1000.f, 0.f, 1.f);
	return weather;
}

float world_weather::rails_daylight()
{
	// the height of the sun, degrees: dark at the end of the civil twilight, full day a little over the horizon
	auto const angle{simulation::Environment.sun().getAngle()};
	return std::clamp((angle + 6.f) / 16.f, 0.f, 1.f);
}

float world_weather::rails_leaves()
{
	return rail_surface::leaf_season(simulation::Time.year_day()) * std::max(Global.physics_weather.leaves, 0.f);
}

void world_weather::update_snow(double const Deltatime)
{
	using enum snow_cover::ice_kind;
	auto const weather{surface_weather()};
	// the kinds of the ice on the wires the settings let the weather lay (physics.weather.glaze, .rimehard, .rimesoft, .wetsnow)
	auto const &settings{Global.physics_weather};
	m_snow.set_wire_ice_kind(glaze, settings.glaze);
	m_snow.set_wire_ice_kind(rime_hard, settings.rime_hard);
	m_snow.set_wire_ice_kind(rime_soft, settings.rime_soft);
	m_snow.set_wire_ice_kind(wet_snow, settings.wet_snow);
	m_snow.update(Deltatime, weather);
	m_rails.set_time_scale(m_snow.time_scale());
	m_rails.update(Deltatime, weather, rails_daylight(), rails_leaves());
	m_puddles.Update(Deltatime * static_cast<double>(m_snow.time_scale()), weather);
	update_water(Deltatime, weather);
}

glm::vec2 world_weather::cloud_velocity() const
{
	// where the wind goes to, from the north clockwise. the world has the north at +z and the west at +x
	auto const to{glm::radians(m_current.cloud_wind_direction + 180.f)};
	return glm::vec2{-std::sin(to), std::cos(to)} * m_current.cloud_wind_speed;
}

std::optional<precipitation_type> world_weather::precipitation_override() const
{
	if (!m_described.clouds)
		return std::nullopt;
	if (m_current.precipitation == precipitation_type::rain || m_current.precipitation == precipitation_type::snow)
		return m_current.precipitation;
	return std::nullopt;
}

void world_weather::apply(weather_conditions const &Conditions, float const Transition, bool const Quiet)
{
	m_from = m_current;
	m_target = Conditions;
	m_target.normalize();
	if (m_target.temperature.has_value())
		Global.AirTemperature = *m_target.temperature;
	m_described.clouds = true;
	m_described.fog = true;
	m_change.length = std::max(Transition, 0.f);
	m_change.done = 0.0;
	if (m_change.length <= 0.0)
		m_current = m_target;
	apply_snow();
	apply_ice();
	write_globals();
	if (false == Quiet)
		WriteLog(std::format("Weather: changed to {}{}", to_metar(m_target), m_change.length > 0.0 ? std::format(" over {} s", static_cast<int>(m_change.length)) : std::string{}));
}

bool world_weather::apply_text(std::string_view const Text, float const Transition)
{
	auto tokens{split(Text)};
	if (tokens.empty())
		return false;
	auto conditions{m_target};
	auto transition{Transition};
	if (is_section_keyword(tokens.front()))
	{
		parse_section(glue_quoted_reports(tokens), conditions, nullptr, &transition);
	}
	else if (!parse_metar(Text, conditions))
		return false;
	apply(conditions, transition);
	return true;
}
