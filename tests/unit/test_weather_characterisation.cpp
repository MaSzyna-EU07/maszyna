#include "stdafx.h"
#include "doctest.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <format>
#include <functional>
#include <optional>
#include <random>
#include <string>
#include <string_view>
#include <vector>

#include "editor/editorGeoMap.hpp"
#include "editor/editorSettings.hpp"
#include "environment/climate.h"
#include "environment/weather.h"
#include "simulation/simulationtime.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "utilities/parser.h"

// characterisation of parse_metar and of the text of a weather section (world_weather::apply_text, parse_section in
// environment/weather.cpp): texts drawn from the groups of a report and the entries of a section, the good ones and the ones which are
// not (a wrong length, letters in a number, entries cut short, unknown words), read into the weather with and without
// weather.scenerymodel, from the default weather and from one with a described day. What they make of them is read into a text, with
// the answer of the function and the old global state the weather writes; the text of all of them is kept as a hash

namespace legacy {

using namespace std::string_view_literals;

float const FEET{0.3048f};
float const KNOTS{0.514444f};

bool parse_metar(std::string_view Report, weather_conditions &Conditions);

namespace {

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

// reads the body of a weather section (or the text the scripting interface gives) into Conditions
void parse_section(std::vector<std::string> const &Tokens, weather_conditions &Conditions, std::optional<float> *Elevation, float *Transition)
{
	std::size_t i{0};
	auto const next_number = [&](float &Value) {
		if (i < Tokens.size())
		{
			if (auto const value = number(Tokens[i]))
			{
				Value = *value;
				++i;
				return true;
			}
		}
		return false;
	};
	while (i < Tokens.size())
	{
		auto const keyword{lower(Tokens[i++])};
		if (keyword == "metar")
		{
			// the report is a single quoted token, or the rest of the tokens up to the next keyword of the section
			if (i < Tokens.size())
				legacy::parse_metar(strip_quotes(Tokens[i++]), Conditions);
		}
		else if (keyword == "visibility")
			next_number(Conditions.visibility);
		else if (keyword == "haze")
			next_number(Conditions.haze_height);
		else if (keyword == "groundfog")
		{
			next_number(Conditions.groundfog_thickness);
			next_number(Conditions.groundfog_visibility);
		}
		else if (keyword == "fognoise")
			next_number(Conditions.fog_noise);
		else if (keyword == "noclouds" || keyword == "clear")
			Conditions.clouds.clear();
		else if (keyword == "clouds")
		{
			if (i >= Tokens.size())
				break;
			auto const type{cloud_type_from_name(Tokens[i++])};
			if (!type)
			{
				WriteLog("Weather: unknown cloud genus \"" + Tokens[i - 1] + "\"", logtype::file);
				continue;
			}
			auto const &genus{cloud_genus_info(*type)};
			float coverage{0.f};
			if (i < Tokens.size())
			{
				auto const amount{coverage_from_amount(upper(Tokens[i]))};
				if (amount >= 0.f)
				{
					coverage = amount;
					++i;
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
			Conditions.clouds.push_back(layer);
		}
		else if (keyword == "precipitation")
		{
			if (i < Tokens.size())
			{
				auto const kind{lower(Tokens[i])};
				if (auto const known{kind == "none" || kind == "rain" || kind == "snow" || kind == "auto" || kind == "automatic"}; known)
				{
					++i;
					Conditions.precipitation = (kind == "none") ? precipitation_type::none : (kind == "rain") ? precipitation_type::rain : (kind == "snow") ? precipitation_type::snow : precipitation_type::automatic;
				}
				Conditions.precipitation_intensity = (Conditions.precipitation == precipitation_type::none) ? 0.f : 0.5f;
				next_number(Conditions.precipitation_intensity);
			}
		}
		else if (keyword == "cloudwind")
		{
			next_number(Conditions.cloud_wind_direction);
			next_number(Conditions.cloud_wind_speed);
		}
		else if (keyword == "wind")
		{
			// wind direction speed [gust]: at the ground
			auto direction{Conditions.wind_direction};
			auto speed{Conditions.wind_speed};
			auto gust{0.f};
			if (next_number(direction) && next_number(speed))
			{
				next_number(gust);
				describe_wind(Conditions, direction, speed, gust);
			}
		}
		else if (keyword == "temperature")
		{
			float temperature{0.f};
			if (next_number(temperature))
			{
				Conditions.temperature = temperature;
				// a single temperature holds all day
				Conditions.temperature_min.reset();
				Conditions.temperature_max.reset();
			}
		}
		else if (keyword == "temperaturerange")
		{
			// temperaturerange lowest highest: of the day
			float lowest{0.f};
			float highest{0.f};
			if (next_number(lowest) && next_number(highest))
			{
				Conditions.temperature_min = std::min(lowest, highest);
				Conditions.temperature_max = std::max(lowest, highest);
				Conditions.temperature = 0.5f * (lowest + highest);
			}
		}
		else if (keyword == "dewpoint")
		{
			float dewpoint{0.f};
			if (next_number(dewpoint))
				Conditions.dew_point = dewpoint;
		}
		else if (keyword == "humidity")
		{
			// relative humidity in percent, at the temperature given before it (or the one of the simulation)
			float humidity{0.f};
			if (next_number(humidity))
				Conditions.dew_point = psychrometry::dew_point(Conditions.temperature.value_or(Global.AirTemperature), std::clamp(humidity / 100.f, 0.01f, 1.f));
		}
		else if (keyword == "location")
		{
			float latitude{0.f};
			float longitude{0.f};
			if (next_number(latitude) && next_number(longitude))
				Conditions.location = glm::vec2{latitude, longitude};
		}
		else if (keyword == "climate")
		{
			// climate [kind]: the weather the place has in this month; without a kind an average day
			std::string kind{"typical"};
			if ((i < Tokens.size()) && (false == is_section_keyword(Tokens[i])) && (false == number(Tokens[i]).has_value()))
				kind = lower(Tokens[i++]);
			if (false == describe_climate(Conditions, kind))
				WriteLog("Weather: unknown kind of weather \"" + kind + "\"", logtype::file);
		}
		else if (keyword == "elevation")
		{
			float elevation{0.f};
			if (next_number(elevation) && (Elevation != nullptr))
				*Elevation = elevation;
		}
		else if (keyword == "seed")
		{
			float seed{0.f};
			if (next_number(seed))
				Conditions.seed = static_cast<std::uint32_t>(std::max(seed, 0.f));
		}
		else if (keyword == "snowcover")
		{
			// snowcover depth [drift [fresh [tracks]]]: the snow lying, m, how far it is worked into drifts and how loose it is, 0..1,
			// and the share of it lying on the tracks too, as before the first train went (without it the tracks are cleared)
			float depth{0.f};
			if (next_number(depth))
			{
				Conditions.snow_depth = std::max(depth, 0.f);
				next_number(Conditions.snow_drift);
				next_number(Conditions.snow_fresh);
				next_number(Conditions.snow_tracks);
			}
		}
		else if (keyword == "transition")
		{
			float transition{0.f};
			if (next_number(transition) && (Transition != nullptr))
				*Transition = std::max(transition, 0.f);
		}
		else
			WriteLog("Weather: unknown entry \"" + Tokens[i - 1] + "\"", logtype::file);
	}
	Conditions.normalize();
}

bool is_section_keyword(std::string const &Token)
{
	static std::array<char const *, 21> const keywords{"metar",     "visibility", "haze", "groundfog",  "fognoise",  "noclouds", "clear",            "clouds",   "precipitation", "cloudwind", "temperature",
	                                                   "elevation", "seed",       "transition", "snowcover", "wind",     "temperaturerange", "dewpoint", "humidity",      "location",  "climate"};
	auto const token{lower(Token)};
	return std::ranges::any_of(keywords, [&](char const *Keyword) { return token == Keyword; });
}

} // namespace

bool parse_metar(std::string_view const Report, weather_conditions &Conditions)
{
	// underscores may stand for the spaces too, as in the text of a memory cell
	auto report{upper(Report)};
	std::ranges::replace(report, '_', ' ');
	auto const tokens{split(report)};
	bool understood{false};
	bool cloudsgiven{false};
	std::vector<cloud_layer> clouds;
	struct report_layer
	{
		float coverage;
		float base;
		std::string kind;
	};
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

	for (std::size_t i = 0; i < tokens.size(); ++i)
	{
		auto token{tokens[i]};
		if (token == "TEMPO" || token == "BECMG" || token == "RMK" || token == "NOSIG" || token == "TREND")
			break; // forecasts and remarks
		if (token == "METAR" || token == "SPECI" || token == "AUTO" || token == "COR" || token == "NIL")
			continue;
		// wind: dddssKT, dddssGggKT, VRBssKT, MPS or KMH
		{
			auto const unit{token.ends_with("KT") ? 2 : (token.ends_with("MPS") || token.ends_with("KMH")) ? 3 : 0};
			if (unit > 0 && token.size() >= 5 + static_cast<std::size_t>(unit))
			{
				auto const body{token.substr(0, token.size() - unit)};
				auto const direction{body.substr(0, 3)};
				auto speedtext{body.substr(3)};
				std::string gusttext;
				if (auto const gust = speedtext.find('G'); gust != std::string::npos)
				{
					gusttext = speedtext.substr(gust + 1);
					speedtext = speedtext.substr(0, gust);
				}
				if ((all_digits(direction) || direction == "VRB") && all_digits(speedtext))
				{
					auto const scale{token.ends_with("KT") ? KNOTS : token.ends_with("KMH") ? (1.f / 3.6f) : 1.f};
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
					understood = true;
					continue;
				}
			}
		}
		// variable wind direction range, runway visual range, pressure
		if ((token.size() == 7 && token[3] == 'V' && all_digits(token.substr(0, 3)) && all_digits(token.substr(4))) || (token.size() > 1 && token[0] == 'R' && token.find('/') != std::string::npos) ||
		    (token.size() == 5 && (token[0] == 'Q' || token[0] == 'A') && all_digits(token.substr(1))))
			continue;
		// station and time
		if ((token.size() == 4 && std::all_of(token.begin(), token.end(), [](char c) { return std::isalpha(static_cast<unsigned char>(c)) != 0; }) && i == 0) ||
		    (token.size() == 7 && token.back() == 'Z' && all_digits(token.substr(0, 6))))
			continue;
		if (token == "CAVOK")
		{
			visibility = 15000.f;
			cloudsgiven = true;
			understood = true;
			continue;
		}
		// visibility in metres, 9999 being 10 km or more
		if (token.size() == 4 && all_digits(token))
		{
			auto const value{static_cast<float>(std::stoi(token))};
			visibility = (value >= 9999.f) ? 15000.f : std::max(value, 50.f);
			understood = true;
			continue;
		}
		if (token.size() > 4 && all_digits(token.substr(0, 4)) && !all_digits(token.substr(4)) && token.substr(4).find_first_not_of("NESW") == std::string::npos)
			continue; // lowest visibility in a direction
		// visibility in statute miles: P6SM, 10SM, 1/2SM, 1 1/2SM
		if (token.ends_with("SM"))
		{
			auto body{token.substr(0, token.size() - 2)};
			float miles{-1.f};
			if (!body.empty() && (body[0] == 'P' || body[0] == 'M'))
				body.erase(0, 1);
			if (auto const slash = body.find('/'); slash != std::string::npos)
			{
				auto const numerator{body.substr(0, slash)};
				auto const denominator{body.substr(slash + 1)};
				if (all_digits(numerator) && all_digits(denominator) && std::stoi(denominator) > 0)
					miles = static_cast<float>(std::stoi(numerator)) / static_cast<float>(std::stoi(denominator));
				// a whole number before the fraction
				if (i > 0 && all_digits(tokens[i - 1]) && tokens[i - 1].size() <= 2 && visibility)
					miles += *visibility / 1609.34f;
			}
			else if (all_digits(body))
				miles = static_cast<float>(std::stoi(body));
			if (miles >= 0.f)
			{
				visibility = std::max(miles * 1609.34f, 50.f);
				understood = true;
			}
			continue;
		}
		if (all_digits(token) && token.size() <= 2 && i + 1 < tokens.size() && tokens[i + 1].ends_with("SM"))
		{
			// whole miles before a fraction, added by the fraction
			visibility = static_cast<float>(std::stoi(token)) * 1609.34f;
			continue;
		}
		// clouds
		if (token == "SKC" || token == "CLR" || token == "NSC" || token == "NCD")
		{
			cloudsgiven = true;
			understood = true;
			continue;
		}
		if (token.size() >= 6 && coverage_from_amount(token.substr(0, 3)) >= 0.f)
		{
			auto const height{token.substr(3, 3)};
			auto const kind{token.substr(6)};
			cloudsgiven = true;
			understood = true;
			if (all_digits(height))
				layers.emplace_back(coverage_from_amount(token.substr(0, 3)), static_cast<float>(std::stoi(height)) * 100.f * FEET, kind);
			continue;
		}
		if (token.size() == 5 && token.starts_with("VV"))
		{
			if (all_digits(token.substr(2)))
				verticalvisibility = static_cast<float>(std::stoi(token.substr(2))) * 100.f * FEET;
			understood = true;
			continue;
		}
		// temperature and dew point
		if (auto const slash = token.find('/'); slash != std::string::npos && slash > 0)
		{
			auto temperature{token.substr(0, slash)};
			auto const negative{temperature[0] == 'M'};
			if (negative)
				temperature.erase(0, 1);
			if (all_digits(temperature) && temperature.size() <= 2)
			{
				Conditions.temperature = static_cast<float>(std::stoi(temperature)) * (negative ? -1.f : 1.f);
				Conditions.temperature_min.reset();
				Conditions.temperature_max.reset();
				auto dewpoint{token.substr(slash + 1)};
				auto const below{(false == dewpoint.empty()) && (dewpoint[0] == 'M')};
				if (below)
					dewpoint.erase(0, 1);
				// the dew point tells the snow from the rain (world_weather::falling()). the weather section of a scenery without
				// weather.scenerymodel goes by the air temperature alone, as it always did
				if (all_digits(dewpoint) && (dewpoint.size() <= 2) && Global.weather_model())
					Conditions.dew_point = static_cast<float>(std::stoi(dewpoint)) * (below ? -1.f : 1.f);
				understood = true;
				continue;
			}
		}
		// present weather: intensity, descriptor, phenomena
		{
			std::string_view body{token};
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
				continue;
			}
			bool recognized{false};
			bool shallow{false};
			bool patches{false};
			bool freezing{false};
			while (body.size() >= 2)
			{
				auto const code{body.substr(0, 2)};
				body.remove_prefix(2);
				if (code == "MI") { shallow = true; recognized = true; }
				else if (code == "BC" || code == "PR") { patches = true; recognized = true; }
				else if (code == "SH") { showers = true; recognized = true; }
				else if (code == "TS") { thunder = true; showers = true; recognized = true; }
				else if (code == "FZ") { freezing = true; recognized = true; }
				else if (code == "DR" || code == "BL") { recognized = true; }
				else if (code == "RA" || code == "DZ" || code == "UP")
				{
					if (precipitation != precipitation_type::snow)
						precipitation = precipitation_type::rain;
					intensity = std::max(intensity, strength * (code == "DZ" ? 0.4f : 1.f));
					recognized = true;
				}
				else if (code == "SN" || code == "SG" || code == "PL" || code == "IC" || code == "GS" || code == "GR")
				{
					precipitation = precipitation_type::snow;
					intensity = std::max(intensity, strength);
					recognized = true;
				}
				else if (code == "FG") { fog = true; shallowfog = shallowfog || shallow; patchyfog = patchyfog || patches; recognized = true; }
				else if (code == "BR") { mist = true; recognized = true; }
				else if (code == "HZ" || code == "FU" || code == "DU" || code == "SA" || code == "VA") { haze = true; recognized = true; }
				else
				{
					recognized = false;
					break;
				}
			}
			(void)freezing;
			if (recognized)
			{
				understood = true;
				continue;
			}
		}
	}
	if (!understood)
		return false;

	if (visibility)
		Conditions.visibility = *visibility;
	Conditions.groundfog_thickness = 0.f;
	if (fog || verticalvisibility)
	{
		// the reported visibility is the one in the fog; above it the air is clearer
		auto const infog{visibility.value_or(500.f)};
		Conditions.groundfog_visibility = infog;
		Conditions.groundfog_thickness = verticalvisibility ? std::max(*verticalvisibility, 30.f) : shallowfog ? 8.f : 120.f;
		Conditions.visibility = std::max(infog * 6.f, 4000.f);
		Conditions.fog_noise = patchyfog ? 0.8f : shallowfog ? 0.5f : 0.3f;
	}
	else if (mist || haze)
	{
		Conditions.haze_height = mist ? 300.f : 1200.f;
		Conditions.fog_noise = mist ? 0.4f : 0.2f;
	}
	else
		Conditions.haze_height = 800.f;
	if (precipitation != precipitation_type::none)
	{
		Conditions.precipitation = precipitation;
		Conditions.precipitation_intensity = std::clamp(intensity, 0.1f, 1.f);
	}
	else
	{
		Conditions.precipitation = precipitation_type::none;
		Conditions.precipitation_intensity = 0.f;
	}
	if (cloudsgiven || verticalvisibility)
	{
		auto const precipitating{precipitation != precipitation_type::none};
		for (std::size_t l = 0; l < layers.size(); ++l)
		{
			auto const &layer{layers[l]};
			cloud_type type;
			if (layer.kind == "CB")
				type = cloud_type::cumulonimbus;
			else if (layer.kind == "TCU")
				type = cloud_type::towering_cumulus;
			else
				type = report_genus(layer.base, layer.coverage, precipitating && l == 0, showers);
			auto cloud{typical_layer(type, layer.coverage, layer.base)};
			// a layer doesn't reach into the next one reported above it, apart from the towers
			if ((l + 1 < layers.size()) && (type != cloud_type::cumulonimbus) && (type != cloud_type::towering_cumulus))
				cloud.top = std::max(cloud.base + 100.f, std::min(cloud.top, layers[l + 1].base - 100.f));
			clouds.push_back(cloud);
		}
		if (thunder && std::none_of(clouds.begin(), clouds.end(), [](cloud_layer const &Layer) { return Layer.type == cloud_type::cumulonimbus; }))
			clouds.push_back(typical_layer(cloud_type::cumulonimbus, 0.3f, 900.f));
		Conditions.clouds = clouds;
	}
	Conditions.normalize();
	return true;
}

bool apply_text(world_weather &Weather, std::string_view const Text, float const Transition)
{
	auto tokens{split(Text)};
	if (tokens.empty())
		return false;
	auto conditions{Weather.target()};
	auto transition{Transition};
	if (is_section_keyword(tokens.front()))
	{
		// the quoted report of a section given as a text is split here, glue it back up to the next keyword
		std::vector<std::string> glued;
		for (std::size_t i = 0; i < tokens.size(); ++i)
		{
			glued.push_back(tokens[i]);
			if (lower(tokens[i]) == "metar")
			{
				std::string report;
				while (i + 1 < tokens.size() && !is_section_keyword(tokens[i + 1]))
					report += (report.empty() ? "" : " ") + strip_quotes(tokens[++i]);
				glued.push_back(report);
			}
		}
		parse_section(glued, conditions, nullptr, &transition);
	}
	else if (!legacy::parse_metar(Text, conditions))
		return false;
	Weather.apply(conditions, transition);
	return true;
}

} // namespace legacy

namespace {

std::string number( float const Value ) {
    char buffer[ 32 ];
    std::snprintf( buffer, sizeof buffer, "%.4g", static_cast<double>( Value ) );
    return buffer;
}

std::string number( std::optional<float> const &Value ) {
    return Value ? number( *Value ) : std::string{ "-" };
}

std::string describe( weather_conditions const &Weather ) {
    std::string out;
    for( auto const &layer : Weather.clouds ) {
        out += "cloud " + std::to_string( static_cast<int>( layer.type ) ) + " " + number( layer.coverage ) + " " + number( layer.base ) + " " + number( layer.top ) + " " + number( layer.density ) + "\n";
    }
    out += "visibility " + number( Weather.visibility ) + " haze " + number( Weather.haze_height ) + " fog " + number( Weather.groundfog_thickness ) + " " + number( Weather.groundfog_visibility ) + " " + number( Weather.fog_noise ) + "\n";
    out += "precipitation " + std::to_string( static_cast<int>( Weather.precipitation ) ) + " " + number( Weather.precipitation_intensity ) + "\n";
    out += "cloudwind " + number( Weather.cloud_wind_direction ) + " " + number( Weather.cloud_wind_speed ) + "\n";
    out += "wind " + std::to_string( Weather.wind_described ) + " " + number( Weather.wind_direction ) + " " + number( Weather.wind_speed ) + " " + number( Weather.wind_gust ) + "\n";
    out += "temperature " + number( Weather.temperature ) + " " + number( Weather.temperature_min ) + " " + number( Weather.temperature_max ) + " dew " + number( Weather.dew_point ) + "\n";
    out += "snow " + number( Weather.snow_depth ) + " " + number( Weather.snow_drift ) + " " + number( Weather.snow_fresh ) + " " + number( Weather.snow_tracks ) + " seed " + std::to_string( Weather.seed ) + "\n";
    out += "location " + ( Weather.location ? number( Weather.location->x ) + " " + number( Weather.location->y ) : std::string{ "-" } ) + "\n";
    return out;
}

std::uint64_t fnv( std::string const &Text, std::uint64_t Hash ) {
    for( auto const c : Text ) {
        Hash ^= static_cast<unsigned char>( c );
        Hash *= 1099511628211ULL;
    }
    return Hash;
}

// the groups of a report: the ones the function reads, the ones it passes over and the ones it can't take
std::vector<char const *> const kGroups {
    "METAR", "SPECI", "AUTO", "COR", "NIL", "TEMPO", "BECMG", "RMK", "NOSIG", "TREND",
    "EPWA", "EPKK", "EP1A", "191200Z", "19120Z", "191200X",
    "27010KT", "27010G25KT", "VRB03KT", "18005MPS", "18005G10MPS", "09010KMH", "36020G30KMH", "123KT", "ABC10KT", "27010GXXKT", "27010G", "VRB", "00000KT", "KT", "27010MPS25",
    "240V300", "24A300", "R27/0800", "R/", "R", "Q1013", "A2992", "Q10", "A29921",
    "CAVOK", "9999", "0800", "0010", "5000", "0", "00", "12345", "1500NW", "1500SW", "1500XY", "1500", "15000NE",
    "P6SM", "10SM", "1/2SM", "M1/4SM", "1/0SM", "ABCSM", "SM", "99999999999SM", "1", "2", "3", "12", "123", "1/4SM", "3/4SM",
    "SKC", "CLR", "NSC", "NCD",
    "FEW020", "SCT040", "BKN015", "OVC008", "FEW030CB", "SCT045TCU", "BKN100", "OVC250", "FEW060", "BKN004", "SCT0XX", "OVCXXX", "FEW", "OVC12", "BKN070TCU", "FEW080CB", "SCT015", "BKN025",
    "VV002", "VV///", "VV010", "VV12", "VV",
    "15/10", "M05/M07", "M05/", "05/M02", "20/", "123/10", "//", "/10", "00/00", "M00/M01", "9/7", "M10/M12", "15/XX", "M/05",
    "-RA", "+RA", "RA", "-DZ", "DZ", "+SN", "SN", "-SN", "SHRA", "TSRA", "+TSRA", "FZRA", "FZDZ", "VCSH", "VCTS", "BR", "HZ", "FG", "MIFG", "BCFG", "PRFG", "FU", "DU", "SA", "VA", "-SG", "GR", "GS",
    "UP", "RASN", "SNRA", "XX", "RAXX", "R2", "-", "+", "DRSN", "BLSN", "-SHSN", "FGBR",
};

// the words after an entry of a section
std::vector<char const *> const kWords {
    "5", "0", "0.5", "1", "3", "12.5", "100", "250", "1500", "8000", "-3", "-12", "abc", "1x", "rain", "snow", "none", "auto", "automatic", "cumulus", "Cb", "TCu", "cirrus", "towering_cumulus", "bogus",
    "FEW", "sct", "BKN", "ovc", "random", "typical", "storm", "fog", "frost", "gale", "heat", "blizzard", "overcast", "fair", "nonsense", "visibility", "wind", "seed",
};

std::vector<char const *> const kEntries {
    "metar", "visibility", "haze", "groundfog", "fognoise", "noclouds", "clear", "clouds", "precipitation", "cloudwind", "temperature", "temperaturerange", "dewpoint", "humidity", "location", "climate",
    "elevation", "seed", "transition", "snowcover", "wind", "Clouds", "bogusentry",
};

struct weather_state {
    std::string text;
    bool taken;
};

// what a weather makes of a text, as a text: its conditions, its target, the snow it lies on and the old global state
template <typename Apply_> weather_state run_text( weather_conditions const &Start, std::string_view const Text, float const Transition, Apply_ const &Apply ) {
    world_weather weather;
    weather.apply( Start, 0.f, true );
    Global.random_engine.seed( 1u );
    Global.AirTemperature = 15.f;
    Global.Overcast = 0.f;
    Global.fFogEnd = 2000.f;
    auto const taken { Apply( weather, Text, Transition ) };
    auto text { std::string { taken ? "taken " : "refused " } };
    text += describe( weather.target() ) + "now\n" + describe( weather.conditions() );
    text += "snow " + number( weather.snow().depth() ) + " air " + number( Global.AirTemperature ) + " overcast " + number( Global.Overcast ) + " fog " + number( Global.fFogEnd ) + "\n";
    return { text, taken };
}

weather_conditions make_start( std::function<std::size_t( std::size_t )> const &Pick ) {
    weather_conditions start;
    if( Pick( 3 ) == 0 ) {
        start.clouds.push_back( cloud_layer { cloud_type::stratus, 0.5f, 400.f, 800.f, 1.f } );
        start.temperature = 12.f;
        start.temperature_min = 8.f;
        start.temperature_max = 16.f;
        start.dew_point = 4.f;
        start.wind_direction = 123.f;
        start.visibility = 7000.f;
        start.seed = 5;
    }
    return start;
}

} // namespace

TEST_CASE( "weather: parse_metar reads generated reports as it did" ) {
    std::mt19937 generator { 20261219u };
    auto const pick = [ & ]( std::size_t const Bound ) { return static_cast<std::size_t>( generator() % static_cast<unsigned>( Bound ) ); };
    std::uint64_t hash { 14695981039346656037ULL };
    std::size_t taken { 0 };
    std::size_t refused { 0 };
    auto const saved { Global.WeatherSceneryModel };
    for( int round = 0; round < 6000; ++round ) {
        std::string report;
        for( auto groups = 1 + pick( 9 ); groups > 0; --groups ) {
            report += ( report.empty() ? "" : ( pick( 12 ) == 0 ? "_" : " " ) );
            report += kGroups[ pick( kGroups.size() ) ];
        }
        auto const start { make_start( pick ) };
        Global.WeatherSceneryModel = ( round % 2 ) == 1;
        auto now { start };
        auto before { start };
        auto const understood { parse_metar( report, now ) };
        auto const was { legacy::parse_metar( report, before ) };
        auto const text { std::string { understood ? "taken " : "refused " } + describe( now ) };
        CAPTURE( report );
        CHECK( understood == was );
        CHECK( text == std::string { was ? "taken " : "refused " } + describe( before ) );
        hash = fnv( text, hash );
        ( understood ? taken : refused ) += 1;
    }
    Global.WeatherSceneryModel = saved;
    CHECK( taken > 2000 );
    CHECK( refused > 200 );
    CHECK( hash == 52668170486986410ULL );
}

TEST_CASE( "weather: a text of a weather section or a report is applied as it was" ) {
    std::mt19937 generator { 20261220u };
    auto const pick = [ & ]( std::size_t const Bound ) { return static_cast<std::size_t>( generator() % static_cast<unsigned>( Bound ) ); };
    std::uint64_t hash { 14695981039346656037ULL };
    std::size_t taken { 0 };
    std::size_t refused { 0 };
    std::size_t sections { 0 };
    auto const saved { Global.WeatherSceneryModel };
    for( int round = 0; round < 3000; ++round ) {
        std::string text;
        if( pick( 5 ) == 0 ) {
            // a report alone, or a text which is none
            for( auto groups = pick( 6 ); groups > 0; --groups ) {
                text += ( text.empty() ? "" : " " ) + std::string { kGroups[ pick( kGroups.size() ) ] };
            }
        }
        else {
            text = "seed 7";
            ++sections;
            for( auto entries = 1 + pick( 7 ); entries > 0; --entries ) {
                auto const entry { std::string { kEntries[ pick( kEntries.size() ) ] } };
                text += " " + entry;
                if( entry == "metar" && pick( 3 ) > 0 ) {
                    // the quoted report is split up by the reading of the text
                    text += " \"";
                    for( auto groups = 1 + pick( 5 ); groups > 0; --groups ) { text += std::string { kGroups[ pick( kGroups.size() ) ] } + ( groups > 1 ? " " : "" ); }
                    text += "\"";
                    continue;
                }
                if( entry == "climate" ) {
                    // the weather of a climate has no seed, and the next one without it would draw its own: a draw of the engine, which is not
                    // the same on every compiler
                    for( auto words = pick( 2 ); words > 0; --words ) { text += std::string { " " } + kWords[ pick( kWords.size() ) ]; }
                    text += " seed 7";
                    continue;
                }
                if( entry == "seed" ) {
                    std::array<char const *, 3> const seeds { "7", "9", "123" };
                    text += std::string { " " } + seeds[ pick( 3 ) ];
                    continue;
                }
                for( auto words = pick( 5 ); words > 0; --words ) { text += std::string { " " } + kWords[ pick( kWords.size() ) ]; }
            }
        }
        auto const transition { pick( 3 ) == 0 ? 30.f : 0.f };
        auto const start { make_start( pick ) };
        Global.WeatherSceneryModel = ( round % 2 ) == 1;
        auto const now { run_text( start, text, transition, []( world_weather &Weather, std::string_view const Text, float const Transition ) { return Weather.apply_text( Text, Transition ); } ) };
        auto const before { run_text( start, text, transition, []( world_weather &Weather, std::string_view const Text, float const Transition ) { return legacy::apply_text( Weather, Text, Transition ); } ) };
        CAPTURE( text );
        CHECK( now.taken == before.taken );
        CHECK( now.text == before.text );
        hash = fnv( now.text, hash );
        ( now.taken ? taken : refused ) += 1;
    }
    Global.WeatherSceneryModel = saved;
    CHECK( sections > 2000 );
    CHECK( taken > 2000 );
    CHECK( refused > 100 );
    CHECK( hash == 4753276188198761917ULL );
}

// the entries which have somewhere to go only when the weather section of a scenery is read: the height of the ground
TEST_CASE( "weather: the weather section of a scenery gives the height of the ground it is counted from" ) {
    auto const ground_of = []( std::string const &Section ) {
        world_weather weather;
        cParser input { Section, cParser::buffer_TEXT };
        weather.deserialize( input );
        weather.init();
        return weather.ground();
    };
    auto const nothing { ground_of( "endweather" ) };
    CHECK( ground_of( "elevation 123.5 endweather" ) == doctest::Approx( 123.5f ) );
    CHECK( ground_of( "visibility 5000 elevation 40 transition 10 endweather" ) == doctest::Approx( 40.f ) );
    // a number which isn't one leaves the ground as it was
    CHECK( ground_of( "elevation high endweather" ) == nothing );
    CHECK( ground_of( "elevation endweather" ) == nothing );
}
