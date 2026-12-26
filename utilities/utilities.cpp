/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
/*
MaSzyna EU07 - SPKS
Brakes.
Copyright (C) 2007-2014 Maciej Cierniak
*/
#include <algorithm>
#include <array>
#include <cstddef>
#include <charconv>
#include <chrono>
#include <mutex>
#include <ranges>
#include <format>
#include <string>
#include <optional>
#include <filesystem>
#include <functional>
#include <iterator>
#include <string_view>
#include <system_error>
#include <thread>
#include <unordered_map>
#include <unordered_set>

#include "utilities/utilities.h"
#include "utilities/stringhash.h"
#include "utilities/lazyrandom.h"
#include "utilities/Globals.h"
#include "utilities/parser.h"
#include "utilities/U8.h"
#include "utilities/Logs.h"



// GE#671: This shouldn't be in Globals?
bool DebugModeFlag = false;
bool FreeFlyModeFlag = false;
bool EditorModeFlag = false;
bool DebugCameraFlag = false;
bool DebugTractionFlag = false;

std::string Now()
{
#if defined(__APPLE__)
	auto t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
	std::tm tm{};
	localtime_r(&t, &tm);
	char buf[64];
	std::strftime(buf, sizeof(buf), "%c", &tm);
	return std::string(buf);
#else
	auto now = std::chrono::system_clock::now();
	auto local = std::chrono::current_zone()->to_local(now);
	return std::format("{:%c}", local);
#endif
}

std::filesystem::path xdg_base_directory(char const *Variable, char const *Home, char const *Fallback)
{
	// as the spec has it: a variable which isn't set, is empty or holds a relative path counts as not set. absolute is
	// said the way a posix system says it, so the answer is the same on every system the tests run on
	if (Variable != nullptr && Variable[0] == '/')
		return std::filesystem::path(Variable);
	if (Home != nullptr && Home[0] != '\0')
		return std::filesystem::path(Home) / Fallback;
	return {};
}

std::filesystem::path xdg_config_folder(char const *Variable, char const *Home)
{
	auto const base{xdg_base_directory(Variable, Home, ".config")};
	if (base.empty())
		return {};
	auto folder{base / "MaSzyna"};
	if (Home != nullptr && Home[0] != '\0')
	{
		auto legacy{std::filesystem::path(Home) / ".config" / "MaSzyna"};
		std::error_code error;
		if (legacy != folder && false == std::filesystem::exists(folder, error) && std::filesystem::is_directory(legacy, error))
			return legacy;
	}
	return folder;
}

std::filesystem::path user_config_path(const std::string &filename)
{
	namespace fs = std::filesystem;
#if defined(_WIN32)
	if (const char *appdata = std::getenv("APPDATA"))
		return fs::path(appdata) / "MaSzyna" / filename;
#elif defined(__APPLE__)
	if (const char *home = std::getenv("HOME"))
		return fs::path(home) / "Library" / "Application Support" / "MaSzyna" / filename;
#else
	if (auto const folder{xdg_config_folder(std::getenv("XDG_CONFIG_HOME"), std::getenv("HOME"))}; false == folder.empty())
	{
		if (auto const wanted{xdg_base_directory(std::getenv("XDG_CONFIG_HOME"), std::getenv("HOME"), ".config") / "MaSzyna"};
		    folder != wanted)
		{
			// said once, so whoever set XDG_CONFIG_HOME knows why the settings aren't there
			static std::once_flag told;
			std::call_once(told, [&folder, &wanted] { WriteLog(std::format(R"(Settings kept in "{}", the folder of the earlier releases, since "{}" doesn't exist)", folder.string(), wanted.string())); });
		}
		return folder / filename;
	}
#endif
	return {}; // env var missing → caller falls back to CWD-relative filename
}

std::filesystem::path user_cache_path(const std::string &filename)
{
	namespace fs = std::filesystem;
#if defined(_WIN32)
	if (const char *local = std::getenv("LOCALAPPDATA"))
		return fs::path(local) / "MaSzyna" / "cache" / filename;
#elif defined(__APPLE__)
	if (const char *home = std::getenv("HOME"))
		return fs::path(home) / "Library" / "Caches" / "MaSzyna" / filename;
#else
	if (auto const base{xdg_base_directory(std::getenv("XDG_CACHE_HOME"), std::getenv("HOME"), ".cache")}; false == base.empty())
		return base / "MaSzyna" / filename;
#endif
	return {};
}

// zwraca różnicę czasu
// jeśli pierwsza jest aktualna, a druga rozkładowa, to ujemna oznacza opóżnienie
// na dłuższą metę trzeba uwzględnić datę, jakby opóżnienia miały przekraczać 12h (towarowych)
double CompareTime(double t1h, double t1m, double t2h, double t2m)
{

	if (t2h < 0)
		return 0;
	else
	{
		auto t = (t2h - t1h) * 60 + t2m - t1m; // jeśli t2=00:05, a t1=23:50, to różnica wyjdzie ujemna
		if (t < -720) // jeśli różnica przekracza 12h na minus
			t = t + 1440; // to dodanie doby minut;else
		if (t > 720) // jeśli przekracza 12h na plus
			t = t - 1440; // to odjęcie doby minut
		return t;
	}
}

bool SetFlag(int &Flag, int const Value)
{

	if (Value > 0)
	{
		if (false == TestFlag(Flag, Value))
		{
			Flag |= Value;
			return true; // true, gdy było wcześniej 0 i zostało ustawione
		}
	}
	else if (Value < 0)
	{
		// Value jest ujemne, czyli zerowanie flagi
		return ClearFlag(Flag, -Value);
	}
	return false;
}

bool ClearFlag(int &Flag, int const Value)
{

	if (true == TestFlag(Flag, Value))
	{
		Flag &= ~Value;
		return true;
	}
	else
	{
		return false;
	}
}

namespace
{
thread_local std::mt19937 *t_random_engine{nullptr}; // NOSONAR: randomness of the simulation, not of anything security-relevant
thread_local lazy_random_engine *t_lazy_random_engine{nullptr}; // NOSONAR: randomness of the simulation, not of anything security-relevant

std::mt19937 &random_engine() // NOSONAR: randomness of the simulation, not of anything security-relevant
{
	if (t_lazy_random_engine != nullptr)
	{
		if (false == t_lazy_random_engine->engine.has_value())
		{
			std::seed_seq seed{t_lazy_random_engine->seed[0], t_lazy_random_engine->seed[1]};
			t_lazy_random_engine->engine.emplace(seed);
		}
		return *t_lazy_random_engine->engine;
	}
	return t_random_engine != nullptr ? *t_random_engine : Global.random_engine;
}
} // namespace

std::uint32_t own_draw_seed(std::uint64_t const Frame, std::uint32_t const Phase)
{
	// splitmix64
	auto value{(static_cast<std::uint64_t>(Global.random_seed) << 32) ^ (Frame * 8 + Phase)};
	value += 0x9e3779b97f4a7c15ULL;
	value = (value ^ (value >> 30)) * 0xbf58476d1ce4e5b9ULL;
	value = (value ^ (value >> 27)) * 0x94d049bb133111ebULL;
	return static_cast<std::uint32_t>(value ^ (value >> 31));
}

std::uint32_t own_draw_key(std::string_view const Name)
{
	// FNV-1a
	std::uint32_t key{2166136261u};
	for (auto const character : Name)
	{
		key = (key ^ static_cast<std::uint8_t>(character)) * 16777619u;
	}
	return key;
}

void set_thread_lazy_random_engine(lazy_random_engine *Engine)
{
	t_lazy_random_engine = Engine;
}

lazy_random_engine *thread_lazy_random_engine()
{
	return t_lazy_random_engine;
}

void set_thread_random_engine(std::mt19937 *Engine) // NOSONAR: randomness of the simulation, not of anything security-relevant
{
	t_random_engine = Engine;
}

std::mt19937 *thread_random_engine() // NOSONAR: randomness of the simulation, not of anything security-relevant
{
	return t_random_engine;
}

double Random(double min, double max)
{
	if (max < min) { std::swap(min, max); } // std::uniform_real_distribution requires min <= max (inverted bounds are UB)
	std::uniform_real_distribution dist(min, max);
	return dist(random_engine());
}

int RandomInt(int min, int max)
{
	if (max < min) { std::swap(min, max); } // std::uniform_int_distribution requires min <= max (inverted bounds are UB)
	std::uniform_int_distribution dist(min, max);
	return dist(Global.local_random_engine);
}

std::uint64_t true_random_seed()
{
	try
	{
		std::random_device rd;
		if (rd.entropy() > 0.0)
		{
			// NOTE: both halves have to be 64 bit wide before the shift - shifting a std::uint32_t
			// by 32 is undefined behaviour, and drops the high half of the seed
			std::uint64_t const high{rd()};
			std::uint64_t const low{rd()};
			return (high << 32) | low;
		}
	}
	catch (std::exception const &Error)
	{
		// std::random_device throws when the machine has no usable hardware entropy source;
		// the clock below stands in for it, which is worth saying out loud since it is a
		// weaker seed than the caller asked for
		WriteLog(std::format("random: no hardware entropy source ({}), seeding from the clock instead", Error.what()));
	}
	return static_cast<std::uint64_t>(std::chrono::high_resolution_clock::now().time_since_epoch().count());
}

std::uint32_t seed_of(std::string const &Text)
{
	auto const *const end{Text.data() + Text.size()};
	std::uint32_t number{};
	auto const [last, error]{std::from_chars(Text.data(), end, number)};
	if (error == std::errc{} && last == end)
	{
		return number;
	}
	if (error == std::errc{})
	{
		// digits with something after them are a word like any other, not the number in front of them: "4242abc"
		// isn't seed 4242. said in the log, since whoever wrote it most likely meant a number
		WriteLog(std::format("seed \"{}\" isn't a number, taken as a word", Text));
	}
	std::uint32_t hash{};
	for (auto const character : Text)
	{
		hash = hash * 31u + static_cast<std::uint32_t>(static_cast<unsigned char>(character));
	}
	return hash;
}

std::optional<std::uint32_t> seed_given(std::string const &Text)
{
	if (Text.empty())
	{
		return std::nullopt;
	}
	return seed_of(Text);
}

std::string generate_uuid_v4()
{
	std::uniform_int_distribution dist(0, 255);

	std::array<std::byte, 16> bytes;
	for (auto &b : bytes)
		b = static_cast<std::byte>(dist(Global.random_engine));

	// UUID v4 (RFC 4122)
	bytes[6] = bytes[6] & std::byte{0x0F} | std::byte{0x40};
	bytes[8] = bytes[8] & std::byte{0x3F} | std::byte{0x80};

	return std::format("{:02x}{:02x}{:02x}{:02x}-"
	                   "{:02x}{:02x}-"
	                   "{:02x}{:02x}-"
	                   "{:02x}{:02x}-"
	                   "{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}",
	                   std::to_integer<unsigned>(bytes[0]), std::to_integer<unsigned>(bytes[1]), std::to_integer<unsigned>(bytes[2]), std::to_integer<unsigned>(bytes[3]), std::to_integer<unsigned>(bytes[4]), std::to_integer<unsigned>(bytes[5]), std::to_integer<unsigned>(bytes[6]), std::to_integer<unsigned>(bytes[7]), std::to_integer<unsigned>(bytes[8]), std::to_integer<unsigned>(bytes[9]), std::to_integer<unsigned>(bytes[10]), std::to_integer<unsigned>(bytes[11]), std::to_integer<unsigned>(bytes[12]), std::to_integer<unsigned>(bytes[13]), std::to_integer<unsigned>(bytes[14]), std::to_integer<unsigned>(bytes[15]));
}

double LocalRandom(double a, double b)
{
	if (b < a) { std::swap(a, b); } // std::uniform_real_distribution requires a <= b (inverted bounds are UB)
	std::uniform_real_distribution dist(a, b);
	return dist(Global.local_random_engine);
}

bool FuzzyLogic(double Test, double Threshold, double Probability)
{
	if (Test > Threshold && !DebugModeFlag)
		return Random() < Probability * Threshold * 1.0 / Test /*im wiekszy Test tym wieksza szansa*/;
	else
		return false;
}

bool FuzzyLogicAI(double Test, double Threshold, double Probability)
{
	if (Test > Threshold)
		return Random() < Probability * Threshold * 1.0 / Test /*im wiekszy Test tym wieksza szansa*/;
	else
		return false;
}

std::vector<std::string> Split(std::string_view s, char delim)
{ // dzieli tekst na wektor tekstow
	std::vector<std::string> out;
	for (const auto& part : s | std::ranges::views::split(delim))
		out.emplace_back(part.begin(), part.end());
	return out;
}

std::pair<std::string, int> split_string_and_number(std::string const &Key)
{

	auto const indexstart{Key.find_first_of("-1234567890")};
	auto const indexend{Key.find_first_not_of("-1234567890", indexstart)};
	if (indexstart != std::string::npos)
	{
		return {Key.substr(0, indexstart), std::stoi(Key.substr(indexstart, indexend - indexstart))};
	}
	return {Key, 0};
}

std::string to_string(int Value, int width)
{
	std::ostringstream o;
	o << std::setw(width) << Value;
	return std::move(o).str();
};

std::string to_string(double Value, int precision)
{
	return std::format("{:.{}f}", Value, precision);
};

std::string to_string(double const Value, int const Precision, int const Width)
{
	return std::format("{:>{}.{}f}", Value, Width, Precision);
};

std::string to_hex_str(int const Value, int const Width)
{
	// iostreams print negative values in hex as their unsigned representation
	return std::format("0x{:0{}X}", static_cast<unsigned int>(Value), Width);
};

std::array const fractionlabels{U8(" "), U8("¹"), U8("²"), U8("³"), U8("⁴"), U8("⁵"), U8("⁶"), U8("⁷"), U8("⁸"), U8("⁹")};

std::string to_minutes_str(float const Minutes, bool const Leadingzero, int const Width)
{
	// counted in whole tenths, a hundredth of a minute given for the error of the float: 3.99 is 4 minutes, not 3 and ten
	// tenths. a negative time (CompareTime() of a timetable whose times go back), or not a number, is written as 0
	auto const time{Minutes > 0.f ? std::min(static_cast<double>(Minutes), 1e9) : 0.0};
	auto const tenths{static_cast<long long>(std::floor(time * 10.0 + 0.1))};
	auto const wholeminutes{tenths / 10};
	auto const width{Width - 1};
	auto minutes = std::string(width - 1, ' ') + (Leadingzero ? std::to_string(100 + wholeminutes).substr(1, 2) : std::to_string(wholeminutes));
	return minutes.substr(minutes.size() - width, width) + fractionlabels[tenths % 10];
}

int stol_def(const std::string &str, const int &DefaultValue)
{

	int result{DefaultValue};
	std::stringstream converter;
	converter << str;
	converter >> result;
	return result;
}

std::string ToLower(std::string const &text)
{

	auto lowercase{text};
	std::ranges::transform(text, std::begin(lowercase), [](unsigned char c) { return std::tolower(c); });
	return lowercase;
}

std::string ToUpper(std::string const &text)
{

	auto uppercase{text};
	std::ranges::transform(text, std::begin(uppercase), [](unsigned char c) { return std::toupper(c); });
	return uppercase;
}

namespace
{
// Ra: tymczasowe rozwiązanie kwestii zagranicznych (czeskich) napisów
// NOTE: the entry of 0xB1 (the plus-minus sign of windows-1250, left as it is) is written as its byte. written as the
// character it took two bytes in the builds which keep the texts of the sources in utf-8 (GCC, Clang, MSVC with /utf-8),
// and every entry after it was off by one
constexpr std::string_view charsetconversiontable{"E?,?\"_++?%S<STZZ?`'\"\".--??s>stzz"
                                                  " ^^L$A|S^CS<--RZo\xB1,l'uP.,as>L\"lz"
                                                  "RAAAALCCCEEEEIIDDNNOOOOxRUUUUYTB"
                                                  "raaaalccceeeeiiddnnoooo-ruuuuyt?"};

// one plain character for each of the upper half of the code page, whatever the compiler makes of the literals
static_assert(charsetconversiontable.size() == 0x80);

// the polish letters of windows-1250
constexpr std::string_view win1250_polishletters{"\xA5\xC6\xCA\xA3\xD1\xD3\x8C\x8F\xAF\xB9\xE6\xEA\xB3\xF1\xF3\x9C\x9F\xBF"};

// the plain character for a byte of windows-1250; those of ascii stay
constexpr char plain_character(char const Character)
{
	auto const byte{static_cast<unsigned char>(Character)};
	return byte < 0x80 ? Character : charsetconversiontable[byte - 0x80];
}
} // namespace

// replaces polish letters with basic ascii
void win1250_to_ascii(std::string &Input)
{
	for (auto &input : Input)
	{
		if (win1250_polishletters.find(input) != std::string_view::npos)
			input = plain_character(input);
	}
}

namespace
{
// unicode code points of the upper half of the windows-1250 code page; 0 marks the unassigned bytes
std::array<char32_t, 128> const win1250_upperhalf{
    0x20AC, 0x0000, 0x201A, 0x0000, 0x201E, 0x2026, 0x2020, 0x2021, 0x0000, 0x2030, 0x0160, 0x2039, 0x015A, 0x0164, 0x017D, 0x0179,
    0x0000, 0x2018, 0x2019, 0x201C, 0x201D, 0x2022, 0x2013, 0x2014, 0x0000, 0x2122, 0x0161, 0x203A, 0x015B, 0x0165, 0x017E, 0x017A,
    0x00A0, 0x02C7, 0x02D8, 0x0141, 0x00A4, 0x0104, 0x00A6, 0x00A7, 0x00A8, 0x00A9, 0x015E, 0x00AB, 0x00AC, 0x00AD, 0x00AE, 0x017B,
    0x00B0, 0x00B1, 0x02DB, 0x0142, 0x00B4, 0x00B5, 0x00B6, 0x00B7, 0x00B8, 0x0105, 0x015F, 0x00BB, 0x013D, 0x02DD, 0x013E, 0x017C,
    0x0154, 0x00C1, 0x00C2, 0x0102, 0x00C4, 0x0139, 0x0106, 0x00C7, 0x010C, 0x00C9, 0x0118, 0x00CB, 0x011A, 0x00CD, 0x00CE, 0x010E,
    0x0110, 0x0143, 0x0147, 0x00D3, 0x00D4, 0x0150, 0x00D6, 0x00D7, 0x0158, 0x016E, 0x00DA, 0x0170, 0x00DC, 0x00DD, 0x0162, 0x00DF,
    0x0155, 0x00E1, 0x00E2, 0x0103, 0x00E4, 0x013A, 0x0107, 0x00E7, 0x010D, 0x00E9, 0x0119, 0x00EB, 0x011B, 0x00ED, 0x00EE, 0x010F,
    0x0111, 0x0144, 0x0148, 0x00F3, 0x00F4, 0x0151, 0x00F6, 0x00F7, 0x0159, 0x016F, 0x00FA, 0x0171, 0x00FC, 0x00FD, 0x0163, 0x02D9};

// returns number of bytes of the utf-8 sequence started by provided byte, or 0 if it can't start one
std::size_t utf8_sequence_length(std::byte const Lead)
{
	if ((Lead & std::byte{0x80}) == std::byte{0x00})
	{
		return 1;
	}
	if ((Lead & std::byte{0xE0}) == std::byte{0xC0})
	{
		return 2;
	}
	if ((Lead & std::byte{0xF0}) == std::byte{0xE0})
	{
		return 3;
	}
	if ((Lead & std::byte{0xF8}) == std::byte{0xF0})
	{
		return 4;
	}
	return 0; // a continuation byte, or a lead of a sequence utf-8 doesn't allow
}
} // namespace

bool utf8_to_utf32(std::string const &Text, std::u32string &Output)
{
	// lowest code point which needs given number of bytes; shorter values are overlong forms
	static std::array<char32_t, 5> const minimum{0, 0, 0x80, 0x800, 0x10000};

	Output.clear();
	auto const size{Text.size()};
	for (std::size_t idx = 0; idx < size;)
	{
		auto const lead{static_cast<std::byte>(Text[idx])};
		auto const length{utf8_sequence_length(lead)};
		if (length == 0 || idx + length > size)
		{
			return false;
		}
		auto codepoint{std::to_integer<char32_t>(lead & (std::byte{0xFF} >> (length > 1 ? length + 1 : 1)))};
		for (std::size_t offset = 1; offset < length; ++offset)
		{
			auto const next{static_cast<std::byte>(Text[idx + offset])};
			if ((next & std::byte{0xC0}) != std::byte{0x80})
			{
				return false;
			}
			codepoint = (codepoint << 6) | std::to_integer<char32_t>(next & std::byte{0x3F});
		}
		if (codepoint < minimum[length] || codepoint > 0x10FFFF || (codepoint >= 0xD800 && codepoint <= 0xDFFF))
		{
			return false;
		}
		Output += codepoint;
		idx += length;
	}
	return true;
}

void win1250_to_utf32(std::string const &Text, std::u32string &Output)
{
	Output.clear();
	for (auto const character : Text)
	{
		auto const value{std::to_integer<std::size_t>(static_cast<std::byte>(character))};
		Output += (value < 0x80 ? static_cast<char32_t>(value) : win1250_upperhalf[value - 0x80]);
	}
}

namespace
{
void append_utf8(std::string &Output, char32_t const Codepoint)
{
	if (Codepoint < 0x80)
	{
		Output += static_cast<char>(Codepoint);
	}
	else if (Codepoint < 0x800)
	{
		Output += static_cast<char>(0xC0 | (Codepoint >> 6));
		Output += static_cast<char>(0x80 | (Codepoint & 0x3F));
	}
	else if (Codepoint < 0x10000)
	{
		Output += static_cast<char>(0xE0 | (Codepoint >> 12));
		Output += static_cast<char>(0x80 | ((Codepoint >> 6) & 0x3F));
		Output += static_cast<char>(0x80 | (Codepoint & 0x3F));
	}
	else
	{
		Output += static_cast<char>(0xF0 | (Codepoint >> 18));
		Output += static_cast<char>(0x80 | ((Codepoint >> 12) & 0x3F));
		Output += static_cast<char>(0x80 | ((Codepoint >> 6) & 0x3F));
		Output += static_cast<char>(0x80 | (Codepoint & 0x3F));
	}
}
} // namespace

std::string win1250_to_utf8(const std::string &Input)
{
	std::string output;
	output.reserve(Input.size() + 8);
	for (auto const character : Input)
	{
		auto const value{static_cast<unsigned char>(character)};
		if (value < 0x80)
		{
			output += character;
			continue;
		}
		// the bytes the code page has no character for come as 0
		auto const codepoint{win1250_upperhalf[value - 0x80]};
		append_utf8(output, codepoint != 0 ? codepoint : U'?');
	}
	return output;
}

std::string utf8_to_win1250(std::string const &Text)
{
	// the bytes of the upper half of the code page, by the character they stand for
	static std::unordered_map<char32_t, char> const charmap{[] {
		std::unordered_map<char32_t, char> map;
		for (std::size_t idx = 0; idx < win1250_upperhalf.size(); ++idx)
		{
			if (win1250_upperhalf[idx] != 0)
			{
				map.emplace(win1250_upperhalf[idx], static_cast<char>(0x80 + idx));
			}
		}
		return map;
	}()};

	std::string output;
	output.reserve(Text.size());
	std::u32string decoded;
	for (std::size_t idx = 0; idx < Text.size();)
	{
		auto const lead{static_cast<std::byte>(Text[idx])};
		if ((lead & std::byte{0x80}) == std::byte{0x00})
		{
			output += Text[idx++];
			continue;
		}
		// a malformed sequence is skipped by the length its first byte tells, as far as the text goes
		auto const length{std::min<std::size_t>(std::max<std::size_t>(utf8_sequence_length(lead), 1), Text.size() - idx)};
		auto lookup{charmap.end()};
		if (utf8_to_utf32(Text.substr(idx, length), decoded) && decoded.size() == 1)
		{
			lookup = charmap.find(decoded.front());
		}
		output += (lookup != charmap.end() ? lookup->second : '?');
		idx += length;
	}
	return output;
}

std::string data_text_to_utf8(std::string const &Text)
{
	if (std::ranges::all_of(Text, [](char const Character) { return static_cast<unsigned char>(Character) < 0x80; }))
	{
		return Text;
	}
	// a text in windows-1250 can happen to be valid utf-8 as well: two capital letters with marks in a row, as the bytes
	// D3 A3 of "WOLKA" with its marks, make a sequence of two bytes. such a pair decodes to a letter between U+0180 and
	// U+07FF (cyrillic, greek and the like), which the texts of the data files, when they are in utf-8, don't have
	if (std::u32string codepoints; utf8_to_utf32(Text, codepoints) && std::ranges::none_of(codepoints, [](char32_t const Codepoint) { return Codepoint >= 0x180 && Codepoint < 0x800; }))
	{
		return Text;
	}
	// the code page the data files are written in
	return win1250_to_utf8(Text);
}

std::string data_name_to_utf8(std::string const &Name, bool const Underscorestospaces)
{
	auto name{data_text_to_utf8(Name)};
	// in utf-8 the bytes below 0x80 are characters of their own, never a part of another one
	for (auto &character : name)
	{
		if (static_cast<unsigned char>(character) < 0x20 || (Underscorestospaces && character == '_'))
		{
			character = ' ';
		}
	}
	return name;
}

namespace
{
// number of bytes of the character of a text in utf-8 which starts at given position; 1 for a byte which starts no valid sequence
std::size_t utf8_character_size(std::string_view const Text, std::size_t const Position)
{
	auto const length{utf8_sequence_length(static_cast<std::byte>(Text[Position]))};
	if (length < 2 || Position + length > Text.size())
	{
		return 1;
	}
	for (std::size_t offset = 1; offset < length; ++offset)
	{
		if ((static_cast<std::byte>(Text[Position + offset]) & std::byte{0xC0}) != std::byte{0x80})
		{
			return 1;
		}
	}
	return length;
}
} // namespace

std::size_t utf8_length(std::string_view const Text)
{
	std::size_t length{0};
	for (std::size_t position = 0; position < Text.size(); position += utf8_character_size(Text, position))
	{
		++length;
	}
	return length;
}

std::string utf8_fit(std::string_view const Text, std::size_t const Width)
{
	std::size_t length{0};
	std::size_t position{0};
	while (position < Text.size() && length < Width)
	{
		position += utf8_character_size(Text, position);
		++length;
	}
	std::string output{Text.substr(0, position)};
	output.append(Width - length, ' ');
	return output;
}

// wycięcie liter z ogonkami
std::string Bezogonkow(std::string Input, bool const Underscorestospaces)
{
	for (auto &input : Input)
	{
		if (static_cast<unsigned char>(input) < 0x20 || (Underscorestospaces && input == '_'))
			input = ' ';
		else
			input = plain_character(input);
	}

	return Input;
}

template <> bool extract_value(bool &Variable, std::string const &Key, std::string const &Input, std::string const &Default)
{

	auto value = extract_value(Key, Input);
	if (false == value.empty())
	{
		// set the specified variable to retrieved value
		Variable = ToLower(value) == "yes";
		return true; // located the variable
	}
	else
	{
		// set the variable to provided default value
		if (false == Default.empty())
		{
			Variable = ToLower(Default) == "yes";
		}
		return false; // couldn't locate the variable in provided input
	}
}

namespace load_cache {
namespace {
// what the load read and looked for so far
struct cache
{
	std::mutex lock;
	// read without the lock first: with the cache off (normal play) a file read or an existence check doesn't wait on it
	std::atomic<bool> active{false};
	std::unordered_map<std::string, std::shared_ptr<std::string const>, string_hash, std::equal_to<>> files;
	std::unordered_map<std::string, bool, string_hash, std::equal_to<>> existing;
#ifdef _WIN32
	// the names in a folder of the assets, in lowercase: one listing of the folder answers whether any of its files exists, where a
	// look at the disk for each name took ~0.1 ms (the sounds of a vehicle are looked for in five formats, in its folder and the
	// common one)
	std::unordered_map<std::string, std::unordered_set<std::string, string_hash, std::equal_to<>>, string_hash, std::equal_to<>> folders;
#endif
};
cache &kept()
{
	static cache instance;
	return instance;
}

// the name with its ASCII letters in lowercase and / between its folders, as Windows finds it in any case
std::string asciiLowered(std::string_view const Name)
{
	std::string lowered{Name};
	std::ranges::transform(lowered, lowered.begin(), [](char const Letter) { return (Letter >= 'A' && Letter <= 'Z') ? static_cast<char>(Letter - 'A' + 'a') : Letter; });
	std::ranges::replace(lowered, '\\', '/');
	return lowered;
}

// the folders of the assets: the cache answers whether a file exists only for a file of theirs, as nothing else writes there while a
// scenery loads. the rest (the scenery and its caches, the terrain, the profile) is looked for on the disk each time
constexpr std::array asset_folders{std::string_view{"dynamic/"}, std::string_view{"sounds/"}, std::string_view{"models/"}, std::string_view{"textures/"}};
// what a load writes into them itself, which the cache never answers for nor keeps: the models and textures of the trees of TreeGenX
// (model/TreeGenXModels.cpp, world/trees), the models of the poles of the power lines with the texts of their luminaires and their
// materials (world/powerline_pole.cpp), and with convertmodels the binary copies of the text models (.e3d, model/Model3d.cpp). the
// models of EU07M (.ng3d) and the stores of their folders (.ng3p, model/eu07m) are made by eu07 -eu07m and the editor, not by a load,
// and kept out all the same. a new writer of a load into a folder of the assets is added here (test_load_cache_listing.cpp)
constexpr std::array written_folders{std::string_view{"models/treegenx/"}, std::string_view{"models/generated/"}, std::string_view{"textures/generated/"}};
constexpr std::array written_kinds{std::string_view{".ng3d"}, std::string_view{".ng3p"}};

// whether the name (asciiLowered()) is of a file the load may write itself: in a folder of the writers, the folder itself included,
// or of a kind they write
bool written(std::string_view const Name)
{
	if (auto const inFolder{[Name](std::string_view const Folder) { return Name.starts_with(Folder) || Name == Folder.substr(0, Folder.size() - 1); }};
	    std::ranges::any_of(written_folders, inFolder) || std::ranges::any_of(written_kinds, [Name](std::string_view const Kind) { return Name.ends_with(Kind); }))
		return true;
	// TModel3d::Init() writes the binary copy of a text model where convertmodels has its first bit
	return (Global.iConvertModels & 1) != 0 && Name.ends_with(".e3d");
}

// whether the cache answers for the name (asciiLowered()): a file of the assets the load doesn't write itself
bool answered(std::string_view const Name)
{
	return std::ranges::any_of(asset_folders, [Name](std::string_view const Folder) { return Name.starts_with(Folder); }) && false == written(Name);
}

#ifdef _WIN32
// whether a name the cache answers for is one the listing of its folder answers for too: of ASCII only (Windows folds the case of
// other letters by rules of its own), without a part of a path the listing wouldn't match (.., a drive, a folder at the end)
bool listable(std::string_view const Name)
{
	if (Name.empty() || Name.back() == '/' || Name.back() == '.' || Name.back() == ' ')
		return false;
	if (std::ranges::any_of(Name, [](char const Letter) { return static_cast<unsigned char>(Letter) >= 0x80 || Letter == ':'; }))
		return false;
	return Name.find("..") == std::string_view::npos && Name.find("./") == std::string_view::npos && Name.find("//") == std::string_view::npos;
}

// the names of the folder, listed once in a load; none for a folder that isn't there. names outside of ASCII are left out, as
// nothing listable() lets through can match them
std::unordered_set<std::string, string_hash, std::equal_to<>> const &listing(std::string const &Folder)
{
	auto const [entry, fresh]{kept().folders.try_emplace(Folder)};
	if (false == fresh)
		return entry->second;
	std::error_code error;
	for (std::filesystem::directory_iterator item{std::filesystem::path{Folder}, error}, end; (false == bool(error)) && (item != end); item.increment(error))
	{
		auto const name{item->path().filename().wstring()};
		if (std::ranges::any_of(name, [](wchar_t const Letter) { return Letter >= 0x80; }))
			continue;
		std::string ascii(name.size(), '\0');
		std::ranges::transform(name, ascii.begin(), [](wchar_t const Letter) { return static_cast<char>(Letter); });
		entry->second.insert(asciiLowered(ascii));
	}
	return entry->second;
}

// whether the file is there, by the listing of its folder; nothing for a name the listing doesn't answer for. under the lock
std::optional<bool> listed(std::string const &name)
{
	if (false == listable(name))
		return std::nullopt;
	auto const slash{name.rfind('/')};
	return listing(name.substr(0, slash)).contains(std::string_view{name}.substr(slash + 1));
}
#endif
} // namespace

bool ForLoad()
{
	return Global.test.enabled || (Global.file_loadcache && false == Global.editor_session);
}

void enable(bool const Enable)
{
	auto &cached{kept()};
	std::scoped_lock guard{cached.lock};
	cached.active = Enable;
	cached.files.clear();
	cached.existing.clear();
#ifdef _WIN32
	cached.folders.clear();
#endif
}

bool enabled()
{
	return kept().active;
}

std::shared_ptr<std::string const> file(std::string const &Name)
{
	auto &cached{kept()};
	if (false == cached.active)
		return {};
	std::scoped_lock guard{cached.lock};
	if (false == cached.active)
		return {};
	auto const found{cached.files.find(Name)};
	return found != cached.files.end() ? found->second : nullptr;
}

void keep_file(std::string const &Name, std::string const &Content)
{
	auto &cached{kept()};
	if (false == cached.active || Content.size() > kept_file_size || written(asciiLowered(Name)))
		return;
	auto content{std::make_shared<std::string const>(Content)};
	std::scoped_lock guard{cached.lock};
	if (cached.active)
		cached.files.insert_or_assign(Name, std::move(content));
}

std::optional<bool> exists(std::string const &Name)
{
	auto &cached{kept()};
	if (false == cached.active)
		return std::nullopt;
	auto const name{asciiLowered(Name)};
	if (false == answered(name))
		return std::nullopt;
	std::scoped_lock guard{cached.lock};
	if (false == cached.active)
		return std::nullopt;
	if (auto const found{cached.existing.find(Name)}; found != cached.existing.end())
		return found->second;
#ifdef _WIN32
	return listed(name);
#else
	return std::nullopt;
#endif
}

void keep_exists(std::string const &Name, bool const Exists)
{
	auto &cached{kept()};
	if (false == cached.active || false == answered(asciiLowered(Name)))
		return;
	std::scoped_lock guard{cached.lock};
	if (cached.active)
		cached.existing.insert_or_assign(Name, Exists);
}
} // namespace load_cache

#ifdef __APPLE__
namespace
{
// the file systems of macOS name the files in utf-8 only. a name of the data is in 1250 and the folders above it (the game folder of
// the player) in utf-8, so each part of the path is turned into utf-8 on its own
std::string utf8Path(std::string_view const Path)
{
	std::string result;
	result.reserve(Path.size());
	std::size_t start{0};
	while (start <= Path.size())
	{
		auto const end{std::min(Path.find('/', start), Path.size())};
		result += data_text_to_utf8(std::string{Path.substr(start, end - start)});
		if (end < Path.size())
		{
			result += '/';
		}
		start = end + 1;
	}
	return result;
}
} // namespace
#endif

bool FileExists(std::string const &Filename)
{
	if (auto const known{load_cache::exists(Filename)}; known.has_value())
		return *known;
#ifdef __APPLE__
	auto const result{std::filesystem::exists(utf8Path(Filename))};
#else
	auto const result{std::filesystem::exists(Filename)};
#endif
	load_cache::keep_exists(Filename, result);
	return result;
}

#ifndef _WIN32
namespace
{

// the names in a folder by their lowercase, the time the folder was changed and the time they were read
struct cased_folder
{
	bool read{false};
	std::filesystem::file_time_type changed{};
	std::filesystem::file_time_type listed{};
	// when the time of the change was last looked at
	std::chrono::steady_clock::time_point checked{};
	std::unordered_map<std::string, std::string, string_hash, std::equal_to<>> names;
};

// a folder by the name it's given with (parts split by '/', a '/' at the end): as it's named on the disk, or missing in any case
// since the time given
struct cased_path
{
	std::string name;
	bool missing{false};
	std::chrono::steady_clock::time_point checked{};
};
// the folders read and the names of folders found so far
struct cased_names
{
	std::mutex mutex;
	std::unordered_map<std::string, cased_folder, string_hash, std::equal_to<>> folders;
	std::unordered_map<std::string, cased_path, string_hash, std::equal_to<>> paths;
};
cased_names &found_cased()
{
	static cased_names kept;
	return kept;
}
// transparent hasher, so the names can be looked up with any string type without a temporary std::string
struct cased_hash
{
	using is_transparent = void;
	std::size_t operator()(std::string_view const Text) const noexcept { return std::hash<std::string_view>{}(Text); }
};
// the files found only in another case than asked for, counted once each by the name asked for
std::unordered_set<std::string, cased_hash, std::equal_to<>> &cased_reported()
{
	static std::unordered_set<std::string, cased_hash, std::equal_to<>> reported;
	return reported;
}

// the names in the folder into Cached by their lowercase, with the time the folder was changed and the time they were read. a named
// function rather than a lambda capturing Cached, which Sonar takes for a reference to null (S2259)
void read_cased_folder(cased_folder &Cached, std::filesystem::path const &Folder, std::filesystem::file_time_type const Changed)
{
	Cached.names.clear();
	Cached.changed = Changed;
	Cached.listed = std::filesystem::file_time_type::clock::now();
	std::error_code error;
	for (std::filesystem::directory_iterator entry{Folder, error}, end; (false == bool(error)) && (entry != end); entry.increment(error))
	{
		auto const name{entry->path().filename().string()};
		Cached.names.try_emplace(ToLower(name), name);
	}
	// a listing cut short isn't kept
	Cached.read = (false == bool(error));
}

// the name in the folder matching the one given in any case, empty when there's none. the folder is read again once it was
// changed, as the editor writes files while it runs, the time of the change looked at once a second at most, which keeps a
// missing file as cheap as a single check; a name missing from a folder changed shortly before it was read is looked for again,
// the time of the change being as coarse as the clock of the file system. to be called with the mutex of found_cased() held
std::string cased_name(std::string const &Folder, std::string const &Name)
{
	std::filesystem::path const folder{Folder.empty() ? std::string{"."} : Folder};
	std::error_code error;
	auto &cached{found_cased().folders[Folder]};
	auto const now{std::chrono::steady_clock::now()};
	auto changed{cached.changed};
	if ((false == cached.read) || (now - cached.checked >= std::chrono::seconds{1}))
	{
		changed = std::filesystem::last_write_time(folder, error);
		if (error)
		{
			// a folder found before may have been renamed or removed since
			found_cased().folders.erase(Folder);
			found_cased().paths.clear();
			return {};
		}
		cached.checked = now;
	}
	auto const wanted{ToLower(Name)};
	if ((false == cached.read) || (cached.changed != changed))
		read_cased_folder(cached, folder, changed);
	auto found{cached.names.find(wanted)};
	// a folder changed in the future, as from another clock, isn't read again on every miss
	if (auto const age{cached.listed - cached.changed}; (found == cached.names.end()) && (age >= std::chrono::seconds{0}) && (age < std::chrono::seconds{2}))
	{
		read_cased_folder(cached, folder, changed);
		found = cached.names.find(wanted);
	}
	return found != cached.names.end() ? found->second : std::string{};
}

// keeps the folder by the name it's given with as Name, or as missing since the time given when Name is empty, and puts Name into
// Cased; false when it's missing
bool keep_cased_path(std::string const &Folder, std::string_view const Name, std::chrono::steady_clock::time_point const Now, std::string &Cased)
{
	auto &path{found_cased().paths[Folder]};
	path.name = Name;
	path.missing = Name.empty();
	path.checked = Now;
	Cased = Name;
	return false == Name.empty();
}

// the folder as it's named on the disk into Cased, from the one given with '/' between its parts and at its end ("" the current
// folder); false when it's missing in any case. the folders found are kept, and the missing ones for a second, so a file missing
// costs a check of its folder alone. to be called with the mutex of found_cased() held
bool cased_folder_path(std::string const &Folder, std::string &Cased)
{
	if (Folder.empty() || (Folder == "/"))
	{
		Cased = Folder;
		return true;
	}
	auto const now{std::chrono::steady_clock::now()};
	if (auto const found{found_cased().paths.find(Folder)}; found != found_cased().paths.end())
	{
		if (false == found->second.missing)
		{
			Cased = found->second.name;
			return true;
		}
		if (now - found->second.checked < std::chrono::seconds{1})
			return false;
	}
	if (std::error_code error; std::filesystem::is_directory(Folder, error))
	{
		// named as it is on the disk
		return keep_cased_path(Folder, Folder, now, Cased);
	}
	// the parent, then the last part among the names in it
	auto const last{Folder.size() - 1};
	auto const split{Folder.rfind('/', last - 1)};
	auto const parent{split == std::string::npos ? std::string{} : Folder.substr(0, split + 1)};
	auto const part{Folder.substr(parent.size(), last - parent.size())};
	std::string casedparent;
	if (false == cased_folder_path(parent, casedparent))
		return keep_cased_path(Folder, {}, now, Cased);
	auto const name{((part == ".") || (part == "..")) ? part : cased_name(casedparent, part)};
	return keep_cased_path(Folder, name.empty() ? std::string{} : casedparent + name + '/', now, Cased);
}

} // namespace
#endif

namespace
{
// ReportFilesInAnotherCase()
bool &cased_reported_here()
{
	thread_local bool report{true};
	return report;
}
} // namespace

void ReportFilesInAnotherCase(bool const Report)
{
	cased_reported_here() = Report;
}

namespace
{

// FileCased(), the file found only in another case counted, and written to the log on request, when Report
std::string file_cased(std::filesystem::path const &Filename, [[maybe_unused]] bool const Report)
{
	std::error_code error;
#ifdef _WIN32
	{
		auto const name{Filename.string()};
		if (auto const known{load_cache::exists(name)})
			return *known ? name : std::string{};
		auto const found{std::filesystem::exists(Filename, error)};
		load_cache::keep_exists(name, found);
		if (found)
			return name;
	}
#else
	if (std::filesystem::exists(Filename, error))
		return Filename.string();
#endif
#ifdef _WIN32
	// the names there are found in any case already: no folder to go through for every file missing, nor names outside of the
	// code page to throw on
	return {};
#else
	// the folder, then the file in it: the folders can be named in another case as well as the file
	auto text{Filename.string()};
	std::ranges::replace(text, '\\', '/');
	std::string folder{(false == text.empty()) && (text.front() == '/') ? "/" : ""};
	std::string file;
	for (std::size_t start{0}; start < text.size();)
	{
		auto end{text.find('/', start)};
		if (end == std::string::npos)
			end = text.size();
		if (end > start)
		{
			if (false == file.empty())
				folder += file + '/';
			file = text.substr(start, end - start);
		}
		start = end + 1;
	}
	if (file.empty())
		return {};
	std::string cased;
	auto const asked{folder + file};
	{
		std::scoped_lock const lock{found_cased().mutex};
		if (false == cased_folder_path(folder, cased))
			return {};
		auto const name{((file == ".") || (file == "..")) ? file : cased_name(cased, file)};
		if (name.empty())
			return {};
		cased += name;
	}
	if (false == std::filesystem::exists(cased, error))
		return {};
	if (Report && (cased != asked) && cased_reported_here())
	{
		// counted once it's known to be there, and written to the log outside of the lock
		bool first{false};
		{
			std::scoped_lock const lock{found_cased().mutex};
			first = cased_reported().insert(asked).second;
		}
		// the parser asks for the names in lowercase, so these are mostly the files not named in lowercase on the disk. as they load
		// fine, each is written to the log only on request (logs.filecase); their count is, at the closing (LogFilesInAnotherCase())
		if (first && Global.FileCaseLog)
			WriteLog("File \"" + asked + "\" is \"" + cased + "\" on disk, in another case", logtype::file);
	}
	return cased;
#endif
}

// FileOnDiskToWrite(), the file found only in another case counted and logged as by file_cased() when Report; the folders never are
std::string on_disk_to_write(std::string const &Filename, bool const Report)
{
	if (auto const cased{file_cased(Filename, Report)}; false == cased.empty())
		return cased;
	// a new file: its folder as it's named on the disk, or the nearest one on the way to it which is there, the rest as given
	auto const split{Filename.find_last_of("/\\")};
	if ((split == std::string::npos) || (split == 0))
		return Filename;
	return on_disk_to_write(Filename.substr(0, split), false) + '/' + Filename.substr(split + 1);
}

} // namespace

std::string FileCased(std::filesystem::path const &Filename)
{
#ifdef __APPLE__
	// a name of the data in 1250 is looked for as its utf-8 (utf8Path())
	return file_cased(std::filesystem::path{utf8Path(Filename.string())}, true);
#else
	return file_cased(Filename, true);
#endif
}

std::string FileOnDisk(std::string const &Filename)
{
	auto cased{FileCased(Filename)};
	return cased.empty() ? Filename : cased;
}

std::string FileOnDiskToWrite(std::string const &Filename)
{
#ifdef __APPLE__
	// as FileCased(): a new file named in 1250 couldn't even be made there
	return on_disk_to_write(utf8Path(Filename), true);
#else
	return on_disk_to_write(Filename, true);
#endif
}

std::string FileOnDiskQuiet(std::string const &Filename)
{
#ifdef __APPLE__
	auto cased{file_cased(std::filesystem::path{utf8Path(Filename)}, false)};
#else
	auto cased{file_cased(Filename, false)};
#endif
	return cased.empty() ? Filename : cased;
}

std::string FileOnDiskToWriteQuiet(std::string const &Filename)
{
#ifdef __APPLE__
	return on_disk_to_write(utf8Path(Filename), false);
#else
	return on_disk_to_write(Filename, false);
#endif
}

bool WriteFileWhole(std::filesystem::path const &Path, std::string_view const Content, std::ios::openmode const Mode)
{
	auto const temporary{std::filesystem::path{Path}.concat(".tmp")};
	std::error_code error;
	{
		std::ofstream file{temporary, Mode | std::ios::out | std::ios::trunc};
		file.write(Content.data(), static_cast<std::streamsize>(Content.size()));
		// closed before the check: the buffer is written out there, and a fault of it is seen
		file.close();
		if (file.fail())
		{
			std::filesystem::remove(temporary, error);
			return false;
		}
	}
	if (RenameHeld(temporary, Path, error))
		return true;
	std::error_code leftover;
	std::filesystem::remove(temporary, leftover);
	return false;
}

namespace
{

// the errors of a file held by another program, which lets it go after a moment: not a folder in the place of the file, which Windows
// refuses with the same error
bool heldError(std::error_code const &Error, std::filesystem::path const &To)
{
#ifdef _WIN32
	if (Error.category() != std::system_category() || (Error.value() != ERROR_SHARING_VIOLATION && Error.value() != ERROR_LOCK_VIOLATION && Error.value() != ERROR_ACCESS_DENIED))
		return false;
	std::error_code ignored;
	return false == std::filesystem::is_directory(To, ignored);
#else
	static_cast<void>(Error);
	static_cast<void>(To);
	return false;
#endif
}

} // namespace

bool RenameHeld(std::filesystem::path const &From, std::filesystem::path const &To, std::error_code &Error, RenameWait &Wait)
{
	constexpr std::chrono::milliseconds step{20};
	std::filesystem::rename(From, To, Error);
	while (Wait.left.count() > 0 && heldError(Error, To))
	{
		// the time slept, which on Windows is longer than asked for
		auto const start{std::chrono::steady_clock::now()};
		std::this_thread::sleep_for(std::min(step, Wait.left));
		Wait.left -= std::min(Wait.left, std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start));
		std::filesystem::rename(From, To, Error);
	}
	return false == static_cast<bool>(Error);
}

bool RenameHeld(std::filesystem::path const &From, std::filesystem::path const &To, std::error_code &Error)
{
	RenameWait wait;
	return RenameHeld(From, To, Error, wait);
}

std::size_t FilesInAnotherCase()
{
#ifdef _WIN32
	return 0;
#else
	std::scoped_lock const lock{found_cased().mutex};
	return cased_reported().size();
#endif
}

void LogFilesInAnotherCase()
{
	auto const count{FilesInAnotherCase()};
	if (count == 0)
		return;
	WriteLog(std::format("Names asked for and found on disk only in another case: {}{}", count,
	                     Global.FileCaseLog ? ", each logged above" : " (\"logs.filecase yes\" in eu07.ini logs each)"),
	         logtype::file);
}

std::string FileStemOnDisk(std::string const &Folder, std::string const &Name, std::vector<std::string> const &Extensions)
{
	for (auto const &extension : Extensions)
	{
		auto const cased{FileCased(Folder + Name + extension)};
		if (cased.size() > Folder.size() + extension.size() && cased.starts_with(Folder) && cased.ends_with(extension))
		{
			return cased.substr(Folder.size(), cased.size() - Folder.size() - extension.size());
		}
	}
	return Name;
}

std::pair<std::string, std::string> FileExists(std::vector<std::string> const &Names, std::vector<std::string> const &Extensions)
{

	for (auto const &name : Names)
	{
		for (auto const &extension : Extensions)
		{
			// found in any case, given back as named here: the name stays the key of the banks, the file is opened by FileOnDisk()
			if (false == FileCased(name + extension).empty())
			{
				return {name, extension};
			}
		}
	}
	// nothing found
	return {{}, {}};
}

namespace
{
// how deep Path leads below the folder it starts in, Depth deep itself: nothing for a path which steps up above the folder of the
// simulator on the way
std::optional<int> path_depth(std::string_view const Path, int Depth)
{
	std::size_t start{0};
	while (start <= Path.size())
	{
		auto const end{std::min(Path.find_first_of("/\\", start), Path.size())};
		if (auto const part{Path.substr(start, end - start)}; part.find_first_not_of(". ") != std::string_view::npos)
		{
			++Depth;
		}
		// "..", and the names Windows may take for it: the dots and the spaces at the end of a name are dropped there. a name of
		// one dot (".", ". ") or none is the folder itself
		else if (std::ranges::count(part, '.') >= 2)
		{
			--Depth;
			if (Depth < 0)
			{
				return std::nullopt;
			}
		}
		start = end + 1;
	}
	return Depth;
}

// true for a name which isn't the one of a file, but says something of the texture: its traits ("kolo:st"), or that it's made
// ("make:script?parameters"). a colon with a separator after it is the one of a drive or an address
bool names_no_file(std::string_view const Name)
{
	auto const colon{Name.find(':')};
	return colon != std::string_view::npos && data_path_safe(Name.substr(0, colon)) &&
	       (colon + 1 == Name.size() || (Name[colon + 1] != '/' && Name[colon + 1] != '\\'));
}
} // namespace

bool data_path_safe(std::string_view const Folder, std::string_view const Name)
{
	if (Name.empty() || Name.find(':') != std::string_view::npos || Name.find('\0') != std::string_view::npos)
	{
		return false;
	}
	if (Folder.empty())
	{
		// from the folder of the simulator: a leading separator is the root of the drive, or a share of the network
		return Name.front() != '/' && Name.front() != '\\' && path_depth(Name, 0).has_value();
	}
	// as deep as the folder goes, steps up included. the caller may have made it of a name of the data: in one which leads
	// outside itself nothing is looked for
	auto const depth{path_depth(Folder, 0)};
	return depth.has_value() && path_depth(Name, *depth).has_value();
}

bool data_path_safe(std::string_view const Path)
{
	return data_path_safe({}, Path);
}

bool DataPathAllowed(std::string_view const Folder, std::string_view const Name)
{
	if (data_path_safe(Folder, Name))
	{
		return true;
	}
	static std::mutex reportedmutex;
	static std::unordered_set<std::string, string_hash, std::equal_to<>> reported;
	auto const path{std::string{Folder} + std::string{Name}};
	// a thread reading ahead of the load, or one whose log is muted, may write to no log at all: the path is told of again when
	// the load comes to it
	bool first{cParser::ReadingAhead() || LogMuted()};
	if (false == first)
	{
		std::scoped_lock const lock{reportedmutex};
		first = reported.emplace(path).second;
	}
	if (first)
	{
		ErrorLog("Bad file: \"" + path + "\" leads outside of the folder of the simulator, it isn't looked for", logtype::file);
	}
	return false;
}

bool DataPathAllowed(std::string_view const Path)
{
	return DataPathAllowed({}, Path);
}

std::pair<std::string, std::string> DataFileExists(std::vector<std::string> const &Names, std::vector<std::string> const &Extensions)
{
	// a name with a leading separator after the folder it's looked for in is still found there: only when no path is left, it's logged
	std::vector<std::string> allowed;
	allowed.reserve(Names.size());
	std::ranges::copy_if(Names, std::back_inserter(allowed), [](std::string const &Name) { return data_path_safe(Name); });
	if (allowed.empty())
	{
		if (false == Names.empty() && false == names_no_file(Names.front()))
		{
			DataPathAllowed(Names.front());
		}
		return {{}, {}};
	}
	return FileExists(allowed, Extensions);
}

// returns time of last modification for specified file
std::time_t last_modified(std::string const &Filename)
{
	std::string fn = Filename;
	struct stat filestat;
	if (::stat(fn.c_str(), &filestat) == 0)
		return filestat.st_mtime;
	else
		return 0;
}

std::tm local_tm(std::time_t Time)
{
	std::tm tm{};
#ifdef _WIN32
	localtime_s(&tm, &Time);
#else
	localtime_r(&Time, &tm);
#endif
	return tm;
}

std::tm utc_tm(std::time_t Time)
{
	std::tm tm{};
#ifdef _WIN32
	gmtime_s(&tm, &Time);
#else
	gmtime_r(&Time, &tm);
#endif
	return tm;
}

std::int64_t clock_offset(std::tm const &Local, std::tm const &Utc)
{
	auto const seconds = [](std::tm const &Time) {
		using namespace std::chrono;
		auto const date{year{Time.tm_year + 1900} / month{static_cast<unsigned>(Time.tm_mon + 1)} / day{static_cast<unsigned>(Time.tm_mday)}};
		return std::int64_t{sys_days{date}.time_since_epoch().count()} * 86400 + Time.tm_hour * 3600 + Time.tm_min * 60 + Time.tm_sec;
	};
	return seconds(Local) - seconds(Utc);
}

// potentially erases file extension from provided file name. returns: true if extension was removed, false otherwise
bool erase_extension(std::string &Filename)
{

	auto const extensionpos{Filename.rfind('.')};
	auto const folderend{Filename.find_last_of("/\\")};

	// no dot, a dot in the name of a folder (ep07.v2/skin), a dot the name starts with (.hidden) and the dots of the
	// folder above (..) aren't an extension
	if (auto const namestart{folderend == std::string::npos ? 0 : folderend + 1}; extensionpos == std::string::npos || extensionpos <= namestart || extensionpos == Filename.rfind("..") + 1)
	{
		return false;
	}
	// we can get extension for .mat or, in legacy files, some image format. just trim it and set it to material file extension
	Filename.erase(extensionpos);
	return true;
}

void erase_leading_slashes(std::string &Filename)
{
	auto pos = Filename.find_first_not_of('/');
	Filename.erase(0, pos);
}

// potentially replaces backward slashes in provided file path with unix-compatible forward slashes
void replace_slashes(std::string &Filename)
{
	std::ranges::replace(Filename, '\\', '/');
}

// returns potential path part from provided file name
std::string substr_path(std::string const &Filename)
{
	// String::substr returns new string so substr_path has to return std::string
	 if (auto pos = Filename.rfind('/'); pos != std::string::npos)
        return Filename.substr(0, pos + 1);
    return {};
}

// returns length of common prefix between two provided strings
std::ptrdiff_t len_common_prefix(std::string_view a, std::string_view b)
{
	auto [it1, it2] = std::ranges::mismatch(a, b);
	return std::distance(a.begin(), it1);
}

// returns true if provided string contains another provided string
bool contains(std::string_view const String, std::string_view Substring)
{
	// To be replaced with string::contains in C++ 23
	return String.find(Substring) != std::string::npos;
}

bool contains(std::string_view const String, char Character)
{
	// To be replaced with string::contains in C++ 23
	return String.find(Character) != std::string::npos;
}

// helper, restores content of a 3d vector from provided input stream
// GE#671: review and clean up the helper routines, there's likely some redundant ones

glm::dvec3 LoadPoint(cParser &Input)
{
	// pobranie współrzędnych punktu
	glm::dvec3 point;
	Input.getTokens(3);
	Input >> point.x >> point.y >> point.z;
	return point;
}

// extracts a group of tokens from provided data stream, returns one of them picked randomly
std::string deserialize_random_set(cParser &Input, char const *Break)
{
	auto tokens{deserialize_shuffled_set(Input, Break)};
	// an empty set shouldn't ever get here but, eh
	return tokens.empty() ? std::string{} : std::move(tokens.front());
}

// extracts a group of tokens from provided data stream, returns all of them, the one picked randomly first
std::vector<std::string> deserialize_shuffled_set(cParser &Input, char const *Break)
{

	auto token{Input.getToken<std::string>(true, Break)};
	std::ranges::replace(token, '\\', '/');
	if (token != "[")
	{
		// simple case, single token
		return {token};
	}
	// if instead of a single token we've encountered '[' this marks a beginning of a random set
	// we retrieve all entries, then put them in a random order
	std::vector<std::string> tokens;
	while ((token = deserialize_random_set(Input, Break)) != "" && token != "]")
	{
		tokens.emplace_back(token);
	}
	// scenery random set: must replay from the shared run seed, not a security concern. a thread reading ahead of the load
	// leaves the engine to the load, which draws the same sets
	if (false == tokens.empty() && false == cParser::ReadingAhead())
		std::shuffle(std::begin(tokens), std::end(tokens), Global.random_engine); // NOSONAR
	return tokens;
}

// returns hash of provided string, combined with provided seed
std::uint32_t hash_string(std::string const &String, std::uint32_t const Seed)
{
	// FNV-1a, 32 bit, with the seed mixed into the standard offset basis
	std::uint32_t hash{2166136261u ^ Seed};
	for (auto const character : String)
	{
		hash ^= static_cast<std::uint32_t>(static_cast<unsigned char>(character));
		hash *= 16777619u;
	}
	return hash;
}

// extracts a group of tokens from provided data stream, returns all of them
std::vector<std::string> deserialize_set(cParser &Input, char const *Break)
{

	std::vector<std::string> tokens;

	auto token{Input.getToken<std::string>(true, Break)};
	std::ranges::replace(token, '\\', '/');
	if (token != "[")
	{
		// simple case, single token
		if (false == token.empty())
		{
			tokens.emplace_back(token);
		}
		return tokens;
	}
	// '[' marks a beginning of a set, retrieve all entries until it's closed
	while ((token = deserialize_random_set(Input, Break)) != "" && token != "]")
	{
		tokens.emplace_back(token);
	}
	return tokens;
}
