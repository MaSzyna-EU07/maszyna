/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "stdafx.h"
#include "utilities/parser.h"

#include <chrono>
#include <cstddef>
#include <iterator>
#include <system_error>
#include <optional>

/*rozne takie duperele do operacji na stringach w paszczalu, pewnie w delfi sa lepsze*/
/*konwersja zmiennych na stringi, funkcje matematyczne, logiczne, lancuchowe, I/O etc*/

template <typename T> T sign(T x)
{
	if (x < static_cast<T>(0))
		return static_cast<T>(-1);
	if (x > static_cast<T>(0))
		return static_cast<T>(1);
	return static_cast<T>(0);
}

template <typename T> constexpr T sq(T v)
{
	return v * v;
}

// a base folder of the XDG base directory spec, of the values of its variable (XDG_CONFIG_HOME, XDG_CACHE_HOME) and
// of HOME, either of them null when not set: the variable when it holds an absolute path, else `Fallback` (.config,
// .cache) in the home folder, else an empty path. what Linux uses; apart from the environment, so tests can call it
std::filesystem::path xdg_base_directory(char const *Variable, char const *Home, char const *Fallback);
// the folder of the settings on Linux, of the values of XDG_CONFIG_HOME and HOME: MaSzyna in the base folder of the
// settings, but ~/.config/MaSzyna, where the releases which didn't read XDG_CONFIG_HOME kept them, while it exists and
// the new one doesn't, so the settings already there keep working. an empty path as xdg_base_directory
std::filesystem::path xdg_config_folder(char const *Variable, char const *Home);
// returns the per-user config path for `filename` (platform-specific dir: %APPDATA%\MaSzyna,
// ~/Library/Application Support/MaSzyna, $XDG_CONFIG_HOME/MaSzyna or ~/.config/MaSzyna),
// or an empty path if the home/appdata env var is unavailable
std::filesystem::path user_config_path(const std::string &filename);
// the per-user path for `filename` among the files kept only to be fetched again faster, which don't roam with the profile:
// %LOCALAPPDATA%\MaSzyna\cache, ~/Library/Caches/MaSzyna, $XDG_CACHE_HOME/MaSzyna or ~/.cache/MaSzyna; empty as user_config_path
std::filesystem::path user_cache_path(const std::string &filename);

// TODO: Shouldn't this be in globals?
namespace paths
{
inline constexpr const char *scenery = "scenery/";
inline constexpr const char *textures = "textures/";
inline constexpr const char *models = "models/";
inline constexpr const char *dynamic = "dynamic/";
inline constexpr const char *sounds = "sounds/";
inline constexpr const char *data = "data/";
}

#define MAKE_ID4(a, b, c, d) (((std::uint32_t)(d) << 24) | ((std::uint32_t)(c) << 16) | ((std::uint32_t)(b) << 8) | (std::uint32_t)(a))

extern bool DebugModeFlag;
extern bool FreeFlyModeFlag;
extern bool EditorModeFlag;
extern bool DebugCameraFlag;
extern bool DebugTractionFlag;

/*funkcje matematyczne*/
inline double Sign(double x)
{
	return x >= 0 ? 1.0 : -1.0;
}

inline long Round(double const f)
{
	return (long)(f + 0.5);
}

double Random(double a, double b);
// whole numbers from min to max, both included. a name of its own keeps the calls of Random() with whole-number
// bounds (the wind, the wheel flats, the truck hunting, the tachometer) on Random(double, double), which draws the
// real number in between that they expect. drawn from the local engine, as up to 26.05.1 from an engine of its own: it
// picks what one machine shows (the trivia of the loading screen), and a draw from the engine of the run's seed would
// put that engine out of step with the other machines of a network session
int RandomInt(int min, int max);
// the engine Random() draws from in the calling thread, in place of Global.random_engine, or none for that one again. the threads
// of worker_pool have engines of their own: the one of the simulation can't be shared between threads
void set_thread_random_engine(std::mt19937 *Engine); // NOSONAR: randomness of the simulation, not of anything security-relevant
// the engine set for the calling thread by set_thread_random_engine(), or none
std::mt19937 *thread_random_engine(); // NOSONAR: randomness of the simulation, not of anything security-relevant
// a test run without the assets (test.noassets) has the vehicles and the events draw from engines of their own, so that what one
// draws doesn't depend on what else the scenery has (the road vehicles). the seeds are made of the run's seed, the frame and the
// part of the frame drawn in (Phase), and of the name of the one drawing
std::uint32_t own_draw_seed(std::uint64_t Frame, std::uint32_t Phase);
std::uint32_t own_draw_key(std::string_view Name);

/// @author lxvia
/// @brief Returns a random seed from the system's entropy source, if available. Otherwise, falls back to a clock-based seed.
/// @return A random seed as 64 bit unsigned integer
std::uint64_t true_random_seed();

// The seed a word stands for. A number is taken as it is written - the whole text, so
// "4242abc" is a word, not 4242 - and 0 is a seed like any other; anything else is
// hashed the way Java's String.hashCode does it, so the same word gives the same
// world on every platform and every build - which is the whole point of telling
// somebody a seed.
std::uint32_t seed_of(std::string const &Text);
// the seed a text of the settings (randomseed) or of the command line (-seed) gives: none for
// an empty text, else seed_of() it, 0 included
std::optional<std::uint32_t> seed_given(std::string const &Text);

std::string generate_uuid_v4();
double LocalRandom(double a, double b);

inline double Random()
{
	return Random(0.0, 1.0);
}

inline double Random(double b)
{
	return Random(0.0, b);
}

inline double LocalRandom()
{
	return LocalRandom(0.0, 1.0);
}

inline double LocalRandom(double b)
{
	return LocalRandom(0.0, b);
}

inline double BorlandTime()
{
	auto const secondsSinceEpoch{std::chrono::duration_cast<std::chrono::seconds>(std::chrono::system_clock::now().time_since_epoch()).count()};
	return static_cast<double>(secondsSinceEpoch) / (24.0 * 60 * 60);
}

std::string Now();

double CompareTime(double t1h, double t1m, double t2h, double t2m);

/*funkcje logiczne*/
inline bool TestFlag(int const Flag, int const Value)
{
	return (Flag & Value) == Value;
}
inline bool TestFlagAny(int const Flag, int const Value)
{
	return (Flag & Value) != 0;
}
bool SetFlag(int &Flag, int const Value);
bool ClearFlag(int &Flag, int const Value);

bool FuzzyLogic(double Test, double Threshold, double Probability);
/*jesli Test>Threshold to losowanie*/
bool FuzzyLogicAI(double Test, double Threshold, double Probability);
/*to samo ale zawsze niezaleznie od DebugFlag*/

/*operacje na stringach*/
std::vector<std::string> Split(std::string_view s, char delim);
std::pair<std::string, int> split_string_and_number(std::string const &Key);

std::string to_string(int Value, int width);
std::string to_string(double Value, int precision);
std::string to_string(double Value, int precision, int width);
std::string to_hex_str(int const Value, int const width = 4);
std::string to_minutes_str(float const Minutes, bool const Leadingzero, int const Width);

template <std::same_as<bool> T> // Without this line this function can be used with other types implicit casted to boolean which may create hard to debug bugs.
inline std::string to_string(T Value)
{
	return Value == true ? "true" : "false";
}

template <typename Type_, glm::precision Precision_ = glm::defaultp> std::string to_string(glm::tvec3<Type_, Precision_> const &Value)
{
	return to_string(Value.x, 2) + ", " + to_string(Value.y, 2) + ", " + to_string(Value.z, 2);
}

template <typename Type_, glm::precision Precision_ = glm::defaultp> std::string to_string(glm::tvec4<Type_, Precision_> const &Value, int const Width = 2)
{
	return to_string(Value.x, Width) + ", " + to_string(Value.y, Width) + ", " + to_string(Value.z, Width) + ", " + to_string(Value.w, Width);
}

int stol_def(const std::string &str, const int &DefaultValue);

std::string ToLower(std::string const &text);
std::string ToUpper(std::string const &text);

// replaces the polish letters of windows-1250 with basic ascii, everything else stays: the letters of other languages and
// the control characters too. the names of the stations are compared by it
void win1250_to_ascii(std::string &Input);
// the same table for the whole upper half of the code page, the signs and the letters of other languages included.
// control characters become spaces and, when asked, underscores too
std::string Bezogonkow(std::string Input, bool const Underscorestospaces = false);

// windows-1250 (ansi) text as utf-8: every character of the code page, the five bytes it has none for as question marks
std::string win1250_to_utf8(const std::string &input);
// counterpart of win1250_to_utf8(): utf-8 text as windows-1250. a character the code page doesn't have, or a malformed
// sequence (skipped by the length its first byte tells), becomes a question mark
std::string utf8_to_win1250(std::string const &Text);
// decodes utf-8 encoded text into unicode code points. returns false if the text isn't valid utf-8
bool utf8_to_utf32(std::string const &Text, std::u32string &Output);
// decodes windows-1250 (ansi) encoded text into unicode code points
void win1250_to_utf32(std::string const &Text, std::u32string &Output);
// a text of the data files as utf-8, for the user interface. the files are in windows-1250, some of the newer ones in
// utf-8: a text which is valid utf-8 stays as it is, any other is read as windows-1250 and turned into utf-8 with
// win1250_to_utf8()
std::string data_text_to_utf8(std::string const &Text);
// the same for a name (of a station, a train, an event, a node, a file) shown in a line of the user interface: what
// Bezogonkow() is for, but the letters keep their marks. control characters become spaces and, when asked, underscores too
std::string data_name_to_utf8(std::string const &Name, bool Underscorestospaces = false);
// number of characters (code points) of a text in utf-8; a byte which isn't a part of a valid sequence counts as one
std::size_t utf8_length(std::string_view Text);
// a text in utf-8 cut or filled with spaces to given number of characters, for the columns of the fixed width
std::string utf8_fit(std::string_view Text, std::size_t Width);

inline std::string extract_value(std::string const &Key, std::string const &Input)
{
	// NOTE, HACK: the leading space allows to uniformly look for " variable=" substring
	std::string const input{" " + Input};
	auto const lookup{input.find(" " + Key + "=")};
	if (lookup == std::string::npos)
	{
		return {};
	}
	// a key last in the text with nothing but spaces after its equals sign has no value, as if it wasn't given
	auto const valuestart{input.find_first_not_of(' ', lookup + Key.size() + 2)};
	if (valuestart == std::string::npos)
	{
		return {};
	}
	// the value ends at the next space
	return input.substr(valuestart, input.find(' ', valuestart) - valuestart);
}

template <typename Type_> bool extract_value(Type_ &Variable, std::string const &Key, std::string const &Input, std::string const &Default)
{

	auto value = extract_value(Key, Input);
	if (false == value.empty())
	{
		// set the specified variable to retrieved value
		std::stringstream converter;
		converter << value;
		converter >> Variable;
		return true; // located the variable
	}
	else
	{
		// set the variable to provided default value
		if (false == Default.empty())
		{
			std::stringstream converter;
			converter << Default;
			converter >> Variable;
		}
		return false; // couldn't locate the variable in provided input
	}
}

template <> bool extract_value(bool &Variable, std::string const &Key, std::string const &Input, std::string const &Default);

bool FileExists(std::string const &Filename);
// what the scenery loading reads of the disk, kept until the loading ends: the files the parser reads (the templates, the .fiz and
// .mmd files of the vehicles, read again for each use) and whether the files looked for exist (the sounds of each vehicle looked
// for in its folder, then among the common ones, in five formats). opening a file took ~1 ms here. not in the editor, which writes
// the files of the scenery. what the load writes itself (the trees of TreeGenX, the power lines, the converted models) is neither
// kept nor answered for, so the load sees it as soon as it's there
namespace load_cache {
// whether a scenery load keeps what it reads: a test run's always, as it did; one in play outside the editor with file.loadcache
bool ForLoad();
// starts keeping (true) or forgets all and stops (false)
void enable(bool Enable);
bool enabled();
// the content of the file, if it was read
std::shared_ptr<std::string const> file(std::string const &Name);
// keeps a copy of the content of a file read, if it's at most kept_file_size long. most files read again (the templates, the .fiz and
// .mmd of the vehicles) stay well below it, under 0.4 MiB; the files of a map and of its terrain run to hundreds of MB, and kept to the
// end of the load they would hold the memory, while the few of them read twice are read from the disk again in the same time
void keep_file(std::string const &Name, std::string const &Content);
inline constexpr std::size_t kept_file_size{1024 * 1024};
// whether a file of the assets (dynamic/, sounds/, models/, textures/) exists, if it was looked for; on Windows answered by one
// listing of its folder, made the first time a file of it is asked for and kept as long as the rest. nothing for the other files
std::optional<bool> exists(std::string const &Name);
void keep_exists(std::string const &Name, bool Exists);
} // namespace load_cache
// the file as it's named on the disk when only the case of its name or of its folders differs, as in the sceneries made on Windows;
// empty when there's none. on Windows, finding the names in any case itself, the file given or none. a file found only in another
// case is counted, and written to the log once with logs.filecase in eu07.ini
std::string FileCased(std::filesystem::path const &Filename);
// the file to open: as it's named on the disk, the name given when there's none
std::string FileOnDisk(std::string const &Filename);
// the file to write: as it's named on the disk when it's there in any case, otherwise a new file of the name given in the folders
// as they're named on the disk, those missing in any case named as given, to be made
std::string FileOnDiskToWrite(std::string const &Filename);
// as FileOnDisk() and FileOnDiskToWrite(), with a file found in another case neither counted nor written to the log: for the
// files the editor keeps for itself (the journal of a scenery), which aren't the data the game loads
std::string FileOnDiskQuiet(std::string const &Filename);
std::string FileOnDiskToWriteQuiet(std::string const &Filename);
// the file written beside its old content and put in its place once whole: a write that fails on the way (the disk full, the game
// stopped) leaves the file as it was rather than cut short. Mode: std::ios::binary, or std::ios::out for the line ends of the system.
// false if it couldn't be written
bool WriteFileWhole(std::filesystem::path const &Path, std::string_view Content, std::ios::openmode Mode = std::ios::binary);
// the time the renames given it may wait, all together, for files held by another program: when one file stays held, those after it
// don't wait again for the whole of it
struct RenameWait {
	std::chrono::milliseconds left{1000};
};
// From renamed over To. a file held a moment by another program (a virus scanner, the search indexer) can't be renamed over on
// Windows: tried again every 20 ms while Wait has time left. any other error fails at once. Error holds the last error
bool RenameHeld(std::filesystem::path const &From, std::filesystem::path const &To, std::error_code &Error, RenameWait &Wait);
// with a wait of its own, about a second
bool RenameHeld(std::filesystem::path const &From, std::filesystem::path const &To, std::error_code &Error);
// how many names asked for so far were found on the disk only in another case; none on Windows
std::size_t FilesInAnotherCase();
// one line with that count in the log, none when it's 0
void LogFilesInAnotherCase();
// the files this thread finds in another case go unreported while set: a thread whose log is thrown away (the scenery read
// ahead of its load) would count one, and the load wouldn't report it again
void ReportFilesInAnotherCase(bool Report);
// the name (relative to the folder, without extension) as it's named on the disk with the first of the extensions it has a file with,
// found in any case; the name given when there's none
std::string FileStemOnDisk(std::string const &Folder, std::string const &Name, std::vector<std::string> const &Extensions);

// the first name with one of the extensions which has a file in any case, in the order given; given back as named here, the file
// is opened by FileOnDisk()
std::pair<std::string, std::string> FileExists(std::vector<std::string> const &Names, std::vector<std::string> const &Extensions);

// true for a path made of a name the data gives (a scenery, a vehicle, a model: a model, a texture, a sound, an include) which
// stays in the folder of the simulator: relative, with '/' or '\' between the folders, without a leading separator (the root of
// the drive, or a share of the network as \\host\share), without a colon (a drive, a stream of the file, a scheme), without a
// NUL, and with no more steps up ("..") than the folders before them: "models/../dynamic/pkp/x" is the data's, "../x" isn't.
// a path which isn't is never looked for on the disk
bool data_path_safe(std::string_view Path);
// the same for a Name the data gives looked for in a Folder the code gives ("scenery/", the folder of a file being read): the
// name may start with a separator, and step up as far as the folder goes
bool data_path_safe(std::string_view Folder, std::string_view Name);
// FileExists() for the paths made of names the data gives: a path data_path_safe() rejects is not looked for. when it rejects
// them all, the first is written to the log once, unless it's a name of a texture with its traits ("kolo:st") or of one made by a
// script ("make:..."), which the lookups of the materials are given too and which no file has
std::pair<std::string, std::string> DataFileExists(std::vector<std::string> const &Names, std::vector<std::string> const &Extensions);
// data_path_safe(), with a path it rejects written to the log once
bool DataPathAllowed(std::string_view Path);
bool DataPathAllowed(std::string_view Folder, std::string_view Name);

// returns time of last modification for specified file
std::time_t last_modified(std::string const &Filename);

// thread-safe replacements for std::localtime and std::gmtime, which hand out a pointer to shared static storage
std::tm local_tm(std::time_t Time);
std::tm utc_tm(std::time_t Time);
// how many seconds the local clock is ahead of UTC (negative west of Greenwich), from the two readings of one moment.
// the dates count too: in the hours around midnight the two clocks show different days
std::int64_t clock_offset(std::tm const &Local, std::tm const &Utc);

// potentially erases file extension from provided file name. returns: true if extension was removed, false otherwise
bool erase_extension(std::string &Filename);

// potentially erase leading slashes from provided file path
void erase_leading_slashes(std::string &Filename);

// potentially replaces backward slashes in provided file path with unix-compatible forward slashes
void replace_slashes(std::string &Filename);

// returns potential path part from provided file name
std::string substr_path(std::string const &Filename);

// returns common prefix of two provided strings
std::ptrdiff_t len_common_prefix(std::string_view a, std::string_view b);

// returns true if provided string contains another provided string
bool contains(std::string_view const String, std::string_view Substring);
bool contains(std::string_view const String, char Character);

// TODO: Ideally unique_ptr should be used instead of this (not safe) inline functions
template <typename T> inline void SafeDelete(T* &Pointer)
{
	delete Pointer;
	Pointer = nullptr;
}

template <typename T> inline void SafeDeleteArray(T *&Pointer)
{
	delete[] Pointer;
	Pointer = nullptr;
}

template <typename T> bool is_equal(T const &Left, T const &Right, T const Epsilon = T(1e-5))
{
	if (Epsilon != T(0))
		return glm::epsilonEqual(Left, Right, Epsilon);

	return Left == Right;
}

// Tolerant clamp, the old custom clamp() of the project (up to 26.05.1). Unlike
// std::clamp, this does NOT invoke undefined behaviour when the bounds are inverted
// (Lo > Hi): the lower bound is applied first and the upper one last, so inverted
// bounds give the upper bound, as the old clamp() did. Every call of the old clamp()
// whose bounds can cross (they come from the .fiz, the .mmd or the window, or are
// computed from such values) uses it, so it gives what it gave before the move to
// std::clamp. Where the code keeps the bounds in order, std::clamp gives the same.
// New code uses std::clamp.
template <typename Type_>
constexpr Type_ safe_clamp( Type_ const Value, Type_ const Lo, Type_ const Hi )
{
	return std::min( std::max( Value, Lo ), Hi );
}

// keeps the provided value in specified range 0-Range, as if the range was circular buffer
template <typename T> T clamp_circular(T Value, T const Range = T(360))
{
	if constexpr (std::is_floating_point_v<T>)
	{
		Value = std::fmod(Value, Range);
	}
	else
	{
		Value %= Range;
	}

	if (Value < T(0))
		Value += Range;
	return Value;
}

// rounds down provided value to nearest power of two
template <typename T> T clamp_power_of_two(T Value, T const Min = T(1), T const Max = T(16384))
{
	if (Value < Min)
		return Min;

	T p2 = std::bit_floor(Value);

	if (p2 > Max)
		return Max;

	return p2;
}

template <typename Type_> Type_ quantize(Type_ const Value, Type_ const Step)
{

	return static_cast<Type_>(Step * std::round(Value / Step));
}

template <typename T> T min_speed(T const Left, T const Right)
{
	constexpr T unset = T(-1);
	if (Left == unset)
		return Right;
	if (Right == unset)
		return Left;

	return std::min(Left, Right);
}

template <typename T> T smoothInterpolate(T const &First, T const &Second, double Factor)
{
	// Apply smoothing (ease-in-out quadratic)
	Factor = Factor * Factor * (3 - 2 * Factor);

	return First + (Second - First) * Factor;
}

// tests whether provided points form a degenerate triangle
template <typename VecType_> bool degenerate(VecType_ const &Vertex1, VecType_ const &Vertex2, VecType_ const &Vertex3)
{

	//  degenerate( A, B, C, minarea ) = ( ( B - A ).cross( C - A ) ).lengthSquared() < ( 4.0f * minarea * minarea );
	return glm::length2(glm::cross(Vertex2 - Vertex1, Vertex3 - Vertex1)) == 0.0;
}

// calculates bounding box for provided set of points
template <std::input_iterator Iterator_, class VecType_> void bounding_box(VecType_ &Mincorner, VecType_ &Maxcorner, Iterator_ First, Iterator_ Last)
{

	Mincorner = VecType_(std::numeric_limits<typename VecType_::value_type>::max());
	Maxcorner = VecType_(std::numeric_limits<typename VecType_::value_type>::lowest());

	std::for_each(First, Last,
	              [&](typename Iterator_::value_type &point)
	              {
		              Mincorner = glm::min(Mincorner, VecType_{point});
		              Maxcorner = glm::max(Maxcorner, VecType_{point});
	              });
}

// finds point on specified segment closest to specified point in 3d space. returns: point on segment as value in range 0-1 where 0 = start and 1 = end of the segment
template <typename VecType_> typename VecType_::value_type nearest_segment_point(VecType_ const &Segmentstart, VecType_ const &Segmentend, VecType_ const &Point)
{

	auto const v = Segmentend - Segmentstart;
	auto const w = Point - Segmentstart;

	auto const c1 = glm::dot(w, v);
	if (c1 <= 0.0)
	{
		return 0.0;
	}
	auto const c2 = glm::dot(v, v);
	if (c2 <= c1)
	{
		return 1.0;
	}
	return c1 / c2;
}

glm::dvec3 LoadPoint(class cParser &Input);

// extracts a group of tokens from provided data stream
std::string deserialize_random_set(cParser &Input, char const *Break = "\n\r\t ;");

// extracts a group of tokens from provided data stream, returns all of them, first the one deserialize_random_set() picks.
// it draws from the shared run seed the same way, so either may read a set without a change to what is drawn after it
std::vector<std::string> deserialize_shuffled_set(cParser &Input, char const *Break = "\n\r\t ;");

// extracts a group of tokens from provided data stream, returns all of them.
// a single token, not enclosed in "[]", is returned as one element sequence
std::vector<std::string> deserialize_set(cParser &Input, char const *Break = "\n\r\t ;");

// returns hash of provided string, combined with provided seed. FNV-1a, picked for having
// identical result regardless of platform and standard library, unlike std::hash
std::uint32_t hash_string(std::string const &String, std::uint32_t const Seed = 0);

// extracts a group of <key, value> pairs from provided data stream
// NOTE: expects no more than single pair per line
template <typename MapType_> void deserialize_map(MapType_ &Map, cParser &Input)
{

	while (Input.ok() && !Input.eof())
	{
		auto const key{Input.getToken<typename MapType_::key_type>(false)};
		auto const value{Input.getToken<typename MapType_::mapped_type>(false, "\n")};
		Map.emplace(key, value);
	}
}

namespace threading
{

// simple POD pairing of a data item and a mutex
// NOTE: doesn't do any locking itself, it's merely for cleaner argument arrangement and passing
template <typename Type_> struct lockable
{

	Type_ data;
	std::mutex mutex;
};

// basic wrapper simplifying use of std::condition_variable for most typical cases.
// has its own mutex and secondary variable to ignore spurious wakeups
class condition_variable
{

  public:
	// methods
	void wait()
	{
		std::unique_lock lock(m_mutex);
		m_condition.wait(lock, [this]() { return m_spurious == false; });
	}
	template <class Rep_, class Period_> void wait_for(const std::chrono::duration<Rep_, Period_> &Time)
	{
		std::unique_lock lock(m_mutex);
		m_condition.wait_for(lock, Time, [this]() { return m_spurious == false; });
	}
	void notify_one()
	{
		spurious(false);
		m_condition.notify_one();
	}
	void notify_all()
	{
		spurious(false);
		m_condition.notify_all();
	}
	void spurious(bool const Spurious)
	{
		std::scoped_lock lock(m_mutex);
		m_spurious = Spurious;
	}

  private:
	// members
	mutable std::mutex m_mutex;
	std::condition_variable m_condition;
	bool m_spurious{true};
};

} // namespace threading

//---------------------------------------------------------------------------
