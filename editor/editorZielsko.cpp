/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorZielsko.hpp"
#include "utilities/utilities.h"
#include "editor/editorFormat.hpp"
#include "editor/editorHttp.hpp"
#include "stb/stb_image.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <cctype>
#include <charconv>
#include <system_error>
#include <functional>
#include <limits>
#include <map>
#include <set>
#include <string_view>
#include <format>

namespace zielsko
{

namespace
{

char const *const wms{"https://mapy.geoportal.gov.pl/wss/service/PZGIK/FOTO/WMS/ModeleDrzew3D"};
char const *const layer{"Modele_3D_drzew_LoD1_2023"};
std::uint32_t constexpr cache_magic{0x4b534c5a}; // ZLSK
std::uint32_t constexpr cache_version{2};

std::uint32_t read32(std::uint8_t const *P)
{
	return static_cast<std::uint32_t>(P[0]) | (static_cast<std::uint32_t>(P[1]) << 8) | (static_cast<std::uint32_t>(P[2]) << 16) | (static_cast<std::uint32_t>(P[3]) << 24);
}

std::uint16_t read16(std::uint8_t const *P)
{
	return static_cast<std::uint16_t>(static_cast<std::uint32_t>(P[0]) | (static_cast<std::uint32_t>(P[1]) << 8));
}

// the most an entry of a package may hold packed and unpacked: a sheet of trees is a few megabytes, and what a server declares
// beyond this is refused, not kept in memory
std::uint64_t constexpr largest_packed{256ULL * 1024 * 1024};
std::uint64_t constexpr largest_unpacked{1024ULL * 1024 * 1024};

// an entry of a zip as it has come whole
struct zip_entry
{
	std::string name;
	std::uint16_t method{0}; // 0 stored, 8 deflated
	std::uint8_t const *data{nullptr};
	std::size_t size{0}; // packed
	std::size_t unpacked{0}; // as the header declares
};

// a zip read as it comes: each entry handed over once its bytes are all there. Only what can be read forwards and bounded: no
// zip64, no sizes kept after the data, no entry over the limits above
class zip_stream
{
  public:
	using entry_sink = std::function<void(zip_entry const &Entry)>;
	explicit zip_stream(entry_sink Sink) : m_sink(std::move(Sink)) {}

	// false once the zip can't be read on
	bool feed(std::uint8_t const *Data, std::size_t Size)
	{
		using enum step;
		if (m_finished)
			return true;
		if (m_offset > 0 && m_offset >= m_pending.size() / 2)
		{
			m_pending.erase(m_pending.begin(), m_pending.begin() + static_cast<std::ptrdiff_t>(m_offset));
			m_offset = 0;
		}
		m_pending.insert(m_pending.end(), Data, Data + Size);
		auto more{entry};
		while (more == entry)
			more = next();
		return more != broken;
	}
	std::string const &error() const { return m_error; }

  private:
	enum class step { entry, wait, broken }; // an entry passed, more bytes needed (or the end reached), the zip can't be read

	step fail(char const *Why)
	{
		m_error = Why;
		return step::broken;
	}

	// the entry at the offset, if it's all there
	step next()
	{
		auto const available{m_pending.size() - m_offset};
		if (available < 4)
			return step::wait;
		auto const *head{m_pending.data() + m_offset};
		auto const signature{read32(head)};
		if (signature == 0x02014b50 || signature == 0x06054b50 || signature == 0x06064b50)
		{
			// the central directory: all the entries passed
			m_finished = true;
			return step::wait;
		}
		if (signature != 0x04034b50)
			return fail("not a zip, or a zip of an unknown layout");
		if (available < 30)
			return step::wait;
		if ((read16(head + 6) & 0x8) != 0)
			return fail("the zip keeps the sizes after the data, it can't be read as it comes");
		std::uint64_t const packed{read32(head + 18)};
		std::uint64_t const unpacked{read32(head + 22)};
		if (packed == 0xffffffffu || unpacked == 0xffffffffu)
			return fail("a zip64 entry, which isn't read");
		if (packed > largest_packed || unpacked > largest_unpacked)
			return fail("an entry of the zip is larger than a sheet of trees can be");
		std::size_t const namelength{read16(head + 26)};
		std::size_t const extralength{read16(head + 28)};
		auto const whole{30u + namelength + extralength + static_cast<std::size_t>(packed)};
		if (available < whole)
			return step::wait;
		zip_entry entry;
		entry.name.assign(reinterpret_cast<char const *>(head + 30), namelength);
		entry.method = read16(head + 8);
		entry.data = head + 30 + namelength + extralength;
		entry.size = static_cast<std::size_t>(packed);
		entry.unpacked = static_cast<std::size_t>(unpacked);
		m_sink(entry);
		m_offset += whole;
		return step::entry;
	}

	entry_sink m_sink;
	std::vector<std::uint8_t> m_pending;
	std::size_t m_offset{0};
	bool m_finished{false};
	std::string m_error;
};

// the sheet of the name of a file of a package: 0265/0265_M-33-45-A-d-4-4-4.gml
std::string sheet_of_file(std::string const &Name)
{
	auto start{Name.find_last_of('/')};
	start = start == std::string::npos ? 0 : start + 1;
	if (auto const underscore{Name.find('_', start)}; underscore != std::string::npos)
		start = underscore + 1;
	auto const end{Name.rfind('.')};
	return Name.substr(start, end == std::string::npos || end < start ? std::string::npos : end - start);
}

} // namespace

void geographic(double const East, double const North, double &Latitude, double &Longitude)
{
	// the transverse Mercator of PUWG 1992 (GRS 80, meridian 19, scale 0.9993, 500 000 east, -5 300 000 north), inverted by the
	// series of Krueger
	constexpr double a{6378137.0};
	constexpr double f{1.0 / 298.257222101};
	constexpr double k0{0.9993};
	double const n{f / (2.0 - f)};
	double const A{a / (1.0 + n) * (1.0 + n * n / 4.0 + n * n * n * n / 64.0)};
	std::array<double, 3> const beta{n / 2.0 - 2.0 * n * n / 3.0 + 37.0 * n * n * n / 96.0, n * n / 48.0 + n * n * n / 15.0, 17.0 * n * n * n / 480.0};
	std::array<double, 3> const delta{2.0 * n - 2.0 * n * n / 3.0 - 2.0 * n * n * n, 7.0 * n * n / 3.0 - 8.0 * n * n * n / 5.0, 56.0 * n * n * n / 15.0};
	double const xi{(North + 5300000.0) / (k0 * A)};
	double const eta{(East - 500000.0) / (k0 * A)};
	double xi_{xi};
	double eta_{eta};
	for (int j = 1; j <= 3; ++j)
	{
		xi_ -= beta[j - 1] * std::sin(2.0 * j * xi) * std::cosh(2.0 * j * eta);
		eta_ -= beta[j - 1] * std::cos(2.0 * j * xi) * std::sinh(2.0 * j * eta);
	}
	double const chi{std::asin(std::sin(xi_) / std::cosh(eta_))};
	double latitude{chi};
	for (int j = 1; j <= 3; ++j)
		latitude += delta[j - 1] * std::sin(2.0 * j * chi);
	constexpr double degrees{180.0 / std::numbers::pi};
	Latitude = latitude * degrees;
	Longitude = 19.0 + std::atan2(std::sinh(eta_), std::cos(xi_)) * degrees;
}

std::string sheet_of(double const East, double const North)
{
	double latitude{0.0};
	double longitude{0.0};
	geographic(East, North, latitude, longitude);
	// the sheet of 1:1 000 000 (4 x 6 degrees), of 1:100 000 (12 x 12 in it), then halved five times: A-D, a-d, 1-4, 1-4, 1-4
	auto const row{static_cast<int>(std::floor(latitude / 4.0))};
	auto const zone{static_cast<int>(std::floor((longitude + 180.0) / 6.0)) + 1};
	std::string result{static_cast<char>('A' + row)};
	result += std::format("-{}", zone);
	double top{(row + 1) * 4.0};
	double left{(zone - 31) * 6.0};
	double height{4.0 / 12.0};
	double width{6.0 / 12.0};
	auto r{std::clamp(static_cast<int>(std::floor((top - latitude) / height)), 0, 11)};
	auto c{std::clamp(static_cast<int>(std::floor((longitude - left) / width)), 0, 11)};
	result += std::format("-{}", r * 12 + c + 1);
	top -= r * height;
	left += c * width;
	static std::array<std::string_view, 5> const names{"ABCD", "abcd", "1234", "1234", "1234"};
	for (auto const quarter : names)
	{
		height /= 2.0;
		width /= 2.0;
		r = std::clamp(static_cast<int>(std::floor((top - latitude) / height)), 0, 1);
		c = std::clamp(static_cast<int>(std::floor((longitude - left) / width)), 0, 1);
		result += '-';
		result += quarter[r * 2 + c];
		top -= r * height;
		left += c * width;
	}
	return result;
}

std::uint64_t metre_of(double const East, double const North)
{
	auto const e{static_cast<std::int64_t>(std::llround(East))};
	auto const n{static_cast<std::int64_t>(std::llround(North))};
	return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(e)) << 32) | static_cast<std::uint32_t>(n);
}

std::string county_query(double const East, double const North)
{
	// WMS 1.1.1: the box in EPSG:2180 as east, north
	auto const d{20.0};
	return format("%s?SERVICE=WMS&VERSION=1.1.1&REQUEST=GetFeatureInfo&LAYERS=%s&QUERY_LAYERS=%s&SRS=EPSG:2180&BBOX=%.0f,%.0f,%.0f,%.0f"
	              "&WIDTH=41&HEIGHT=41&X=20&Y=20&INFO_FORMAT=text/html&STYLES=",
	              wms, layer, layer, East - d, North - d, East + d, North + d);
}

bool zip_names(std::uint8_t const *Data, std::size_t const Size, std::vector<std::string> &Names, std::string &Error)
{
	zip_stream zip{[&Names](zip_entry const &Entry) { Names.push_back(Entry.name); }};
	auto const read{zip.feed(Data, Size)};
	Error = zip.error();
	return read;
}

bool teryt_valid(std::string_view const Teryt)
{
	return false == Teryt.empty() && Teryt.size() <= 8 && std::ranges::all_of(Teryt, [](unsigned char const Letter) { return std::isdigit(Letter) != 0; });
}

bool county_of_answer(std::string const &Answer, county &Out)
{
	// .../InneDane/Drzewa3D/LOD1/2023/02/0219.zip
	auto const at{Answer.find("Drzewa3D/LOD1/")};
	if (at == std::string::npos)
		return false;
	auto const start{Answer.rfind("http", at)};
	auto const end{Answer.find(".zip", at)};
	if (start == std::string::npos || end == std::string::npos)
		return false;
	Out.url = Answer.substr(start, end + 4 - start);
	auto const slash{Out.url.find_last_of('/')};
	Out.teryt = Out.url.substr(slash + 1, Out.url.size() - slash - 1 - 4);
	// the code becomes the name of a file: digits only, whatever the answer holds
	return teryt_valid(Out.teryt);
}

namespace
{

// the number at the start of Text, which is moved past it; false if there's none. Never reads past the end of Text
bool number(std::string_view &Text, double &Value)
{
	auto const start{Text.find_first_not_of(" \t\r\n")};
	if (start == std::string_view::npos)
		return false;
	auto const *first{Text.data() + start};
	auto const *last{Text.data() + Text.size()};
	// a plus sign is not taken by from_chars
	if (*first == '+' && first + 1 < last)
		++first;
	auto const [end, error]{std::from_chars(first, last, Value)};
	if (error != std::errc{} || false == std::isfinite(Value))
		return false;
	Text.remove_prefix(static_cast<std::size_t>(end - Text.data()));
	return true;
}

// what stands between the > of the first tag starting as Tag and the next <; empty if the object hasn't one
std::string_view value_of(std::string_view const Object, std::string_view const Tag)
{
	auto const at{Object.find(Tag)};
	if (at == std::string_view::npos)
		return {};
	auto const value{Object.find('>', at)};
	if (value == std::string_view::npos)
		return {};
	auto const end{Object.find('<', value)};
	if (end == std::string_view::npos)
		return {};
	return Object.substr(value + 1, end - value - 1);
}

// the middle of a ring of points given as east, north, height each (the packages give them in that order), the last as the first;
// false if it has fewer than 3 points
bool ring_middle(std::string_view Numbers, double &East, double &North)
{
	double sum_e{0.0};
	double sum_n{0.0};
	int count{0};
	double first_e{0.0};
	double first_n{0.0};
	double e{0.0};
	double n{0.0};
	double h{0.0};
	while (number(Numbers, e) && number(Numbers, n) && number(Numbers, h))
	{
		if (count == 0)
		{
			first_e = e;
			first_n = n;
		}
		else if (e == first_e && n == first_n)
			break;
		sum_e += e;
		sum_n += n;
		++count;
	}
	if (count < 3)
		return false;
	East = sum_e / count;
	North = sum_n / count;
	return true;
}

// the tree an object of the GML is the trunk of; false for a crown or an object that can't be read.
// A tree is two objects: the trunk (a prism of 10 sides, 12 faces) and the crown (128 faces) over it; the trunk tells where it
// stands by the ring of its foot, the first face. The crown is passed over
bool trunk_of(std::string_view const Object, tree &Tree)
{
	std::size_t faces{0};
	auto face{Object.find("<gml:Polygon")};
	while (face != std::string_view::npos && faces <= 20)
	{
		++faces;
		face = Object.find("<gml:Polygon", face + 12);
	}
	if (faces == 0 || faces > 20)
		return false;
	auto height_text{value_of(Object, "<veg:height")};
	double height{0.0};
	if (false == number(height_text, height) || height <= 0.0)
		return false;
	if (false == ring_middle(value_of(Object, "<gml:posList"), Tree.east, Tree.north))
		return false;
	Tree.height = static_cast<float>(height);
	return true;
}

} // namespace

std::size_t read_sheet(char const *Text, std::size_t const Size, std::unordered_set<std::uint64_t> &Seen, std::vector<tree> &Out)
{
	std::string_view const text{Text, Size};
	std::string_view const open{"<veg:SolitaryVegetationObject"};
	std::string_view const close{"</veg:SolitaryVegetationObject>"};
	std::size_t added{0};
	auto start{text.find(open)};
	while (start != std::string_view::npos)
	{
		auto const end{text.find(close, start)};
		if (end == std::string_view::npos)
			break;
		if (tree found; trunk_of(text.substr(start, end - start), found) && Seen.insert(metre_of(found.east, found.north)).second)
		{
			Out.push_back(found);
			++added;
		}
		start = text.find(open, end + close.size());
	}
	return added;
}

namespace
{

// the number as the file has it, its bytes in the order of the memory
template <typename Number>
void write_number(std::ostream &Out, Number const Value)
{
	auto const bytes{std::bit_cast<std::array<char, sizeof(Number)>>(Value)};
	Out.write(bytes.data(), bytes.size());
}

} // namespace

bool write_cache(std::filesystem::path const &Path, county_cache const &Cache)
{
	std::error_code error;
	std::filesystem::create_directories(Path.parent_path(), error);
	std::filesystem::path temporary{Path};
	temporary += ".tmp";
	{
		std::ofstream out{temporary, std::ios::binary | std::ios::trunc};
		if (false == out.good())
			return false;
		auto const put32 = [&out](std::uint32_t const Value) { write_number(out, Value); };
		put32(cache_magic);
		put32(cache_version);
		put32((Cache.complete ? 1u : 0u) | (Cache.band ? 2u : 0u));
		put32(static_cast<std::uint32_t>(Cache.sheets.size()));
		for (auto const &sheet : Cache.sheets)
		{
			auto const length{static_cast<std::uint8_t>(std::min<std::size_t>(sheet.size(), 255))};
			out.put(static_cast<char>(length));
			out.write(sheet.data(), length);
		}
		put32(static_cast<std::uint32_t>(Cache.trees.size()));
		for (auto const &t : Cache.trees)
		{
			// decimetres of the plan, centimetres of the height
			write_number(out, static_cast<std::int32_t>(std::lround(t.east * 10.0)));
			write_number(out, static_cast<std::int32_t>(std::lround(t.north * 10.0)));
			write_number(out, static_cast<std::uint16_t>(std::clamp(std::lround(t.height * 100.0), 0L, 65535L)));
		}
		if (false == out.good())
			return false;
	}
	RenameHeld(temporary, Path, error);
	if (error)
	{
		std::filesystem::remove(Path, error);
		std::filesystem::rename(temporary, Path, error);
	}
	return false == static_cast<bool>(error);
}

bool read_cache(std::filesystem::path const &Path, county_cache &Cache)
{
	Cache = {};
	std::ifstream in{Path, std::ios::binary};
	if (false == in.good())
		return false;
	auto const get32 = [&in]() {
		std::array<char, 4> bytes{};
		in.read(bytes.data(), bytes.size());
		return std::bit_cast<std::uint32_t>(bytes);
	};
	auto const magic{get32()};
	auto const version{get32()};
	if (false == in.good() || magic != cache_magic || (version != 1 && version != cache_version))
		return false;
	if (version == 1)
		// the first version: the trees near the tracks only, the sheets not known
		Cache.band = true;
	else
	{
		auto const flags{get32()};
		Cache.complete = (flags & 1u) != 0;
		Cache.band = (flags & 2u) != 0;
		auto const sheets{get32()};
		for (std::uint32_t i = 0; i < sheets; ++i)
		{
			if (false == in.good())
				break;
			auto const length{static_cast<std::size_t>(static_cast<unsigned char>(in.get()))};
			std::string sheet(length, '\0');
			in.read(sheet.data(), static_cast<std::streamsize>(length));
			Cache.sheets.insert(std::move(sheet));
		}
	}
	auto const count{get32()};
	if (false == in.good())
		return false;
	// the trees declared have to be there: nothing is allocated for a count the file can't hold
	auto const at{in.tellg()};
	in.seekg(0, std::ios::end);
	auto const left{static_cast<std::uint64_t>(in.tellg() - at)};
	in.seekg(at);
	if (static_cast<std::uint64_t>(count) * 10 > left)
		return false;
	std::vector<char> data(static_cast<std::size_t>(count) * 10);
	in.read(data.data(), static_cast<std::streamsize>(data.size()));
	if (static_cast<std::size_t>(in.gcount()) != data.size())
		return false;
	Cache.trees.reserve(count);
	for (std::uint32_t i = 0; i < count; ++i)
	{
		std::int32_t e{0};
		std::int32_t n{0};
		std::uint16_t h{0};
		std::memcpy(&e, data.data() + i * 10, 4);
		std::memcpy(&n, data.data() + i * 10 + 4, 4);
		std::memcpy(&h, data.data() + i * 10 + 8, 2);
		Cache.trees.emplace_back(e / 10.0, n / 10.0, h / 100.0f);
	}
	return true;
}

void harvest::start(std::string Folder, std::vector<probe> Probes, bool const Whole)
{
	stop();
	m_stop = false;
	m_finished = false;
	m_running = true;
	m_progress = 0.0;
	{
		std::scoped_lock lock{m_mutex};
		m_counties.clear();
		m_note = {};
	}
	m_thread = std::jthread([this, Folder = std::move(Folder), Probes = std::move(Probes), Whole]() mutable {
		run(std::move(Folder), std::move(Probes), Whole);
		m_running = false;
	});
}

void harvest::stop()
{
	m_stop = true;
	if (m_thread.joinable())
		m_thread.join();
	m_running = false;
}

std::string harvest::status() const
{
	Note note;
	{
		std::scoped_lock lock{m_mutex};
		note = m_note;
	}
	using enum Note::Stage;
	switch (note.stage)
	{
	case asking:
		return format(STR_C("Asking which counties lie under the area: %zu of %zu points, %zu counties"), note.index, note.total, note.counties);
	case readingWhole:
		return format(STR_C("County %s (%zu of %zu): %.0f of %.0f MB read, %zu sheets, %zu trees"), note.county.c_str(), note.index, note.total, note.readMb, note.sizeMb,
		              note.sheets, note.trees);
	case readingWanted:
		return format(STR_C("County %s (%zu of %zu): %.0f of up to %.0f MB read, %zu sheets passed, %zu wanted still to come"), note.county.c_str(), note.index, note.total,
		              note.readMb, note.sizeMb, note.sheets, note.trees);
	case stopped:
		return STR_C("Stopped");
	case stoppedKept:
		return STR_C("Stopped; what came is kept");
	case done:
	{
		auto text{format(STR_C("Done: %zu counties under the area, %zu read now"), note.counties, note.total)};
		// what failed is read again by the next run; the log has the reasons
		if (note.failed > 0 || note.unfinished > 0)
			text += format(STR_C(". Not all came: %zu points not asked for their county, %zu counties not read to the end; read the trees of the area again for them"),
			               note.failed, note.unfinished);
		return text;
	}
	default:
		return {};
	}
}

std::vector<county> harvest::counties() const
{
	std::scoped_lock lock{m_mutex};
	return m_counties;
}

void harvest::set_status(Note const &Now)
{
	std::scoped_lock lock{m_mutex};
	m_note = Now;
}

// what a run works on
struct harvest::job
{
	std::string folder;
	std::vector<probe> probes;
	bool whole{false};
	editor_http::client client;
	editor_http::stop_check stopped;
	std::map<std::string, county, std::less<>> found;
	std::map<std::string, std::set<std::string, std::less<>>, std::less<>> wanted;
	std::map<std::string, county_cache, std::less<>> caches;
	std::size_t failed{0}; // points not asked for their county
	std::size_t unfinished{0}; // packages not read to the end
	std::uint64_t total{0}; // bytes of the packages to be read
	std::size_t todo{0}; // packages to be read
	std::uint64_t before{0}; // bytes of the packages read so far
	std::size_t index{0}; // of the package being read
};

namespace
{

using point_key = std::pair<long long, long long>;

// the answers kept from the runs before: a line a point, east north teryt url
std::map<point_key, county> read_answers(std::string const &Path)
{
	std::map<point_key, county> answers;
	std::ifstream in{Path};
	long long east{0};
	long long north{0};
	county c;
	while (in >> east >> north >> c.teryt >> c.url)
		// a code that isn't one never becomes the name of a file
		if (c.teryt == "-" || teryt_valid(c.teryt))
			answers[{east, north}] = c;
	return answers;
}

// what the reading of a package has come to
struct package
{
	county_cache &cache;
	std::set<std::string, std::less<>> &sheets; // wanted, still to come
	bool whole;
	std::unordered_set<std::uint64_t> seen{};
	std::size_t passed{0};
	std::size_t added{0};
	bool all_come{false};
	std::size_t damaged{0}; // sheets which couldn't be unpacked: the package is read again for them

	// the trees of a sheet of the package, unless it's been read before
	void take(zip_entry const &Entry)
	{
		if (false == Entry.name.ends_with(".gml"))
			return;
		++passed;
		auto const sheet{sheet_of_file(Entry.name)};
		if (cache.sheets.contains(sheet))
			return;
		if (false == read(Entry))
		{
			++damaged;
			return;
		}
		cache.sheets.insert(sheet);
		sheets.erase(sheet);
		if (false == whole && sheets.empty())
			all_come = true;
	}

  private:
	bool read(zip_entry const &Entry)
	{
		if (Entry.method == 0)
		{
			added += read_sheet(reinterpret_cast<char const *>(Entry.data), Entry.size, seen, cache.trees);
			return true;
		}
		if (Entry.method != 8)
			return false;
		// unpacked into as much as the entry declares and no more: its sizes are within the limits of the zip reader
		std::vector<char> text(Entry.unpacked);
		auto const length{stbi_zlib_decode_noheader_buffer(text.data(), static_cast<int>(text.size()), reinterpret_cast<char const *>(Entry.data), static_cast<int>(Entry.size))};
		if (length < 0)
		{
			WriteLog("ZIELSKO: can't unpack " + Entry.name);
			return false;
		}
		added += read_sheet(text.data(), static_cast<std::size_t>(length), seen, cache.trees);
		return true;
	}
};

} // namespace

bool zip_trees(std::uint8_t const *Data, std::size_t const Size, county_cache &Cache, std::string &Error)
{
	std::set<std::string, std::less<>> wanted;
	package reading{Cache, wanted, true};
	zip_stream zip{[&reading](zip_entry const &Entry) { reading.take(Entry); }};
	auto const read{zip.feed(Data, Size)};
	Error = zip.error();
	if (read && reading.damaged > 0)
		Error = std::format("{} sheets can't be unpacked", reading.damaged);
	return read && reading.damaged == 0;
}

void harvest::run(std::string Folder, std::vector<probe> Probes, bool const Whole)
{
	job work;
	work.folder = std::move(Folder);
	work.probes = std::move(Probes);
	work.whole = Whole;
	work.stopped = [this]() { return m_stop.load(); };
	ask_counties(work);
	if (work.stopped())
	{
		set_status({.stage = Note::Stage::stopped});
		return;
	}
	measure_packages(work);
	// the packages read until all the sheets wanted have come (or to the end), each sheet passed kept
	for (auto const &[teryt, c] : work.found)
	{
		if (work.stopped())
			break;
		if (c.needed > 0)
			read_package(work, c);
	}
	m_progress = 1.0;
	if (work.stopped())
	{
		set_status({.stage = Note::Stage::stoppedKept});
		return;
	}
	m_finished = true;
	set_status({.stage = Note::Stage::done, .total = work.todo, .counties = work.found.size(), .failed = work.failed, .unfinished = work.unfinished});
}

// the county under a point asked of the WMS; false if the service gave no answer, so the point is asked again next time
bool harvest::ask_county(job &Job, probe const &Probe, county &Out)
{
	auto const where{std::format("{} {}", std::llround(Probe.east), std::llround(Probe.north))};
	std::vector<std::uint8_t> answer;
	if (std::string error; false == Job.client.get(county_query(Probe.east, Probe.north), answer, error, Job.stopped))
	{
		if (++Job.failed == 1)
			WriteLog("ZIELSKO: the county under " + where + " not asked: " + error);
		return false;
	}
	std::string const text(answer.begin(), answer.end());
	if (county_of_answer(text, Out))
		return true;
	// an error of the service isn't an answer
	if (text.empty() || text.find("ServiceException") != std::string::npos)
	{
		if (++Job.failed == 1)
			WriteLog("ZIELSKO: the service gave no answer for " + where + ": " + text.substr(0, 200));
		return false;
	}
	// no county of the models there (abroad): kept as such
	Out = county{"-", "-"};
	return true;
}

// the counties under the points, and the sheets each of them has to give. The answers are kept beside the files of the counties,
// so a point asked once isn't asked again
void harvest::ask_counties(job &Job)
{
	auto const answers_path{Job.folder + "counties.txt"};
	auto answers{read_answers(answers_path)};
	std::size_t asked{0};
	for (std::size_t i = 0; i < Job.probes.size() && false == Job.stopped(); ++i)
	{
		auto const &probe{Job.probes[i]};
		m_progress = 0.05 * static_cast<double>(i) / static_cast<double>(std::max<std::size_t>(1, Job.probes.size()));
		point_key const key{std::llround(probe.east), std::llround(probe.north)};
		county c;
		if (auto const known{answers.find(key)}; known != answers.end())
			c = known->second;
		else
		{
			set_status({.stage = Note::Stage::asking, .index = i, .total = Job.probes.size(), .counties = Job.found.size()});
			if (false == ask_county(Job, probe, c))
				continue;
			answers[key] = c;
			++asked;
		}
		if (c.teryt == "-")
			continue;
		Job.found.try_emplace(c.teryt, c);
		Job.wanted[c.teryt].insert(probe.sheet);
	}
	if (asked == 0)
		return;
	std::error_code error;
	std::filesystem::create_directories(Job.folder, error);
	std::ofstream out{answers_path, std::ios::trunc};
	for (auto const &[key, c] : answers)
		out << key.first << ' ' << key.second << ' ' << c.teryt << ' ' << c.url << '\n';
}

// the sheets read before taken away; the sizes of the packages still to be read
void harvest::measure_packages(job &Job)
{
	for (auto &[teryt, c] : Job.found)
	{
		auto &cache{Job.caches[teryt]};
		read_cache(Job.folder + teryt + ".drz", cache);
		auto &sheets{Job.wanted[teryt]};
		if (cache.complete)
			sheets.clear();
		else
			std::erase_if(sheets, [&cache](std::string const &Sheet) { return cache.sheets.contains(Sheet); });
		c.needed = sheets.size();
		if (Job.whole)
			c.needed = cache.complete ? 0 : 1;
		if (c.needed == 0)
			continue;
		// the length of the package: the transfer given up at its first bytes
		std::string error;
		Job.client.get_stream(c.url, [](std::uint8_t const *, std::size_t) { return false; }, c.size, error, Job.stopped);
		Job.total += c.size;
		++Job.todo;
	}
	{
		std::scoped_lock lock{m_mutex};
		for (auto const &[teryt, c] : Job.found)
			m_counties.push_back(c);
	}
	if (Job.failed > 0)
		WriteLog(std::format("ZIELSKO: {} of {} points not asked for their county (the network)", Job.failed, Job.probes.size()));
	WriteLog(std::format("ZIELSKO: {} counties under the area, {} to be read, up to {} MB", Job.found.size(), Job.todo, Job.total / 1048576));
}

void harvest::read_package(job &Job, county const &County)
{
	++Job.index;
	auto const &teryt{County.teryt};
	auto &cache{Job.caches[teryt]};
	package reading{cache, Job.wanted[teryt], Job.whole};
	for (auto const &t : cache.trees)
		reading.seen.insert(metre_of(t.east, t.north));
	std::uint64_t length{0};
	std::uint64_t received{0};
	zip_stream zip{[&reading](zip_entry const &Entry) { reading.take(Entry); }};
	std::string error;
	auto const ok{Job.client.get_stream(
	    County.url,
	    [this, &Job, &teryt, &reading, &zip, &received, &length](std::uint8_t const *Data, std::size_t const Size) {
		    received += Size;
		    auto const part{static_cast<double>(Job.before + received) / static_cast<double>(std::max<std::uint64_t>(1, Job.total))};
		    m_progress = 0.05 + 0.95 * std::min(1.0, part);
		    set_status({.stage = Job.whole ? Note::Stage::readingWhole : Note::Stage::readingWanted,
		                .county = teryt,
		                .index = Job.index,
		                .total = Job.todo,
		                .readMb = static_cast<double>(received) / 1048576.0,
		                .sizeMb = static_cast<double>(length) / 1048576.0,
		                .sheets = reading.passed,
		                .trees = Job.whole ? reading.cache.trees.size() : reading.sheets.size()});
		    // all the sheets wanted have come: the rest of the package isn't needed
		    return zip.feed(Data, Size) && false == reading.all_come;
	    },
	    length, error, Job.stopped)};
	Job.before += County.size;
	if (ok && reading.damaged == 0)
		cache.complete = true;
	else if (ok)
	{
		// the county isn't marked complete: the next run asks for the package again
		++Job.unfinished;
		WriteLog(std::format("ZIELSKO: county {} read to the end, but {} sheets of it can't be unpacked", teryt, reading.damaged));
	}
	else if (false == reading.all_come)
	{
		++Job.unfinished;
		WriteLog("ZIELSKO: county " + teryt + " not read to the end: " + (zip.error().empty() ? error : zip.error()));
	}
	if (cache.complete && cache.band)
		cache.band = false;
	// what's come is kept, also when stopped
	if (auto const path{Job.folder + teryt + ".drz"}; false == write_cache(path, cache))
		WriteLog("ZIELSKO: can't write " + path);
	WriteLog(std::format("ZIELSKO: county {}: {} sheets passed, {} trees added, {} MB read", teryt, reading.passed, reading.added, received / 1048576));
	std::scoped_lock lock{m_mutex};
	for (auto &entry : m_counties)
		if (entry.teryt == teryt)
			entry.needed = reading.sheets.size();
}

} // namespace zielsko
