#include "stdafx.h"
#include "doctest.h"
#include "editor/editorCrossing.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorGroundFollow.hpp"
#include "editor/editorSettings.hpp"
#include "editor/editorSwitchCurve.hpp"
#include "editor/editorSwitchDesign.hpp"
#include "editor/editorTrack.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <fstream>
#include <limits>
#include <optional>
#include <random>
#include <span>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

// what the smaller files of the editor give for a set of cases, as it was before their longest functions were split

namespace
{

namespace fs = std::filesystem;

void set_variable(char const *Name, std::optional<std::string> const &Value)
{
#ifdef _WIN32
	_putenv_s(Name, Value.value_or("").c_str());
#else
	if (Value)
		setenv(Name, Value->c_str(), 1);
	else
		unsetenv(Name);
#endif
}

// the configuration directory of the user moved to a folder of the test for as long as this lives, so the files of the user stay as
// they are
class config_folder
{
  public:
	config_folder()
	{
		for (std::size_t i = 0; i < names.size(); ++i)
		{
			if (auto const *value{std::getenv(names[i])}; value != nullptr)
				m_before[i] = value;
			set_variable(names[i], m_root.string());
		}
		fs::create_directories(file("").parent_path());
	}
	config_folder(config_folder const &) = delete;
	config_folder &operator=(config_folder const &) = delete;
	~config_folder()
	{
		for (std::size_t i = 0; i < names.size(); ++i)
			set_variable(names[i], m_before[i]);
		std::error_code error;
		fs::remove(m_folder / "eu07_editor.ini", error);
		fs::remove(m_folder / "eu07_switch_templates.txt", error);
		// the folders left empty, from the inmost one
		for (auto folder{m_folder}; folder != m_root.parent_path() && fs::remove(folder, error);)
			folder = folder.parent_path();
	}
	fs::path file(std::string const &Name) const { return m_folder / Name; }
	void write(std::string const &Name, std::string const &Text) const { std::ofstream{file(Name), std::ios::binary} << Text; }
	std::string read(std::string const &Name) const
	{
		std::ifstream stream{file(Name)};
		std::stringstream text;
		text << stream.rdbuf();
		return text.str();
	}

  private:
	static constexpr std::array names{"APPDATA", "HOME", "XDG_CONFIG_HOME"};
	fs::path m_root{fs::temp_directory_path() / ("eu07_editor_test_" + std::to_string(std::random_device{}()))}; // NOSONAR: a folder of a random name, for the settings of the test only and removed after it
#ifdef __APPLE__
	fs::path m_folder{m_root / "Library" / "Application Support" / "MaSzyna"};
#else
	fs::path m_folder{m_root / "MaSzyna"};
#endif
	std::array<std::optional<std::string>, names.size()> m_before;
};

// the numbers pass through the mathematics of the compiler, which differ in their last digits: within 0.01% (0.0001 for the small ones)
void check_values(std::vector<double> const &Values, std::span<double const> const Expected)
{
	std::ostringstream text;
	text.precision(12);
	for (auto const value : Values)
		text << value << ", ";
	INFO(text.str());
	REQUIRE(Values.size() == Expected.size());
	for (std::size_t i = 0; i < Values.size(); ++i)
	{
		CAPTURE(i);
		CHECK(Values[i] == doctest::Approx(Expected[i]).epsilon(1e-4).scale(1.0));
	}
}

void put(std::vector<double> &Values, glm::dvec3 const &Point)
{
	Values.insert(Values.end(), {Point.x, Point.y, Point.z});
}

segment_data piece(glm::dvec3 const &From, glm::dvec3 const &To)
{
	segment_data result;
	result.points = {From, (To - From) / 3.0, (From - To) / 3.0, To};
	return result;
}

// the sizes of the coordinates of the points added to the sum, one by one
void addSizes(glm::dvec3 &Sum, std::vector<glm::dvec3> const &Points)
{
	for (auto const &point : Points)
		Sum += glm::abs(point);
}

// the ground around a crossing in cells of 5 m
std::vector<crossing::ground_cell> cellsAround()
{
	std::vector<crossing::ground_cell> cells;
	for (int i = -4; i < 4; ++i)
		for (int j = -4; j < 4; ++j)
		{
			crossing::ground_cell cell;
			cell.low = {i * 5.0 + 0.3, j * 5.0 + 0.7};
			cell.size = 5.0;
			cell.heights = {0.0, 1.0, 2.0, 3.0};
			cells.push_back(cell);
		}
	return cells;
}

// the coordinates of the corners of the preview, their sizes added up
double shownBy(crossing::options const &Options)
{
	auto shown{0.0};
	for (auto const &face : crossing::preview(Options))
		for (auto const &corner : face.corners)
			shown += std::abs(corner.x) + std::abs(corner.y) + std::abs(corner.z);
	return shown;
}

char const *const every_setting{R"(movement_scheme legacy
platform_edge 1.725
signal_offset 2.5
signal_plate_look 3
nodebank_previews 0
nodebank_card 96
colours 1
first_steps 0
download_photos 0
download_terrain 0
terrain_offer 0
terrain_buried_ask 0
track_tools_all 1
turn_step 7.5
terrain_while_laying 0
catenary_follow 0
catenary_view all
nmt_shallower 0.3
terrain_brush_2 14.5;3
terrain_brush_4 20
terrain_brush_x 1;2
ortho_radius 3
ortho_height 12.5
ortho_opacity 0.4
ortho_year 2019
ortho_4k 1
ortho_drape 0
ortho_lift 0.2
ortho_in_scene 1
ortho_on 1
nmt_band 35
nmt_around 2
nmt_shape 0
nmt_follow 0
nmt_area 1
top_ballast 1
top_tracks 7
context_card 1
top_rails a1b2c3
laying_heights level
camera_speed 99
camera_fast 0.1
camera_zoomed 1
ortho_origin@my_line.scn 480000.5;560000.25
ortho_origin@other.scn 5
nmt_sheets@my_line.scn 1;-0.15;D:/sheets|of|mine
nmt_sheets@other.scn 1;2
catenary_file@my_line.scn wires|of|mine.scm
nmt_offset@my_line.scn -1.25;1
nmt_year@my_line.scn 2021_1.00_photo
nmt_offset@other.scn 4
wms_layer 1;0.5;http://wms.test/a%3Bb;one,two;A%20title%25;No%2;more
wms_layer 0;0.75;http://wms.test/c;three
wms_layer 1;0.75;;three
heights points
of_a_later_version 1
)"};

} // namespace

TEST_CASE("editor settings: every key read and written back")
{
	config_folder const folder;
	editorSettings settings;
	CHECK_FALSE(settings.load()); // no file yet
	folder.write("eu07_editor.ini", every_setting);
	REQUIRE(settings.load());
	CHECK(settings.camera().speed == doctest::Approx(10.0));
	CHECK(settings.camera().fast == doctest::Approx(1.0));
	REQUIRE(settings.wms_layers().size() == 2);
	CHECK(settings.wms_layers().front().url == "http://wms.test/a;b");
	CHECK(settings.wms_layers().front().title == "A title%");
	CHECK(settings.wms_layers().front().terms == "No%2");
	double north{0.0};
	double east{0.0};
	CHECK(std::as_const(settings).orthophoto_origin("my line.scn", north, east));
	CHECK(north == doctest::Approx(480000.5));
	CHECK(east == doctest::Approx(560000.25));
	CHECK_FALSE(std::as_const(settings).orthophoto_origin("other.scn", north, east));
	double offset{0.0};
	bool fitted{false};
	CHECK(std::as_const(settings).terrain_model_offset("my line.scn", offset, fitted));
	CHECK(offset == doctest::Approx(-1.25));
	CHECK(fitted);
	CHECK_FALSE(std::as_const(settings).terrain_model_offset("other.scn", offset, fitted));
	auto const sheets{settings.sheets("my line.scn")};
	CHECK(sheets.on);
	CHECK(sheets.folder == "D:/sheets of mine");
	CHECK(sheets.correction == doctest::Approx(-0.15));
	CHECK(settings.catenary_file("my line.scn") == "wires of mine.scm");
	CHECK(settings.context_card());
	REQUIRE(settings.save());
	auto const written{folder.read("eu07_editor.ini")};
	INFO(written);
	CHECK(written == R"(movement_scheme legacy
ortho_radius 3
ortho_height 12.5
ortho_opacity 0.4
ortho_year 2019
ortho_4k 1
ortho_drape 0
ortho_lift 0.2
ortho_in_scene 1
platform_edge 1.725
signal_offset 2.5
signal_plate_look 3
nodebank_previews 0
nodebank_card 96
colours 1
first_steps 0
model_editing 0
download_photos 0
download_terrain 0
terrain_offer 0
terrain_buried_ask 0
track_tools_all 1
turn_step 7.5
catenary_view all
nmt_shallower 0.3
terrain_brush_2 14.5;3
terrain_while_laying 0
catenary_follow 0
nmt_band 35
nmt_around 2
nmt_shape 0
nmt_follow 0
nmt_area 1
top_tracks 2
context_card 1
top_rails a1b2c3
laying_heights level
wms_layer 1;0.5;http://wms.test/a%3Bb;one,two;A%20title%25;No%252
wms_layer 0;0.75;http://wms.test/c;three;;
camera_speed 10
camera_fast 1
camera_zoomed 1
ortho_origin@my_line.scn 480000.500;560000.250
nmt_offset@my_line.scn -1.250;1
nmt_year@my_line.scn 2021_1.00_photo
nmt_sheets@my_line.scn 1;-0.150;D:/sheets|of|mine
catenary_file@my_line.scn wires|of|mine.scm
)");
	// and what was written gives the same when read
	editorSettings again;
	REQUIRE(again.load());
	REQUIRE(again.save());
	CHECK(folder.read("eu07_editor.ini") == written);
}

TEST_CASE("editor settings: whoever turned the photos off has none downloaded ahead until they choose so")
{
	config_folder const folder;
	auto const read = [&folder](char const *Text) {
		folder.write("eu07_editor.ini", Text);
		editorSettings fresh;
		REQUIRE(fresh.load());
		return fresh.downloads();
	};
	CHECK(read("camera_speed 1\n").photos);
	CHECK(read("camera_speed 1\n").terrain);
	CHECK_FALSE(read("ortho_on 0\n").photos);
	CHECK(read("ortho_on 0\n").terrain);
	CHECK(read("download_photos 1\northo_on 0\n").photos);
	CHECK_FALSE(read("ortho_on 1\ndownload_photos 0\n").photos);
	CHECK_FALSE(read("download_terrain 0\n").terrain);
}

TEST_CASE("editor settings: the step of the turn is 5 degrees unless set, from 0 to 180")
{
	config_folder const folder;
	editorSettings settings;
	CHECK(settings.turn_step() == doctest::Approx(5.0));
	auto const read = [&folder](char const *Text) {
		folder.write("eu07_editor.ini", Text);
		editorSettings fresh;
		REQUIRE(fresh.load());
		return fresh.turn_step();
	};
	CHECK(read("turn_step 22.5\n") == doctest::Approx(22.5));
	CHECK(read("turn_step 0\n") == doctest::Approx(0.0));
	CHECK(read("turn_step -15\n") == doctest::Approx(0.0));
	CHECK(read("turn_step 400\n") == doctest::Approx(180.0));
	CHECK(read("turn_step none\n") == doctest::Approx(5.0));
}

TEST_CASE("switch design: the catalogue is whole")
{
	auto const all{switch_design::catalogue()};
	std::vector values{static_cast<double>(all.size()), 0.0, 0.0, 0.0, 0.0};
	for (auto const &design : all)
	{
		CAPTURE(design.name);
		CHECK_FALSE(design.name.empty());
		CHECK_FALSE(design.type.empty());
		CHECK_FALSE(design.own);
		std::string error;
		auto const built{switch_design::build(design, error)};
		CHECK(error.empty());
		CHECK(built.paths.size() >= 2);
		values[1] += built.length;
		values[2] += built.radius;
		values[3] += built.offset;
		values[4] += built.a + built.b;
	}
	check_values(values, std::array{57.0, 1948.39077, 19265.0, 108.606894, 1850.32774});
}

TEST_CASE("switch design: tangents fitted in every way")
{
	struct sample
	{
		double radius;
		double ratio;
		double a;
		double b;
		double first;
	};
	std::vector<double> values;
	for (auto const kind : {switch_design::tangent_fit::straights, switch_design::tangent_fit::transition, switch_design::tangent_fit::two_arcs, switch_design::tangent_fit::arc_straight_arc})
		for (auto const &[radius, ratio, a, b, first] : {sample{300.0, 9.0, 0.0, 0.0, 0.0}, sample{300.0, 9.0, 17.0, 18.5, 0.0}, sample{190.0, 9.0, 12.0, 11.0, 0.0}, sample{500.0, 12.0, 21.5, 24.0, 800.0}, sample{300.0, 9.0, 15.0, 17.5, 0.0}, sample{0.0, 9.0, 15.0, 17.0, 0.0}})
		{
			switch_design::design design;
			design.type = "Rz";
			std::string error;
			auto const fits{switch_design::fit_tangents(design, radius, ratio, a, b, kind, error, first)};
			CHECK(fits == error.empty());
			values.insert(values.end(), {fits ? 1.0 : 0.0, static_cast<double>(design.parts.size()), design.entry, design.lead});
			auto length{0.0};
			auto turn{0.0};
			for (auto const &part : design.parts)
			{
				length += part.length;
				turn += part.length * ((part.radius1 > 0.0 ? 0.5 / part.radius1 : 0.0) + (part.radius2 > 0.0 ? 0.5 / part.radius2 : 0.0));
			}
			values.insert(values.end(), {length, turn});
		}
	check_values(values, std::array{
	                     1.0, 1.0, 0.0, 0.0, 33.1971664, 0.110657221, 1.0, 2.0, 0.0, 0.384458559, 35.0816249, 0.110657221, 1.0, 2.0, 0.0, 1.47682375, 21.5016958, 0.110657221,
	                     1.0, 2.0, 0.0, 0.702710604, 44.7733265, 0.0831412319, 1.0, 2.0, 0.316410328, 0.0, 32.4663284, 0.105134819, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0,
	                     0.0, 33.1971664, 0.110657221, 1.0, 2.0, 0.0, 0.366249004, 35.0997256, 0.110657221, 1.0, 3.0, 0.0, 0.0, 22.9784141, 0.110657221, 1.0, 2.0, 0.0,
	                     0.660450062, 44.8154457, 0.0831412319, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 33.1971664, 0.110657221, 1.0,
	                     2.0, 0.0, 0.0, 35.4642622, 0.110657221, 1.0, 2.0, 0.0, 0.0, 22.9765506, 0.110657221, 1.0, 2.0, 0.0, 0.0, 45.4741915, 0.0831412319, 1.0, 2.0,
	                     0.316410328, 0.0, 32.4663284, 0.105134819, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 3.0, 0.0, 0.0, 35.4641296, 0.110657221,
	                     1.0, 3.0, 0.0, 0.0, 22.9763137, 0.110657221, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
}

TEST_CASE("switch design: a switch read from the points clicked on it")
{
	std::vector<double> values;
	for (auto const &design : switch_design::catalogue())
	{
		std::string error;
		auto const built{switch_design::build(design, error)};
		if (built.paths.size() != 2 || values.size() >= 30)
			continue;
		geometry::bezier const main{built.paths[0]};
		geometry::bezier const branch{built.paths[1]};
		auto const plan = [](glm::dvec3 const &Point) { return glm::dvec2{100.0 + Point.z, 50.0 - Point.x}; };
		auto const end{branch.point(1.0)};
		std::vector clicks{plan(main.point(0.0)), plan(main.point(1.0)), plan(end), plan(end + glm::normalize(branch.first(1.0)) * 12.0)};
		for (auto const t : {0.3, 0.45, 0.6, 0.75, 0.9})
			clicks.push_back(plan(branch.point(t)));
		switch_design::design fitted;
		switch_design::clicks_fit found;
		auto const fits{switch_design::fit_clicks(fitted, clicks, switch_design::tangent_fit::straights, 0.0, found, error)};
		values.insert(values.end(), {fits ? 1.0 : 0.0, static_cast<double>(static_cast<int>(found.kind)), found.radius, static_cast<double>(fitted.parts.size()), fitted.main});
	}
	check_values(values, std::array{
	                     1.0, 0.0, 249.44648, 2.0, 27.138, 1.0, 0.0, 298.973984, 2.0, 33.23, 1.0, 0.0, 498.1327, 2.0, 41.594, 1.0, 0.0, 498.1327, 2.0, 41.594, 1.0, 0.0,
	                     757.246187, 2.0, 54.216, 1.0, 0.0, 1196.30948, 2.0, 64.818});
}

TEST_CASE("switch design: the templates of the user, the faulty lines passed over")
{
	config_folder const folder;
	CHECK(switch_design::own().empty());
	folder.write("eu07_switch_templates.txt", R"(# a comment

switch My_own type Rz rail 60E1 main 27.1 parts 2 5.5 0 0 21.6 300 300 lead 1.2 entry 0.1 tip 0.5 heel 6 throw 0.15 a 16.6 b 16.7
switch Double type Rpd rail 49E1 main 40 stagger 12 parts 1 20 200 200 parts2 1 21 190 190 lead2 1.3 entry2 0.2 tip2 0.6
switch Unknown type Rz word 5
switch Short type Rz parts 2 5.5 0
switch Many parts 65 1 1 1
switch NoNumber main x
switches Other type Rz
switch
switch Bare
)");
	auto const all{switch_design::own()};
	std::vector<double> values;
	std::string names;
	for (auto const &design : all)
	{
		names += design.name + '|' + design.type + '|' + design.rail + ';';
		CHECK(design.own);
		values.insert(values.end(), {design.main, design.stagger, design.lead, design.entry, design.lead2, design.entry2, design.tip, design.tip2, design.heel, design.bladethrow, design.a, design.b});
		for (auto const *parts : {&design.parts, &design.parts2})
			for (auto const &part : *parts)
				values.insert(values.end(), {part.length, part.radius1, part.radius2});
	}
	// one with a name alone has nothing to lay
	CHECK(names == "My own|Rz|60E1;Double|Rpd|49E1;");
	check_values(values, std::array{
	                     27.1, 0.0, 1.2, 0.1, -1.0, -1.0, 0.5, -1.0, 6.0, 0.15, 16.6, 16.7, 5.5, 0.0, 0.0, 21.6, 300.0, 300.0, 40.0, 12.0, 0.0, 0.0, 1.3, 0.2, 0.0, 0.6, 0.0,
	                     0.0, 0.0, 0.0, 20.0, 200.0, 200.0, 21.0, 190.0, 190.0});
	std::string error;
	REQUIRE(switch_design::save_own(all, error));
	CHECK(switch_design::own().size() == all.size());
}

TEST_CASE("switch curve: switches laid on curves both ways")
{
	std::vector<double> values;
	for (auto const &[line, branch, cant] : {std::array{0.0, 1.0 / 300.0, 0.0}, std::array{1.0 / 1500.0, 1.0 / 250.0, 40.0}, std::array{-1.0 / 900.0, 1.0 / 450.0, 60.0}, std::array{1.0 / 400.0, 1.0 / 170.0, 100.0}, std::array{-1.0 / 300.0, 0.0, 120.0}})
		for (auto const slope : {0.0, 0.5})
		{
			std::vector<switch_curve::track_point> way;
			std::vector<switch_curve::track_point> main;
			std::vector<switch_curve::track_point> diverging;
			for (int i = 0; i <= 200; ++i)
				way.emplace_back(i * 0.5, i * 0.5 * line, cant + slope * i * 0.5);
			for (int i = 0; i <= 54; ++i)
			{
				main.emplace_back(i * 0.5, i * 0.5 * line, cant + slope * i * 0.5);
				diverging.emplace_back(i * 0.5, i * 0.5 * branch, 0.0);
			}
			auto const report{switch_curve::check(main, diverging, way, 30.0, 57.0, 300.0, 9.0, 0.0)};
			values.insert(values.end(), {report.main_start, report.main_end, report.branch_start, report.branch_end, report.cant_start, report.cant_end, report.curved ? 1.0 : 0.0, report.transition ? 1.0 : 0.0,
			                             static_cast<double>(report.notes.size()), static_cast<double>(report.warnings.size() + report.refusals.size())});
		}
	check_values(values, std::array{
	                     0.0, 0.0, 0.00333333333, 0.00333333333, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.00333333333, 0.00333333333, 15.0, 28.5, 0.0, 0.0, 1.0, 1.0,
	                     0.000666666667, 0.000666666667, 0.004, 0.004, 40.0, 40.0, 1.0, 0.0, 0.0, 1.0, 0.000666666667, 0.000666666667, 0.004, 0.004, 55.0, 68.5, 1.0, 0.0, 1.0,
	                     2.0, 0.00111111111, 0.00111111111, -0.00222222222, -0.00222222222, 60.0, 60.0, 1.0, 0.0, 0.0, 1.0, 0.00111111111, 0.00111111111, -0.00222222222,
	                     -0.00222222222, 75.0, 88.5, 1.0, 0.0, 1.0, 2.0, 0.0025, 0.0025, 0.00588235294, 0.00588235294, 100.0, 100.0, 1.0, 0.0, 1.0, 2.0, 0.0025, 0.0025,
	                     0.00588235294, 0.00588235294, 115.0, 128.5, 1.0, 0.0, 0.0, 4.0, 0.00333333333, 0.00333333333, 0.0, 0.0, 120.0, 120.0, 1.0, 0.0, 0.0, 2.0,
	                     0.00333333333, 0.00333333333, 0.0, 0.0, 135.0, 148.5, 1.0, 0.0, 0.0, 3.0});
}

TEST_CASE("ground follow: the heights of the points, with the grades of the ends given or not")
{
	auto const nan{std::numeric_limits<double>::quiet_NaN()};
	std::vector<double> values;
	for (auto const &[low, high] : {std::pair{nan, nan}, std::pair{0.002, nan}, std::pair{nan, -0.004}, std::pair{0.01, 0.0}})
	{
		std::vector<segment_data> pieces;
		for (int i = 0; i < 4; ++i)
			pieces.push_back(piece({0.0, 10.0, i * 60.0}, {0.0, 10.0, (i + 1) * 60.0}));
		ground_follow::follow_points(pieces, {{0.5, 10.6, 35.0}, {0.0, 11.0, 60.02}, {-0.5, 9.5, 130.0}, {0.0, 9.4, 131.0}, {0.0, 10.2, 239.5}}, {10.0, low, 10.5, high});
		values.push_back(static_cast<double>(pieces.size()));
		for (auto const &entry : pieces)
			values.insert(values.end(), {entry.points[segment_data::point::end].z, entry.points[segment_data::point::end].y, entry.points[segment_data::point::control1].y, entry.points[segment_data::point::control2].y});
	}
	check_values(values, std::array{
	                     6.0, 35.0, 10.6, 0.2, -0.2, 60.0, 10.9996803, 0.133226752, -0.133226752, 120.0, 9.71434696, 0.319744205, 0.428693913, 130.0, 9.5, -0.0714489854,
	                     0.0714489854, 180.0, 9.89449541, -1.66666667, -0.168195719, 240.0, 10.5, 0.201834862, -0.201834862, 6.0, 35.0, 10.6, 0.0233333333, -0.2, 60.0,
	                     10.9996803, 0.133226752, -0.133226752, 120.0, 9.71434696, 0.319744205, 0.428693913, 130.0, 9.5, -0.0714489854, 0.0714489854, 180.0, 9.89449541,
	                     -1.66666667, -0.168195719, 240.0, 10.5, 0.201834862, -0.201834862, 6.0, 35.0, 10.6, 0.2, -0.2, 60.0, 10.9996803, 0.133226752, -0.133226752, 120.0,
	                     9.71434696, 0.319744205, 0.428693913, 130.0, 9.5, -0.0714489854, 0.0714489854, 180.0, 10.0653612, -1.66666667, -0.236968233, 240.0, 10.5, 0.284361879,
	                     0.08, 6.0, 35.0, 10.6, 0.116666667, -0.2, 60.0, 10.9996803, 0.133226752, -0.133226752, 120.0, 9.71434696, 0.319744205, 0.428693913, 130.0, 9.5,
	                     -0.0714489854, 0.0714489854, 180.0, 10.0168602, -1.66666667, -0.217446868, 240.0, 10.5, 0.260936242, 0.0});
}

TEST_CASE("track shape: the end of a switch joined to a track")
{
	std::vector<double> values;
	for (auto const kink : {0.0, 0.012})
		for (auto const &[along, aside, turn] : {std::array{60.0, -3.0, 0.0}, std::array{40.0, 4.0, 0.0}, std::array{80.0, 10.0, 0.11}, std::array{30.0, 0.0, 0.0}, std::array{20.0, 12.0, -0.2}})
		{
			editor_track::branch_end from;
			from.direction = glm::normalize(glm::dvec2{0.11, 1.0});
			from.grade = 0.002;
			editor_track::branch_end to;
			to.position = {aside, 0.2, along};
			to.direction = {std::sin(turn), std::cos(turn)};
			auto const link{editor_track::link_branch(from, 300.0, to, kink, 6.0, kink > 0.0)};
			values.insert(values.end(), {link.valid ? 1.0 : 0.0, link.trim, link.radius, link.before, link.after, link.shortfall, link.reverse ? 1.0 : 0.0, link.insert, static_cast<double>(link.pieces.size())});
			put(values, link.landing);
		}
	check_values(values, std::array{
	                     1.0, 0.0, 133.869598, 0.0, 0.0, 0.0, 1.0, 6.0, 3.0, -3.0, 0.2, 60.0, 1.0, 12.8140236, 300.0, 20.1325877, 0.0, 0.0, 0.0, 0.0, 2.0, 4.0, 0.2, 52.8140236,
	                     1.0, 0.0, 1382.83968, 0.0, 0.0, 0.0, 1.0, 0.0, 2.0, 10.0, 0.2, 80.0, 1.0, 0.0, 109.70182, 0.0, 0.0, 0.0, 1.0, 6.0, 3.0, 0.0, 0.2, 30.0, 1.0,
	                     78.7846539, 300.0, 4.84028382, 0.0, 0.0, 0.0, 0.0, 2.0, -3.65209448, 0.2, 97.2142062, 1.0, 0.0, 133.869598, 0.0, 0.0, 0.0, 1.0, 6.0, 3.0, -3.0, 0.2,
	                     60.0, 1.0, 12.8140236, 300.0, 20.1325877, 0.0, 0.0, 0.0, 0.0, 2.0, 4.0, 0.2, 52.8140236, 1.0, 0.0, 1382.83968, 0.0, 0.0, 0.0, 1.0, 0.0, 2.0, 10.0, 0.2,
	                     80.0, 1.0, 0.0, 109.70182, 0.0, 0.0, 0.0, 1.0, 6.0, 3.0, 0.0, 0.2, 30.0, 1.0, 78.7846539, 300.0, 4.84028382, 0.0, 0.0, 0.0, 0.0, 2.0, -3.65209448, 0.2,
	                     97.2142062});
}

TEST_CASE("crossing: the parts of every kind of structure")
{
	std::string names;
	std::vector<double> values;
	for (int kind = 0; kind <= static_cast<int>(crossing::kind::truss); ++kind)
		for (auto const angle : {83.0, 57.0})
		{
			crossing::site site;
			auto const a{glm::radians(angle)};
			site.track = {std::cos(a), std::sin(a)};
			site.formation = 8.0;
			site.axes = {-2.0, 2.0};
			site.ground = [site](glm::dvec2 const &Point, double &Height) {
				auto const away{std::abs(glm::dot(Point, glm::dvec2{-site.track.y, site.track.x}))};
				Height = std::max(0.0, site.formation - std::max(0.0, away - site.half_width) / site.slope);
				return true;
			};
			crossing::options options;
			options.type = static_cast<crossing::kind>(kind);
			options.spans = 2;
			options.parapet = 1 + kind % 3;
			auto const made{crossing::build(site, options)};
			names += std::format("{}:", kind);
			std::size_t points{0};
			glm::dvec3 sum{0.0};
			for (auto const &part : made.mesh.parts())
			{
				names += part.name + ' ';
				points += part.points.size();
				addSizes(sum, part.points);
			}
			values.insert(values.end(), {made.built ? 1.0 : 0.0, static_cast<double>(points), static_cast<double>(made.holes.size()), static_cast<double>(made.skirts.size())});
			put(values, sum);
			// the ground left around the holes, as triangles
			auto area{0.0};
			auto const left{crossing::ground_outside(cellsAround(), made.holes)};
			for (std::size_t i = 0; i + 2 < left.size(); i += 3)
				area += 0.5 * std::abs((left[i + 1].x - left[i].x) * (left[i + 2].z - left[i].z) - (left[i + 2].x - left[i].x) * (left[i + 1].z - left[i].z));
			values.push_back(area);
			values.push_back(shownBy(options));
		}
	CHECK(names == 
	      "0:rura dno wience "
	      "0:rura dno wience "
	      "1:dno przyczolki filary skrzydla strop czola gzymsy balustrady "
	      "1:dno przyczolki filary skrzydla strop czola gzymsy balustrady "
	      "2:dno przyczolki filary skrzydla sklepienie czola gzymsy archiwolta attyka "
	      "2:dno przyczolki filary skrzydla sklepienie czola gzymsy archiwolta attyka "
	      "3:dno przyczolki filary skrzydla strop czola gzymsy "
	      "3:dno przyczolki filary skrzydla strop czola gzymsy "
	      "4:dno przyczolki filary skrzydla strop czola oczepy plyta gzymsy balustrady lozyska stopki "
	      "4:dno przyczolki filary skrzydla strop czola oczepy plyta gzymsy balustrady lozyska stopki "
	      "5:dno przyczolki filary skrzydla dzwigary koryto lozyska ciosy balustrady "
	      "5:dno przyczolki filary skrzydla dzwigary koryto lozyska ciosy balustrady "
	      "6:dno przyczolki filary skrzydla dzwigary koryto lozyska ciosy "
	      "6:dno przyczolki filary skrzydla dzwigary koryto lozyska ciosy "
	      "7:dno przyczolki filary skrzydla kratownice koryto lozyska ciosy "
	      "7:dno przyczolki filary skrzydla kratownice koryto lozyska ciosy ");
	check_values(values, std::array{
	                     1.0, 1182.0, 2.0, 2.0, 12976.7389, 3583.15178, 3293.58631, 1503.52067, 266284.287, 1.0, 1182.0, 2.0, 2.0, 15354.1368, 3583.15178, 3294.87275,
	                     1486.96694, 266284.287, 1.0, 4428.0, 2.0, 6.0, 46620.7906, 8525.38383, 19654.7487, 1392.78161, 382283.399, 1.0, 5862.0, 2.0, 6.0, 83392.8685,
	                     10398.1802, 31491.344, 1368.7658, 382283.399, 1.0, 4896.0, 2.0, 6.0, 48820.6113, 10338.9138, 17145.7846, 1418.89301, 370186.89, 1.0, 5454.0, 2.0, 6.0,
	                     67113.564, 11252.8183, 20431.1794, 1395.70856, 370186.89, 1.0, 2922.0, 2.0, 6.0, 29442.4151, 4384.6516, 9348.17599, 1453.78323, 330854.09, 1.0, 3510.0,
	                     2.0, 6.0, 42446.5678, 5179.62221, 11324.4252, 1429.4709, 330854.09, 1.0, 7134.0, 2.0, 6.0, 56638.723, 21081.8016, 25811.7906, 1377.1019, 401542.073,
	                     1.0, 8142.0, 2.0, 6.0, 84072.2759, 22758.5285, 31891.429, 1355.17329, 401542.073, 1.0, 11904.0, 1.0, 4.0, 50146.8179, 48340.6026, 31989.3256,
	                     1293.3917, 400282.59, 1.0, 12888.0, 1.0, 4.0, 71450.9287, 51314.8177, 35461.0288, 1242.76415, 400282.59, 1.0, 6456.0, 1.0, 4.0, 45778.3921, 19157.9473,
	                     19236.4105, 1291.22649, 358724.783, 1.0, 7362.0, 1.0, 4.0, 64490.9848, 20735.7463, 22535.8492, 1238.15569, 358724.783, 1.0, 7458.0, 1.0, 4.0,
	                     51366.7928, 25900.7273, 21560.4252, 1287.19645, 370911.646, 1.0, 8172.0, 1.0, 4.0, 68187.0073, 27425.6766, 24182.2798, 1242.00583, 370911.646});
}
