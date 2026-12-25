#include "stdafx.h"
#include "doctest.h"

#include "draw.h"
#include "drawing.h"
#include "engine.h"
#include "golden_text.h"
#include "rendering/renderer.h"
#include "scene/scene.h"
#include "scene/sceneterrain.h"
#include "utilities/Globals.h"

#include <array>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#ifdef _WIN32
#include <process.h>
#else
#include <unistd.h>
#endif

// the binary terrain files (scene/sceneterrain.cpp): what is written of a text, what is read of the file for the triangles alone, what
// goes into the sections of the scene, and what becomes of the damaged ones. kept as it was before write(), read_binary_triangles()
// and load() were taken apart

namespace {

using test::number;

// the text of a file with nothing missing
std::string const plain{"node -1 0 none triangles grass 10 1 20 0 1 0 0 0 end 60 1 20 0 1 0 1 0 end 10 2 80 0 1 0 0 1 endtri\n"};

int process_number()
{
#ifdef _WIN32
	return _getpid();
#else
	return static_cast<int>(getpid());
#endif
}

// the build runs the tests in several processes at once (tests/unit/run_tests.cmake), so each has a folder of its own, removed at its end
class ProcessFolder
{
  public:
	ProcessFolder() = default;
	~ProcessFolder()
	{
		std::error_code error;
		std::filesystem::remove_all(m_path, error);
	}
	ProcessFolder(ProcessFolder const &) = delete;
	ProcessFolder &operator=(ProcessFolder const &) = delete;

	std::string const &path() const { return m_path; }

  private:
	std::string m_path{std::format("{}/terrain-{}/", EU07_WORLD_TESTS_SCRATCH, process_number())};
};

ProcessFolder const process_folder;
std::string const folder{process_folder.path()};
std::string const binaryfile{folder + "piece.btf"};

// the messages with no folder of this machine in them
std::string placeless(std::string Text)
{
	auto place{Text.find(folder)};
	while (place != std::string::npos)
	{
		Text.erase(place, folder.size());
		place = Text.find(folder);
	}
	return Text;
}

std::string content_of(std::string const &File)
{
	std::ifstream input{File, std::ios::binary};
	return std::string{std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{}};
}

void keep(std::string const &File, std::string_view const Content)
{
	std::ofstream output{File, std::ios::binary | std::ios::trunc};
	output.write(Content.data(), static_cast<std::streamsize>(Content.size()));
}

// takes the values of a file one after another
class Reader
{
  public:
	Reader(std::string_view const Content, std::size_t const Place) : content{Content}, place{Place} {}
	template <typename Type_> Type_ get()
	{
		Type_ value{};
		if (place + sizeof(Type_) <= content.size())
		{
			std::memcpy(&value, content.data() + place, sizeof(Type_));
		}
		place += sizeof(Type_);
		return value;
	}
	template <typename Type_> std::string numbers(int const Count)
	{
		std::string text;
		for (auto index{0}; index < Count; ++index)
		{
			text += " " + number(static_cast<double>(get<Type_>()));
		}
		return text;
	}
	std::string name()
	{
		std::string text;
		for (auto letter{get<char>()}; letter != '\0'; letter = get<char>())
		{
			text += letter;
		}
		return text;
	}

  private:
	std::string_view content;
	std::size_t place;
};

std::string shapes_written(std::string const &Content, std::uint64_t const Offset)
{
	Reader reader{Content, Offset};
	auto text{std::format("  block {:x}", reader.get<std::uint32_t>())};
	text += std::format(" of section {}", reader.get<std::uint32_t>());
	auto const count{reader.get<std::uint32_t>()};
	text += std::format(", {} shapes\n", count);
	for (std::uint32_t shape{0}; shape < count; ++shape)
	{
		text += std::format("    material {}", reader.get<std::uint32_t>());
		text += std::format(" cell {}", reader.get<std::uint32_t>());
		text += " range" + reader.numbers<double>(2);
		text += " colours" + reader.numbers<float>(12);
		text += " centre" + reader.numbers<double>(3);
		text += " radius" + reader.numbers<float>(1) + "\n";
		for (auto vertices{reader.get<std::uint32_t>()}; vertices > 0; --vertices)
		{
			text += "      " + reader.numbers<float>(8) + "\n";
		}
	}
	return text;
}

// everything the file holds
std::string file_written(std::string const &Content)
{
	Reader reader{Content, 0};
	auto text{std::format("  file {:x}", reader.get<std::uint32_t>())};
	text += std::format(" {:x}", reader.get<std::uint32_t>());
	text += std::format(" of {} bytes", reader.get<std::uint64_t>());
	text += std::format(" summed to {:x}", reader.get<std::uint32_t>());
	text += std::format(", sections of {}", reader.get<std::uint32_t>());
	text += std::format(" by {}", reader.get<std::uint32_t>());
	text += std::format(" in {}", reader.get<std::uint32_t>());
	auto const materials{reader.get<std::uint32_t>()};
	auto const sections{reader.get<std::uint32_t>()};
	text += std::format(", {} vertices", reader.get<std::uint64_t>());
	auto const extraoffset{reader.get<std::uint64_t>()};
	auto const extrasize{reader.get<std::uint32_t>()};
	text += std::format(", {} bytes in all, the rest from {} on\n  materials:", Content.size(), extraoffset);
	for (std::uint32_t material{0}; material < materials; ++material)
	{
		text += " " + reader.name();
	}
	text += "\n";
	for (std::uint32_t section{0}; section < sections; ++section)
	{
		text += std::format("  section {}", reader.get<std::uint32_t>());
		auto const offset{reader.get<std::uint64_t>()};
		text += std::format(" at {}", offset);
		text += std::format(", {} bytes, radius", reader.get<std::uint32_t>());
		text += reader.numbers<float>(1) + "\n" + shapes_written(Content, offset);
	}
	return text + "  rest: " + Content.substr(extraoffset, extrasize) + "|\n";
}

// writes the file of the text, and tells of it
std::string converted(std::string const &Text)
{
	auto const textfile{folder + "piece.txtf"};
	keep(textfile, Text);
	std::filesystem::remove(binaryfile);
	std::string message;
	auto const done{scene::terrain_file::convert(textfile, binaryfile, &message)};
	std::filesystem::remove(textfile);
	auto text{std::format("  {}: {}\n{}", done ? "done" : "failed", placeless(message), test::take_journal())};
	if (done)
	{
		text += file_written(content_of(binaryfile));
	}
	return text + (std::filesystem::exists(binaryfile + ".tmp") ? "  left behind\n" : "");
}

void start()
{
	test::reset_engine();
	test::start_drawing();
	Global.asCurrentSceneryPath = folder;
	Global.CreateSwitchTrackbeds = false;
	Global.world_binary = false; // the scene is the classic square
	std::filesystem::create_directories(folder);
}

// the file of the plain text and more: two materials, two sections, a strip
std::string const &two_sections()
{
	static std::string const text{plain +
	                              "node 200 50 far triangle_strip rock 1510 0 20 0 1 0 0 0 end 1560 0 20 0 1 0 1 0 end 1510 0 70 0 1 0 0 1 end 1560 5 70 0 1 0 1 1 endtri\n"
	                              "node -1 0 none triangles rock 1710 0 20 0 1 0 0 0 end 1760 0 20 0 1 0 1 0 end 1710 0 70 0 1 0 0 1 endtri\n"};
	return text;
}

// the triangles read of the binary file alone
std::string triangles_read(bool const Whole)
{
	std::string triangles;
	auto count{0};
	std::string message;
	auto text{true};
	scene::terrain_reference reference;
	reference.file = "piece";
	auto const done{scene::terrain_file::read_triangles(
	    reference,
	    [&count, &triangles](std::string const &Material, std::array<glm::dvec3, 3> const &Triangle) {
		    ++count;
		    triangles += "    " + Material;
		    for (auto const &vertex : Triangle)
		    {
			    triangles += std::format(" ({} {} {})", number(vertex.x), number(vertex.y), number(vertex.z));
		    }
		    triangles += "\n";
	    },
	    &message, &text)};
	return std::format("{}{}: {}, {} seen\n{}", done ? "done" : "failed", text ? " of the text" : "", message, count, Whole ? triangles : "");
}

std::string shape_loaded(scene::shape_node const &Shape)
{
	auto const &data{Shape.data()};
	auto const &colours{data.lighting};
	auto text{std::format("    {}{}{} of file {}, range {} {}, centre {} {} {}, radius {}, from {} {} {}\n      colours", GfxRenderer->Material(data.material)->GetName(), data.translucent ? ", seen through" : "",
	                      data.geometry != null_handle ? ", drawn" : "", data.terrainfile, number(data.rangesquared_min), number(data.rangesquared_max), number(data.area.center.x), number(data.area.center.y),
	                      number(data.area.center.z), number(data.area.radius), number(data.origin.x), number(data.origin.y), number(data.origin.z))};
	for (auto const &colour : {colours.diffuse, colours.ambient, colours.specular})
	{
		text += std::format(" ({} {} {} {})", number(colour.r), number(colour.g), number(colour.b), number(colour.a));
	}
	text += "\n";
	for (auto const &vertex : data.vertices)
	{
		text += std::format("      ({} {} {}) ({} {} {}) ({} {})\n", number(vertex.position.x), number(vertex.position.y), number(vertex.position.z), number(vertex.normal.x), number(vertex.normal.y),
		                    number(vertex.normal.z), number(vertex.texture.x), number(vertex.texture.y));
	}
	return text;
}

std::string shapes_loaded(std::string_view const Name, std::vector<scene::shape_node> const &Shapes)
{
	auto text{Shapes.empty() ? std::string{} : std::format("   {}:\n", Name)};
	for (auto const &shape : Shapes)
	{
		text += shape_loaded(shape);
	}
	return text;
}

std::string scene_loaded(scene::basic_region const &Region)
{
	std::string text;
	for (auto const &[key, section] : Region.all_sections())
	{
		text += std::format("  section at {} {}, radius {}, {} blocks to load\n", number(section->m_area.center.x), number(section->m_area.center.z), number(section->m_area.radius), section->m_terrain.size());
		text += shapes_loaded("whole", section->m_shapes);
		for (std::size_t index{0}; index < section->m_cells.size(); ++index)
		{
			auto const &cell{section->m_cells[index]};
			if (cell.m_active)
			{
				text += std::format("   cell {}, radius {}\n", index, number(cell.m_area.radius));
			}
			text += shapes_loaded("opaque", cell.m_shapesopaque);
			text += shapes_loaded("translucent", cell.m_shapestranslucent);
		}
	}
	return text;
}

// puts the file into a scene of its own
std::string loaded(bool const Deferred)
{
	scene::basic_region region;
	auto const done{scene::terrain_file::attach(binaryfile, region, Deferred)};
	auto text{std::string{done ? "attached\n" : "not attached\n"} + placeless(test::take_journal()) + scene_loaded(region)};
	return text;
}

std::size_t vertices_of(std::vector<scene::shape_node> const &Shapes)
{
	std::size_t count{0};
	for (auto const &shape : Shapes)
	{
		count += shape.data().vertices.size();
	}
	return count;
}

std::size_t vertices_of(scene::basic_region const &Region)
{
	std::size_t count{0};
	for (auto const &[key, section] : Region.all_sections())
	{
		count += vertices_of(section->m_shapes);
		for (auto const &cell : section->m_cells)
		{
			count += vertices_of(cell.m_shapesopaque) + vertices_of(cell.m_shapestranslucent);
		}
	}
	return count;
}

// keeps the outcomes of a series of tries, one line for those in a row which came out the same
class Series
{
  public:
	void add(std::size_t const Index, std::string const &Outcome)
	{
		if (Outcome != last)
		{
			lines += std::format("from {}: {}", Index, Outcome);
			last = Outcome;
		}
	}
	std::string const &text() const { return lines; }

  private:
	std::string lines;
	std::string last;
};

std::string patched(std::string Content, std::size_t const Place, std::uint32_t const Value)
{
	std::memcpy(Content.data() + Place, &Value, sizeof(Value));
	return Content;
}

// the sizes a file is cut short to: some of them, or every one to set two builds side by side
std::vector<std::size_t> sizes_of(std::string_view const Content)
{
	std::vector<std::size_t> sizes;
	for (std::size_t size{0}; size < Content.size(); size += test::dumping() ? 1 : 60)
	{
		sizes.push_back(size);
	}
	sizes.push_back(Content.size());
	return sizes;
}

// the places from First on where a value of a file is made wrong: those the reading goes by, or every one to set two builds side by side
std::vector<std::size_t> places_of(std::string_view const Content, std::size_t const First)
{
	std::vector<std::size_t> places;
	if (test::dumping())
	{
		for (auto place{First}; place + sizeof(std::uint32_t) <= Content.size(); ++place)
		{
			places.push_back(place);
		}
		return places;
	}
	// the block of the first section: what it is, the shapes, and of the first of them the material, the cell and the vertices
	auto const block{Content.find("BTFS")};
	for (auto const place : {std::size_t{4}, std::size_t{32}, std::size_t{36}, block - 40, block - 36, block - 28, block, block + 8, block + 12, block + 16, block + 112})
	{
		if (place >= First)
		{
			places.push_back(place);
		}
	}
	return places;
}

struct example
{
	std::string_view name;
	std::string text;
};

std::string corner(test::Draw &Draw, double const X, double const Z)
{
	// zero normals are what an older text holds
	auto const normal{Draw.one_in(4) ? std::string{"0 0 0"} : std::format("{:.1f} 1 0.2", 0.1 * Draw.below(5))};
	auto const height{Draw.between(-20.0, 40.0)};
	auto const along{Draw.between(-1.5, 2.5)};
	auto const across{Draw.between(-1.5, 2.5)};
	return std::format("{:.2f} {:.2f} {:.2f} {} {:.3f} {:.3f}", X, height, Z, normal, along, across);
}

std::string node_of(test::Draw &Draw)
{
	static constexpr std::array<std::string_view, 6> materials{"grass", "rock", "clamps_road", "clampt_road", "clamps_clampt_@water", "rozkrz34r150-tpd1"};
	static constexpr std::array<std::string_view, 3> kinds{"triangles", "triangle_strip", "triangle_fan"};
	static constexpr std::array<std::string_view, 4> ranges{"-1 0", "300 0", "250 100", "1500 0"};
	static constexpr std::array<std::string_view, 3> colours{"", "material ambient: 104 104 104 diffuse: 205 205 205 specular: 13 26 39 endmaterial ", "material diffuse: 100 150 200 endmaterial "};
	// drawn one after another, as the compilers go through the arguments of a call each in its own order
	auto const kind{static_cast<std::size_t>(Draw.below(3))};
	auto const range{ranges[static_cast<std::size_t>(Draw.below(4))]};
	auto const colour{colours[static_cast<std::size_t>(Draw.below(3))]};
	auto const material{materials[static_cast<std::size_t>(Draw.below(6))]};
	auto text{std::format("node {} piece {} {}{}", range, kinds[kind], colour, material)};
	auto const x{Draw.between(-1300.0, 1300.0)};
	auto const z{Draw.between(-700.0, 700.0)};
	auto const size{Draw.one_in(6) ? 900.0 : 60.0};
	auto const count{kind == 0 ? 3 * (1 + Draw.below(3)) : 3 + Draw.below(4)};
	for (auto index{0}; index < count; ++index)
	{
		auto const right{x + Draw.between(0.0, size)};
		auto const ahead{z + Draw.between(0.0, size)};
		text += (index > 0 ? " end " : " ") + corner(Draw, right, ahead);
	}
	return text + " endtri\n";
}

std::string random_text(test::Draw &Draw)
{
	std::string text{Draw.one_in(3) ? "//$g 1 meadow\n" : ""};
	auto depth{0};
	for (auto count{2 + Draw.below(8)}; count > 0; --count)
	{
		if (Draw.one_in(4))
		{
			auto const right{Draw.between(-400.0, 400.0)};
			auto const ahead{Draw.between(-400.0, 400.0)};
			text += std::format("origin {:.1f} 2.5 {:.1f}\n", right, ahead);
			++depth;
		}
		if (Draw.one_in(5))
		{
			text += std::format("rotate 0 {} 0\n", 30 * Draw.below(12));
		}
		if (Draw.one_in(8))
		{
			text += "node -1 0 bank sweep grass 1 2 3 endsweep\n";
		}
		text += node_of(Draw);
		if (depth > 0 && Draw.one_in(3))
		{
			text += "endorigin\n";
			--depth;
		}
	}
	return text;
}

} // namespace

TEST_CASE("terrain file: what is written of a text")
{
	start();
	std::string const strip{"node 400 0 bank triangle_strip rock -10 0 -20 0 1 0 0 0 end -60 0 -20 0 1 0 1 0 end -10 0 -70 0 1 0 0 1 end -60 5 -70 0 1 0 1 1 end -10 0 -120 0 1 0 0 2 endtri\n"};
	std::string const fan{"node -1 0 heap triangle_fan material ambient: 51 102 153 diffuse: 204 102 51 specular: 25 50 75 endmaterial Rock\\Grey 310 0 320 0 1 0 0 0 end 360 0 320 0 1 0 1 0 end 350 0 370 0 1 0 1 1 end 300 4 380 0 1 0 0 1 endtri\n"};
	std::vector<example> const examples{
	    {"nothing", ""},
	    {"a triangle", plain},
	    {"every kind", plain + strip + fan},
	    {"the same material nearby and far away", plain + plain + "node -1 0 none triangles grass 110 1 20 0 1 0 0 0 end 160 1 20 0 1 0 1 0 end 110 2 80 0 1 0 0 1 endtri\n"},
	    {"over the border of a section", "node -1 0 none triangles grass 400 1 20 0 1 0 0 0 end 700 1 20 0 1 0 1 0 end 400 9 90 0 1 0 0 1 endtri\n"},
	    {"a degenerate one", "node -1 0 none triangles grass 10 1 20 0 1 0 0 0 end 10 1 20 0 1 0 1 0 end 10 2 80 0 1 0 0 1 endtri\n"},
	    {"moved", "origin 100 5 200\n" + plain + "origin 1000 0 0\n" + plain + "endorigin\n" + strip + "endorigin\n" + plain + "endorigin\n" + plain},
	    {"turned", "rotate 0 90 0\n" + plain + "rotate 0 0 0\norigin 1 2 3\n" + plain},
	    {"the notes of the editor", "//$g 1 meadow\n  //$ h 2 hill\r\n// a remark\n\t//$last 3\r\r\n" + plain + "//$ with no end of line"},
	    {"a sweep", "node -1 0 bank sweep grass 1 2 3 endsweep\n" + plain + "origin 10 0 -5.5\nnode -1 0 bank sweep 4 5 endsweep\nendorigin\norigin 0 0 0 node 1 0 b sweep endsweep endorigin\n"},
	    {"a sweep with no end", plain + "node -1 0 bank sweep grass 1 2 3"},
	    {"another node", plain + "\nnode -1 0 lamp model 1 2 3 0 lamp.t3d none endmodel\n"},
	    {"another word", plain + "\n\nEvent none endevent\n"},
	    {"an include", "include ground.inc end\n" + plain},
	    {"blanks at the end", plain + " \t "},
	    {"beyond the square", "origin 260000 0 0\n" + plain},
	};
	std::string text;
	for (auto const &[name, source] : examples)
	{
		text += std::format("{}\n{}", name, converted(source));
	}
	Global.world_binary = true; // the scene has no end
	text += "beyond the square, where there is a scene\n" + converted("origin 260000 0 0\n" + plain);
	Global.world_binary = false;
	// where the file can't go: a folder which isn't there, and a folder in its place
	keep(folder + "source.txtf", plain);
	std::filesystem::create_directories(folder + "taken.btf/inside");
	for (std::string_view const name : {"missing/piece.btf", "taken.btf"})
	{
		std::string message;
		auto const done{scene::terrain_file::convert(folder + "source.txtf", folder + std::string{name}, &message)};
		text += std::format("into {}\n  {}: {}{}\n", name, done ? "done" : "failed", placeless(message), std::filesystem::exists(folder + std::string{name} + ".tmp") ? ", left behind" : "");
	}
	test::check_golden_text("terrain_written", text);
}

TEST_CASE("terrain file: the triangles read of the file")
{
	start();
	auto text{"whole\n" + converted(two_sections())};
	text += triangles_read(true);
	auto const content{content_of(binaryfile)};
	Series cut;
	for (auto const size : sizes_of(content))
	{
		keep(binaryfile, std::string_view{content}.substr(0, size));
		cut.add(size, triangles_read(false));
	}
	text += "cut short\n" + cut.text();
	for (auto const value : {0U, 7U, 0xFFFFFFFFU})
	{
		Series wrong;
		for (auto const place : places_of(content, 0))
		{
			keep(binaryfile, patched(content, place, value));
			wrong.add(place, triangles_read(false));
		}
		text += std::format("with {:x} in it\n{}", value, wrong.text());
	}
	test::check_golden_text("terrain_triangles", text);
}

TEST_CASE("terrain file: what goes into the sections")
{
	start();
	auto const node{[](std::string_view const Range, std::string_view const Material, int const X, std::string_view const Normal) {
		return std::format("node {0} piece triangles {1} {2} 1 20 {3} -0.5 -0.25 end {4} 1 20 {3} 1.5 0 end {2} 2 80 {3} 0.5 1.25 endtri\n", Range, Material, X, Normal, X + 50);
	}};
	std::vector<example> const examples{
	    {"large ones, merged by the material", node("-1 0", "grass", 10, "0 1 0") + node("-1 0", "rock", 110, "0 1 0") + node("-1 0", "grass", 210, "0 1 0") + node("-1 0", "rock", 310, "0 1 0")},
	    {"small, far and seen through", node("300 0", "grass", 10, "0 1 0") + node("301 0", "grass", 110, "0 1 0") + node("-1 10", "grass", 210, "0 1 0") + node("-1 0", "lake@", 310, "0 1 0")},
	    {"kept off the edges of the image", node("-1 0", "clamps", 10, "0 1 0") + node("-1 0", "clampt", 110, "0 1 0") + node("-1 0", "clamps_clampt", 210, "0 1 0")},
	    {"of an old switch", node("-1 0", "rozkrz34r150-tpd1", 10, "0 1 0") + node("-1 0", "grass", 110, "0 1 0")},
	    {"with no normals", node("-1 0", "grass", 10, "0 0 0")},
	    {"two sections", two_sections()},
	    {"nothing", ""},
	};
	std::string text;
	for (auto const &[name, source] : examples)
	{
		converted(source);
		text += std::format("{}\n{}", name, loaded(false));
		Global.CreateSwitchTrackbeds = true;
		text += "with the new switches, " + loaded(false);
		Global.CreateSwitchTrackbeds = false;
	}

	// left for later, then loaded into sections which are drawn already, from a file of the scenery
	converted(two_sections());
	scene::terrain_file::references() = {{"other"}, {"piece"}};
	scene::basic_region region;
	scene::terrain_file::attach(binaryfile, region, true);
	text += "left for later\n" + placeless(test::take_journal()) + scene_loaded(region);
	for (auto const &[key, section] : region.all_sections())
	{
		section->shapeBank = GfxRenderer->Create_Bank();
		section->m_geometrycreated = true;
	}
	region.load_terrain();
	text += "loaded\n" + placeless(test::take_journal()) + scene_loaded(region);
	scene::terrain_file::load(*region.all_sections().begin()->second, {});
	text += "with no file\n" + test::take_journal();
	scene::terrain_file::references().clear();
	test::check_golden_text("terrain_loaded", text);
}

TEST_CASE("terrain file: a damaged file going into the sections")
{
	start();
	converted(two_sections());
	auto const content{content_of(binaryfile)};
	std::string text;
	Series cut;
	for (auto const size : sizes_of(content))
	{
		keep(binaryfile, std::string_view{content}.substr(0, size));
		cut.add(size, loaded(false));
	}
	text += "cut short\n" + cut.text();
	// wrong only past the directory, which says how much memory to take
	for (auto const value : {7U, 0xFFFFFFFFU})
	{
		Series wrong;
		for (auto const place : places_of(content, content.find("BTFS")))
		{
			keep(binaryfile, patched(content, place, value));
			scene::basic_region region;
			scene::terrain_file::attach(binaryfile, region, false);
			wrong.add(place, std::format("{} vertices\n{}", vertices_of(region), placeless(test::take_journal())));
		}
		text += std::format("with {:x} in it\n{}", value, wrong.text());
	}
	test::check_golden_text("terrain_damaged", text);
}

TEST_CASE("terrain file: the sizes a damaged file gives are held to what it has")
{
	start();
	converted("//$g 1 meadow\n" + two_sections());
	auto const content{content_of(binaryfile)};
	auto const whole{scene::terrain_file::extra(binaryfile)};
	REQUIRE(whole.size() > 0);
	auto places{places_of(content, 0)};
	// where the notes of the editor are, and how long
	places.insert(places.end(), {48, 52, 56});
	for (auto const place : places)
	{
		CAPTURE(place);
		keep(binaryfile, patched(content, place, 0xFFFFFFFFU));
		scene::basic_region region;
		CHECK_NOTHROW(scene::terrain_file::attach(binaryfile, region, false));
		CHECK(vertices_of(region) <= 12);
		std::string extra;
		CHECK_NOTHROW(extra = scene::terrain_file::extra(binaryfile));
		CHECK(extra.size() <= whole.size());
	}
	test::take_journal();
	// more than there is, by one: the notes come last, so the sections are whole
	keep(binaryfile, std::string_view{content}.substr(0, content.size() - 1));
	CHECK(scene::terrain_file::extra(binaryfile).empty());
	scene::basic_region region;
	CHECK_NOTHROW(scene::terrain_file::attach(binaryfile, region, false));
	CHECK(vertices_of(region) == 12);
	test::take_journal();
}

TEST_CASE("terrain file: no material is looked for when the file has fewer names of them than it gives")
{
	start();
	converted(two_sections());
	auto const content{content_of(binaryfile)};
	// how many materials there are in the renderer after the file: the number of the next one, less one
	auto const materials = [](std::string_view const file) {
		test::start_drawing();
		keep(binaryfile, file);
		scene::basic_region region;
		scene::terrain_file::attach(binaryfile, region, false);
		return GfxRenderer->Fetch_Material("next") - 1;
	};
	CHECK(materials(content) > 0);
	CHECK(materials(patched(content, 32, 0xFFFFFFFFU)) == 0);
	CHECK(contains(test::take_journal(), "is damaged, part of its content may be missing"));
}

TEST_CASE("terrain file: files of random texts")
{
	start();
	// what the first text finds in place of its file: the last of the damaged ones of the test above, which may run in another process
	converted(two_sections());
	auto const content{content_of(binaryfile)};
	keep(binaryfile, patched(content, places_of(content, content.find("BTFS")).back(), 0xFFFFFFFFU));
	std::string text;
	test::Draw draw{20261222U};
	for (auto run{0}; run < test::runs(6, 1500); ++run)
	{
		// the file of the text before is read first, then this one is written over it: the kept text was made in this order
		auto const scene{loaded(false)};
		auto const triangles{triangles_read(true)};
		text += std::format("text {}\n{}{}{}", run, converted(random_text(draw)), triangles, scene);
		Global.CreateSwitchTrackbeds = draw.one_in(2);
		text += loaded(draw.one_in(4));
		Global.CreateSwitchTrackbeds = false;
	}
	test::check_golden_text("terrain_random", text);
}
