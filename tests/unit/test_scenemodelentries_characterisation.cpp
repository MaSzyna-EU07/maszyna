#include "stdafx.h"
#include "doctest.h"

#include "scene/scenemodelentries.h"

#include <array>
#include <cstdint>
#include <cstdio>
#include <string>
#include <string_view>
#include <vector>
#include <version>

// without std::from_chars for floating point (__cpp_lib_to_chars, missing from the libc++ of macOS) cParser::parseNumber()
// takes no number, so the reader declines every definition and the loader reads them with the parser: nothing to characterise
#ifdef __cpp_lib_to_chars

// the reading of the model instances of a scenery text (scene::read_model_entries): the optional blocks, the comments,
// the places where the reading stops and the division of the text between the threads. what the reading finds is put
// into one text, the same whichever way the text is divided, and kept as a hash

namespace {

std::uint64_t fnv(std::string const &Text)
{
	std::uint64_t hash{14695981039346656037ULL};
	for (auto const c : Text)
	{
		hash ^= static_cast<unsigned char>(c);
		hash *= 1099511628211ULL;
	}
	return hash;
}

std::string entries_text(scene::model_entry_run const &Run)
{
	std::array<char, 1024> buffer;
	std::string out;
	for (auto const &block : Run.blocks)
		for (auto const &entry : block.entries)
		{
			auto const &appearance{block.appearances[entry.appearance]};
			std::snprintf(buffer.data(), buffer.size(), "%.17g %.17g [%.*s] %.17g %.17g %.17g %.9g | %.9g %.9g %.9g | %.9g %.9g %.9g | %d %d %d | %s %s | %zu %zu %zu\n", entry.range_max, entry.range_min,
			              static_cast<int>(entry.name.size()), entry.name.data(), entry.location.x, entry.location.y, entry.location.z, static_cast<double>(entry.angle), static_cast<double>(entry.angles.x),
			              static_cast<double>(entry.angles.y), static_cast<double>(entry.angles.z), static_cast<double>(entry.scale.x), static_cast<double>(entry.scale.y), static_cast<double>(entry.scale.z),
			              entry.has_angles, entry.has_scale, entry.notransition, appearance.model.c_str(), appearance.texture.c_str(), entry.begin, entry.end, entry.line);
			out += buffer.data();
		}
	out += "length " + std::to_string(Run.length) + " breaks " + std::to_string(Run.linebreaks) + "\n";
	return out;
}

std::string generated()
{
	std::string text;
	for (int i = 0; i < 60; ++i)
	{
		auto const eol{i % 5 == 0 ? "\r\n" : "\n"};
		text += "node " + std::to_string(100 + i) + " 0 inst" + std::to_string(i) + " model " + std::to_string(i * 1.5) + " " + std::to_string(-i) + " 2.25 " + std::to_string(i * 7 % 360);
		text += (i % 4 == 0 ? " Models\\Dir\\Item" : " models/dir/other") + std::to_string(i % 3) + ".t3d";
		text += i % 2 == 0 ? " Tex\\Skin" + std::to_string(i % 4) : " none";
		if (i % 3 == 0)
			text += eol + std::string{"angles 1 2 "} + std::to_string(i);
		if (i % 7 == 0)
			text += " // trailing comment" + std::string{eol} + "scale 1 2 3";
		if (i % 6 == 1)
			text += " notransition";
		text += std::string{i % 9 == 0 ? "\n\n" : " "} + "endmodel" + eol;
	}
	return text;
}

std::string dump_all(std::string_view const Text, bool const Keywordread)
{
	scene::model_reader_setup const narrow{.lead = 150, .window = 1 << 20, .share = 400, .threads = 4};
	scene::model_reader_setup const shortest{.lead = 10, .window = 700, .share = 100, .threads = 3};
	auto const first{entries_text(scene::read_model_entries(Text, Keywordread))};
	CHECK(first == entries_text(scene::read_model_entries(Text, Keywordread, narrow)));
	std::string out{first};
	out += entries_text(scene::read_model_entries(Text, Keywordread, shortest));
	return out;
}

} // namespace

TEST_CASE("model entries: the instances read from a text are the same, however the text is divided")
{
	auto const text{generated()};
	auto const all{dump_all(text, false)};
	CHECK(all.find("[inst59]") != std::string::npos);
	CHECK(fnv(all) == 6956284524825381078ull);
}

TEST_CASE("model entries: the reading stops at what it doesn't cover")
{
	std::string const head{"node 100 0 a model 1 2 3 4 m.t3d t.dds endmodel\n"};
	std::vector<std::string> const tails{
	    "node 100 0 b model 1 2 3 4 m.t3d t.dds /* block */ endmodel\n",
	    "node 100 0 \"b\" model 1 2 3 4 m.t3d t.dds endmodel\n",
	    "node 100 0 include model 1 2 3 4 m.t3d t.dds endmodel\n",
	    "node 100 0 b model 1 2 3 4 m.t3d include endmodel\n",
	    "node 100 -1 b model 1 2 3 4 m.t3d t.dds endmodel\n",
	    "node 100 0 b model 1 2 3 4 m.t3d t.dds angles 1 2 3 angles 1 2 3 endmodel\n",
	    "node 100 0 b model 1 2 3 4 m.t3d t.dds scale 1 2 x endmodel\n",
	    "node 100 0 b model 1 2 3 4 m.t3d t.dds lights 3 endmodel\n",
	    "node 100 0 b model 1 2 3 4 m.t3d t.dds\n",
	    "node 100 0 b triangles 1 2 3 4 m.t3d t.dds endmodel\n",
	    "node 100 0 b model 1 2 3x 4 m.t3d t.dds endmodel\n",
	    "node 100 0 b model 1 2 3 4 m.t3d t//x.dds endmodel\n",
	    "// comment\n\nnode 100 0 c model 1 2 3 4 m.t3d t.dds notransition endmodel\n",
	    "node 100 0 d model 1 2 3 4 m.t3d t.dds endmodel",
	};
	std::string all;
	for (auto const &tail : tails)
		all += dump_all(head + tail, false);
	all += dump_all("100 0 k model 1 2 3 4 m.t3d t.dds endmodel\nnode 5 0 l model 1 2 3 4 m.t3d t.dds endmodel\n", true);
	all += dump_all("", false);
	CHECK(fnv(all) == 8077859309458278029ull);
}

#endif
