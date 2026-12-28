// characterisation of the parts of rendering/common/shadersource.h around the text of a shader itself (which has tests of its own):
// the stages by the names of the files, the names of the variants, the hash the manifest of the binaries keeps, the
// specialization constants of a binary and the constants of the renderer set against those of a file

#include "stdafx.h"
#include "doctest.h"

#include "scratch.h"

#include "rendering/common/shadersource.h"

#include <array>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace {

using enum gfx::shader_api;

// the variant of the defines, and whether they're all plain flags
std::pair<std::string, bool> variant(std::string const &Defines) {
	bool plain{false};
	auto const name{gfx::shader_variant_of(Defines, plain)};
	return {name, plain};
}

std::uint32_t instruction(std::uint32_t const Opcode, std::uint32_t const Words) {
	return Words << 16 | Opcode;
}

} // namespace

TEST_CASE("shader files: the stage by the end of the name") {
	using enum gfx::shader_stage;
	CHECK(gfx::shader_stage_of("vertex.vert") == vertex);
	CHECK(gfx::shader_stage_of("mat_default.frag") == fragment);
	CHECK(gfx::shader_stage_of("cube.geom") == geometry);
	CHECK(gfx::shader_stage_of("instance_cull.comp") == compute);
	for (auto const *name : {"common.glsl", "vertex.vert.spv", "vertex.VERT", "vert", ""})
	{
		CAPTURE(name);
		auto const message{std::string{"unknown shader "} + name};
		CHECK_THROWS_WITH_AS(gfx::shader_stage_of(name), message.c_str(), gfx::shader_exception);
	}
	CHECK(std::string{gfx::shader_stage_define(vertex)} == "STAGE_VERTEX");
	CHECK(std::string{gfx::shader_stage_define(fragment)} == "STAGE_FRAGMENT");
	CHECK(std::string{gfx::shader_stage_define(geometry)} == "STAGE_GEOMETRY");
	CHECK(std::string{gfx::shader_stage_define(compute)} == "STAGE_COMPUTE");
}

TEST_CASE("shader files: the folders of each api, the names of the binaries") {
	CHECK(std::string{gfx::shader_api_name(opengl46)} == "opengl 4.6");
	CHECK(std::string{gfx::shader_api_name(vulkan14)} == "vulkan 1.4");
	CHECK(gfx::shader_source_dir(opengl46) == "shaders/ogl46/");
	CHECK(gfx::shader_source_dir(vulkan14) == "shaders/vk14/");
	CHECK(gfx::shader_binary_dir(opengl46) == "shaders/ogl46bin/");
	CHECK(gfx::shader_binary_dir(vulkan14) == "shaders/vk14bin/");
	CHECK(gfx::shader_binary_name("mat_default.frag", "") == "mat_default.frag.spv");
	CHECK(gfx::shader_binary_name("vertex.vert", "MODEL_DRAWS") == "vertex.vert.MODEL_DRAWS.spv");
}

TEST_CASE("shader variants: named by their defines, with a binary only for plain flags") {
	using std::pair;
	CHECK(variant("") == pair{std::string{}, true});
	CHECK(variant("#define MODEL_DRAWS 1\n") == pair{std::string{"MODEL_DRAWS"}, true});
	CHECK(variant("#define A\n\n  #define B 1\r\n#define C 1") == pair{std::string{"A.B.C"}, true});
	CHECK(variant("#define A 2\n#define B\n") == pair{std::string{"A.B"}, false});
	CHECK(variant("#define A 1 1\n") == pair{std::string{"A"}, false});
	CHECK(variant("#define A 1 // on\n") == pair{std::string{"A"}, false});
	CHECK(variant("#undef A\n#define B\n") == pair{std::string{"B"}, false});
	CHECK(variant("#define\n") == pair{std::string{}, false});
}

TEST_CASE("shader hash: fnv-1a of the text, the same with either line ends") {
	CHECK(gfx::shader_file_hash("") == 0xcbf29ce484222325ull);
	CHECK(gfx::shader_file_hash("a") == 0xaf63dc4c8601ec8cull);
	CHECK(gfx::shader_file_hash("foobar") == 0x85944171f73967e8ull);
	CHECK(gfx::shader_file_hash("a\r\nb\r\n") == gfx::shader_file_hash("a\nb\n"));
	// a carriage return which doesn't end a line counts
	CHECK(gfx::shader_file_hash("a\rb") != gfx::shader_file_hash("ab"));
	CHECK(gfx::shader_file_hash("a\r") != gfx::shader_file_hash("a"));
	CHECK(gfx::shader_file_hash("\xc4\x85") != gfx::shader_file_hash("\x44\x05")); // the bytes over 127 are whole
}

TEST_CASE("shader binaries: the specialization constants, in the order they're decorated") {
	std::uint32_t constexpr decorate{71};
	std::uint32_t constexpr specId{1};
	std::uint32_t constexpr location{30};
	std::vector<std::uint32_t> const header{0x07230203, 0x00010600, 0, 100, 0};
	CHECK(gfx::spirv_specialization_ids({}).empty());
	CHECK(gfx::spirv_specialization_ids(header).empty());

	auto words{header};
	words.insert(words.end(), {instruction(decorate, 4), 10, specId, 7});
	words.insert(words.end(), {instruction(decorate, 4), 11, location, 3});
	words.insert(words.end(), {instruction(decorate, 3), specId, specId}); // a decoration with no value
	words.insert(words.end(), {instruction(19, 2), 12});
	words.insert(words.end(), {instruction(decorate, 4), 13, specId, 2});
	CHECK(gfx::spirv_specialization_ids(words) == std::vector<std::uint32_t>{7, 2});

	// read up to where the words end or make no sense
	auto cut{words};
	cut.pop_back();
	CHECK(gfx::spirv_specialization_ids(cut) == std::vector<std::uint32_t>{7});
	auto empty{words};
	empty[9] = 0;
	CHECK(gfx::spirv_specialization_ids(empty) == std::vector<std::uint32_t>{7});
}

TEST_CASE("shader binaries: none for a variant which isn't of plain defines, nor for one there is no file of") {
	gfx::shader_source source;
	source.name = "eu07_unit_test_no_such_shader.frag";
	std::string reason{"before"};
	CHECK(gfx::load_shader_binary(source, reason).empty());
	CHECK(reason == "");
	source.has_binary_name = false;
	CHECK(gfx::load_shader_binary(source, reason).empty());
	CHECK(reason == "the variant isn't one of plain defines");
}

TEST_CASE("material shaders: a vertex shader of their own where there is one") {
	test::scratch_folder const folder{"shader_files"};
	folder.write("mat_own.vert", "");
	CHECK(gfx::MaterialShaderFiles(vulkan14, "own", folder.path()) == std::array<std::string, 2>{"mat_own.vert", "mat_own.frag"});
	CHECK(gfx::MaterialShaderFiles(vulkan14, "other", folder.path()) == std::array<std::string, 2>{"vertex.vert", "mat_other.frag"});
}

TEST_CASE("shader constants: the defines of a file as they're written") {
	test::scratch_folder const folder{"shader_defines"};
	folder.write("a.glsl", "#version 460 core\r\n"
	                       "#define COUNT 3U\r\n"
	                       "  #define  SPACED \t 0.5 * 2.0 \t\r\n"
	                       "#define FLAG\r\n"
	                       "# define APART 1\n"
	                       "// #define OFF 1\n"
	                       "#define COUNT 4U\n");
	auto const defines{gfx::shader_file_defines(opengl46, "a.glsl", folder.path())};
	CHECK(defines.size() == 3);
	CHECK(defines.at("COUNT") == "4U"); // the last one
	CHECK(defines.at("SPACED") == "0.5 * 2.0");
	CHECK(defines.at("FLAG") == "");
	CHECK(gfx::shader_file_defines(opengl46, "none.glsl", folder.path()).empty());
}

TEST_CASE("shader constants: those of the renderer set against the file") {
	test::scratch_folder const folder{"shader_constants"};
	folder.write("a.glsl", "#define LIGHTS 8U\n#define SCALE 0.20\n#define NAME one\n#define MORE 5\n");
	auto const differences = [&folder](std::string const &Preamble, std::string const &File = "a.glsl") {
		std::vector<std::string> result{"before"};
		auto const match{gfx::shader_constants_match(opengl46, File, Preamble, folder.path(), result)};
		CHECK(match == result.empty());
		return result;
	};
	using Texts = std::vector<std::string>;
	CHECK(differences("").empty());
	CHECK(differences("#define LIGHTS 8\n#define SCALE 0.200000\n#define NAME one\n").empty());
	CHECK(differences("#define FLAG\n// #define NAME two\n").empty()); // only the defines with a value are looked at
	CHECK(differences("#define LIGHTS 16\n#define SCALE 0.2\n#define NAME two\n#define NEW 1\n") ==
	      Texts{"LIGHTS is 8U in the file and 16 in the game", "NAME is one in the file and two in the game", "NEW is missing"});
	// a difference past the sixth place isn't one
	CHECK(differences("#define SCALE 0.2000001\n").empty());
	CHECK(differences("#define LIGHTS 8\n", "none.glsl") == Texts{"none.glsl can't be read"});
}
