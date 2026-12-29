#include "stdafx.h"
#include "doctest.h"

#include "rendering/common/shadersource.h"

#include "scratch.h"

#include <algorithm>
#include <array>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

// where the sources of a shader are looked for (rendering/common/shadersource.h): in the common directory first, in the one of
// the renderer where the common one has no such file, whichever file of either names it

namespace {

using enum gfx::shader_api;

std::string textOf(gfx::shader_api const api, std::string const &name, std::string const &basedir) {
	return gfx::preprocess_shader(api, name, "", "", false, basedir).text;
}

// the message of the exception the shader ends with, empty when there's none
std::string errorOf(std::string const &name, std::string const &basedir) {
	try {
		gfx::preprocess_shader(opengl46, name, "", "", false, basedir);
	} catch (gfx::shader_exception const &error) {
		return error.what();
	}
	return {};
}

bool holds(std::string_view const text, std::string_view const part) {
	return text.find(part) != std::string_view::npos;
}

// the directory of the sources of an api in the repository
std::string repositoryDirectory(gfx::shader_api const api) {
	return (std::filesystem::path{EU07_GAME_DATA}.parent_path() / (api == vulkan14 ? "shaders/vk14/" : "shaders/ogl46/")).generic_string();
}

} // namespace

TEST_CASE("shader places: the common directory goes before the one of the renderer") {
	// a new version copied over an older one leaves the files which moved to the common directory in the one of the renderer
	test::scratch_folder const folder{"shaderplaces_order"};
	folder.write("ogl46/moved.frag", "#version 460 core\n// old\n");
	folder.write("ogl46/moved.glsl", "// old include\n");
	folder.write("ogl46/own.frag", "#version 460 core\n// own\n#include \"moved.glsl\"\n");
	folder.write("common/moved.frag", "#version 460 core\n// new\n#include \"moved.glsl\"\n");
	folder.write("common/moved.glsl", "// new include\n");
	auto const basedir{folder.path() + "ogl46/"};
	for (auto const *const name : {"moved.frag", "own.frag"}) {
		CAPTURE(name);
		auto const text{textOf(opengl46, name, basedir)};
		CHECK(holds(text, "// new include"));
		CHECK_FALSE(holds(text, "// old"));
	}
	CHECK(gfx::ShaderSourcePath(opengl46, "moved.frag", basedir) == folder.path() + "common/moved.frag");
	CHECK(gfx::ShaderSourcePath(opengl46, "own.frag", basedir) == basedir + "own.frag");
	CHECK(gfx::ShaderSourcePath(opengl46, "nothere.frag", basedir) == basedir + "nothere.frag");
	CHECK(gfx::ShaderSourceNames(opengl46, basedir) == std::vector<std::string>{"moved.frag", "moved.glsl", "own.frag"});
	CHECK(gfx::UnusedShadersNote(opengl46, basedir).ends_with(": moved.frag, moved.glsl"));
}

TEST_CASE("shader places: a common shader takes the includes of the renderer it's compiled for") {
	test::scratch_folder const folder{"shaderplaces_renderers"};
	folder.write("common/main.frag", "#version 460 core\n#include \"shared.glsl\"\n");
	folder.write("common/shared.glsl", "#include \"bindings.glsl\"\n#define SHARED 7\n");
	folder.write("ogl46/bindings.glsl", "// of opengl\n");
	folder.write("vk14/bindings.glsl", "// of vulkan\n#include <common>\n");
	folder.write("vk14/common.glsl", "// the block of vulkan\n");
	auto const opengl{textOf(opengl46, "main.frag", folder.path() + "ogl46/")};
	CHECK(holds(opengl, "// of opengl"));
	CHECK_FALSE(holds(opengl, "of vulkan"));
	auto const source{gfx::preprocess_shader(vulkan14, "main.frag", "", "", false, folder.path() + "vk14/")};
	CHECK(holds(source.text, "// of vulkan"));
	CHECK(holds(source.text, "// the block of vulkan"));
	// the names alone, as the manifest of the binaries has them
	CHECK(source.files == std::vector<std::string>{"main.frag", "shared.glsl", "bindings.glsl", "common.glsl"});
	CHECK(gfx::shader_file_defines(vulkan14, "shared.glsl", folder.path() + "vk14/").at("SHARED") == "7");
	CHECK(gfx::UnusedShadersNote(opengl46, folder.path() + "ogl46/").empty());
}

TEST_CASE("shader places: a missing file, and the common directory missing") {
	test::scratch_folder const folder{"shaderplaces_missing"};
	folder.write("ogl46/main.frag", "#version 460 core\n#include \"moved.glsl\"\n");
	auto const basedir{folder.path() + "ogl46/"};
	auto const common{folder.path() + "common/"};
	// said both of a shader and of an include
	CHECK(errorOf("nothere.frag", basedir).starts_with("cannot read shader: " + basedir + "nothere.frag; the directory " + common + " isn't there"));
	CHECK(errorOf("main.frag", basedir).starts_with("cannot open shader: " + basedir + "moved.glsl ("));
	CHECK(holds(errorOf("main.frag", basedir), "; the directory " + common + " isn't there"));
	CHECK(holds(gfx::MissingShaderMessage(opengl46, "nothere.frag", basedir), common + " isn't there"));

	// at the start too, when the directory of the renderer has all the shaders of an older version
	CHECK(gfx::MissingCommonShadersNote(opengl46, basedir).starts_with("the directory " + common + " isn't there"));

	folder.write("common/other.glsl", "// other\n");
	CHECK(gfx::MissingCommonShadersNote(opengl46, basedir).empty());
	CHECK(errorOf("nothere.frag", basedir) == "cannot read shader: " + basedir + "nothere.frag");
	CHECK_FALSE(holds(errorOf("main.frag", basedir), "the directory"));
}

TEST_CASE("shader places: the vertex shader a material has of its own can be a common one") {
	test::scratch_folder const folder{"shaderplaces_material"};
	folder.write("common/mat_moved.vert", "#version 460 core\n");
	folder.write("vk14/mat_own.vert", "#version 460 core\n");
	auto const basedir{folder.path() + "vk14/"};
	CHECK(gfx::MaterialShaderFiles(vulkan14, "moved", basedir)[0] == "mat_moved.vert");
	CHECK(gfx::MaterialShaderFiles(vulkan14, "own", basedir)[0] == "mat_own.vert");
	CHECK(gfx::MaterialShaderFiles(vulkan14, "plain", basedir)[0] == "vertex.vert");
}

TEST_CASE("shader places: the shaders of the game") {
	// the kinds of the shaders compiled; the other files are included by them
	constexpr std::array<std::string_view, 4> compiled{".vert", ".frag", ".geom", ".comp"};
	for (auto const api : {opengl46, vulkan14}) {
		auto const basedir{repositoryDirectory(api)};
		CAPTURE(basedir);
		// no name twice, so nobody edits a file which isn't used
		CHECK(gfx::UnusedShadersNote(api, basedir) == "");
		auto const names{gfx::ShaderSourceNames(api, basedir)};
		CHECK(std::ranges::find(names, "bindings.glsl") != names.end());
		for (auto const &name : names) {
			CAPTURE(name);
			if (std::ranges::none_of(compiled, [&name](std::string_view const extension) { return name.ends_with(extension); }))
				continue;
			// every include is found
			CHECK_NOTHROW(gfx::preprocess_shader(api, name, "", "", false, basedir));
		}
	}
}
