#include "stdafx.h"
#include "doctest.h"

#include "rendering/common/shadersource.h"

#include "scratch.h"

#include <filesystem>
#include <string>

// what gfx::MaterialShaderDirectives() reads of the program of a material: the null renderer of the game puts the textures of a
// material into the units its shader names, as the vulkan renderer does, so that the shapes follow the same texture (the cache of
// the shapes, world.terrain)

TEST_CASE("material shader directives: the units of the textures come from the fragment shader of the material") {
	test::scratch_folder const folder{"material_directives_fragment"};
	folder.write("vertex.vert", "#version 460 core\nvoid main() {}\n");
	folder.write("mat_water.frag", "#version 460 core\n#pragma texture(normalmap, 1, RGBA)\n#pragma texture(diffuse, 2, sRGB_A)\n"
	                               "#pragma param(color, 0, 0, 3, diffuse)\nvoid main() {}\n");
	auto const program{gfx::MaterialShaderDirectives(gfx::shader_api::vulkan14, "water", folder.path())};
	CHECK(program.name == "water");
	REQUIRE(program.texture_conf.contains("diffuse"));
	CHECK(program.texture_conf.at("diffuse").id == 2);
	CHECK(program.texture_conf.at("normalmap").id == 1);
	CHECK(program.texture_conf.size() == 2);
	REQUIRE(program.param_conf.contains("color"));
	CHECK(program.param_conf.at("color").size == 3);
}

TEST_CASE("material shader directives: a vertex shader of the material's own comes first") {
	test::scratch_folder const folder{"material_directives_vertex"};
	folder.write("vertex.vert", "#version 460 core\n#pragma texture(other, 5, RGBA)\nvoid main() {}\n");
	folder.write("mat_vat.vert", "#version 460 core\n#pragma texture(vatpos, 1, RGBA)\nvoid main() {}\n");
	folder.write("mat_vat.frag", "#version 460 core\n#pragma texture(diffuse, 0, sRGB_A)\n#pragma texture(vatpos, 3, RGBA)\nvoid main() {}\n");
	auto const program{gfx::MaterialShaderDirectives(gfx::shader_api::vulkan14, "vat", folder.path())};
	CHECK(program.texture_conf.at("vatpos").id == 1);
	CHECK(program.texture_conf.at("diffuse").id == 0);
	CHECK_FALSE(program.texture_conf.contains("other"));
}

TEST_CASE("material shader directives: a material shader which isn't there is an error") {
	test::scratch_folder const folder{"material_directives_missing"};
	folder.write("vertex.vert", "#version 460 core\nvoid main() {}\n");
	CHECK_THROWS_AS(gfx::MaterialShaderDirectives(gfx::shader_api::vulkan14, "nosuchmaterial", folder.path()), gfx::shader_exception);
}

TEST_CASE("material shader directives: every material shader of the vulkan renderer reads") {
	// the null renderer reads them for every material of a scenery, a shader it can't read leaves the material without a program
	auto const folder{std::filesystem::path{EU07_GAME_DATA}.parent_path() / "shaders" / "vk14"};
	auto const basedir{folder.generic_string() + "/"};
	int count{0};
	// most of them are in shaders/common/, which both renderers take
	for (auto const &file : gfx::ShaderSourceNames(gfx::shader_api::vulkan14, basedir)) {
		if (false == file.starts_with("mat_") || false == file.ends_with(".frag"))
			continue;
		auto const name{file.substr(4, file.size() - 4 - 5)};
		CAPTURE(name);
		CHECK_NOTHROW(gfx::MaterialShaderDirectives(gfx::shader_api::vulkan14, name, basedir));
		++count;
	}
	// the default ones among them, which the materials without a shader of their own take
	CHECK(count > 30);
	CHECK(gfx::MaterialShaderDirectives(gfx::shader_api::vulkan14, "default_1", basedir).texture_conf.size() >= 1);
}
