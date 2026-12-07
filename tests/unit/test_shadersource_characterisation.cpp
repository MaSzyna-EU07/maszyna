#include "stdafx.h"
#include "doctest.h"

#include "rendering/common/shadersource.h"

#include "scratch.h"

#include <format>
#include <string>
#include <string_view>

// what preprocess_shader (rendering/common/shadersource.cpp) makes of the #include lines of a shader: every form of the line
// which is taken as an include and every one which isn't, the #line directives put around the included text, and the errors,
// with the whole of the text compared with what came out before the expansion of the includes was split into smaller functions

namespace {

// the files of the source by their numbers, then its text with the carriage returns made visible
std::string dumpSource(gfx::shader_source const &source) {
	std::string text{"files:"};
	for (auto const &file : source.files) {
		text += std::format(" {}", file);
	}
	text += "\n";
	for (auto const character : source.text) {
		if (character == '\r') {
			text += "<CR>";
		} else {
			text += character;
		}
	}
	return text;
}

// the message of the exception the shader ends with, empty when there's none
std::string errorOf(test::scratch_folder const &folder, std::string const &name) {
	try {
		gfx::preprocess_shader(gfx::shader_api::opengl46, name, "", "", false, folder.path());
	} catch (gfx::shader_exception const &error) {
		return error.what();
	}
	return {};
}

void writeIncludes(test::scratch_folder const &folder) {
	folder.write("inc.glsl", "float inc() { return 1.0; }\n");
	folder.write("noeol.glsl", "float noeol;");
	folder.write("common.glsl", "// the block of the game\n");
	folder.write("nested.glsl", "// before\n#include \"inc.glsl\"\n  #include <noeol.glsl>\n// after\n");
}

} // namespace

TEST_CASE("shader source characterisation: a file without includes is left as it is") {
	test::scratch_folder const folder{"shadersource_plain"};
	folder.write("plain.frag", "#version 460 core\nvoid main() {}\n");
	auto const source{gfx::preprocess_shader(gfx::shader_api::opengl46, "plain.frag", "", "", false, folder.path())};
	CHECK(dumpSource(source) == "files: plain.frag\n"
	                            "#version 460 core\n"
	                            "#define STAGE_FRAGMENT 1\n"
	                            "#line 2 0\n"
	                            "void main() {}\n");
}

TEST_CASE("shader source characterisation: every form of an include line") {
	test::scratch_folder const folder{"shadersource_forms"};
	writeIncludes(folder);
	folder.write("main.frag", "#version 460 core\n"
	                          "#include \"inc.glsl\"\n"
	                          "  #include <noeol.glsl>\n"
	                          "\t#include\t<common>\n"
	                          "#include \"nested.glsl\"\n"
	                          "#include\n"
	                          "#include   \n"
	                          "#include inc.glsl\n"
	                          "#include \"unterminated\n"
	                          "#include <unterminated\n"
	                          "#include <inc.glsl\"\n"
	                          "// #include \"inc.glsl\"\n"
	                          "x #include \"inc.glsl\"\n"
	                          "#includeX \"inc.glsl\"\n"
	                          "#include\"inc.glsl\" what follows the name is dropped\n"
	                          "\n"
	                          "   \n"
	                          "void main() {}\n"
	                          "#include \"inc.glsl\"");
	auto const source{gfx::preprocess_shader(gfx::shader_api::opengl46, "main.frag", "", "", false, folder.path())};
	CHECK(dumpSource(source) == "files: main.frag inc.glsl noeol.glsl common.glsl nested.glsl\n"
	                            "#version 460 core\n"
	                            "#define STAGE_FRAGMENT 1\n"
	                            "#line 2 0\n"
	                            "#line 1 1\n"
	                            "float inc() { return 1.0; }\n"
	                            "#line 3 0\n"
	                            "#line 1 2\n"
	                            "float noeol;\n"
	                            "#line 4 0\n"
	                            "#line 1 3\n"
	                            "// the block of the game\n"
	                            "#line 5 0\n"
	                            "#line 1 4\n"
	                            "// before\n"
	                            "#line 1 1\n"
	                            "float inc() { return 1.0; }\n"
	                            "#line 3 4\n"
	                            "#line 1 2\n"
	                            "float noeol;\n"
	                            "#line 4 4\n"
	                            "// after\n"
	                            "#line 6 0\n"
	                            "#include\n"
	                            "#include   \n"
	                            "#include inc.glsl\n"
	                            "#include \"unterminated\n"
	                            "#include <unterminated\n"
	                            "#include <inc.glsl\"\n"
	                            "// #include \"inc.glsl\"\n"
	                            "x #include \"inc.glsl\"\n"
	                            "#includeX \"inc.glsl\"\n"
	                            "#line 1 1\n"
	                            "float inc() { return 1.0; }\n"
	                            "#line 16 0\n"
	                            "\n"
	                            "   \n"
	                            "void main() {}\n"
	                            "#line 1 1\n"
	                            "float inc() { return 1.0; }\n"
	                            "#line 20 0");
}

TEST_CASE("shader source characterisation: includes in a file with windows line ends and without a version line") {
	test::scratch_folder const folder{"shadersource_crlf"};
	writeIncludes(folder);
	folder.write("crlf.vert", "// no version\r\n#include \"inc.glsl\"\r\nvoid main() {}\r\n#include <noeol.glsl>\r\n");
	auto const source{gfx::preprocess_shader(gfx::shader_api::opengl46, "crlf.vert", "#define MODEL_DRAWS 1", "#define LIGHTS 8\n", false, folder.path())};
	CHECK(dumpSource(source) == "files: crlf.vert inc.glsl noeol.glsl\n"
	                            "#version 460 core\n"
	                            "#define MODEL_DRAWS 1\n"
	                            "#define LIGHTS 8\n"
	                            "#define STAGE_VERTEX 1\n"
	                            "#line 1 0\n"
	                            "// no version<CR>\n"
	                            "#line 1 1\n"
	                            "float inc() { return 1.0; }\n"
	                            "#line 3 0\n"
	                            "void main() {}<CR>\n"
	                            "#line 1 2\n"
	                            "float noeol;\n"
	                            "#line 5 0\n");
}

TEST_CASE("shader source characterisation: the includes which can't be expanded") {
	test::scratch_folder const folder{"shadersource_errors"};
	writeIncludes(folder);
	folder.write("empty.glsl", "");
	folder.write("missing.frag", "#version 460 core\n#include \"nothere.glsl\"\nvoid main() {}\n");
	folder.write("hollow.frag", "#version 460 core\n#include \"empty.glsl\"\nvoid main() {}\n");
	folder.write("loop.frag", "#version 460 core\n#include \"loop.glsl\"\nvoid main() {}\n");
	folder.write("loop.glsl", "// again\n#include <loop.glsl>\n");
	folder.write("deepmissing.frag", "#version 460 core\n#include \"inc.glsl\"\n#include \"deeper.glsl\"\n");
	folder.write("deeper.glsl", "#include \"nothere.glsl\"\n");

	CHECK(errorOf(folder, "missing.frag").starts_with("cannot open shader: " + folder.path() + "nothere.glsl ("));
	CHECK(errorOf(folder, "hollow.frag") == "cannot read shader: " + folder.path() + "empty.glsl");
	CHECK(errorOf(folder, "loop.frag") == "includes nested too deep in loop.frag");
	CHECK(errorOf(folder, "deepmissing.frag").starts_with("cannot open shader: " + folder.path() + "nothere.glsl ("));
}

TEST_CASE("shader source characterisation: the deepest nesting of includes which is still taken") {
	test::scratch_folder const folder{"shadersource_depth"};
	// level<n>.glsl includes level<n+1>.glsl, the last one includes nothing
	auto const chain = [&folder](int const levels) {
		for (int level = 1; level <= levels; ++level) {
			folder.write(std::format("level{}.glsl", level), level < levels ? std::format("#include \"level{}.glsl\"\n", level + 1) : std::string{"// the bottom\n"});
		}
		folder.write("chain.frag", "#version 460 core\n#include \"level1.glsl\"\n");
	};
	chain(32);
	CHECK(errorOf(folder, "chain.frag").empty());
	auto const source{gfx::preprocess_shader(gfx::shader_api::opengl46, "chain.frag", "", "", false, folder.path())};
	CHECK(source.files.size() == 33);
	CHECK(source.text.ends_with("#line 1 31\n#line 1 32\n// the bottom\n#line 2 31\n#line 2 30\n#line 2 29\n#line 2 28\n#line 2 27\n#line 2 26\n#line 2 25\n#line 2 24\n#line 2 23\n#line 2 22\n"
	                            "#line 2 21\n#line 2 20\n#line 2 19\n#line 2 18\n#line 2 17\n#line 2 16\n#line 2 15\n#line 2 14\n#line 2 13\n#line 2 12\n#line 2 11\n#line 2 10\n#line 2 9\n"
	                            "#line 2 8\n#line 2 7\n#line 2 6\n#line 2 5\n#line 2 4\n#line 2 3\n#line 2 2\n#line 2 1\n#line 3 0\n"));
	chain(33);
	CHECK(errorOf(folder, "chain.frag") == "includes nested too deep in chain.frag");
}
