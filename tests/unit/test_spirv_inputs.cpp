#include "stdafx.h"
#include "doctest.h"

#include "rendering/common/shadersource.h"

#include <cstdint>
#include <vector>

// the locations of the inputs of a shader in SPIR-V (rendering/common/shadersource.h), by which the vulkan renderer tells a compact
// vertex variant made of a vertex.vert older than the compact layout
namespace {

constexpr std::uint32_t opVariable{59};
constexpr std::uint32_t opDecorate{71};
constexpr std::uint32_t decorationBuiltIn{11};
constexpr std::uint32_t decorationLocation{30};
constexpr std::uint32_t storageInput{1};
constexpr std::uint32_t storageOutput{3};
constexpr std::uint32_t pointerType{2};

std::uint32_t instruction(std::uint32_t const opcode, std::uint32_t const words) {
	return (words << 16) | opcode;
}

// a module of a vertex shader with an input at each of the locations, a built-in input and an output at location 0
std::vector<std::uint32_t> vertexModule(std::vector<std::uint32_t> const &locations) {
	std::vector<std::uint32_t> spirv{0x07230203, 0x00010600, 0, 100, 0};
	std::uint32_t id{10};
	for (auto const location : locations) {
		spirv.insert(spirv.end(), {instruction(opDecorate, 4), id + location, decorationLocation, location});
	}
	spirv.insert(spirv.end(), {instruction(opDecorate, 4), 90, decorationBuiltIn, 42});
	spirv.insert(spirv.end(), {instruction(opDecorate, 4), 91, decorationLocation, 0});
	for (auto const location : locations) {
		spirv.insert(spirv.end(), {instruction(opVariable, 4), pointerType, id + location, storageInput});
	}
	spirv.insert(spirv.end(), {instruction(opVariable, 4), pointerType, 90, storageInput});
	spirv.insert(spirv.end(), {instruction(opVariable, 4), pointerType, 91, storageOutput});
	return spirv;
}

} // namespace

TEST_CASE("the inputs of a shader are told by their locations, the built-ins and the outputs left out") {
	CHECK(gfx::SpirvInputLocations(vertexModule({0, 1, 3, 2, 4})) == std::vector<std::uint32_t>{0, 1, 2, 3, 4});
	CHECK(gfx::SpirvInputLocations(vertexModule({0, 2, 4, 5})) == std::vector<std::uint32_t>{0, 2, 4, 5});
	CHECK(gfx::SpirvInputLocations(vertexModule({})).empty());
}

TEST_CASE("what isn't SPIR-V has no inputs, a cut module those read before the cut") {
	CHECK(gfx::SpirvInputLocations(std::vector<std::uint32_t>{}).empty());
	auto notspirv{vertexModule({0, 1})};
	notspirv[0] = 0x03022307;
	CHECK(gfx::SpirvInputLocations(notspirv).empty());
	// the variable of location 1, the last input before the built-in one, cut in half
	auto cut{vertexModule({0, 1})};
	cut.resize(5 + 4 * 4 + 4 + 2);
	CHECK(gfx::SpirvInputLocations(cut) == std::vector<std::uint32_t>{0});
}
