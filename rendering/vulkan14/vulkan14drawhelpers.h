/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the small steps the walk of the scene (vulkan14scene.cpp) and the indirect draws (vulkan14indirect.cpp) share

#pragma once

#include "rendering/vulkan14/vulkan14context.h"

#include <cstdint>

namespace vk14::draw_helpers
{

// the bank of the chunk isn't there
template <class Banks, class Bank> bool bankMissing(Banks const &Store, Bank const Index)
{
	return (Index == 0) || (Index > Store.size()) || (Store[Index - 1] == nullptr);
}

// the number of the draw (its block of the model data) to the shaders, unless they have it
template <class State> void pushDrawNumber(State &Draw, VkPipelineLayout const Layout, std::uint32_t const Block)
{
	if (Draw.pushed_draw == Block)
	{
		return;
	}
	vk14::draw_constants constants;
	constants.draw = Block;
	VkPushConstantsInfo info{};
	info.sType = VK_STRUCTURE_TYPE_PUSH_CONSTANTS_INFO;
	info.layout = Layout;
	info.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
	info.offset = 0;
	info.size = sizeof(constants);
	info.pValues = &constants;
	Draw.commands->push_constants2(&info);
	Draw.pushed_draw = Block;
}

} // namespace vk14::draw_helpers
