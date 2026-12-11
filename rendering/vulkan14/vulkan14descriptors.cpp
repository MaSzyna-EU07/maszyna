/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14descriptors.h"
#include "rendering/vulkan14/vulkan14commands.h"
#include "rendering/vulkan14/vulkan14device.h"

namespace vk14
{

// samplers

namespace
{

// how a sampler samples
struct SamplerSpec
{
	VkFilter filter;
	VkSamplerAddressMode address;
	bool mipmaps;
	float anisotropy;
	bool compare;
	char const *name;
	// along v, where it differs from address
	VkSamplerAddressMode addressV{VK_SAMPLER_ADDRESS_MODE_MAX_ENUM};
	float lodBias{0.f};
};

VkSamplerCreateInfo samplerInfo(SamplerSpec const &Spec, float const MaxAnisotropy)
{
	VkSamplerCreateInfo info{};
	info.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
	info.magFilter = Spec.filter;
	info.minFilter = Spec.filter;
	info.mipmapMode = (Spec.filter == VK_FILTER_LINEAR ? VK_SAMPLER_MIPMAP_MODE_LINEAR : VK_SAMPLER_MIPMAP_MODE_NEAREST);
	info.addressModeU = Spec.address;
	info.addressModeV = (Spec.addressV != VK_SAMPLER_ADDRESS_MODE_MAX_ENUM ? Spec.addressV : Spec.address);
	info.addressModeW = Spec.address;
	info.maxLod = (Spec.mipmaps ? VK_LOD_CLAMP_NONE : 0.f);
	if (Spec.anisotropy > 1.f)
	{
		info.anisotropyEnable = VK_TRUE;
		info.maxAnisotropy = std::min(Spec.anisotropy, MaxAnisotropy);
	}
	info.mipLodBias = Spec.lodBias;
	// the border of the clamped samplers: the farthest depth of the reverse z, black
	info.borderColor = VK_BORDER_COLOR_FLOAT_TRANSPARENT_BLACK;
	if (Spec.compare)
	{
		// as GL_LEQUAL of the opengl renderer: 1 (in the shadow) where the reference isn't nearer the light than the map (reverse
		// z: its depth isn't greater), the shaders take the result as the amount of the shadow
		info.compareEnable = VK_TRUE;
		info.compareOp = VK_COMPARE_OP_LESS_OR_EQUAL;
		info.borderColor = VK_BORDER_COLOR_FLOAT_OPAQUE_BLACK;
	}
	return info;
}

} // namespace

bool samplers::create(device const &Device, float Anisotropy, std::string &Reason, float const LodBias, float const ScreenBias)
{
	auto const handle{Device.handle()};
	auto const maxanisotropy{Device.caps().limits.maxSamplerAnisotropy};
	auto const maxbias{Device.caps().limits.maxSamplerLodBias};
	// the textures of the scene (the mipmapped samplers with the anisotropy of the settings), sampled as at the size of the window
	// when the scene is drawn smaller for dlss; the images the scripts draw sharper still (screens.lodbias)
	auto const lodbias{std::clamp(LodBias, -maxbias, maxbias)};
	auto const screenbias{std::clamp(LodBias + ScreenBias, -maxbias, maxbias)};
	VkFormatProperties depthformat{};
	vkGetPhysicalDeviceFormatProperties(Device.physical(), VK_FORMAT_D32_SFLOAT, &depthformat);
	auto const depthlinear{(depthformat.optimalTilingFeatures & VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT) != 0};
	auto const make = [handle, maxanisotropy, &Reason](VkSampler &Sampler, SamplerSpec const &Spec) {
		auto const info{samplerInfo(Spec, maxanisotropy)};
		if (!VK14_VERIFY(vkCreateSampler(handle, &info, nullptr, &Sampler)))
		{
			Sampler = VK_NULL_HANDLE;
			Reason = std::string("the sampler ") + Spec.name + " can't be made";
			return false;
		}
		name_object(handle, VK_OBJECT_TYPE_SAMPLER, handle_value(Sampler), Spec.name);
		return true;
	};
	constexpr auto none{VK_SAMPLER_ADDRESS_MODE_MAX_ENUM};
	return make(repeat_aniso, {VK_FILTER_LINEAR, VK_SAMPLER_ADDRESS_MODE_REPEAT, true, Anisotropy, false, "repeat aniso", none, lodbias}) &&
	       make(clamp_aniso, {VK_FILTER_LINEAR, VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE, true, Anisotropy, false, "clamp aniso", none, lodbias}) &&
	       make(screen, {VK_FILTER_LINEAR, VK_SAMPLER_ADDRESS_MODE_REPEAT, true, Anisotropy, false, "screen", none, screenbias}) &&
	       make(clamp_s_aniso, {VK_FILTER_LINEAR, VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE, true, Anisotropy, false, "clamp s aniso", VK_SAMPLER_ADDRESS_MODE_REPEAT, lodbias}) &&
	       make(clamp_t_aniso, {VK_FILTER_LINEAR, VK_SAMPLER_ADDRESS_MODE_REPEAT, true, Anisotropy, false, "clamp t aniso", VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE, lodbias}) &&
	       make(clamp_linear, {VK_FILTER_LINEAR, VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE, true, 1.f, false, "clamp linear"}) &&
	       make(clamp_nearest, {VK_FILTER_NEAREST, VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE, false, 1.f, false, "clamp nearest"}) &&
	       make(shadow, {VK_FILTER_LINEAR, VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE, false, 1.f, true, "shadow"}) &&
	       make(repeat_linear, {VK_FILTER_LINEAR, VK_SAMPLER_ADDRESS_MODE_REPEAT, true, 1.f, false, "repeat linear"}) &&
	       make(panorama, {VK_FILTER_LINEAR, VK_SAMPLER_ADDRESS_MODE_REPEAT, false, 1.f, false, "panorama", VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE}) &&
	       make(repeat_nearest, {VK_FILTER_NEAREST, VK_SAMPLER_ADDRESS_MODE_REPEAT, false, 1.f, false, "repeat nearest"}) &&
	       make(depth, {(depthlinear ? VK_FILTER_LINEAR : VK_FILTER_NEAREST), VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_BORDER, false, 1.f, false, "depth"});
}

void samplers::destroy(VkDevice Device)
{
	for (auto *sampler : {&repeat_aniso, &clamp_aniso, &screen, &clamp_s_aniso, &clamp_t_aniso, &clamp_linear, &clamp_nearest, &shadow, &repeat_linear, &panorama, &repeat_nearest, &depth})
	{
		if (*sampler != VK_NULL_HANDLE)
		{
			vkDestroySampler(Device, *sampler, nullptr);
			*sampler = VK_NULL_HANDLE;
		}
	}
}

// pushed sets

bool push_set::create(VkDevice Device, std::vector<VkDescriptorSetLayoutBinding> const &Bindings, std::uint32_t Set, VkPipelineBindPoint BindPoint, std::size_t Stride, std::string const &Name)
{
	m_bindings = Bindings;
	m_stride = Stride;
	set = Set;
	bind_point = BindPoint;

	VkDescriptorSetLayoutCreateInfo info{};
	info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
	info.flags = VK_DESCRIPTOR_SET_LAYOUT_CREATE_PUSH_DESCRIPTOR_BIT;
	info.bindingCount = static_cast<std::uint32_t>(Bindings.size());
	info.pBindings = Bindings.data();
	if (!VK14_VERIFY(vkCreateDescriptorSetLayout(Device, &info, nullptr, &layout)))
	{
		layout = VK_NULL_HANDLE;
		return false;
	}
	name_object(Device, VK_OBJECT_TYPE_DESCRIPTOR_SET_LAYOUT, handle_value(layout), Name);
	return true;
}

bool push_set::create_template(VkDevice Device, VkPipelineLayout Layout, std::string const &Name)
{
	std::vector<VkDescriptorUpdateTemplateEntry> entries;
	for (std::size_t i = 0; i < m_bindings.size(); ++i)
	{
		VkDescriptorUpdateTemplateEntry entry{};
		entry.dstBinding = m_bindings[i].binding;
		entry.dstArrayElement = 0;
		entry.descriptorCount = m_bindings[i].descriptorCount;
		entry.descriptorType = m_bindings[i].descriptorType;
		entry.offset = i * m_stride;
		entry.stride = m_stride;
		entries.push_back(entry);
	}
	VkDescriptorUpdateTemplateCreateInfo info{};
	info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_UPDATE_TEMPLATE_CREATE_INFO;
	info.descriptorUpdateEntryCount = static_cast<std::uint32_t>(entries.size());
	info.pDescriptorUpdateEntries = entries.data();
	info.templateType = VK_DESCRIPTOR_UPDATE_TEMPLATE_TYPE_PUSH_DESCRIPTORS;
	info.descriptorSetLayout = layout;
	info.pipelineBindPoint = bind_point;
	info.pipelineLayout = Layout;
	info.set = set;
	if (!VK14_VERIFY(vkCreateDescriptorUpdateTemplate(Device, &info, nullptr, &update)))
	{
		update = VK_NULL_HANDLE;
		return false;
	}
	name_object(Device, VK_OBJECT_TYPE_DESCRIPTOR_UPDATE_TEMPLATE, handle_value(update), Name);
	return true;
}

void push_set::destroy(VkDevice Device)
{
	if (update != VK_NULL_HANDLE)
	{
		vkDestroyDescriptorUpdateTemplate(Device, update, nullptr);
		update = VK_NULL_HANDLE;
	}
	if (layout != VK_NULL_HANDLE)
	{
		vkDestroyDescriptorSetLayout(Device, layout, nullptr);
		layout = VK_NULL_HANDLE;
	}
}

void push_set::push(command_stream *Commands, VkPipelineLayout Layout, void const *Data) const
{
	VkPushDescriptorSetWithTemplateInfo info{};
	info.sType = VK_STRUCTURE_TYPE_PUSH_DESCRIPTOR_SET_WITH_TEMPLATE_INFO;
	info.descriptorUpdateTemplate = update;
	info.layout = Layout;
	info.set = set;
	info.pData = Data;
	Commands->push_descriptor_set_with_template2(&info, m_bindings.size() * m_stride, bind_point);
}

VkPipelineLayout make_pipeline_layout(VkDevice Device, std::vector<VkDescriptorSetLayout> const &Sets, std::vector<VkPushConstantRange> const &PushConstants, std::string const &Name)
{
	VkPipelineLayoutCreateInfo info{};
	info.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
	info.setLayoutCount = static_cast<std::uint32_t>(Sets.size());
	info.pSetLayouts = Sets.data();
	info.pushConstantRangeCount = static_cast<std::uint32_t>(PushConstants.size());
	info.pPushConstantRanges = PushConstants.data();
	VkPipelineLayout layout{VK_NULL_HANDLE};
	if (!VK14_VERIFY(vkCreatePipelineLayout(Device, &info, nullptr, &layout)))
	{
		return VK_NULL_HANDLE;
	}
	name_object(Device, VK_OBJECT_TYPE_PIPELINE_LAYOUT, handle_value(layout), Name);
	return layout;
}

} // namespace vk14
