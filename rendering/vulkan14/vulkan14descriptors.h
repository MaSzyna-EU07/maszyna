/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the descriptors of the vulkan renderer without pools: the samplers every pass shares, the layouts of the pushed sets, and the
// templates the descriptors are pushed by with the draws (vkCmdPushDescriptorSetWithTemplate2). no descriptor is allocated or
// updated while a frame is made

#pragma once

#include "rendering/vulkan14/vulkan14common.h"
#include "utilities/bytes.h"

#include <cstddef>
#include <span>

namespace vk14
{

class device;

// the samplers of the renderer, made once
struct samplers
{
	VkSampler repeat_aniso{VK_NULL_HANDLE}; // the textures of the scene: repeated, mipmapped, anisotropic (anisotropicfiltering)
	VkSampler clamp_aniso{VK_NULL_HANDLE}; // the same clamped on both axes (textures with the s and t traits)
	VkSampler clamp_s_aniso{VK_NULL_HANDLE}; // clamped along u only, repeated along v (the s trait alone)
	VkSampler clamp_t_aniso{VK_NULL_HANDLE}; // repeated along u, clamped along v only (the t trait alone)
	VkSampler clamp_linear{VK_NULL_HANDLE}; // images of the user interface, post-processing
	VkSampler clamp_nearest{VK_NULL_HANDLE};
	VkSampler shadow{VK_NULL_HANDLE}; // depth compared (shadow maps, reverse z)
	VkSampler repeat_linear{VK_NULL_HANDLE}; // repeated, mipmapped, without anisotropy (the noises of the clouds)
	VkSampler panorama{VK_NULL_HANDLE}; // repeated across, clamped up and down (the panorama of the clouds around the camera)
	VkSampler repeat_nearest{VK_NULL_HANDLE}; // repeated, texel by texel (the noise of the ssao)
	// the depth of the scene read by the post-processing, as the render targets of the depth of the opengl renderer: filtered where
	// the device filters the depth format, the border the farthest depth (0)
	VkSampler depth{VK_NULL_HANDLE};

	// LodBias: the bias of the mipmaps of the textures of the scene (the anisotropic ones), for dlss
	bool create(device const &Device, float Anisotropy, std::string &Reason, float LodBias = 0.f);
	void destroy(VkDevice Device);
};

// a layout of a pushed set and its template
class push_set
{
  public:
	// for the pipeline layouts the set is in
	VkDescriptorSetLayout layout() const
	{
		return m_layout;
	}
	// Bindings: one descriptor each, the data of the template is an array of VkDescriptorImageInfo / VkDescriptorBufferInfo in
	// the order of the bindings (Stride bytes per binding)
	bool create(VkDevice Device, std::vector<VkDescriptorSetLayoutBinding> const &Bindings, std::uint32_t Set, VkPipelineBindPoint BindPoint, std::size_t Stride, std::string const &Name);
	// the template needs the pipeline layout the set is in
	bool create_template(VkDevice Device, VkPipelineLayout Layout, std::string const &Name);
	void destroy(VkDevice Device);
	// pushes Data (laid out as create() was told)
	template <typename Type_> void push(command_stream *Commands, VkPipelineLayout Layout, Type_ const *Data) const
	{
		push_bytes(Commands, Layout, bytes_of(Data, m_bindings.size() * m_stride));
	}

  private:
	void push_bytes(command_stream *Commands, VkPipelineLayout Layout, std::span<std::byte const> Data) const;

	VkDescriptorSetLayout m_layout{VK_NULL_HANDLE};
	VkDescriptorUpdateTemplate m_update{VK_NULL_HANDLE};
	std::uint32_t m_set{0};
	VkPipelineBindPoint m_bind_point{VK_PIPELINE_BIND_POINT_GRAPHICS};
	std::vector<VkDescriptorSetLayoutBinding> m_bindings;
	std::size_t m_stride{0};
};

// a pipeline layout of the given sets and push constants
VkPipelineLayout make_pipeline_layout(VkDevice Device, std::span<VkDescriptorSetLayout const> const Sets, std::span<VkPushConstantRange const> const PushConstants, std::string const &Name);

} // namespace vk14
