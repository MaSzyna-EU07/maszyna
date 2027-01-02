/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14common.h"
#include "rendering/vulkan14/vulkan14commands.h"
#include "utilities/Logs.h"

#include <algorithm>
#include <array>
#include <format>
#include <utility>

namespace vk14
{

namespace
{

// the results by their names
constexpr auto RESULT_NAMES{std::to_array<std::pair<VkResult, char const *>>({
    {VK_SUCCESS, "VK_SUCCESS"},
    {VK_NOT_READY, "VK_NOT_READY"},
    {VK_TIMEOUT, "VK_TIMEOUT"},
    {VK_EVENT_SET, "VK_EVENT_SET"},
    {VK_EVENT_RESET, "VK_EVENT_RESET"},
    {VK_INCOMPLETE, "VK_INCOMPLETE"},
    {VK_ERROR_OUT_OF_HOST_MEMORY, "VK_ERROR_OUT_OF_HOST_MEMORY"},
    {VK_ERROR_OUT_OF_DEVICE_MEMORY, "VK_ERROR_OUT_OF_DEVICE_MEMORY"},
    {VK_ERROR_INITIALIZATION_FAILED, "VK_ERROR_INITIALIZATION_FAILED"},
    {VK_ERROR_DEVICE_LOST, "VK_ERROR_DEVICE_LOST"},
    {VK_ERROR_MEMORY_MAP_FAILED, "VK_ERROR_MEMORY_MAP_FAILED"},
    {VK_ERROR_LAYER_NOT_PRESENT, "VK_ERROR_LAYER_NOT_PRESENT"},
    {VK_ERROR_EXTENSION_NOT_PRESENT, "VK_ERROR_EXTENSION_NOT_PRESENT"},
    {VK_ERROR_FEATURE_NOT_PRESENT, "VK_ERROR_FEATURE_NOT_PRESENT"},
    {VK_ERROR_INCOMPATIBLE_DRIVER, "VK_ERROR_INCOMPATIBLE_DRIVER"},
    {VK_ERROR_TOO_MANY_OBJECTS, "VK_ERROR_TOO_MANY_OBJECTS"},
    {VK_ERROR_FORMAT_NOT_SUPPORTED, "VK_ERROR_FORMAT_NOT_SUPPORTED"},
    {VK_ERROR_FRAGMENTED_POOL, "VK_ERROR_FRAGMENTED_POOL"},
    {VK_ERROR_UNKNOWN, "VK_ERROR_UNKNOWN"},
    {VK_ERROR_OUT_OF_POOL_MEMORY, "VK_ERROR_OUT_OF_POOL_MEMORY"},
    {VK_ERROR_INVALID_EXTERNAL_HANDLE, "VK_ERROR_INVALID_EXTERNAL_HANDLE"},
    {VK_ERROR_FRAGMENTATION, "VK_ERROR_FRAGMENTATION"},
    {VK_ERROR_INVALID_OPAQUE_CAPTURE_ADDRESS, "VK_ERROR_INVALID_OPAQUE_CAPTURE_ADDRESS"},
    {VK_ERROR_SURFACE_LOST_KHR, "VK_ERROR_SURFACE_LOST_KHR"},
    {VK_ERROR_NATIVE_WINDOW_IN_USE_KHR, "VK_ERROR_NATIVE_WINDOW_IN_USE_KHR"},
    {VK_SUBOPTIMAL_KHR, "VK_SUBOPTIMAL_KHR"},
    {VK_ERROR_OUT_OF_DATE_KHR, "VK_ERROR_OUT_OF_DATE_KHR"},
    {VK_ERROR_INCOMPATIBLE_DISPLAY_KHR, "VK_ERROR_INCOMPATIBLE_DISPLAY_KHR"},
    {VK_ERROR_VALIDATION_FAILED_EXT, "VK_ERROR_VALIDATION_FAILED_EXT"},
    {VK_ERROR_FULL_SCREEN_EXCLUSIVE_MODE_LOST_EXT, "VK_ERROR_FULL_SCREEN_EXCLUSIVE_MODE_LOST_EXT"},
})};

} // namespace

char const *result_string(VkResult Result)
{
	auto const found{std::ranges::find(RESULT_NAMES, Result, &std::pair<VkResult, char const *>::first)};
	return found != RESULT_NAMES.end() ? found->second : "VK_ERROR_<unrecognized>";
}

std::string version_string(std::uint32_t Version)
{
	return std::format("{}.{}.{}", VK_API_VERSION_MAJOR(Version), VK_API_VERSION_MINOR(Version), VK_API_VERSION_PATCH(Version));
}

std::string memory_size_string(VkDeviceSize Bytes)
{
	auto const mib{static_cast<double>(Bytes) / (1024.0 * 1024.0)};

	if (mib >= 1024.0)
	{
		return std::format("{:.2f} GiB", mib / 1024.0);
	}
	return std::format("{:.0f} MiB", mib);
}

bool verify_result(VkResult Result, char const *Call, std::source_location const &Place)
{
	if (Result == VK_SUCCESS)
	{
		return true;
	}

	// only the name of the file, the path of the build is noise in the log
	char const *name{Place.file_name()};
	for (char const *c = name; *c != '\0'; ++c)
	{
		if ((*c == '/') || (*c == '\\'))
		{
			name = c + 1;
		}
	}

	log_error(std::format("{} failed with {} ({}:{})", Call, result_string(Result), name, Place.line()));

	return false;
}

namespace
{
bool &debug_utils_state()
{
	static bool enabled{false};
	return enabled;
}
} // namespace

bool debug_utils_enabled()
{
	return debug_utils_state();
}

void enable_debug_utils(bool const Enabled)
{
	debug_utils_state() = Enabled;
}

void name_object(VkDevice Device, VkObjectType Type, std::uint64_t Handle, std::string const &Name)
{
	if ((false == debug_utils_enabled()) || (vkSetDebugUtilsObjectNameEXT == nullptr) || (Device == VK_NULL_HANDLE) || (Handle == 0) || Name.empty())
	{
		return;
	}
	VkDebugUtilsObjectNameInfoEXT info{};
	info.sType = VK_STRUCTURE_TYPE_DEBUG_UTILS_OBJECT_NAME_INFO_EXT;
	info.objectType = Type;
	info.objectHandle = Handle;
	info.pObjectName = Name.c_str();
	vkSetDebugUtilsObjectNameEXT(Device, &info);
}

void begin_label(command_stream *Commands, char const *Name)
{
	if ((false == debug_utils_enabled()) || (vkCmdBeginDebugUtilsLabelEXT == nullptr))
	{
		return;
	}
	VkDebugUtilsLabelEXT label{};
	label.sType = VK_STRUCTURE_TYPE_DEBUG_UTILS_LABEL_EXT;
	label.pLabelName = Name;
	Commands->begin_debug_utils_label(&label);
}

void end_label(command_stream *Commands)
{
	if ((false == debug_utils_enabled()) || (vkCmdEndDebugUtilsLabelEXT == nullptr))
	{
		return;
	}
	Commands->end_debug_utils_label();
}

void log_info(std::string const &Message)
{
	WriteLog("vulkan: " + Message);
}

void log_warning(std::string const &Message)
{
	WriteLog("vulkan: warning: " + Message);
}

void log_error(std::string const &Message)
{
	ErrorLog("vulkan: " + Message);
}

} // namespace vk14
