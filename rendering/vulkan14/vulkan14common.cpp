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

#include <format>

namespace vk14
{

char const *result_string(VkResult Result)
{
	switch (Result)
	{
	case VK_SUCCESS:
		return "VK_SUCCESS";
	case VK_NOT_READY:
		return "VK_NOT_READY";
	case VK_TIMEOUT:
		return "VK_TIMEOUT";
	case VK_EVENT_SET:
		return "VK_EVENT_SET";
	case VK_EVENT_RESET:
		return "VK_EVENT_RESET";
	case VK_INCOMPLETE:
		return "VK_INCOMPLETE";
	case VK_ERROR_OUT_OF_HOST_MEMORY:
		return "VK_ERROR_OUT_OF_HOST_MEMORY";
	case VK_ERROR_OUT_OF_DEVICE_MEMORY:
		return "VK_ERROR_OUT_OF_DEVICE_MEMORY";
	case VK_ERROR_INITIALIZATION_FAILED:
		return "VK_ERROR_INITIALIZATION_FAILED";
	case VK_ERROR_DEVICE_LOST:
		return "VK_ERROR_DEVICE_LOST";
	case VK_ERROR_MEMORY_MAP_FAILED:
		return "VK_ERROR_MEMORY_MAP_FAILED";
	case VK_ERROR_LAYER_NOT_PRESENT:
		return "VK_ERROR_LAYER_NOT_PRESENT";
	case VK_ERROR_EXTENSION_NOT_PRESENT:
		return "VK_ERROR_EXTENSION_NOT_PRESENT";
	case VK_ERROR_FEATURE_NOT_PRESENT:
		return "VK_ERROR_FEATURE_NOT_PRESENT";
	case VK_ERROR_INCOMPATIBLE_DRIVER:
		return "VK_ERROR_INCOMPATIBLE_DRIVER";
	case VK_ERROR_TOO_MANY_OBJECTS:
		return "VK_ERROR_TOO_MANY_OBJECTS";
	case VK_ERROR_FORMAT_NOT_SUPPORTED:
		return "VK_ERROR_FORMAT_NOT_SUPPORTED";
	case VK_ERROR_FRAGMENTED_POOL:
		return "VK_ERROR_FRAGMENTED_POOL";
	case VK_ERROR_UNKNOWN:
		return "VK_ERROR_UNKNOWN";
	case VK_ERROR_OUT_OF_POOL_MEMORY:
		return "VK_ERROR_OUT_OF_POOL_MEMORY";
	case VK_ERROR_INVALID_EXTERNAL_HANDLE:
		return "VK_ERROR_INVALID_EXTERNAL_HANDLE";
	case VK_ERROR_FRAGMENTATION:
		return "VK_ERROR_FRAGMENTATION";
	case VK_ERROR_INVALID_OPAQUE_CAPTURE_ADDRESS:
		return "VK_ERROR_INVALID_OPAQUE_CAPTURE_ADDRESS";
	case VK_ERROR_SURFACE_LOST_KHR:
		return "VK_ERROR_SURFACE_LOST_KHR";
	case VK_ERROR_NATIVE_WINDOW_IN_USE_KHR:
		return "VK_ERROR_NATIVE_WINDOW_IN_USE_KHR";
	case VK_SUBOPTIMAL_KHR:
		return "VK_SUBOPTIMAL_KHR";
	case VK_ERROR_OUT_OF_DATE_KHR:
		return "VK_ERROR_OUT_OF_DATE_KHR";
	case VK_ERROR_INCOMPATIBLE_DISPLAY_KHR:
		return "VK_ERROR_INCOMPATIBLE_DISPLAY_KHR";
	case VK_ERROR_VALIDATION_FAILED_EXT:
		return "VK_ERROR_VALIDATION_FAILED_EXT";
	case VK_ERROR_FULL_SCREEN_EXCLUSIVE_MODE_LOST_EXT:
		return "VK_ERROR_FULL_SCREEN_EXCLUSIVE_MODE_LOST_EXT";
	default:
		break;
	}
	return "VK_ERROR_<unrecognized>";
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
