/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14device.h"
#include "rendering/vulkan14/vulkan14instance.h"
#include "rendering/vulkan14/vulkan14memory.h"
#include "utilities/globalgraphics.h"

#include <cstring>
#include <format>
#include <string_view>

namespace vk14
{

namespace
{

// "1" -> 1; anything which isn't a plain number -> -1
int index_of(std::string const &Text)
{
	if (Text.empty() || (Text.size() > 3) || (false == std::ranges::all_of(Text, [](char const Char) { return std::isdigit(static_cast<unsigned char>(Char)) != 0; })))
	{
		return -1;
	}
	return std::stoi(Text);
}

std::string lowercase(std::string Text)
{
	std::ranges::transform(Text, Text.begin(), [](unsigned char const Char) { return static_cast<char>(std::tolower(Char)); });
	return Text;
}

std::string hex(std::uint64_t const Value)
{
	return std::format("0x{:x}", Value);
}

char const *fault_address_type(VkDeviceFaultAddressTypeEXT const Type)
{
	switch (Type)
	{
	case VK_DEVICE_FAULT_ADDRESS_TYPE_NONE_EXT:
		return "no address";
	case VK_DEVICE_FAULT_ADDRESS_TYPE_READ_INVALID_EXT:
		return "invalid read";
	case VK_DEVICE_FAULT_ADDRESS_TYPE_WRITE_INVALID_EXT:
		return "invalid write";
	case VK_DEVICE_FAULT_ADDRESS_TYPE_EXECUTE_INVALID_EXT:
		return "invalid execution";
	case VK_DEVICE_FAULT_ADDRESS_TYPE_INSTRUCTION_POINTER_UNKNOWN_EXT:
		return "instruction pointer (fault not known)";
	case VK_DEVICE_FAULT_ADDRESS_TYPE_INSTRUCTION_POINTER_INVALID_EXT:
		return "instruction pointer (invalid instruction)";
	case VK_DEVICE_FAULT_ADDRESS_TYPE_INSTRUCTION_POINTER_FAULT_EXT:
		return "instruction pointer (fault)";
	default:
		return "address";
	}
}

} // namespace

device::~device()
{
	destroy();
}

queue_families device::find_queue_families(VkInstance Instance, VkPhysicalDevice Physical, VkSurfaceKHR Surface, std::uint32_t &TimestampBits)
{
	queue_families families;
	TimestampBits = 0;

	std::uint32_t count{0};
	vkGetPhysicalDeviceQueueFamilyProperties(Physical, &count, nullptr);
	std::vector<VkQueueFamilyProperties> properties(count);
	vkGetPhysicalDeviceQueueFamilyProperties(Physical, &count, properties.data());

	for (std::uint32_t i = 0; i < count; ++i)
	{
		if ((properties[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) == 0)
		{
			continue;
		}
		VkBool32 present{VK_FALSE};
		if (Surface != VK_NULL_HANDLE)
		{
			if (!VK14_VERIFY(vkGetPhysicalDeviceSurfaceSupportKHR(Physical, i, Surface, &present)))
			{
				present = VK_FALSE;
			}
		}
		else
		{
			present = (glfwGetPhysicalDevicePresentationSupport(Instance, Physical, i) == GLFW_TRUE ? VK_TRUE : VK_FALSE);
		}
		if (present == VK_TRUE)
		{
			families.graphics = i;
			TimestampBits = properties[i].timestampValidBits;
			break;
		}
	}
	if (families.graphics == queue_families::invalid)
	{
		return families;
	}

	families.compute = families.graphics;
	families.transfer = families.graphics;
	// a compute family without graphics can work alongside the frame
	for (std::uint32_t i = 0; i < count; ++i)
	{
		auto const flags{properties[i].queueFlags};
		if (((flags & VK_QUEUE_COMPUTE_BIT) != 0) && ((flags & VK_QUEUE_GRAPHICS_BIT) == 0))
		{
			families.compute = i;
			families.dedicated_compute = true;
			break;
		}
	}
	// a family of transfers only is usually the copy engine
	for (std::uint32_t i = 0; i < count; ++i)
	{
		auto const flags{properties[i].queueFlags};
		if (((flags & VK_QUEUE_TRANSFER_BIT) != 0) && ((flags & (VK_QUEUE_GRAPHICS_BIT | VK_QUEUE_COMPUTE_BIT)) == 0))
		{
			families.transfer = i;
			families.dedicated_transfer = true;
			break;
		}
	}
	return families;
}

std::uint64_t device::score(capabilities const &Caps)
{
	std::uint64_t score{0};
	switch (Caps.device_type)
	{
	case VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU:
		score = 3;
		break;
	case VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU:
		score = 2;
		break;
	case VK_PHYSICAL_DEVICE_TYPE_VIRTUAL_GPU:
		score = 1;
		break;
	default:
		break;
	}
	// then the memory, in mebibytes
	return (score << 40) + (Caps.device_local_memory >> 20);
}

namespace
{

// what the queues of a device lack, added to what the device is missing
void noteMissingQueues(capabilities &caps, queue_families const &families, std::uint32_t const timestampbits)
{
	if (families.graphics == queue_families::invalid)
	{
		caps.missing.emplace_back("no queue family both draws and shows images in a window");
	}
	else if (timestampbits == 0)
	{
		caps.missing.emplace_back("the graphics queue has no timestamps (needed for the gpu times of the passes)");
	}
}

// whether the device i is the one asked for (gfx.vulkan.device): by its index, or by a part of its name
bool isWantedDevice(std::string_view const wanted, int const wantedindex, std::string_view const wantedname, std::uint32_t const i, capabilities const &caps)
{
	return (false == wanted.empty()) && ((wantedindex >= 0) ? (wantedindex == static_cast<int>(i)) : (lowercase(caps.device_name).find(wantedname) != std::string::npos));
}

// a device which can't be used: what it's missing goes to the log (when asked to, or when the device is the wanted one), the first
// such reason is kept
void noteUnusable(std::string const &label, capabilities const &caps, bool const verbose, bool const iswanted, std::string &firstmissing)
{
	if (verbose || iswanted)
	{
		log_warning(label + " can't be used:");
		for (auto const &reason : caps.missing)
		{
			log_warning("  " + reason);
		}
	}
	if (firstmissing.empty())
	{
		firstmissing = caps.device_name + ": " + caps.missing.front();
	}
}

void warnWantedUnusable(std::string const &wanted, bool const wantedfound)
{
	log_warning("gfx.vulkan.device " + wanted + (wantedfound ? " can't be used" : " matches no device") + ", picking the device by itself");
}

// fsr (gfx.antialiasing fsr) picks the variants of its passes by what the device has, not by what is turned on: the half floats and
// the subgroups of a size of its choice (64 wide on amd) it may use are turned on where the device has them
void addFsrFeatures(feature_chain const &Queried, feature_chain &Enabled)
{
	Enabled.features2.features.shaderInt16 |= Queried.features2.features.shaderInt16;
	Enabled.v11.storageBuffer16BitAccess |= Queried.v11.storageBuffer16BitAccess;
	Enabled.v11.uniformAndStorageBuffer16BitAccess |= Queried.v11.uniformAndStorageBuffer16BitAccess;
	Enabled.v12.shaderFloat16 |= Queried.v12.shaderFloat16;
	Enabled.v13.subgroupSizeControl |= Queried.v13.subgroupSizeControl;
	Enabled.v13.computeFullSubgroups |= Queried.v13.computeFullSubgroups;
}

} // namespace

bool device::select(VkInstance Instance, VkSurfaceKHR Surface, std::string const &Wanted, bool const Verbose, std::string &Reason, VkPhysicalDevice Required)
{
	m_physical = VK_NULL_HANDLE;

	std::uint32_t count{0};
	if (!VK14_VERIFY(vkEnumeratePhysicalDevices(Instance, &count, nullptr)) || (count == 0))
	{
		Reason = "no vulkan device";
		return false;
	}
	std::vector<VkPhysicalDevice> devices(count);
	if (!VK14_VERIFY(vkEnumeratePhysicalDevices(Instance, &count, devices.data())))
	{
		Reason = "the vulkan devices can't be listed";
		return false;
	}
	if (Required != VK_NULL_HANDLE)
	{
		std::erase_if(devices, [Required](VkPhysicalDevice const Device) { return Device != Required; });
		count = static_cast<std::uint32_t>(devices.size());
	}

	auto const wantedindex{index_of(Wanted)};
	auto const wantedname{lowercase(Wanted)};
	if (Verbose)
	{
		log_info(std::format("{} device(s)", count));
	}

	VkPhysicalDevice best{VK_NULL_HANDLE};
	VkPhysicalDevice chosen{VK_NULL_HANDLE};
	std::uint64_t bestscore{0};
	bool wantedfound{false};
	std::string firstmissing;

	for (std::uint32_t i = 0; i < count; ++i)
	{
		feature_chain queried;
		capabilities caps;
		query_capabilities(devices[i], queried, caps);
		std::uint32_t timestampbits{0};
		auto const families{find_queue_families(Instance, devices[i], Surface, timestampbits)};
		noteMissingQueues(caps, families, timestampbits);

		auto const label{std::format("device {} \"{}\" ({}, vulkan {})", i, caps.device_name, device_type_string(caps.device_type), version_string(caps.api_version))};
		auto const iswanted{isWantedDevice(Wanted, wantedindex, wantedname, i, caps)};
		wantedfound |= iswanted;

		if (false == caps.missing.empty())
		{
			noteUnusable(label, caps, Verbose, iswanted, firstmissing);
			continue;
		}
		if (Verbose)
		{
			log_info(label + " can be used");
		}
		if (iswanted && (chosen == VK_NULL_HANDLE))
		{
			chosen = devices[i];
		}
		auto const devicescore{score(caps)};
		if ((best == VK_NULL_HANDLE) || (devicescore > bestscore))
		{
			best = devices[i];
			bestscore = devicescore;
		}
	}

	if (Verbose && (false == Wanted.empty()) && (chosen == VK_NULL_HANDLE))
	{
		warnWantedUnusable(Wanted, wantedfound);
	}
	if (chosen == VK_NULL_HANDLE)
	{
		chosen = best;
	}
	if (chosen == VK_NULL_HANDLE)
	{
		Reason = "no gpu has what the vulkan renderer needs (" + firstmissing + ")";
		return false;
	}

	m_physical = chosen;
	query_capabilities(m_physical, m_queried, m_capabilities);
	std::uint32_t timestampbits{0};
	m_families = find_queue_families(Instance, m_physical, Surface, timestampbits);
	return true;
}

void device::addExtensions(std::vector<std::string> const &Wanted, std::vector<char const *> &extensions, std::vector<std::string> &wantednames, feature_chain &enabled)
{
	// a device of the portability subset (vulkan on metal) has to be told the program knows it
	std::uint32_t count{0};
	vkEnumerateDeviceExtensionProperties(m_physical, nullptr, &count, nullptr);
	std::vector<VkExtensionProperties> available(count);
	vkEnumerateDeviceExtensionProperties(m_physical, nullptr, &count, available.data());
	m_portability_subset = std::ranges::any_of(available, [](VkExtensionProperties const &Entry) { return std::strcmp(Entry.extensionName, "VK_KHR_portability_subset") == 0; });
	if (m_portability_subset)
	{
		extensions.push_back("VK_KHR_portability_subset");
	}
	// the allocator keeps to the budget of the memory heaps where the driver tells it
	m_memory_budget = m_capabilities.extensions.memory_budget;
	if (m_memory_budget)
	{
		extensions.push_back(VK_EXT_MEMORY_BUDGET_EXTENSION_NAME);
	}
	// what a library asks for (dlss, with the features of vulkan 1.2 it takes for granted). the buffer device address of ext
	// can't go with the one of the core, it's taken as the extension of khr
	for (auto name : Wanted)
	{
		if (name == VK_EXT_BUFFER_DEVICE_ADDRESS_EXTENSION_NAME)
		{
			name = VK_KHR_BUFFER_DEVICE_ADDRESS_EXTENSION_NAME;
		}
		if (std::ranges::any_of(extensions, [&](char const *Entry) { return name == Entry; }))
		{
			continue;
		}
		if (std::ranges::none_of(available, [&](VkExtensionProperties const &Entry) { return name == Entry.extensionName; }))
		{
			log_warning("the device extension " + name + " asked for isn't available");
			continue;
		}
		if (std::ranges::find(wantednames, name) == wantednames.end())
		{
			wantednames.push_back(name);
		}
	}
	for (auto const &name : wantednames)
	{
		extensions.push_back(name.c_str());
	}
	if (false == Wanted.empty())
	{
		enabled.v12.timelineSemaphore = m_queried.v12.timelineSemaphore;
		enabled.v12.descriptorIndexing = m_queried.v12.descriptorIndexing;
		enabled.v12.bufferDeviceAddress = m_queried.v12.bufferDeviceAddress;
	}
}

void device::addLowLatency(std::vector<char const *> &extensions, VkPhysicalDevicePresentIdFeaturesKHR &presentid)
{
	std::uint32_t count{0};
	vkEnumerateDeviceExtensionProperties(m_physical, nullptr, &count, nullptr);
	std::vector<VkExtensionProperties> available(count);
	vkEnumerateDeviceExtensionProperties(m_physical, nullptr, &count, available.data());
	auto const has = [&](char const *Name) { return std::ranges::any_of(available, [Name](VkExtensionProperties const &Entry) { return std::strcmp(Entry.extensionName, Name) == 0; }); };
	VkPhysicalDeviceFeatures2 features{};
	features.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
	features.pNext = &presentid;
	vkGetPhysicalDeviceFeatures2(m_physical, &features);
	presentid.pNext = nullptr;
	m_low_latency = has(VK_NV_LOW_LATENCY_2_EXTENSION_NAME) && has(VK_KHR_PRESENT_ID_EXTENSION_NAME) && (presentid.presentId == VK_TRUE);
	if (m_low_latency)
	{
		for (auto const *name : {VK_NV_LOW_LATENCY_2_EXTENSION_NAME, VK_KHR_PRESENT_ID_EXTENSION_NAME})
		{
			if (std::ranges::none_of(extensions, [name](char const *Entry) { return std::strcmp(Entry, name) == 0; }))
			{
				extensions.push_back(name);
			}
		}
	}
	else
	{
		log_info("gfx.reflex: " + m_capabilities.device_name + " has no VK_NV_low_latency2 with VK_KHR_present_id, reflex stays off");
	}
}

void device::addFaultReport(std::vector<char const *> &extensions, VkPhysicalDeviceFaultFeaturesEXT &fault)
{
	std::uint32_t count{0};
	vkEnumerateDeviceExtensionProperties(m_physical, nullptr, &count, nullptr);
	std::vector<VkExtensionProperties> available(count);
	vkEnumerateDeviceExtensionProperties(m_physical, nullptr, &count, available.data());
	auto const has = [&](char const *Name) { return std::ranges::any_of(available, [Name](VkExtensionProperties const &Entry) { return std::strcmp(Entry.extensionName, Name) == 0; }); };
	auto const add = [&](char const *Name) {
		if (std::ranges::none_of(extensions, [Name](char const *Entry) { return std::strcmp(Entry, Name) == 0; }))
		{
			extensions.push_back(Name);
		}
	};
	if (Global.gfx_vulkan_checkpoints && has(VK_NV_DEVICE_DIAGNOSTIC_CHECKPOINTS_EXTENSION_NAME))
	{
		add(VK_NV_DEVICE_DIAGNOSTIC_CHECKPOINTS_EXTENSION_NAME);
		m_checkpoints = true;
	}
	if (has(VK_EXT_DEVICE_FAULT_EXTENSION_NAME))
	{
		VkPhysicalDeviceFeatures2 features{};
		features.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
		features.pNext = &fault;
		vkGetPhysicalDeviceFeatures2(m_physical, &features);
		fault.pNext = nullptr;
		// the binary of the vendor is for its own tools, only the description and the addresses go to the log
		fault.deviceFaultVendorBinary = VK_FALSE;
		if (fault.deviceFault == VK_TRUE)
		{
			add(VK_EXT_DEVICE_FAULT_EXTENSION_NAME);
			m_device_fault = true;
		}
	}
}

void device::logCreated() const
{
	log_info(std::format("using {}, queue families: graphics {}, compute {}{}, transfer {}{}", m_capabilities.device_name, m_families.graphics, m_families.compute,
	                     m_families.dedicated_compute ? " (own)" : " (shared)", m_families.transfer, m_families.dedicated_transfer ? " (own)" : " (shared)"));
	if (m_raytracing)
	{
		log_info("ray queries on, for the ray traced reflections (gfx.raytracing)");
	}
	if (m_low_latency)
	{
		log_info("VK_NV_low_latency2 on, for reflex (gfx.reflex)");
	}
	if (m_checkpoints || m_device_fault)
	{
		log_info(std::string("for the report of a lost device:") + (m_checkpoints ? " the checkpoints of the passes (gfx.vulkan.checkpoints)" : "") + (m_checkpoints && m_device_fault ? "," : "") +
		         (m_device_fault ? " the fault info of the driver" : ""));
	}
}

bool device::create(instance const &Instance, std::string &Reason, std::vector<std::string> const &Wanted)
{
	if (m_device != VK_NULL_HANDLE)
	{
		return true;
	}
	if (m_physical == VK_NULL_HANDLE)
	{
		Reason = "no gpu was picked";
		return false;
	}

	feature_chain enabled;
	build_enabled_features(m_queried, enabled);

	// no queue of the transfer family: the uploads go with the commands of the frame which draws what they bring
	std::vector families{m_families.graphics};
	if (m_families.compute != m_families.graphics)
	{
		families.push_back(m_families.compute);
	}
	float const priority{1.f};
	std::vector<VkDeviceQueueCreateInfo> queues;
	for (auto const family : families)
	{
		VkDeviceQueueCreateInfo info{};
		info.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
		info.queueFamilyIndex = family;
		info.queueCount = 1;
		info.pQueuePriorities = &priority;
		queues.push_back(info);
	}

	// everything else the renderer uses is in the core of vulkan 1.4
	std::vector<char const *> extensions{VK_KHR_SWAPCHAIN_EXTENSION_NAME};
	// the names asked for by a library, kept for the call which makes the device
	std::vector<std::string> wantednames;
	wantednames.reserve(Wanted.size());
	addExtensions(Wanted, extensions, wantednames, enabled);

	// reflex (gfx.reflex, and with the frame generation of dlss, which takes it for granted): the sleep of the driver before the
	// simulation of a frame and the markers of the frame, with the ids of the presents the markers are for
	VkPhysicalDevicePresentIdFeaturesKHR presentid{};
	presentid.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PRESENT_ID_FEATURES_KHR;
	m_low_latency = false;
	if ((Global.gfx_reflex > 0) || (Global.gfx_framegeneration > 1))
	{
		addLowLatency(extensions, presentid);
	}
	if (Global.GfxFsr())
	{
		addFsrFeatures(m_queried, enabled);
	}

	// the ray traced reflections, asked for in eu07.ini (gfx.raytracing), where the device has what they need
	VkPhysicalDeviceAccelerationStructureFeaturesKHR acceleration{};
	acceleration.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR;
	VkPhysicalDeviceRayQueryFeaturesKHR rayquery{};
	rayquery.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_QUERY_FEATURES_KHR;
	if (m_capabilities.indexed_images)
	{
		enabled.v12.shaderSampledImageArrayNonUniformIndexing = VK_TRUE;
	}
	m_raytracing = Global.gfx_raytracing && m_capabilities.rays.query;
	if (m_raytracing)
	{
		extensions.push_back(VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME);
		extensions.push_back(VK_KHR_RAY_QUERY_EXTENSION_NAME);
		extensions.push_back(VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME);
		enabled.v12.bufferDeviceAddress = VK_TRUE;
		enabled.v12.runtimeDescriptorArray = VK_TRUE;
		enabled.v12.descriptorBindingPartiallyBound = VK_TRUE;
		enabled.v12.descriptorBindingVariableDescriptorCount = VK_TRUE;
		enabled.v12.shaderSampledImageArrayNonUniformIndexing = VK_TRUE;
		acceleration.accelerationStructure = VK_TRUE;
		rayquery.rayQuery = VK_TRUE;
		acceleration.pNext = &rayquery;
		enabled.v14.pNext = &acceleration;
	}
	else if (Global.gfx_raytracing)
	{
		log_info("gfx.raytracing: " + m_capabilities.device_name + " has no ray queries (or not what they need), the reflections keep to the screen and the environment map");
	}

	// what the report of a lost device can tell: the passes the gpu got to (checkpoints of nvidia, gfx.vulkan.checkpoints) and what the
	// driver knows of the fault. neither costs anything until the device is lost, but for the few checkpoints of a frame
	VkPhysicalDeviceFaultFeaturesEXT fault{};
	fault.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FAULT_FEATURES_EXT;
	m_checkpoints = false;
	m_device_fault = false;
	addFaultReport(extensions, fault);

	VkDeviceCreateInfo create{};
	create.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
	// the chain: the fault report, the present ids, the features always asked for
	create.pNext = enabled.head();
	fault.pNext = enabled.head();
	if (m_low_latency)
	{
		presentid.presentId = VK_TRUE;
		presentid.pNext = enabled.head();
		create.pNext = &presentid;
		fault.pNext = &presentid;
	}
	if (m_device_fault)
	{
		create.pNext = &fault;
	}
	create.queueCreateInfoCount = static_cast<std::uint32_t>(queues.size());
	create.pQueueCreateInfos = queues.data();
	create.enabledExtensionCount = static_cast<std::uint32_t>(extensions.size());
	create.ppEnabledExtensionNames = extensions.data();

	if (auto const result{vkCreateDevice(m_physical, &create, nullptr, &m_device)}; result != VK_SUCCESS)
	{
		m_device = VK_NULL_HANDLE;
		Reason = std::string("vkCreateDevice failed with ") + result_string(result);
		return false;
	}
	// the functions of the device straight from the driver, without the dispatch of the loader
	volkLoadDevice(m_device);

	vkGetDeviceQueue(m_device, m_families.graphics, 0, &m_graphics_queue);
	vkGetDeviceQueue(m_device, m_families.compute, 0, &m_compute_queue);

	Instance.set_object_name(m_device, VK_OBJECT_TYPE_DEVICE, reinterpret_cast<std::uint64_t>(m_device), "eu07 device");
	Instance.set_object_name(m_device, VK_OBJECT_TYPE_QUEUE, reinterpret_cast<std::uint64_t>(m_graphics_queue), "graphics queue");

	logCreated();
	return true;
}

std::string device::fault_report() const
{
	if ((false == m_device_fault) || (m_device == VK_NULL_HANDLE) || (vkGetDeviceFaultInfoEXT == nullptr))
	{
		return {};
	}
	VkDeviceFaultCountsEXT counts{};
	counts.sType = VK_STRUCTURE_TYPE_DEVICE_FAULT_COUNTS_EXT;
	auto result{vkGetDeviceFaultInfoEXT(m_device, &counts, nullptr)};
	if (result != VK_SUCCESS)
	{
		return std::string("the fault info of the driver: vkGetDeviceFaultInfoEXT failed with ") + result_string(result);
	}
	std::vector<VkDeviceFaultAddressInfoEXT> addresses(counts.addressInfoCount);
	std::vector<VkDeviceFaultVendorInfoEXT> vendor(counts.vendorInfoCount);
	counts.vendorBinarySize = 0;
	VkDeviceFaultInfoEXT info{};
	info.sType = VK_STRUCTURE_TYPE_DEVICE_FAULT_INFO_EXT;
	info.pAddressInfos = (addresses.empty() ? nullptr : addresses.data());
	info.pVendorInfos = (vendor.empty() ? nullptr : vendor.data());
	result = vkGetDeviceFaultInfoEXT(m_device, &counts, &info);
	if ((result != VK_SUCCESS) && (result != VK_INCOMPLETE))
	{
		return std::string("the fault info of the driver: vkGetDeviceFaultInfoEXT failed with ") + result_string(result);
	}
	addresses.resize(std::min<std::size_t>(addresses.size(), counts.addressInfoCount));
	vendor.resize(std::min<std::size_t>(vendor.size(), counts.vendorInfoCount));
	std::string report{std::string("the fault info of the driver: \"") + info.description + "\""};
	for (auto const &address : addresses)
	{
		// the address is known to the precision (a power of two): the fault is within the aligned range of that size around it
		auto const precision{std::max<VkDeviceSize>(address.addressPrecision, 1)};
		auto const lower{address.reportedAddress & ~(precision - 1)};
		report += std::string("; ") + fault_address_type(address.addressType) + " at " + hex(address.reportedAddress);
		if (precision > 1)
		{
			report += " (" + hex(lower) + " to " + hex(lower + precision - 1) + ")";
		}
		// what the memory there is, for the reads and writes (not the addresses of the code of the shaders)
		if ((address.addressType == VK_DEVICE_FAULT_ADDRESS_TYPE_READ_INVALID_EXT) || (address.addressType == VK_DEVICE_FAULT_ADDRESS_TYPE_WRITE_INVALID_EXT))
		{
			if (auto const holder{address_registry::describe(lower, lower + precision - 1)}; false == holder.empty())
			{
				report += ": " + holder;
			}
		}
	}
	for (auto const &entry : vendor)
	{
		report += std::string("; vendor: \"") + entry.description + "\" code " + hex(entry.vendorFaultCode) + " data " + hex(entry.vendorFaultData);
	}
	if (addresses.empty() && vendor.empty())
	{
		report += " (no addresses: more likely a gpu which hung, a shader which didn't end, than one which read or wrote where it shouldn't)";
	}
	return report;
}

void device::destroy()
{
	if (m_device != VK_NULL_HANDLE)
	{
		vkDestroyDevice(m_device, nullptr);
		m_device = VK_NULL_HANDLE;
	}
	m_graphics_queue = VK_NULL_HANDLE;
	m_compute_queue = VK_NULL_HANDLE;
}

} // namespace vk14
