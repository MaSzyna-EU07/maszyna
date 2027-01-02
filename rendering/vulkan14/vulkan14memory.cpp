/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14memory.h"
#include "rendering/vulkan14/vulkan14commands.h"
#include "rendering/vulkan14/vulkan14instance.h"
#include "rendering/vulkan14/vulkan14device.h"

#ifdef __APPLE__
#include <vulkan/vulkan_metal.h>
#endif

#include <algorithm>
#include <format>
#include <functional>
#include <memory>
#include <utility>

namespace vk14
{

// address registry

namespace address_registry
{

namespace
{

struct entry
{
	VkDeviceAddress address{0}; // of a buffer; 0 for an image, placed by its memory and offset
	VkDeviceMemory memory{VK_NULL_HANDLE};
	VkDeviceSize offset{0};
	VkDeviceSize size{0};
	std::string name;
	bool image{false};
	bool dedicated{false}; // an image in memory of its own, which has no device address: it isn't placed
	std::chrono::steady_clock::time_point freed{};
};

struct registry
{
	std::atomic<bool> enabled{false};
	std::mutex mutex;
	// by the handle of the buffer or the image
	std::unordered_map<std::uint64_t, entry> live;
	// the last ones let go, the oldest first
	std::deque<entry> freed;
};
registry g_registry; // no static of a function: the resources let go at the end of the program are noted as well
std::size_t constexpr freed_kept{16384};

void add(std::uint64_t const Handle, entry &&Entry)
{
	std::scoped_lock lock(g_registry.mutex);
	g_registry.live[Handle] = std::move(Entry);
}

// called by the destructors of buffers and images, so it lets no exception out: the registry only serves the report after
// a device loss, and a resource it fails to move to the freed ones mustn't stop the resource from being released
void remove(std::uint64_t const Handle) noexcept
{
	try
	{
		std::scoped_lock lock(g_registry.mutex);
		auto const lookup{g_registry.live.find(Handle)};
		if (lookup == g_registry.live.end())
		{
			return;
		}
		lookup->second.freed = std::chrono::steady_clock::now();
		g_registry.freed.push_back(std::move(lookup->second));
		g_registry.live.erase(lookup);
		if (g_registry.freed.size() > freed_kept)
		{
			g_registry.freed.pop_front();
		}
	}
	catch (std::exception const &)
	{
		// the entry stays among the live ones, which the report can live with
	}
}

std::string hex(std::uint64_t const Value)
{
	return std::format("0x{:x}", Value);
}

std::string bytes(VkDeviceSize const Size)
{
	if (Size >= 1024 * 1024)
		return std::format("{} MiB", Size / (1024 * 1024));
	if (Size >= 1024)
		return std::format("{} KiB", Size / 1024);
	return std::format("{} B", Size);
}

// the addresses of the blocks of memory
using block_addresses = std::unordered_map<VkDeviceMemory, VkDeviceAddress>;

// a report, and what it's about: the addresses from Lower to Upper
struct address_report
{
	VkDeviceAddress lower;
	VkDeviceAddress upper;
	block_addresses const &blocks;
	std::chrono::steady_clock::time_point now;
	std::string text;

	void note(std::string const &Text)
	{
		text += (text.empty() ? "" : ", ") + Text;
	}
};

// the live resources nearest to the addresses reported, which hold none of them
struct address_neighbours
{
	entry const *below{nullptr};
	entry const *above{nullptr};
	VkDeviceAddress belowend{0};
	VkDeviceAddress abovestart{0};

	// a resource which holds none of the addresses, from Address to End
	void note(entry const &Item, VkDeviceAddress const Address, VkDeviceAddress const End, address_report const &Report)
	{
		if ((End <= Report.lower) && ((below == nullptr) || (End > belowend)))
		{
			below = &Item;
			belowend = End;
		}
		if ((Address > Report.upper) && ((above == nullptr) || (Address < abovestart)))
		{
			above = &Item;
			abovestart = Address;
		}
	}
};

VkDeviceAddress placed(entry const &Item, block_addresses const &blocks)
{
	if (Item.address != 0)
	{
		return Item.address;
	}
	auto const block{blocks.find(Item.memory)};
	return (block != blocks.end() ? block->second + Item.offset : 0);
}

std::string label(entry const &Item, VkDeviceAddress const Address)
{
	return std::string(Item.image ? "image" : "buffer") + " \"" + Item.name + "\" (" + hex(Address) + ", " + bytes(Item.size) + ")";
}

// what holds the addresses. returns: how many do
std::size_t noteHolders(address_report &Report, address_neighbours &Neighbours)
{
	std::size_t holders{0};
	for (auto const &[handle, item] : g_registry.live)
	{
		auto const address{placed(item, Report.blocks)};
		if (address == 0)
		{
			continue;
		}
		auto const end{address + item.size};
		if ((address <= Report.upper) && (end > Report.lower))
		{
			if (++holders <= 4)
			{
				Report.note(std::format("in the {} at its byte {}", label(item, address), Report.lower > address ? Report.lower - address : 0));
			}
			continue;
		}
		Neighbours.note(item, address, end, Report);
	}
	return holders;
}

// what was let go there not long ago, the last ones first. returns: how many of them are told of
std::size_t noteFreed(address_report &Report)
{
	std::size_t freed{0};
	for (auto it = g_registry.freed.rbegin(); it != g_registry.freed.rend(); ++it)
	{
		if (freed >= 4)
			break;
		auto const address{placed(*it, Report.blocks)};
		if ((address != 0) && (address <= Report.upper) && (address + it->size > Report.lower))
		{
			++freed;
			auto const ago{std::chrono::duration<double, std::milli>(Report.now - it->freed).count()};
			Report.note(std::format("in the {} let go {} ms ago", label(*it, address), static_cast<long long>(ago)));
		}
	}
	return freed;
}

// the images in memory of their own aren't placed: those let go just before may be what the address was
void noteDedicated(address_report &Report)
{
	std::string recent;
	std::size_t count{0};
	for (auto it = g_registry.freed.rbegin(); it != g_registry.freed.rend(); ++it)
	{
		auto const ago{std::chrono::duration<double, std::milli>(Report.now - it->freed).count()};
		if (ago > 5000.0)
		{
			break;
		}
		if (it->dedicated)
		{
			++count;
			if (count <= 8)
			{
				recent += std::format("{}\"{}\" ({}, {} ms ago)", recent.empty() ? "" : ", ", it->name, bytes(it->size), static_cast<long long>(ago));
			}
		}
	}
	std::size_t live{0};
	for (auto const &[handle, item] : g_registry.live)
	{
		live += (item.dedicated ? 1 : 0);
	}
	Report.note(std::format("{} images in memory of their own aren't placed; let go of them in the last 5 s: {}", live, recent.empty() ? std::string("none") : recent));
}

// an index below zero of a buffer read through a descriptor wraps around the 32 bits of the offset, to almost 4 GiB past its
// start: what is there 4 GiB lower is the buffer read. Wrap: those 4 GiB
void noteWrapped(address_report &Report, VkDeviceAddress const wrap)
{
	auto const lower{Report.lower - wrap};
	auto const upper{Report.upper - wrap};
	entry const *holder{nullptr};
	entry const *next{nullptr};
	VkDeviceAddress holderstart{0};
	VkDeviceAddress nextstart{0};
	for (auto const &[handle, item] : g_registry.live)
	{
		auto const address{placed(item, Report.blocks)};
		if (address == 0)
		{
			continue;
		}
		if ((address <= upper) && (address + item.size > lower))
		{
			holder = &item;
			holderstart = address;
			break;
		}
		if ((address > upper) && ((next == nullptr) || (address < nextstart)))
		{
			next = &item;
			nextstart = address;
		}
	}
	if (holder != nullptr)
	{
		Report.note(std::format("4 GiB lower (an offset wrapped around 32 bits) in the {} at its byte {}", label(*holder, holderstart), lower > holderstart ? lower - holderstart : 0));
	}
	else if (next != nullptr)
	{
		Report.note("4 GiB lower (an index below zero wrapped around 32 bits?) " + bytes(nextstart - upper) + " before the " + label(*next, nextstart));
	}
}

} // namespace

void enable(bool const Enabled)
{
	std::scoped_lock lock(g_registry.mutex);
	g_registry.enabled = Enabled;
	g_registry.live.clear();
	g_registry.freed.clear();
}

bool enabled()
{
	return g_registry.enabled;
}

std::string describe(VkDeviceAddress const Lower, VkDeviceAddress const Upper)
{
	if (false == g_registry.enabled)
	{
		return {};
	}
	std::scoped_lock lock(g_registry.mutex);
	// the addresses of the blocks of memory, from the buffers in them: an image is at the address of its block and its offset
	block_addresses blocks;
	for (auto const &[handle, item] : g_registry.live)
	{
		if ((item.address != 0) && (item.memory != VK_NULL_HANDLE) && (item.address >= item.offset))
		{
			blocks.emplace(item.memory, item.address - item.offset);
		}
	}
	auto const now{std::chrono::steady_clock::now()};
	address_report report{.lower = Lower, .upper = Upper, .blocks = blocks, .now = now};
	address_neighbours neighbours;
	auto const holders{noteHolders(report, neighbours)};
	auto const freed{noteFreed(report)};
	if (holders == 0)
	{
		if (neighbours.below != nullptr)
		{
			report.note(bytes(Lower - neighbours.belowend) + " past the end of the " + label(*neighbours.below, neighbours.belowend - neighbours.below->size));
		}
		if (neighbours.above != nullptr)
		{
			report.note(bytes(neighbours.abovestart - Upper) + " before the " + label(*neighbours.above, neighbours.abovestart));
		}
		if (freed == 0)
		{
			noteDedicated(report);
		}
	}
	if (auto constexpr wrap{VkDeviceAddress{1} << 32}; (holders == 0) && (Lower >= wrap))
	{
		noteWrapped(report, wrap);
	}
	return (report.text.empty() ? std::string("in nothing known") : report.text);
}

// the device address of the memory of an image, or of a buffer without an address of its own, in a block of the allocator: a buffer
// bound to the same memory tells it, and goes. 0 where that can't be (the memory type or the alignment doesn't take a buffer)
VkDeviceAddress memory_address(VmaAllocator const Allocator, VkDevice const Device, VmaAllocation const Allocation, VmaAllocationInfo const &Allocated)
{
	VkBufferCreateInfo info{};
	info.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
	info.size = Allocated.size;
	info.usage = VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT;
	info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
	VkBuffer probe{VK_NULL_HANDLE};
	if (vkCreateBuffer(Device, &info, nullptr, &probe) != VK_SUCCESS)
	{
		return 0;
	}
	VkDeviceAddress address{0};
	VkMemoryRequirements requirements{};
	vkGetBufferMemoryRequirements(Device, probe, &requirements);
	if (((requirements.memoryTypeBits & (1u << Allocated.memoryType)) != 0) && (requirements.alignment > 0) && ((Allocated.offset % requirements.alignment) == 0) && (requirements.size <= Allocated.size) &&
	    (vmaBindBufferMemory2(Allocator, Allocation, 0, probe, nullptr) == VK_SUCCESS))
	{
		VkBufferDeviceAddressInfo addressinfo{};
		addressinfo.sType = VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO;
		addressinfo.buffer = probe;
		address = vkGetBufferDeviceAddress(Device, &addressinfo);
	}
	vkDestroyBuffer(Device, probe, nullptr);
	return address;
}

} // namespace address_registry

// the uses of the memory

std::string_view MemoryUseOf(std::string_view const Name, std::string_view const Group)
{
	if (false == Group.empty())
	{
		return Group;
	}
	auto const end{Name.find_last_not_of("0123456789 ")};
	return (end == std::string_view::npos ? std::string_view{"unnamed"} : Name.substr(0, end + 1));
}

void MemoryCount::Release() noexcept
{
	if (tally != nullptr)
	{
		tally->bytes -= bytes;
		--tally->count;
	}
	tally = nullptr;
	bytes = 0;
}

void MemoryCount::CountUpload(VkDeviceSize const Bytes) const noexcept
{
	if (tally != nullptr)
	{
		tally->uploaded += Bytes;
	}
}

// allocator

allocator::~allocator()
{
	destroy();
}

bool allocator::create(instance const &Instance, device const &Device, std::string &Reason)
{
	VmaAllocatorCreateInfo info{};
	info.vulkanApiVersion = VK_API_VERSION_1_4;
	info.instance = Instance.handle();
	info.physicalDevice = Device.physical();
	info.device = Device.handle();
	info.flags = VMA_ALLOCATOR_CREATE_KHR_MAINTENANCE5_BIT;
	if (Device.memory_budget_enabled())
	{
		info.flags |= VMA_ALLOCATOR_CREATE_EXT_MEMORY_BUDGET_BIT;
	}
	if (Device.raytracing_enabled())
	{
		// the acceleration structures are built from the device addresses of the buffers
		info.flags |= VMA_ALLOCATOR_CREATE_BUFFER_DEVICE_ADDRESS_BIT;
	}
	// the addresses of the buffers and the images for the report of a lost device, where the driver tells where the gpu went wrong
	address_registry::enable(Device.fault_enabled() && Device.raytracing_enabled());
	// blocks of 16 MiB, not the 256 of the allocator: a block stays as long as anything is in it, and the free space of the large ones
	// came to a seventh of the memory of the game. what is larger than half a block gets memory of its own
	info.preferredLargeHeapBlockSize = VkDeviceSize{16} << 20;
	// the functions as volk loaded them
	VmaVulkanFunctions functions{};
	if (!VK14_VERIFY(vmaImportVulkanFunctionsFromVolk(&info, &functions)))
	{
		Reason = "the functions of the memory allocator can't be loaded";
		return false;
	}
	info.pVulkanFunctions = &functions;
	if (!VK14_VERIFY(vmaCreateAllocator(&info, &m_allocator)))
	{
		m_allocator = VK_NULL_HANDLE;
		Reason = "the memory allocator can't be made";
		return false;
	}
	m_device = Device.handle();
	if (Device.raytracing_enabled())
	{
		makeBriefPool();
	}

	VkPhysicalDeviceMemoryProperties memory{};
	vkGetPhysicalDeviceMemoryProperties(Device.physical(), &memory);
	m_heapcount = memory.memoryHeapCount;
	m_deviceheaps.assign(m_heapcount, false);
	for (std::uint32_t i = 0; i < m_heapcount; ++i)
	{
		m_deviceheaps[i] = ((memory.memoryHeaps[i].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT) != 0);
	}
	for (std::uint32_t i = 0; i < m_heapcount; ++i)
	{
		if (m_deviceheaps[i] && ((false == m_deviceheaps[largestHeap]) || (memory.memoryHeaps[i].size > memory.memoryHeaps[largestHeap].size)))
		{
			largestHeap = i;
		}
	}
	deviceTypes.assign(memory.memoryTypeCount, false);
	for (std::uint32_t i = 0; i < memory.memoryTypeCount; ++i)
	{
		deviceTypes[i] = ((memory.memoryTypes[i].propertyFlags & VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT) != 0);
	}
	return true;
}

void allocator::destroy()
{
	if (m_allocator != VK_NULL_HANDLE)
	{
		vmaDestroyPool(m_allocator, briefPool);
		briefPool = VK_NULL_HANDLE;
		vmaDestroyAllocator(m_allocator);
		m_allocator = VK_NULL_HANDLE;
	}
	m_device = VK_NULL_HANDLE;
}

void allocator::makeBriefPool()
{
	VkBufferCreateInfo sample{};
	sample.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
	sample.size = 65536;
	// the usage of the buffers of the structures: the types of memory a buffer may be in are the same for the same usage only, and
	// the allocator doesn't compare them with the type of the pool
	sample.usage = VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT;
	VmaAllocationCreateInfo allocation{};
	allocation.usage = VMA_MEMORY_USAGE_AUTO_PREFER_DEVICE;
	VmaPoolCreateInfo pool{};
	pool.blockSize = VkDeviceSize{8} << 20;
	if ((vmaFindMemoryTypeIndexForBufferInfo(m_allocator, &sample, &allocation, &pool.memoryTypeIndex) != VK_SUCCESS) || (vmaCreatePool(m_allocator, &pool, &briefPool) != VK_SUCCESS))
	{
		briefPool = VK_NULL_HANDLE;
	}
}

void allocator::share_between(std::uint32_t const First, std::uint32_t const Second)
{
	m_shared = {First, Second};
}

VkSharingMode allocator::sharing(bool const Shared, std::uint32_t &Count, std::uint32_t const *&Families) const
{
	Count = 0;
	Families = nullptr;
	if ((false == Shared) || (m_shared[0] == VK_QUEUE_FAMILY_IGNORED) || (m_shared[1] == VK_QUEUE_FAMILY_IGNORED) || (m_shared[0] == m_shared[1]))
	{
		return VK_SHARING_MODE_EXCLUSIVE;
	}
	Count = 2;
	Families = m_shared.data();
	return VK_SHARING_MODE_CONCURRENT;
}

void allocator::budget(VkDeviceSize &Usage, VkDeviceSize &Budget) const
{
	auto const summed{Heaps()};
	Usage = summed.usage;
	Budget = summed.budget;
}

MemoryHeaps allocator::Heaps() const
{
	MemoryHeaps result;
	if (m_allocator == VK_NULL_HANDLE)
	{
		return result;
	}
	std::vector<VmaBudget> budgets(m_heapcount);
	vmaGetHeapBudgets(m_allocator, budgets.data());
	for (std::uint32_t i = 0; i < m_heapcount; ++i)
	{
		if (false == m_deviceheaps[i])
		{
			continue;
		}
		result.usage += budgets[i].usage;
		result.budget += budgets[i].budget;
		result.blocks += budgets[i].statistics.blockBytes;
		result.allocations += budgets[i].statistics.allocationBytes;
	}
	return result;
}

gfx::DeviceMemory allocator::LargestHeap() const
{
	if (m_allocator == VK_NULL_HANDLE)
	{
		return {};
	}
	// a new frame for the allocator, which has it ask the driver again: otherwise it only counts its own allocations for a while, and
	// what the other programs take isn't seen
	vmaSetCurrentFrameIndex(m_allocator, ++budgetQueries);
	std::vector<VmaBudget> budgets(m_heapcount);
	vmaGetHeapBudgets(m_allocator, budgets.data());
	auto const &heap{budgets[largestHeap]};
	auto const freeInBlocks{heap.statistics.blockBytes - std::min(heap.statistics.allocationBytes, heap.statistics.blockBytes)};
	return {heap.usage - std::min(freeInBlocks, heap.usage), heap.budget};
}

std::vector<MemoryUse> allocator::Uses() const
{
	std::vector<MemoryUse> result;
	{
		std::scoped_lock lock(tallyMutex);
		result.reserve(tallies.size());
		for (auto const &tally : tallies)
		{
			if (auto const count{tally.count.load()}; count > 0)
			{
				result.emplace_back(tally.group, tally.bytes.load(), count, tally.uploaded.load());
			}
		}
	}
	std::ranges::sort(result, std::ranges::greater{}, &MemoryUse::bytes);
	return result;
}

MemoryCount allocator::Count(std::string_view const Group, std::uint32_t const Memorytype, VkDeviceSize const Bytes) const
{
	if ((Memorytype >= deviceTypes.size()) || (false == deviceTypes[Memorytype]))
	{
		return {};
	}
	std::string group{Group};
	std::scoped_lock lock(tallyMutex);
	auto lookup{tallyGroups.find(group)};
	if (lookup == tallyGroups.end())
	{
		auto &made{tallies.emplace_back(group)};
		lookup = tallyGroups.try_emplace(std::move(group), &made).first;
	}
	auto *tally{lookup->second};
	tally->bytes += Bytes;
	++tally->count;
	return {tally, Bytes};
}

// buffer

buffer::buffer(buffer &&Other) noexcept
{
	*this = std::move(Other);
}

buffer &buffer::operator=(buffer &&Other) noexcept
{
	if (this != &Other)
	{
		destroy();
		std::swap(m_allocator, Other.m_allocator);
		std::swap(m_buffer, Other.m_buffer);
		std::swap(m_allocation, Other.m_allocation);
		std::swap(m_size, Other.m_size);
		std::swap(m_mapped, Other.m_mapped);
		std::swap(m_address, Other.m_address);
		std::swap(counted, Other.counted);
	}
	return *this;
}

buffer::~buffer()
{
	destroy();
}

bool buffer::create(allocator const &Allocator, VkDeviceSize Size, VkBufferUsageFlags Usage, memory_kind Kind, std::string const &Name, bool const Shared)
{
	destroy();

	VkBufferCreateInfo info{};
	info.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
	info.size = std::max<VkDeviceSize>(Size, 4);
	info.usage = Usage;
	info.sharingMode = Allocator.sharing(Shared, info.queueFamilyIndexCount, info.pQueueFamilyIndices);

	VmaAllocationCreateInfo allocation{};
	allocation.usage = VMA_MEMORY_USAGE_AUTO;
	using enum memory_kind;
	switch (Kind)
	{
	case brief:
		allocation.pool = Allocator.BriefPool();
		[[fallthrough]];
	case device:
		allocation.usage = VMA_MEMORY_USAGE_AUTO_PREFER_DEVICE;
		break;
	case upload:
		allocation.flags = VMA_ALLOCATION_CREATE_HOST_ACCESS_SEQUENTIAL_WRITE_BIT | VMA_ALLOCATION_CREATE_MAPPED_BIT;
		// a staging buffer, only copied from, goes to the memory of the host: without resizable bar the device memory the host sees
		// is a window of a few hundred megabytes, which the buffers the gpu reads in every frame need. the allocator would put such a
		// buffer there by itself only with an address (it has none, see below), but this doesn't leave it to its heuristics
		if ((Usage & ~VkBufferUsageFlags{VK_BUFFER_USAGE_TRANSFER_SRC_BIT}) == 0)
		{
			allocation.usage = VMA_MEMORY_USAGE_AUTO_PREFER_HOST;
		}
		break;
	case readback:
		allocation.flags = VMA_ALLOCATION_CREATE_HOST_ACCESS_RANDOM_BIT | VMA_ALLOCATION_CREATE_MAPPED_BIT;
		break;
	}

	VmaAllocationInfo allocated{};
	auto const registered{address_registry::enabled()};
	// a buffer only copied from and to (a staging buffer, a readback one) gets no address of its own: with one the allocator counts
	// it as read by the shaders and puts it in the memory of the device the cpu can write to. its address in the registry is that of
	// its memory, as an image's
	if (auto const copied{(Usage & ~VkBufferUsageFlags{VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT}) == 0}; registered && (false == copied))
	{
		// every other buffer has its address, so the report of a lost device can tell which one the gpu went wrong in
		info.usage |= VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT;
	}
	result = vmaCreateBuffer(Allocator.handle(), &info, &allocation, &m_buffer, &m_allocation, &allocated);
	if ((result != VK_SUCCESS) && (allocation.pool != VK_NULL_HANDLE))
	{
		// larger than the blocks of the pool
		allocation.pool = VK_NULL_HANDLE;
		result = vmaCreateBuffer(Allocator.handle(), &info, &allocation, &m_buffer, &m_allocation, &allocated);
	}
	if (false == verify_result(result, "vmaCreateBuffer"))
	{
		m_buffer = VK_NULL_HANDLE;
		m_allocation = VK_NULL_HANDLE;
		return false;
	}
	if ((info.usage & VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT) != 0)
	{
		// taken here for every buffer which has one, so address() only reads it
		VkBufferDeviceAddressInfo addressinfo{};
		addressinfo.sType = VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO;
		addressinfo.buffer = m_buffer;
		m_address = vkGetBufferDeviceAddress(Allocator.device_handle(), &addressinfo);
	}
	if (registered)
	{
		auto address{m_address};
		if (VmaAllocationInfo2 extended{}; address == 0)
		{
			vmaGetAllocationInfo2(Allocator.handle(), m_allocation, &extended);
			address = (extended.dedicatedMemory == VK_TRUE ? VkDeviceAddress{0} : address_registry::memory_address(Allocator.handle(), Allocator.device_handle(), m_allocation, allocated));
		}
		address_registry::add(handle_value(m_buffer), {address, allocated.deviceMemory, allocated.offset, info.size, Name.empty() ? std::string("unnamed") : Name, false, false, {}});
	}
	m_allocator = Allocator.handle();
	m_size = Size;
	m_mapped = static_cast<std::uint8_t *>(allocated.pMappedData);
	counted = Allocator.Count(MemoryUseOf(Name, {}), allocated.memoryType, allocated.size);
	name_object(Allocator.device_handle(), VK_OBJECT_TYPE_BUFFER, handle_value(m_buffer), Name);
	return true;
}

void buffer::destroy()
{
	if (m_buffer != VK_NULL_HANDLE)
	{
		if (address_registry::enabled())
		{
			address_registry::remove(handle_value(m_buffer));
		}
		vmaDestroyBuffer(m_allocator, m_buffer, m_allocation);
	}
	counted.Release();
	m_buffer = VK_NULL_HANDLE;
	m_allocation = VK_NULL_HANDLE;
	m_size = 0;
	m_mapped = nullptr;
	m_address = 0;
}

void buffer::flush(VkDeviceSize Offset, VkDeviceSize Size) const
{
	if ((m_allocation != VK_NULL_HANDLE) && (Size > 0))
	{
		// vma does nothing for coherent memory
		vmaFlushAllocation(m_allocator, m_allocation, Offset, Size);
	}
}

void buffer::invalidate(VkDeviceSize Offset, VkDeviceSize Size) const
{
	if ((m_allocation != VK_NULL_HANDLE) && (Size > 0))
	{
		vmaInvalidateAllocation(m_allocator, m_allocation, Offset, Size);
	}
}

// image

image::~image()
{
	destroy();
}

VkImageAspectFlags image::aspect() const
{
	switch (m_desc.format)
	{
	case VK_FORMAT_D16_UNORM:
	case VK_FORMAT_D32_SFLOAT:
	case VK_FORMAT_X8_D24_UNORM_PACK32:
		return VK_IMAGE_ASPECT_DEPTH_BIT;
	case VK_FORMAT_D24_UNORM_S8_UINT:
	case VK_FORMAT_D32_SFLOAT_S8_UINT:
	case VK_FORMAT_D16_UNORM_S8_UINT:
		return VK_IMAGE_ASPECT_DEPTH_BIT | VK_IMAGE_ASPECT_STENCIL_BIT;
	default:
		break;
	}
	return VK_IMAGE_ASPECT_COLOR_BIT;
}

namespace
{
// a texture of so many texels gets memory of its own: once it is released the card has it back at once, where in a block shared with
// others it stays taken as long as one of them lives. a few hundred of them at most, of the 4096 allocations any device allows
constexpr std::uint64_t ownMemoryTexels{2048 * 2048};
} // namespace

bool image::create(allocator const &Allocator, image_desc const &Desc, std::string const &Name, std::string_view const Group)
{
	destroy();
	m_desc = Desc;

	VkImageCreateInfo info{};
	info.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
	info.flags = Desc.flags;
	info.imageType = Desc.type;
	info.format = Desc.format;
	info.extent = Desc.extent;
	info.mipLevels = std::max(Desc.mips, 1u);
	info.arrayLayers = std::max(Desc.layers, 1u);
	info.samples = Desc.samples;
	info.tiling = VK_IMAGE_TILING_OPTIMAL;
	info.usage = Desc.usage;
	info.sharingMode = Allocator.sharing(Desc.shared, info.queueFamilyIndexCount, info.pQueueFamilyIndices);
	info.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
#ifdef __APPLE__
	VkExportMetalObjectCreateInfoEXT exported{};
	exported.sType = VK_STRUCTURE_TYPE_EXPORT_METAL_OBJECT_CREATE_INFO_EXT;
	exported.exportObjectType = VK_EXPORT_METAL_OBJECT_TYPE_METAL_TEXTURE_BIT_EXT;
	if (Desc.metal)
	{
		info.pNext = &exported;
	}
#endif

	VmaAllocationCreateInfo allocation{};
	allocation.usage = VMA_MEMORY_USAGE_AUTO_PREFER_DEVICE;
	if ((Group == "textures") && (static_cast<std::uint64_t>(Desc.extent.width) * Desc.extent.height >= ownMemoryTexels))
	{
		allocation.flags |= VMA_ALLOCATION_CREATE_DEDICATED_MEMORY_BIT;
	}
	VmaAllocationInfo allocated{};
	result = vmaCreateImage(Allocator.handle(), &info, &allocation, &m_image, &m_allocation, &allocated);
	if (false == verify_result(result, "vmaCreateImage"))
	{
		m_image = VK_NULL_HANDLE;
		m_allocation = VK_NULL_HANDLE;
		return false;
	}
	m_allocator = Allocator.handle();
	m_device = Allocator.device_handle();
	m_bytes = allocated.size;
	counted = Allocator.Count(MemoryUseOf(Name, Group), allocated.memoryType, allocated.size);
	if (address_registry::enabled())
	{
		// an image in a block of the allocator (the memory has device addresses there) is placed exactly; one in memory of its own isn't
		VmaAllocationInfo2 extended{};
		vmaGetAllocationInfo2(m_allocator, m_allocation, &extended);
		auto const dedicated{extended.dedicatedMemory == VK_TRUE};
		auto const address{dedicated ? VkDeviceAddress{0} : address_registry::memory_address(m_allocator, m_device, m_allocation, allocated)};
		address_registry::add(handle_value(m_image), {address, allocated.deviceMemory, allocated.offset, allocated.size, Name.empty() ? std::string("unnamed") : Name, true, dedicated, {}});
	}

	VkImageViewCreateInfo viewinfo{};
	viewinfo.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
	viewinfo.image = m_image;
	viewinfo.viewType = Desc.view_type;
	viewinfo.format = Desc.format;
	viewinfo.components = Desc.components;
	viewinfo.subresourceRange = {aspect(), 0, info.mipLevels, 0, info.arrayLayers};
	result = vkCreateImageView(m_device, &viewinfo, nullptr, &m_view);
	if (false == verify_result(result, "vkCreateImageView"))
	{
		m_view = VK_NULL_HANDLE;
		destroy();
		return false;
	}
	state = image_state{};
	name_object(m_device, VK_OBJECT_TYPE_IMAGE, handle_value(m_image), Name);
	name_object(m_device, VK_OBJECT_TYPE_IMAGE_VIEW, handle_value(m_view), Name);
	return true;
}

void image::destroy()
{
	if (m_view != VK_NULL_HANDLE)
	{
		vkDestroyImageView(m_device, m_view, nullptr);
	}
	if (m_image != VK_NULL_HANDLE)
	{
		if (address_registry::enabled())
		{
			address_registry::remove(handle_value(m_image));
		}
		vmaDestroyImage(m_allocator, m_image, m_allocation);
	}
	counted.Release();
	m_view = VK_NULL_HANDLE;
	m_image = VK_NULL_HANDLE;
	m_allocation = VK_NULL_HANDLE;
	m_bytes = 0;
	state = image_state{};
}

void transition(command_stream *Commands, image &Image, VkImageLayout Layout, VkPipelineStageFlags2 Stage, VkAccessFlags2 Access)
{
	auto const writes{VK_ACCESS_2_SHADER_WRITE_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT | VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT |
	                  VK_ACCESS_2_HOST_WRITE_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT};
	auto const &from{Image.state};
	// reads after reads in the same layout need nothing, unless they are in stages the barrier after the last write didn't wait
	// for: those wait for the stages which read the image already (which came after the write)
	if ((from.layout == Layout) && ((from.access & writes) == 0) && ((Access & writes) == 0))
	{
		if ((Stage & ~from.stage) != 0)
		{
			VkMemoryBarrier2 chain{};
			chain.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2;
			chain.srcStageMask = (from.stage != VK_PIPELINE_STAGE_2_NONE ? from.stage : VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT);
			chain.dstStageMask = Stage;
			chain.dstAccessMask = Access;
			VkDependencyInfo dependency{};
			dependency.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
			dependency.memoryBarrierCount = 1;
			dependency.pMemoryBarriers = &chain;
			Commands->pipeline_barrier2(&dependency);
		}
		Image.state.stage |= Stage;
		Image.state.access |= Access;
		return;
	}
	VkImageMemoryBarrier2 barrier{};
	barrier.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
	barrier.srcStageMask = (from.stage != VK_PIPELINE_STAGE_2_NONE ? from.stage : VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT);
	barrier.srcAccessMask = (from.access & writes);
	barrier.dstStageMask = Stage;
	barrier.dstAccessMask = Access;
	barrier.oldLayout = from.layout;
	barrier.newLayout = Layout;
	barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
	barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
	barrier.image = Image.handle();
	barrier.subresourceRange = {Image.aspect(), 0, VK_REMAINING_MIP_LEVELS, 0, VK_REMAINING_ARRAY_LAYERS};

	VkDependencyInfo dependency{};
	dependency.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
	dependency.imageMemoryBarrierCount = 1;
	dependency.pImageMemoryBarriers = &barrier;
	Commands->pipeline_barrier2(&dependency);

	Image.state = image_state{Layout, Stage, Access};
}

// deletion queue

void deletion_queue::push(std::uint64_t Value, std::function<void()> &&Deleter)
{
	std::scoped_lock lock(m_mutex);
	m_entries.emplace_back(Value, std::move(Deleter));
}

void deletion_queue::collect(std::uint64_t Completed)
{
	// the values only grow, so the queue is in their order (an object let go by another thread while the frame is made takes the
	// value of the frame too). the deleters run outside of the lock
	std::vector<std::function<void()>> deleters;
	{
		std::scoped_lock lock(m_mutex);
		while ((false == m_entries.empty()) && (m_entries.front().first <= Completed))
		{
			deleters.emplace_back(std::move(m_entries.front().second));
			m_entries.pop_front();
		}
	}
	for (auto const &deleter : deleters)
	{
		deleter();
	}
}

void deletion_queue::flush()
{
	std::deque<std::pair<std::uint64_t, std::function<void()>>> entries;
	{
		std::scoped_lock lock(m_mutex);
		entries.swap(m_entries);
	}
	for (auto const &[value, deleter] : entries)
	{
		deleter();
	}
}

// frame ring

namespace
{
// how large the part of a frame may grow (frame_ring::Grow())
constexpr VkDeviceSize largestPart{64 * 1024 * 1024};
} // namespace

bool frame_ring::create(allocator const &Allocator, VkDeviceSize SizePerFrame, std::uint32_t Frames, VkBufferUsageFlags Usage, std::string const &Name, VkDeviceSize Tail, bool const Shared)
{
	m_sizeperframe = SizePerFrame;
	m_base = 0;
	m_used = 0;
	description = {Frames, Usage, Name, Tail, Shared};
	overflowed = false;
	sizeLimit = std::max(SizePerFrame, largestPart);
	return m_buffer.create(Allocator, SizePerFrame * Frames + Tail, Usage, memory_kind::upload, Name, Shared) && (m_buffer.mapped() != nullptr);
}

void frame_ring::destroy()
{
	m_buffer.destroy();
	m_sizeperframe = 0;
	m_used = 0;
}

bool frame_ring::Grow(allocator const &Allocator, deletion_queue &Deletions, std::uint64_t const Value)
{
	std::scoped_lock lock(m_mutex);
	if ((false == std::exchange(overflowed, false)) || (m_sizeperframe >= sizeLimit))
	{
		return false;
	}
	auto const size{std::min(m_sizeperframe * 2, sizeLimit)};
	buffer larger;
	if ((false == larger.create(Allocator, size * description.frames + description.tail, description.usage, memory_kind::upload, description.name, description.shared)) || (larger.mapped() == nullptr))
	{
		log_warning(std::format("the ring of the {} stays at {} a frame: no memory for a larger one", description.name, memory_size_string(m_sizeperframe)));
		sizeLimit = m_sizeperframe;
		return false;
	}
	log_info(std::format("the ring of the {} was too small for a frame: {} instead of {} from now on", description.name, memory_size_string(size), memory_size_string(m_sizeperframe)));
	Deletions.push(Value, [old = std::make_shared<buffer>(std::move(m_buffer))]() { /* the frames sent before still read it */ });
	m_buffer = std::move(larger);
	m_sizeperframe = size;
	m_base = 0;
	m_used = 0;
	return true;
}

void frame_ring::begin_frame(std::uint32_t Frame)
{
	std::scoped_lock lock(m_mutex);
	m_base = m_sizeperframe * Frame;
	m_used = 0;
}

ring_slice frame_ring::allocate(VkDeviceSize Size, VkDeviceSize Alignment)
{
	std::scoped_lock lock(m_mutex);
	auto const alignment{std::max<VkDeviceSize>(Alignment, 4)};
	auto const offset{(m_used + alignment - 1) / alignment * alignment};
	if ((m_buffer.mapped() == nullptr) || (offset + Size > m_sizeperframe))
	{
		overflowed = true;
		return {};
	}
	m_used = offset + Size;
	ring_slice slice;
	slice.buffer = m_buffer.handle();
	slice.offset = m_base + offset;
	slice.size = Size;
	slice.data = m_buffer.mapped() + slice.offset;
	return slice;
}

void frame_ring::flush() const
{
	std::scoped_lock lock(m_mutex);
	m_buffer.flush(m_base, m_used);
}

void ring_cache::reset(frame_ring *const Ring, VkDeviceSize const Part)
{
	m_ring = Ring;
	m_partsize = Part;
	m_part = ring_slice{};
	m_used = 0;
}

VkDeviceSize ring_cache::next(VkDeviceSize const Alignment) const
{
	auto const alignment{std::max<VkDeviceSize>(Alignment, 4)};
	return (m_part.offset + m_used + alignment - 1) / alignment * alignment;
}

ring_slice ring_cache::allocate_before(VkDeviceSize const Size, VkDeviceSize const Alignment, VkDeviceSize const Base, VkDeviceSize const Limit)
{
	if (false == bool(m_part))
	{
		return {};
	}
	auto const offset{next(Alignment)};
	if ((offset < Base) || (offset + Size > m_part.offset + m_part.size) || (offset + Size > Limit))
	{
		return {};
	}
	m_used = offset + Size - m_part.offset;
	ring_slice slice;
	slice.buffer = m_part.buffer;
	slice.offset = offset;
	slice.size = Size;
	slice.data = m_part.data + (offset - m_part.offset);
	return slice;
}

ring_slice ring_cache::allocate(VkDeviceSize const Size, VkDeviceSize const Alignment)
{
	return allocate_after(Size, Alignment, 0);
}

ring_slice ring_cache::allocate_after(VkDeviceSize const Size, VkDeviceSize const Alignment, VkDeviceSize const Base)
{
	if (auto const slice{allocate_before(Size, Alignment, Base, std::numeric_limits<VkDeviceSize>::max())})
	{
		return slice;
	}
	if (m_ring == nullptr)
	{
		return {};
	}
	// the parts begin aligned for any of the slices
	auto const partalignment{std::max<VkDeviceSize>(Alignment, 256)};
	if (Size > m_partsize / 2)
	{
		// a large one gets a part of its own, the part held is kept for the small ones
		return m_ring->allocate(Size, partalignment);
	}
	m_part = m_ring->allocate(m_partsize, partalignment);
	m_used = 0;
	if (false == bool(m_part))
	{
		// the ring is nearly full: the rest of it in a part of the size of the slice
		m_part = m_ring->allocate(Size, partalignment);
		if (false == bool(m_part))
		{
			return {};
		}
	}
	return allocate_before(Size, Alignment, 0, std::numeric_limits<VkDeviceSize>::max());
}

} // namespace vk14
