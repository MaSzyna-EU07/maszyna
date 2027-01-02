/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the memory of the vulkan renderer: the allocator (VMA), buffers and images which give their memory back when they go, the
// ring each frame in flight streams its data through, the uploads of data to the gpu through staging buffers, and the queue
// of objects deleted once the gpu is done with the frames which used them (by the value of the timeline semaphore)

#pragma once

#include "rendering/vulkan14/vulkan14common.h"
#include "rendering/common/memorypressure.h"
#include "rendering/common/stringmap.h"

#include <atomic>
#include <deque>
#include <mutex>
#include <functional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>
#include <vk_mem_alloc.h>

namespace vk14
{

class instance;
class device;

// the device local memory the buffers and the images of one use hold: those made with the same name (without the number at its
// end) or in the same group. the allocator keeps these, the buffers and the images count themselves to them
struct MemoryTally
{
	explicit MemoryTally(std::string_view Group) : group{Group} {}
	std::string const group;
	std::atomic<VkDeviceSize> bytes{0};
	std::atomic<std::uint32_t> count{0};
	std::atomic<VkDeviceSize> uploaded{0}; // copied to them by the uploader since the start
};

// what a buffer or an image counted to the tally of its use, given back when it goes
struct MemoryCount
{
	MemoryTally *tally{nullptr}; // null where the memory isn't device local
	VkDeviceSize bytes{0};
	void Release() noexcept;
	void CountUpload(VkDeviceSize Bytes) const noexcept;
};

// a use of the device local memory as allocator::Uses() gives it
struct MemoryUse
{
	std::string group;
	VkDeviceSize bytes{0};
	std::uint32_t count{0};
	VkDeviceSize uploaded{0};
};

// the heaps which are local to the device, summed up, bytes
struct MemoryHeaps
{
	VkDeviceSize usage{0}; // used by the process, as the driver tells it (the allocator's blocks, the swapchain, the driver's own)
	VkDeviceSize budget{0}; // what the driver gives the process
	VkDeviceSize blocks{0}; // the blocks of memory the allocator holds
	VkDeviceSize allocations{0}; // what its buffers and images take of these
};

// the use a buffer or an image named Name counts to: Group, or where none is given, Name without the number at its end ("shadow
// cascade 2" counts to "shadow cascade")
std::string_view MemoryUseOf(std::string_view Name, std::string_view Group);

// the allocator of the device memory
class allocator
{
  public:
	allocator() = default;
	allocator(allocator const &) = delete;
	allocator &operator=(allocator const &) = delete;
	~allocator();

	bool create(instance const &Instance, device const &Device, std::string &Reason);
	void destroy();

	VmaAllocator handle() const
	{
		return m_allocator;
	}
	VkDevice device_handle() const
	{
		return m_device;
	}
	// device memory used and the budget of the heaps which are local to the device, bytes
	void budget(VkDeviceSize &Usage, VkDeviceSize &Budget) const;
	// the same with what the allocator holds of the memory
	MemoryHeaps Heaps() const;
	// the largest heap which is local to the device, with the budget as it is now. the free space in the blocks of the allocator doesn't
	// count as used: what is made next goes there. (without resizable bar the summed ones above hold the window of the host too)
	gfx::DeviceMemory LargestHeap() const;
	// the device local memory held by the buffers and the images by their uses, the largest first
	std::vector<MemoryUse> Uses() const;
	// counts an allocation of Bytes in memory of the type Memorytype to the use Group, where that memory is device local. any thread
	MemoryCount Count(std::string_view Group, std::uint32_t Memorytype, VkDeviceSize Bytes) const;
	// the buffers and images made shared from now on are used by the queues of both families without transfers of their ownership
	// (VK_SHARING_MODE_CONCURRENT, the async compute of M6); nothing changes when the families are the same
	void share_between(std::uint32_t First, std::uint32_t Second);
	// the sharing of a buffer or an image made shared: the mode, and the families of the concurrent one (two of them)
	VkSharingMode sharing(bool Shared, std::uint32_t &Count, std::uint32_t const *&Families) const;
	// the blocks of memory_kind::brief, for the ray tracing structures; VK_NULL_HANDLE: none of their own
	VmaPool BriefPool() const
	{
		return briefPool;
	}

  private:
	void makeBriefPool();

	VmaAllocator m_allocator{VK_NULL_HANDLE};
	VmaPool briefPool{VK_NULL_HANDLE};
	VkDevice m_device{VK_NULL_HANDLE};
	std::array<std::uint32_t, 2> m_shared{VK_QUEUE_FAMILY_IGNORED, VK_QUEUE_FAMILY_IGNORED};
	std::uint32_t m_heapcount{0};
	std::vector<bool> m_deviceheaps;
	std::vector<bool> deviceTypes; // the memory types which are device local
	std::uint32_t largestHeap{0}; // of the device local ones
	mutable std::atomic<std::uint32_t> budgetQueries{0};
	// the tallies of the uses, in a deque where they stay in place as it grows (the buffers and the images point at them). counting
	// doesn't change what the allocator does, so it's done by the const allocator the buffers and the images are made with
	mutable std::mutex tallyMutex;
	mutable std::deque<MemoryTally> tallies;
	mutable gfx::string_map<MemoryTally *> tallyGroups;
};

// what the memory of the gpu holds by its device addresses, for the report of a lost device (device::fault_report()): the buffers, all
// made with device addresses while it's on, and the images, placed by the addresses of the buffers in the same blocks of memory (an
// image in a block of its own isn't placed). those let go not long ago are kept too. on with the fault info of the driver and the
// device addresses of the ray tracing
namespace address_registry
{
void enable(bool Enabled);
bool enabled();
// what holds the addresses Lower to Upper the gpu went wrong at, or what is next to them
std::string describe(VkDeviceAddress Lower, VkDeviceAddress Upper);
} // namespace address_registry

// where the memory of a buffer is
enum class memory_kind
{
	device, // device local, filled by copies
	brief, // the same, for what goes again within a few frames: in blocks of its own, which empty and go back to the card
	upload, // seen by the cpu, written in order (staging, streamed data); device local where the device has such memory
	readback // seen by the cpu, cached, for the data read back from the gpu
};

class buffer
{
  public:
	buffer() = default;
	buffer(buffer const &) = delete;
	buffer &operator=(buffer const &) = delete;
	buffer(buffer &&Other) noexcept;
	buffer &operator=(buffer &&Other) noexcept;
	~buffer();

	// Shared: used by the queues of the families the allocator shares between (allocator::share_between())
	bool create(allocator const &Allocator, VkDeviceSize Size, VkBufferUsageFlags Usage, memory_kind Kind, std::string const &Name = {}, bool Shared = false);
	// what the driver answered the last create() with
	VkResult Result() const
	{
		return result;
	}
	void destroy();

	VkBuffer handle() const
	{
		return m_buffer;
	}
	VkDeviceSize size() const
	{
		return m_size;
	}
	// the memory as the cpu sees it, null for memory the cpu doesn't see. the upload and readback memory stays mapped
	std::uint8_t *mapped() const
	{
		return m_mapped;
	}
	// the device address of the buffer, made with VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT (the ray tracing); 0 without it
	VkDeviceAddress address() const
	{
		return m_address;
	}
	// Bytes were copied to it, for the statistics of the uploads
	void CountUpload(VkDeviceSize const Bytes) const noexcept
	{
		counted.CountUpload(Bytes);
	}
	// makes the writes of the cpu seen by the gpu where the memory isn't coherent
	void flush(VkDeviceSize Offset, VkDeviceSize Size) const;
	// makes the writes of the gpu seen by the cpu where the memory isn't coherent (readback memory may be cached)
	void invalidate(VkDeviceSize Offset, VkDeviceSize Size) const;
	explicit operator bool() const
	{
		return m_buffer != VK_NULL_HANDLE;
	}

  private:
	VmaAllocator m_allocator{VK_NULL_HANDLE};
	VkBuffer m_buffer{VK_NULL_HANDLE};
	VmaAllocation m_allocation{VK_NULL_HANDLE};
	VkDeviceSize m_size{0};
	std::uint8_t *m_mapped{nullptr};
	VkDeviceAddress m_address{0}; // taken by create() when the usage has VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT
	MemoryCount counted;
	VkResult result{VK_SUCCESS};
};

// the state of an image the barriers start from: its layout and the last stage and access which used it
struct image_state
{
	VkImageLayout layout{VK_IMAGE_LAYOUT_UNDEFINED};
	VkPipelineStageFlags2 stage{VK_PIPELINE_STAGE_2_NONE};
	VkAccessFlags2 access{VK_ACCESS_2_NONE};
};

struct image_desc
{
	VkImageType type{VK_IMAGE_TYPE_2D};
	VkImageViewType view_type{VK_IMAGE_VIEW_TYPE_2D};
	VkFormat format{VK_FORMAT_R8G8B8A8_UNORM};
	VkExtent3D extent{1, 1, 1};
	std::uint32_t mips{1};
	std::uint32_t layers{1};
	VkSampleCountFlagBits samples{VK_SAMPLE_COUNT_1_BIT};
	VkImageUsageFlags usage{VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT};
	VkImageCreateFlags flags{0};
	// the channels the default view reads, e.g. a single channel texture seen as rrr1
	VkComponentMapping components{VK_COMPONENT_SWIZZLE_IDENTITY, VK_COMPONENT_SWIZZLE_IDENTITY, VK_COMPONENT_SWIZZLE_IDENTITY, VK_COMPONENT_SWIZZLE_IDENTITY};
	// used by the queues of the families the allocator shares between (allocator::share_between())
	bool shared{false};
	// its metal texture is exported (VK_EXT_metal_objects, metalfx on macOS)
	bool metal{false};
};

class image
{
  public:
	image() = default;
	image(image const &) = delete;
	image &operator=(image const &) = delete;
	~image();

	// a device local image with a view of all its levels and layers. Group: the use its memory counts to, where its name doesn't tell
	// it (the textures, named after their files)
	bool create(allocator const &Allocator, image_desc const &Desc, std::string const &Name = {}, std::string_view Group = {});
	// what the driver answered the last create() with
	VkResult Result() const
	{
		return result;
	}
	void destroy();

	VkImage handle() const
	{
		return m_image;
	}
	VkImageView view() const
	{
		return m_view;
	}
	image_desc const &desc() const
	{
		return m_desc;
	}
	VkImageAspectFlags aspect() const;
	VkDeviceSize bytes() const
	{
		return m_bytes;
	}
	// Bytes were copied to it, for the statistics of the uploads
	void CountUpload(VkDeviceSize const Bytes) const noexcept
	{
		counted.CountUpload(Bytes);
	}
	// the state the next barrier starts from (the pass list and the uploads keep it)
	image_state state{};
	explicit operator bool() const
	{
		return m_image != VK_NULL_HANDLE;
	}

  private:
	VmaAllocator m_allocator{VK_NULL_HANDLE};
	VkDevice m_device{VK_NULL_HANDLE};
	VkImage m_image{VK_NULL_HANDLE};
	VkImageView m_view{VK_NULL_HANDLE};
	VmaAllocation m_allocation{VK_NULL_HANDLE};
	VkDeviceSize m_bytes{0};
	image_desc m_desc;
	MemoryCount counted;
	VkResult result{VK_SUCCESS};
};

// a barrier of an image from its state to the given one, the state of the image updated. nothing when the image already is
// in the layout and was only read by the same stage
void transition(command_stream *Commands, image &Image, VkImageLayout Layout, VkPipelineStageFlags2 Stage, VkAccessFlags2 Access);

// objects destroyed once the gpu is done with the frame which used them last
// pushed to from any thread (the walks of the passes and the background threads make and let go of objects too), collected by the
// thread of the renderer
class deletion_queue
{
  public:
	// Value: the value of the timeline semaphore the gpu reaches when it's done with the object
	void push(std::uint64_t Value, std::function<void()> &&Deleter);
	// runs the deleters of the values the gpu reached
	void collect(std::uint64_t Completed);
	// runs all of them (the device is idle)
	void flush();
	std::size_t size() const
	{
		std::scoped_lock lock(m_mutex);
		return m_entries.size();
	}

  private:
	mutable std::mutex m_mutex;
	std::deque<std::pair<std::uint64_t, std::function<void()>>> m_entries;
};

// a part of the ring of a frame: where the data goes on the cpu, and where the gpu reads it
struct ring_slice
{
	std::uint8_t *data{nullptr};
	VkBuffer buffer{VK_NULL_HANDLE};
	VkDeviceSize offset{0};
	VkDeviceSize size{0};
	explicit operator bool() const
	{
		return data != nullptr;
	}
};

// the data streamed by the frames: one mapped buffer split into a part for each frame in flight, the part of a frame taken
// from the start again once the gpu is done with the frame which used it before (the counterpart of gl::frame_stream)
class frame_ring
{
  public:
	// Tail: bytes past the part of the last frame, so a descriptor of a fixed range can be given an offset anywhere in a part
	bool create(allocator const &Allocator, VkDeviceSize SizePerFrame, std::uint32_t Frames, VkBufferUsageFlags Usage, std::string const &Name, VkDeviceSize Tail = 0, bool Shared = false);
	void destroy();
	// before begin_frame(): twice the size for each frame, up to a limit, when a frame since the last call had no room in its part. the
	// buffer before goes once the gpu reached Value, the last one of the frames sent. true: the descriptors of the ring have to be
	// written again (handle())
	bool Grow(allocator const &Allocator, deletion_queue &Deletions, std::uint64_t Value);
	// the part of the frame Frame is used from its start again
	void begin_frame(std::uint32_t Frame);
	// Size bytes aligned to Alignment; empty when the part of the frame is full. any thread (the walks of the passes, M2)
	ring_slice allocate(VkDeviceSize Size, VkDeviceSize Alignment);
	// makes the writes of the frame seen by the gpu, where the memory isn't coherent
	void flush() const;
	VkDeviceSize used() const
	{
		std::scoped_lock lock(m_mutex);
		return m_used;
	}
	// the offset in the buffer the next allocation aligned to Alignment would get
	VkDeviceSize next_offset(VkDeviceSize Alignment) const
	{
		std::scoped_lock lock(m_mutex);
		auto const alignment{std::max<VkDeviceSize>(Alignment, 4)};
		return m_base + (m_used + alignment - 1) / alignment * alignment;
	}
	VkDeviceSize capacity() const
	{
		return m_sizeperframe;
	}
	VkBuffer handle() const
	{
		return m_buffer.handle();
	}

  private:
	mutable std::mutex m_mutex;
	buffer m_buffer;
	VkDeviceSize m_sizeperframe{0};
	VkDeviceSize m_base{0};
	VkDeviceSize m_used{0};
	// what the buffer is made with, for Grow()
	struct Description
	{
		std::uint32_t frames{0};
		VkBufferUsageFlags usage{0};
		std::string name;
		VkDeviceSize tail{0};
		bool shared{false};
	};
	Description description;
	bool overflowed{false}; // a slice didn't fit
	VkDeviceSize sizeLimit{0}; // of the part of a frame
};

// a part of a frame ring taken by a thread for the many small slices it places there (the blocks of the draws, the matrices of the
// instances), so the threads walking the passes (M2) don't take the lock of the ring for each of them. the slices follow one another
// in the part; one which doesn't fit in what's left of it takes a new part (or a part of its own size when it's larger than a part)
class ring_cache
{
  public:
	// Ring: where the parts come from (null: none), Part: their size, bytes. the part held is let go
	void reset(frame_ring *Ring, VkDeviceSize Part);
	// Size bytes aligned to Alignment (at most 256); empty when the ring is full
	ring_slice allocate(VkDeviceSize Size, VkDeviceSize Alignment);
	// the same, only when the slice fits in the part held and lies within Base to Limit (offsets in the buffer: a window the shaders
	// index from Base); empty, with nothing taken, otherwise. the part held may lie below Base: a large slice which got a part of its
	// own opened the window above it
	ring_slice allocate_before(VkDeviceSize Size, VkDeviceSize Alignment, VkDeviceSize Base, VkDeviceSize Limit);
	// the same as allocate(), with a slice which lies at Base or above it (Base: the offset of a slice the ring gave earlier in the
	// frame, the start of a window). a part held which lies below Base is let go for a new one: the ring gives its parts in rising order
	ring_slice allocate_after(VkDeviceSize Size, VkDeviceSize Alignment, VkDeviceSize Base);

  private:
	// where the next slice aligned to Alignment would begin in the part held, as an offset in the buffer
	VkDeviceSize next(VkDeviceSize Alignment) const;

	frame_ring *m_ring{nullptr};
	VkDeviceSize m_partsize{0};
	ring_slice m_part;
	VkDeviceSize m_used{0}; // of the part held
};

} // namespace vk14
