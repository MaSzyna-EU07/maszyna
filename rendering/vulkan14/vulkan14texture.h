/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the images the vulkan renderer samples: the textures of the files (texture_source, decoded as for the opengl renderer and
// laid out the same way in the memory, decision K8 of the plan), the images of the user interface, and their uploads.
//
// the uploads are copies through staging buffers recorded into the command buffer of uploads of the frame being made, which goes
// to the queue before the commands of the frame in the same submit; an upload asked for between the frames waits for the next
// one. every image has an id in one table (decision K10): ITexture::get_id() of the textures, the ids of the images of the user
// interface and the font of imgui are all ImTextureID, so the user interface draws any of them.
//
// the textures the draws of the walks need first are made by the background threads (gfx.vulkan.asyncresources, the stage M5):
// the data read, the image made and filled by the host (hostImageCopy, where the device and the format allow it) or its staging
// buffer filled, then the thread of the renderer puts the image in the table, with the copies of the staging buffer recorded, before
// the next frame is walked. the draw which asked for it goes without it (the white texture) till then

#pragma once

#include "rendering/vulkan14/vulkan14memory.h"
#include "rendering/vulkan14/vulkan14descriptors.h"
#include "model/Texture.h"

#include <atomic>
#include <chrono>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>

namespace vk14
{

class device;
class background_tasks;

// the uploads of data to the images. asked for by any thread (the walks of the passes make the buffers of the geometry when they're
// first drawn); the staging buffers are made outside of the lock
class uploader
{
  public:
	struct level
	{
		VkDeviceSize offset{0}; // in the data
		VkExtent3D extent{1, 1, 1};
	};
	// an upload to an image with its data in a staging buffer, not recorded yet
	struct prepared
	{
		std::shared_ptr<image> target;
		std::shared_ptr<buffer> staging;
		std::vector<level> levels;
		bool mipmaps{false};
		// what the driver answered the making of the staging buffer with
		VkResult result{VK_SUCCESS};
	};

	void init(allocator const &Allocator, deletion_queue &Deletions, VkPhysicalDevice Physical);
	// back to the state before init(), the uploads waiting dropped
	void reset();
	// the commands of the uploads go to Commands until end_frame(); Value: the value of the timeline the gpu reaches when it's done
	// with the frame. the uploads waiting from between the frames are recorded first
	void begin_frame(command_stream *Commands, std::uint64_t Value);
	// whether anything was recorded to the commands of the frame
	bool end_frame();
	// the last value of the timeline the gpu may use the objects with: the frame being made, or the last one sent
	std::uint64_t current_value() const
	{
		return m_value;
	}
	// copies Data into Image (the levels given, the others made by blits of the first one when Mipmaps), the image left ready to be
	// sampled. Data is copied away. false: no staging memory, nothing will be copied
	bool upload(std::shared_ptr<image> const &Image, void const *Data, VkDeviceSize Size, std::vector<level> const &Levels, bool const Mipmaps);
	// the same in two steps: the staging buffer made and filled (Upload), and the copies recorded. Staging: a buffer the gpu is done
	// with, filled instead of a new one when it's large enough. false: no staging memory
	bool prepare(std::shared_ptr<image> const &Image, void const *Data, VkDeviceSize Size, std::vector<level> const &Levels, bool const Mipmaps, prepared &Upload,
	             std::shared_ptr<buffer> const &Staging = nullptr);
	void submit(prepared &&Upload);
	// copies Data into Target, done before the draws of the frame read it (and after the frames sent before did). Data holds the
	// pieces of Parts (offset in Target, size) one after another; all of Data goes to the start of Target when there are none.
	// false: no staging memory
	bool upload_buffer(std::shared_ptr<buffer> const &Target, void const *Data, VkDeviceSize Size, std::vector<std::pair<VkDeviceSize, VkDeviceSize>> const &Parts = {});
	// the bytes uploaded since the start, for the debug panel
	std::uint64_t uploaded() const
	{
		return m_uploaded;
	}
	// whether the format can be filtered by blits (the mipmaps made on the gpu)
	bool can_blit(VkFormat Format) const;
	// whether images are filled by the host (hostImageCopy) straight to the layout they're sampled in, without a loss of speed for the
	// gpu. Copyable: the device does that for the layout (decided when the device is made)
	void enable_host_copy(bool Copyable)
	{
		m_hostcopy = Copyable;
	}
	// whether an image of the format, of Extent and Mips levels is: the format allows it, the device has memory of its own for such
	// images (asked once a format) and the image is within the limits of the format for that use
	bool can_host_copy(VkFormat Format, VkExtent3D const &Extent, std::uint32_t Mips) const;
	// an image of the format which can_host_copy() allowed couldn't be made, and the same one without the host transfer could: the
	// images of the format are filled through staging buffers from now on
	void RefuseHostCopy(VkFormat Format);

  private:
	struct job
	{
		std::shared_ptr<image> target;
		std::shared_ptr<buffer> staging;
		std::vector<level> levels;
		bool mipmaps{false};
		// a copy to a buffer instead: the pieces copied
		std::shared_ptr<buffer> buffertarget;
		std::vector<std::pair<VkDeviceSize, VkDeviceSize>> parts;
	};
	// what hostImageCopy can do with the images of a format
	struct HostCopyLimits
	{
		bool usable{false};
		VkExtent3D maxExtent{0, 0, 0};
		std::uint32_t maxMips{0};
	};
	void record(job &Job);
	HostCopyLimits hostCopyLimits(VkFormat Format) const;
	HostCopyLimits probeHostCopy(VkFormat Format) const;

	mutable std::mutex m_mutex;
	allocator const *m_allocator{nullptr};
	deletion_queue *m_deletions{nullptr};
	VkPhysicalDevice m_physical{VK_NULL_HANDLE};
	command_stream *m_commands{nullptr};
	std::atomic<std::uint64_t> m_value{0};
	bool m_recorded{false};
	// buffers were copied to in the frame: the barriers before the first copy and after the last one
	bool m_buffercopies{false};
	std::vector<job> m_pending;
	std::atomic<std::uint64_t> m_uploaded{0};
	mutable std::unordered_map<VkFormat, bool> m_blittable;
	bool m_hostcopy{false};
	mutable std::unordered_map<VkFormat, HostCopyLimits> m_hostcopyable;
};

// the images the shaders can be given by an id. added to by any thread drawing (a texture made when a draw needs it), removed from
// and replaced in by the thread of the renderer, found by any thread; an entry found stays where it is while the frame is made
class image_table
{
  public:
	struct entry
	{
		std::shared_ptr<image> target;
		VkSampler sampler{VK_NULL_HANDLE};
	};
	// a new id for the image (0 is no image)
	std::uint64_t add(std::shared_ptr<image> const &Image, VkSampler Sampler);
	void replace(std::uint64_t Id, std::shared_ptr<image> const &Image, VkSampler Sampler);
	// the id is free again, the image goes once the gpu is done with it
	void remove(std::uint64_t Id, deletion_queue &Deletions, std::uint64_t Value);
	entry const *find(std::uint64_t Id) const;
	void clear();
	std::size_t size() const
	{
		std::scoped_lock lock(m_mutex);
		return m_entries.size() - m_free.size();
	}

  private:
	mutable std::mutex m_mutex;
	std::deque<entry> m_entries{entry{}};
	std::vector<std::uint64_t> m_free;
};

struct vulkan14_texture;

// the textures given content by other threads, waiting for the thread of the renderer; and the ones made by the background threads
struct pending_textures
{
	std::mutex mutex;
	std::vector<vulkan14_texture *> textures;
	std::vector<vulkan14_texture *> made;
	// the textures made by the background threads since the start, and how many draws went without one
	std::atomic<std::size_t> made_count{0};
	std::atomic<std::size_t> late_count{0};
	// the bytes of the staging buffers of the textures the background threads made which the frame still takes over (publish()): when
	// many of them come at once their copies to the gpu are spread over the frames. the thread of the renderer only
	static constexpr std::int64_t upload_budget_frame{64LL * 1024 * 1024};
	std::int64_t upload_budget{upload_budget_frame};
	// the bytes of the images and the buffers which couldn't be allocated since the last RelieveMemory()
	std::atomic<std::uint64_t> missingBytes{0};
	// RelieveMemory(): when it lets go of textures, and how many went since the start. the thread of the renderer only
	gfx::PressureRelief relief;
	std::uint64_t relievedCount{0};
};

class default_userdata;

// what the images of the renderer need from it
struct resources
{
	device const *gpu{nullptr};
	allocator *memory{nullptr};
	uploader *uploads{nullptr};
	deletion_queue *deletions{nullptr};
	samplers const *sampling{nullptr};
	image_table *images{nullptr};
	// the thread of the renderer: the content given by other threads waits for it (update_from_memory())
	std::thread::id thread;
	pending_textures *pending{nullptr};
	default_userdata *defaultuserdata{nullptr}; // of the geometry banks (vulkan14geometry.h)
	// the threads making the textures the draws need first (gfx.vulkan.asyncresources), null: made by the draw
	background_tasks *background{nullptr};
	// the ray tracing is on (gfx.raytracing): the geometry is built into acceleration structures and read by its device address
	bool raytracing{false};
};

// lets go of the textures unused the longest when the device memory comes near its budget, or when something couldn't be allocated; they
// are made again when they're drawn. called about once a second by the thread of the renderer, between the
// frames
void RelieveMemory(texture_bank &Textures, resources const &Resources);

// the vulkan format of the data of a texture and how the data has to be changed for it
struct texture_format
{
	VkFormat format{VK_FORMAT_UNDEFINED};
	bool expand_rgb{false}; // rgb texels made rgba
	bool compressed{false};
	int block_bytes{0}; // of a block of 4x4 texels, for the compressed formats
	// the channels the material reads, as the internal format of opengl would leave them
	VkComponentMapping components{VK_COMPONENT_SWIZZLE_IDENTITY, VK_COMPONENT_SWIZZLE_IDENTITY, VK_COMPONENT_SWIZZLE_IDENTITY, VK_COMPONENT_SWIZZLE_IDENTITY};
};
// Format: data_format of a texture_source, Hint: the components the material wants (GL_SRGB_ALPHA ...)
texture_format texture_format_of(GLint Format, GLint Hint);

// a texture of the vulkan renderer
struct vulkan14_texture : public texture_source
{
	explicit vulkan14_texture(resources const &Resources) : m_resources(Resources) {}
	~vulkan14_texture() override;

	bool create(bool const Static = false) override;
	// the texture for a draw of the walks: true when it's made, otherwise it's made by the background threads (or made now, without
	// them) and the draw goes without it. Draw false: asked for ahead of the draws (the loading screen), not counted as a draw without it
	bool request_background(bool const Draw = true);
	// the image is made and taken over by the thread of the renderer, or there was no memory for it: nothing to wait for (the loading
	// screen), it's tried again when it's drawn
	bool made() const
	{
		return m_made || (memoryRetry != 0);
	}
	// the thread of the renderer takes over what a background thread made of the texture. unless Force, one with a copy to the gpu
	// to make is left for a later frame when the copies of the frame reached their budget (pending_textures::upload_budget)
	void publish(bool Force = false);
	// made by a background thread and not taken over yet
	bool made_waiting() const
	{
		return m_job == job_done;
	}
	void release() override;
	// as the opengl textures give it: one not made yet has no id of 0, which the materials take for a texture which is missing
	size_t get_id() const override
	{
		return (m_made ? static_cast<size_t>(m_id) : std::numeric_limits<size_t>::max());
	}
	void update_from_memory(size_t width, size_t height, const uint8_t *data) override;
	bool resident() const override
	{
		return m_made;
	}
	// a background thread makes it: its data isn't for the other threads to read
	bool busy() const override
	{
		return m_job != job_none;
	}
	bool CompressesTga() const override;
	bool WritesDds() const override
	{
		return true;
	}
	bool TakeDds() override;
	bool ChangeLevels(int const Levels) override;
	int made_width() const override
	{
		return (m_image ? static_cast<int>(m_image->desc().extent.width) : 0);
	}
	void destroy() override;
	// made from the data of a file of which every texel passes the alpha test of the shadow maps (gfx::texels_pass_alpha_test()):
	// its shadows need no test. read after resident()
	bool passes_alpha_test() const
	{
		return m_passesalphatest;
	}

	// the content given by update_from_memory() from another thread, uploaded by the thread of the renderer
	void apply_pending();
	// the image of a texture the renderer fills itself (the textures of the heightmap terrain): sampled with Sampler from now on,
	// the image it had before goes once the gpu is done with it
	// PassesAlphaTest: every texel of the image passes the alpha test of the shadow maps (passes_alpha_test())
	void adopt(std::shared_ptr<image> const &Image, VkSampler Sampler, bool PassesAlphaTest = false);
	std::shared_ptr<image> const &adopted() const
	{
		return m_image;
	}

  protected:
	void on_failed() override;

  private:
	void upload_rgba(std::uint8_t const *Data, std::size_t Width, std::size_t Height);
	// the data of the texture made into an image (Background: by a background thread, which leaves the images table and the uploads
	// of the frames to the thread of the renderer): no data yet, made now, failed now, made (or failed) before
	enum class make_result
	{
		none,
		made,
		failed,
		done
	};
	make_result make(bool const Background);
	// takes the texture for its image to be made anew. returns: false when another thread has it
	bool beginReplacing();
	// the image made anew by a background thread, of the file described since beginReplacing(), in the place of the one the texture has
	// (publish())
	void makeReplacement();
	// the image of make(), of the data in a format the gpu samples
	make_result make_image(texture_format const &format, bool const Background);
	// the driver refused the image, or the staging buffer of the Bytes to fill it with, for Reason: outOfMemory() when the memory ran out,
	// failed for anything else, which another try wouldn't change
	make_result refused(VkResult Reason, VkDeviceSize Bytes);
	// there's no memory for the image, or for the Bytes to fill it with: made later (none), or given up after several times (failed)
	make_result outOfMemory(VkDeviceSize Bytes);
	// it's too soon to try again after outOfMemory()
	bool waitsForMemory() const;
	// make() by a background thread: the texture waits for publish() by the thread of the renderer
	void make_job();
	// waits for the thread making the texture, if there's one
	void wait_job() const;
	// the making of the texture taken by the calling thread (create()), after another thread making it is done; false when it was made by
	// a background thread and waits for the thread of the renderer
	bool claim();

	resources const &m_resources;
	std::shared_ptr<image> m_image;
	std::uint64_t m_id{0};
	std::atomic<bool> m_made{false};
	// the work on the texture: none, a background thread making it, made by it and waiting for publish(), a thread making it now (create(),
	// publish(): the walks of the passes on several threads may need it at once, M2)
	enum job_state : int
	{
		job_none,
		job_running,
		job_done,
		job_making
	};
	std::atomic<int> m_job{job_none};
	// changes the state and wakes those waiting for the change (wait_job(), claim())
	void setJob(job_state const State)
	{
		m_job = State;
		m_job.notify_all();
	}
	// outOfMemory(): the tries which failed one after another (whoever makes the texture), and when the next one is due (the ticks of
	// the steady clock, 0: none failed)
	std::size_t memoryFailures{0};
	std::atomic<std::chrono::steady_clock::rep> memoryRetry{0};
	// what the background thread made: the image and its sampler, its upload when the host didn't fill it, or that the texture failed
	std::shared_ptr<image> m_madeimage;
	VkSampler m_madesampler{VK_NULL_HANDLE};
	uploader::prepared m_madeupload;
	bool m_madestaged{false};
	bool m_madefailed{false};
	bool m_madeempty{false};
	// the image made is to come in the place of the one the texture has (TakeDds()), which is drawn until then
	bool m_replacing{false};
	// content from another thread, waiting for the thread of the renderer
	std::mutex m_pendingmutex;
	std::vector<std::uint8_t> m_pending;
	std::size_t m_pendingwidth{0};
	std::size_t m_pendingheight{0};
	// the staging buffer of the last upload_rgba() into the image it had already (a python screen, filled anew every update): filled
	// again by the next one once nothing else holds it, that is once the gpu is done with the copy. a new buffer for every update made
	// the allocator take a block of memory from the driver and give it back a few frames later, which held up the present and the
	// window's messages for tens of milliseconds at each update. the thread of the renderer only
	std::shared_ptr<buffer> m_staging;
	std::atomic<bool> m_passesalphatest{false};
};

} // namespace vk14
