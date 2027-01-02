/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14particles.h"
#include "rendering/vulkan14/vulkan14commands.h"
#include "rendering/vulkan14/vulkan14context.h"
#include "rendering/common/changedrecords.h"
#include "utilities/Logs.h"

#include <algorithm>
#include <array>
#include <cstring>

namespace vk14
{

namespace
{

// the push constants of particles_smoke_simulate.comp (std430)
struct simulate_constants
{
	std::uint32_t places;
	std::array<std::uint32_t, 3> pad0;
	glm::vec4 step;
	glm::vec4 wind;
	std::uint32_t seed;
	std::array<std::uint32_t, 3> pad1;
};
static_assert(offsetof(simulate_constants, step) == 16 && offsetof(simulate_constants, seed) == 48, "the layout of the constants of particles_smoke_simulate.comp");

// the push constants of particles_smoke_prepare.comp (std430)
struct prepare_constants
{
	std::uint32_t places;
	std::array<std::uint32_t, 3> pad0;
	glm::vec3 origin;
	float pad1;
	glm::mat4 view;
	glm::vec4 options;
	std::array<glm::vec4, 5> planes;
	glm::vec4 wind;
};
static_assert(offsetof(prepare_constants, origin) == 16 && offsetof(prepare_constants, view) == 32 && offsetof(prepare_constants, options) == 96 && offsetof(prepare_constants, planes) == 112 &&
                  offsetof(prepare_constants, wind) == 192,
              "the layout of the constants of particles_smoke_prepare.comp");

// the block of particles_precipitation.comp (std140)
struct precipitation_block
{
	glm::uvec4 counts;
	std::array<glm::vec4, 3> offsets;
	glm::vec4 sizes;
	glm::vec4 velocity;
	glm::vec4 timing;
	glm::mat4 view;
	glm::vec4 options;
	std::array<glm::vec4, 5> planes;
};
static_assert(offsetof(precipitation_block, view) == 112 && offsetof(precipitation_block, planes) == 192 && sizeof(precipitation_block) == 272, "the layout of the block of particles_precipitation.comp");

std::uint32_t groups(std::uint32_t const Count)
{
	return (Count + gl::PARTICLE_GROUP_SIZE - 1) / gl::PARTICLE_GROUP_SIZE;
}

VkBufferUsageFlags constexpr storage_usage{VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT};

} // namespace

gpu_particles::~gpu_particles()
{
	destroy();
}

void gpu_particles::init(compute_resources const &Resources, std::uint32_t const Frames, host Host)
{
	m_device = Resources.device;
	m_pipelines = &Resources.pipelines;
	m_shaders = &Resources.shaders;
	m_passlayout = Resources.passlayout;
	m_memory = &Resources.memory;
	m_uploads = &Resources.uploads;
	m_deletions = &Resources.deletions;
	m_ring = &Resources.ring;
	m_alignment = std::max<VkDeviceSize>(Resources.alignment, 16);
	m_frames = Frames;
	m_host = std::move(Host);
}

void gpu_particles::destroy()
{
	if (m_device == VK_NULL_HANDLE)
	{
		return;
	}
	// the device is idle: everything goes at once
	m_deletions = nullptr;
	m_smokesimulate.destroy(m_device);
	drawnSmoke.prepare.destroy(m_device);
	drawnPrecipitation.prepare.destroy(m_device);
	drawnSmoke.program.reset();
	drawnPrecipitation.program.reset();
	for (auto *buffer : {&m_particles, &m_sources, &m_owners, &drawnSmoke.output, &drawnSmoke.command, &drawnPrecipitation.output, &drawnPrecipitation.command})
	{
		buffer->reset();
	}
	drawnSmoke.readback.destroy();
	drawnPrecipitation.readback.destroy();
	m_device = VK_NULL_HANDLE;
}

std::shared_ptr<buffer> gpu_particles::make_buffer(VkDeviceSize const Size, VkBufferUsageFlags const Usage, char const *Name) const
{
	auto result{std::make_shared<buffer>()};
	if (false == result->create(*m_memory, std::max<VkDeviceSize>(Size, 16), Usage, memory_kind::device, Name))
	{
		ErrorLog(std::string("particles: no buffer for the ") + Name);
		return nullptr;
	}
	return result;
}

void gpu_particles::let_go(std::shared_ptr<buffer> &Buffer)
{
	if ((Buffer != nullptr) && (m_deletions != nullptr))
	{
		// the frames in flight may still read it
		m_deletions->push(m_uploads->current_value(), [old = std::move(Buffer)]() { /* destroyed with the capture once the frames in flight are done */ });
	}
	Buffer.reset();
}

bool gpu_particles::gpu_init()
{
	if ((m_device == VK_NULL_HANDLE) || (false == bool(m_host.compute)) || (false == bool(m_host.draw)))
	{
		return false;
	}
	try
	{
		auto kernel = [&](compute_kernel &Kernel, char const *Shader, char const *Name) {
			if (false == Kernel.create(m_device, *m_pipelines, m_shaders->get(Shader), m_passlayout, {}, Name))
			{
				throw gfx::shader_exception(std::string("no compute pipeline of ") + Name);
			}
		};
		kernel(m_smokesimulate, "particles_smoke_simulate.comp", "smoke simulation");
		kernel(drawnSmoke.prepare, "particles_smoke_prepare.comp", "smoke");
		kernel(drawnPrecipitation.prepare, "particles_precipitation.comp", "precipitation");
		auto program = [&](char const *Vertex, char const *Fragment) {
			auto result{std::make_shared<scene_program>()};
			result->vertex = m_shaders->get(Vertex);
			result->fragment = m_shaders->get(Fragment);
			result->fragment_name = Fragment;
			result->vertex_name = Vertex;
			result->vertices = vertex_kind::particle_instance;
			result->name = std::string(Vertex) + " + " + Fragment;
			return result;
		};
		drawnSmoke.program = program("particles_smoke.vert", "particles_smoke.frag");
		drawnPrecipitation.program = program("particles_precipitation.vert", "particles_precipitation.frag");
	}
	catch (gfx::shader_exception const &e)
	{
		ErrorLog("particles: can't use the programs of the particles of the gpu, the smoke stays on the cpu: " + std::string(e.what()));
		return false;
	}
	auto const commandusage{VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT};
	drawnSmoke.command = make_buffer(4 * sizeof(std::uint32_t), commandusage, "command of the smoke");
	drawnPrecipitation.command = make_buffer(4 * sizeof(std::uint32_t), commandusage, "command of the precipitation");
	if ((drawnSmoke.command == nullptr) || (drawnPrecipitation.command == nullptr) || (false == drawnSmoke.readback.create(*m_memory, 4 * sizeof(std::uint32_t), m_frames, "smoke read back")) ||
	    (false == drawnPrecipitation.readback.create(*m_memory, 4 * sizeof(std::uint32_t), m_frames, "precipitation read back")))
	{
		ErrorLog("particles: no buffers of the commands of the particles of the gpu, the smoke stays on the cpu");
		return false;
	}
	return true;
}

void gpu_particles::gpu_clear()
{
	for (auto *buffer : {&m_particles, &m_sources, &m_owners, &drawnSmoke.output, &drawnPrecipitation.output})
	{
		let_go(*buffer);
	}
	sentSources.clear();
}

void gpu_particles::gpu_layout(std::uint32_t const Places, std::uint32_t const Kept, std::vector<std::uint32_t> const &Owners, std::size_t const Sources)
{
	auto const commands{m_host.compute()};
	auto particles{make_buffer(static_cast<VkDeviceSize>(Places) * sizeof(gl::particle_smoke), storage_usage, "smoke particles")};
	if (particles == nullptr)
	{
		return;
	}
	// the particles of the places kept go over to the new storage, the new places are dead
	memory_barrier(commands, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_WRITE_BIT, VK_PIPELINE_STAGE_2_COPY_BIT | VK_PIPELINE_STAGE_2_CLEAR_BIT, VK_ACCESS_2_TRANSFER_READ_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT);
	commands->fill_buffer(particles->handle(), 0, VK_WHOLE_SIZE, 0);
	if ((m_particles != nullptr) && (Kept > 0))
	{
		memory_barrier(commands, VK_PIPELINE_STAGE_2_CLEAR_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT);
		VkBufferCopy2 region{};
		region.sType = VK_STRUCTURE_TYPE_BUFFER_COPY_2;
		region.size = std::min<VkDeviceSize>(static_cast<VkDeviceSize>(Kept) * sizeof(gl::particle_smoke), m_particles->size());
		VkCopyBufferInfo2 copy{};
		copy.sType = VK_STRUCTURE_TYPE_COPY_BUFFER_INFO_2;
		copy.srcBuffer = m_particles->handle();
		copy.dstBuffer = particles->handle();
		copy.regionCount = 1;
		copy.pRegions = &region;
		commands->copy_buffer2(&copy);
	}
	memory_barrier(commands, VK_PIPELINE_STAGE_2_COPY_BIT | VK_PIPELINE_STAGE_2_CLEAR_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
	let_go(m_particles);
	m_particles = std::move(particles);

	let_go(m_owners);
	let_go(drawnSmoke.output);
	let_go(m_sources);
	sentSources.clear();
	m_owners = make_buffer(static_cast<VkDeviceSize>(Places) * sizeof(std::uint32_t), storage_usage, "smoke owners");
	drawnSmoke.output = make_buffer(static_cast<VkDeviceSize>(Places) * sizeof(gl::particle_draw), storage_usage | VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, "smoke draws");
	m_sources = make_buffer(static_cast<VkDeviceSize>(std::max<std::size_t>(Sources, 1)) * sizeof(gl::particle_smoke_source), storage_usage, "smoke sources");
	if (m_owners != nullptr)
	{
		// before the commands of the frame, the kernels of the frame read it
		m_uploads->upload_buffer(m_owners, Owners.data(), static_cast<VkDeviceSize>(Owners.size() * sizeof(std::uint32_t)));
	}
}

void gpu_particles::sendSources(std::vector<gl::particle_smoke_source> const &Records)
{
	// most sources of a scenery are far from the camera and bear nothing: their records stay as they were sent
	auto const runs{gfx::ChangedRecords(std::span<gl::particle_smoke_source const>{Records}, std::span<gl::particle_smoke_source const>{sentSources})};
	if (runs.empty())
	{
		return;
	}
	auto constexpr recordSize{sizeof(gl::particle_smoke_source)};
	std::vector<gl::particle_smoke_source> changed;
	std::vector<std::pair<VkDeviceSize, VkDeviceSize>> parts;
	for (auto const &run : runs)
	{
		auto const first{Records.begin() + static_cast<std::ptrdiff_t>(run.first)};
		changed.insert(changed.end(), first, first + static_cast<std::ptrdiff_t>(run.count));
		parts.emplace_back(run.first * recordSize, run.count * recordSize);
	}
	if (m_uploads->upload_buffer(m_sources, changed.data(), static_cast<VkDeviceSize>(changed.size() * recordSize), parts))
	{
		sentSources = Records;
	}
}

void gpu_particles::gpu_simulate(smoke_simulation const &Simulation, std::vector<gl::particle_smoke_source> const &Records)
{
	if ((m_particles == nullptr) || (m_sources == nullptr) || (m_owners == nullptr))
	{
		return;
	}
	sendSources(Records);
	auto const commands{m_host.compute()};
	simulate_constants constants{};
	constants.places = Simulation.places;
	constants.step = Simulation.step;
	constants.wind = Simulation.wind;
	smokeWind = Simulation.wind;
	constants.seed = Simulation.seed;
	m_host.bind(m_smokesimulate);
	m_smokesimulate.dispatch(commands,
	                         {buffer_descriptor(m_particles->handle(), 0, VK_WHOLE_SIZE), buffer_descriptor(m_sources->handle(), 0, VK_WHOLE_SIZE), buffer_descriptor(m_owners->handle(), 0, VK_WHOLE_SIZE)},
	                         constants, groups(Simulation.places));
	compute_barrier(commands);
}

void gpu_particles::reset_command(command_stream *const Commands, buffer const &Command) const
{
	std::array<std::uint32_t, 4> const command{4, 0, 0, 0};
	update_buffer(Commands, Command, command.data(), sizeof(command), 0);
}

void gpu_particles::collect(readback_ring &Readback, std::uint64_t const Completed, std::size_t &Drawn)
{
	std::array<std::uint32_t, 4> command{};
	if (Readback.pop(Completed, command.data(), sizeof(command)))
	{
		Drawn = command[1];
	}
}

void gpu_particles::gpu_render_smoke(smoke_draw const &Draw, std::size_t &Drawn)
{
	collect(drawnSmoke.readback, m_host.completed(), Drawn);
	if ((m_particles == nullptr) || (m_sources == nullptr) || (m_owners == nullptr) || (drawnSmoke.output == nullptr))
	{
		return;
	}
	auto const commands{m_host.compute()};
	reset_command(commands, *drawnSmoke.command);
	prepare_constants constants{};
	constants.places = Draw.places;
	constants.origin = Draw.origin;
	constants.view = Draw.view;
	constants.options = Draw.options;
	std::ranges::copy(Draw.planes, constants.planes.begin());
	constants.wind = smokeWind;
	m_host.bind(drawnSmoke.prepare);
	drawnSmoke.prepare.dispatch(commands,
	                            {buffer_descriptor(m_particles->handle(), 0, VK_WHOLE_SIZE), buffer_descriptor(m_sources->handle(), 0, VK_WHOLE_SIZE),
	                             buffer_descriptor(m_owners->handle(), 0, VK_WHOLE_SIZE), buffer_descriptor(drawnSmoke.command->handle(), 0, VK_WHOLE_SIZE),
	                             buffer_descriptor(drawnSmoke.output->handle(), 0, VK_WHOLE_SIZE)},
	                            constants, groups(Draw.places));
	compute_barrier(commands);
	// the count of the instances is what the draw takes, read back once the gpu is done with the frame
	drawnSmoke.readback.push(commands, m_host.slot(), m_host.value(), drawnSmoke.command->handle(), 0, 4 * sizeof(std::uint32_t));
	m_host.draw(*drawnSmoke.program, drawnSmoke.output->handle(), drawnSmoke.command->handle(), Draw.soft, glm::vec4{0.f});
}

void gpu_particles::gpu_collect_precipitation(std::size_t &Drawn)
{
	collect(drawnPrecipitation.readback, m_host.completed(), Drawn);
}

void gpu_particles::gpu_precipitation_storage(std::uint32_t const Capacity)
{
	let_go(drawnPrecipitation.output);
	drawnPrecipitation.output = make_buffer(static_cast<VkDeviceSize>(Capacity) * sizeof(gl::particle_draw), storage_usage | VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, "precipitation draws");
}

void gpu_particles::gpu_render_precipitation(precipitation_draw const &Draw)
{
	if (drawnPrecipitation.output == nullptr)
	{
		return;
	}
	precipitation_block block{};
	block.counts = Draw.counts;
	std::ranges::copy(Draw.offsets, block.offsets.begin());
	block.sizes = Draw.sizes;
	block.velocity = Draw.velocity;
	block.timing = Draw.timing;
	block.view = Draw.view;
	block.options = Draw.options;
	std::ranges::copy(Draw.planes, block.planes.begin());
	auto const slice{m_ring->allocate(sizeof(block), m_alignment)};
	if (false == bool(slice))
	{
		return;
	}
	std::memcpy(slice.data, &block, sizeof(block));
	auto const commands{m_host.compute()};
	reset_command(commands, *drawnPrecipitation.command);
	m_host.bind(drawnPrecipitation.prepare);
	drawnPrecipitation.prepare.run(commands,
	                               {buffer_descriptor(drawnPrecipitation.command->handle(), 0, VK_WHOLE_SIZE), buffer_descriptor(drawnPrecipitation.output->handle(), 0, VK_WHOLE_SIZE),
	                                buffer_descriptor(slice.buffer, slice.offset, sizeof(block))},
	                               groups(Draw.count));
	compute_barrier(commands);
	drawnPrecipitation.readback.push(commands, m_host.slot(), m_host.value(), drawnPrecipitation.command->handle(), 0, 4 * sizeof(std::uint32_t));
	m_host.draw(*drawnPrecipitation.program, drawnPrecipitation.output->handle(), drawnPrecipitation.command->handle(), Draw.soft, Draw.pixel);
}

} // namespace vk14
