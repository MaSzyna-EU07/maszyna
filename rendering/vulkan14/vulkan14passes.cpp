/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14passes.h"
#include "rendering/vulkan14/vulkan14commands.h"
#include "rendering/vulkan14/vulkan14device.h"
#include <algorithm>
#include <chrono>
#include <format>
#include <fstream>
#include <mutex>
#include <numeric>
#include <string_view>

#include <format>

namespace vk14
{

namespace
{

// the marker of a checkpoint: the number of the frame, the queue (bit 15: the compute one, of the async passes), the index of the pass
// among those of the frame on its queue and whether it's the end of the pass (bit 0)
std::uint64_t checkpoint_marker(std::uint64_t const Number, bool const Async, std::size_t const Index)
{
	return (Number << 16) | (Async ? 0x8000u : 0u) | (static_cast<std::uint64_t>(std::min<std::size_t>(Index, 0x3fff)) << 1);
}

// the average time of the pass of the name, a new one at the end if the pass wasn't timed before
double &timeOf(std::vector<std::pair<std::string, double>> &Times, std::string const &Name)
{
	auto lookup{std::ranges::find_if(Times, [&](auto const &Entry) { return Entry.first == Name; })};
	if (lookup == Times.end())
	{
		Times.emplace_back(Name, 0.0);
		lookup = std::prev(Times.end());
	}
	return lookup->second;
}

// what a checkpoint says of the stages it was reached in
std::string stageText(VkPipelineStageFlags2 const stage)
{
	if (stage == VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT)
		return "taken in at the top of the pipe";
	if (stage == VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT)
		return "done at the bottom of the pipe";
	return std::format("reached in the stages {}", stage);
}

} // namespace

image_use use_of(image &Image, VkImageLayout Layout, VkPipelineStageFlags2 Stage, VkAccessFlags2 Access)
{
	return image_use{Image.handle(), Image.aspect(), &Image.state, Layout, Stage, Access};
}

void barriers(command_stream *Commands, std::vector<image_use> const &Uses)
{
	auto const writes{VK_ACCESS_2_SHADER_WRITE_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT | VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT |
	                  VK_ACCESS_2_HOST_WRITE_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT};
	std::vector<VkImageMemoryBarrier2> list;
	for (auto const &use : Uses)
	{
		if ((use.image == VK_NULL_HANDLE) || (use.state == nullptr))
		{
			continue;
		}
		auto &state{*use.state};
		// reads after reads in the same layout need nothing, unless they are in stages the barrier after the last write didn't
		// wait for: those wait for the stages which read the image already (which came after the write)
		if ((state.layout == use.layout) && ((state.access & writes) == 0) && ((use.access & writes) == 0))
		{
			if ((use.stage & ~state.stage) != 0)
			{
				VkMemoryBarrier2 chain{};
				chain.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2;
				chain.srcStageMask = (state.stage != VK_PIPELINE_STAGE_2_NONE ? state.stage : VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT);
				chain.dstStageMask = use.stage;
				chain.dstAccessMask = use.access;
				VkDependencyInfo dependency{};
				dependency.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
				dependency.memoryBarrierCount = 1;
				dependency.pMemoryBarriers = &chain;
				Commands->pipeline_barrier2(&dependency);
			}
			state.stage |= use.stage;
			state.access |= use.access;
			continue;
		}
		VkImageMemoryBarrier2 barrier{};
		barrier.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
		barrier.srcStageMask = (state.stage != VK_PIPELINE_STAGE_2_NONE ? state.stage : VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT);
		barrier.srcAccessMask = (state.access & writes);
		barrier.dstStageMask = use.stage;
		barrier.dstAccessMask = use.access;
		barrier.oldLayout = state.layout;
		barrier.newLayout = use.layout;
		barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
		barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
		barrier.image = use.image;
		barrier.subresourceRange = {use.aspect, 0, VK_REMAINING_MIP_LEVELS, 0, VK_REMAINING_ARRAY_LAYERS};
		list.push_back(barrier);
		state = image_state{use.layout, use.stage, use.access};
	}
	if (list.empty())
	{
		return;
	}
	VkDependencyInfo dependency{};
	dependency.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
	dependency.imageMemoryBarrierCount = static_cast<std::uint32_t>(list.size());
	dependency.pImageMemoryBarriers = list.data();
	Commands->pipeline_barrier2(&dependency);
}

void barriers_again(command_stream *Commands, std::vector<image_use> const &Uses)
{
	// what barriers() makes of a use following the same use
	std::vector<image_use> uses;
	std::vector<image_state> states(Uses.size());
	for (std::size_t i = 0; i < Uses.size(); ++i)
	{
		auto use{Uses[i]};
		states[i] = image_state{use.layout, use.stage, use.access};
		use.state = &states[i];
		uses.push_back(use);
	}
	barriers(Commands, uses);
}

pass_list::~pass_list()
{
	destroy();
}

bool pass_list::create(device const &Device, std::uint32_t Frames, std::string &Reason)
{
	m_device = Device.handle();
	m_period = Device.caps().timestamp_period;
	m_checkpoints = Device.checkpoints_enabled();
	// the bits of the timestamps of the queue the frames go to
	std::uint32_t count{0};
	vkGetPhysicalDeviceQueueFamilyProperties(Device.physical(), &count, nullptr);
	std::vector<VkQueueFamilyProperties> families(count);
	vkGetPhysicalDeviceQueueFamilyProperties(Device.physical(), &count, families.data());
	auto const bits{(Device.families().graphics < count) ? families[Device.families().graphics].timestampValidBits : 64u};
	m_mask = (bits >= 64 ? ~0ULL : ((1ULL << bits) - 1));
	auto const asyncbits{(Device.families().compute < count) ? families[Device.families().compute].timestampValidBits : 64u};
	m_asyncmask = (asyncbits >= 64 ? ~0ULL : ((1ULL << asyncbits) - 1));

	m_frames.resize(Frames);
	for (std::uint32_t i = 0; i < Frames; ++i)
	{
		VkQueryPoolCreateInfo info{};
		info.sType = VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO;
		info.queryType = VK_QUERY_TYPE_TIMESTAMP;
		info.queryCount = max_passes * 2;
		if (!VK14_VERIFY(vkCreateQueryPool(m_device, &info, nullptr, &m_frames[i].pool)))
		{
			m_frames[i].pool = VK_NULL_HANDLE;
			Reason = "no query pool for the times of the passes";
			return false;
		}
		// the queries are reset from the host before their first use (hostQueryReset)
		vkResetQueryPool(m_device, m_frames[i].pool, 0, info.queryCount);
		name_object(m_device, VK_OBJECT_TYPE_QUERY_POOL, handle_value(m_frames[i].pool), std::format("pass times {}", i));
		info.queryCount = max_async * 2;
		if (!VK14_VERIFY(vkCreateQueryPool(m_device, &info, nullptr, &m_frames[i].async_pool)))
		{
			m_frames[i].async_pool = VK_NULL_HANDLE;
			Reason = "no query pool for the times of the passes";
			return false;
		}
		vkResetQueryPool(m_device, m_frames[i].async_pool, 0, info.queryCount);
		name_object(m_device, VK_OBJECT_TYPE_QUERY_POOL, handle_value(m_frames[i].async_pool), std::format("async pass times {}", i));
	}
	return true;
}

void pass_list::destroy()
{
	for (auto &frame : m_frames)
	{
		if (frame.pool != VK_NULL_HANDLE)
		{
			vkDestroyQueryPool(m_device, frame.pool, nullptr);
		}
		if (frame.async_pool != VK_NULL_HANDLE)
		{
			vkDestroyQueryPool(m_device, frame.async_pool, nullptr);
		}
	}
	m_frames.clear();
	m_device = VK_NULL_HANDLE;
}

void pass_list::begin_frame(command_stream *Commands, std::uint32_t Frame, std::uint64_t Number)
{
	m_commands = Commands;
	m_graphics = nullptr;
	m_async = false;
	m_frame = Frame;
	m_open = -1;
	auto &frame{m_frames[Frame]};
	frame.names.clear();
	frame.used = 0;
	frame.number = Number;
	frame.recorded = true;
	Commands->reset_query_pool(frame.pool, 0, max_passes * 2);
	// the gpu is done with the frame which used the slot before: the queries of the compute queue are reset from here, the queue may
	// write them before the graphics queue gets to a reset of its own
	if (frame.async_used > 0)
	{
		vkResetQueryPool(m_device, frame.async_pool, 0, max_async * 2);
	}
	frame.async_names.clear();
	frame.async_used = 0;
}

void pass_list::begin_pass(char const *Name, std::vector<image_use> const &Uses)
{
	if (m_open >= 0)
	{
		end_pass();
	}
	barriers(m_commands, Uses);
	begin_label(m_commands, Name);
	auto &frame{m_frames[m_frame]};
	// every pass is named, the ones past the timed ones too (passes_of(), the checkpoints); the names of the timed ones go first, so
	// they're those of the queries
	auto &names{m_async ? frame.async_names : frame.names};
	m_openmarker = checkpoint_marker(frame.number, m_async, names.size());
	names.emplace_back(Name);
	if (m_checkpoints)
	{
		m_commands->set_checkpoint(m_openmarker);
	}
	if (m_async)
	{
		if ((frame.async_used < max_async) && (m_asyncmask != 0))
		{
			m_commands->write_timestamp2(VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, frame.async_pool, frame.async_used * 2);
			m_open = static_cast<int>(frame.async_used);
			++frame.async_used;
		}
		else
		{
			m_open = static_cast<int>(max_passes);
		}
		return;
	}
	// (no timestamps on a queue without valid bits; the device is chosen with them, this is for safety)
	if ((frame.used < max_passes) && (m_mask != 0))
	{
		m_commands->write_timestamp2(VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, frame.pool, frame.used * 2);
		m_open = static_cast<int>(frame.used);
		++frame.used;
	}
	else
	{
		m_open = static_cast<int>(max_passes);
	}
}

void pass_list::end_pass()
{
	if (m_open < 0)
	{
		return;
	}
	if (m_open < static_cast<int>(max_passes))
	{
		m_commands->write_timestamp2(VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT, m_async ? m_frames[m_frame].async_pool : m_frames[m_frame].pool, static_cast<std::uint32_t>(m_open) * 2 + 1);
	}
	if (m_checkpoints)
	{
		m_commands->set_checkpoint(m_openmarker | 1u);
	}
	end_label(m_commands);
	m_open = -1;
}

void pass_list::begin_async(command_stream *Commands)
{
	end_pass();
	if (m_async)
	{
		return;
	}
	m_graphics = m_commands;
	m_commands = Commands;
	m_async = true;
}

void pass_list::end_async()
{
	end_pass();
	if (false == m_async)
	{
		return;
	}
	m_commands = m_graphics;
	m_graphics = nullptr;
	m_async = false;
}

void pass_list::end_frame()
{
	end_async();
	end_pass();
	m_commands = nullptr;
}

// ---- DIAGNOSTIC BUILD ONLY (diag/gpu-report, never merged): gpu-report.txt next to the log ----
// the times of the passes of the frames 0-300, 300-900 and 900-1500 after the first frame of the scene, and of 300 frames from
// 90 s after it, with the text of the panel; written when the windows are complete, and again when the settled one is
namespace
{
struct report_frame
{
	double total{0.0};
	std::vector<std::pair<std::string, double>> passes;
};
struct gpu_report_state
{
	bool started{false};
	bool written{false};
	std::chrono::steady_clock::time_point ready{};
	std::size_t count{0}; // frames since the first frame of the scene
	std::vector<std::string> order;
	std::vector<report_frame> early; // the frames 0-1500
	std::vector<report_frame> settled; // 300 frames from 90 s
	double settledfrom{0.0};
	std::mutex mutex;
	std::string panel;
};
gpu_report_state &report_state()
{
	static gpu_report_state state;
	return state;
}
constexpr std::size_t reportEarlyFrames{1500};
constexpr std::size_t reportSettledFrames{300};
constexpr double reportSettledStart{90.0};

double report_median(std::vector<double> Values)
{
	if (Values.empty())
		return 0.0;
	std::ranges::sort(Values);
	auto const n{Values.size()};
	return ((n % 2) != 0 ? Values[n / 2] : 0.5 * (Values[n / 2 - 1] + Values[n / 2]));
}

void report_window(std::string &Text, std::string_view const Label, std::vector<report_frame> const &Frames, std::size_t const First, std::size_t const Last)
{
	auto const &state{report_state()};
	if ((Last <= First) || (Last > Frames.size()))
		return;
	auto const count{static_cast<double>(Last - First)};
	Text += std::format("\n[{}] frames {}-{}: pass, median ms, mean ms\n", Label, First, Last);
	std::vector<double> totals;
	for (auto i{First}; i < Last; ++i)
		totals.push_back(Frames[i].total);
	Text += std::format("gpu total\t{:.3f}\t{:.3f}\n", report_median(totals), std::accumulate(totals.begin(), totals.end(), 0.0) / count);
	for (auto const &name : state.order)
	{
		std::vector<double> values;
		for (auto i{First}; i < Last; ++i)
		{
			auto const &passes{Frames[i].passes};
			auto const lookup{std::ranges::find_if(passes, [&](auto const &Entry) { return Entry.first == name; })};
			values.push_back(lookup != passes.end() ? lookup->second : 0.0);
		}
		Text += std::format("{}\t{:.3f}\t{:.3f}\n", name, report_median(values), std::accumulate(values.begin(), values.end(), 0.0) / count);
	}
}

void report_write()
{
	auto &state{report_state()};
	std::string text{"MaSzyna gpu report (diagnostic build)\n"};
	{
		std::scoped_lock lock(state.mutex);
		text += state.panel;
	}
	report_window(text, "0-300", state.early, 0, 300);
	report_window(text, "300-900", state.early, 300, 900);
	report_window(text, "900-1500", state.early, 900, 1500);
	if (state.settled.size() >= reportSettledFrames)
		report_window(text, std::format("settled, from {:.0f} s", state.settledfrom), state.settled, 0, reportSettledFrames);
	else
		text += "\n[settled] not reached: the scene ran less than 90 s\n";
	if (std::ofstream out{"gpu-report.txt", std::ios::trunc}; out.good())
		out << text;
}

void report_frame_times(std::vector<std::string> const &Names, std::vector<std::uint64_t> const &Stamps, std::uint32_t const Used, std::uint64_t const Mask, float const Period, double const Total)
{
	auto &state{report_state()};
	if (state.written)
		return;
	auto const now{std::chrono::steady_clock::now()};
	if (false == state.started)
	{
		// the scene is drawn: the frame has its shadow and colour passes, not only the ui of the loading
		if (Used < 8)
			return;
		state.started = true;
		state.ready = now;
	}
	report_frame frame;
	frame.total = Total;
	for (std::uint32_t i = 0; i < Used; ++i)
	{
		auto const ticks{((Stamps[i * 2 + 1] & Mask) - (Stamps[i * 2] & Mask)) & Mask};
		frame.passes.emplace_back(Names[i], static_cast<double>(ticks) * Period / 1000000.0);
		if (std::ranges::find(state.order, Names[i]) == state.order.end())
			state.order.push_back(Names[i]);
	}
	++state.count;
	auto const since{std::chrono::duration<double>(now - state.ready).count()};
	if (state.early.size() < reportEarlyFrames)
	{
		state.early.push_back(std::move(frame));
		if (state.early.size() == reportEarlyFrames)
			report_write();
		return;
	}
	if (since < reportSettledStart)
		return;
	if (state.settled.empty())
		state.settledfrom = since;
	state.settled.push_back(std::move(frame));
	if (state.settled.size() == reportSettledFrames)
	{
		report_write();
		state.written = true;
	}
}
} // namespace

// the text of the panel for gpu-report.txt (DIAGNOSTIC BUILD ONLY)
void SetGpuReportPanel(std::string const &Text)
{
	auto &state{report_state()};
	std::scoped_lock lock(state.mutex);
	state.panel = Text;
}
// ---- END DIAGNOSTIC BUILD ONLY ----

void pass_list::collect(std::uint32_t Frame)
{
	auto &frame{m_frames[Frame]};
	if ((false == frame.recorded) || (frame.used == 0))
	{
		return;
	}
	frame.recorded = false;
	// a running average, so the numbers can be read
	auto const blend = [](double &Average, double const Value) { Average = (Average <= 0.0 ? Value : Average * 0.9 + Value * 0.1); };
	// the passes of the compute queue, apart
	if (frame.async_used > 0)
	{
		std::vector<std::uint64_t> stamps(frame.async_used * 2);
		if (vkGetQueryPoolResults(m_device, frame.async_pool, 0, frame.async_used * 2, stamps.size() * sizeof(std::uint64_t), stamps.data(), sizeof(std::uint64_t), VK_QUERY_RESULT_64_BIT) == VK_SUCCESS)
		{
			for (std::uint32_t i = 0; i < frame.async_used; ++i)
			{
				auto const ticks{((stamps[i * 2 + 1] & m_asyncmask) - (stamps[i * 2] & m_asyncmask)) & m_asyncmask};
				auto const name{frame.async_names[i] + " (async)"};
				auto &average{timeOf(m_asynctimes, name)};
				blend(average, static_cast<double>(ticks) * m_period / 1000000.0);
			}
		}
	}
	std::vector<std::uint64_t> stamps(frame.used * 2);
	if (auto const result{vkGetQueryPoolResults(m_device, frame.pool, 0, frame.used * 2, stamps.size() * sizeof(std::uint64_t), stamps.data(), sizeof(std::uint64_t), VK_QUERY_RESULT_64_BIT)}; result != VK_SUCCESS)
	{
		return;
	}
	double total{0.0};
	for (std::uint32_t i = 0; i < frame.used; ++i)
	{
		auto const ticks{((stamps[i * 2 + 1] & m_mask) - (stamps[i * 2] & m_mask)) & m_mask};
		auto const ms{static_cast<double>(ticks) * m_period / 1000000.0};
		total += ms;
		auto lookup{std::ranges::find_if(m_times, [&](auto const &Entry) { return Entry.first == frame.names[i]; })};
		if (lookup == m_times.end())
		{
			m_times.emplace_back(frame.names[i], 0.0);
			lookup = std::prev(m_times.end());
		}
		blend(lookup->second, ms);
	}
	blend(m_framems, total);
	report_frame_times(frame.names, stamps, frame.used, m_mask, m_period, total); // DIAGNOSTIC BUILD ONLY
}

std::string pass_list::passes_of(std::uint64_t Number) const
{
	std::string result;
	for (auto const &frame : m_frames)
	{
		if (frame.number != Number)
		{
			continue;
		}
		for (auto const &name : frame.names)
		{
			result += (result.empty() ? "" : ", ") + name;
		}
	}
	return (result.empty() ? std::string("(not known)") : result);
}

std::string pass_list::describe_checkpoint(std::uint64_t const Marker) const
{
	auto const number{Marker >> 16};
	auto const async{(Marker & 0x8000u) != 0};
	auto const index{static_cast<std::size_t>((Marker >> 1) & 0x3fff)};
	auto name{std::format("pass {}", index)};
	for (auto const &frame : m_frames)
	{
		auto const &names{async ? frame.async_names : frame.names};
		if ((frame.number == number) && (index < names.size()))
		{
			name = names[index];
		}
	}
	return std::format("{}{}{} of frame {}", (Marker & 1u) ? "the end of " : "the start of ", name, async ? " (async)" : "", number);
}

std::string pass_list::checkpoints(VkQueue const Queue) const
{
	if ((false == m_checkpoints) || (Queue == VK_NULL_HANDLE) || (vkGetQueueCheckpointData2NV == nullptr))
	{
		return "(not known)";
	}
	std::uint32_t count{0};
	vkGetQueueCheckpointData2NV(Queue, &count, nullptr);
	std::vector<VkCheckpointData2NV> data(count);
	for (auto &entry : data)
	{
		entry.sType = VK_STRUCTURE_TYPE_CHECKPOINT_DATA_2_NV;
	}
	vkGetQueueCheckpointData2NV(Queue, &count, data.data());
	data.resize(std::min<std::size_t>(data.size(), count));
	std::string result;
	for (auto const &entry : data)
	{
		auto const marker{static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(entry.pCheckpointMarker))};
		auto const stage{stageText(entry.stage)};
		result += (result.empty() ? "" : ", ") + stage + ": " + describe_checkpoint(marker);
	}
	return (result.empty() ? std::string("(no checkpoint reached)") : result);
}

std::string pass_list::info() const
{
	std::string text;
	for (auto const &[name, ms] : m_times)
	{
		text += std::format("  {:<14} {:7.3f} ms\n", name, ms);
	}
	text += std::format("  {:<14} {:7.3f} ms\n", "total", m_framems);
	for (auto const &[name, ms] : m_asynctimes)
	{
		text += std::format("  {:<14} {:7.3f} ms\n", name, ms);
	}
	return text;
}

} // namespace vk14
