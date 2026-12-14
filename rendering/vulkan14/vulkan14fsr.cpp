/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14fsr.h"

#include "rendering/vulkan14/vulkan14commands.h"
#include "rendering/vulkan14/vulkan14memory.h"
#include "imgui/imgui.h"

#if defined(WITH_FSR)
#include <ffx_api/ffx_api.h>
#include <ffx_api/ffx_upscale.h>
#include <ffx_api/vk/ffx_api_vk.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <format>
#include <mutex>
#endif

namespace vk14
{

#if defined(WITH_FSR)

namespace
{

// the library of the sdk, next to the program
wchar_t const *const libraryName{L"amd_fidelityfx_vk.dll"};

// the text of a result of the sdk
char const *resultText(ffxReturnCode_t const Result)
{
	switch (Result)
	{
	case FFX_API_RETURN_OK:
		return "ok";
	case FFX_API_RETURN_ERROR_UNKNOWN_DESCTYPE:
		return "an unknown structure";
	case FFX_API_RETURN_ERROR_RUNTIME_ERROR:
		return "an error of vulkan";
	case FFX_API_RETURN_NO_PROVIDER:
		return "no provider";
	case FFX_API_RETURN_ERROR_MEMORY:
		return "no memory";
	case FFX_API_RETURN_ERROR_PARAMETER:
		return "a bad parameter";
	default:
		return "an error";
	}
}

// what the sdk tells while it makes a context or dispatches (the text is ascii)
void message(std::uint32_t const Type, wchar_t const *const Text)
{
	std::string text{"fsr: "};
	for (auto const *c{Text}; (c != nullptr) && (*c != 0); ++c)
	{
		text += (*c < 128 ? static_cast<char>(*c) : '?');
	}
	if (Type == FFX_API_MESSAGE_TYPE_ERROR)
	{
		log_error(text);
	}
	else
	{
		log_warning(text);
	}
}

// the directory of the program, where the library of the sdk is
std::filesystem::path programDirectory()
{
	std::array<wchar_t, MAX_PATH> path{};
	auto const length{::GetModuleFileNameW(nullptr, path.data(), MAX_PATH)};
	if ((length == 0) || (length >= MAX_PATH))
	{
		return std::filesystem::path(".");
	}
	return std::filesystem::path(path.data()).parent_path();
}

template <typename Function> Function loadFunction(HMODULE const Library, char const *const Name)
{
	return reinterpret_cast<Function>(::GetProcAddress(Library, Name));
}

// the quality mode of the sdk nearest to the ratio of the window to the scene, for the statistics
char const *modeName(float const Ratio)
{
	if (Ratio < 1.25f)
	{
		return "native anti-aliasing";
	}
	if (Ratio < 1.6f)
	{
		return "quality";
	}
	if (Ratio < 1.85f)
	{
		return "balanced";
	}
	if (Ratio < 2.5f)
	{
		return "performance";
	}
	return "ultra performance";
}

// the ratio of the window to the scene along the rows
float ratioOf(glm::ivec2 const &Render, glm::ivec2 const &Output)
{
	return (Render.x > 0 ? static_cast<float>(Output.x) / static_cast<float>(Render.x) : 1.f);
}

} // namespace

struct Fsr::State
{
	// the context isn't to be used by two threads at once: the dispatch may be replayed in chunks of the frame recorded by
	// different workers, the context is made and destroyed by the main thread
	std::mutex lock;
	HMODULE library{nullptr};
	PfnFfxCreateContext createContext{nullptr};
	PfnFfxDestroyContext destroyContext{nullptr};
	PfnFfxQuery query{nullptr};
	PfnFfxDispatch dispatch{nullptr};
	VkPhysicalDevice physical{VK_NULL_HANDLE};
	VkDevice device{VK_NULL_HANDLE};
	bool available{false};

	// the context: the sizes and the flags the frames ask for, and those it was made for
	struct Feature
	{
		glm::ivec2 render{0};
		glm::ivec2 output{0};
		std::uint32_t flags{0};
		bool operator==(Feature const &Other) const
		{
			return (render == Other.render) && (output == Other.output) && (flags == Other.flags);
		}
	};
	Feature made;
	ffxContext context{nullptr};
	std::string version; // of the upscaler of the library the context was made with
	std::uint64_t memory{0};

	// the sizes planned at the start
	glm::ivec2 planRender{0};
	glm::ivec2 planOutput{0};

	// what the replay of the frame dispatches. written by the main thread while it records the frame, read by the replay: the main
	// thread waits for the replay of the frame before it records the next one
	struct Resource
	{
		VkImage image{VK_NULL_HANDLE};
		VkFormat format{VK_FORMAT_UNDEFINED};
		std::uint32_t width{0};
		std::uint32_t height{0};
		bool valid{false};
	};
	Resource colour;
	Resource depth;
	Resource motion;
	Resource exposure;
	Resource output;
	glm::vec2 jitter{0.f};
	bool reset{false};
	float frameTime{0.f};
	float znear{0.1f};
	float zfar{1000.f};
	float fov{1.f};

	// set by the replay or by the making of the context, read by the main thread once it waited for the replay (sync())
	bool failed{false};
	std::string error;
	// what the main thread shows: taken from the above by sync()
	bool seenFailed{false};
	bool errorTold{false};
	std::string seenError;
	Feature seenFeature;

	// the debug window: the offsets of the jitter turned the other way, the history dropped
	bool flipX{false};
	bool flipY{false};
	bool resetWanted{false};

	void fail(std::string const &Error)
	{
		if (error.empty())
		{
			error = Error;
		}
		failed = true;
	}

	// the colour of the scene is linear (hdr), the depth is reverse z; the exposure is the one of the tonemapping where it's given
	static std::uint32_t flagsFor(bool const Exposure)
	{
		return FFX_UPSCALE_ENABLE_HIGH_DYNAMIC_RANGE | FFX_UPSCALE_ENABLE_DEPTH_INVERTED | (Exposure ? 0u : static_cast<std::uint32_t>(FFX_UPSCALE_ENABLE_AUTO_EXPOSURE));
	}

	// the context for Wanted, made by the main thread with the lock held. false: Reason tells why
	bool create(Feature const &Wanted, std::string &Reason)
	{
		ffxCreateBackendVKDesc backend{};
		backend.header.type = FFX_API_CREATE_CONTEXT_DESC_TYPE_BACKEND_VK;
		backend.vkDevice = device;
		backend.vkPhysicalDevice = physical;
		backend.vkDeviceProcAddr = vkGetDeviceProcAddr;
		ffxCreateContextDescUpscale create{};
		create.header.type = FFX_API_CREATE_CONTEXT_DESC_TYPE_UPSCALE;
		create.header.pNext = &backend.header;
		create.flags = Wanted.flags;
		create.maxRenderSize = {static_cast<std::uint32_t>(Wanted.render.x), static_cast<std::uint32_t>(Wanted.render.y)};
		create.maxUpscaleSize = {static_cast<std::uint32_t>(Wanted.output.x), static_cast<std::uint32_t>(Wanted.output.y)};
		create.fpMessage = &message;
		ffxContext created{nullptr};
		if (auto const result{createContext(&created, &create.header, nullptr)}; (result != FFX_API_RETURN_OK) || (created == nullptr))
		{
			Reason = std::string("the context of fsr can't be made: ") + resultText(result);
			return false;
		}
		context = created;
		made = Wanted;
		ffxQueryGetProviderVersion provider{};
		provider.header.type = FFX_API_QUERY_DESC_TYPE_GET_PROVIDER_VERSION;
		if ((query(&context, &provider.header) == FFX_API_RETURN_OK) && (provider.versionName != nullptr))
		{
			version = provider.versionName;
		}
		FfxApiEffectMemoryUsage usage{};
		ffxQueryDescUpscaleGetGPUMemoryUsage memoryquery{};
		memoryquery.header.type = FFX_API_QUERY_DESC_TYPE_UPSCALE_GPU_MEMORY_USAGE;
		memoryquery.gpuMemoryUsageUpscaler = &usage;
		if (query(&context, &memoryquery.header) == FFX_API_RETURN_OK)
		{
			memory = usage.totalUsageInBytes;
		}
		return true;
	}

	// the context goes once the gpu is past Value of the timeline (at once without Deletions: the gpu is idle)
	void release(deletion_queue *Deletions, std::uint64_t const Value)
	{
		if (context == nullptr)
		{
			return;
		}
		auto old{context};
		context = nullptr;
		made = Feature{};
		if (Deletions == nullptr)
		{
			destroyContext(&old, nullptr);
			return;
		}
		Deletions->push(Value, [destroy = destroyContext, old]() mutable { destroy(&old, nullptr); });
	}

	// a failed frame: the output black instead of what was in its memory, which the post-processing (the exposure too) reads
	void clearOutput(VkCommandBuffer const Buffer) const
	{
		if (false == output.valid)
		{
			return;
		}
		VkClearColorValue const black{{0.f, 0.f, 0.f, 0.f}};
		VkImageSubresourceRange const range{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
		vkCmdClearColorImage(Buffer, output.image, VK_IMAGE_LAYOUT_GENERAL, &black, 1, &range);
		VkMemoryBarrier2 barrier{};
		barrier.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2;
		barrier.srcStageMask = VK_PIPELINE_STAGE_2_CLEAR_BIT;
		barrier.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
		barrier.dstStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
		barrier.dstAccessMask = VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT | VK_ACCESS_2_TRANSFER_READ_BIT;
		VkDependencyInfo dependency{};
		dependency.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
		dependency.memoryBarrierCount = 1;
		dependency.pMemoryBarriers = &barrier;
		vkCmdPipelineBarrier2(Buffer, &dependency);
	}

	// an image as the sdk takes it, in the state the pass of the frame leaves it in: read by the shaders, or the output written as a
	// storage image (the general layout). the sdk makes its own views of it
	static FfxApiResource wrap(Resource const &Image, bool const Write)
	{
		if (false == Image.valid)
		{
			return FfxApiResource{};
		}
		FfxApiResourceDescription description{};
		description.type = FFX_API_RESOURCE_TYPE_TEXTURE2D;
		description.format = ffxApiGetSurfaceFormatVK(Image.format);
		description.width = Image.width;
		description.height = Image.height;
		description.depth = 1;
		description.mipCount = 1;
		description.flags = FFX_API_RESOURCE_FLAGS_NONE;
		description.usage = (ffxApiIsDepthFormat(Image.format) ? FFX_API_RESOURCE_USAGE_DEPTHTARGET : FFX_API_RESOURCE_USAGE_READ_ONLY) | (Write ? FFX_API_RESOURCE_USAGE_UAV : 0u);
		return ffxApiGetResourceVK(static_cast<void *>(Image.image), description, Write ? FFX_API_RESOURCE_STATE_UNORDERED_ACCESS : FFX_API_RESOURCE_STATE_COMPUTE_READ);
	}

	// the replay of the frame: the dispatch of the upscaling
	static void record(VkCommandBuffer const Buffer, void *const Data)
	{
		auto &self{*static_cast<State *>(Data)};
		std::scoped_lock const guard{self.lock};
		if (self.failed || (self.context == nullptr))
		{
			self.clearOutput(Buffer);
			return;
		}
		ffxDispatchDescUpscale upscale{};
		upscale.header.type = FFX_API_DISPATCH_DESC_TYPE_UPSCALE;
		upscale.commandList = Buffer;
		upscale.color = wrap(self.colour, false);
		upscale.depth = wrap(self.depth, false);
		upscale.motionVectors = wrap(self.motion, false);
		upscale.exposure = wrap(self.exposure, false);
		upscale.output = wrap(self.output, true);
		upscale.jitterOffset = {self.jitter.x, self.jitter.y};
		// the velocities are parts of the image, fsr takes pixels of the colour
		upscale.motionVectorScale = {static_cast<float>(self.colour.width), static_cast<float>(self.colour.height)};
		upscale.renderSize = {self.colour.width, self.colour.height};
		upscale.upscaleSize = {self.output.width, self.output.height};
		upscale.enableSharpening = false;
		upscale.sharpness = 0.f;
		upscale.frameTimeDelta = self.frameTime;
		upscale.preExposure = 1.f;
		upscale.reset = self.reset;
		upscale.cameraNear = self.znear;
		upscale.cameraFar = self.zfar;
		upscale.cameraFovAngleVertical = self.fov;
		upscale.viewSpaceToMetersFactor = 1.f;
		upscale.flags = 0;
		if (auto const result{self.dispatch(&self.context, &upscale.header)}; result != FFX_API_RETURN_OK)
		{
			self.fail(std::string("fsr can't be dispatched: ") + resultText(result));
			self.clearOutput(Buffer);
		}
	}

	static void describe(image const *Image, Resource &Target)
	{
		Target.valid = (Image != nullptr);
		if (Image == nullptr)
		{
			return;
		}
		Target.image = Image->handle();
		Target.format = Image->desc().format;
		Target.width = Image->desc().extent.width;
		Target.height = Image->desc().extent.height;
	}
};

Fsr::Fsr() : m_state{std::make_unique<State>()} {}

Fsr::~Fsr()
{
	Shutdown();
}

bool Fsr::Compiled()
{
	return true;
}

void Fsr::DeviceExtensions(std::vector<std::string> &Extensions)
{
	// its vulkan backend calls the functions of these by their names of khr, without checking it got them (the alias of the core
	// is there only with the extension turned on)
	Extensions.emplace_back(VK_KHR_GET_MEMORY_REQUIREMENTS_2_EXTENSION_NAME);
	Extensions.emplace_back(VK_KHR_DEDICATED_ALLOCATION_EXTENSION_NAME);
}

bool Fsr::Init(VkPhysicalDevice const Physical, VkDevice const Device, std::string &Reason)
{
	auto &s{*m_state};
	if (s.library != nullptr)
	{
		return s.available;
	}
	// only from the directory of the program, not from wherever the search of the system finds a library of that name
	auto const path{programDirectory() / libraryName};
	s.library = ::LoadLibraryW(path.c_str());
	if (s.library == nullptr)
	{
		Reason = "amd_fidelityfx_vk.dll isn't next to the program or can't be loaded";
		return false;
	}
	s.createContext = loadFunction<PfnFfxCreateContext>(s.library, "ffxCreateContext");
	s.destroyContext = loadFunction<PfnFfxDestroyContext>(s.library, "ffxDestroyContext");
	s.query = loadFunction<PfnFfxQuery>(s.library, "ffxQuery");
	s.dispatch = loadFunction<PfnFfxDispatch>(s.library, "ffxDispatch");
	if ((s.createContext == nullptr) || (s.destroyContext == nullptr) || (s.query == nullptr) || (s.dispatch == nullptr))
	{
		Reason = "amd_fidelityfx_vk.dll next to the program isn't the library of the fidelityfx sdk";
		Shutdown();
		return false;
	}
	s.physical = Physical;
	s.device = Device;
	s.available = true;
	return true;
}

void Fsr::Shutdown()
{
	auto &s{*m_state};
	if (s.library == nullptr)
	{
		return;
	}
	{
		// the gpu is idle: the context goes at once
		std::scoped_lock const guard{s.lock};
		s.release(nullptr, 0);
	}
	::FreeLibrary(s.library);
	s.library = nullptr;
	s.available = false;
}

bool Fsr::available() const
{
	return m_state->available;
}

bool Fsr::plan(glm::ivec2 const &Output, float const Scale, glm::ivec2 &Render)
{
	auto &s{*m_state};
	if ((false == s.available) || (Output.x < 64) || (Output.y < 32))
	{
		return false;
	}
	// fsr upscales by any ratio along both sides; the quality modes of the sdk go from 1 (the native anti-aliasing) to 3 (ultra
	// performance), and so does the scene drawn here
	auto const native{Scale >= 0.999f};
	auto const clamped{(false == native) && (Scale < 1.f / 3.f)};
	auto const scale{native ? 1.f : std::clamp(Scale, 1.f / 3.f, 1.f)};
	glm::ivec2 const render{glm::max(glm::ivec2(glm::round(glm::vec2(Output) * scale)), glm::ivec2(1))};
	State::Feature wanted;
	wanted.render = render;
	wanted.output = Output;
	wanted.flags = State::flagsFor(true);
	std::string reason;
	{
		std::scoped_lock const guard{s.lock};
		s.release(nullptr, 0);
		if (false == s.create(wanted, reason))
		{
			log_warning(reason);
			return false;
		}
	}
	s.planRender = render;
	s.planOutput = Output;
	Render = render;
	log_info(std::format("fsr {}: the scene drawn at {}x{} for the window of {}x{}, {}{}", s.version.empty() ? std::string{"(version unknown)"} : s.version, render.x, render.y, Output.x, Output.y,
	                     modeName(ratioOf(render, Output)), clamped ? ", gfx.buffer.percent brought into the range of 33 to 100" : ""));
	return true;
}

float Fsr::lod_bias() const
{
	auto const &s{*m_state};
	if ((s.planOutput.x <= 0) || (s.planRender.x <= 0))
	{
		return 0.f;
	}
	// the textures sampled as at the size of the window (the guide of the fsr upscaler, mipmap biasing)
	return std::log2(static_cast<float>(s.planRender.x) / static_cast<float>(s.planOutput.x)) - 1.f;
}

std::uint32_t Fsr::jitter_phases() const
{
	auto const &s{*m_state};
	if ((s.planOutput.x <= 0) || (s.planRender.x <= 0))
	{
		return 8;
	}
	// 8 offsets for each pixel of the window (the guide of the fsr upscaler, camera jitter)
	auto const ratio{ratioOf(s.planRender, s.planOutput)};
	return static_cast<std::uint32_t>(std::clamp(std::ceil(8.f * ratio * ratio), 8.f, 128.f));
}

void Fsr::evaluate(command_stream &Commands, frame_inputs const &Inputs, deletion_queue &Deletions, std::uint64_t const Value)
{
	auto &s{*m_state};
	if ((false == s.available) || s.failed || (Inputs.colour == nullptr) || (Inputs.depth == nullptr) || (Inputs.motion == nullptr) || (Inputs.output == nullptr))
	{
		return;
	}
	State::describe(Inputs.colour, s.colour);
	State::describe(Inputs.depth, s.depth);
	State::describe(Inputs.motion, s.motion);
	State::describe(Inputs.exposure, s.exposure);
	State::describe(Inputs.output, s.output);
	// the context made anew for other sizes or another exposure; the old one goes once the gpu is done with it
	State::Feature wanted;
	wanted.render = {static_cast<int>(s.colour.width), static_cast<int>(s.colour.height)};
	wanted.output = {static_cast<int>(s.output.width), static_cast<int>(s.output.height)};
	wanted.flags = State::flagsFor(Inputs.exposure != nullptr);
	if ((s.context == nullptr) || (false == (wanted == s.made)))
	{
		std::scoped_lock const guard{s.lock};
		s.release(&Deletions, Value);
		if (std::string reason; false == s.create(wanted, reason))
		{
			s.fail(reason);
		}
	}
	s.jitter = Inputs.jitter * glm::vec2{s.flipX ? -1.f : 1.f, s.flipY ? -1.f : 1.f};
	s.reset = Inputs.reset || s.resetWanted;
	s.resetWanted = false;
	s.frameTime = Inputs.frame_time;
	s.znear = Inputs.znear;
	s.zfar = Inputs.zfar;
	s.fov = Inputs.fov;
	// a failed frame clears the output in the replay too
	Commands.external(&State::record, &s);
}

std::string Fsr::sync()
{
	auto &s{*m_state};
	s.seenFailed = s.failed;
	s.seenError = s.error;
	s.seenFeature = s.made;
	if (s.failed && (false == s.errorTold))
	{
		s.errorTold = true;
		return s.error;
	}
	return {};
}

bool Fsr::failed() const
{
	return m_state->seenFailed;
}

std::string Fsr::info() const
{
	auto const &s{*m_state};
	if (false == s.available)
	{
		return "fsr: not available";
	}
	if (s.seenFailed)
	{
		return "fsr: off after an error (" + s.seenError + ")";
	}
	auto const &feature{s.seenFeature};
	if (feature.render.x <= 0)
	{
		return "fsr: ready, not used yet";
	}
	auto const ratio{ratioOf(feature.render, feature.output)};
	return std::format("fsr {}: {} ({:.2f}x), {}x{} to {}x{}, {}, {} MiB", s.version, modeName(ratio), ratio, feature.render.x, feature.render.y, feature.output.x, feature.output.y,
	                   (feature.flags & FFX_UPSCALE_ENABLE_AUTO_EXPOSURE) != 0 ? "its own exposure" : "given the exposure of the tonemapping", s.memory / (1024 * 1024));
}

void Fsr::draw_debug_ui()
{
	auto &s{*m_state};
	ImGui::TextUnformatted(info().c_str());
	if (false == s.available)
	{
		return;
	}
	ImGui::Checkbox("fsr: jitter offset turned the other way along the rows", &s.flipX);
	ImGui::SameLine();
	ImGui::Checkbox("along the columns##fsr", &s.flipY);
	if (ImGui::Button("fsr: drop its history"))
	{
		s.resetWanted = true;
	}
}

#else // without the sdk: fsr is never available

struct Fsr::State
{
};

Fsr::Fsr() : m_state{std::make_unique<State>()} {}

Fsr::~Fsr() = default;

bool Fsr::Compiled()
{
	return false;
}

void Fsr::DeviceExtensions(std::vector<std::string> &) { /* nothing is asked for without the sdk */ }

bool Fsr::Init(VkPhysicalDevice, VkDevice, std::string &Reason)
{
	Reason = "the program was built without the fsr sdk (WITH_FSR)";
	return false;
}

void Fsr::Shutdown() { /* nothing was made without the sdk */ }

bool Fsr::available() const
{
	return false;
}

bool Fsr::plan(glm::ivec2 const &, float, glm::ivec2 &)
{
	return false;
}

float Fsr::lod_bias() const
{
	return 0.f;
}

std::uint32_t Fsr::jitter_phases() const
{
	return 8;
}

void Fsr::evaluate(command_stream &, frame_inputs const &, deletion_queue &, std::uint64_t) { /* no upscaling without the sdk */ }

std::string Fsr::sync()
{
	return {};
}

bool Fsr::failed() const
{
	return false;
}

std::string Fsr::info() const
{
	return "fsr: not in this build (WITH_FSR)";
}

void Fsr::draw_debug_ui()
{
	ImGui::TextUnformatted(info().c_str());
}

#endif

} // namespace vk14
