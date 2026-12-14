/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// no stdafx.h: this is built into eu07_wer.dll too, which has none of the libraries of the game
#include "utilities/crashdump_format.h"
#include "utilities/hardwareinfo.h"

#include <algorithm>
#include <atomic>
#include <bit>
#include <charconv>
#include <cstdlib>
#include <stdexcept>
#ifdef _MSC_VER
#include <intrin.h>
#endif
#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#elif defined(__APPLE__)
#include <pthread.h>
#else
#include <sys/syscall.h>
#include <unistd.h>
#endif
#include <cmath>
#include <format>
#include <ranges>
#include <string>
#include <vector>

namespace crashdump
{

namespace
{

// the vendors hardwareinfo.h doesn't name, for the reports of other systems
constexpr std::uint32_t vendorApple{0x106B};
constexpr std::uint32_t vendorQualcomm{0x5143};
constexpr std::uint32_t vendorMesa{0x10005};

struct DeviceRange
{
	std::uint32_t first;
	std::uint32_t last;
	std::string_view architecture;
};

// the device ids of the nvidia chips by generation, the narrow ranges before the wide ones they sit in. a chip missing here
// is told as "unknown", which the report shows as such; nothing decides anything by this
constexpr std::array nvidiaRanges{
    DeviceRange{0x1D81, 0x1D81, "volta"},     DeviceRange{0x1DB0, 0x1DBF, "volta"},     DeviceRange{0x1DF0, 0x1DF6, "volta"},
    DeviceRange{0x15F0, 0x15FF, "pascal"},    DeviceRange{0x0F00, 0x12FF, "kepler"},    DeviceRange{0x1300, 0x14FF, "maxwell"},
    DeviceRange{0x1600, 0x17FF, "maxwell"},   DeviceRange{0x1B00, 0x1DFF, "pascal"},    DeviceRange{0x1E00, 0x1FFF, "turing"},
    DeviceRange{0x2180, 0x21FF, "turing"},    DeviceRange{0x2000, 0x20FF, "ampere"},    DeviceRange{0x2200, 0x25FF, "ampere"},
    DeviceRange{0x2600, 0x28FF, "ada"},       DeviceRange{0x2900, 0x2FFF, "blackwell"},
};

constexpr std::string_view crockford{"0123456789ABCDEFGHJKMNPQRSTVWXYZ"};
constexpr std::string_view hexDigits{"0123456789abcdef"};

constexpr char HexDigit(unsigned int const Value)
{
	return hexDigits[Value & 0xFu];
}

constexpr unsigned int Bits(std::byte const Value)
{
	return std::to_integer<unsigned int>(Value);
}

// the length of the UTF-8 sequence starting at Text[Index], 0 when the bytes there aren't a valid one
std::size_t Utf8SequenceLength(std::string_view Text, std::size_t Index)
{
	auto const lead{static_cast<unsigned char>(Text[Index])};
	std::size_t length{0};
	if (lead < 0x80)
		return 1;
	if ((lead >= 0xC2) && (lead <= 0xDF))
		length = 2;
	else if ((lead >= 0xE0) && (lead <= 0xEF))
		length = 3;
	else if ((lead >= 0xF0) && (lead <= 0xF4))
		length = 4;
	else
		return 0;
	if (Index + length > Text.size())
		return 0;
	for (std::size_t offset = 1; offset < length; ++offset)
	{
		if ((static_cast<std::byte>(Text[Index + offset]) & std::byte{0xC0}) != std::byte{0x80})
			return 0;
	}
	return length;
}

// how a byte below 0x80 is written in a JSON string, empty when as it is
std::string_view EscapeOf(char Character, std::array<char, 7> &Scratch)
{
	switch (Character)
	{
	case '"':
		return R"(\")";
	case '\\':
		return R"(\\)";
	case '\n':
		return "\\n";
	case '\r':
		return "\\r";
	case '\t':
		return "\\t";
	default:
		break;
	}
	auto const code{static_cast<std::byte>(Character)};
	if (Bits(code) >= 0x20)
		return {};
	Scratch = {'\\', 'u', '0', '0', HexDigit(Bits(code >> 4)), HexDigit(Bits(code)), '\0'};
	return {Scratch.data(), 6};
}

std::vector<std::string_view> SplitVersion(std::string_view Version)
{
	std::vector<std::string_view> parts;
	for (auto const part : std::views::split(Version, '.'))
		parts.emplace_back(part.begin(), part.end());
	return parts;
}

bool AllDigits(std::string_view Text)
{
	return (false == Text.empty()) && std::ranges::all_of(Text, [](char const Character) { return (Character >= '0') && (Character <= '9'); });
}

} // namespace

std::string_view PhaseName(Phase const Value)
{
	using enum Phase;
	switch (Value)
	{
	case startup:
		return "startup";
	case gfxInit:
		return "gfx_init";
	case sceneryLoading:
		return "scenery_loading";
	case firstFrame:
		return "first_frame";
	case running:
		return "running";
	case editor:
		return "editor";
	case exit:
		return "exit";
	}
	return "unknown";
}

std::string_view ActivityName(Activity const Value)
{
	using enum Activity;
	switch (Value)
	{
	case file:
		return "file";
	case model:
		return "model";
	case texture:
		return "texture";
	case shader:
		return "shader";
	case renderer:
		return "renderer";
	case count:
		break;
	}
	return "unknown";
}

std::uint32_t CurrentThreadId()
{
#ifdef _WIN32
	return static_cast<std::uint32_t>(::GetCurrentThreadId());
#elif defined(__APPLE__)
	// SYS_gettid of macOS is another call (the credentials of the thread), not its id
	std::uint64_t id{0};
	::pthread_threadid_np(nullptr, &id);
	return static_cast<std::uint32_t>(id);
#else
	return static_cast<std::uint32_t>(::syscall(SYS_gettid));
#endif
}

namespace
{

constexpr std::size_t activitySlots{static_cast<std::size_t>(Activity::count)};
// more threads than the simulator runs at once: a thread past them records nothing
constexpr std::size_t activityThreads{64};

// what one thread is busy with. only that thread writes its texts; the report reads them, of the crashed thread (stopped
// then) and of the main thread, without a lock: a text is at worst torn, never beyond its array
struct ThreadActivity
{
	std::atomic<std::uint32_t> thread{0};
	std::array<std::array<char, activityCapacity>, activitySlots> texts{};
};

std::array<ThreadActivity, activityThreads> &ActivityTable()
{
	static std::array<ThreadActivity, activityThreads> table;
	return table;
}

// the record of the calling thread: claimed at its first activity, given back when the thread ends
class ActivityClaim
{
  public:
	ActivityClaim()
	{
		auto const self{CurrentThreadId()};
		for (auto &entry : ActivityTable())
		{
			std::uint32_t free{0};
			if (entry.thread.compare_exchange_strong(free, self))
			{
				m_entry = &entry;
				return;
			}
		}
	}
	~ActivityClaim()
	{
		if (m_entry == nullptr)
			return;
		for (auto &text : m_entry->texts)
			text[0] = '\0';
		m_entry->thread.store(0);
	}
	ActivityClaim(ActivityClaim const &) = delete;
	ActivityClaim &operator=(ActivityClaim const &) = delete;

	ThreadActivity *entry() const
	{
		return m_entry;
	}

  private:
	ThreadActivity *m_entry{nullptr};
};

ThreadActivity *OwnActivity()
{
	thread_local ActivityClaim const claim;
	return claim.entry();
}

std::string_view TextOf(std::array<char, activityCapacity> const &Text)
{
	return {Text.data(), static_cast<std::size_t>(std::ranges::find(Text, '\0') - Text.begin())};
}

} // namespace

void SetActivity(Activity const Slot, std::string_view const Text)
{
	auto const index{static_cast<std::size_t>(Slot)};
	auto *const own{OwnActivity()};
	if ((own == nullptr) || (index >= activitySlots))
		return;
	auto &target{own->texts[index]};
	auto const length{std::min(Text.size(), target.size() - 1)};
	// emptied first, so a reader never sees the end of the old text after the start of the new one
	target[0] = '\0';
	std::ranges::copy(Text.substr(0, length), target.begin());
	target[length] = '\0';
}

std::string_view ActivityText(Activity const Slot)
{
	auto const index{static_cast<std::size_t>(Slot)};
	auto const *const own{OwnActivity()};
	if ((own == nullptr) || (index >= activitySlots))
		return {};
	return TextOf(own->texts[index]);
}

std::string_view ActivityTextOf(std::uint32_t const Thread, Activity const Slot)
{
	auto const index{static_cast<std::size_t>(Slot)};
	if ((Thread == 0) || (index >= activitySlots))
		return {};
	for (auto const &entry : ActivityTable())
	{
		if (entry.thread.load() == Thread)
			return TextOf(entry.texts[index]);
	}
	return {};
}

ActivityScope::ActivityScope(Activity const Slot, std::string_view const Text) : m_slot(Slot)
{
	auto const previous{ActivityText(Slot)};
	m_previousLength = std::min(previous.size(), m_previous.size());
	std::ranges::copy(previous.substr(0, m_previousLength), m_previous.begin());
	SetActivity(Slot, Text);
}

ActivityScope::~ActivityScope()
{
	SetActivity(m_slot, {m_previous.data(), m_previousLength});
}

std::string_view ReportKindName(ReportKind const Value)
{
	using enum ReportKind;
	switch (Value)
	{
	case crash:
		return "crash";
	case fatalError:
		return "fatal_error";
	case noDump:
		return "no_dump";
	}
	return "unknown";
}

std::optional<CrashTest> ParseCrashTest(std::string_view const Kind, std::string_view const Moment)
{
	using enum CrashTestKind;
	CrashTest test{accessViolation, CrashTestMoment::startup};
	if (Kind == "av")
		test.kind = accessViolation;
	else if (Kind == "cpp")
		test.kind = cppException;
	else if (Kind == "abort")
		test.kind = abort;
	else if (Kind == "stack")
		test.kind = stackOverflow;
	else if (Kind == "fastfail")
		test.kind = fastFail;
	else if (Kind == "fatal")
		test.kind = errorThenCrash;
	else
		return std::nullopt;
	if (Moment == "afterload")
		test.moment = CrashTestMoment::afterLoad;
	else if ((false == Moment.empty()) && (Moment != "startup"))
		return std::nullopt;
	return test;
}

namespace
{

std::optional<CrashTest> &ArmedCrashTest()
{
	static std::optional<CrashTest> armed;
	return armed;
}

// a page of the stack a call, until there is no stack left; the limit only keeps the compiler from seeing an endless recursion
int ExhaustStack(int const Depth, int const Limit)
{
	std::array<char, 4096> page{};
	auto *const touched{static_cast<char volatile *>(page.data())};
	touched[static_cast<std::size_t>(Depth) % page.size()] = static_cast<char>(Depth);
	if (Depth >= Limit)
		return touched[0];
	return ExhaustStack(Depth + 1, Limit) + touched[1];
}

[[noreturn]] void FailFast()
{
#ifdef _MSC_VER
	// FAST_FAIL_FATAL_APP_EXIT: the process ends past every handler in it, as the C runtime does on a stack buffer overrun
	__fastfail(7);
#else
	std::abort();
#endif
}

} // namespace

void ArmCrashTest(CrashTest const Test)
{
	ArmedCrashTest() = Test;
}

void TriggerCrashTest(CrashTestMoment const Moment)
{
	using enum CrashTestKind;
	auto const armed{ArmedCrashTest()};
	if ((false == armed.has_value()) || (armed->moment != Moment))
		return;
	switch (armed->kind)
	{
	case accessViolation:
	case errorThenCrash:
	{
		// a write to the first page, which no process has mapped. the address comes through an atomic, so the compiler
		// can't tell it and drop the write
		std::atomic<std::uintptr_t> const address{0x10};
		*std::bit_cast<int *>(address.load()) = 1;
		break;
	}
	case cppException:
		// what main() doesn't catch, so it leaves the simulator as an unhandled exception
		throw CrashTestException("crash test: an exception nothing catches");
	case abort:
		std::abort();
	case stackOverflow:
	{
		std::atomic<int> const limit{1 << 30};
		ExhaustStack(0, limit.load());
		break;
	}
	case fastFail:
		FailFast();
	}
}

bool CrashTestReportsFirst(CrashTestMoment const Moment)
{
	auto const armed{ArmedCrashTest()};
	return armed.has_value() && (armed->moment == Moment) && (armed->kind == CrashTestKind::errorThenCrash);
}

ReportId MakeReportId(ReportId Random)
{
	Random[6] = (Random[6] & std::byte{0x0F}) | std::byte{0x40};
	Random[8] = (Random[8] & std::byte{0x3F}) | std::byte{0x80};
	return Random;
}

std::string FormatUuid(ReportId const &Id)
{
	std::string text;
	text.reserve(36);
	for (std::size_t index = 0; index < Id.size(); ++index)
	{
		if ((index == 4) || (index == 6) || (index == 8) || (index == 10))
			text += '-';
		text += HexDigit(Bits(Id[index]) >> 4);
		text += HexDigit(Bits(Id[index]));
	}
	return text;
}

std::string FormatShortId(ReportId const &Id)
{
	// the first six bytes, all random, and two more random bits of the last byte: 50 bits, ten digits of five bits
	std::uint64_t bits{0};
	for (std::size_t index = 0; index < 6; ++index)
		bits = (bits << 8) | Bits(Id[index]);
	bits = (bits << 2) | (Bits(Id[15]) & 0x3u);
	std::string text{"MSZ-"};
	for (int digit = 9; digit >= 0; --digit)
	{
		text += crockford[(bits >> (5 * digit)) & 0x1F];
		if (digit == 5)
			text += '-';
	}
	return text;
}

std::string_view GpuVendorName(std::uint32_t const VendorId)
{
	switch (VendorId)
	{
	case hardware::vendor_nvidia:
		return "nvidia";
	case hardware::vendor_amd:
	case hardware::vendor_amd_alt:
		return "amd";
	case hardware::vendor_intel:
		return "intel";
	case vendorApple:
		return "apple";
	case vendorQualcomm:
		return "qualcomm";
	case hardware::vendor_microsoft:
		return "microsoft";
	case vendorMesa:
		return "mesa";
	default:
		return "unknown";
	}
}

std::string_view GpuArchitecture(std::uint32_t const VendorId, std::uint32_t const DeviceId)
{
	if (VendorId != hardware::vendor_nvidia)
		return "unknown";
	auto const range{std::ranges::find_if(nvidiaRanges, [DeviceId](DeviceRange const &Range) { return (DeviceId >= Range.first) && (DeviceId <= Range.last); })};
	return range != nvidiaRanges.end() ? range->architecture : std::string_view{"unknown"};
}

std::string DriverVersionFromWindows(std::uint32_t const VendorId, std::string_view const Version)
{
	auto const parts{SplitVersion(Version)};
	if ((VendorId != hardware::vendor_nvidia) || (parts.size() != 4) || (false == std::ranges::all_of(parts, AllDigits)) || (parts[3].size() > 4))
		return std::string{Version};
	// nvidia: the last five digits of the third part followed by the fourth one padded to four, 15 and 8157 make 581.57
	auto digits{std::string{parts[2]} + std::string(4 - parts[3].size(), '0') + std::string{parts[3]}};
	if (digits.size() < 5)
		return std::string{Version};
	digits.erase(0, digits.size() - 5);
	auto const major{digits.substr(0, 3)};
	auto const minor{digits.substr(3)};
	return std::format("{}.{}", std::stoi(major), minor);
}

std::string DriverVersionFromVulkan(std::uint32_t const VendorId, std::uint32_t const Version)
{
	if (VendorId == hardware::vendor_nvidia)
		return std::format("{}.{:02}", Version >> 22, (Version >> 14) & 0xFFu);
#ifdef _WIN32
	if (VendorId == hardware::vendor_intel)
		return std::format("{}.{}", Version >> 14, Version & 0x3FFFu);
#endif
	// the packing of vulkan's own versions, which the others use
	return std::format("{}.{}.{}", Version >> 22, (Version >> 12) & 0x3FFu, Version & 0xFFFu);
}

// the JSON writer

JsonWriter::JsonWriter(std::span<char> Buffer) : m_buffer(Buffer)
{
	if (false == m_buffer.empty())
		m_buffer[0] = '\0';
	m_first.fill(true);
}

bool JsonWriter::Fits(std::size_t const Length) const
{
	// one more for the closing zero
	return (m_buffer.size() > reserve + 1) && (m_length + Length + reserve + 1 <= m_buffer.size());
}

void JsonWriter::Raw(std::string_view const Text)
{
	// what goes past the room kept at the end is dropped, the buffer keeps its closing zero
	if (m_length + Text.size() + 1 > m_buffer.size())
	{
		m_truncated = true;
		return;
	}
	std::ranges::copy(Text, m_buffer.begin() + static_cast<std::ptrdiff_t>(m_length));
	m_length += Text.size();
	m_buffer[m_length] = '\0';
}

void JsonWriter::Abandon()
{
	// a key written waits for its value, which won't come: a null keeps the object whole
	if (m_afterKey)
		Raw("null");
	m_afterKey = false;
	m_full = true;
	m_truncated = true;
}

bool JsonWriter::Begin(std::size_t const Needed)
{
	if (m_full)
	{
		Abandon();
		return false;
	}
	bool const comma{(false == m_afterKey) && (m_depth > 0) && (false == m_first[m_depth - 1])};
	if (false == Fits(Needed + (comma ? 1 : 0)))
	{
		Abandon();
		return false;
	}
	if (comma)
		Raw(",");
	if ((false == m_afterKey) && (m_depth > 0))
		m_first[m_depth - 1] = false;
	m_afterKey = false;
	return true;
}

void JsonWriter::Open(char const Bracket)
{
	if ((m_depth >= maxDepth) || (false == Begin(1)))
	{
		// its closing bracket is left out with it
		Abandon();
		++m_skipped;
		return;
	}
	Raw(std::string_view{&Bracket, 1});
	m_first[m_depth] = true;
	++m_depth;
}

void JsonWriter::Close(char const Bracket)
{
	if (m_skipped > 0)
	{
		--m_skipped;
		return;
	}
	if (m_depth == 0)
		return;
	if (m_afterKey)
		Abandon();
	--m_depth;
	Raw(std::string_view{&Bracket, 1});
}

void JsonWriter::BeginObject()
{
	Open('{');
}

void JsonWriter::EndObject()
{
	Close('}');
}

void JsonWriter::BeginArray()
{
	Open('[');
}

void JsonWriter::EndArray()
{
	Close(']');
}

void JsonWriter::Key(std::string_view const Name)
{
	// the key, its colon and room for the shortest value after it
	if (false == Begin(Name.size() + 3 + 4))
		return;
	Quoted(Name);
	Raw(":");
	m_afterKey = true;
}

void JsonWriter::String(std::string_view const Text)
{
	if (Begin(2))
		Quoted(Text);
}

void JsonWriter::Quoted(std::string_view const Text)
{
	Raw("\"");
	std::array<char, 7> scratch{};
	std::size_t index{0};
	while (index < Text.size())
	{
		auto const length{Utf8SequenceLength(Text, index)};
		std::string_view piece;
		if (length == 0)
			piece = "?";
		else if (length == 1)
			piece = EscapeOf(Text[index], scratch);
		if (piece.empty())
			piece = Text.substr(index, length);
		// the closing quote has its room kept
		if (false == Fits(piece.size()))
		{
			m_truncated = true;
			break;
		}
		Raw(piece);
		index += std::max<std::size_t>(length, 1);
	}
	Raw("\"");
}

void JsonWriter::Token(std::string_view const Text)
{
	if (Begin(Text.size()))
		Raw(Text);
}

void JsonWriter::Integer(std::int64_t const Value)
{
	std::array<char, 24> digits{};
	auto const result{std::to_chars(digits.data(), digits.data() + digits.size(), Value)};
	Token(std::string_view{digits.data(), result.ptr});
}

void JsonWriter::Unsigned(std::uint64_t const Value)
{
	std::array<char, 24> digits{};
	auto const result{std::to_chars(digits.data(), digits.data() + digits.size(), Value)};
	Token(std::string_view{digits.data(), result.ptr});
}

void JsonWriter::Number(double const Value, int const Decimals)
{
	std::array<char, 48> digits{};
	if (false == std::isfinite(Value))
	{
		Null();
		return;
	}
	if (auto const result{std::to_chars(digits.data(), digits.data() + digits.size(), Value, std::chars_format::fixed, Decimals)}; result.ec == std::errc{})
		Token(std::string_view{digits.data(), result.ptr});
	else
		Null();
}

void JsonWriter::Bool(bool const Value)
{
	Token(Value ? std::string_view{"true"} : std::string_view{"false"});
}

void JsonWriter::Null()
{
	Token("null");
}

void JsonWriter::Field(std::string_view const Name, std::string_view const Text)
{
	Key(Name);
	String(Text);
}

void JsonWriter::FieldInteger(std::string_view const Name, std::int64_t const Value)
{
	Key(Name);
	Integer(Value);
}

void JsonWriter::FieldBool(std::string_view const Name, bool const Value)
{
	Key(Name);
	Bool(Value);
}

void JsonWriter::FieldNull(std::string_view const Name)
{
	Key(Name);
	Null();
}

std::string_view JsonWriter::Text() const
{
	return {m_buffer.data(), m_length};
}

bool JsonWriter::Truncated() const
{
	return m_truncated;
}

} // namespace crashdump
