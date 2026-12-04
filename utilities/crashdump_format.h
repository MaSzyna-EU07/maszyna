/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once
// the parts of the crash report that don't depend on the system, so that they are built and tested everywhere: the identifier
// of a report, the JSON it is described in (crash.json), the phases of a run and what it was busy with, and the names and the
// versions of the graphics drivers. what runs while the report of a crash is written allocates nothing

#include <array>
#include <mutex>
#include <optional>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <stdexcept>
#include <string_view>

namespace crashdump
{

// the version of crash.json; a field added keeps it, a field whose meaning changes or which goes away raises it
constexpr std::string_view reportSchema{"eu07.crash/1"};

// where a run was when it ended, in the order a run goes through them
enum class Phase : std::uint8_t
{
	startup,
	gfxInit,
	sceneryLoading,
	firstFrame,
	running,
	editor,
	exit
};
std::string_view PhaseName(Phase Value);

// what a thread was busy with, each kept apart: the file being parsed (a scenery, a vehicle's .fiz, a .mmd...), the model
// and the texture being loaded, the shader being compiled, the step of the renderer. kept per thread, so a texture streamed
// on another thread doesn't overwrite what the crashed thread was doing
enum class Activity : std::uint8_t
{
	file,
	model,
	texture,
	shader,
	renderer,
	count
};
std::string_view ActivityName(Activity Value);
inline constexpr std::size_t activityCapacity{384};
// the system's id of the calling thread, the one a crash report names
std::uint32_t CurrentThreadId();
// what the calling thread is busy with in Slot, empty when it is done with it
void SetActivity(Activity Slot, std::string_view Text);
// what the calling thread holds in Slot
std::string_view ActivityText(Activity Slot);
// what thread Thread holds in Slot, read without a lock where the report of a crash is written: empty for a thread that
// never set anything (or that the table had no room for)
std::string_view ActivityTextOf(std::uint32_t Thread, Activity Slot);
// sets Slot of the calling thread for as long as it lives, then puts back what was there before: a texture loaded while a
// model loads leaves the model in its slot, and nested files leave the outer one
class ActivityScope
{
  public:
	ActivityScope(Activity Slot, std::string_view Text);
	~ActivityScope();
	ActivityScope(ActivityScope const &) = delete;
	ActivityScope &operator=(ActivityScope const &) = delete;

  private:
	Activity m_slot;
	std::array<char, activityCapacity> m_previous{};
	std::size_t m_previousLength{0};
};

// what made the report: a crash of the process, or an error the simulator ended with or reported itself
enum class ReportKind : std::uint8_t
{
	crash,
	fatalError,
	noDump
};
std::string_view ReportKindName(ReportKind Value);

// a crash made on purpose (-crashtest <kind> [startup|afterload]), to try the reporting on a build as people get it
enum class CrashTestKind : std::uint8_t
{
	accessViolation,
	cppException,
	abort,
	stackOverflow,
	fastFail,
	// an error reported first (crashdump::ReportFatal), then the access violation: two reports of one run
	errorThenCrash
};
enum class CrashTestMoment : std::uint8_t
{
	// as soon as the command line is read
	startup,
	// at the first frame drawn with the scenery loaded
	afterLoad
};
struct CrashTest
{
	CrashTestKind kind;
	CrashTestMoment moment;
};
// "av", "cpp", "abort", "stack", "fastfail" or "fatal", and "startup" (also when empty) or "afterload"; nothing for anything else
std::optional<CrashTest> ParseCrashTest(std::string_view Kind, std::string_view Moment);
// the crash made when its moment comes; one at a time
void ArmCrashTest(CrashTest Test);
// makes the crash armed for Moment, if any; returns otherwise
// what -crashtest cpp throws, and nothing catches
class CrashTestException : public std::logic_error
{
  public:
	using std::logic_error::logic_error;
};
void TriggerCrashTest(CrashTestMoment Moment);
// whether the crash armed for Moment is to follow an error reported first, which its caller reports (crashdump::ReportFatal)
bool CrashTestReportsFirst(CrashTestMoment Moment);

using ReportId = std::array<std::byte, 16>;
// a random identifier as a version 4 UUID: Random with its version and variant bits set
ReportId MakeReportId(ReportId Random);
// 8-4-4-4-12 lowercase hex digits
std::string FormatUuid(ReportId const &Id);
// what a player reads out or types in: "MSZ-" and the first 50 bits in two groups of five Crockford base32 digits, which leave
// out the letters taken for digits (I, L, O, U)
std::string FormatShortId(ReportId const &Id);

// the maker of a graphics card by its PCI vendor id: "nvidia", "amd", "intel"... or "unknown"
std::string_view GpuVendorName(std::uint32_t VendorId);
// the architecture of a graphics chip by its PCI ids, as far as the ranges of the device ids tell it; "unknown" where they don't.
// what the report says, not what any decision of the renderer is based on
std::string_view GpuArchitecture(std::uint32_t VendorId, std::uint32_t DeviceId);
// the version of the driver as its maker numbers it, from the version Windows gives ("32.0.15.8157" of nvidia is 581.57);
// the version as given where the maker's numbering isn't known
std::string DriverVersionFromWindows(std::uint32_t VendorId, std::string_view Version);
// the same from the driverVersion of vulkan, which each maker packs in its own way
std::string DriverVersionFromVulkan(std::uint32_t VendorId, std::uint32_t Version);

// writes JSON into a buffer given to it, without allocating, and keeps it valid when the buffer runs out: a string is cut where
// it no longer fits, and the brackets still open are always closed. text that isn't valid UTF-8 has its stray bytes replaced
class JsonWriter
{
  public:
	explicit JsonWriter(std::span<char> Buffer);

	void BeginObject();
	void EndObject();
	void BeginArray();
	void EndArray();
	void Key(std::string_view Name);
	void String(std::string_view Text);
	void Integer(std::int64_t Value);
	void Unsigned(std::uint64_t Value);
	void Number(double Value, int Decimals);
	void Bool(bool Value);
	void Null();

	void Field(std::string_view Name, std::string_view Text);
	void FieldInteger(std::string_view Name, std::int64_t Value);
	void FieldBool(std::string_view Name, bool Value);
	void FieldNull(std::string_view Name);

	// the JSON written so far; whole once every bracket opened has been closed
	std::string_view Text() const;
	// something didn't fit and was cut or left out
	bool Truncated() const;

  private:
	static constexpr std::size_t maxDepth{16};
	// room kept at the end for the brackets still to close and a value cut short
	static constexpr std::size_t reserve{2 * maxDepth + 8};

	// starts a value or a key that needs Needed characters, with the comma before it; false when it doesn't fit, and from then
	// on only the brackets still open are closed
	bool Begin(std::size_t Needed);
	void Abandon();
	void Open(char Bracket);
	void Close(char Bracket);
	bool Fits(std::size_t Length) const;
	void Raw(std::string_view Text);
	void Quoted(std::string_view Text);
	void Token(std::string_view Text);

	std::span<char> m_buffer;
	std::size_t m_length{0};
	std::size_t m_depth{0};
	// the brackets opened when nothing fitted any more, whose closing ones are left out too
	std::size_t m_skipped{0};
	std::array<bool, maxDepth> m_first{};
	bool m_afterKey{false};
	bool m_full{false};
	bool m_truncated{false};
};

} // namespace crashdump
