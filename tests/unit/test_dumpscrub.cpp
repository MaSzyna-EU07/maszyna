#include "stdafx.h"
#include "doctest.h"
#include "utilities/dumpscrub.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

namespace
{

// a block of stack with the bytes put at an offset, zeros elsewhere
std::vector<unsigned char> stack_with(std::string_view const Bytes, std::size_t const At)
{
	std::vector<unsigned char> stack(256, 0);
	std::memcpy(stack.data() + At, Bytes.data(), Bytes.size());
	return stack;
}

std::string wide(std::string_view const Text)
{
	std::string result;
	for (char const character : Text)
	{
		result += character;
		result += '\0';
	}
	return result;
}

bool holds(std::vector<unsigned char> const &Stack, std::string_view const Text)
{
	return std::string_view{reinterpret_cast<char const *>(Stack.data()), Stack.size()}.find(Text) != std::string_view::npos;
}

void put(std::vector<unsigned char> &Data, std::size_t const At, std::uint64_t const Value, std::size_t const Bytes)
{
	for (std::size_t byte{0}; byte < Bytes; ++byte)
	{
		Data[At + byte] = static_cast<unsigned char>(Value >> (8 * byte));
	}
}

bool all(std::vector<unsigned char> const &Data, std::size_t const First, std::size_t const Last, unsigned char const Value)
{
	return std::all_of(Data.begin() + static_cast<std::ptrdiff_t>(First), Data.begin() + static_cast<std::ptrdiff_t>(Last),
	                   [Value](unsigned char const Byte) { return Byte == Value; });
}

// where the extended state of the contexts made here starts, as in the dump of a CI run: the exception record is before it
constexpr std::size_t statestart{0x5c0};
constexpr std::uint64_t compactedformat{std::uint64_t{1} << 63};
constexpr std::uint64_t ymm{1 << 2};
constexpr std::uint64_t avx512{(1 << 5) | (1 << 6) | (1 << 7)};
constexpr std::uint64_t amx{(1 << 17) | (1 << 18)};

// a context of x64 every byte of which is left from before (0xee), but for its flags and where its parts are: Written and
// Layout are the masks of the header of its extended state
std::vector<unsigned char> stale_context(std::uint64_t const Written, std::uint64_t const Layout, std::size_t const Size)
{
	std::vector<unsigned char> context(Size, 0xee);
	put(context, 0x30, 0x10005f, 4);
	if (Size > statestart)
	{
		put(context, 0x4d0 + 16, statestart - 0x4d0, 4);
		put(context, 0x4d0 + 20, Size - statestart, 4);
		put(context, statestart, Written, 8);
		put(context, statestart + 8, Layout, 8);
	}
	return context;
}

} // namespace

TEST_CASE("dump scrub: a folder is blanked, in 8-bit text and in UTF-16, at any offset")
{
	for (std::size_t at{16}; at < 24; ++at)
	{
		auto narrow{stack_with("D:\\a\\_temp\\crashtest", at)};
		CHECK(crashdump::ScrubPaths(narrow.data(), narrow.size()) == 1);
		CHECK_FALSE(holds(narrow, "crashtest"));
		auto utf16{stack_with(wide("c:/Users/Jan Kowalski/MaSzyna"), at)};
		CHECK(crashdump::ScrubPaths(utf16.data(), utf16.size()) > 0);
		CHECK_FALSE(holds(utf16, wide("Kowalski")));
	}
}

TEST_CASE("dump scrub: a name of the profile with other letters and what is left of a path go too")
{
	auto utf8{stack_with("C:\\Users\\Mi\xc5\x82osz\\log.txt", 32)};
	crashdump::ScrubPaths(utf8.data(), utf8.size());
	CHECK_FALSE(holds(utf8, "osz"));
	auto tail{stack_with("\\Users\\Jan\\log.txt", 40)};
	crashdump::ScrubPaths(tail.data(), tail.size());
	CHECK_FALSE(holds(tail, "Jan"));
	auto share{stack_with(R"(\\server\games)", 48)};
	crashdump::ScrubPaths(share.data(), share.size());
	CHECK_FALSE(holds(share, "games"));
}

TEST_CASE("dump scrub: addresses of the walk and other text stay")
{
	// a return address into a module right after a path which has no end of its own, and one of the stack
	std::string bytes{"C:\\game\\"};
	bytes += std::string{"\xd4\xc3\xb2\xa1\xf6\x7f\x00\x00", 8};
	bytes += std::string{"\x00\xf0\x7f\x5a\xd4\x00\x00\x00", 8};
	bytes += "no path: a/b\\c";
	auto stack{stack_with(bytes, 16)};
	auto const before{stack};
	CHECK(crashdump::ScrubPaths(stack.data(), stack.size()) == 1);
	CHECK(std::memcmp(stack.data() + 24, before.data() + 24, stack.size() - 24) == 0);
	CHECK_FALSE(holds(stack, "game"));
}

TEST_CASE("dump scrub: a context of an exception keeps its registers and nothing the stack held before")
{
	// the extended state of a processor with avx-512 and amx, none of it written: the path lay where the tiles would
	auto context{stale_context(0, compactedformat | ymm | avx512 | amx, 0x2d2f)};
	auto const path{wide("D:\\a\\_temp\\crashtest\\crashdumps\\session.json")};
	std::memcpy(context.data() + 0x2590, path.data(), path.size());
	auto const before{context};
	crashdump::ScrubContext(context.data(), context.size());
	CHECK_FALSE(holds(context, wide("crashtest")));
	// the flags, the segments, the debug registers, the integer registers with rip, and the fxsave area up to xmm15
	CHECK(std::memcmp(context.data() + 0x30, before.data() + 0x30, 0x2a0 - 0x30) == 0);
	// where the parts are, and the masks of the extended state
	CHECK(std::memcmp(context.data() + 0x4d0, before.data() + 0x4d0, 24) == 0);
	CHECK(std::memcmp(context.data() + statestart, before.data() + statestart, 16) == 0);
	// the rest was never written
	CHECK(all(context, 0, 0x30, 0));
	CHECK(all(context, 0x2a0, 0x4d0, 0));
	CHECK(all(context, 0x4d0 + 24, statestart, 0));
	CHECK(all(context, statestart + 16, context.size(), 0));
}

TEST_CASE("dump scrub: the components of the extended state that were written stay")
{
	auto const size{statestart + 64 + 256 + 64 + 512 + 1024 + 64 + 8192};
	auto const state{statestart + 64};
	SUBCASE("the upper halves of ymm alone")
	{
		auto context{stale_context(ymm, compactedformat | ymm | avx512 | amx, size)};
		crashdump::ScrubContext(context.data(), context.size());
		CHECK(all(context, state, state + 256, 0xee));
		CHECK(all(context, state + 256, size, 0));
	}
	SUBCASE("zmm16-31 behind components at rest")
	{
		auto context{stale_context(1 << 7, compactedformat | ymm | avx512 | amx, size)};
		crashdump::ScrubContext(context.data(), context.size());
		CHECK(all(context, state, state + 256 + 64 + 512, 0));
		CHECK(all(context, state + 256 + 64 + 512, state + 256 + 64 + 512 + 1024, 0xee));
		CHECK(all(context, state + 256 + 64 + 512 + 1024, size, 0));
	}
	SUBCASE("the tiles, from a multiple of 64 behind the 16 bytes of the shadow stack")
	{
		auto context{stale_context(1 << 18, compactedformat | ymm | (1 << 11) | amx, size)};
		crashdump::ScrubContext(context.data(), context.size());
		auto const tiles{state + 256 + 64 + 64};
		CHECK(all(context, state, tiles, 0));
		CHECK(all(context, tiles, tiles + 8192, 0xee));
		CHECK(all(context, tiles + 8192, size, 0));
	}
	SUBCASE("the format which isn't compacted")
	{
		auto context{stale_context(ymm, 0, size)};
		crashdump::ScrubContext(context.data(), context.size());
		CHECK(all(context, state, state + 256, 0xee));
		CHECK(all(context, state + 256, size, 0));
	}
	SUBCASE("a component of unknown size and all behind it, less the paths")
	{
		auto context{stale_context(std::uint64_t{1} << 19, compactedformat | ymm | (1 << 19), size)};
		auto const path{std::string{"C:\\Users\\Jan"} + '\0'};
		std::memcpy(context.data() + state + 1024, path.data(), path.size());
		crashdump::ScrubContext(context.data(), context.size());
		CHECK(all(context, state, state + 256, 0));
		CHECK(all(context, state + 256, state + 1024, 0xee));
		CHECK_FALSE(holds(context, "Jan"));
		CHECK(all(context, state + 1024 + path.size(), size, 0xee));
	}
}

TEST_CASE("dump scrub: a context without an extended state, one cut short and one of another processor")
{
	auto plain{stale_context(0, 0, 0x4d0)};
	std::memcpy(plain.data() + 0x2d0, "\"session_id\"", 12);
	std::memcpy(plain.data() + 0x1a0, "C:\\Users\\Jan\0\0\0", 16);
	crashdump::ScrubContext(plain.data(), plain.size());
	CHECK_FALSE(holds(plain, "session_id"));
	CHECK_FALSE(holds(plain, "Jan"));
	CHECK(all(plain, 0x38, 0x1a0, 0xee));
	CHECK(all(plain, 0x1b0, 0x2a0, 0xee));

	// the part of the extended state lies past the end
	auto cut{stale_context(0, compactedformat, 0x2d2f)};
	cut.resize(0x500);
	crashdump::ScrubContext(cut.data(), cut.size());
	CHECK(all(cut, 0x4d0 + 24, 0x500, 0));

	std::vector<unsigned char> other(0x390, 0xee);
	auto const before{other};
	crashdump::ScrubContext(other.data(), other.size());
	CHECK(other == before);
}

TEST_CASE("dump scrub: of a whole minidump the stacks and the contexts are scrubbed, the rest the streams point at stays")
{
	constexpr std::size_t directory{0x20};
	constexpr std::size_t threads{0x80};
	constexpr std::size_t exception{0x100};
	constexpr std::size_t modules{0x200};
	constexpr std::size_t name{0x300};
	constexpr std::size_t record{0x380};
	constexpr std::size_t stack{0x400};
	constexpr std::size_t threadcontext{0x500};
	// at no multiple of 8, as MiniDumpWriteDump puts them one after the other
	constexpr std::size_t exceptioncontext{0xa36};
	auto const context{stale_context(0, compactedformat | ymm | avx512 | amx, 0x2d2f)};
	std::vector<unsigned char> dump(exceptioncontext + context.size(), 0);
	put(dump, 0, 0x504d444d, 4);
	put(dump, 8, 3, 4);
	put(dump, 12, directory, 4);
	auto const stream = [&dump](std::size_t const Index, std::uint64_t const Type, std::uint64_t const Size, std::uint64_t const At)
	{
		put(dump, directory + Index * 12, Type, 4);
		put(dump, directory + Index * 12 + 4, Size, 4);
		put(dump, directory + Index * 12 + 8, At, 4);
	};
	stream(0, 3, 4 + 48, threads);
	stream(1, 4, 4 + 108, modules);
	stream(2, 6, 168, exception);
	// one thread: its stack from an address which isn't a multiple of 8, and its context
	put(dump, threads, 1, 4);
	put(dump, threads + 4 + 24, 0x7ff00c, 8);
	put(dump, threads + 4 + 32, 0x80, 4);
	put(dump, threads + 4 + 36, stack, 4);
	put(dump, threads + 4 + 40, 0x4d0, 4);
	put(dump, threads + 4 + 44, threadcontext, 4);
	put(dump, exception + 160, context.size(), 4);
	put(dump, exception + 164, exceptioncontext, 4);
	// a module: its name and its debug record
	put(dump, modules, 1, 4);
	put(dump, modules + 4 + 20, name, 4);
	put(dump, modules + 4 + 76, 0x40, 4);
	put(dump, modules + 4 + 80, record, 4);
	auto const modulename{wide("eu07.exe")};
	put(dump, name, modulename.size(), 4);
	std::memcpy(dump.data() + name + 4, modulename.data(), modulename.size());
	std::memcpy(dump.data() + record, "RSDS0123456789abcdef\1\0\0\0eu07.pdb", 32);
	std::memcpy(dump.data() + stack + 0x14, "C:\\Users\\Jan", 12);
	auto const plain{stale_context(0, 0, 0x4d0)};
	std::memcpy(dump.data() + threadcontext, plain.data(), plain.size());
	std::memcpy(dump.data() + exceptioncontext, context.data(), context.size());
	auto const path{wide("D:\\a\\_temp\\crashtest")};
	std::memcpy(dump.data() + exceptioncontext + 0x2590, path.data(), path.size());

	auto const before{dump};
	REQUIRE(crashdump::ScrubDump(dump.data(), dump.size()));
	CHECK_FALSE(holds(dump, "Jan"));
	CHECK_FALSE(holds(dump, wide("crashtest")));
	CHECK(std::memcmp(dump.data(), before.data(), stack) == 0);
	CHECK(all(dump, threadcontext + 0x2a0, threadcontext + 0x4d0, 0));
	for (auto const start : {threadcontext, exceptioncontext})
	{
		CHECK(all(dump, start + 0x38, start + 0x2a0, 0xee));
	}

	// what isn't a whole minidump isn't passed as scrubbed
	CHECK_FALSE(crashdump::ScrubDump(dump.data(), threads + 40));
	dump[0] = 'X';
	CHECK_FALSE(crashdump::ScrubDump(dump.data(), dump.size()));
}
