#include "stdafx.h"
#include "doctest.h"
#include "utilities/dumpscrub.h"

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
	auto share{stack_with("\\\\server\\games", 48)};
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
