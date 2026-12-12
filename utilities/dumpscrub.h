#pragma once

// blanks the paths left over in the stack memory of the dump people send: MiniDumpFilterMemory keeps some of the text a
// thread had on its stack, folders of the player among it. no Windows in it, so it's tested everywhere

#include <cstddef>
#include <cstdint>
#include <initializer_list>

namespace crashdump
{

namespace scrub
{

// the character at that byte, as 8-bit text (Width 1) or UTF-16 (Width 2); 0 past the end
inline std::uint32_t Unit(unsigned char const *Data, std::size_t const Size, std::size_t const At, std::size_t const Width)
{
	if (At + Width > Size)
	{
		return 0;
	}
	return Width == 1 ? Data[At] : static_cast<std::uint32_t>(Data[At]) | (static_cast<std::uint32_t>(Data[At + 1]) << 8);
}

inline bool IsSlash(std::uint32_t const Character)
{
	return (Character == '\\') || (Character == '/');
}

// a byte which no text ends an address with
inline bool IsBinary(unsigned char const Byte)
{
	return ((Byte != 0) && (Byte < 0x20)) || (Byte >= 0x7f);
}

// a pointer of a 64-bit process in an aligned slot of the stack: the walk needs it, the blanking leaves it. its two top
// bytes are zero and those below them are no end of a text
inline bool IsAddress(unsigned char const *Data, std::size_t const Size, std::size_t const At)
{
	auto const slot{At - (At % 8)};
	return (slot + 8 <= Size) && (Data[slot + 6] == 0) && (Data[slot + 7] == 0) && (IsBinary(Data[slot + 4]) || IsBinary(Data[slot + 5]));
}

// whether a path starts here: "C:\", "\\server" or what is left of a path of a profile, "\Users\"
inline bool IsPathStart(unsigned char const *Data, std::size_t const Size, std::size_t const At, std::size_t const Width)
{
	auto const unit = [Data, Size, At, Width](std::size_t const Index) { return Unit(Data, Size, At + Index * Width, Width); };
	auto const first{unit(0)};
	auto const letter = [](std::uint32_t const Character) { return ((Character | 0x20) >= 'a') && ((Character | 0x20) <= 'z') && (Character < 0x80); };
	if (letter(first))
	{
		return (unit(1) == ':') && IsSlash(unit(2));
	}
	if (false == IsSlash(first))
	{
		return false;
	}
	if (IsSlash(unit(1)))
	{
		return letter(unit(2)) && letter(unit(3));
	}
	std::size_t index{1};
	for (char const expected : {'u', 's', 'e', 'r', 's'})
	{
		if ((unit(index++) | 0x20) != static_cast<std::uint32_t>(expected))
		{
			return false;
		}
	}
	return IsSlash(unit(index));
}

// zeroes the text from here to its end: a control character, or an address
inline void Blank(unsigned char *Data, std::size_t const Size, std::size_t At, std::size_t const Width)
{
	while ((Unit(Data, Size, At, Width) >= 0x20) && (false == IsAddress(Data, Size, At)))
	{
		for (std::size_t byte{0}; byte < Width; ++byte)
		{
			Data[At++] = 0;
		}
	}
}

} // namespace scrub

// blanks every path in a block of stack memory which starts at an address divisible by 8, in 8-bit text and in UTF-16.
// returns how many were found
inline std::size_t ScrubPaths(unsigned char *Data, std::size_t const Size)
{
	std::size_t found{0};
	for (std::size_t const width : {std::size_t{2}, std::size_t{1}})
	{
		for (std::size_t at{0}; at < Size; ++at)
		{
			if (scrub::IsPathStart(Data, Size, at, width) && (false == scrub::IsAddress(Data, Size, at)))
			{
				scrub::Blank(Data, Size, at, width);
				++found;
			}
		}
	}
	return found;
}

} // namespace crashdump
