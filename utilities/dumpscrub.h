#pragma once

// blanks what the dump people send keeps of the text a thread had on its stack, folders of the player among it:
// - the paths MiniDumpFilterMemory leaves in the stack memory
// - the parts of the thread contexts nothing was written to. a context of an exception is laid out on the stack of the
//   thread, and the system fills in the registers only: its reserved fields, and the extended state (XSAVE) of the
//   components at rest, keep what the stack held there before. with AMX that is over 8 kB of it
// no Windows in it, so it's tested everywhere

#include <algorithm>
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

// the little-endian number of that many bytes at that byte; 0 where the data ends before it does
inline std::uint64_t Number(unsigned char const *Data, std::size_t const Size, std::uint64_t const At, std::size_t const Bytes)
{
	if (At + Bytes > Size)
	{
		return 0;
	}
	std::uint64_t value{0};
	for (std::size_t byte{0}; byte < Bytes; ++byte)
	{
		value |= static_cast<std::uint64_t>(Data[At + byte]) << (8 * byte);
	}
	return value;
}

// zeroes the bytes from First up to Last, or to the end of the data
inline void Clear(unsigned char *Data, std::size_t const Size, std::size_t const First, std::size_t const Last)
{
	if (First < std::min(Last, Size))
	{
		std::fill(Data + First, Data + std::min(Last, Size), static_cast<unsigned char>(0));
	}
}

// the size of a component of the extended state by its number, as the processors define it; 0 for one not known here
inline std::size_t ComponentSize(unsigned const Component)
{
	switch (Component)
	{
	case 2: // the upper halves of ymm0-15
		return 256;
	case 3: // the bounds registers and their configuration
	case 4:
	case 5: // the mask registers
	case 17: // the configuration of the tiles
		return 64;
	case 6: // the upper halves of zmm0-15
		return 512;
	case 7: // zmm16-31
		return 1024;
	case 9: // the protection keys
		return 8;
	case 11: // the shadow stack of user mode
		return 16;
	case 18: // the tiles
		return 8192;
	default:
		return 0;
	}
}

// zeroes the components of the extended state that weren't written. State starts with the header of the XSAVE area: the
// mask of the components written, then the one of those given room in the compacted format. the processor writes no
// component which is at rest, and a debugger takes it for zeros by the same mask
inline void ClearUnwrittenState(unsigned char *State, std::size_t const Size)
{
	constexpr std::size_t headersize{64};
	// the components 0 and 1, x87 and sse, are in the context itself
	auto const written{Number(State, Size, 0, 8) & ~std::uint64_t{3}};
	auto const layout{Number(State, Size, 8, 8)};
	auto const compacted{(layout >> 63) != 0};
	Clear(State, Size, 16, headersize);
	auto at{headersize};
	for (unsigned component{2}; (component < 63) && ((written >> component) != 0); ++component)
	{
		if ((((compacted ? layout : written) >> component) & 1) == 0)
		{
			continue;
		}
		auto const size{ComponentSize(component)};
		// the other format has its places from the processor, but for the first one
		if ((size == 0) || ((false == compacted) && (component != 2)))
		{
			// where the components from here on lie isn't known: they stay
			return;
		}
		if (component >= 17)
		{
			// the tiles start at a multiple of 64
			auto const start{(at + 63) / 64 * 64};
			Clear(State, Size, at, start);
			at = start;
		}
		if (((written >> component) & 1) == 0)
		{
			Clear(State, Size, at, at + size);
		}
		at += size;
	}
	Clear(State, Size, at, Size);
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

// zeroes what no register was written to in a thread context of x64 (CONTEXT of winnt.h, with the extended state behind it
// or without), and blanks the paths in its vector registers. the registers a walk needs are left alone
inline void ScrubContext(unsigned char *Data, std::size_t const Size)
{
	constexpr std::size_t contextsize{0x4d0};
	constexpr std::uint64_t amd64flag{0x100000};
	constexpr std::uint64_t xstateflag{0x40};
	auto const flags{scrub::Number(Data, Size, 0x30, 4)};
	if ((Size < contextsize) || ((flags & amd64flag) == 0))
	{
		return;
	}
	// P1Home-P6Home, room for the parameters of a call
	scrub::Clear(Data, Size, 0, 0x30);
	// from the reserved end of the fxsave area to the end: VectorRegister, which Windows has no use for, and the records of
	// the last branch, which it has only for a debugger
	scrub::Clear(Data, Size, 0x2a0, contextsize);
	// xmm0-15
	ScrubPaths(Data + 0x1a0, 0x100);

	// CONTEXT_EX: where the parts of the context lie, from CONTEXT_EX itself; the extended state is the third
	constexpr std::size_t partsend{contextsize + 24};
	auto const offset{static_cast<std::int32_t>(static_cast<std::uint32_t>(scrub::Number(Data, Size, contextsize + 16, 4)))};
	auto const state{contextsize + static_cast<std::size_t>(std::max(offset, 0))};
	if (((flags & xstateflag) == 0) || (state < partsend) || (state >= Size))
	{
		scrub::Clear(Data, Size, partsend, Size);
		return;
	}
	scrub::Clear(Data, Size, partsend, state);
	scrub::ClearUnwrittenState(Data + state, Size - state);
	// past the header of the extended state, whose masks are no text
	constexpr std::size_t headersize{64};
	if (Size - state > headersize)
	{
		ScrubPaths(Data + state + headersize, Size - state - headersize);
	}
}

// scrubs a whole minidump: the stacks and the contexts of its threads and the context of its exception. the streams only point
// at them, they lie outside of every stream. false when it isn't a minidump with a whole list of threads
inline bool ScrubDump(unsigned char *Data, std::size_t const Size)
{
	constexpr std::uint64_t signature{0x504d444d};
	constexpr std::uint64_t threadliststream{3};
	constexpr std::uint64_t exceptionstream{6};
	constexpr std::size_t directoryentry{12};
	constexpr std::size_t threadsize{48};
	if (scrub::Number(Data, Size, 0, 4) != signature)
	{
		return false;
	}
	auto const number = [Data, Size](std::uint64_t const At) { return scrub::Number(Data, Size, At, 4); };
	// the size and the place in the file of a block, as MINIDUMP_LOCATION_DESCRIPTOR has them
	auto const scrubcontext = [Data, Size, number](std::uint64_t const Location)
	{
		auto const size{number(Location)};
		auto const start{number(Location + 4)};
		if (start + size <= Size)
		{
			ScrubContext(Data + start, static_cast<std::size_t>(size));
		}
	};
	auto const scrubstack = [Data, Size, number](std::uint64_t const Descriptor)
	{
		// the block starts at the stack pointer, aligned to 8 as the scrubbing needs
		auto const skip{(8 - number(Descriptor) % 8) % 8};
		auto const size{number(Descriptor + 8)};
		auto const start{number(Descriptor + 12)};
		if ((size > skip) && (start + size <= Size))
		{
			ScrubPaths(Data + start + skip, static_cast<std::size_t>(size - skip));
		}
	};

	bool threadsfound{false};
	auto const streams{number(8)};
	auto const directory{number(12)};
	for (std::uint64_t index{0}; (index < streams) && (directory + (index + 1) * directoryentry <= Size); ++index)
	{
		auto const entry{directory + index * directoryentry};
		auto const stream{number(entry + 8)};
		if (number(entry) == exceptionstream)
		{
			scrubcontext(stream + 160);
		}
		else if (number(entry) == threadliststream)
		{
			auto const threads{number(stream)};
			if (stream + 4 + threads * threadsize > Size)
			{
				return false;
			}
			for (auto thread{stream + 4}; thread < stream + 4 + threads * threadsize; thread += threadsize)
			{
				scrubstack(thread + 24);
				scrubcontext(thread + 40);
			}
			threadsfound = true;
		}
	}
	return threadsfound;
}

} // namespace crashdump
