/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <cstdint>

// how much a file of a scenery takes of the game: a broken one ends with a line in the log rather than with the memory or the stack.
// each limit is many times what the largest scenery takes. measured 24.12.2026:
//                                               tomaszewo    linia61     the most of any scenery
//  the fields of a file .eu07, unpacked         11.5 MB      12.3 MB     12.3 MB
//  the same against the bytes of the file       19 times     18 times    21 times
//  the text of a scenario                       29 KB        25 KB       136 KB
//  the includes inside one another              3            3           5 (linia_107_objazdy)
//  the files included by a scenario             27,575       64,203      556,898 (calkowo_v2_osobb_jar_noc)
//  a word                                       122          80          181
namespace world_source_limits {

inline constexpr std::uint64_t mebibyte{std::uint64_t{1} << 20};
// a file of the binary form: its fields unpacked, and past free_size how many times the bytes of the file they are
inline constexpr std::uint64_t most_file{2048 * mebibyte};
inline constexpr std::uint64_t most_ratio{1000};
inline constexpr std::uint64_t free_size{64 * mebibyte};
// the text put together of a stored scenario and its packages
inline constexpr std::uint64_t most_scenario_text{256 * mebibyte};
// a word of a file with the parameters of its include put in
inline constexpr std::size_t most_word{std::size_t{1} << 20};
// the includes inside one another, and the files included for one the loader reads
inline constexpr int most_include_depth{64};
inline constexpr std::size_t most_includes{10'000'000};
// the include directives read inside one another, as they are where an include misses its end: no scenery has two (30.12.2026)
inline constexpr int most_open_directives{64};
// the random sets ("[ a b ]") read inside one another, as they are where a set misses its "]": three at the most (30.12.2026)
inline constexpr int most_open_sets{64};
// the blocks of a material file inside one another: no file has two (30.12.2026)
inline constexpr int most_open_blocks{64};

} // namespace world_source_limits
