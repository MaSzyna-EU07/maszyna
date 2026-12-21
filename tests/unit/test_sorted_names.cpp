#include "stdafx.h"

#include "doctest.h"

#include "scene/sortednames.h"

#include <algorithm>
#include <string>
#include <vector>

namespace
{
// what the map looked up before: the places of the names starting with Prefix, going through all of them in order
std::vector<std::size_t> scanned(std::vector<std::string> const &Names, std::string const &Prefix)
{
	std::vector<std::size_t> found;
	for (std::size_t index = 0; index < Names.size(); ++index)
		if (Names[index].starts_with(Prefix))
			found.push_back(index);
	return found;
}

scene::sorted_names sorted(std::vector<std::string> const &Names)
{
	scene::sorted_names result;
	for (std::size_t index = 0; index < Names.size(); ++index)
		result.emplace_back(Names[index], index);
	std::ranges::sort(result);
	return result;
}
} // namespace

TEST_CASE("sorted names: the names starting with a name are the ones a scan of the whole list finds, in its order")
{
	// names which are the starts of others, repeated ones, other cases, and the ones sorted between them
	std::vector<std::string> const names{"s1_sem_mem", "s10",   "s1",    "s1a_sem1", "s1",  "S1",   "s",   "s1_",
	                                     "s0",         "s2",    "s1/1", "s10_a",    "",    "s1\x7f", "s1~", "t"};
	auto const list{sorted(names)};
	for (std::string const prefix : {"s1", "s10", "s1_", "s", "S1", "", "s2", "s3", "t", "u", "s1_sem_mem", "s1_sem_mem_x"})
	{
		CAPTURE(prefix);
		CHECK(scene::places_starting_with(list, prefix) == scanned(names, prefix));
	}
}

TEST_CASE("sorted names: an empty list finds nothing")
{
	CHECK(scene::places_starting_with(scene::sorted_names{}, "s1").empty());
	CHECK(scene::places_starting_with(scene::sorted_names{}, "").empty());
}
