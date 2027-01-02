#include "stdafx.h"
#include "doctest.h"

#include "rendering/common/changedrecords.h"

#include <cstdint>
#include <span>
#include <utility>
#include <vector>

// which records of a buffer go to the gpu again: the ones which differ from what was sent, neighbours together

namespace
{

struct Record
{
	std::uint32_t id{0};
	float value{0.f};
};

// the runs as pairs of the first record and the count
std::vector<std::pair<std::size_t, std::size_t>> runsOf(std::vector<Record> const &Now, std::vector<Record> const &Sent)
{
	std::vector<std::pair<std::size_t, std::size_t>> result;
	for (auto const &run : gfx::ChangedRecords(std::span<Record const>{Now}, std::span<Record const>{Sent}))
		result.emplace_back(run.first, run.count);
	return result;
}

using Runs = std::vector<std::pair<std::size_t, std::size_t>>;

} // namespace

TEST_CASE("changed records: nothing is sent when nothing changed")
{
	std::vector<Record> const records{{1, 1.f}, {2, 2.f}, {3, 3.f}};
	CHECK(runsOf(records, records).empty());
	CHECK(runsOf({}, {}).empty());
}

TEST_CASE("changed records: all of them are sent when none was sent before")
{
	CHECK(runsOf({{1, 1.f}, {2, 2.f}, {3, 3.f}}, {}) == Runs{{0, 3}});
}

TEST_CASE("changed records: neighbours go together, the others apart")
{
	std::vector<Record> const sent{{1, 1.f}, {2, 2.f}, {3, 3.f}, {4, 4.f}, {5, 5.f}, {6, 6.f}};
	auto now{sent};
	now[0].value = 9.f;
	now[2].value = 9.f;
	now[3].id = 9;
	now[5].value = 9.f;
	CHECK(runsOf(now, sent) == Runs{{0, 1}, {2, 2}, {5, 1}});
}

TEST_CASE("changed records: what was added is sent, along with a changed neighbour")
{
	std::vector<Record> const sent{{1, 1.f}, {2, 2.f}};
	CHECK(runsOf({{1, 1.f}, {2, 2.f}, {3, 3.f}, {4, 4.f}}, sent) == Runs{{2, 2}});
	CHECK(runsOf({{1, 1.f}, {2, 9.f}, {3, 3.f}}, sent) == Runs{{1, 2}});
}

TEST_CASE("changed records: fewer records than sent before send only what differs")
{
	CHECK(runsOf({{1, 1.f}}, {{1, 1.f}, {2, 2.f}}).empty());
	CHECK(runsOf({{7, 1.f}}, {{1, 1.f}, {2, 2.f}}) == Runs{{0, 1}});
}
