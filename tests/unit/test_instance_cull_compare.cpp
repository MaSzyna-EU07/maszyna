#include "stdafx.h"
#include "doctest.h"
#include "rendering/common/instancecull.h"
#include "utilities/Globals.h"

#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

namespace {

// the culling without a backend: the counters of the gpu come from the test
class scripted_cull : public gfx::instance_cull
{
  public:
	// the cpu counted these in a frame
	void cpu_counted(unsigned int const Frame, std::vector<std::uint32_t> const &Counts)
	{
		std::uint64_t total{0};
		for (auto const count : Counts)
			total += count;
		m_cpupasses.emplace_back(Frame, Counts, total);
	}
	// the gpu counted these in a frame
	void gpu_counted(unsigned int const Frame, std::vector<std::uint32_t> const &Counts)
	{
		m_arrived.assign(gl::INSTANCE_COUNTER_HEADER + Counts.size(), 0);
		std::uint64_t total{0};
		for (std::size_t entry = 0; entry < Counts.size(); ++entry)
		{
			m_arrived[gl::INSTANCE_COUNTER_HEADER + entry] = Counts[entry];
			total += Counts[entry];
		}
		m_arrived[0] = Frame;
		m_arrived[1] = static_cast<std::uint32_t>(total);
		m_arrived[2] = static_cast<std::uint32_t>(Counts.size());
		m_pending = true;
	}
	std::string panel() const
	{
		return info();
	}

  protected:
	std::int64_t record_buffer_size() const override { return 0; }
	void resize_record_buffer(std::int64_t const) override { /* the stub has no buffer */ }
	void send_records(std::uint32_t const, scene::basic_cell::instance_record const *, std::uint32_t const) override { /* the stub sends nothing */ }
	void push_counts() override { /* the stub has no counts to push */ }
	bool pop_counts(std::uint32_t *Counts) override
	{
		if (!m_pending)
			return false;
		m_pending = false;
		std::ranges::copy(m_arrived, Counts);
		return true;
	}

  private:
	std::vector<std::uint32_t> m_arrived;
	bool m_pending{false};
};

} // namespace

TEST_CASE("the comparison of the gpu culling counts a frame as differing only when it differs")
{
	auto const before{Global.gfx_gpucull};
	Global.gfx_gpucull = 2;
	scripted_cull cull;

	SUBCASE("the same counts are not a mismatch")
	{
		cull.cpu_counted(7, {3, 0, 5});
		cull.gpu_counted(7, {3, 0, 5});
		cull.collect();
		CHECK(cull.panel().find("frames differing 0 of 1") != std::string::npos);
	}
	SUBCASE("a different count is")
	{
		cull.cpu_counted(7, {3, 0, 5});
		cull.gpu_counted(7, {3, 1, 5});
		cull.collect();
		CHECK(cull.panel().find("frames differing 1 of 1") != std::string::npos);
	}
	Global.gfx_gpucull = before;
}
