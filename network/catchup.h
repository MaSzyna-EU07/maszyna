#pragma once

#include <cstddef>
#include <optional>

namespace network
{

// how far a client is with the frames of the server it has to go through before it plays along with it
class catch_up_progress
{
  public:
	// after each frame drawn. Run: the frames of the server run so far in the whole session, Waiting: those received and not run
	// yet, Behind: as many were run as one frame drawn may take, so there are more to go through
	void update(std::size_t const Run, std::size_t const Waiting, bool const Behind)
	{
		if (false == Behind)
		{
			m_start = Run;
			m_share.reset();
			return;
		}
		auto const done{Run - m_start};
		auto const all{done + Waiting};
		m_share = all > 0 ? static_cast<float>(done) / static_cast<float>(all) : 0.f;
	}
	// the share gone through since the client fell behind, 0 to 1; none while it plays along
	std::optional<float> share() const
	{
		return m_share;
	}

  private:
	std::size_t m_start{0}; // the frames run when the client last played along
	std::optional<float> m_share;
};

} // namespace network
