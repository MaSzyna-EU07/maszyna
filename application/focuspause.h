#pragma once

#include <optional>

// the pause of a game left in the background (inactivepause): which window of the simulator has the focus, and when the pause is to be
// set or lifted. it tells only of its own pause, so the one the player made stays as it is
template <typename Window_> class focus_pause
{
  public:
	// a window of the simulator, whichever one, got the focus or lost it. the Window is only compared, it may be gone since
	void focus(Window_ const *const Window, bool const Focused)
	{
		if (Focused)
		{
			m_focused = Window;
			m_seen = true;
		}
		else if (Window == m_focused)
		{
			m_focused = nullptr;
		}
	}
	// once a frame, after the events of the windows, so that going from one of them to another isn't leaving the game. Enabled: the game is
	// to stop in the background. Listening: a pause told now gets carried out, which the loading of a scenery doesn't do.
	// returns: the pause to set (true) or to lift (false), nothing while it's as it should be
	std::optional<bool> update(bool const Enabled, bool const Listening)
	{
		// a game which never had the focus, as one started behind another window, wasn't left
		auto const wanted{Enabled && m_seen && m_focused == nullptr};
		if (false == Listening || wanted == m_paused)
		{
			return std::nullopt;
		}
		m_paused = wanted;
		return wanted;
	}

  private:
	Window_ const *m_focused{nullptr}; // none while another program has the focus
	bool m_seen{false}; // a window of the simulator had the focus already
	bool m_paused{false}; // what was told last
};
