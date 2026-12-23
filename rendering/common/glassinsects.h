#pragma once

#include <algorithm>
#include <array>
#include <iterator>
#include <vector>

#include "gl/ubo.h"

namespace gfx
{

// The insects on the glasses of the vehicle of the wipers (mat_bugs_windscreen) and the memory of its blades, for both renderers.
// The glasses of the occupied cab ahead of the camera along the vehicle meet the insects only while it goes forward, those behind
// it only while it goes back (gl::MeetInsects()), which holds for a cab at each end as for one cab off the middle with windows
// both ways (SP32, SM42). Each cab keeps the memory of its own blades: going to the other cab and back finds the glass as its
// blades left it, and the blades of the cab gone to don't wipe what the other one had
class GlassInsects
{
  public:
	// the cab of a vehicle the glasses are seen from: the one its crew is in (OccupiedCab()), whose model is drawn, else the one
	// it's driven from (ActiveCab()); a vehicle without the automatic activation keeps the cab left active; 1 the front, -1 the
	// rear, 0 none
	static int Cab(int const Active, int const Occupied)
	{
		return (Occupied != 0) ? Occupied : Active;
	}

	// another vehicle of the wipers, or none: the blades and the insects are forgotten
	void Forget(gl::scene_ubs &Scene)
	{
		m_bugs.fill(0.0);
		m_cabs.fill(BladeMemory{});
		m_cab = 0;
		Load(m_cabs[m_cab], Scene);
	}

	// the insects met in Step seconds at Speed (m/s along the vehicle, forward positive): none while Insects is false (winter, rain,
	// snow), which washes off what the glasses had, and what the blades of both cabs knew of them with it
	void Meet(gl::scene_ubs &Scene, bool const Insects, double const Speed, double const Step)
	{
		if (Insects)
		{
			gl::MeetInsects(m_bugs, Speed, Step);
			return;
		}
		if (std::ranges::max(m_bugs) > 0.0)
		{
			for (auto &cab : m_cabs)
				cab.ForgetBugs();
			m_cabs[m_cab].LoadBugs(Scene);
		}
		m_bugs.fill(0.0);
	}

	// the counts for the glasses (scene_ubs::bugs_axis, bugs_ends, rain_wind.w): Front the front of the vehicle in the world
	// (VectorFront()), zero for no vehicle
	void Publish(gl::scene_ubs &Scene, glm::dvec3 const &Front) const
	{
		Scene.bugs_axis = glm::vec4{glm::vec3{Front}, 0.f};
		Scene.bugs_ends = glm::vec4{static_cast<float>(m_bugs[0]), static_cast<float>(m_bugs[1]), 0.f, 0.f};
		Scene.rain_wind.w = static_cast<float>(m_bugs[0] + m_bugs[1]);
	}

	// the insects of a frame (Meet()) and the counts for the glasses (Publish())
	void Frame(gl::scene_ubs &Scene, bool const Insects, double const Speed, glm::dvec3 const &Front, double const Step)
	{
		Meet(Scene, Insects, Speed, Step);
		Publish(Scene, Front);
	}

	// the blades of the vehicle for the glasses of this frame (gl::wiper_blades), Positions (dWiperPos) and Directions
	// (wiperDirection), seen from Cab (GlassInsects::Cab()): the memory of the cab left is kept, the one of the cab come to is put back.
	// Channels: the wiper each channel of the masks follows (TDynamicObject::WiperMaskChannels())
	void Blades(gl::scene_ubs &Scene, std::vector<double> const &Positions, std::vector<bool> const &Directions, int const Cab, std::array<int, 4> const &Channels, float const Rain)
	{
		if (auto const cab{(Cab < 0) ? std::size_t{1} : std::size_t{0}}; cab != m_cab)
		{
			m_cabs[m_cab].Store(Scene);
			m_cab = cab;
			Load(m_cabs[m_cab], Scene);
		}
		auto const bugs{glm::vec2{static_cast<float>(m_bugs[0]), static_cast<float>(m_bugs[1])}};
		gl::wiper_blades(Scene, m_cabs[m_cab].last, Positions, Directions, Channels, Rain, bugs);
	}

	// the insects met so far by the glasses at the front and the rear end (for the tests)
	std::array<double, 2> const &Bugs() const
	{
		return m_bugs;
	}

  private:
	// what the glasses know of the blades of a cab: the moments they left their ends (scene_ubs::wiper_timer_out ..), the insects
	// met then, the rain fallen where they went, and their places in the frame before; nothing known at first
	struct BladeMemory
	{
		glm::vec4 timerOut{-1000.f};
		glm::vec4 timerReturn{-1000.f};
		glm::vec4 bugsOut{-1.f};
		glm::vec4 bugsReturn{-1.f};
		glm::vec4 bugsOutRear{-1.f};
		glm::vec4 bugsReturnRear{-1.f};
		std::array<glm::vec4, gl::WIPER_PASS_BUCKETS> rainPass{};
		std::array<double, 4> last{-1.0, -1.0, -1.0, -1.0};

		BladeMemory()
		{
			rainPass.fill(glm::vec4{-1.f});
		}
		void ForgetBugs()
		{
			bugsOut = glm::vec4{-1.f};
			bugsReturn = glm::vec4{-1.f};
			bugsOutRear = glm::vec4{-1.f};
			bugsReturnRear = glm::vec4{-1.f};
		}
		void LoadBugs(gl::scene_ubs &Scene) const
		{
			Scene.wiper_bugs_out = bugsOut;
			Scene.wiper_bugs_return = bugsReturn;
			Scene.wiper_bugs_out_rear = bugsOutRear;
			Scene.wiper_bugs_return_rear = bugsReturnRear;
		}
		void Store(gl::scene_ubs const &Scene)
		{
			timerOut = Scene.wiper_timer_out;
			timerReturn = Scene.wiper_timer_return;
			bugsOut = Scene.wiper_bugs_out;
			bugsReturn = Scene.wiper_bugs_return;
			bugsOutRear = Scene.wiper_bugs_out_rear;
			bugsReturnRear = Scene.wiper_bugs_return_rear;
			std::ranges::copy(Scene.wiper_rain_pass, rainPass.begin());
		}
	};

	static void Load(BladeMemory const &Memory, gl::scene_ubs &Scene)
	{
		Scene.wiper_timer_out = Memory.timerOut;
		Scene.wiper_timer_return = Memory.timerReturn;
		Memory.LoadBugs(Scene);
		std::ranges::copy(Memory.rainPass, std::begin(Scene.wiper_rain_pass));
	}

	std::array<double, 2> m_bugs{};       // the insects met by the glasses at the front and at the rear end
	std::array<BladeMemory, 2> m_cabs{};  // the memory of the blades of the front and of the rear cab
	std::size_t m_cab{0};                 // the cab whose memory is in the scene block
};

} // namespace gfx
