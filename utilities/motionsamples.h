#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/constants.hpp>

#include <cmath>

// the acceleration and the turning speed of the driven vehicle, out of the places and the headings the motion telemetry samples every few
// frames (utilities/motiontelemetry.cpp). Vehicle_: the class of the vehicle, told from another one by its address alone
template <class Vehicle_>
class motion_samples
{
public:
	struct motion
	{
		glm::dvec3 acceleration{0.0}; // m/s2, in the axes of the places
		double yawSpeed{0.0}; // rad/s
	};

	// Time: the simulation time of the sample, s. Vehicle: the driven one, a change of which starts the samples anew, as nothing says
	// how fast the player got from one to the other. Yaw: rad. returns: the motion since the sample before, none for the first one, and
	// no acceleration for the second one, which only gives the speed. With no time since the sample before (a picture drawn between two
	// steps of the simulation, physics.fixedstep, or the game paused) the vehicle hasn't moved either, and the motion is still that one
	motion add(double const Time, Vehicle_ const *Vehicle, glm::dvec3 const &Position, double const Yaw)
	{
		motion result;
		if (auto const passed{Time - time}; (count == 0) || (Vehicle != vehicle) || (passed < 0.0))
		{
			count = 1;
		}
		else if (passed <= 0.0)
		{
			return last;
		}
		else
		{
			auto const current{(Position - position) / passed};
			if (count > 1)
			{
				result.acceleration = (current - velocity) / passed;
			}
			// the shorter way round: the heading jumps by a full turn where it passes the south
			result.yawSpeed = std::remainder(Yaw - yaw, glm::two_pi<double>()) / passed;
			velocity = current;
			count = 2;
		}
		time = Time;
		vehicle = Vehicle;
		position = Position;
		yaw = Yaw;
		last = result;
		return result;
	}

private:
	int count{0}; // samples of the vehicle so far, up to 2
	double time{0.0};
	Vehicle_ const *vehicle{nullptr};
	glm::dvec3 position{0.0};
	glm::dvec3 velocity{0.0};
	double yaw{0.0};
	motion last; // what the sample before gave
};
