#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"
#include "utilities/Globals.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <string>

// physics::Vehicle::CouplerForce() of the legacy model (physics.couplers off) as it is: the sounds of the buffers and of
// the coupler, the collision checks, the automatic coupling and its lock, and the forces of two vehicles meeting, coupled
// and pulled apart. the numbers are those the code gives, kept so a change of the function that changes any of them shows

using test::definition;
using test::vehicle;

namespace {

// the settings the legacy coupler force runs with, restored after the test
class legacy_couplers {
public:
	legacy_couplers() {
		Global.coupler_physics = false;
		Global.crash_damage = true;
	}
	~legacy_couplers() {
		Global.coupler_physics = m_physics;
		Global.crash_damage = m_crashdamage;
	}
	legacy_couplers(legacy_couplers const &) = delete;
	legacy_couplers &operator=(legacy_couplers const &) = delete;

private:
	bool m_physics{Global.coupler_physics};
	bool m_crashdamage{Global.crash_damage};
};

definition screw_wagon() {
	return definition::load("wagon");
}

definition automatic_wagon() {
	return definition::load("wagon").set("BuffCoupl", "CType", "Automatic").set("BuffCoupl", "AutomaticFlag", Coupling::coupler | Coupling::brakeHose);
}

std::string end_state(TCoupling const &Coupler) {
	return std::format("sounds {} collision {} auto {} coupling {}", Coupler.sounds, Coupler.CheckCollision, Coupler.AutomaticCouplingAllowed, Coupler.CouplingFlag.Bits());
}

// runs the pair for Seconds; writes down every change of the state of the facing couplers with the step it came in, the
// largest force of each of them and their sum over the time, and how the run ended
class recorder {
public:
	recorder(vehicle &First, VehicleEnd const FirstEnd, vehicle &Second, VehicleEnd const SecondEnd) :
	    m_first{First.physics().Couplers[FirstEnd]}, m_second{Second.physics().Couplers[SecondEnd]}, m_firstvehicle{First}, m_secondvehicle{Second} {}

	void run(test::pair &Pair, double const Seconds) {
		for (auto step{std::lround(Seconds / 0.01)}; step > 0; --step) {
			Pair.step();
			++m_step;
			m_firstpeak = std::max(m_firstpeak, std::abs(m_first.CForce));
			m_secondpeak = std::max(m_secondpeak, std::abs(m_second.CForce));
			m_firstimpulse += std::abs(m_first.CForce) * 0.01;
			m_secondimpulse += std::abs(m_second.CForce) * 0.01;
			if (auto const state{std::format("first {}, second {}", end_state(m_first), end_state(m_second))}; state != m_state) {
				m_text += std::format("{}: {}\n", m_step, state);
				m_state = state;
			}
		}
	}

	std::string text(test::pair const &Pair) const {
		return m_text + std::format("peaks {:.0f} {:.0f} kN, impulses {:.1f} {:.1f} kNs, speeds {:.2f} {:.2f} km/h, gap {:.2f} m", m_firstpeak / 1000.0, m_secondpeak / 1000.0,
		                            m_firstimpulse / 1000.0, m_secondimpulse / 1000.0, m_firstvehicle.speed(), m_secondvehicle.speed(), Pair.gap());
	}

private:
	TCoupling const &m_first;
	TCoupling const &m_second;
	vehicle &m_firstvehicle;
	vehicle &m_secondvehicle;
	std::string m_text;
	std::string m_state;
	int m_step{0};
	double m_firstpeak{0.0};
	double m_secondpeak{0.0};
	double m_firstimpulse{0.0};
	double m_secondimpulse{0.0};
};

} // namespace

TEST_CASE("coupler force characterisation: screw coupler wagons meeting at a walking pace bounce off their buffers") {
	legacy_couplers const legacy;
	vehicle moving{screw_wagon(), 5.0, "moving"};
	vehicle standing{screw_wagon(), 0.0, "standing"};
	test::pair pair{moving, VehicleEnd::front, standing, VehicleEnd::rear, 0.3};
	recorder record{moving, VehicleEnd::front, standing, VehicleEnd::rear};
	record.run(pair, 4.0);
	CHECK(record.text(pair) == "1: first sounds 0 collision false auto true coupling 0, second sounds 0 collision false auto true coupling 0\n"
	                           "23: first sounds 0 collision false auto true coupling 0, second sounds 4 collision false auto true coupling 0\n"
	                           "peaks 447 447 kN, impulses 58.8 58.8 kNs, speeds 0.00 0.00 km/h, gap 0.33 m");
}

TEST_CASE("coupler force characterisation: screw coupler wagons meeting fast clash loud") {
	legacy_couplers const legacy;
	vehicle moving{screw_wagon(), 30.0, "moving"};
	vehicle standing{screw_wagon(), 0.0, "standing"};
	test::pair pair{moving, VehicleEnd::front, standing, VehicleEnd::rear, 0.3};
	recorder record{moving, VehicleEnd::front, standing, VehicleEnd::rear};
	record.run(pair, 3.0);
	CHECK(record.text(pair) == "1: first sounds 0 collision false auto true coupling 0, second sounds 0 collision false auto true coupling 0\n"
	                           "5: first sounds 0 collision false auto true coupling 0, second sounds 5 collision false auto true coupling 0\n"
	                           "8: first sounds 0 collision true auto true coupling 0, second sounds 5 collision true auto true coupling 0\n"
	                           "14: first sounds 0 collision false auto true coupling 0, second sounds 5 collision false auto true coupling 0\n"
	                           "16: first sounds 4 collision false auto true coupling 0, second sounds 5 collision false auto true coupling 0\n"
	                           "peaks 1561 1561 kN, impulses 198.6 198.6 kNs, speeds 8.91 6.44 km/h, gap 3.06 m");
}

TEST_CASE("coupler force characterisation: automatic couplers catch, push and get pulled apart") {
	legacy_couplers const legacy;
	vehicle moving{automatic_wagon(), 6.0, "moving"};
	vehicle standing{automatic_wagon(), 0.0, "standing"};
	test::pair pair{moving, VehicleEnd::front, standing, VehicleEnd::front, 0.5};
	recorder record{moving, VehicleEnd::front, standing, VehicleEnd::front};
	record.run(pair, 3.0);
	// the coupled pair stretched: the first one runs back
	moving->SetV(-4.0);
	record.run(pair, 3.0);
	CHECK(record.text(pair) == "1: first sounds 0 collision false auto true coupling 0, second sounds 0 collision false auto true coupling 0\n"
	                           "32: first sounds 768 collision false auto false coupling 3, second sounds 0 collision false auto false coupling 3\n"
	                           "52: first sounds 768 collision false auto false coupling 3, second sounds 3 collision false auto false coupling 3\n"
	                           "307: first sounds 768 collision true auto false coupling 3, second sounds 3 collision true auto false coupling 3\n"
	                           "308: first sounds 768 collision false auto false coupling 3, second sounds 3 collision false auto false coupling 3\n"
	                           "309: first sounds 768 collision true auto false coupling 3, second sounds 3 collision true auto false coupling 3\n"
	                           "318: first sounds 768 collision false auto false coupling 3, second sounds 3 collision false auto false coupling 3\n"
	                           "354: first sounds 771 collision false auto false coupling 3, second sounds 3 collision false auto false coupling 3\n"
	                           "peaks 693 693 kN, impulses 560.5 560.5 kNs, speeds 0.00 0.00 km/h, gap 0.01 m");
}

TEST_CASE("coupler force characterisation: automatic couplers hit too fast lock and unlock once apart") {
	legacy_couplers const legacy;
	vehicle moving{automatic_wagon(), 25.0, "moving"};
	vehicle standing{automatic_wagon(), 0.0, "standing"};
	test::pair pair{moving, VehicleEnd::front, standing, VehicleEnd::rear, 0.3};
	recorder record{moving, VehicleEnd::front, standing, VehicleEnd::rear};
	record.run(pair, 4.0);
	CHECK(record.text(pair) == "1: first sounds 0 collision false auto true coupling 0, second sounds 0 collision false auto true coupling 0\n"
	                           "6: first sounds 0 collision false auto false coupling 0, second sounds 5 collision false auto false coupling 0\n"
	                           "9: first sounds 0 collision true auto false coupling 0, second sounds 5 collision true auto false coupling 0\n"
	                           "10: first sounds 0 collision false auto false coupling 0, second sounds 5 collision false auto false coupling 0\n"
	                           "11: first sounds 0 collision true auto false coupling 0, second sounds 5 collision true auto false coupling 0\n"
	                           "13: first sounds 4 collision true auto false coupling 0, second sounds 5 collision true auto false coupling 0\n"
	                           "15: first sounds 4 collision false auto false coupling 0, second sounds 5 collision false auto false coupling 0\n"
	                           "26: first sounds 4 collision false auto true coupling 0, second sounds 5 collision false auto true coupling 0\n"
	                           "peaks 1467 1467 kN, impulses 145.7 145.7 kNs, speeds 5.71 0.00 km/h, gap 3.26 m");
}

TEST_CASE("coupler force characterisation: an adapter on a screw coupler catches an automatic one without a clash") {
	legacy_couplers const legacy;
	vehicle moving{automatic_wagon(), 5.0, "moving"};
	vehicle standing{screw_wagon(), 0.0, "standing"};
	standing->Couplers[VehicleEnd::rear].adapter_type = TCouplerType::Automatic;
	test::pair pair{moving, VehicleEnd::front, standing, VehicleEnd::rear, 0.3};
	recorder record{moving, VehicleEnd::front, standing, VehicleEnd::rear};
	record.run(pair, 3.0);
	moving->SetV(-3.0);
	record.run(pair, 2.0);
	CHECK(record.text(pair) == "1: first sounds 0 collision false auto true coupling 0, second sounds 0 collision false auto true coupling 0\n"
	                           "24: first sounds 256 collision false auto false coupling 1, second sounds 0 collision false auto false coupling 1\n"
	                           "52: first sounds 259 collision false auto false coupling 1, second sounds 0 collision false auto false coupling 1\n"
	                           "108: first sounds 259 collision false auto false coupling 1, second sounds 3 collision false auto false coupling 1\n"
	                           "311: first sounds 259 collision true auto false coupling 1, second sounds 3 collision true auto false coupling 1\n"
	                           "312: first sounds 259 collision false auto false coupling 1, second sounds 3 collision false auto false coupling 1\n"
	                           "313: first sounds 259 collision true auto false coupling 1, second sounds 3 collision true auto false coupling 1\n"
	                           "314: first sounds 259 collision false auto false coupling 1, second sounds 3 collision false auto false coupling 1\n"
	                           "341: first sounds 259 collision true auto false coupling 1, second sounds 3 collision true auto false coupling 1\n"
	                           "344: first sounds 263 collision true auto false coupling 1, second sounds 3 collision true auto false coupling 1\n"
	                           "345: first sounds 263 collision false auto false coupling 1, second sounds 3 collision false auto false coupling 1\n"
	                           "peaks 623 623 kN, impulses 347.0 346.7 kNs, speeds -6.43 -6.86 km/h, gap 0.01 m");
}
