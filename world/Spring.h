/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#ifndef ParticlesH
#define ParticlesH

class TSpring {

public:
    TSpring() = default;
    void Init(double nKs = 0.5f, double nKd = 0.002f);
	glm::dvec3 ComputateForces(glm::dvec3 const &pPosition1, glm::dvec3 const &pPosition2) const;
	//private:
// members
    double restLen { 0.01 }; // LENGTH OF SPRING AT REST
    double Ks { 0.0 }; // SPRING CONSTANT
    double Kd { 0.0 }; // SPRING DAMPING
    float ks{ 0.f };
    float kd{ 0.f };
};

//---------------------------------------------------------------------------
#endif
