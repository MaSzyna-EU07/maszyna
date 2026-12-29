/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/Classes.h"

//---------------------------------------------------------------------------

struct command_data;

class TCamera {

  public: // McZapkie: needed for swaying to the sides
	void Init(glm::dvec3 const &Location, glm::dvec3 const &Angle, TDynamicObject *Owner);
    void Reset();
    void OnCursorMove(double const x, double const y);
    bool OnCommand( command_data const &Command );
    void Update();
    bool SetMatrix(glm::dmat4 &Matrix) const;
    void RaLook();

    glm::vec3 Angle; // pitch, yaw, roll
	glm::dvec3 Pos; // position of the observer
	glm::dvec3 LookAt; // ideally it would be a normalised direction, but for now it is the position of the point to look at
	glm::vec3 vUp;
	glm::dvec3 Velocity;

    TDynamicObject *m_owner { nullptr }; // GE#628: change to const when shake calculations are part of vehicles update
	glm::vec3 m_owneroffset{};

private:
    glm::dvec3 m_moverate;
    glm::vec3 m_rotationoffsets; // requested changes to pitch, yaw and roll

};

struct viewport_proj_config {
    glm::vec3 pa; // screen lower left corner
    glm::vec3 pb; // screen lower right corner
    glm::vec3 pc; // screen upper left corner
    glm::vec3 pe; // eye position
};
