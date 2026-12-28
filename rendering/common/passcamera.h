/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <glm/glm.hpp>

class opengl_camera;

// the cameras of the passes, which both renderers set up alike (the setup_pass() of each)
namespace gfx
{

// the camera of a colour pass where the player is (Global.pCamera, or the debug camera unless Ignoredebug), moved and turned with the
// head (headtrack; Headset: a vr headset is there). View: its matrix, the identity before
void PlaceColourCamera(opengl_camera &Camera, glm::dmat4 &View, bool Ignoredebug, bool Headset);

// how far a colour pass draws and the planes of its frustum
struct ColourDepths
{
	float range{0.f};
	float nearplane{0.f};
	float farplane{0.f};
};
// for the draw range Range, no farther than the fog hides (Fogrange). Near and Far: the planes in metres, or as a share of the far plane
// and of the range (up to 1); a Near of 0 the usual one
ColourDepths ColourRange(float Range, float Fogrange, float Near, float Far);

// the camera of a face of the environment map (0..5: +x, -x, +y, -y, +z, -z), drawn up to Far metres. the faces are drawn over a few
// frames, each from Place, where the camera was when the update began, so they fit together along the edges when the camera moves in the
// meantime. View: its matrix, the identity before; Frustum: the projection for the frustum
void SetReflectionFace(opengl_camera &Camera, glm::dmat4 &View, glm::mat4 &Frustum, int Face, glm::dvec3 const &Place, float Far);

} // namespace gfx
