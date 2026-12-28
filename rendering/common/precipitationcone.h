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

#include <cstdint>
#include <vector>

namespace gfx
{

// the rain and the snow of the cpu (gfx.precipitation.gpu off): the shells of a cone around the camera
struct PrecipitationCone
{
	explicit PrecipitationCone(int Longitudes);

	std::vector<glm::vec3> vertices;
	std::vector<glm::vec2> uvs;
	std::vector<std::uint16_t> indices;

  private:
	// a layer of the cone, Index the vertex added next
	void addShell(float Radius, int Longitudes, std::uint16_t &Index);
	// the triangles between the vertex Index and the ones before it, of its latitude and of the one before
	void addTriangles(std::uint16_t Index, int Longitudes, bool Lower, bool Upper);
};

// turns the cone (the model view matrix) along the fall as seen from the camera. Rotation: of the streaks around the vertical, in
// degrees, another one in every frame of the rain, kept while the game is paused
void TurnPrecipitation(double &Rotation);

} // namespace gfx
