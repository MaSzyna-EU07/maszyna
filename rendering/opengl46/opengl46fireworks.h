/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <memory>
#include <vector>
#include <glm/glm.hpp>

#include "gl/shader.h"
#include "gl/vao.h"
#include "utilities/functionref.h"
#include "world/fireworks.h"

// the fireworks (simulation::FireworksShow) drawn by the opengl 4.6 renderer: a draw for each shell, all of it made up by
// fireworks.vert of the seed and the age of the shell
class OpenGL46Fireworks
{
  public:
	// draws the shells, added to what is there, with the blending on and the depth not written. View: the modelview of the pass with
	// the camera at its origin; Pixel: the size of a pixel a metre away; Modelview: hands a modelview to the model block of the
	// draws which follow. returns: triangles drawn
	std::size_t Render(glm::mat4 const &View, glm::dvec3 const &Camera, float Pixel, function_ref<void(glm::mat4 const &)> Modelview, std::vector<simulation::FireworksShow::Shell> const &Shells);

  private:
	bool init();

	bool tried{false};
	std::unique_ptr<gl::program> program; // none: not made yet, or it can't be
	std::unique_ptr<gl::vao> vao; // without attributes, the sparks are made of the numbers of their vertices
};
