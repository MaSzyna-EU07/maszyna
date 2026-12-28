/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "gl/framebuffer.h"
#include "gl/shader.h"
#include "gl/vao.h"
#include "model/Texture.h"

#include <memory>

#include <glm/glm.hpp>

// the glow around a part of the cab (gfx::highlight): the mask the renderer draws the part to, and the glow made of it. its programs and
// images are made when it is first needed
class opengl46_highlight
{
  public:
	// begins the mask, of the size of Depth: the depth of the scene, which hides what isn't seen of the part. false: there is no glow
	bool begin(opengl_texture const &Depth, glm::ivec2 const &Size);
	// ends it. the glow is drawn over the window, bound, with the params of the shaders in the model block
	void finish(glm::ivec2 const &Target);
	// the program of the mask for a material with an alpha test
	gl::program &alpha_program() { return *m_alpha; }
	// lets go of the images, made again when the glow is next needed: the depth they go with is gone
	void reset();

  private:
	bool make_programs();
	bool make_targets(opengl_texture const &Depth, glm::ivec2 const &Size);

	bool m_tried{false};
	std::unique_ptr<gl::program> m_alpha;
	std::unique_ptr<gl::program> m_spread;
	std::unique_ptr<gl::program> m_glow;
	std::unique_ptr<gl::vao> m_vao;
	glm::ivec2 m_size{0};
	unsigned int m_depth{0}; // the texture the mask is made with
	std::unique_ptr<opengl_texture> m_masktex;
	std::unique_ptr<gl::framebuffer> m_mask;
	std::unique_ptr<opengl_texture> m_spreadtex;
	std::unique_ptr<gl::framebuffer> m_spreadtarget;
};
