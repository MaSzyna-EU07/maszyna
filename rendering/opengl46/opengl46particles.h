/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "gl/buffer.h"
#include "gl/vao.h"
#include "gl/shader.h"
#include "rendering/common/smokebillboards.h"

class opengl_camera;

// particle data visualizer
class opengl46_particles {
public:
// constructors
	opengl46_particles() = default;

// methods
	void
	    update( opengl_camera const &Camera );
    std::size_t
	    render( );
private:
// members
	std::vector<gfx::SmokeVertex> m_particlevertices; // geometry data of visible particles, generated on the cpu end
	std::optional<gl::buffer> m_buffer;
	std::optional<gl::vao> m_vao;
	std::unique_ptr<gl::program> m_shader;

	std::size_t m_buffercapacity{ 0 }; // total capacity of the last established buffer
};

//---------------------------------------------------------------------------
