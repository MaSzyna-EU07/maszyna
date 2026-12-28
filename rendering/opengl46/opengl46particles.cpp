/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/opengl46/opengl46particles.h"
#include "utilities/globalgraphics.h"

#include <cstddef>

void
opengl46_particles::update( opengl_camera const &Camera ) {

	gfx::SmokeBillboards( Camera, m_particlevertices );
	if( m_particlevertices.empty() ) { return; }

	// ship the billboard data to the gpu:
	// make sure we have enough room...
	if( m_buffercapacity < m_particlevertices.size() ) {
		m_buffercapacity = m_particlevertices.size();
		if (!m_buffer)
			m_buffer.emplace();

		m_buffer->allocate(gl::buffer::targets::ARRAY_BUFFER,
		                   m_buffercapacity * sizeof(gfx::SmokeVertex), GL_STREAM_DRAW);
	}

	if (m_buffer) {
		// ...send the data...
		m_buffer->upload(gl::buffer::targets::ARRAY_BUFFER,
		                 m_particlevertices.data(), 0, m_particlevertices.size() * sizeof(gfx::SmokeVertex));
	}
}

std::size_t
opengl46_particles::render() {

    if( false == Global.Smoke ) { return 0; }
	if( m_buffercapacity == 0 ) { return 0; }
	if( m_particlevertices.empty() ) { return 0; }

	if (!m_vao) {
		m_vao.emplace();

		m_vao->setup_attrib(*m_buffer, 0, 3, GL_FLOAT, sizeof(gfx::SmokeVertex), static_cast<int>(offsetof(gfx::SmokeVertex, position)));
		m_vao->setup_attrib(*m_buffer, 1, 4, GL_FLOAT, sizeof(gfx::SmokeVertex), static_cast<int>(offsetof(gfx::SmokeVertex, color)));
		m_vao->setup_attrib(*m_buffer, 2, 2, GL_FLOAT, sizeof(gfx::SmokeVertex), static_cast<int>(offsetof(gfx::SmokeVertex, texture)));

		gl::buffer::unbind(gl::buffer::targets::ARRAY_BUFFER);
		gl::vao::unbind();
	}

	if (!m_shader) {
		gl::shader vert("smoke.vert");
		gl::shader frag("smoke.frag");
		m_shader = std::make_unique<gl::program>(std::vector<std::reference_wrapper<const gl::shader>>{vert, frag});
	}

	m_buffer->bind(gl::buffer::targets::ARRAY_BUFFER);
	m_shader->bind();
	m_vao->bind();

	glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(m_particlevertices.size()));

	gl::program::unbind();
	gl::vao::unbind();
	gl::buffer::unbind(gl::buffer::targets::ARRAY_BUFFER);

    return m_particlevertices.size() / gfx::smokeVerticesPerParticle;
}

//---------------------------------------------------------------------------
