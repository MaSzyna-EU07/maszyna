/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/opengl46/opengl46precipitation.h"

#include "utilities/globalsession.h"
#include "rendering/renderer.h"
#include "simulation/simulationenvironment.h"

opengl46_precipitation::~opengl46_precipitation() = default;

void 
opengl46_precipitation::update() {
	using enum gl::buffer::targets;

	if (!m_shader)
	{
        gl::shader vert("precipitation.vert");
		gl::shader frag("precipitation.frag");
		m_shader.emplace(std::vector<std::reference_wrapper<const gl::shader>>({vert, frag}));
	}

	if (!m_vertexbuffer) {
		m_vao.emplace();
		m_vao->bind();

        // build the buffers
		m_vertexbuffer.emplace();
		m_vertexbuffer->allocate(ARRAY_BUFFER, m_cone.vertices.size() * sizeof( glm::vec3 ), GL_STATIC_DRAW);
		m_vertexbuffer->upload(ARRAY_BUFFER, m_cone.vertices.data(), 0, m_cone.vertices.size() * sizeof( glm::vec3 ));

		m_vao->setup_attrib(*m_vertexbuffer, 0, 3, GL_FLOAT, sizeof(glm::vec3), 0);

		m_uvbuffer.emplace();
		m_uvbuffer->allocate(ARRAY_BUFFER, m_cone.uvs.size() * sizeof( glm::vec2 ), GL_STATIC_DRAW);
		m_uvbuffer->upload(ARRAY_BUFFER, m_cone.uvs.data(), 0, m_cone.uvs.size() * sizeof( glm::vec2 ));

		m_vao->setup_attrib(*m_uvbuffer, 1, 2, GL_FLOAT, sizeof(glm::vec2), 0);

		m_indexbuffer.emplace();
		m_indexbuffer->allocate(ELEMENT_ARRAY_BUFFER, m_cone.indices.size() * sizeof( unsigned short ), GL_STATIC_DRAW);
		m_indexbuffer->upload(ELEMENT_ARRAY_BUFFER, m_cone.indices.data(), 0, m_cone.indices.size() * sizeof( unsigned short ));
		m_vao->setup_ebo(*m_indexbuffer);

		gl::vao::unbind();
        // NOTE: vertex and index source data is superfluous past this point, but, eh
    }

    if( auto const texture { m_choice.changed( Global.Overcast, Global.Weather ) }; texture.has_value() ) {
        m_texture = GfxRenderer->Fetch_Texture( *texture );
    }
}

void
opengl46_precipitation::render() {

    if( !m_shader ) { return; }
    if( !m_vao )    { return; }

    GfxRenderer->Bind_Texture( 0, m_texture );

    m_shader->bind();
    m_vao->bind();

    ::glDrawElements( GL_TRIANGLES, static_cast<GLsizei>( m_cone.indices.size() ), GL_UNSIGNED_SHORT, reinterpret_cast<void const*>( 0 ) );

    gl::vao::unbind();
}
