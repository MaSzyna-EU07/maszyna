/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what is under the cursor: the control, the node, the point of the scene

#include "stdafx.h"
#include "rendering/opengl46/opengl46renderer.h"
#include "rendering/opengl46/opengl46internal.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"

#include <algorithm>
#include <array>
#include <functional>
#include <utility>

// utility methods
void opengl46_renderer::Update_Pick_Control()
{
	if (!m_picking_pbo->is_busy())
	{
		if (std::array<unsigned char, 4> pickreadout{}; m_picking_pbo->read_data(1, 1, pickreadout.data()))
		{
			auto const controlindex = pick_index(glm::ivec3{pickreadout[0], pickreadout[1], pickreadout[2]});
			TSubModel const *control{nullptr};
            glm::vec2 position(0.0f);
            if ((controlindex > 0) && (controlindex <= m_pickcontrolsitems.size())) {
				control = m_pickcontrolsitems[controlindex - 1];
            } else if (255 - pickreadout[0] < m_picksurfaceitems.size()) {
                control = m_picksurfaceitems[255 - pickreadout[0]];
                position.x = pickreadout[1] / 255.0f;
                position.y = pickreadout[2] / 255.0f;
            }

			m_pickcontrolitem = control;

			// taken out first: a request made by a callback goes to the next pick
			auto const requests{std::exchange(m_control_pick_requests, {})};
			for (auto const &callback : requests)
				callback(m_pickcontrolitem, position);
		}

		if (!m_control_pick_requests.empty())
		{
            // with a vr headset the middle of the view along the pointer of the controller (gfx::VrPickView())
            auto const pickbufferpos{headsetRuns() ? glm::ivec2(EU07_PICKBUFFERSIZE / 2 + 1) : gfx::CursorPixel(glm::ivec2(EU07_PICKBUFFERSIZE))};

			Render_pass(*m_viewports.front().get(), rendermode::pickcontrols);
			m_pick_fb->bind();
			m_picking_pbo->request_read(pickbufferpos.x, pickbufferpos.y, 1, 1);
			gl::framebuffer::unbind();
		}
	}
}

void opengl46_renderer::Forget_Node(scene::basic_node const *Node)
{
	m_locallights.forget(Node);
	Forget_Indirect_Records(Node);
	if (m_picksceneryitem == Node)
		m_picksceneryitem = nullptr;
	std::ranges::replace_if(m_picksceneryitems, [Node](scene::basic_node const *Item) { return Item == Node; }, nullptr);
}

void opengl46_renderer::Update_Pick_Node()
{
	if (!m_picking_node_pbo->is_busy())
	{
		if (std::array<unsigned char, 4> pickreadout{}; m_picking_node_pbo->read_data(1, 1, pickreadout.data()))
		{
			auto const nodeindex = pick_index(glm::ivec3{pickreadout[0], pickreadout[1], pickreadout[2]});
			scene::basic_node *node{nullptr};
			if ((nodeindex > 0) && (nodeindex <= m_picksceneryitems.size()))
			{
				node = m_picksceneryitems[nodeindex - 1];
			}

			m_picksceneryitem = node;

			// taken out first: a request made by a callback goes to the next pick
			auto const requests{std::exchange(m_node_pick_requests, {})};
			for (auto const &callback : requests)
				callback(m_picksceneryitem);
		}

		if (!m_node_pick_requests.empty())
		{
			// determine point to examine
            auto const pickbufferpos{gfx::CursorPixel(glm::ivec2(EU07_PICKBUFFERSIZE))};

			Render_pass(*m_viewports.front().get(), rendermode::pickscenery);
			m_pick_fb->bind();
			m_picking_node_pbo->request_read(pickbufferpos.x, pickbufferpos.y, 1, 1);
			gl::framebuffer::unbind();
		}
	}
}

void opengl46_renderer::Pick_Control_Callback(std::function<void(TSubModel const *, const glm::vec2 pos)> const &callback)
{
  if (!Global.render_cab) {
    callback(nullptr, glm::vec2());
    return;
  }
	m_control_pick_requests.push_back(callback);
}

void opengl46_renderer::Pick_Node_Callback(std::function<void(scene::basic_node *)> const &callback)
{
	m_node_pick_requests.push_back(callback);
}

void opengl46_renderer::readCursorDepths()
{
	// the depths asked for before, around where the cursor was then
	auto const &size{cursorBlock.size};
	auto const count{size.x * size.y};
	gfx::CursorDepths block{{}, size};
	if ((count <= 0) || (count > static_cast<int>(block.depths.size())) || (false == m_depth_pointer_pbo->read_data(size.x, size.y, block.depths.data(), 4)))
	{
		return;
	}
	auto const point{cursorBlock.Point(block)};
	m_mousehit = point.has_value();
	if (m_mousehit)
	{
		m_worldmouseposition = *point;
		m_mouseknown = true;
	}
}

void opengl46_renderer::requestCursorDepths(gfx::CursorBlock const &Block)
{
	auto const &corner{Block.corner};
	auto const &size{Block.size};
	if (!Global.iMultisampling)
	{
		m_depth_pointer_pbo->request_read(corner.x, corner.y, size.x, size.y, 4, GL_DEPTH_COMPONENT, GL_FLOAT);
	}
	else if (Global.gfx_skippipeline)
	{
		gl::framebuffer::blit(nullptr, m_depth_pointer_fb.get(), corner.x, corner.y, size.x, size.y, GL_DEPTH_BUFFER_BIT, 0);

		m_depth_pointer_fb->bind();
		m_depth_pointer_pbo->request_read(0, 0, size.x, size.y, 4, GL_DEPTH_COMPONENT, GL_FLOAT);
		gl::framebuffer::unbind();
	}
	else
	{
		gl::framebuffer::blit(m_viewports.front()->msaa_fb.get(), m_depth_pointer_fb.get(), corner.x, corner.y, size.x, size.y, GL_DEPTH_BUFFER_BIT, 0);

		m_depth_pointer_fb->bind();
		m_depth_pointer_pbo->request_read(0, 0, size.x, size.y, 4, GL_DEPTH_COMPONENT, GL_FLOAT);
		m_viewports.front()->msaa_fb->bind();
	}
}

// the position of the cursor of the editor in the scene: the depth around it read back from an earlier frame, worked out in
// the view that frame was drawn in (the cursor and the camera may have moved since), and kept in world space
glm::dvec3 opengl46_renderer::Update_Mouse_Position()
{
	if (!m_depth_pointer_pbo->is_busy())
	{
		readCursorDepths();

		// ask for the depths around where the cursor is now
		// and the view it's drawn in, for when the depths come back
		cursorBlock = gfx::CursorBlock::Around({Global.gfx_framebuffer_width, Global.gfx_framebuffer_height});
		requestCursorDepths(cursorBlock);
		// the depth pass draws with glPolygonOffset(-1, -1) (Render_Scene_Depth())
		cursorBlock.bias = m_scenedepthpass ? gfx::DepthBias{-1.f, -1.f} : gfx::DepthBias{};
		cursorBlock.view = glm::mat4(glm::mat3(m_colorpass.pass_camera.modelview()));
		cursorBlock.projection = m_colorpass.pass_camera.projection();
		cursorBlock.camera = m_colorpass.pass_camera.position();
	}

	return m_colorpass.pass_camera.position() + Mouse_Position();
}

void opengl46_renderer::renderControlPicking()
{
	if (!simulation::is_ready || !simulation::Train)
		return;

	glDebug("rendermode::pickcontrols");

	glEnable(GL_DEPTH_TEST);
	glViewport(0, 0, EU07_PICKBUFFERSIZE, EU07_PICKBUFFERSIZE);
	m_pick_fb->bind();
	m_pick_fb->clear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

	m_picksurfaceitems.clear();
	m_pickcontrolsitems.clear();
	setup_matrices();
	setup_drawing(false);

	scene_ubs.projection = OpenGLMatrices.data(GL_PROJECTION);
	scene_ubo->update(scene_ubs);
	if (simulation::Train != nullptr) {
		Render_cab(simulation::Train->Dynamic(), 0.0f);
		Render(simulation::Train->Dynamic());
	}

	gl::framebuffer::unbind();

	glDebug("rendermode::pickcontrols end");
}

void opengl46_renderer::renderSceneryPicking()
{
	if (!simulation::is_ready)
		return;

	glEnable(GL_DEPTH_TEST);
	glViewport(0, 0, EU07_PICKBUFFERSIZE, EU07_PICKBUFFERSIZE);
	m_pick_fb->bind();
	m_pick_fb->clear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

	m_picksceneryitems.clear();
	setup_matrices();
	setup_drawing(false);

	scene_ubs.projection = OpenGLMatrices.data(GL_PROJECTION);
	scene_ubo->update(scene_ubs);
	Render(simulation::Region);
}
