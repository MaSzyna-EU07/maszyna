/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the previews of models: an instance drawn on its own to an image

#include "stdafx.h"
#include "rendering/opengl46/opengl46renderer.h"
#include "model/AnimModel.h"
#include "rendering/common/passprojection.h"
#include "rendering/opengl46/opengl46geometrybank.h"
#include "rendering/opengl46/opengl46loading.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/color.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <format>
#include <limits>
#include <memory>
#include <vector>

// model previews

namespace
{
// direction from the previewed model to the camera. models are made facing -z (the front view of 3ds max),
// so the camera looks at their front, right side and top
glm::dvec3 const preview_viewdirection{-0.6123724, 0.5, -0.6123724};
// vertical field of view of the preview camera, in degrees
float const preview_fieldofview{30.f};
// brightness of the hdr background, past the white point of the tonemapping, so translucent parts blend with white
float const preview_background{16.f};
} // namespace

void opengl46_renderer::Preview_Bounds(TSubModel const *Submodel, glm::dmat4 const &Transform, glm::dvec3 &Min, glm::dvec3 &Max) const
{
	// same walk as the one of Render(TSubModel *) bar the range checks, which leave out parts only for the bounds to be smaller
	for (auto const *submodel{Submodel}; submodel != nullptr; submodel = submodel->Next)
	{
		if ((submodel->iVisible == 0) || (submodel->fVisible <= 0.f))
		{
			continue;
		}
		auto transform{Transform};
		if ((submodel->iFlags & 0xC000) && (submodel->fMatrix != nullptr))
		{
			transform *= glm::dmat4{glm::make_mat4(submodel->fMatrix->readArray())};
		}
		if ((submodel->eType < TP_ROTATOR) && (submodel->m_geometry.handle != null_handle))
		{
			for (auto const &vertex : m_geometry.vertices(submodel->m_geometry.handle))
			{
				auto const point{glm::dvec3{transform * glm::dvec4{glm::dvec3{vertex.position}, 1.0}}};
				Min = glm::min(Min, point);
				Max = glm::max(Max, point);
			}
		}
		Preview_Bounds(submodel->Child, transform, Min, Max);
	}
}

bool opengl46_renderer::Preview_Targets(int const Size)
{
	if (m_preview.size == Size)
	{
		return true;
	}
	m_preview = preview_targets();

	m_preview.hdr_tex = std::make_unique<opengl_texture>();
	m_preview.hdr_tex->alloc_rendertarget(GL_RGBA16F, GL_RGBA, Size, Size, 1, 1, GL_CLAMP_TO_EDGE);
	m_preview.hdr_rbds = std::make_unique<gl::renderbuffer>();
	m_preview.hdr_rbds->alloc(GL_DEPTH32F_STENCIL8, Size, Size);
	m_preview.hdr_fb = std::make_unique<gl::framebuffer>();
	m_preview.hdr_fb->attach(*m_preview.hdr_tex, GL_COLOR_ATTACHMENT0);
	m_preview.hdr_fb->attach(*m_preview.hdr_rbds, GL_DEPTH_STENCIL_ATTACHMENT);
	m_preview.hdr_fb->setup_drawing(1);
	if (false == m_preview.hdr_fb->is_complete())
	{
		ErrorLog("preview framebuffer setup failed");
		m_preview = preview_targets();
		return false;
	}
	// the tonemapping writes srgb values, either by itself or through the srgb target
	m_preview.ldr_tex = std::make_unique<opengl_texture>();
	m_preview.ldr_tex->alloc_rendertarget((Global.gfx_shadergamma ? GL_RGBA8 : GL_SRGB8_ALPHA8), GL_RGBA, Size, Size, 1, 1, GL_CLAMP_TO_EDGE);
	m_preview.ldr_fb = std::make_unique<gl::framebuffer>();
	m_preview.ldr_fb->attach(*m_preview.ldr_tex, GL_COLOR_ATTACHMENT0);
	m_preview.ldr_fb->setup_drawing(1);
	if (false == m_preview.ldr_fb->is_complete())
	{
		ErrorLog("preview framebuffer setup failed");
		m_preview = preview_targets();
		return false;
	}
	gl::framebuffer::unbind();

	m_preview.size = Size;
	return true;
}

void opengl46_renderer::Preview_Model(TAnimModel *Instance, float const Squaredistance, bool const Alpha)
{
	// the placement of Render(TAnimModel *), without its range and visibility tests
	::glPushMatrix();
	auto const position{Instance->location() - m_renderpass.pass_camera.position()};
	::glTranslated(position.x, position.y, position.z);
	auto const &angle{Instance->vAngle};
	if (angle.y != 0.0)
		::glRotated(angle.y, 0.f, 1.f, 0.f);
	if (angle.x != 0.0)
		::glRotated(angle.x, 1.f, 0.f, 0.f);
	if (angle.z != 0.0)
		::glRotated(angle.z, 0.f, 0.f, 1.f);
	auto const &scale{Instance->Scale()};
	::glScalef(scale.x, scale.y, scale.z);
	if (Alpha)
		Render_Alpha(Instance->pModel, Instance->Material(), Squaredistance);
	else
		Render(Instance->pModel, Instance->Material(), Squaredistance);
	::glPopMatrix();
}

void opengl46_renderer::Preview_Color(TAnimModel *Instance, float const Squaredistance, int const Size, glm::dvec3 const &Eye, glm::mat4 const &View, glm::mat4 const &Projection, bool const Shadows)
{
	m_renderpass.draw_mode = rendermode::color;
	m_renderpass.pass_camera.position() = Eye;
	m_renderpass.pass_camera.modelview() = View;
	m_renderpass.pass_camera.projection() = Projection;
	m_renderpass.viewport_camera.position() = Eye;
	setup_matrices();

	scene_ubs.projection = OpenGLMatrices.data(GL_PROJECTION);
	gfx::SetSceneCamera(scene_ubs, m_renderpass.pass_camera);
	scene_ubs.time = 0.f;
	for (auto idx = 0; idx < m_shadowpass.size(); ++idx)
	{
		// everything is in the first cascade
		scene_ubs.cascade_end[idx] = std::numeric_limits<float>::max();
	}
	scene_ubs.shadow_fit = glm::vec4{0.f};
	// the model stands on its own, nothing around it
	gfx::sky_occlusion::clear_scene(scene_ubs);
	scene_ubo->update(scene_ubs);
	scene_ubo->bind_uniform();
	// the sun is the only light, and there's no fog
	auto const &modelview{OpenGLMatrices.data(GL_MODELVIEW)};
	light_data.ambient = m_sunlight.ambient;
	light_data.fog_color = glm::vec3{1.f};
	light_data.lights_total = 1;
	light_data.lights_count = 1;
	light_data.lights_clustered = 0;
	// a uniform ambient light, as the preview always had
	light_data.sky_ambient_factor = 0.f;
	light_data.env_ggx = 0;
	light_data.lights[0].type = gl::light_element::type_e::DIR;
	light_data.lights[0].dir = modelview * glm::vec4(m_sunlight.direction, 0.0f);
	light_data.lights[0].color = m_sunlight.diffuse;
	light_data.lights[0].ambient = 0.0f;
	light_data.lights[0].intensity = 1.0f;
	upload_light_header();
	model_ubs.fog_density = 0.f;
	model_ubs.future = glm::mat4();
	model_ubs.emission = 0.f;
	if (Shadows)
	{
		setup_shadow_bind_map();
		setup_shadow_color(colors::shadow);
	}
	else
	{
		setup_shadow_empty_map();
		setup_shadow_color(colors::white);
	}
	setup_env_map(nullptr);

	m_preview.hdr_fb->bind();
	glViewport(0, 0, Size, Size);
	glClearColor(preview_background, preview_background, preview_background, 1.f);
	glClearStencil(0);
	glStencilMask(0xFF);
	m_preview.hdr_fb->clear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
	glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
	glEnable(GL_DEPTH_TEST);
	// every fragment which made it past the alpha test marks the pixel as covered, translucent ones included
	glEnable(GL_STENCIL_TEST);
	glStencilFunc(GL_ALWAYS, 1, 0xFF);
	glStencilOp(GL_KEEP, GL_KEEP, GL_REPLACE);

	setup_drawing(false);
	Preview_Model(Instance, Squaredistance, false);
	setup_drawing(true);
	Preview_Model(Instance, Squaredistance, true);
	setup_drawing(false);

	glDisable(GL_STENCIL_TEST);
	setup_shadow_empty_map();
}

namespace
{

// the least and the greatest pixel the model covers in an image Size wide; the greatest below 0 when it covers none
struct PixelBounds
{
	glm::ivec2 min;
	glm::ivec2 max;
};

PixelBounds coveredPixels(std::vector<std::uint8_t> const &Coverage, int const Size)
{
	PixelBounds bounds{glm::ivec2{Size, Size}, glm::ivec2{-1, -1}};
	for (auto y = 0; y < Size; ++y)
	{
		auto const *row{Coverage.data() + static_cast<std::size_t>(y) * Size};
		for (auto x = 0; x < Size; ++x)
		{
			if (row[x] != 0)
			{
				bounds.min = glm::min(bounds.min, glm::ivec2{x, y});
				bounds.max = glm::max(bounds.max, glm::ivec2{x, y});
			}
		}
	}
	return bounds;
}

// the linear values of the srgb ones
std::array<float, 256> linearValues()
{
	std::array<float, 256> table;
	for (auto idx = 0; idx < 256; ++idx)
	{
		auto const value{idx / 255.f};
		table[idx] = (value <= 0.04045f ? value / 12.92f : std::pow((value + 0.055f) / 1.055f, 2.4f));
	}
	return table;
}

std::uint8_t srgbValue(float const Value)
{
	auto const value{std::clamp(Value, 0.f, 1.f)};
	auto const encoded{(value <= 0.0031308f ? value * 12.92f : 1.055f * std::pow(value, 1.f / 2.4f) - 0.055f)};
	return static_cast<std::uint8_t>(std::lround(encoded * 255.f));
}

// the pixel of the preview in the column x, from the samples of the drawn image which begin in its row sourcey: the samples the model
// doesn't cover are white, the average is taken in linear space
glm::vec3 previewPixel(std::vector<std::uint8_t> const &colors, std::vector<std::uint8_t> const &coverage, int const targetSize, int const supersampling, int const x, int const sourcey)
{
	static auto const tolinear{linearValues()};
	glm::vec3 color{0.f};
	for (auto sample = 0; sample < supersampling * supersampling; ++sample)
	{
		auto const index{static_cast<std::size_t>(sourcey + sample / supersampling) * targetSize + x * supersampling + sample % supersampling};
		if (coverage[index] == 0)
		{
			color += glm::vec3{1.f};
			continue;
		}
		auto const *rgba{colors.data() + index * 4};
		color += glm::vec3{tolinear[rgba[0]], tolinear[rgba[1]], tolinear[rgba[2]]};
	}
	return color / static_cast<float>(supersampling * supersampling);
}

} // namespace

// a preview to be drawn, and the camera it's seen from
struct opengl46_renderer::PreviewView
{
	TAnimModel *instance;
	int size; // of the image
	int margin;
	bool shadows;
	glm::dvec3 centre{0.0}; // of the bounding sphere of the model
	double radius{0.0};
	glm::dvec3 eye{0.0};
	glm::mat4 matrix{1.f};
	glm::mat4 projection{1.f};
	float squareDistance{0.f};
};

// the part of the view shown in the image
struct opengl46_renderer::PreviewCrop
{
	glm::dvec2 centre{0.0};
	double scale{0.75};
	bool tight{false}; // whether the crop was fitted to the model

	glm::mat4 projection(PreviewView const &view) const
	{
		return glm::mat4{glm::scale(glm::dmat4{1.0}, glm::dvec3{scale, scale, 1.0}) * glm::translate(glm::dmat4{1.0}, glm::dvec3{-centre, 0.0})} * view.projection;
	}
	// fits the crop to the pixels covered in an image of the size passsize drawn through it. returns: whether it's final
	bool fit(PixelBounds const &pixels, int const passsize, PreviewView const &view);
};

bool opengl46_renderer::PreviewCrop::fit(PixelBounds const &pixels, int const passsize, PreviewView const &view)
{
	auto const area{1.0 - 2.0 * view.margin / view.size}; // half of the extent of the area for the model, in normalized device coordinates
	// covered area in normalized device coordinates of the uncropped view
	auto const tondc = [&](glm::ivec2 const &Pixel) { return (glm::dvec2{-1.0} + 2.0 * glm::dvec2{Pixel} / static_cast<double>(passsize)) / scale + centre; };
	auto const ndcmin{tondc(pixels.min)};
	auto const ndcmax{tondc(pixels.max + 1)};
	centre = (ndcmin + ndcmax) * 0.5;
	// a model fitted to the area keeps clear of the image edges, unless the margin is too thin to tell
	if (auto const clipped{(pixels.min.x == 0) || (pixels.min.y == 0) || (pixels.max.x == passsize - 1) || (pixels.max.y == passsize - 1)}; clipped && ((false == tight) || (view.margin * passsize / view.size >= 2)))
	{
		// part of the model is out of the view, look again from further away
		scale *= 0.5;
		tight = false;
		return false;
	}
	scale = 2.0 * area / std::max(ndcmax.x - ndcmin.x, ndcmax.y - ndcmin.y);
	// measured through a fitted crop, it's accurate to a pixel of the fitting pass
	auto const fitted{tight};
	tight = true;
	return fitted;
}

bool opengl46_renderer::Render_Preview(TAnimModel *Instance, int const Size, int const Margin, bool const Shadows, std::vector<std::uint8_t> &Image)
{
	if ((Instance == nullptr) || (Instance->pModel == nullptr) || (Size <= 0) || (Margin < 0) || (Margin * 2 >= Size))
	{
		return false;
	}
	// the image is drawn at double size and scaled down, for antialiased edges which blend with the white background
	GLint maxtexturesize{0};
	GLint maxrenderbuffersize{0};
	std::array<GLint, 2> maxviewport{};
	glGetIntegerv(GL_MAX_TEXTURE_SIZE, &maxtexturesize);
	glGetIntegerv(GL_MAX_RENDERBUFFER_SIZE, &maxrenderbuffersize);
	glGetIntegerv(GL_MAX_VIEWPORT_DIMS, maxviewport.data());
	auto const maxsize{std::min({maxtexturesize, maxrenderbuffersize, maxviewport[0], maxviewport[1]})};
	if (Size > maxsize)
	{
		ErrorLog(std::format("preview size {} exceeds the limit of the graphics driver, {}", Size, maxsize));
		return false;
	}
	auto const supersampling{(Size * 2 <= maxsize ? 2 : 1)};
	auto const targetSize{Size * supersampling};
	if (false == Preview_Targets(targetSize))
	{
		return false;
	}

	gl46::MakeContextCurrent(m_window);
	opengl_texture::reset_unit_cache();
	gfx::opengl46_vaogeometrybank::reset();
	m_previewing = true;
	// lights and visibility of the submodels, for this instance
	Instance->RaAnimate(m_framestamp);
	Instance->RaPrepare();

	PreviewView view{Instance, Size, Margin, Shadows && Global.gfx_shadowmap_enabled && (m_shadow_fb != nullptr)};
	if (false == placePreviewCamera(view))
	{
		m_previewing = false;
		return false;
	}
	setPreviewSunlight(view);
	if (view.shadows)
		renderPreviewShadows(view);

	PreviewCrop crop;
	if (false == fitPreviewCrop(view, targetSize, crop))
	{
		// nothing to see
		m_previewing = false;
		m_renderpass.draw_mode = rendermode::none;
		gl::framebuffer::unbind();
		return false;
	}

	// the image itself
	Preview_Color(Instance, view.squareDistance, targetSize, view.eye, view.matrix, crop.projection(view), view.shadows);
	glViewport(0, 0, targetSize, targetSize);
	if (!Global.gfx_shadergamma)
		glEnable(GL_FRAMEBUFFER_SRGB);
	// no bloom, no automatic exposure, no white balance
	model_ubs.param[0] = glm::vec4{0.f, 0.f, 1.f, 0.f};
	model_ubs.param[1].y = 0.f;
	model_ubo->update(model_ubs);
	m_pfx_tonemapping->apply(*m_preview.hdr_tex, m_preview.ldr_fb.get());
	if (!Global.gfx_shadergamma)
		glDisable(GL_FRAMEBUFFER_SRGB);
	opengl_texture::reset_unit_cache();
	// the post processing binds its own vertex array, which the geometry banks don't know about
	gfx::opengl46_vaogeometrybank::reset();

	auto const targetpixels{static_cast<std::size_t>(targetSize) * targetSize};
	std::vector<std::uint8_t> colors(targetpixels * 4);
	m_preview.ldr_fb->bind();
	glReadPixels(0, 0, targetSize, targetSize, GL_RGBA, GL_UNSIGNED_BYTE, colors.data());
	std::vector<std::uint8_t> coverage(targetpixels);
	m_preview.hdr_fb->bind();
	glReadPixels(0, 0, targetSize, targetSize, GL_STENCIL_INDEX, GL_UNSIGNED_BYTE, coverage.data());
	gl::framebuffer::unbind();
	glDepthMask(GL_TRUE);

	m_previewing = false;
	m_renderpass.draw_mode = rendermode::none;

	// the rows are flipped to go from the top
	Image.resize(static_cast<std::size_t>(Size) * Size * 3);
	for (auto y = 0; y < Size; ++y)
	{
		auto *output{Image.data() + static_cast<std::size_t>(y) * Size * 3};
		for (auto x = 0; x < Size; ++x)
		{
			auto const color{previewPixel(colors, coverage, targetSize, supersampling, x, (Size - 1 - y) * supersampling)};
			output[x * 3 + 0] = srgbValue(color.r);
			output[x * 3 + 1] = srgbValue(color.g);
			output[x * 3 + 2] = srgbValue(color.b);
		}
	}
	return true;
}

bool opengl46_renderer::placePreviewCamera(PreviewView &view) const
{
	// bounding sphere of the model, which the camera is placed to fit in its view
	glm::dvec3 boundsmin{std::numeric_limits<double>::max()};
	glm::dvec3 boundsmax{std::numeric_limits<double>::lowest()};
	Preview_Bounds(view.instance->pModel->Root, glm::translate(glm::dmat4{1.0}, view.instance->location()) * glm::dmat4{view.instance->rotation_scale()}, boundsmin, boundsmax);
	if (boundsmin.x > boundsmax.x)
		return false;
	view.centre = (boundsmin + boundsmax) * 0.5;
	view.radius = std::max(0.01, glm::length(boundsmax - boundsmin) * 0.5);
	auto const fieldofview{glm::radians(preview_fieldofview)};
	auto const distance{view.radius / std::sin(fieldofview * 0.5)};
	view.eye = view.centre + glm::normalize(preview_viewdirection) * distance;
	view.matrix = glm::lookAt(view.eye, view.centre, glm::dvec3{0.0, 1.0, 0.0});
	// the sphere is given some slack for parts which aren't where their vertices are, like billboards turning to the camera
	auto const znear{static_cast<float>(std::max(distance - view.radius * 1.5, distance * 0.05))};
	view.projection = gfx::PerspectiveProjection(fieldofview, 1.f, znear);
	// level of detail as seen from the camera, like in Render(TAnimModel *)
	view.squareDistance = static_cast<float>(glm::length2(view.instance->location() - view.eye) / Global.fDistanceFactor);
	return true;
}

void opengl46_renderer::setPreviewSunlight(PreviewView const &view)
{
	// key light from above the left shoulder of the viewer, so the visible sides of the model differ in tone
	auto const forward{glm::normalize(view.centre - view.eye)};
	auto const right{glm::normalize(glm::cross(forward, glm::dvec3{0.0, 1.0, 0.0}))};
	auto const tosun{glm::normalize(-forward * 0.4 + glm::dvec3{0.0, 1.0, 0.0} - right * 0.9)};
	m_sunlight.direction = glm::vec3{-tosun};
	m_sunlight.diffuse = glm::vec4{1.0f, 0.9686275f, 0.9411765f, 1.f};
	m_sunlight.ambient = glm::vec4{0.65f, 0.66f, 0.68f, 1.f};
	m_sunlight.factor = 1.f;
}

void opengl46_renderer::renderPreviewShadows(PreviewView const &view)
{
	// one map covering the whole model, seen from the sun
	m_renderpass.draw_mode = rendermode::shadows;
	m_renderpass.pass_camera.position() = view.centre;
	m_renderpass.pass_camera.modelview() = glm::mat4{glm::lookAt(view.centre, view.centre + glm::dvec3{m_sunlight.direction}, glm::dvec3{0.0, 1.0, 0.0})};
	auto const extent{static_cast<float>(view.radius * 1.5)};
	m_renderpass.pass_camera.projection() = gfx::OrthoProjection(-extent, extent, -extent, extent, -extent, extent);
	m_renderpass.viewport_camera.position() = view.eye;
	setup_matrices();
	scene_ubs.projection = OpenGLMatrices.data(GL_PROJECTION);
	scene_ubo->update(scene_ubs);

	glViewport(0, 0, m_shadowbuffersize, m_shadowbuffersize);
	m_shadow_fb->attach(*m_shadow_tex, GL_DEPTH_ATTACHMENT, 0);
	m_shadow_fb->clear(GL_DEPTH_BUFFER_BIT);
	glEnable(GL_DEPTH_TEST);
	setup_drawing(false);
	Preview_Model(view.instance, view.squareDistance, false);
	gl::framebuffer::unbind();
	for (auto &pass : m_shadowpass)
	{
		pass = m_renderpass;
	}
	// the maps of the cascades hold the model now
	sunCascades.Forget();
}

bool opengl46_renderer::fitPreviewCrop(PreviewView const &view, int const targetSize, PreviewCrop &crop)
{
	// the view is cropped to the part of the image the model covers: a look from a bit further first, to find it,
	// then a closer one at the full size, as thin parts can show up only there, to refine the crop to a pixel.
	// the crop maps the area to the image less the margins
	std::vector<std::uint8_t> coverage;
	for (auto attempt = 0; attempt < 6; ++attempt)
	{
		auto const passsize{(crop.tight ? targetSize : std::min(targetSize, 512))};
		Preview_Color(view.instance, view.squareDistance, passsize, view.eye, view.matrix, crop.projection(view), view.shadows);
		coverage.resize(static_cast<std::size_t>(passsize) * passsize);
		m_preview.hdr_fb->bind();
		glReadPixels(0, 0, passsize, passsize, GL_STENCIL_INDEX, GL_UNSIGNED_BYTE, coverage.data());

		auto const pixels{coveredPixels(coverage, passsize)};
		if (pixels.max.x < 0)
		{
			if (attempt == 0)
				return false;
			// the crop missed the model, start over with the plain view
			crop = PreviewCrop{glm::dvec2{0.0}, 0.5, false};
			continue;
		}
		if (crop.fit(pixels, passsize, view))
			break;
	}
	return true;
}
