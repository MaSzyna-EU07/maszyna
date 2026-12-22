// stand-ins for the drawing: of the renderer which draws nothing (rendering/nullrenderer.cpp) the part which keeps the geometry,
// with materials which are but names. its file reaches for the window and the textures

#include "stdafx.h"
#include "drawing.h"

#include "rendering/nullrenderer.h"

#include <algorithm>

// the materials ------------------------------------------------------------------------------------------------------------

opengl_material::opengl_material() = default;
void opengl_material::finalize(bool) { /* there's nothing to finish in a name */ }
bool opengl_material::update() { return false; }
float opengl_material::get_or_guess_opacity() const { return 0.f; }
// told by the name here, for the tests to have both kinds
bool opengl_material::is_translucent() const { return name.starts_with("glass"); }

texture_bank::~texture_bank() = default;
void texture_source::make_stub() { /* no texture is made */ }
void texture_source::make_from_memory(std::size_t, std::size_t, std::uint8_t const *) { /* no texture is made */ }
void texture_source::set_components_hint(GLint) { /* no texture is made */ }

// the renderer -------------------------------------------------------------------------------------------------------------

auto gfx_renderer::Terrain_Material(material_handle const, std::vector<gfx::terrain_layer> const &, int const, std::uint8_t const *, glm::vec3 const &, int const, std::uint8_t const *)
    -> material_handle
{
	return null_handle;
}

void null_imgui_renderer::BeginFrame() { /* no window is drawn */ }
bool null_renderer::Init(GLFWwindow *) { return true; }
bool null_renderer::Render() { return true; }
auto null_renderer::Fetch_Shader(std::string const &) -> std::shared_ptr<gfx::shader_program> { return nullptr; }
texture_handle null_renderer::Fetch_Texture(std::string const &, bool const, GLint) { return null_handle; }

ITexture &null_renderer::Texture(texture_handle const)
{
	static DescribedTexture none;
	return none;
}

ITexture const &null_renderer::Texture(texture_handle const) const
{
	static DescribedTexture const none;
	return none;
}

material_handle null_renderer::Fetch_Material(std::string const &Filename, bool const)
{
	auto const known{std::ranges::find(m_materials, Filename, [](std::shared_ptr<opengl_material> const &Material) { return Material->name; })};
	auto const place{std::distance(m_materials.begin(), known)};
	if (known == m_materials.end())
	{
		m_materials.emplace_back(std::make_shared<opengl_material>())->name = Filename;
	}
	return static_cast<material_handle>(place + 1);
}

IMaterial const *null_renderer::Material(material_handle const Material) const
{
	static opengl_material const none;
	return Material > 0 && static_cast<std::size_t>(Material) <= m_materials.size() ? m_materials[static_cast<std::size_t>(Material) - 1].get() : &none;
}

void test::start_drawing()
{
	GfxRenderer = std::make_unique<null_renderer>();
}
