// stand-ins for the drawing: of the renderer which draws nothing (rendering/nullrenderer.cpp) the part which keeps the geometry,
// with materials which are but names. its file reaches for the window and the textures

#include "stdafx.h"
#include "drawing.h"

#include "rendering/nullrenderer.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <memory>
#include <vector>

namespace {

// the image of each material, by its handle
std::vector<std::unique_ptr<DescribedTexture>> &images()
{
	static std::vector<std::unique_ptr<DescribedTexture>> list;
	return list;
}

DescribedTexture &image(texture_handle const Texture)
{
	static DescribedTexture none;
	return Texture > 0 && static_cast<std::size_t>(Texture) <= images().size() ? *images()[static_cast<std::size_t>(Texture) - 1] : none;
}

} // namespace

// the materials ------------------------------------------------------------------------------------------------------------

opengl_material::opengl_material() = default;
void opengl_material::finalize(bool) { /* there's nothing to finish in a name */ }
bool opengl_material::update() { return false; }
float opengl_material::get_or_guess_opacity() const { return is_translucent() ? 0.f : 1.f; }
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

ITexture &null_renderer::Texture(texture_handle const Texture)
{
	return image(Texture);
}

ITexture const &null_renderer::Texture(texture_handle const Texture) const
{
	return image(Texture);
}

material_handle null_renderer::Fetch_Material(std::string const &Filename, bool const)
{
	auto const known{std::ranges::find(m_materials, Filename, [](std::shared_ptr<opengl_material> const &Material) { return Material->name; })};
	auto const place{std::distance(m_materials.begin(), known)};
	if (known == m_materials.end())
	{
		auto &material{*m_materials.emplace_back(std::make_shared<opengl_material>())};
		material.name = Filename;
		auto &picture{*images().emplace_back(std::make_unique<DescribedTexture>())};
		picture.name = Filename;
		picture.has_alpha = contains(Filename, '@');
		picture.traits = std::string{contains(Filename, "clamps") ? "s" : ""} + (contains(Filename, "clampt") ? "t" : "");
		material.textures[0] = static_cast<texture_handle>(images().size());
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
	images().clear();
	GfxRenderer = std::make_unique<null_renderer>();
}
