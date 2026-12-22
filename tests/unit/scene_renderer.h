#pragma once

#include "interfaces/IMaterial.h"
#include "rendering/renderer.h"

#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace test
{

// what the renderer of the tests throws when it's asked for a texture
struct no_texture : public std::logic_error
{
	no_texture() : std::logic_error{"no textures in the unit tests"} {}
};

// a renderer which draws nothing and keeps what the code under test gives it and asks it for: the geometry in chunks, and the
// materials by their names. a material of a name with "glass" in it is see-through
class scene_renderer : public gfx_renderer // NOSONAR(cpp:S1448) one method for each of gfx_renderer, which has as many
{
  public:
	struct material : public IMaterial
	{
		explicit material(std::string Name) : name{std::move(Name)} {}
		void finalize(bool) override { /* nothing to load */ }
		bool update() override { return false; }
		float get_or_guess_opacity() const override { return (name.find("glass") != std::string::npos) ? 0.f : 1.f; }
		bool is_translucent() const override { return (name.find("glass") != std::string::npos); }
		glm::vec2 GetSize() const override { return {-1.f, -1.f}; }
		std::string GetName() const override { return name; }
		std::optional<float> GetSelfillum() const override { return std::nullopt; }
		int GetShadowRank() const override { return 0; }
		texture_handle GetTexture(int) const override { return 0; }
		std::string name;
	};
	struct chunk
	{
		gfx::index_array indices;
		gfx::vertex_array vertices;
		gfx::userdata_array userdata;
	};

	// the geometry kept under a handle of its own
	gfx::geometry_handle keep(gfx::vertex_array Vertices, gfx::index_array Indices = {})
	{
		m_chunks.push_back(std::make_unique<chunk>(std::move(Indices), std::move(Vertices), gfx::userdata_array{}));
		return {1, static_cast<std::uint32_t>(m_chunks.size())};
	}

	bool Init(GLFWwindow *) override { return true; }
	bool AddViewport(global_settings::extraviewport_config const &) override { return false; }
	void Shutdown() override { /* nothing to shut down */ }
	bool Render() override { return true; }
	void SwapBuffers() override { /* nothing drawn */ }
	float Framerate() override { return 0.f; }
	gfx::geometrybank_handle Create_Bank() override { return {1, 0}; }
	gfx::geometry_handle Insert(gfx::index_array &Indices, gfx::vertex_array &Vertices, gfx::userdata_array &, gfx::geometrybank_handle const &, int const) override { return keep(Vertices, Indices); }
	gfx::geometry_handle Insert(gfx::vertex_array &Vertices, gfx::userdata_array &, gfx::geometrybank_handle const &, int const) override { return keep(Vertices); }
	bool Replace(gfx::vertex_array &, gfx::userdata_array &, gfx::geometry_handle const &, int const, std::size_t const) override { return false; }
	bool Append(gfx::vertex_array &, gfx::userdata_array &, gfx::geometry_handle const &, int const) override { return false; }
	gfx::index_array const &Indices(gfx::geometry_handle const &Geometry) const override { return at(Geometry).indices; }
	gfx::vertex_array const &Vertices(gfx::geometry_handle const &Geometry) const override { return at(Geometry).vertices; }
	gfx::userdata_array const &UserData(gfx::geometry_handle const &Geometry) const override { return at(Geometry).userdata; }
	material_handle Fetch_Material(std::string const &Filename, bool const) override
	{
		for (std::size_t i = 0; i < m_materials.size(); ++i)
		{
			if (m_materials[i]->name == Filename)
			{
				return static_cast<material_handle>(i + 1);
			}
		}
		m_materials.push_back(std::make_unique<material>(Filename));
		return static_cast<material_handle>(m_materials.size());
	}
	void Bind_Material(material_handle const, TSubModel const *, lighting_data const *) override { /* nothing drawn */ }
	IMaterial const *Material(material_handle const Material) const override { return Material > 0 ? m_materials.at(Material - 1).get() : IMaterial::null_material(); }
	std::shared_ptr<gfx::shader_program> Fetch_Shader(std::string const &) override { return nullptr; }
	texture_handle Fetch_Texture(std::string const &, bool const, GLint) override { return 0; }
	void Bind_Texture(texture_handle const) override { /* nothing drawn */ }
	void Bind_Texture(std::size_t const, texture_handle const) override { /* nothing drawn */ }
	ITexture &Texture(texture_handle const) override { throw no_texture{}; }
	ITexture const &Texture(texture_handle const) const override { throw no_texture{}; }
	void Pick_Control_Callback(std::function<void(TSubModel const *, glm::vec2 const)> const &) override { /* no mouse */ }
	void Pick_Node_Callback(std::function<void(scene::basic_node *)> const &) override { /* no mouse */ }
	TSubModel const *Pick_Control() const override { return nullptr; }
	scene::basic_node const *Pick_Node() const override { return nullptr; }
	glm::dvec3 Mouse_Position() const override { return glm::dvec3{0.0}; }
	void Update(double const) override { /* nothing to update */ }
	void Update_Pick_Control() override { /* no mouse */ }
	void Update_Pick_Node() override { /* no mouse */ }
	glm::dvec3 Update_Mouse_Position() override { return glm::dvec3{0.0}; }
	bool Debug_Ui_State(std::optional<bool>) override { return false; }
	std::string const &info_times() const override { return m_nothing; }
	std::string const &info_stats() const override { return m_nothing; }
	imgui_renderer *GetImguiRenderer() override { return nullptr; }
	void MakeScreenshot() override { /* nothing drawn */ }

  private:
	chunk const &at(gfx::geometry_handle const &Geometry) const { return *m_chunks.at(Geometry.chunk - 1); }

	std::vector<std::unique_ptr<chunk>> m_chunks;
	std::vector<std::unique_ptr<material>> m_materials;
	std::string m_nothing;
};

// the renderer of the game for the life of the object
class scene_renderer_scope
{
  public:
	scene_renderer_scope() : m_before{std::move(GfxRenderer)}
	{
		auto made{std::make_unique<scene_renderer>()};
		m_renderer = made.get();
		GfxRenderer = std::move(made);
	}
	~scene_renderer_scope() { GfxRenderer = std::move(m_before); }
	scene_renderer_scope(scene_renderer_scope const &) = delete;
	scene_renderer_scope &operator=(scene_renderer_scope const &) = delete;
	scene_renderer *operator->() const { return m_renderer; }

  private:
	std::unique_ptr<gfx_renderer> m_before;
	scene_renderer *m_renderer{nullptr};
};

} // namespace test
