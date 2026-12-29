// a stand-in for the renderer: nothing is drawn, the materials have names only

#include "stdafx.h"
#include "fake_renderer.h"

#include "interfaces/IMaterial.h"
#include "rendering/renderer.h"

#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>

namespace {

using Pick = std::function<void(TSubModel const *, glm::vec2 const)>;

std::vector<Pick> &picks()
{
	static std::vector<Pick> asked;
	return asked;
}

struct NoTextures : public std::logic_error
{
	using std::logic_error::logic_error;
};

struct NamedMaterial : public IMaterial
{
	explicit NamedMaterial(std::string Name) : name{std::move(Name)} {}
	void finalize(bool) override { /* nothing to load */ }
	bool update() override { return false; }
	float get_or_guess_opacity() const override { return 1.f; }
	bool is_translucent() const override { return false; }
	glm::vec2 GetSize() const override { return {-1.f, -1.f}; }
	std::string GetName() const override { return name; }
	std::optional<float> GetSelfillum() const override { return std::nullopt; }
	int GetShadowRank() const override { return 0; }
	texture_handle GetTexture(int) const override { return 0; }
	std::string name;
};

class NoRenderer : public gfx_renderer // NOSONAR(cpp:S1448) the operations rendering/renderer.h asks of a renderer
{
  public:
	explicit NoRenderer(std::vector<std::string> const &Materials)
	{
		for (auto const &name : Materials)
		{
			m_materials.push_back(std::make_unique<NamedMaterial>(name));
		}
	}

	bool Init(GLFWwindow *) override { return true; }
	bool AddViewport(extraviewport_config const &) override { return false; }
	void Shutdown() override { /* nothing to shut down */ }
	bool Render() override { return true; }
	void SwapBuffers() override { /* nothing drawn */ }
	float Framerate() override { return 0.f; }
	gfx::geometrybank_handle Create_Bank() override { return {1, 0}; }
	gfx::geometry_handle Insert(gfx::index_array &, gfx::vertex_array &, gfx::userdata_array &, gfx::geometrybank_handle const &, int const) override { return {}; }
	gfx::geometry_handle Insert(gfx::vertex_array &, gfx::userdata_array &, gfx::geometrybank_handle const &, int const) override { return {}; }
	bool Replace(gfx::vertex_array &, gfx::userdata_array &, gfx::geometry_handle const &, int const, std::size_t const) override { return false; }
	bool Append(gfx::vertex_array &, gfx::userdata_array &, gfx::geometry_handle const &, int const) override { return false; }
	gfx::index_array const &Indices(gfx::geometry_handle const &) const override { return m_indices; }
	gfx::vertex_array const &Vertices(gfx::geometry_handle const &) const override { return m_vertices; }
	gfx::userdata_array const &UserData(gfx::geometry_handle const &) const override { return m_userdata; }
	material_handle Fetch_Material(std::string const &, bool const) override { return null_handle; }
	void Bind_Material(material_handle const, TSubModel const *, lighting_data const *) override { /* nothing drawn */ }
	IMaterial const *Material(material_handle const Material) const override { return Material > 0 ? m_materials.at(Material - 1).get() : IMaterial::null_material(); }
	std::shared_ptr<gfx::shader_program> Fetch_Shader(std::string const &) override { return nullptr; }
	texture_handle Fetch_Texture(std::string const &, bool const, GLint) override { return 0; }
	void Bind_Texture(texture_handle const) override { /* nothing drawn */ }
	void Bind_Texture(std::size_t const, texture_handle const) override { /* nothing drawn */ }
	ITexture &Texture(texture_handle const) override { throw NoTextures("no textures in the engine tests"); }
	ITexture const &Texture(texture_handle const) const override { throw NoTextures("no textures in the engine tests"); }
	void Pick_Control_Callback(Pick const &Callback) override { picks().push_back(Callback); }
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
	std::vector<std::unique_ptr<NamedMaterial>> m_materials;
	gfx::index_array m_indices;
	gfx::vertex_array m_vertices;
	gfx::userdata_array m_userdata;
	std::string m_nothing;
};

} // namespace

// what the base class of the renderers and the banks of geometry are linked with
void gfx_renderer::Release_Material(material_handle const) { /* no textures here */ }
material_handle gfx_renderer::Terrain_Material(material_handle const, std::vector<gfx::terrain_layer> const &, int const, std::uint8_t const *, glm::vec3 const &, int const, std::uint8_t const *) { return null_handle; } // NOSONAR(cpp:S107) signature from rendering/renderer.h
gfx::vertex_array gfx::decode_compact(gfx::position_array const &, gfx::compact_array const &) { return {}; }

void test::answerPicks()
{
	for (auto const &answer : std::exchange(picks(), {}))
	{
		answer(nullptr, glm::vec2{0.f});
	}
}

test::Renderer::Renderer(std::vector<std::string> const &Materials)
{
	GfxRenderer = std::make_unique<NoRenderer>(Materials);
}

test::Renderer::~Renderer()
{
	GfxRenderer.reset();
}
