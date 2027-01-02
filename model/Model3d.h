/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/Classes.h"
#include "utilities/Float3d.h"
#include "rendering/geometrybank.h"
#include "rendering/meshlevels.h"
#include "model/material.h"
#include "model/skinning.h"
#include "model/clip.h"

#include <memory>
#include <optional>
#include <string_view>
#include <vector>

#define EU07_USE_GEOMETRYINDEXING

// Ra: specjalne typy submodeli, poza tym GL_TRIANGLES itp.
const int TP_ROTATOR = 256;
const int TP_FREESPOTLIGHT = 257;
const int TP_STARS = 258;
const int TP_TEXT = 259;

namespace t3d_edit
{
struct Look;
}

enum class TAnimType // rodzaj animacji
{
	at_None, // brak
	at_Rotate, // obrót względem wektora o kąt
	at_RotateXYZ, // obrót względem osi o kąty
	at_Translate, // przesunięcie
	at_SecondsJump, // sekundy z przeskokiem
	at_MinutesJump, // minuty z przeskokiem
	at_HoursJump, // godziny z przeskokiem 12h/360°
	at_Hours24Jump, // godziny z przeskokiem 24h/360°
	at_Seconds, // sekundy płynnie
	at_Minutes, // minuty płynnie
	at_Hours, // godziny płynnie 12h/360°
	at_Hours24, // godziny płynnie 24h/360°
	at_Billboard, // obrót w pionie do kamery
	at_Wind, // ruch pod wpływem wiatru
	at_Sky, // animacja nieba
	at_Digital, // dziesięciocyfrowy licznik mechaniczny (z cylindrami)
	at_DigiClk, // zegar cyfrowy jako licznik na dziesięciościanach
	at_Undefined, // animacja chwilowo nieokreślona
	at_Clip // the transform from an animation clip of an EU07M model (SetClipTransform())
};

// the kind of animation of a submodel from what its anim: has in the text, other than false: at_Undefined for one not known
TAnimType AnimTypeOf(std::string_view Type);

namespace scene {
class shape_node;
}

class model_box;
class TModel3d;
struct ParsedTextModel;
namespace eu07m {
struct model;
}
namespace eu07m::payload {
struct light;
}
using nameoffset_sequence = std::vector<std::pair<std::string, glm::vec3>>;

class TSubModel
{ // klasa submodelu - pojedyncza siatka, punkt świetlny albo grupa punktów
    //m7todo: zrobić normalną serializację

    friend opengl46_renderer;
    friend TModel3d; // temporary workaround. TODO: clean up class content/hierarchy
    friend TDynamicObject; // temporary etc
    friend scene::shape_node; // temporary etc

public:
    enum normalization {
        none = 0,
        rescale,
        normalize
    };
    struct geometry_data {
        gfx::geometry_handle handle;
        int vertex_offset;
        int vertex_count;
        int index_offset;
        int index_count;
    };

public:
    int iNext{ 0 };
    int iChild{ 0 };
    int eType{ TP_ROTATOR }; // Ra: modele binarne dają więcej możliwości niż mesh złożony z trójkątów
    int iName{ -1 }; // numer łańcucha z nazwą submodelu, albo -1 gdy anonimowy
    TAnimType b_Anim{ TAnimType::at_None };

	bool HasAnyVertexUserData() const;

    uint32_t iFlags{ 0x0200 }; // bit 9=1: submodel został utworzony a nie ustawiony na wczytany plik
                // flagi informacyjne:
				// bit  0: =1 faza rysowania zależy od wymiennej tekstury 0
				// bit  1: =1 faza rysowania zależy od wymiennej tekstury 1
				// bit  2: =1 faza rysowania zależy od wymiennej tekstury 2
				// bit  3: =1 faza rysowania zależy od wymiennej tekstury 3
				// bit  4: =1 rysowany w fazie nieprzezroczystych (stała tekstura albo brak)
				// bit  5: =1 rysowany w fazie przezroczystych (stała tekstura)
				// bit  7: =1 ta sama tekstura, co poprzedni albo nadrzędny
				// bit  8: =1 wierzchołki wyświetlane z indeksów
				// bit  9: =1 wczytano z pliku tekstowego (jest właścicielem tablic)
				// bit 13: =1 wystarczy przesunięcie zamiast mnożenia macierzy (trzy jedynki)
				// bit 14: =1 wymagane przechowanie macierzy (animacje)
				// bit 15: =1 wymagane przechowanie macierzy (transform niejedynkowy)
	// the pass bits (0x30) weren't in the file but guessed on load from the material (BinInit); a converter keeps them out,
	// so the guess is made again with the real material where the model is drawn
	bool m_passguessed{false};
	// drawn from both sides, its faces not culled: the leaves of a tree of TreeGenX, written once (trees::seen_from_both_sides()).
	// told by the model on load (trees::two_sided_submodel()), never by the file, which has no mark for it
	bool m_twosided{false};
	bool two_sided() const { return m_twosided; }
	union
	{ // transform, nie każdy submodel musi mieć
		float4x4 *fMatrix = nullptr; // pojedyncza precyzja wystarcza
		int iMatrix; // w pliku binarnym jest numer matrycy
	};
	float transformscalestack { 1.0f }; // tolerancescale used in calculate_indices for whole matrix chain
    int iTexture { 0 }; // numer nazwy tekstury, -1 wymienna, 0 brak
    float fLight { -1.0f }; // próg jasności światła do zadziałania selfillum
    glm::vec4 f4Ambient { 1.0f,1.0f,1.0f,1.0f };
    glm::vec4 f4Diffuse { 1.0f,1.0f,1.0f,1.0f };
    glm::vec4 f4Specular { 0.0f,0.0f,0.0f,1.0f };
    glm::vec4 f4Emision { 1.0f,1.0f,1.0f,1.0f };
    glm::vec3 DiffuseOverride { -1.f };
    normalization m_normalizenormals { normalization::none }; // indicates vectors need to be normalized due to scaling etc
	float fHotspotPower { 1.0f }; // natężenie światła punktowego (hotspotpower/100), kolor określa tylko f4Diffuse
    float fWireSize { 0.0f }; // nie używane, ale wczytywane
    float fSquareMaxDist { 10000.0f * 10000.0f };
    float fSquareMinDist { 0.0f };
	// McZapkie-050702: parametry dla swiatla:
    float fNearAttenStart { 40.0f };
    float fNearAttenEnd { 80.0f };
    bool bUseNearAtten { false }; // te 3 zmienne okreslaja rysowanie aureoli wokol zrodla swiatla
    int iFarAttenDecay { 0 }; // ta zmienna okresla typ zaniku natezenia swiatla (0:brak, 1,2: potega 1/R)
    float fFarDecayRadius { 100.0f }; // normalizacja j.w.
    float fCosFalloffAngle { 0.5f }; // cosinus kąta stożka pod którym widać światło
    float fCosHotspotAngle { 0.3f }; // cosinus kąta stożka pod którym widać aureolę i zwiększone natężenie światła
	// opcjonalne parametry światła punktowego (np. z eksportu z blendera):
	float fLightRadius { 0.0f }; // promień kuli świecącej (radius:), metry; 0 to punkt. świeci powierzchnia kuli, więc środek może być np. wewnątrz klosza
	bool bShadeSelf { false }; // cienie światła rzuca także model, do którego ono należy (shadeself:)
	bool bCastShadows { true }; // światło rzuca cienie (castshadows:)
	bool bSoftFalloff { false }; // natężenie maleje jak 1 / (d^2 + r^2), jak przy soft falloff blendera, zamiast świecenia z powierzchni kuli (softfalloff:)
	bool bLightOnly { false }; // tylko oświetlenie: bez świecącego punktu i poświaty, widocznych z daleka (lightonly:)
    float fCosViewAngle { 0.0f }; // cos kata pod jakim sie teraz patrzy

	bool m_rotation_init_done = false;

    TSubModel *Next { nullptr };
    TSubModel *Child { nullptr };
    material_handle m_material { null_handle }; // numer tekstury, -1 wymienna, 0 brak
    // index of the top level branch of the model this submodel belongs to. submodels sharing a branch
    // also share the texture variant picked for them, so a multi-mesh load chunk stays consistent
    int m_variantgroup { 0 };
    bool bWire { false }; // nie używane, ale wczytywane
    float Opacity { 1.0f };
    float f_Angle { 0.0f };
    float3 v_RotateAxis { 0.0f, 0.0f, 0.0f };
	float3 v_Angles { 0.0f, 0.0f, 0.0f };

    float3 v_TransVector { 0.0f, 0.0f, 0.0f };
    geometry_data m_geometry { /*this,*/ { 0, 0 }, 0, 0, 0, 0 };
    std::vector<gfx::MeshLevel> m_levels; // the simplified levels of the mesh, from the finest (gfx.models.simplify)
    // the mesh ClipAlong() cuts: the whole one, with its levels while the part is drawn in its place
    struct clipped_mesh {
        gfx::geometry_handle whole;
        gfx::geometry_handle part;
        std::vector<gfx::MeshLevel> levels;
    };
    std::shared_ptr<clipped_mesh> m_clipped; // none for a mesh never cut
    gfx::vertex_array Vertices;
	gfx::userdata_array Userdata;
    gfx::index_array Indices;
    // the compact streams of a submodel loaded from EU07M, in place of Vertices till they go to the renderer (Insert_Compact())
    gfx::position_array CompactPositions;
    gfx::compact_array CompactAttributes;
    // a submodel of an EU07M model skinned by the joints of a skin: its bind pose, for the renderer to move the vertices by the pose of
    // the joints of each instance (rendering/common/skincache.h)
    std::shared_ptr<skinning::skinned_geometry> m_skin;
    glm::mat4 m_clipanimation{1.f}; // applied after the matrix of the submodel (at_Clip)
    float m_boundingradius { 0 };
    // of a submodel of a streamed EU07M model (modelstreaming): the bounds of its node, minimum and maximum, in its space, taken in
    // place of the vertices, which may not be there (the bounding radius, the bounds of the branches)
    std::array<glm::vec3, 2> const *m_nodebounds { nullptr };
    std::uintptr_t iAnimOwner{ 0 }; // roboczy numer egzemplarza, który ustawił animację
    TAnimType b_aAnim{ TAnimType::at_None }; // kody animacji oddzielnie, bo zerowane
	std::shared_ptr<float4x4> mAnimMatrix; // macierz do animacji kwaternionowych
    // text display (TP_TEXT) data, filled on first use
    std::unordered_map<char32_t, TSubModel *> m_letters; // sub-models of the available characters, by unicode code point
    bool m_lettersready { false }; // whether the character lookup was built yet
    // transparent hasher, so the text layouts can be looked up with any string type without a temporary std::string
    struct text_hash {
        using is_transparent = void;
        std::size_t operator()( std::string_view const Text ) const noexcept { return std::hash<std::string_view>{}( Text ); }
    };
    std::unordered_map<std::string, std::vector<TSubModel *>, text_hash, std::equal_to<>> m_textlayouts; // sub-models of consecutive characters, for each text shown
    TSubModel *Parent{ nullptr }; // nadrzędny, np. do wymnażania macierzy
    int iVisible { 1 }; // roboczy stan widoczności
    float fVisible { 1.f }; // visibility level
	std::string m_materialname; // robocza nazwa tekstury do zapisania w pliku binarnym
	std::string pName; // robocza nazwa
public:
	// the first vertex past the triangle of the given one which is at the same place (Next, of gfx::vertices_at_same_place()) and in a
	// triangle of a common surface (Masks); -1 if there's none
	static int SeekFaceNormal( std::vector<unsigned int> const &Masks, std::vector<int> const &Next, int const Vertex, unsigned int const Mask );
	// the positions of the vertices of the submodel, in its space
	gfx::position_array geometry_positions() const;
	void RaAnimation(TAnimType a);
	void RaAnimation(glm::mat4 &m, TAnimType a);
	// the transform of the submodel from the root of the model, with the animations of the instance drawn (iInstance), in the order the
	// walk of the renderer applies them: the matrix, then the animation, of each submodel flagged as transformed (0xC000)
	glm::mat4 posed_transform();
	// the transform of the submodel within its parent, from an animation clip, for the instance drawn (iInstance)
	void SetClipTransform(glm::mat4 const &Local);
    // returns true if the submodel is a smoke emitter attachment point, false otherwise
    bool is_emitter() const;

	// the state of the walk drawing a model: per thread, as the vulkan renderer walks the passes of the scene on several of them at
	// once (gfx.vulkan.parallelpasses)
	static thread_local size_t iInstance; // identyfikator egzemplarza, który aktualnie renderuje model
	// seed of the currently rendered model instance, combined with m_variantgroup it picks
	// texture variants for materials which declare them. 0 for instances without own seed
	static thread_local std::uint32_t iVariantSeed;
	static thread_local material_handle const *ReplacableSkinId;
	static thread_local int iAlpha; // maska bitowa dla danego przebiegu
	static thread_local float fSquareDist;
	static thread_local TModel3d *pRoot;
	static thread_local std::string *pasText; // tekst dla wyświetlacza (!!!! do przemyślenia)
    TSubModel() = default;
	~TSubModel();
	std::pair<int, int> Load(cParser &Parser, bool dynamic);
	void ChildAdd(TSubModel *SubModel);
	void NextAdd(TSubModel *SubModel);
	TSubModel * NextGet() { return Next; };
	TSubModel * ChildGet() { return Child; };
	TSubModel const * ParentGet() const { return Parent; };
    int count_siblings();
    int count_children();
    // locates submodel mapped with replacable -4
    std::tuple<TSubModel *, bool> find_replacable4();
    // locates particle emitter submodels and adds them to provided list
    void find_smoke_sources( nameoffset_sequence &Sourcelist ) const;
#ifndef EU07_USE_GEOMETRYINDEXING
	int TriangleAdd(TModel3d *m, material_handle tex, int tri);
#endif
	void SetRotate(float3 vNewRotateAxis, float fNewAngle);
	void SetRotateXYZ(glm::vec3 vNewAngles);
	void SetRotateXYZ(float3 vNewAngles);
	void SetTranslate(glm::vec3 vNewTransVector);
	void SetTranslate(float3 vNewTransVector);
	TSubModel * GetFromName( std::string const &search, bool i = true );
    // text display (TP_TEXT): returns sub-models of the characters to draw for provided text, in drawing order
    std::vector<TSubModel *> const & text_letters( std::string const &Text );
	inline float4x4 * GetMatrix() { return fMatrix; };
    inline float4x4 const * GetMatrix() const { return fMatrix; };
    // returns offset vector from root
    glm::vec3 offset( float const Geometrytestoffsetthreshold = 0.f ) const;
    // adds what is seen of the submodel and of its children to the box, from root, turned and moved by the animations of the instance
    // (iInstance). offset() gives the pivot, which may be far from it
    void box( model_box &Box );
    inline void Hide() { iVisible = 0; };

    void create_geometry( std::size_t &Indexoffset, std::size_t &Vertexoffset, gfx::geometrybank_handle const &Bank );
	uint32_t FlagsCheck();
	void WillBeAnimated() {
        iFlags |= 0x4000; };
    // whether something moves it, or may (WillBeAnimated())
    bool Animated() const {
        return ( ( iFlags & 0x4000 ) != 0 ) || ( b_Anim != TAnimType::at_None ); }
	void InitialRotate(bool doit);
	// the indices the submodel read from its file are tied to the Count submodels from s and the MatrixCount transforms from m; one
	// past them (a damaged file) ties to none
	void BinInit(TSubModel *s, int Count, float4x4 *m, std::size_t MatrixCount, std::vector<std::string> *t, std::vector<std::string> *n, bool dynamic);
	static void ReplacableSet(material_handle const *r, int a) {
		ReplacableSkinId = r;
		iAlpha = a; };
	// returns id of texture variant to use for provided submodel of the currently rendered instance
	static std::uint32_t VariantId(TSubModel const *Submodel);
	void Name_Material( std::string_view const Name );
	// the material of the submodel fetched, with its self-illumination; noted only, while a worker thread parses the model ahead of
	// the load (ParseAhead()), to be fetched by the thread which takes the model over
	void FetchMaterial( std::string const &Name );
	void Name( std::string_view const Name );
	// Ra: funkcje do budowania terenu z E3D
	uint32_t Flags() const { return iFlags; };
	void UnFlagNext() { iFlags &= 0x00FFFFFF; };
	void ColorsSet( glm::vec3 const &Ambient, glm::vec3 const &Diffuse, glm::vec3 const &Specular );
    // sets rgb components of diffuse color override to specified value
    void SetDiffuseOverride( glm::vec3 const &Color, bool const Includechildren = false, bool const Includesiblings = false );
    // gets rgb components of any freespot diffuse color (searches also in children)
    std::optional<glm::vec3> GetDiffuse( float Includesiblings = false );
    // sets visibility level (alpha component) to specified value
    void SetVisibilityLevel( float const Level, bool const Includechildren = false, bool const Includesiblings = false );
    // sets light level (alpha component of illumination color) to specified value
    void SetLightLevel( glm::vec4 const &Level, bool const Includechildren = false, bool const Includesiblings = false );
    // sets activation threshold of self-illumination to specitied value
    void SetSelfIllum( float const Threshold, bool const Includechildren = false, bool const Includesiblings = false );
	inline float3 Translation1Get() {
		return fMatrix ? *fMatrix->TranslationGet() + v_TransVector : v_TransVector; }
	inline float3 Translation2Get() {
		return *fMatrix->TranslationGet() + Child->Translation1Get(); }
    material_handle GetMaterial() const {
		return m_material; }
	void ParentMatrix(float4x4 *m) const;
    void ReplaceMatrix(const glm::mat4 &mat);
    void ReplaceMaterial(const std::string &name);
	float MaxY( float4x4 const &m ) const;
    std::shared_ptr<std::vector<glm::vec2>> screen_touch_list; // for python screen touching
    glm::mat4 future_transform;

	void deserialize(std::istream&);
	void serialize(std::ostream&,
		std::vector<TSubModel*>&,
		std::vector<std::string>&,
		std::vector<std::string>&,
		std::vector<float4x4>&);
    void serialize_geometry( std::ostream &Output, bool const Packed, bool const Indexed, bool const UserData ) const;
    // draws only the part of the mesh no further than Distance along Axis (a unit vector) from the origin of the submodel, in its
    // space, in every pass and for the mouse. the mesh itself stays as it is. returns: false for a submodel without triangles in the
    // renderer
    bool ClipAlong( glm::vec3 const &Axis, float Distance );
    // the whole mesh is drawn again
    void Unclip();
    // the whole mesh, whatever part of it is drawn
    gfx::geometry_handle const & WholeGeometry() const {
        return m_clipped ? m_clipped->whole : m_geometry.handle; }
    int index_size() const;
    void serialize_indices( std::ostream &Output, int const Size ) const;
    // the simplified levels of the mesh put in the bank of the model (gfx.models.simplify). once the submodel has its parent and its geometry
    void make_levels( gfx::geometrybank_handle const &Bank );
    // places contained geometry in provided ground node
};

class TModel3d
{
    friend opengl46_renderer;

public:
    // submodels which scenery instances of the model refer to by name
    struct instance_submodels {
        std::array<TSubModel *, 8> lights_on {}; // Light_On00 - Light_On07
        std::array<TSubModel *, 8> lights_off {}; // Light_Off00 - Light_Off07
        std::array<TSubModel *, 4> variants {}; // winter_variant, spring_variant, summer_variant, autumn_variant
    };
    TSubModel *Root { nullptr }; // drzewo submodeli
    uint32_t iFlags { 0 }; // Ra: czy submodele mają przezroczyste tekstury
    // Ra: publiczne tymczasowo
    gfx::geometrybank_handle m_geometrybank;
    int m_indexcount { 0 };
    int m_vertexcount { 0 }; // ilość wierzchołków
private:
	void dropBinary();
	std::vector<std::string> Textures; // nazwy tekstur
	std::vector<std::string> Names; // nazwy submodeli
    std::vector<float4x4> Matrices; // submodel matrices
    int iSubModelsCount { 0 }; // Ra: używane do tworzenia binarnych
	std::string asBinary; // nazwa pod którą zapisać model binarny
    std::string m_filename;
    bool m_sways{false};
    float m_nearestlevelend{0.f};
    nameoffset_sequence m_smokesources; // list of particle sources defined in the model
    instance_submodels m_instancesubmodels; // filled on first use, see instance_parts()
    bool m_instancesubmodelslocated { false };
    std::vector<float> m_lodbounds; // filled on first use, see lod_bounds()
    bool m_lodboundsfound { false };
    bool m_lightpoints { false }; // see HasLightPoints()
    std::uint32_t m_stateversion { 0 }; // see state_version()
    std::uint32_t m_shapeversion { 0 }; // see ShapeVersion()
    std::vector<skinning::skin> m_skins; // of an EU07M model, the skinned submodels refer to them
    std::vector<animation::clip> m_clips; // of an EU07M model, the nodes are the submodels of the same index
    std::vector<animation::channel> m_channels; // of an EU07M model
    bool m_streamed { false }; // the geometry is streamed (modelstreaming)
    std::vector<std::array<glm::vec3, 2>> m_nodebounds; // of a streamed EU07M model, for TSubModel::m_nodebounds

    void finish_binary( bool dynamic, bool hastangents );
    // the bounding radius of a streamed model from the bounds of its nodes, in place of TSubModel::create_geometry()
    void bounds_from_nodes();
    // the geometry bank of an EU07M model made streamed, the bounds of the nodes kept (model/eu07m/eu07m_load.cpp)
    void stream_geometry( std::string const &FileName, eu07m::model const &Model, std::uint64_t const Hash );
    // the flags of the submodel tree worked out again after the editor changed it, and the renderer told
    void submodels_changed();
    std::vector<std::unique_ptr<TSubModel>> m_editorsubmodels; // added by the editor, linked into the tree
    std::vector<std::unique_ptr<float4x4>> m_editormatrices; // given by the editor to submodels which had none
    float m_swayreach { 0.f }; // see sway_reach()
    bool m_layoutonly { false }; // read without the geometry, see LoadFromBinFile()
    bool m_lodphases { false }; // see has_lod_phases()
    float m_largestscale { 1.f }; // see largest_scale()

public:
    // the geometry of the model may be streamed (modelstreaming): set by who asks for the model before it's loaded
    // (TModelsManager::GetModel()), for the scenery models
    bool m_drawnelsewhere { true }; // not only the instances of the scenery and the vehicles draw it (TModelsManager::DrawnElsewhere())
    bool m_streamable { false };

    TModel3d() = default;
    ~TModel3d();
    // the geometry is streamed: its banks get their data when they're drawn and let go of it when unused
    bool streamed() const {
        return m_streamed; }
    // the geometry of a streamed model loaded now and kept for good: the model is wanted by something which reads its vertices (a vehicle)
    void pin_geometry() const;
    // a model of the catenary with phases of detail ("_LOD<n>") which got their ranges on load (assign_lod_ranges() in Model3d.cpp)
    bool has_lod_phases() const {
        return m_lodphases; }
    float bounding_radius() const {
        return Root ? Root->m_boundingradius : 0.f; }
    // the largest scale an instance of the model was placed at, 1 at least. the draws of a model are shared by its instances, so its
    // simplified levels are picked for the largest of them (gfx.models.simplify)
    float largest_scale() const {
        return m_largestscale; }
    void placed_at_scale( float const Scale ) {
        if( Scale > m_largestscale ) {
            m_largestscale = Scale;
            state_changed(); } }
    // how far beyond its bounds the vertex shaders can take the model, metres in the world whatever the scale of its node: the
    // sway of a tree of TreeGenX in the wind (model/TreeGenXModels.cpp). the instances are culled with bounds this much larger
    float sway_reach() const {
        return m_swayreach; }
    void sway_reach( float const Reach ) {
        m_swayreach = Reach; }
	inline TSubModel * GetSMRoot() { return Root; };
	TSubModel * GetFromName(std::string const &Name) const;
	// all the submodels drawn whole again (TSubModel::Unclip())
	void Unclip();
    // returns submodels which scenery instances of the model refer to by name. the search for a name goes through the whole
    // submodel tree, so it's done once for the model instead of once for each of its instances
    instance_submodels const & instance_parts();
    // returns the distinct bounds of the visibility ranges of the submodels (fSquareMinDist and fSquareMaxDist, squared), sorted:
    // they split the distance into bands in which the same submodels are drawn. found once for the model, like instance_parts()
    std::vector<float> const & lod_bounds();
    // whether the model holds light points seen from afar: freespot lights which aren't only lights (lightonly:). found as it loads
    bool HasLightPoints() const {
        return m_lightpoints; }
    // the submodels of the model are shared by everything drawn with it, which sets their state (lights, animations, visibility)
    // before it's drawn. the version changes when something which may set it differently than the last time did, or the submodels
    // changed, so the renderer can tell whether what it worked out from them still holds
    std::uint32_t state_version() const {
        return m_stateversion; }
    void state_changed() {
        ++m_stateversion;
        ++m_shapeversion; }
    // the version of the submodels themselves: their tree, places, geometry and kinds. it stays the same as what is drawn with the
    // model sets their state before each draw (StateSet()), so what depends on the submodels alone can be kept from frame to frame
    std::uint32_t ShapeVersion() const {
        return m_shapeversion; }
    // the state of the submodels is set for a draw: their lights, animations and visibility, and nothing else of them
    void StateSet() {
        ++m_stateversion; }
    std::vector<skinning::skin> const & skins() const {
        return m_skins; }
    std::vector<animation::clip> const & clips() const {
        return m_clips; }
    // the index of the clip with the name, regardless of case, as the submodels are found by theirs
    std::optional<std::size_t> FindClip( std::string_view Name ) const {
        return animation::find_clip( m_clips, Name ); }
    // the nodes the clip moves set where it has them at Time seconds, for what is drawn of the model next
    void SetClipPose( std::size_t Clip, float Time );
    std::vector<animation::channel> const & channels() const {
        return m_channels; }
    int submodel_count() const {
        return iSubModelsCount; }
	TSubModel * AddToNamed(const char *Name, TSubModel *SubModel);
    nameoffset_sequence const & find_smoke_sources();
	void AddTo(TSubModel *tmp, TSubModel *SubModel);
	void LoadFromTextFile(std::string const &FileName, bool dynamic);
	// the submodels of a text model read from the parser, one after another
	void ParseText(cParser &Parser, bool Dynamic);
	// the text model of the file parsed by a worker thread ahead of the load (model/TextModelsAhead.cpp), with its materials and what it
	// logs kept for LoadFromTextFile() of the thread which loads it; none if the parse failed, for that thread to parse it itself
	static std::unique_ptr<ParsedTextModel> ParseAhead(std::string const &File, bool Dynamic);
	// takes over the submodels of a model parsed ahead (ParseAhead()), logging what was logged and fetching the materials, in the
	// order the parse came to them
	void Adopt(ParsedTextModel &Parsed);
	// the text file LoadFromFile() parses for the model of the name (without its extension): its .t3d where no .e3d (nor a current
	// .ng3d, with modelformat ng3d: Ng3d) takes its place, none otherwise; with priorityloadtext3d (TextFirst) the .t3d wherever
	// there is one. The settings are given, not read, for a thread which mustn't read them while the load may change them
	static std::string TextFileParsed(std::string const &Name, bool TextFirst, bool Ng3d);
	void LoadFromBinFile(std::string const &FileName, bool dynamic);
	// the model from an EU07M file (model/eu07m/eu07m_load.cpp), as LoadFromBinFile builds it from E3D. returns false, with the reason
	// in the log and nothing loaded, when the file can't be read or isn't valid
	bool LoadFromEU07M(std::string const &FileName, bool dynamic);
	// the light of the submodel as the loading of an EU07M model sets it from Light (model/eu07m/eu07m_load.cpp)
	static void ApplyEU07MLight(TSubModel &Submodel, eu07m::payload::light const &Light);
	// for the editor, which shows a change of an EU07M file on the model at once. a new submodel of a light, the last child of
	// Parent, placed by Local in its space and kept by the model
	TSubModel &AddEditorLight(TSubModel &Parent, std::string_view const Name, glm::mat4 const &Local, std::uint32_t Flags, eu07m::payload::light const &Light);
	// for the editor: a new empty submodel, a mesh with no vertices which the parts under it hang on, the last child of Parent, placed by
	// Local in its space and kept by the model
	TSubModel &AddEditorEmpty(TSubModel &Parent, std::string_view const Name, glm::mat4 const &Local);
	// for the editor: a new submodel made as Source is, with a copy of its geometry of its own, the last child of Parent, placed by Local
	// in its space and kept by the model; what hangs on Source isn't copied with it
	TSubModel &AddEditorCopy(TSubModel &Parent, TSubModel const &Source, std::string_view const Name, glm::mat4 const &Local);
	// the transform of the submodel in the space of its parent; a submodel without one of its own gets one, kept by the model
	void SetEditorTransform(TSubModel &Submodel, glm::mat4 const &Local);
	// the squared distances from which and up to which the submodel is drawn; 0 as the upper one is the default of a submodel
	void SetEditorRange(TSubModel &Submodel, float MinSq, float MaxSq);
	// for the editor: the look of the submodel as TSubModel::Load takes it from the text (colours, glow, opacity, map, animation).
	// NewMap: its material is looked for anew, in the folder of the textures set (Global.asCurrentTexturePath); otherwise it keeps the
	// one it has, which the loader found in the folder of the model
	void SetEditorLook(TSubModel &Submodel, t3d_edit::Look const &Look, bool NewMap);
	// for the editor: the name of the submodel, as the scenery, the .mmd and the lookups by name find it
	void SetEditorName(TSubModel &Submodel, std::string_view const Name);
	// for the editor, which moves the pivot of a part: the vertices of the submodel moved by Offset in its space, on the gpu and in
	// the copy the model keeps. false when the renderer has none of them, or can't replace them
	bool ShiftEditorVertices(TSubModel &Submodel, glm::vec3 const &Offset);
	// for the editor: the submodel taken out of the children of its parent, where it's no longer drawn; it stays where it's kept.
	// returns the child before it, none when it was the first one or has no parent (then it isn't taken out)
	TSubModel *UnlinkEditorSubmodel(TSubModel &Submodel);
	// for the editor: the submodel put back among the children of Parent, after Previous, or as the first child when Previous is none
	void LinkEditorSubmodel(TSubModel &Submodel, TSubModel &Parent, TSubModel *Previous);
    bool LoadFromFile(std::string const &FileName, bool dynamic);
	// the model from the text of a .t3d made by the code, with no file behind it; Name is what the log and NameGet() call it
	bool LoadFromText(std::string const &Name, std::string const &Text);
    TSubModel *AppendChildFromGeometry(std::string_view const name, const std::string &parent, const gfx::vertex_array &vertices, const gfx::index_array &indices);
	// returns: whether the whole of the file was written
	bool SaveToBinFile(std::string const &FileName);
	uint32_t Flags() const { return iFlags; };
	void Init();
	// assigns each top level branch of the model, and everything below it, its own variant group id
	void assign_variant_groups();
	std::string NameGet() const { return m_filename; };
	// a tree of TreeGenX, which sways in the wind (gl::model_ubs::swaying): told by the file it was loaded from, never by its vertices
	bool sways() const { return m_sways; }
	// the square of the distance the nearest level of detail of a tree of TreeGenX ends at (its submodels drawn from 0, the levels
	// following them), 0 for any other model and for a tree with a single level
	float NearestLevelEnd() const { return m_nearestlevelend; }
    nameoffset_sequence const & smoke_sources() const {
        return m_smokesources; }
	int TerrainCount() const;
	TSubModel * TerrainSquare(int n);
	void deserialize(std::istream &s, size_t size, bool dynamic);
    // the model holds the submodels, their names and transforms, but none of their geometry (a model of the scenery in a
    // test run with test.noassets)
    bool layout_only() const {
        return m_layoutonly; }
};

//---------------------------------------------------------------------------
