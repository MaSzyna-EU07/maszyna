/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
/*
MaSzyna EU07 locomotive simulator
Copyright (C) 2001-2004  Marcin Wozniak, Maciej Czapkiewicz and others

*/

#include "stdafx.h"
#include "model/Model3d.h"
#include "model/modelbox.h"
#include "model/meshclip.h"
#include "model/TreeGenXModels.h"
#include "model/TextModelsAhead.h"
#include "model/smokesource.h"
#include "world/trees/treepool.h"

#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/datanumber.h"
#include "utilities/utilities.h"
#include "rendering/renderer.h"
#include "utilities/Timer.h"
#include "simulation/simulation.h"
#include "simulation/simulationtime.h"
#include "world/mtable.h"
#include "scene/sn_utils.h"
#include "utilities/wholefile.h"
#include "utilities/parser.h"
#include "application/modelview.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cctype>
#include <format>
#include <span>
#include <string_view>
#include <filesystem>
#include <initializer_list>
#include <limits>
#include <system_error>

//---------------------------------------------------------------------------

using namespace Mtable;

thread_local float TSubModel::fSquareDist = 0.f;
thread_local std::uintptr_t TSubModel::iInstance; // numer renderowanego egzemplarza obiektu
thread_local std::uint32_t TSubModel::iVariantSeed = 0; // ziarno losowania wariantów tekstur renderowanego egzemplarza
thread_local texture_handle const *TSubModel::ReplacableSkinId = nullptr;
thread_local int TSubModel::iAlpha = 0x30300030; // maska do testowania flag tekstur wymiennych
thread_local TModel3d *TSubModel::pRoot; // Ra: tymczasowo wskaźnik na model widoczny z submodelu
thread_local std::string *TSubModel::pasText;

namespace
{
// the model this thread parses ahead of the load (ParseAhead()), if it does
ParsedTextModel *&parsed_ahead()
{
	thread_local ParsedTextModel *parsed{nullptr};
	return parsed;
}
} // namespace
// przykłady dla TSubModel::iAlpha:
// 0x30300030 - wszystkie bez kanału alfa
// 0x31310031 - tekstura -1 używana w danym cyklu, pozostałe nie
// 0x32320032 - tekstura -2 używana w danym cyklu, pozostałe nie
// 0x34340034 - tekstura -3 używana w danym cyklu, pozostałe nie
// 0x38380038 - tekstura -4 używana w danym cyklu, pozostałe nie
// 0x3F3F003F - wszystkie wymienne tekstury używane w danym cyklu
// Ale w TModel3d okerśla przezroczystość tekstur wymiennych!

TSubModel::~TSubModel()
{

	if (iFlags & 0x0200)
	{ // wczytany z pliku tekstowego musi sam posprzątać
		SafeDelete(Next);
		SafeDelete(Child);
		delete fMatrix; // własny transform trzeba usunąć (zawsze jeden)
	}
};

void TSubModel::Name_Material(std::string_view const Name)
{ // ustawienie nazwy submodelu, o
  // ile nie jest wczytany z E3D
	if (iFlags & 0x0200)
	{ // tylko jeżeli submodel zosta utworzony przez new
		m_materialname = Name;
	}
};

void TSubModel::FetchMaterial(std::string const &Name)
{
	if (auto *const ahead{parsed_ahead()}; ahead != nullptr)
	{
		// at the same point of what the parse logs
		ahead->materials.emplace_back(ahead->logs.size(), this, Name);
		return;
	}
	m_material = GfxRenderer->Fetch_Material(Name);
	if (m_material > 0)
	{
		const IMaterial *mat = GfxRenderer->Material(m_material);
		// and same thing with selfillum
		if (mat->GetSelfillum().has_value())
			fLight = *mat->GetSelfillum();
	}
}

void TSubModel::Name(std::string_view const Name)
{ // ustawienie nazwy submodelu, o ile
  // nie jest wczytany z E3D
	if (iFlags & 0x0200)
		pName = Name;
};

// sets rgb components of diffuse color override to specified value
void TSubModel::SetDiffuseOverride(glm::vec3 const &Color, bool const Includechildren, bool const Includesiblings)
{

	if (eType == TP_FREESPOTLIGHT)
	{
		DiffuseOverride = Color;
	}
	if (true == Includesiblings)
	{
		auto sibling{this};
		while ((sibling = sibling->Next) != nullptr)
		{
			sibling->SetDiffuseOverride(Color, Includechildren, false); // no need for all siblings to duplicate the work
		}
	}
	if (true == Includechildren && Child != nullptr)
	{
		Child->SetDiffuseOverride(Color, Includechildren, true); // node's children include child's siblings and children
	}
}

std::optional<glm::vec3> TSubModel::GetDiffuse(float Includesiblings)
{
	if (eType == TP_FREESPOTLIGHT)
	{
		if (DiffuseOverride.x >= 0.0f)
			return DiffuseOverride;
		else
			return glm::vec3(f4Diffuse);
	}

	if (Includesiblings != 0.0f)
	{
		auto sibling = this;
		while ((sibling = sibling->Next))
		{
			auto result = sibling->GetDiffuse(true);
			if (result)
				return result;
		}
	}

	if (Child)
		return Child->GetDiffuse(true);

	return std::nullopt;
}

// sets visibility level (alpha component) to specified value
void TSubModel::SetVisibilityLevel(float const Level, bool const Includechildren, bool const Includesiblings)
{

	fVisible = Level;
	if (true == Includesiblings)
	{
		auto sibling{this};
		while ((sibling = sibling->Next) != nullptr)
		{
			sibling->SetVisibilityLevel(Level, Includechildren, false); // no need for all siblings to duplicate the work
		}
	}
	if (true == Includechildren && Child != nullptr)
	{
		Child->SetVisibilityLevel(Level, Includechildren, true); // node's children include child's siblings and children
	}
}

// sets light level (alpha component of illumination color) to specified value
void TSubModel::SetLightLevel(glm::vec4 const &Level, bool const Includechildren, bool const Includesiblings)
{
	f4Diffuse = {Level.r, Level.g, Level.b, f4Diffuse.a};
	f4Emision.a = Level.a;
	if (true == Includesiblings)
	{
		auto sibling{this};
		while ((sibling = sibling->Next) != nullptr)
		{
			sibling->SetLightLevel(Level, Includechildren, false); // no need for all siblings to duplicate the work
		}
	}
	if (true == Includechildren && Child != nullptr)
	{
		Child->SetLightLevel(Level, Includechildren, true); // node's children include child's siblings and children
	}
}

// sets activation threshold of self-illumination to specitied value
void TSubModel::SetSelfIllum(float const Threshold, bool const Includechildren, bool const Includesiblings)
{

	fLight = Threshold;
	if (true == Includesiblings)
	{
		auto sibling{this};
		while ((sibling = sibling->Next) != nullptr)
		{
			sibling->SetSelfIllum(Threshold, Includechildren, false); // no need for all siblings to duplicate the work
		}
	}
	if (true == Includechildren && Child != nullptr)
	{
		Child->SetSelfIllum(Threshold, Includechildren, true); // node's children include child's siblings and children
	}
}

int TSubModel::SeekFaceNormal(std::vector<unsigned int> const &Masks, std::vector<int> const &Next, int const Vertex, unsigned int const Mask)
{ // szukanie punktu stycznego, zwraca numer wierzchołka, a nie trójkąta
	for (auto next{Next[Vertex]}; next >= 0; next = Next[next])
	{
		if (next / 3 != Vertex / 3 && (Masks[next / 3] & Mask) != 0)
		{
			return next;
		}
	}
	return -1; // nie znaleziono stycznego wierzchołka
}


inline void readColor(cParser &parser, glm::vec4 &color)
{
	int discard;
	parser.getTokens(4, false);
	parser >> discard >> color.r >> color.g >> color.b;
	color /= 255.0f;
};

inline void readMatrix(cParser &parser, float4x4 &matrix)
{ // Ra: wczytanie transforma
	parser.getTokens(16, false);
	for (int x = 0; x <= 3; ++x) // wiersze
		for (int y = 0; y <= 3; ++y) // kolumny
			parser >> matrix(x)[y];
};

// flags of the optional parameters of a light point in its submodel record of an e3d file, after its radius
static constexpr std::uint32_t E3D_LIGHT_SHADESELF{0x1};
static constexpr std::uint32_t E3D_LIGHT_NOSHADOWS{0x2};
static constexpr std::uint32_t E3D_LIGHT_SOFTFALLOFF{0x4};
static constexpr std::uint32_t E3D_LIGHT_LIGHTONLY{0x8};

// a light point whose cone takes the whole sphere (FalloffAngle 360) is a point light: it shines and is seen all around
static void point_light_cones(float &Falloff, float &Hotspot)
{
	if (Falloff <= -0.9999f)
	{
		Falloff = -1.f;
		Hotspot = -1.f;
	}
}

template <typename T> void UserdataParse(cParser &parser, gfx::vertex_userdata &vertex)
{
	static_assert(sizeof(T) == sizeof(float), "userdata is stored as raw 32-bit values");
	parser.getTokens(4);
	for (int i = 0; i < 4; ++i)
	{
		T value{};
		parser >> value;
		vertex.data[i] = std::bit_cast<float>(value);
	}
}

std::pair<int, int> TSubModel::Load(cParser &parser, bool dynamic)
{ // Ra: VBO tworzone na poziomie modelu, a nie submodeli
	auto token{parser.getToken<std::string>()};
	if (token != "type:")
	{
		std::string errormessage{"Bad model: expected submodel type definition not found while loading model \"" + parser.Name() + "\"" + "\ncurrent model data stream content: \""};
		auto count{10};
		while (true == parser.getTokens() && false == (token = parser.peek()).empty() && token != "parent:")
		{
			// skip data until next submodel, dump first few tokens in the error message
			if (--count > 0)
			{
				errormessage += token + " ";
			}
		}
		errormessage += "(...)\"";
		ErrorLog(errormessage);
		return {0, 0};
	}
	{
		auto const type{parser.getToken<std::string>()};
		if (type == "mesh")
			eType = GL_TRIANGLES; // submodel - trójkaty
		else if (type == "point")
			eType = GL_POINTS; // co to niby jest?
		else if (type == "freespotlight")
			eType = TP_FREESPOTLIGHT; // światełko
		else if (type == "text")
			eType = TP_TEXT; // wyświetlacz tekstowy (generator napisów)
		else if (type == "stars")
			eType = TP_STARS; // wiele punktów świetlnych
	}
	parser.ignoreToken();
	parser.getTokens(1, false); // nazwa submodelu bez zmieny na małe
	parser >> token;
	Name(token);
	if (dynamic)
	{
		// dla pojazdu, blokujemy załączone submodele, które mogą być nieobsługiwane
		if (token.size() >= 3 && token.find("_on") + 3 == token.length())
		{
			// jeśli nazwa kończy się na "_on" to domyślnie wyłączyć, żeby się nie nakładało z obiektem "_off"
			iVisible = 0;
		}
	}
	else
	{
		// dla pozostałych modeli blokujemy zapalone światła, które mogą być nieobsługiwane
		if (token.compare(0, 8, "Light_On") == 0)
		{
			// jeśli nazwa zaczyna się od "Light_On" to domyślnie wyłączyć, żeby się nie nakładało z obiektem "Light_Off"
			iVisible = 0;
		}
	}

	if (parser.expectToken("anim:")) // Ra: ta informacja by się przydała!
	{ // rodzaj animacji
		std::string type = parser.getToken<std::string>();
		if (type != "false")
		{
			iFlags |= 0x4000; // jak animacja, to trzeba przechowywać macierz zawsze
			b_aAnim = AnimTypeOf(type);
			b_Anim = b_aAnim;
		}
	}
	if (eType < TP_ROTATOR)
		readColor(parser, f4Ambient); // ignoruje token przed
	readColor(parser, f4Diffuse);
	if (eType < TP_ROTATOR)
	{
		readColor(parser, f4Specular);
		if (pName == "cien")
		{
			// crude workaround to kill specular on shadow geometry of legacy models
			f4Specular = glm::vec4{0.0f, 0.0f, 0.0f, 1.0f};
		}
	}
	parser.ignoreToken(); // zignorowanie nazwy "SelfIllum:"
	{
		std::string light = parser.getToken<std::string>();
		if (light == "true")
			fLight = 2.0; // zawsze świeci
		else if (light == "false")
			fLight = -1.0; // zawsze ciemy
		else
			fLight = static_cast<float>(data_number::read_from<double>(light, fLight, "SelfIllum", parser, logtype::model));
	}
	if (eType == TP_FREESPOTLIGHT)
	{
		if (!parser.expectToken("nearattenstart:"))
		{
			Error(std::format("Model light parse failure! (\"{}\", line {})", parser.Name(), parser.Line()));
		}
		std::string discard;
		discard.reserve(64);
		parser.getTokens(13, false);
		parser >> fNearAttenStart >> discard >> fNearAttenEnd >> discard >> bUseNearAtten >> discard >> iFarAttenDecay >> discard >> fFarDecayRadius >> discard >>
		    fCosFalloffAngle // kąt liczony dla średnicy, a nie promienia
		    >> discard >> fCosHotspotAngle; // kąt liczony dla średnicy, a nie promienia
		// opcjonalne parametry, każdy to nazwa i wartość, w dowolnej kolejności: natężenie światła w procentach (hotspotpower:),
		// promień kuli świecącej (radius:), cienie od własnego modelu (shadeself:), rzucanie cieni (castshadows:), spadek natężenia
		// jak przy soft falloff blendera (softfalloff:), samo oświetlenie bez punktu i poświaty (lightonly:). trzeba pobrać do kolejki 2 tokeny; jeśli to nie żaden z nich, zostają w
		// kolejce dla odczytu zasięgu widoczności, który przywraca autoclear
		while (true)
		{
			parser.getTokens(2);
			auto const key{parser.peek()};
			if (key == "hotspotpower:")
			{
				float power;
				parser >> discard >> power;
				if (power > 0.f)
				{
					fHotspotPower = power * 0.01f;
				}
				else
				{
					ErrorLog(std::format(R"(Bad model: non-positive hotspotpower {:f} of light "{}" in model "{}", ignored)", power, pName, parser.Name()), logtype::model);
				}
			}
			else if (key == "radius:")
			{
				float radius;
				parser >> discard >> radius;
				if (radius >= 0.f)
				{
					fLightRadius = radius;
				}
				else
				{
					ErrorLog(std::format(R"(Bad model: negative radius {:f} of light "{}" in model "{}", ignored)", radius, pName, parser.Name()), logtype::model);
				}
			}
			else if (key == "shadeself:")
			{
				parser >> discard >> bShadeSelf;
			}
			else if (key == "castshadows:")
			{
				parser >> discard >> bCastShadows;
			}
			else if (key == "softfalloff:")
			{
				parser >> discard >> bSoftFalloff;
			}
			else if (key == "lightonly:")
			{
				parser >> discard >> bLightOnly;
			}
			else
			{
				parser.autoclear(false);
				break;
			}
		}

		// convert conve parameters if specified in degrees
		if (fCosFalloffAngle > 1.0)
		{
			fCosFalloffAngle = std::cos(glm::radians(0.5f * fCosFalloffAngle));
		}
		if (fCosHotspotAngle > 1.0)
		{
			fCosHotspotAngle = std::cos(glm::radians(0.5f * fCosHotspotAngle));
		}
		point_light_cones(fCosFalloffAngle, fCosHotspotAngle);
		m_geometry.vertex_count = 1;
		iFlags |= 0x4030; // drawn both in solid (light point) and transparent (light glare) phases
	}
	else if (eType < TP_ROTATOR)
	{
		std::string discard;
		parser.getTokens(6, false);
		parser >> discard >> bWire >> discard >> fWireSize >> discard >> Opacity;
		// wymagane jest 0 dla szyb, 100 idzie w nieprzezroczyste
		if (Opacity > 1.f)
		{
			Opacity = std::min(1.f, Opacity * 0.01f);
		}
		if (Opacity < -1.f)
		{
			Opacity = std::max(-1.f, Opacity * 0.01f);
		}

		if (!parser.expectToken("map:"))
			Error(std::format("Model map parse failure! (\"{}\", line {})", parser.Name(), parser.Line()));
		std::string material = parser.getToken<std::string>();
		std::ranges::replace(material, '\\', '/');
		if (material == "none")
		{ // rysowanie podanym kolorem
			Name_Material("colored");
			FetchMaterial(m_materialname);
			iFlags |= 0x10; // rysowane w cyklu nieprzezroczystych
		}
		else if (material.find("replacableskin") != std::string::npos || material == "-1")
		{ // McZapkie-060702: zmienialne skory modelu
			m_material = -1;
			iFlags |= Opacity < 0.999 ? 1 : 0x10; // zmienna tekstura 1
		}
		else if (material == "-2")
		{
			m_material = -2;
			iFlags |= Opacity < 0.999 ? 2 : 0x10; // zmienna tekstura 2
		}
		else if (material == "-3")
		{
			m_material = -3;
			iFlags |= Opacity < 0.999 ? 4 : 0x10; // zmienna tekstura 3
		}
		else if (material == "-4")
		{
			m_material = -4;
			iFlags |= Opacity < 0.999 ? 8 : 0x10; // zmienna tekstura 4
		}
		else
		{
			Name_Material(material);
			FetchMaterial(material);
			// renderowanie w cyklu przezroczystych tylko jeśli:
			// 1. Opacity=0 (przejściowo <1, czy tam <100)
			iFlags |= Opacity < 0.999f ? 0x20 : 0x10; // 0x20-przezroczysta, 0x10-nieprzezroczysta
		}
	}
	else if (eType == TP_STARS)
	{
		FetchMaterial("stars");
		iFlags |= 0x10;
	}
	else
	{
		iFlags |= 0x10;
	}

	// visibility range
	std::string discard;
	parser.getTokens(5, false);
	parser.autoclear(true);
	parser >> discard >> fSquareMaxDist >> discard >> fSquareMinDist >> discard;

	if (fSquareMaxDist <= 0.0)
	{
		// 15km to więcej, niż się obecnie wyświetla
		fSquareMaxDist = 15000.0;
	}
	fSquareMaxDist *= fSquareMaxDist;
	fSquareMinDist *= fSquareMinDist;

	// transformation matrix
	fMatrix = new float4x4();
	readMatrix(parser, *fMatrix); // wczytanie transform
	if (Parent != nullptr)
		transformscalestack = Parent->transformscalestack;
	if (!fMatrix->IdentityIs())
	{
		iFlags |= 0x8000; // transform niejedynkowy - trzeba go przechować
		// check the scaling
		auto const matrix = glm::make_mat4(fMatrix->readArray());
		glm::vec3 const scale{glm::length(glm::vec3(glm::column(matrix, 0))), glm::length(glm::vec3(glm::column(matrix, 1))), glm::length(glm::vec3(glm::column(matrix, 2)))};
		if (std::abs(scale.x - 1.0f) > 0.01 || std::abs(scale.y - 1.0f) > 0.01 || std::abs(scale.z - 1.0f) > 0.01)
		{
			ErrorLog("Bad model: transformation matrix for sub-model \"" + pName + "\" imposes geometry scaling (factors: " + to_string(scale) + ")", logtype::model);
			m_normalizenormals = std::abs(scale.x - scale.y) < 0.01f && std::abs(scale.y - scale.z) < 0.01f ? rescale : normalize;
		}
		transformscalestack *= (scale.x + scale.y + scale.z) / 3.0f;
	}
	if (eType < TP_ROTATOR)
	{ // wczytywanie wierzchołków
		token = parser.getToken<std::string>();
		bool has_userdata = false;
		if (token == "userdata:")
		{
			has_userdata = parser.getToken<bool>();

			token = parser.getToken<std::string>();
		}
		if (token == "numindices:") // optional block, potentially preceding vertex list
		{
			m_geometry.index_count = parser.getToken<int>(false);
			Indices.resize(m_geometry.index_count);
			for (auto idx = 0; idx < m_geometry.index_count; ++idx)
			{
				Indices[idx] = parser.getToken<unsigned int>(false);
			}
			token = parser.getToken<std::string>();
		}
		if (token == "numverts:" || token == "numverts")
		{ // normalna lista wierzchołków
			m_geometry.vertex_count = parser.getToken<int>(false);
			if (m_geometry.index_count <= 0 && m_geometry.vertex_count % 3 != 0)
			{
				m_geometry.vertex_count = 0;
				Error("Bad model: incomplete triangle encountered in submodel \"" + pName + "\"");
				return {0, 0};
			}
			if (m_geometry.vertex_count)
			{
				Vertices.resize(m_geometry.vertex_count);
				if (m_geometry.index_count)
				{
					// indexed geometry chunks are expected to come with pre-generated normals and tangents, to avoid hassle required to generate them manually
					auto vertices{std::begin(Vertices)};
					for (auto idx = 0; idx < m_geometry.vertex_count; ++idx)
					{
						auto vertex{vertices + idx};
						parser.getTokens(3 + 3 + 2 + 4, false);
						parser >> vertex->position.x >> vertex->position.y >> vertex->position.z >> vertex->normal.x >> vertex->normal.y >> vertex->normal.z >> vertex->texture.s >>
						    vertex->texture.t >> vertex->tangent.x >> vertex->tangent.y >> vertex->tangent.z >> vertex->tangent.w;
					}
				}
				else
				{
					// legacy geometry, more or less incomplete
					// to stay on the safe side we'll potentially need to convert indexed geometry to raw triangle form, cal
					auto vertices{std::begin(Vertices)};
					int facecount = m_geometry.vertex_count / 3;
					std::vector<unsigned int> sg;
					sg.resize(facecount); // maski przynależności trójkątów do powierzchni
					std::vector<int> wsp;
					wsp.resize(m_geometry.vertex_count); // z którego wierzchołka kopiować wektor normalny
					int maska = 0;
					int vertexidx = 0; // used to keep track of vertex indices in source file
					for (auto idx = 0; idx < m_geometry.vertex_count; ++idx)
					{
						++vertexidx;
						// Ra: z konwersją na układ scenerii - będzie wydajniejsze wyświetlanie
						wsp[idx] = -1; // wektory normalne nie są policzone dla tego wierzchołka
						if (idx % 3 == 0)
						{
							// jeśli będzie maska -1, to dalej będą wierzchołki z wektorami normalnymi, podanymi jawnie
							maska = parser.getToken<int>(false); // maska powierzchni trójkąta
							// dla maski -1 będzie 0, czyli nie ma wspólnych wektorów normalnych
							sg[idx / 3] = maska == -1 ? 0 : maska;
						}
						auto vertex{vertices + idx};
						parser.getTokens(3, false);
						parser >> vertex->position.x >> vertex->position.y >> vertex->position.z;
						if (maska == -1)
						{ // jeśli wektory normalne podane jawnie
							parser.getTokens(3, false);
							parser >> vertex->normal.x >> vertex->normal.y >> vertex->normal.z;
							if (glm::length2(vertex->normal) > 0.0f)
							{
								vertex->normal = glm::normalize(vertex->normal);
							}
							else
							{
								WriteLog(std::format("Bad model: zero length normal vector specified in submodel \"{}\", vertex {}", pName, idx), logtype::model);
							}
							wsp[idx] = idx; // wektory normalne "są już policzone"
						}
						parser.getTokens(2, false);
						parser >> vertex->texture.s >> vertex->texture.t;

						if (idx % 3 == 2)
						{
							// jeżeli wczytano 3 punkty
							if (true == degenerate(vertex->position, (vertex - 1)->position, (vertex - 2)->position))
							{
								// jeżeli punkty się nakładają na siebie
								--facecount; // o jeden trójkąt mniej
								m_geometry.vertex_count -= 3; // czyli o 3 wierzchołki
								idx -= 3; // wczytanie kolejnego w to miejsce
								WriteLog(std::format("Bad model: degenerated triangle ignored in: \"{}\", vertices {}-{}", pName, vertexidx - 2, vertexidx), logtype::model);
							}
							// jeśli pierwszy trójkąt będzie zdegenerowany, to zostanie usunięty i nie ma co sprawdzać
							// length2 is better than length for comparing because it does not require sqrt function
							if (idx > 0 && (glm::length2(vertex->position - (vertex - 1)->position) > sq(1000.0) || glm::length2((vertex - 1)->position - (vertex - 2)->position) > sq(1000.0) ||
							                glm::length2((vertex - 2)->position - vertex->position) > sq(1000.0)))
							{
								// jeżeli są dalej niż 2km od siebie //Ra 15-01:
								// obiekt wstawiany nie powinien być większy niż 300m (trójkąty terenu w E3D mogą mieć 1.5km)
								--facecount; // o jeden trójkąt mniej
								m_geometry.vertex_count -= 3; // czyli o 3 wierzchołki
								idx -= 3; // wczytanie kolejnego w to miejsce
								WriteLog("Bad model: too large triangle ignored in: \"" + pName + "\"", logtype::model);
							}
						}
					}

					std::vector<glm::vec3> facenormals;
					facenormals.reserve(facecount);
					for (int i = 0; i < facecount; ++i)
					{
						// pętla po trójkątach - będzie szybciej, jak wstępnie przeliczymy normalne trójkątów
						auto const vertex{vertices + i * 3};
						auto facenormal = glm::cross(vertex->position - (vertex + 1)->position, vertex->position - (vertex + 2)->position);
						facenormals.emplace_back(glm::length2(facenormal) > 0.0f ? glm::normalize(facenormal) : glm::vec3());
					}
					auto const nextvertices{gfx::vertices_at_same_place(Vertices, m_geometry.vertex_count)};
					glm::vec3 vertexnormal; // roboczy wektor normalny
					for (int targetidx = 0; targetidx < m_geometry.vertex_count; ++targetidx)
					{
						// pętla po wierzchołkach trójkątów
						auto vertex{vertices + targetidx};
						if (wsp[targetidx] >= 0)
						{
							// jeśli już był liczony wektor normalny z użyciem tego wierzchołka to wystarczy skopiować policzony wcześniej
							vertex->normal = (vertices + wsp[targetidx])->normal;
						}
						else
						{
							// inaczej musimy dopiero policzyć
							auto const faceidx = targetidx / 3; // numer trójkąta
							vertexnormal = glm::vec3(); // liczenie zaczynamy od zera
							auto adjacenvertextidx = targetidx; // zaczynamy dodawanie wektorów normalnych od własnego
							while (adjacenvertextidx >= 0)
							{
								// sumowanie z wektorem normalnym sąsiada (włącznie ze sobą)
								if (glm::dot(vertexnormal, facenormals[adjacenvertextidx / 3]) > -0.99f)
								{
									wsp[adjacenvertextidx] = targetidx; // informacja, że w tym wierzchołku jest już policzony wektor normalny
									vertexnormal += facenormals[adjacenvertextidx / 3];
								}
								// i szukanie od kolejnego trójkąta
								adjacenvertextidx = SeekFaceNormal(sg, nextvertices, adjacenvertextidx, sg[faceidx]);
							}
							// Ra 15-01: należało by jeszcze uwzględnić skalowanie wprowadzane przez transformy, aby normalne po przeskalowaniu były jednostkowe
							if (glm::length2(vertexnormal) == 0.0f)
							{
								WriteLog("Bad model: zero length normal vector generated for sub-model \"" + pName + "\"", logtype::model);
							}
							vertex->normal = glm::length2(vertexnormal) > 0.0f ? glm::normalize(vertexnormal) : facenormals[targetidx / 3]; // przepisanie do wierzchołka trójkąta
						}
					}
					Vertices.resize(m_geometry.vertex_count); // in case we had some degenerate triangles along the way
					gfx::calculate_indices(Indices, Vertices, Userdata, transformscalestack);
					gfx::calculate_tangents(Vertices, Indices, GL_TRIANGLES);
					// update values potentially changed by indexing
					m_geometry.index_count = static_cast<int>(Indices.size());
					m_geometry.vertex_count = static_cast<int>(Vertices.size());
				}
				if (has_userdata)
				{
					Userdata.resize(m_geometry.vertex_count);
					auto userdata{std::begin(Userdata)};
					for (auto idx = 0; idx < m_geometry.vertex_count; ++idx)
					{
						auto vertex{userdata + idx};
						UserdataParse<float>(parser, *vertex);
					}
				}
			}
			else // gdy brak wierzchołków
			{
				eType = TP_ROTATOR; // submodel pomocniczy, ma tylko macierz przekształcenia
				// dla formalności
				m_geometry.vertex_offset = 0;
				m_geometry.vertex_count = 0;
			}
		} // obsługa submodelu z własną listą wierzchołków
	}
	else if (eType == TP_STARS)
	{ // punkty świecące dookólnie - składnia jak
	  // dla smt_Mesh
		std::string skipped;
		parser.getTokens(2, false);
		parser >> skipped >> m_geometry.vertex_count;
		Vertices.resize(m_geometry.vertex_count);
		unsigned int color;
		auto vertices{std::begin(Vertices)};
		for (int idx = 0; idx < m_geometry.vertex_count; ++idx)
		{
			if (idx % 3 == 0)
			{
				parser.ignoreToken(); // maska powierzchni trójkąta
			}
			auto vertex{vertices + idx};
			parser.getTokens(5, false);
			parser >> vertex->position.x >> vertex->position.y >> vertex->position.z >> color // zakodowany kolor
			    >> skipped;
			vertex->normal = {(color & 0xff) / 255.0f, // R
			                  (color >> 8 & 0xff) / 255.0f, // G
			                  (color >> 16 & 0xff) / 255.0f}; // B
		}
	}
	else if (eType == TP_FREESPOTLIGHT)
	{
		// single light points only have single data point, duh
		Vertices.emplace_back();
		m_geometry.vertex_count = 1;
	}
	// Visible=true; //się potem wyłączy w razie potrzeby
	// iFlags|=0x0200; //wczytano z pliku tekstowego (jest właścicielem tablic)
	if (m_geometry.vertex_count < 1)
		iFlags &= ~0x3F; // cykl renderowania uzależniony od potomnych

	return {m_geometry.index_count, m_geometry.vertex_count}; // do określenia wielkości VBO
};


void TSubModel::InitialRotate(bool doit)
{ // konwersja układu współrzędnych na zgodny ze scenerią
	if (iFlags & 0xC000) // jeśli jest animacja albo niejednostkowy transform
	{ // niejednostkowy transform jest mnożony i wystarczy zabawy
		if (doit)
		{
			// obrót lewostronny
			if (!fMatrix)
			{
				// macierzy może nie być w dodanym "bananie"
				fMatrix = new float4x4(); // tworzy macierz o przypadkowej zawartości
				fMatrix->Identity(); // a zaczynamy obracanie od jednostkowej
			}
			iFlags |= 0x8000; // po obróceniu będzie raczej niejedynkowy matrix
			fMatrix->InitialRotate(); // zmiana znaku X oraz zamiana Y i Z
			if (fMatrix->IdentityIs())
				iFlags &= ~0x8000; // jednak jednostkowa po obróceniu
		}
		if (Child)
		{
			// potomnych nie obracamy już, tylko ewentualnie optymalizujemy
			Child->InitialRotate(false);
		}
		else if ((Global.iConvertModels & 2) // optymalizacja jest opcjonalna
		         && (iFlags & 0xC000) == 0x8000 // o ile nie ma animacji
		         && false == is_emitter()) // don't optimize smoke emitter attachment points
		{ // jak nie ma potomnych, można wymnożyć przez transform i wyjedynkować go
			float4x4 *mat = GetMatrix(); // transform submodelu
			if (false == Vertices.empty())
			{
				for (auto &vertex : Vertices)
				{
					vertex.position = *mat * vertex.position;
				}
				// zerujemy przesunięcie przed obracaniem normalnych
				(*mat)(3)[2] = 0.0;
				(*mat)(3)[1] = (*mat)(3)[2];
				(*mat)(3)[0] = (*mat)(3)[1];
				if (eType != TP_STARS)
				{
					// gwiazdki mają kolory zamiast normalnych, to ich wtedy nie ruszamy
					for (auto &vertex : Vertices)
					{
						vertex.normal = *mat * vertex.normal;
						vertex.tangent.xyz = *mat * vertex.tangent.xyz;
					}
				}
			}
			mat->Identity(); // jedynkowanie transformu po przeliczeniu wierzchołków
			iFlags &= ~0x8000; // transform jedynkowy
		}
	}
	else // jak jest jednostkowy i nie ma animacji
		if (doit)
		{ // jeśli jest jednostkowy transform, to przeliczamy
		  // wierzchołki, a mnożenie podajemy dalej
			for (auto &vertex : Vertices)
			{
				glm::mat4 vertexTransform{{-1.f, 0.f, 0.f, 0.f}, {0.f, 0.f, 1.f, 0.f}, {0.f, 1.f, 0.f, 0.f}, {0.f, 0.f, 0.f, 1.f}};
				vertex.position = vertexTransform * glm::vec4(vertex.position, 1.f);
				// wektory normalne również trzeba przekształcić, bo się źle oświetlają
				if (eType != TP_STARS)
				{
					glm::mat3 normalTransform{{-1.f, 0.f, 0.f}, {0.f, 0.f, 1.f}, {0.f, 1.f, 0.f}};
					// gwiazdki mają kolory zamiast normalnych, to // ich wtedy nie ruszamy
					vertex.normal = normalTransform * vertex.normal;
					vertex.tangent.xyz = normalTransform * vertex.tangent.xyz;
				}
			}
			if (Child)
				Child->InitialRotate(doit); // potomne ewentualnie obrócimy
		}
	if (Next)
		Next->InitialRotate(doit);
};

// text display (TP_TEXT): returns sub-models of the characters to draw for provided text, in drawing order.
// a character is matched with the first character of a child sub-model name. both the text and the names can be
// encoded either in utf-8 or in windows-1250, so the legacy (ansi) scenery and model files work along the utf-8 ones
std::vector<TSubModel *> const &TSubModel::text_letters(std::string const &Text)
{
	// the sequence is prepared once for each text the display shows. the texts of the model instances don't change,
	// so drawing a display afterwards costs a single lookup, however many instances and passes take turns
	if (auto const prepared{m_textlayouts.find(Text)}; prepared != m_textlayouts.end())
	{
		return prepared->second;
	}

	std::u32string characters;
	if (false == m_lettersready)
	{
		for (auto *letter = Child; letter != nullptr; letter = letter->Next)
		{
			if (letter->pName.empty())
			{
				continue;
			}
			if (false == utf8_to_utf32(letter->pName, characters))
			{
				win1250_to_utf32(letter->pName, characters);
			}
			if (characters.front() != 0)
			{
				m_letters[characters.front()] = letter;
			}
		}
		m_lettersready = true;
	}

	// the text is taken for utf-8 if it's valid as such, and for windows-1250 otherwise. a short ansi text can pass
	// for utf-8 by accident (two upper case accented letters in a row are enough for this to happen),
	// so if both readings are possible the one which finds more of its characters in the model wins
	auto const known = [this](std::u32string const &Characters) {
		return std::ranges::count_if(Characters, [this](char32_t const Character) { return m_letters.contains(Character); });
	};
	std::u32string ansi;
	win1250_to_utf32(Text, ansi);
	if (false == utf8_to_utf32(Text, characters) || known(ansi) > known(characters))
	{
		characters = ansi;
	}

	auto &textletters{m_textlayouts[Text]};
	// NOTE: the first character of the text isn't displayed. the displays always worked this way, and the existing
	// content relies on it
	for (std::size_t idx = 1; idx < characters.size(); ++idx)
	{
		auto const lookup{m_letters.find(characters[idx])};
		if (lookup != m_letters.end())
		{
			textletters.emplace_back(lookup->second);
		}
	}
	return textletters;
}

void TSubModel::ChildAdd(TSubModel *SubModel)
{ // dodanie submodelu potemnego (uzależnionego)
  // Ra: zmiana kolejności, żeby kolejne móc renderować po aktualnym (było
  // przed)
	if (SubModel)
		SubModel->NextAdd(Child); // Ra: zmiana kolejności renderowania
	Child = SubModel;
};

void TSubModel::NextAdd(TSubModel *SubModel)
{ // dodanie submodelu kolejnego (wspólny przodek)
	if (Next)
		Next->NextAdd(SubModel);
	else
		Next = SubModel;
};

int TSubModel::count_siblings()
{

	auto siblingcount{0};
	auto *sibling{Next};
	while (sibling != nullptr)
	{
		++siblingcount;
		sibling = sibling->Next;
	}
	return siblingcount;
}

int TSubModel::count_children()
{

	return Child == nullptr ? 0 : 1 + Child->count_siblings();
}

// locates submodel mapped with replacable -4
std::tuple<TSubModel *, bool> TSubModel::find_replacable4()
{

	if (m_material == -4)
	{
		return std::make_tuple(this, fLight != -1.0);
	}

	if (Next != nullptr)
	{
		auto lookup{Next->find_replacable4()};
		if (std::get<TSubModel *>(lookup) != nullptr)
		{
			return lookup;
		}
	}

	if (Child != nullptr)
	{
		auto lookup{Child->find_replacable4()};
		if (std::get<TSubModel *>(lookup) != nullptr)
		{
			return lookup;
		}
	}

	return std::make_tuple(nullptr, false);
}

// locates particle emitter submodels and adds them to provided list
void TSubModel::find_smoke_sources(nameoffset_sequence &Sourcelist) const
{

	if (is_emitter())
	{
		Sourcelist.emplace_back(pName, offset());
	}

	if (Next != nullptr)
	{
		Next->find_smoke_sources(Sourcelist);
	}

	if (Child != nullptr)
	{
		Child->find_smoke_sources(Sourcelist);
	}
}

TAnimType AnimTypeOf(std::string_view const Type)
{
	using enum TAnimType;
	if (Type == "seconds_jump")
		return at_SecondsJump; // sekundy z przeskokiem
	if (Type == "minutes_jump")
		return at_MinutesJump; // minuty z przeskokiem
	if (Type == "hours_jump")
		return at_HoursJump; // godziny z przeskokiem
	if (Type == "hours24_jump")
		return at_Hours24Jump; // godziny z przeskokiem
	if (Type == "seconds")
		return at_Seconds; // minuty płynnie
	if (Type == "minutes")
		return at_Minutes; // minuty płynnie
	if (Type == "hours")
		return at_Hours; // godziny płynnie
	if (Type == "hours24")
		return at_Hours24; // godziny płynnie
	if (Type == "billboard")
		return at_Billboard; // obrót w pionie do kamery
	if (Type == "wind")
		return at_Wind; // ruch pod wpływem wiatru
	if (Type == "sky")
		return at_Sky; // aniamacja nieba
	if (Type == "digital")
		return at_Digital; // licznik mechaniczny
	if (Type == "digiclk")
		return at_DigiClk; // zegar cyfrowy
	return at_Undefined; // nieznana forma animacji
}

uint32_t TSubModel::FlagsCheck()
{ // analiza koniecznych zmian pomiędzy submodelami
  // samo pomijanie glBindTexture() nie poprawi wydajności
  // ale można sprawdzić, czy można w ogóle pominąć kod do tekstur (sprawdzanie
  // replaceskin)
	m_rotation_init_done = true;

	uint32_t i = 0;
	if (Child)
	{ // Child jest renderowany po danym submodelu
		if (Child->m_material && Child->m_material != m_material) // o ile ma teksturę i jest ona inna niż rodzica
			Child->iFlags |= 0x80; // to trzeba sprawdzać, jak z teksturami jest
		i = Child->FlagsCheck();
		iFlags |= 0x00FF0000 & (i << 16 | i | i >> 8); // potomny, rodzeństwo i dzieci
		if (eType == TP_TEXT)
		{ // wyłączenie renderowania Next dla znaków
		  // wyświetlacza tekstowego
			TSubModel *p = Child;
			while (p)
			{
				p->iFlags &= 0xC0FFFFFF;
				p = p->Next;
			}
		}
	}
	if (Next)
	{ // Next jest renderowany po danym submodelu (kolejność odwrócona
	  // po wczytaniu T3D)
		if (m_material // o ile dany ma teksturę
		    && (m_material != Next->m_material || i & 0x00800000)) // a ma inną albo dzieci zmieniają
			iFlags |= 0x80; // to dany submodel musi sobie ją ustawiać
		i = Next->FlagsCheck();
		iFlags |= 0xFF000000 & (i << 24 | i << 8 | i); // następny, kolejne i ich dzieci
		                                                     // tekstury nie ustawiamy tylko wtedy, gdy jest taka sama jak Next i jego
		                                                     // dzieci nie zmieniają
	}
	return iFlags;
};

void TSubModel::SetRotate(float3 vNewRotateAxis, float fNewAngle)
{ // obrócenie submodelu wg podanej
  // osi (np. wskazówki w kabinie)
	v_RotateAxis = vNewRotateAxis;
	f_Angle = fNewAngle;
	if (fNewAngle != 0.0)
	{
		b_Anim = TAnimType::at_Rotate;
		b_aAnim = TAnimType::at_Rotate;
	}
	iAnimOwner = iInstance; // zapamiętanie czyja jest animacja
}

void TSubModel::SetRotateXYZ(float3 vNewAngles)
{ // obrócenie submodelu o
  // podane kąty wokół osi
  // lokalnego układu
	v_Angles = vNewAngles;
	b_Anim = TAnimType::at_RotateXYZ;
	b_aAnim = TAnimType::at_RotateXYZ;
	iAnimOwner = iInstance; // zapamiętanie czyja jest animacja
}

void TSubModel::SetRotateXYZ(glm::vec3 vNewAngles)
{ // obrócenie submodelu o
  // podane kąty wokół osi
  // lokalnego układu
	v_Angles.x = vNewAngles.x;
	v_Angles.y = vNewAngles.y;
	v_Angles.z = vNewAngles.z;
	b_Anim = TAnimType::at_RotateXYZ;
	b_aAnim = TAnimType::at_RotateXYZ;
	iAnimOwner = iInstance; // zapamiętanie czyja jest animacja
}

void TSubModel::SetTranslate(float3 vNewTransVector)
{ // przesunięcie submodelu (np. w kabinie)
	v_TransVector = vNewTransVector;
	b_Anim = TAnimType::at_Translate;
	b_aAnim = TAnimType::at_Translate;
	iAnimOwner = iInstance; // zapamiętanie czyja jest animacja
}

void TSubModel::SetTranslate(glm::vec3 vNewTransVector)
{ // przesunięcie submodelu (np. w kabinie)
	v_TransVector.x = vNewTransVector.x;
	v_TransVector.y = vNewTransVector.y;
	v_TransVector.z = vNewTransVector.z;
	b_Anim = TAnimType::at_Translate;
	b_aAnim = TAnimType::at_Translate;
	iAnimOwner = iInstance; // zapamiętanie czyja jest animacja
}

struct ToLower
{
	char operator()(char input) const
	{
		return static_cast<char>(tolower(input));
	}
};

namespace
{
// the names the same letter for letter, in any case as ::tolower() takes it when Anycase: what comparing the names put in lowercase
// gave, without a copy of each name for each submodel of the model looked through
bool sameName(std::string_view const Name, std::string_view const Search, bool const Anycase)
{
	if (Name.size() != Search.size())
		return false;
	if (false == Anycase)
		return Name == Search;
	return std::ranges::equal(Name, Search, [](char const Left, char const Right) { return static_cast<char>(::tolower(Left)) == static_cast<char>(::tolower(Right)); });
}
} // namespace

TSubModel *TSubModel::GetFromName(std::string const &search, bool i)
{
	TSubModel *result;
	if (pName.size() && search.size() && sameName(pName, search, i))
		return this;
	if (Next)
	{
		result = Next->GetFromName(search);
		if (result)
			return result;
	}
	if (Child)
	{
		result = Child->GetFromName(search);
		if (result)
			return result;
	}
	return nullptr;
};

void TSubModel::RaAnimation(TAnimType a)
{
	glm::mat4 m = OpenGLMatrices.data(GL_MODELVIEW);
	RaAnimation(m, a);
	glLoadMatrixf(glm::value_ptr(m));
}

void TSubModel::RaAnimation(glm::mat4 &m, TAnimType a)
{ // wykonanie animacji niezależnie od renderowania
	using enum TAnimType;
	switch (a)
	{ // korekcja położenia, jeśli submodel jest animowany
	case at_Translate: // Ra: było "true"
		if (iAnimOwner != iInstance)
			break; // cudza animacja
		m = glm::translate(m, glm::vec3(v_TransVector.x, v_TransVector.y, v_TransVector.z));
		break;
	case at_Rotate: // Ra: było "true"
		if (iAnimOwner != iInstance)
			break; // cudza animacja
		m = glm::rotate(m, glm::radians(f_Angle), glm::vec3(v_RotateAxis.x, v_RotateAxis.y, v_RotateAxis.z));
		break;
	case at_RotateXYZ:
		if (iAnimOwner != iInstance)
			break; // cudza animacja
		m = glm::translate(m, glm::vec3(v_TransVector.x, v_TransVector.y, v_TransVector.z));
		m = glm::rotate(m, glm::radians(v_Angles.x), glm::vec3(1.0f, 0.0f, 0.0f));
		m = glm::rotate(m, glm::radians(v_Angles.y), glm::vec3(0.0f, 1.0f, 0.0f));
		m = glm::rotate(m, glm::radians(v_Angles.z), glm::vec3(0.0f, 0.0f, 1.0f));
		break;
	case at_SecondsJump: // sekundy z przeskokiem
		m = glm::rotate(m, glm::radians(simulation::Time.data().wSecond * 6.0f), glm::vec3(0.0f, 1.0f, 0.0f));
		break;
	case at_MinutesJump: // minuty z przeskokiem
		m = glm::rotate(m, glm::radians(simulation::Time.data().wMinute * 6.0f), glm::vec3(0.0f, 1.0f, 0.0f));
		break;
	case at_HoursJump: // godziny skokowo 12h/360°
		m = glm::rotate(m, glm::radians(simulation::Time.data().wHour * 30.0f * 0.5f), glm::vec3(0.0f, 1.0f, 0.0f));
		break;
	case at_Hours24Jump: // godziny skokowo 24h/360°
		m = glm::rotate(m, glm::radians(simulation::Time.data().wHour * 15.0f * 0.25f), glm::vec3(0.0f, 1.0f, 0.0f));
		break;
	case at_Seconds: // sekundy płynnie
		m = glm::rotate(m, glm::radians((float)simulation::Time.second() * 6.0f), glm::vec3(0.0f, 1.0f, 0.0f));
		break;
	case at_Minutes: // minuty płynnie
		m = glm::rotate(m, glm::radians(simulation::Time.data().wMinute * 6.0f + (float)simulation::Time.second() * 0.1f), glm::vec3(0.0f, 1.0f, 0.0f));
		break;
	case at_Hours: // godziny płynnie 12h/360°
		m = glm::rotate(m, glm::radians(2.0f * (float)Global.fTimeAngleDeg), glm::vec3(0.0f, 1.0f, 0.0f));
		break;
	case at_Hours24: // godziny płynnie 24h/360°
		m = glm::rotate(m, glm::radians((float)Global.fTimeAngleDeg), glm::vec3(0.0f, 1.0f, 0.0f));
		break;
	case at_Billboard: // obrót w pionie do kamery
	{
		glm::mat4 mat = glm::make_mat4(OpenGLMatrices.data_array(GL_MODELVIEW));
		auto gdzie = float3(mat[3][0], mat[3][1], mat[3][2]); // początek układu współrzędnych submodelu względem kamery
		m = glm::mat4(1.0f);
		m = glm::translate(m, glm::vec3(gdzie.x, gdzie.y, gdzie.z)); // początek układu zostaje bez zmian
		m = glm::rotate(m, (float)atan2(gdzie.x, gdzie.z), glm::vec3(0.0f, 1.0f, 0.0f)); // jedynie obracamy w pionie o kąt
	}
	break;
	case at_Wind: // ruch pod wpływem wiatru (wiatr będziemy liczyć potem...)
		m = glm::rotate(m, glm::radians(1.5f * (float)sin(std::numbers::pi * simulation::Time.second() / 6.0)), glm::vec3(0.0f, 1.0f, 0.0f));
		break;
	case at_Sky: // animacja nieba
		m = glm::rotate(m, glm::radians((float)Global.fLatitudeDeg), glm::vec3(0.0f, 1.0f, 0.0f)); // ustawienie osi OY na północ
		m = glm::rotate(m, glm::radians((float)-fmod(Global.fTimeAngleDeg, 360.0)), glm::vec3(0.0f, 1.0f, 0.0f));
		break;
	case at_Clip:
		if (iAnimOwner != iInstance)
			break; // cudza animacja
		m *= m_clipanimation;
		break;
	case at_DigiClk: // animacja zegara cyfrowego
	{ // ustawienie animacji w submodelach potomnych
		TSubModel *sm = ChildGet();
		do
		{ // pętla po submodelach potomnych i obracanie ich o kąt zależy od czasu
			// musi mieć niepustą nazwę
			if (sm->pName.size() && sm->pName[0] >= '0' && sm->pName[0] <= '5')
			{
				// zegarek ma 6 cyfr maksymalnie
				sm->SetRotate(float3(0, 1, 0), -Global.fClockAngleDeg[sm->pName[0] - '0']);
			}
			sm = sm->NextGet();
		} while (sm);
	}
	break;
	default:
		break;
	}
	if (mAnimMatrix) // można by to dać np. do at_Translate
	{
		m *= glm::make_mat4(mAnimMatrix->readArray());
		mAnimMatrix.reset(); // jak animator będzie potrzebował, to ustawi ponownie
	}
};

void TSubModel::SetClipTransform(glm::mat4 const &Local)
{
	// the walk applies the matrix of the submodel and then the animation: the clip replaces both
	glm::mat4 const own{fMatrix ? glm::make_mat4(fMatrix->readArray()) : glm::mat4{1.f}};
	m_clipanimation = glm::inverse(own) * Local;
	b_aAnim = TAnimType::at_Clip;
	iAnimOwner = iInstance;
}

glm::mat4 TSubModel::posed_transform()
{
	glm::mat4 result{1.f};
	for (auto *submodel = this; submodel != nullptr; submodel = submodel->Parent)
	{
		if ((submodel->iFlags & 0xC000) == 0)
		{
			continue;
		}
		glm::mat4 local{1.f};
		if (submodel->fMatrix)
		{
			local = glm::make_mat4(submodel->fMatrix->readArray());
		}
		// a billboard turns by the modelview of the draw, which there's none of here
		if ((submodel->b_aAnim != TAnimType::at_None) && (submodel->b_aAnim != TAnimType::at_Billboard))
		{
			// RaAnimation() lets go of the matrix of a quaternion animation once applied: kept for the draw which follows
			auto const animmatrix{submodel->mAnimMatrix};
			submodel->RaAnimation(local, submodel->b_aAnim);
			submodel->mAnimMatrix = animmatrix;
		}
		result = local * result;
	}
	return result;
}

//---------------------------------------------------------------------------

void TSubModel::serialize_geometry(std::ostream &Output, bool const Packed, bool const Indexed, bool const UserData) const
{

	if (Child)
	{
		Child->serialize_geometry(Output, Packed, Indexed, UserData);
	}
	if (m_geometry.handle != null_handle)
	{
		if (Packed)
		{
			auto vertices = GfxRenderer->Vertices(m_geometry.handle);
			auto userdatas = GfxRenderer->UserData(m_geometry.handle);
			bool has_userdata = !userdatas.empty();
			for (int i = 0; i < vertices.size(); ++i)
			{
				vertices[i].serialize_packed(Output, Indexed);
				if (UserData)
				{
					if (has_userdata)
						userdatas[i].serialize_packed(Output);
					else
						gfx::vertex_userdata{}.serialize_packed(Output);
				}
			}
		}
		else
		{
			auto vertices = GfxRenderer->Vertices(m_geometry.handle);
			auto userdatas = GfxRenderer->UserData(m_geometry.handle);
			bool has_userdata = !userdatas.empty();
			for (int i = 0; i < vertices.size(); ++i)
			{
				vertices[i].serialize(Output, Indexed);
				if (UserData)
				{
					if (has_userdata)
						userdatas[i].serialize(Output);
					else
						gfx::vertex_userdata{}.serialize(Output);
				}
			}
		}
	}
	if (Next)
	{
		Next->serialize_geometry(Output, Packed, Indexed, UserData);
	}
};

// the bytes the index of a mesh of so many indices takes
static int indexBytes(std::size_t const Count)
{
	if (Count >= 1 << 16)
		return 4;
	return Count >= 1 << 8 ? 2 : 1;
}

int TSubModel::index_size() const
{

	int size{1};
	if (Child)
	{
		size = std::max(size, Child->index_size());
	}
	if (size < 4 && m_geometry.handle != null_handle)
	{
		size = std::max(size, indexBytes(GfxRenderer->Indices(m_geometry.handle).size()));
	}
	if (size < 4 && Next)
	{
		size = std::max(size, Next->index_size());
	}
	return size;
}

void TSubModel::serialize_indices(std::ostream &Output, int const Size) const
{

	if (Child)
	{
		Child->serialize_indices(Output, Size);
	}
	if (m_geometry.handle != null_handle)
	{
		switch (Size)
		{
		case 1:
		{
			for (auto const &index : GfxRenderer->Indices(m_geometry.handle))
			{
				sn_utils::s_uint8(Output, index);
			}
			break;
		}
		case 2:
		{
			for (auto const &index : GfxRenderer->Indices(m_geometry.handle))
			{
				sn_utils::ls_uint16(Output, index);
			}
			break;
		}
		case 4:
		{
			for (auto const &index : GfxRenderer->Indices(m_geometry.handle))
			{
				sn_utils::ls_uint32(Output, index);
			}
			break;
		}
		default:
		{
			break;
		}
		}
	}
	if (Next)
	{
		Next->serialize_indices(Output, Size);
	}
};

void TSubModel::make_levels(gfx::geometrybank_handle const &Bank)
{
	if ((Global.gfx_models_simplify <= 0.f) || (eType != GL_TRIANGLES) || (m_skin != nullptr) || (m_geometry.handle == null_handle) || (false == GfxRenderer->UserData(m_geometry.handle).empty()))
		return;
	// the errors are in metres, the mesh in the units its transforms scale
	auto scale{1.f};
	for (auto const *submodel{this}; submodel != nullptr; submodel = submodel->Parent)
	{
		if (submodel->fMatrix == nullptr)
			continue;
		glm::mat3 const axes{glm::make_mat4(submodel->fMatrix->readArray())};
		scale *= std::max({glm::length(axes[0]), glm::length(axes[1]), glm::length(axes[2])});
	}
	gfx::userdata_array nouserdata;
	for (auto &level : gfx::MakeMeshLevels(GfxRenderer->Vertices(m_geometry.handle), GfxRenderer->Indices(m_geometry.handle), scale))
		m_levels.emplace_back(level.error, GfxRenderer->Insert(level.indices, level.vertices, nouserdata, Bank, GL_TRIANGLES));
}

void TSubModel::create_geometry(std::size_t &Indexoffset, std::size_t &Vertexoffset, gfx::geometrybank_handle const &Bank)
{

	// data offset is used to determine data offset of each submodel into single shared geometry bank
	// (the offsets are part of legacy system which we now need to work around for backward compatibility)
	if (Child)
	{
		Child->create_geometry(Indexoffset, Vertexoffset, Bank);
	}

	if (false == Vertices.empty())
	{

		m_geometry.index_offset = static_cast<int>(Indexoffset);
		Indexoffset += Indices.size();
		m_geometry.vertex_offset = static_cast<int>(Vertexoffset);
		Vertexoffset += Vertices.size();
		// conveniently all relevant custom node types use GL_POINTS, or we'd have to determine the type on individual basis
		auto type = eType < TP_ROTATOR ? eType : GL_POINTS;
		m_geometry.handle = GfxRenderer->Insert(Indices, Vertices, Userdata, Bank, type);
		make_levels(Bank);
	}

	if (m_geometry.handle != 0)
	{
		// calculate bounding radius while we're at it
		float squaredradius{};
		// if this happens to be root node it may already have non-squared radius of the largest child
		// since we're comparing squared radii, we need to square it back for correct results
		m_boundingradius *= m_boundingradius;
		auto const submodeloffset{offset(std::numeric_limits<float>::max())};
		// the positions alone: the vertices of an EU07M model on Vulkan would be made and kept whole for it
		for (auto const &position : GfxRenderer->Positions(m_geometry.handle))
		{
			squaredradius = glm::length2(submodeloffset + position);
			if (squaredradius > m_boundingradius)
			{
				m_boundingradius = squaredradius;
			}
		}
		if (m_boundingradius > 0.f)
		{
			m_boundingradius = std::sqrt(m_boundingradius);
		}
		// adjust overall radius if needed
		// NOTE: the method to access root submodel is... less than ideal
		auto *root{this};
		while (root->Parent != nullptr)
		{
			root = root->Parent;
		}
		root->m_boundingradius = std::max(root->m_boundingradius, m_boundingradius);
	}

	if (Next)
	{
		Next->create_geometry(Indexoffset, Vertexoffset, Bank);
	}
}

bool TSubModel::ClipAlong(glm::vec3 const &Axis, float const Distance)
{
	if (eType != GL_TRIANGLES || m_geometry.handle == null_handle)
		return false;
	if (m_clipped == nullptr)
	{
		m_clipped = std::make_shared<clipped_mesh>();
		m_clipped->whole = m_geometry.handle;
	}
	auto &[whole, part, levels]{*m_clipped};
	auto mesh{gfx::ClipTriangles(GfxRenderer->Indices(whole), GfxRenderer->Vertices(whole), GfxRenderer->UserData(whole), Axis, Distance)};
	if (part == null_handle)
		// in a bank of its own, so that a cut doesn't send the whole model to the gpu again
		part = GfxRenderer->Insert(mesh.indices, mesh.vertices, mesh.userdata, GfxRenderer->Create_Bank(), GL_TRIANGLES);
	else
		GfxRenderer->Replace_Indexed(mesh.indices, mesh.vertices, mesh.userdata, part);
	if (m_geometry.handle == whole)
	{
		m_geometry.handle = part;
		// the simplified levels are of the whole mesh
		levels.swap(m_levels);
	}
	return true;
}

void TSubModel::Unclip()
{
	if (m_clipped == nullptr || m_geometry.handle == m_clipped->whole)
		return;
	m_geometry.handle = m_clipped->whole;
	m_clipped->levels.swap(m_levels);
}

void TSubModel::ColorsSet(glm::vec3 const &Ambient, glm::vec3 const &Diffuse, glm::vec3 const &Specular)
{ // ustawienie kolorów dla modelu terenu
	f4Ambient = glm::vec4(Ambient, 1.0f);
	f4Diffuse = glm::vec4(Diffuse, 1.0f);
	f4Specular = glm::vec4(Specular, 1.0f);
};

bool TSubModel::is_emitter() const
{

	return eType == TP_ROTATOR && NamesSmokeSource(pName);
}

// pobranie transformacji względem wstawienia modelu
void TSubModel::ParentMatrix(float4x4 *m) const
{

	m->Identity();

	float4x4 submodelmatrix;
	auto *submodel = this;
	do
	{
		// for given step in hierarchy there can be custom transformation matrix, or no transformation
		// retrieve it...
		submodelmatrix.Identity();
		if (submodel->GetMatrix())
		{
			submodelmatrix = float4x4(*submodel->GetMatrix());
		}
		// ...potentially adjust transformations of the root matrix if the model wasn't yet initialized...
		if (submodel->Parent == nullptr && false == submodel->m_rotation_init_done)
		{
			// dla ostatniego może być potrzebny dodatkowy obrót, jeśli wczytano z T3D, a nie obrócono jeszcze
			submodelmatrix.InitialRotate();
		}
		// ...combine the transformations...
		*m = submodelmatrix * *m;
		// ...and move up the transformation chain for the iteration...
		submodel = submodel->Parent;
		// ... until we hit the root
	} while (submodel != nullptr);
};

void TSubModel::ReplaceMatrix(const glm::mat4 &mat)
{
	for (int column = 0; column < 4; ++column)
		for (int row = 0; row < 4; ++row)
			fMatrix->e[column * 4 + row] = mat[column][row];
}

void TSubModel::ReplaceMaterial(const std::string &name)
{
	m_material = GfxRenderer->Fetch_Material(name);
}

// obliczenie maksymalnej wysokości, na początek ślizgu w pantografie
float TSubModel::MaxY(float4x4 const &m) const
{
	// tylko dla trójkątów liczymy
	if (eType != GL_TRIANGLES)
	{
		return 0;
	}

	auto maxy{0.0f};
	// binary and text models invoke this function at different stages, either after or before geometry data was sent to the geometry manager
	if (m_geometry.handle != null_handle)
	{

		for (auto const &position : GfxRenderer->Positions(m_geometry.handle))
		{
			maxy = std::max(maxy, m[0][1] * position.x + m[1][1] * position.y + m[2][1] * position.z + m[3][1]);
		}
	}
	else if (false == Vertices.empty())
	{

		for (auto const &vertex : Vertices)
		{
			maxy = std::max(maxy, m[0][1] * vertex.position.x + m[1][1] * vertex.position.y + m[2][1] * vertex.position.z + m[3][1]);
		}
	}

	return maxy;
};
//---------------------------------------------------------------------------

TModel3d::~TModel3d()
{

	if (iFlags & 0x0200)
	{
		// wczytany z pliku tekstowego, submodele sprzątają same
		SafeDelete(Root);
	}
	else
	{
		// wczytano z pliku binarnego (jest właścicielem tablic)
		SafeDeleteArray(Root); // submodele się usuną rekurencyjnie
	}
};

TSubModel *TModel3d::AddToNamed(const char *Name, TSubModel *SubModel)
{

	TSubModel *sm = Name ? GetFromName(Name) : nullptr;
	if (sm == nullptr && Name != nullptr && std::strcmp(Name, "none") != 0)
	{
		ErrorLog("Bad model: parent for sub-model \"" + SubModel->pName + "\" doesn't exist or is located later in the model data", logtype::model);
	}
	AddTo(sm, SubModel); // szukanie nadrzędnego
	return sm; // zwracamy wskaźnik do nadrzędnego submodelu
};

void TModel3d::Unclip()
{
	auto const unclip = [](auto const &Self, TSubModel *Submodel) -> void {
		for (; Submodel != nullptr; Submodel = Submodel->NextGet())
		{
			Submodel->Unclip();
			Self(Self, Submodel->ChildGet());
		}
	};
	unclip(unclip, Root);
	state_changed();
}

// jedyny poprawny sposób dodawania submodeli, inaczej mogą zginąć przy zapisie E3D
void TModel3d::AddTo(TSubModel *tmp, TSubModel *SubModel)
{

	if (tmp)
	{
		// jeśli znaleziony, podłączamy mu jako potomny
		tmp->ChildAdd(SubModel);
	}
	else
	{ // jeśli nie znaleziony, podczepiamy do łańcucha głównego
		SubModel->NextAdd(Root); // Ra: zmiana kolejności renderowania wymusza zmianę tu
		Root = SubModel;
	}
	++iSubModelsCount; // teraz jest o 1 submodel więcej
	iFlags |= 0x0200; // submodele są oddzielne
	m_lodboundsfound = false; // the new submodel may have its own range
	state_changed();
};

void TModel3d::SetClipPose(std::size_t const Clip, float const Time)
{
	if ((Clip >= m_clips.size()) || (Root == nullptr))
	{
		return;
	}
	// the nodes of a model made from a binary file lie in one table, in the order of the nodes of the file
	for (auto const &node : m_clips[Clip].nodes)
	{
		if ((node.node >= 0) && (node.node < iSubModelsCount))
		{
			Root[node.node].SetClipTransform(animation::local_transform(m_clips[Clip], node, Time));
		}
	}
}

TSubModel *TModel3d::GetFromName(std::string const &Name) const
{ // wyszukanie submodelu po nazwie
	if (Name.empty())
		return Root; // potrzebne do terenu z E3D
	// both text and binary models are searched recursively
	return Root ? Root->GetFromName(Name) : nullptr;
};

// returns submodels which scenery instances of the model refer to by name, locating them on first use
TModel3d::instance_submodels const &TModel3d::instance_parts()
{
	if (false == m_instancesubmodelslocated)
	{
		for (std::size_t idx = 0; idx < m_instancesubmodels.lights_on.size(); ++idx)
		{
			auto const index{std::format("{:02}", idx)};
			m_instancesubmodels.lights_on[idx] = GetFromName("Light_On" + index);
			m_instancesubmodels.lights_off[idx] = GetFromName("Light_Off" + index);
		}
		m_instancesubmodels.variants = {GetFromName("winter_variant"), GetFromName("spring_variant"), GetFromName("summer_variant"), GetFromName("autumn_variant")};
		m_instancesubmodelslocated = true;
	}
	return m_instancesubmodels;
}

// returns the distinct bounds of the visibility ranges of the submodels, sorted, finding them on first use
std::vector<float> const &TModel3d::lod_bounds()
{
	if (false == m_lodboundsfound)
	{
		m_lodbounds.clear();
		std::vector<TSubModel const *> pending{Root};
		while (false == pending.empty())
		{
			auto const *submodel{pending.back()};
			pending.pop_back();
			if (submodel == nullptr)
				continue;
			if (submodel->fSquareMinDist > 0.f)
				m_lodbounds.emplace_back(submodel->fSquareMinDist);
			if (submodel->fSquareMaxDist < std::numeric_limits<float>::max())
				m_lodbounds.emplace_back(submodel->fSquareMaxDist);
			pending.push_back(submodel->Child);
			pending.push_back(submodel->Next);
		}
		std::ranges::sort(m_lodbounds);
		m_lodbounds.erase(std::ranges::unique(m_lodbounds).begin(), m_lodbounds.end());
		m_lodboundsfound = true;
	}
	return m_lodbounds;
}

// locates particle source submodels and stores them on internal list
nameoffset_sequence const &TModel3d::find_smoke_sources()
{

	m_smokesources.clear();
	if (Root != nullptr)
	{
		Root->find_smoke_sources(m_smokesources);
	}

	return smoke_sources();
}

gfx::position_array TSubModel::geometry_positions() const
{

	if (m_geometry.handle != null_handle)
	{
		return GfxRenderer->Positions(m_geometry.handle);
	}
	gfx::position_array positions;
	positions.reserve(Vertices.size());
	for (auto const &vertex : Vertices)
	{
		positions.push_back(vertex.position);
	}
	return positions;
}

void TSubModel::box(model_box &Box)
{

	if (iVisible == 0)
	{
		return;
	}
	if (eType < TP_ROTATOR)
	{
		auto const positions{geometry_positions()};
		if ((positions.empty()) && (m_nodebounds != nullptr))
		{
			// the vertices of a streamed model may not be there: the bounds of its node will do
			Box.add(*m_nodebounds, posed_transform());
		}
		else
		{
			Box.add(positions, posed_transform());
		}
	}
	for (auto *child = Child; child != nullptr; child = child->Next)
	{
		child->box(Box);
	}
}

// returns offset vector from root
glm::vec3 TSubModel::offset(float const Geometrytestoffsetthreshold) const
{

	float4x4 parentmatrix;
	ParentMatrix(&parentmatrix);

	auto offset{glm::vec3{glm::make_mat4(parentmatrix.readArray()) * glm::vec4{0, 0, 0, 1}}};

	if (glm::length(offset) < Geometrytestoffsetthreshold)
	{
		// offset of zero generally means the submodel has optimized identity matrix
		// for such cases we resort to an estimate from submodel geometry
		// TODO: do proper bounding area calculation for submodel when loading mesh and grab the centre point from it here
		// the positions alone: the vertices of an EU07M model on Vulkan would be made and kept whole for them
		auto const positions{geometry_positions()};
		if (false == positions.empty())
		{
			// transformation matrix for the submodel can still contain rotation and/or scaling,
			// so we pass the vertex positions through it rather than just grab them directly
			offset = glm::vec3();
			auto const vertexfactor{1.f / positions.size()};
			auto const transformationmatrix{glm::make_mat4(parentmatrix.readArray())};
			for (auto const &position : positions)
			{
				offset += glm::vec3{transformationmatrix * glm::vec4{position, 1}} * vertexfactor;
			}
		}
	}

	return offset;
}

namespace
{
// modelformat ng3d: an .ng3d older than the .e3d / .t3d it was made from isn't used, the model was changed after it was
// converted (the hash of the source in its header would need the source read whole to be compared)
bool eu07m_up_to_date(std::string const &Eu07m, std::initializer_list<std::string> const Sources)
{
	std::error_code error;
	auto const made{std::filesystem::last_write_time(Eu07m, error)};
	if (error)
		return false;
	for (auto const &source : Sources)
	{
		if (source.empty())
			continue;
		if (auto const changed{std::filesystem::last_write_time(source, error)}; (false == bool(error)) && (changed > made))
		{
			WriteLog("Model \"" + source + "\" is newer than its \"" + Eu07m + "\", which isn't used", logtype::model);
			return false;
		}
	}
	return true;
}

// Fazy szczegółowości nazwane "<nazwa>_LOD<n>" (części sieci trakcyjnej) dostają zakresy widoczności tutaj,
// żeby nie trzeba było wpisywać ich w modelach: kolejne fazy zmieniają się na 20, 40, 100, 300 i 400 m,
// a ostatnia faza, jaką część ma, zostaje widoczna do 400 m (drobnica: model mieszczący się w promieniu 0,5 m
// od swojego zera) albo do 500 m (części większe, a także model, którego rozmiar nie jest jeszcze znany).
// Ruszane są tylko submodele głównego poziomu, którym model zostawił zakres domyślny (MaxDistance -1, MinDistance 0).
// Wołane po Init(), żeby promień modelu był już policzony, a zakresy nie trafiały do zapisywanego pliku e3d.
// Dotyczy wyłącznie modeli sieci trakcyjnej (katalog siec_trakcyjna); w innych modelach dopisek _LOD niczego nie zmienia.
// true: the model has such phases
bool assign_lod_ranges(TSubModel *Root, std::string const &Filename)
{
	if (Root == nullptr)
		return false;
	std::string path{Filename};
	for (auto &character : path)
	{
		if (character == '\\')
			character = '/';
		else if (character >= 'A' && character <= 'Z')
			character = static_cast<char>(character - 'A' + 'a');
	}
	if (path.find("siec_trakcyjna/") == std::string::npos)
		return false;
	// gfx.catenary.far_supports: the supports (poles, masts of gantries and semi-gantries, beams) change their phases twice as far and the
	// last one stays to 2000 m: seen from afar, and close by the change of the first phase (and of the mapping of the snow on it) was too
	// near (Jan 2026-12-21)
	auto const support{Global.gfx_catenary_far_supports && std::ranges::any_of(std::array<std::string_view, 4>{"siec_trakcyjna/slupy/", "siec_trakcyjna/bramki/", "siec_trakcyjna/polbramki/", "siec_trakcyjna/dzwigary/"},
	                                       [&path](std::string_view const Folder) { return path.find(Folder) != std::string::npos; })};
	static constexpr std::array limits{0.f, 20.f, 40.f, 100.f, 300.f, 400.f};
	constexpr std::size_t limitcount{limits.size()};
	float const scale{support ? 2.f : 1.f};
	auto const radius{Root->m_boundingradius};
	float const vanish{support ? 2000.f : ((radius > 0.f && radius < 0.5f) ? 400.f : 500.f)};
	float const farthest{15000.f}; // zakres nadawany przy wczytaniu, gdy model nie podał własnego
	struct lod_phase
	{
		TSubModel *submodel;
		std::string base;
		std::size_t index; // the digit after _LOD, 0-9
	};
	std::vector<lod_phase> phases;
	for (auto *submodel = Root; submodel != nullptr; submodel = submodel->NextGet())
	{
		auto const &name{submodel->pName};
		if (name.size() < 6)
			continue;
		auto const mark{name.size() - 5};
		auto const digit{name[mark + 4]};
		if (name[mark] != '_' || (name[mark + 1] != 'l' && name[mark + 1] != 'L') || (name[mark + 2] != 'o' && name[mark + 2] != 'O') ||
		    (name[mark + 3] != 'd' && name[mark + 3] != 'D') || digit < '0' || digit > '9')
			continue;
		if (submodel->fSquareMinDist != 0.f || submodel->fSquareMaxDist < farthest * farthest * 0.99f)
			continue;
		phases.emplace_back(submodel, name.substr(0, mark), static_cast<std::size_t>(digit - '0'));
	}
	for (auto const &phase : phases)
	{
		auto last{true};
		for (auto const &other : phases)
		{
			if (other.base == phase.base && other.index > phase.index)
			{
				last = false;
				break;
			}
		}
		auto const nearlimit{limits[std::min(phase.index, limitcount - 1)] * scale};
		auto farlimit{phase.index + 1 < limitcount ? limits[phase.index + 1] * scale : farthest};
		// the last phase starting at 400 m or farther (_LOD5 and on) of a small part would have an empty range: it's seen 100 m on
		if (last)
			farlimit = std::max(vanish, nearlimit + 100.f);
		phase.submodel->fSquareMinDist = nearlimit * nearlimit;
		phase.submodel->fSquareMaxDist = farlimit * farlimit;
	}
	return false == phases.empty();
}

// whether the submodel, the submodels under it or the ones after it hold a light point seen from afar
bool has_light_points(TSubModel const *Submodel)
{
	for (auto const *submodel = Submodel; submodel != nullptr; submodel = submodel->Next)
	{
		if (((submodel->eType == TP_FREESPOTLIGHT) && (false == submodel->bLightOnly)) || has_light_points(submodel->Child))
			return true;
	}
	return false;
}

// the submodels drawn from both sides, their faces not culled (TSubModel::two_sided()): the leaves of a tree of TreeGenX, whose
// levels lie side by side under the root
void mark_two_sided(TSubModel *Root, std::string_view const Model)
{
	if (false == trees::is_tree_model(Model))
		return;
	for (auto *submodel = Root; submodel != nullptr; submodel = submodel->Next)
		submodel->m_twosided = trees::two_sided_submodel(Model, submodel->pName);
}

// the square of the distance the submodels of a model drawn from 0 end at, the farthest of them: where the nearest level of detail
// of a tree of TreeGenX ends (treeexport.cpp writes each level as submodels of their own at the top of the model), past the leaves
// of that level drawn near by in their outline (treegenx.detail), which end before it. 0 without one
float nearest_level_end(TSubModel const *Root)
{
	auto result{0.f};
	for (auto const *submodel{Root}; submodel != nullptr; submodel = submodel->Next)
	{
		if ((submodel->fSquareMinDist <= 0.f) && (submodel->fSquareMaxDist < std::numeric_limits<float>::max()))
			result = std::max(result, submodel->fSquareMaxDist);
	}
	return result;
}

// the binary file read: true if the model is taken from it, false if the text one is to be read in its place
bool binary_or_nothing_else(TModel3d &Model, std::string const &BinaryFile, std::string const &TextFile, bool const Dynamic)
{
	Model.LoadFromBinFile(BinaryFile, Dynamic);
	return (Model.GetSMRoot() != nullptr) || TextFile.empty();
}
} // namespace

bool TModel3d::LoadFromFile(std::string const &FileName, bool dynamic)
{
	// wczytanie modelu z pliku
	auto const name{FileName};
	// cache the file name, in case someone wants it later
	m_filename = name;
	m_sways = trees::is_tree_model(m_filename);

	asBinary = name + ".e3d";
	// the model opened from Explorer (eu07 -model) is loaded from the very file opened: the others beside it count as missing
	auto const opened{model_view::OpenedAs(name)};
	auto const file = [&name, &opened](std::string const &Extension) { return opened.empty() || opened == Extension ? FileCased(name + Extension) : std::string{}; };
	// the files as they're named on the disk, the name given is in lowercase
	auto const textfile{file(".t3d")};
	auto const binaryfile{file(".e3d")};
	// the binary file made of the text one: written over where it's there in another case, made next to the text otherwise
	if (false == binaryfile.empty())
		asBinary = binaryfile;
	else if (false == textfile.empty())
		asBinary = textfile.substr(0, textfile.size() - 4) + ".e3d";
	// and no binary copy is made of it
	if (false == opened.empty())
		asBinary = "";

	// Hirek: Jesli mamy ustawione priorityLoadText3D na yes to wpierw ladujemy t3d
	if (Global.priorityLoadText3D && (false == textfile.empty()))
	{
		WriteLog("Forced loading text model \"" + textfile + "\"");
		LoadFromTextFile(textfile, dynamic);
		if (!dynamic)
			Init();
		m_lodphases = assign_lod_ranges(Root, name);
	}
	else if (auto const eu07mfile{Global.modelformat_eu07m || opened == ".ng3d" ? file(".ng3d") : std::string{}};
	         (false == eu07mfile.empty()) && eu07m_up_to_date(eu07mfile, {binaryfile, textfile}) && LoadFromEU07M(eu07mfile, dynamic))
	{
		// modelformat ng3d: the .ng3d made from the model takes its place; one which doesn't load leaves the .e3d / .t3d to go on
		asBinary = "";
		Init();
		m_lodphases = assign_lod_ranges(Root, name);
	}
	else if (false == binaryfile.empty() && binary_or_nothing_else(*this, binaryfile, textfile, dynamic))
	{
		asBinary = "";
		Init();
		m_lodphases = assign_lod_ranges(Root, name);
	}
	else if (false == textfile.empty())
	{
		LoadFromTextFile(textfile, dynamic);
		if (!dynamic)
			Init();
		m_lodphases = assign_lod_ranges(Root, name);
	}

	mark_two_sided(Root, m_filename);
	m_lightpoints = has_light_points(Root);
	m_nearestlevelend = (m_sways ? nearest_level_end(Root) : 0.f);

	bool const result = Root ? iSubModelsCount > 0 : false; // brak pliku albo problem z wczytaniem
	if (false == result)
	{
		ErrorLog("Bad model: failed to load 3d model \"" + name + "\"");
	}
	return result;
};

bool TModel3d::LoadFromText(std::string const &Name, std::string const &Text)
{
	m_filename = Name;
	// no binary copy is made of it
	asBinary = "";
	iFlags |= 0x0200; // as from a text file
	cParser parser(Text, cParser::buffer_TEXT);
	ParseText(parser, false);
	Init();
	m_lightpoints = has_light_points(Root);
	auto const result{Root != nullptr && iSubModelsCount > 0};
	if (false == result)
	{
		ErrorLog("Bad model: failed to load generated 3d model \"" + Name + "\"");
	}
	return result;
}

// E3D serialization
// http://rainsted.com/pl/Format_binarny_modeli_-_E3D

// m7todo: wymyślić lepszą nazwę
template <typename L, typename T> size_t get_container_pos(L &list, T o)
{
	auto i = std::ranges::find(list, o);
	if (i == list.end())
	{
		list.push_back(o);
		return list.size() - 1;
	}
	else
	{
		return std::distance(list.begin(), i);
	}
}

// m7todo: za dużo argumentów, może przenieść do osobnej
// klasy serializera mającej własny stan, albo zrobić
// strukturę TModel3d::SerializerContext?
void TSubModel::serialize(std::ostream &s, std::vector<TSubModel *> &models, std::vector<std::string> &names, std::vector<std::string> &textures, std::vector<float4x4> &transforms)
{
	size_t end = (size_t)s.tellp() + 256;

	if (!Next)
		sn_utils::ls_int32(s, -1);
	else
		sn_utils::ls_int32(s, (int32_t)get_container_pos(models, Next));
	if (!Child)
		sn_utils::ls_int32(s, -1);
	else
		sn_utils::ls_int32(s, (int32_t)get_container_pos(models, Child));

	sn_utils::ls_int32(s, eType);
	if (pName.size() == 0)
		sn_utils::ls_int32(s, -1);
	else
		sn_utils::ls_int32(s, (int32_t)get_container_pos(names, pName));
	sn_utils::ls_int32(s, (int)b_Anim);

	uint32_t flags = iFlags;
	if (m_material > 0 && Global.iConvertModels & 16)
		flags &= ~0x30; // don't save phase information, will be guessed on binary load from material
	sn_utils::ls_uint32(s, flags);
	// a submodel whose definition broke off before its transform (see Load()) has no matrix. -1 is what the binary
	// loader reads back as no matrix
	if (fMatrix != nullptr)
		sn_utils::ls_int32(s, (int32_t)get_container_pos(transforms, *fMatrix));
	else
		sn_utils::ls_int32(s, -1);

	sn_utils::ls_int32(s, m_geometry.vertex_count);
	sn_utils::ls_int32(s, m_geometry.vertex_offset);

	if (m_material <= 0)
		sn_utils::ls_int32(s, m_material);
	else
		sn_utils::ls_int32(s, (int32_t)get_container_pos(textures, m_materialname));

	sn_utils::ls_float32(s, 1.f); // fVisible
	sn_utils::ls_float32(s, fLight);

	sn_utils::s_vec4(s, f4Ambient);
	sn_utils::s_vec4(s, f4Diffuse);
	sn_utils::s_vec4(s, f4Specular);
	sn_utils::s_vec4(s, f4Emision);

	sn_utils::ls_float32(s, fWireSize);
	sn_utils::ls_float32(s, fSquareMaxDist);
	sn_utils::ls_float32(s, fSquareMinDist);

	sn_utils::ls_float32(s, fNearAttenStart);
	sn_utils::ls_float32(s, fNearAttenEnd);
	sn_utils::ls_uint32(s, bUseNearAtten ? 1 : 0);

	sn_utils::ls_int32(s, iFarAttenDecay);
	sn_utils::ls_float32(s, fFarDecayRadius);
	sn_utils::ls_float32(s, fCosFalloffAngle);
	sn_utils::ls_float32(s, fCosHotspotAngle);
	sn_utils::ls_float32(s, fCosViewAngle);

	sn_utils::ls_int32(s, m_geometry.index_count);
	sn_utils::ls_int32(s, m_geometry.index_offset);

	// external data
	// the slot of the former diffuse multiplier, by which the diffuse colour of light points was multiplied (or not, depending on
	// the renderer the model was converted with). the colour is written as it is now, 1 makes older programs leave it so
	sn_utils::ls_float32(s, 1.f);
	sn_utils::ls_float32(s, fHotspotPower);
	// the optional parameters of light points. the zeros of the fill of older files are their defaults
	sn_utils::ls_float32(s, fLightRadius);
	sn_utils::ls_uint32(s, (bShadeSelf ? E3D_LIGHT_SHADESELF : 0u) | (bCastShadows ? 0u : E3D_LIGHT_NOSHADOWS) | (bSoftFalloff ? E3D_LIGHT_SOFTFALLOFF : 0u) | (bLightOnly ? E3D_LIGHT_LIGHTONLY : 0u));

	// fill empty space
	size_t fill = end - s.tellp();
	for (size_t i = 0; i < fill; i++)
		s.put(0);
}

bool TModel3d::SaveToBinFile(std::string const &FileName)
{
	WriteLog("saving e3d model..");

	// m7todo: można by zoptymalizować robiąc unordered_map
	// na wyszukiwanie numerów już dodanych stringów i osobno
	// vector na wskaźniki do stringów w kolejności numeracji
	// tylko czy potrzeba?
	std::vector<TSubModel *> models;
	models.push_back(Root);
	std::vector<std::string> names;
	std::vector<std::string> textures;
	textures.push_back("");
	std::vector<float4x4> transforms;

	std::ofstream s(FileName, std::ios::binary);

	sn_utils::ls_uint32(s, MAKE_ID4('E', '3', 'D', '0'));
	auto const e3d_spos = s.tellp();
	sn_utils::ls_uint32(s, 0);
	bool has_any_userdata = Root->HasAnyVertexUserData();

	{
		sn_utils::ls_uint32(s, MAKE_ID4('S', 'U', 'B', '0'));
		auto const sub_spos = s.tellp();
		sn_utils::ls_uint32(s, 0);
		for (size_t i = 0; i < models.size(); i++)
			models[i]->serialize(s, models, names, textures, transforms);
		auto const pos = s.tellp();
		s.seekp(sub_spos);
		sn_utils::ls_uint32(s, (uint32_t)(4 + pos - sub_spos));
		s.seekp(pos);
	}

	sn_utils::ls_uint32(s, MAKE_ID4('T', 'R', 'A', '0'));
	sn_utils::ls_uint32(s, 8 + (uint32_t)transforms.size() * 64);
	for (size_t i = 0; i < transforms.size(); i++)
		transforms[i].serialize_float32(s);

	if (auto const isindexed{m_indexcount > 0}; isindexed)
	{
		auto const indexsize{Root->index_size()};
		sn_utils::ls_uint32(s, MAKE_ID4('I', 'D', 'X', '0' + indexsize));
		sn_utils::ls_uint32(s, 8 + m_indexcount * indexsize);
		Root->serialize_indices(s, indexsize);

		if (!(Global.iConvertModels & 8))
		{
			int modeltype = 1;
			int vertexsize = 20;
			if (has_any_userdata)
			{
				modeltype |= 4;
				vertexsize += 8;
			}
			sn_utils::ls_uint32(s, MAKE_ID4('V', 'N', 'T', '0' + modeltype));
			sn_utils::ls_uint32(s, 8 + m_vertexcount * vertexsize);
			Root->serialize_geometry(s, true, true, has_any_userdata);
		}
		else
		{
			int modeltype = 2;
			int vertexsize = 48;
			if (has_any_userdata)
			{
				modeltype |= 4;
				vertexsize += 16;
			}
			sn_utils::ls_uint32(s, MAKE_ID4('V', 'N', 'T', '0' + modeltype));
			sn_utils::ls_uint32(s, 8 + m_vertexcount * vertexsize);
			Root->serialize_geometry(s, false, true, has_any_userdata);
		}
	}
	else
	{
		int modeltype = 0;
		int vertexsize = 32;
		if (has_any_userdata)
		{
			modeltype |= 4;
			vertexsize += 16;
		}
		sn_utils::ls_uint32(s, MAKE_ID4('V', 'N', 'T', '0' + modeltype));
		sn_utils::ls_uint32(s, 8 + m_vertexcount * vertexsize);
		Root->serialize_geometry(s, false, false, has_any_userdata);
	}

	if (textures.size())
	{
		sn_utils::ls_uint32(s, MAKE_ID4('T', 'E', 'X', '0'));
		auto const tex_spos = s.tellp();
		sn_utils::ls_uint32(s, 0);
		for (size_t i = 0; i < textures.size(); i++)
			sn_utils::s_str(s, textures[i]);
		auto const pos = s.tellp();
		s.seekp(tex_spos);
		sn_utils::ls_uint32(s, (uint32_t)(4 + pos - tex_spos));
		s.seekp(pos);
	}

	if (names.size())
	{
		sn_utils::ls_uint32(s, MAKE_ID4('N', 'A', 'M', '0'));
		auto const nam_spos = s.tellp();
		sn_utils::ls_uint32(s, 0);
		for (size_t i = 0; i < names.size(); i++)
			sn_utils::s_str(s, names[i]);
		auto const pos = s.tellp();
		s.seekp(nam_spos);
		sn_utils::ls_uint32(s, (uint32_t)(4 + pos - nam_spos));
		s.seekp(pos);
	}

	auto const end = s.tellp();
	s.seekp(e3d_spos);
	sn_utils::ls_uint32(s, (uint32_t)(4 + end - e3d_spos));
	s.close();
	// a write which failed on the way (the disk full) leaves its mark on the stream till here
	auto const written{false == s.fail()};

	WriteLog("..done.");
	return written;
}

void TSubModel::deserialize(std::istream &s)
{
	iNext = sn_utils::ld_int32(s);
	iChild = sn_utils::ld_int32(s);

	eType = sn_utils::ld_int32(s);
	iName = sn_utils::ld_int32(s);

	b_Anim = (TAnimType)sn_utils::ld_int32(s);

	iFlags = sn_utils::ld_uint32(s);
	iMatrix = sn_utils::ld_int32(s);

	m_geometry.vertex_count = sn_utils::ld_int32(s);
	m_geometry.vertex_offset = sn_utils::ld_int32(s);
	iTexture = sn_utils::ld_int32(s);

	auto discard = sn_utils::ld_float32(s); // fVisible
	fLight = sn_utils::ld_float32(s);

	f4Ambient = sn_utils::d_vec4(s);
	f4Diffuse = sn_utils::d_vec4(s);
	f4Specular = sn_utils::d_vec4(s);
	f4Emision = sn_utils::d_vec4(s);

	fWireSize = sn_utils::ld_float32(s);
	fSquareMaxDist = sn_utils::ld_float32(s);
	fSquareMinDist = sn_utils::ld_float32(s);

	fNearAttenStart = sn_utils::ld_float32(s);
	fNearAttenEnd = sn_utils::ld_float32(s);
	bUseNearAtten = sn_utils::ld_uint32(s) != 0;
	iFarAttenDecay = sn_utils::ld_int32(s);
	fFarDecayRadius = sn_utils::ld_float32(s);
	fCosFalloffAngle = sn_utils::ld_float32(s);
	fCosHotspotAngle = sn_utils::ld_float32(s);
	fCosViewAngle = sn_utils::ld_float32(s);
	// HACK: the values will be 0 also when reading legacy chunk
	m_geometry.index_count = sn_utils::ld_int32(s);
	m_geometry.index_offset = sn_utils::ld_int32(s);

	// extra data block
	auto const diffusemultiplier{sn_utils::ld_float32(s)};
	fHotspotPower = sn_utils::ld_float32(s);
	if (fHotspotPower <= 0.f)
	{
		// file without the power of its own, where the diffuse colour holds it, or files older than both: 0 in either slot
		fHotspotPower = diffusemultiplier > 0.f ? diffusemultiplier : 1.f;
		if (eType == TP_FREESPOTLIGHT)
		{
			f4Diffuse /= fHotspotPower;
		}
	}
	fLightRadius = std::max(sn_utils::ld_float32(s), 0.f);
	auto const lightflags{sn_utils::ld_uint32(s)};
	bShadeSelf = (lightflags & E3D_LIGHT_SHADESELF) != 0;
	bCastShadows = (lightflags & E3D_LIGHT_NOSHADOWS) == 0;
	bSoftFalloff = (lightflags & E3D_LIGHT_SOFTFALLOFF) != 0;
	bLightOnly = (lightflags & E3D_LIGHT_LIGHTONLY) != 0;

	// necessary rotations were already done during t3d->e3d conversion
	m_rotation_init_done = true;
}

namespace
{
// read only stream buffer over the content of a whole e3d file kept in memory.
// reading the geometry of a model value by value from a file stream costs several times more than the read of the file itself
class e3d_memorybuffer : public std::streambuf
{
  public:
	e3d_memorybuffer(char *Begin, char *End)
	{
		setg(Begin, Begin, End);
	}
	// data from the current read position on
	unsigned char const *cursor() const
	{
		return reinterpret_cast<unsigned char const *>(gptr());
	}
	std::size_t available() const
	{
		return static_cast<std::size_t>(egptr() - gptr());
	}

  protected:
	pos_type seekoff(off_type Offset, std::ios_base::seekdir Direction, std::ios_base::openmode) override
	{
		off_type const size{egptr() - eback()};
		off_type const origin{Direction == std::ios_base::beg ? 0 : Direction == std::ios_base::cur ? (gptr() - eback()) + m_beyondend : size};
		off_type const position{origin + Offset};
		if (position < 0)
		{
			return pos_type(off_type(-1));
		}
		// like a file stream it can be placed past the end of the data, where nothing more can be read
		m_beyondend = std::max<off_type>(position - size, 0);
		setg(eback(), eback() + std::min(position, size), egptr());
		return pos_type(position);
	}
	pos_type seekpos(pos_type Position, std::ios_base::openmode Mode) override
	{
		return seekoff(off_type(Position), std::ios_base::beg, Mode);
	}

  private:
	off_type m_beyondend{0};
};

// little endian values taken from memory the same way the sn_utils functions read them from a stream
std::uint16_t e3d_uint16(unsigned char const *&Data)
{
	auto const value = static_cast<std::uint16_t>(Data[1] << 8 | Data[0]);
	Data += 2;
	return value;
}
std::uint32_t e3d_uint32(unsigned char const *&Data)
{
	std::uint32_t const value = std::uint32_t{Data[3]} << 24 | std::uint32_t{Data[2]} << 16 | std::uint32_t{Data[1]} << 8 | std::uint32_t{Data[0]};
	Data += 4;
	return value;
}
std::uint64_t e3d_uint64(unsigned char const *&Data)
{
	std::uint64_t const low{e3d_uint32(Data)};
	std::uint64_t const high{e3d_uint32(Data)};
	return high << 32 | low;
}
float e3d_float32(unsigned char const *&Data)
{
	return std::bit_cast<float>(e3d_uint32(Data));
}
glm::vec3 e3d_vec3(unsigned char const *&Data)
{
	glm::vec3 value;
	value.x = e3d_float32(Data);
	value.y = e3d_float32(Data);
	value.z = e3d_float32(Data);
	return value;
}
glm::vec4 e3d_vec4(unsigned char const *&Data)
{
	glm::vec4 value;
	value.x = e3d_float32(Data);
	value.y = e3d_float32(Data);
	value.z = e3d_float32(Data);
	value.w = e3d_float32(Data);
	return value;
}
// counterparts of basic_vertex::deserialize() and basic_vertex::deserialize_packed()
void e3d_vertex(unsigned char const *&Data, gfx::basic_vertex &Vertex, bool const Tangent)
{
	Vertex.position = e3d_vec3(Data);
	Vertex.normal = e3d_vec3(Data);
	Vertex.texture.x = e3d_float32(Data);
	Vertex.texture.y = e3d_float32(Data);
	if (Tangent)
	{
		Vertex.tangent = e3d_vec4(Data);
	}
}
void e3d_vertex_packed(unsigned char const *&Data, gfx::basic_vertex &Vertex, bool const Tangent)
{
	Vertex.position = glm::unpackHalf4x16(e3d_uint64(Data));
	Vertex.normal = glm::unpackSnorm3x10_1x2(e3d_uint32(Data));
	Vertex.texture.x = glm::unpackHalf1x16(e3d_uint16(Data));
	Vertex.texture.y = glm::unpackHalf1x16(e3d_uint16(Data));
	if (Tangent)
	{
		Vertex.tangent = glm::unpackSnorm3x10_1x2(e3d_uint32(Data));
	}
}
} // namespace

void TModel3d::deserialize(std::istream &s, size_t size, bool dynamic)
{
	// a model loaded by LoadFromBinFile() comes from memory, its geometry is taken straight from there
	auto *const memory{dynamic_cast<e3d_memorybuffer *>(s.rdbuf())};

	Root = nullptr;
	if (m_geometrybank == null_handle)
	{
		m_geometrybank = GfxRenderer->Create_Bank();
	}

	std::streampos end = s.tellg() + (std::streampos)size;
	bool hastangents{false};
	bool hasuserdata{false};

	// a read past the end of the file (one cut short) fails the stream, and its position can't be told any more
	while (s && s.tellg() < end)
	{
		uint32_t type = sn_utils::ld_uint32(s);
		auto const chunksize{sn_utils::ld_uint32(s)};
		if (chunksize < 8)
			throw std::runtime_error("e3d: a chunk shorter than its header");
		uint32_t blockSize = chunksize - 8;
		size_t pos = s.tellg();
		std::streampos blockEnd = pos + (std::streampos)blockSize;
		if ((memory != nullptr) && (blockSize > memory->available()) && ((type & 0x00FFFFFF) == MAKE_ID4('S', 'U', 'B', 0) || (type & 0x00FFFFFF) == MAKE_ID4('T', 'R', 'A', 0)))
			// what these hold is made for the size they declare: none past the end of the file
			throw std::runtime_error("e3d: a chunk of submodels or transforms past the end of the file");

		if ((type & 0x00FFFFFF) == MAKE_ID4('S', 'U', 'B', 0)) // submodels
		{
			if (Root != nullptr)
				throw std::runtime_error("e3d: duplicated SUB chunk");

			size_t sm_size = 256 + 64 * (((type & 0xFF000000) >> 24) - '0');
			size_t sm_cnt = blockSize / sm_size;
			iSubModelsCount = (int)sm_cnt;
			Root = new TSubModel[sm_cnt];
			for (size_t i = 0; i < sm_cnt; ++i)
			{
				s.seekg(pos + sm_size * i);
				Root[i].deserialize(s);
			}
		}
		else if (m_layoutonly && (((type & 0x00FFFFFF) == MAKE_ID4('V', 'N', 'T', 0)) || ((type & 0x00FFFFFF) == MAKE_ID4('I', 'D', 'X', 0))))
		{
			// the geometry isn't read, the model holds its layout only
		}
		else if ((type & 0x00FFFFFF) == MAKE_ID4('V', 'N', 'T', 0)) // geometry vertices
		{
			// we rely on the SUB chunk coming before the vertex data, and on the overall vertex count matching the size of data in the chunk.
			// geometry associated with chunks isn't stored in the same order as the chunks themselves, so we need to sort that out first
			if (Root == nullptr)
				throw std::runtime_error("e3d: VNT chunk encountered before SUB chunk");
			std::vector<std::pair<int, int>> submodeloffsets; // vertex data offset, submodel index
			submodeloffsets.reserve(iSubModelsCount);
			for (auto submodelindex = 0; submodelindex < iSubModelsCount; ++submodelindex)
			{
				auto const &submodelgeometry{Root[submodelindex].m_geometry};
				if (submodelgeometry.vertex_count <= 0)
				{
					continue;
				}
				submodeloffsets.emplace_back(submodelgeometry.vertex_offset, submodelindex);
			}
			std::ranges::sort(submodeloffsets, [](std::pair<int, int> const &Left, std::pair<int, int> const &Right) { return Left.first < Right.first; });
			// once sorted we can grab geometry as it comes, and assign it to the chunks it belongs to
			size_t const vertextype{(((type & 0xFF000000) >> 24) - '0')};
			hastangents = (vertextype & 3) > 0;
			hasuserdata = vertextype & 4;
			size_t vertex_size = 0;
			switch (vertextype & 3)
			{
			case 0:
			case 2:
			{
				vertex_size = 8;
				if (hastangents)
					vertex_size += 4;
				if (hasuserdata)
					vertex_size += 4;
				break;
			}
			case 1:
			{
				vertex_size = 4;
				if (hastangents)
					vertex_size += 1;
				if (hasuserdata)
					vertex_size += 2;
				break;
			}
			}
			for (auto const &submodeloffset : submodeloffsets)
			{
				s.seekg(pos + submodeloffset.first * vertex_size * sizeof(float)); // Ensure that we start reading from the correct offset even if geometry is not encoded contiguously
				auto &submodel{Root[submodeloffset.second]};
				auto const &submodelgeometry{submodel.m_geometry};
				if ((vertex_size > 0) && (static_cast<std::uint64_t>(std::max(submodelgeometry.vertex_offset, 0)) + submodelgeometry.vertex_count > blockSize / (vertex_size * sizeof(float))))
					// the vertices are made before they're read: as many as the chunk can hold at most
					throw std::runtime_error("e3d: vertices of a sub-model past the end of their chunk");
				submodel.Vertices.resize(submodelgeometry.vertex_count);
				if (hasuserdata)
					submodel.Userdata.resize(submodelgeometry.vertex_count);
				m_vertexcount += submodelgeometry.vertex_count;
				if (memory != nullptr)
				{
					// geometry past the end of the file is left as it was made
					auto const datasize{vertex_size * sizeof(float)};
					auto const vertexcount{std::min<std::size_t>(submodel.Vertices.size(), (datasize > 0 ? memory->available() / datasize : 0))};
					if ((datasize > 0) && (vertexcount < submodel.Vertices.size()))
					{
						ErrorLog("Bad model: vertex data of sub-model " + std::to_string(submodeloffset.second) + " lies past the end of the file", logtype::model);
					}
					auto *data{memory->cursor()};
					switch (vertextype & 3)
					{
					case 0:
					{
						// legacy vnt0 format
						for (std::size_t i = 0; i < vertexcount; ++i)
						{
							e3d_vertex(data, submodel.Vertices[i], hastangents);
							if (hasuserdata)
								submodel.Userdata[i].data = e3d_vec4(data);
							if (submodel.eType < TP_ROTATOR)
							{
								// normal vectors debug routine
								if (false == submodel.m_normalizenormals && std::abs(glm::length2(submodel.Vertices[i].normal) - 1.0f) > 0.01f)
								{
									submodel.m_normalizenormals = TSubModel::normalize; // we don't know if uniform scaling would suffice
									WriteLog("Bad model: non-unit normal vector(s) encountered during sub-model geometry deserialization", logtype::model);
								}
							}
						}
						break;
					}
					case 1:
					{
						// expanded chunk formats
						for (std::size_t i = 0; i < vertexcount; ++i)
						{
							e3d_vertex_packed(data, submodel.Vertices[i], hastangents);
							if (hasuserdata)
								submodel.Userdata[i].data = glm::unpackHalf4x16(e3d_uint64(data));
						}
						break;
					}
					case 2:
					{
						// expanded chunk formats
						for (std::size_t i = 0; i < vertexcount; ++i)
						{
							e3d_vertex(data, submodel.Vertices[i], hastangents);
							if (hasuserdata)
								submodel.Userdata[i].data = e3d_vec4(data);
						}
						break;
					}
					default:
					{
						break;
					}
					}
					continue;
				}
				switch (vertextype & 3)
				{
				case 0:
				{
					// legacy vnt0 format
					for (int i = 0; i < submodel.Vertices.size(); ++i)
					{
						submodel.Vertices[i].deserialize(s, hastangents);
						if (hasuserdata)
							submodel.Userdata[i].deserialize(s);
						if (submodel.eType < TP_ROTATOR)
						{
							// normal vectors debug routine
							if (false == submodel.m_normalizenormals && std::abs(glm::length2(submodel.Vertices[i].normal) - 1.0f) > 0.01f)
							{
								submodel.m_normalizenormals = TSubModel::normalize; // we don't know if uniform scaling would suffice
								WriteLog("Bad model: non-unit normal vector(s) encountered during sub-model geometry deserialization", logtype::model);
							}
						}
					}
					break;
				}
				case 1:
				{
					// expanded chunk formats
					for (int i = 0; i < submodel.Vertices.size(); ++i)
					{
						submodel.Vertices[i].deserialize_packed(s, hastangents);
						if (hasuserdata)
							submodel.Userdata[i].deserialize_packed(s);
					}
					break;
				}
				case 2:
				{
					// expanded chunk formats
					for (int i = 0; i < submodel.Vertices.size(); ++i)
					{
						submodel.Vertices[i].deserialize(s, hastangents);
						if (hasuserdata)
							submodel.Userdata[i].deserialize(s);
					}
					break;
				}
				default:
				{
					// TBD, TODO: throw error here?
					break;
				}
				}
			}
		}
		else if ((type & 0x00FFFFFF) == MAKE_ID4('I', 'D', 'X', 0)) // geometry indices
		{
			// handled similarly to vertex data chunk
			// we rely on the SUB chunk coming before the vertex data, and on the overall vertex count matching the size of data in the chunk.
			// geometry associated with chunks isn't stored in the same order as the chunks themselves, so we need to sort that out first
			if (Root == nullptr)
				throw std::runtime_error("e3d: IDX chunk encountered before SUB chunk");
			std::vector<std::pair<int, int>> submodeloffsets; // index data offset, submodel index
			submodeloffsets.reserve(iSubModelsCount);
			for (auto submodelindex = 0; submodelindex < iSubModelsCount; ++submodelindex)
			{
				auto const &submodelgeometry{Root[submodelindex].m_geometry};
				if (submodelgeometry.index_count <= 0)
				{
					continue;
				}
				submodeloffsets.emplace_back(submodelgeometry.index_offset, submodelindex);
			}
			std::ranges::sort(submodeloffsets, [](std::pair<int, int> const &Left, std::pair<int, int> const &Right) { return Left.first < Right.first; });
			// once sorted we can grab indices in a continuous read, and assign them to the chunks they belong to
			size_t const indexsize{(((type & 0xFF000000) >> 24) - '0')};
			for (auto const &submodeloffset : submodeloffsets)
			{
				s.seekg(pos + submodeloffset.first * indexsize);
				auto &submodel{Root[submodeloffset.second]};
				auto const &submodelgeometry{submodel.m_geometry};
				if ((indexsize > 0) && (static_cast<std::uint64_t>(std::max(submodelgeometry.index_offset, 0)) + submodelgeometry.index_count > blockSize / indexsize))
					throw std::runtime_error("e3d: indices of a sub-model past the end of their chunk");
				submodel.Indices.resize(submodelgeometry.index_count);
				m_indexcount += submodelgeometry.index_count;
				if (memory != nullptr)
				{
					// indices past the end of the file are left as zeroes
					auto const indexcount{std::min<std::size_t>(submodel.Indices.size(), (indexsize > 0 ? memory->available() / indexsize : 0))};
					if ((indexsize > 0) && (indexcount < submodel.Indices.size()))
					{
						ErrorLog("Bad model: index data of sub-model " + std::to_string(submodeloffset.second) + " lies past the end of the file", logtype::model);
					}
					auto *data{memory->cursor()};
					switch (indexsize)
					{
					case 1:
					{
						for (std::size_t i = 0; i < indexcount; ++i)
						{
							submodel.Indices[i] = *data++;
						}
						break;
					}
					case 2:
					{
						for (std::size_t i = 0; i < indexcount; ++i)
						{
							submodel.Indices[i] = e3d_uint16(data);
						}
						break;
					}
					case 4:
					{
						for (std::size_t i = 0; i < indexcount; ++i)
						{
							submodel.Indices[i] = e3d_uint32(data);
						}
						break;
					}
					default:
					{
						break;
					}
					}
					continue;
				}
				switch (indexsize)
				{
				case 1:
				{
					for (auto &index : submodel.Indices)
					{
						index = sn_utils::d_uint8(s);
					}
					break;
				}
				case 2:
				{
					for (auto &index : submodel.Indices)
					{
						index = sn_utils::ld_uint16(s);
					}
					break;
				}
				case 4:
				{
					for (auto &index : submodel.Indices)
					{
						index = sn_utils::ld_uint32(s);
					}
					break;
				}
				default:
				{
					break;
				}
				}
			}
		}
		else if (type == MAKE_ID4('T', 'R', 'A', '0'))
		{
			if (false == Matrices.empty())
				throw std::runtime_error("e3d: duplicated TRA chunk");
			size_t t_cnt = blockSize / 64;

			Matrices.resize(t_cnt);
			for (size_t i = 0; i < t_cnt; ++i)
				Matrices[i].deserialize_float32(s);
		}
		else if (type == MAKE_ID4('T', 'R', 'A', '1'))
		{
			if (false == Matrices.empty())
				throw std::runtime_error("e3d: duplicated TRA chunk");
			size_t t_cnt = blockSize / 128;

			Matrices.resize(t_cnt);
			for (size_t i = 0; i < t_cnt; ++i)
				Matrices[i].deserialize_float64(s);
		}
		else if (type == MAKE_ID4('T', 'E', 'X', '0'))
		{
			if (Textures.size())
				throw std::runtime_error("e3d: duplicated TEX chunk");
			while (s && s.tellg() < blockEnd)
			{
				std::string str = sn_utils::d_str(s);
				std::ranges::replace(str, '\\', '/');
				Textures.push_back(str);
			}
		}
		else if (type == MAKE_ID4('N', 'A', 'M', '0'))
		{
			if (Names.size())
				throw std::runtime_error("e3d: duplicated NAM chunk");
			while (s && s.tellg() < blockEnd)
				Names.push_back(sn_utils::d_str(s));
		}

		s.seekg(blockEnd);
	}

	if (!s)
		throw std::runtime_error("e3d: the file ends before its data");
	if (!Root)
		throw std::runtime_error("e3d: no submodels");

	finish_binary(dynamic, hastangents);
}

// the submodels read from a file (E3D or EU07M) tied together, their materials looked up and their geometry handed to the renderer
void TModel3d::finish_binary(bool const dynamic, bool const hastangents)
{
	std::vector<TSubModel *> plain; // those whose vertices went to the renderer as basic_vertex
	for (size_t i = 0; (int)i < iSubModelsCount; ++i)
	{
		Root[i].BinInit(Root, iSubModelsCount, Matrices.data(), Matrices.size(), &Textures, &Names, dynamic);

		if (Root[i].ChildGet())
			Root[i].ChildGet()->Parent = &Root[i];
		if (Root[i].NextGet())
			Root[i].NextGet()->Parent = Root[i].Parent;

		// remap geometry type for custom type submodels
		int type;
		switch (Root[i].eType)
		{
		case TP_FREESPOTLIGHT:
		case TP_STARS:
		{
			type = GL_POINTS;
			break;
		}
		default:
		{
			type = Root[i].eType;
			break;
		}
		}
		if (m_layoutonly)
		{
			// no geometry, nothing to draw: the counts of the header would promise vertices that aren't there
			Root[i].m_geometry.vertex_count = 0;
			Root[i].m_geometry.index_count = 0;
			continue;
		}
		if (m_streamed)
		{
			// a submodel of a streamed model: an empty chunk, filled with the data of the bank when it's drawn or read
			if (Root[i].m_geometry.vertex_count > 0)
			{
				Root[i].m_geometry.handle = GfxRenderer->Insert_Streamed(m_geometrybank, type);
			}
			continue;
		}
		if (false == Root[i].CompactPositions.empty())
		{
			// a submodel of an EU07M model: its compact streams as they are, the renderer keeps them or makes basic_vertex of them
			Root[i].m_geometry.handle = GfxRenderer->Insert_Compact(Root[i].Indices, Root[i].CompactPositions, Root[i].CompactAttributes, Root[i].Userdata, m_geometrybank, type);
			continue;
		}
		if (false == hastangents)
		{
			gfx::calculate_tangents(Root[i].Vertices, Root[i].Indices, type);
		}
		else
		{
			gfx::repair_tangents(Root[i].Vertices);
		}
		if ((Global.gfx_models_simplify > 0.f) && (type == GL_TRIANGLES))
		{
			gfx::OrderTriangles(Root[i].Indices, Root[i].Vertices.size());
		}
		Root[i].m_geometry.handle = GfxRenderer->Insert(Root[i].Indices, Root[i].Vertices, Root[i].Userdata, m_geometrybank, type);
		plain.emplace_back(&Root[i]);
	}
	// once all of them know their parents, whose transforms scale them
	for (auto *submodel : plain)
	{
		submodel->make_levels(m_geometrybank);
	}
}

void TSubModel::BinInit(TSubModel *s, int const Count, float4x4 *m, std::size_t const MatrixCount, std::vector<std::string> *t, std::vector<std::string> *n, bool dynamic)
{ // ustawienie wskaźników w submodelu
	// m7todo: brzydko
	iVisible = 1; // tymczasowo używane
	Child = (iChild > 0) && (iChild < Count) ? s + iChild : nullptr; // zerowy nie może być potomnym
	Next = (iNext > 0) && (iNext < Count) ? s + iNext : nullptr; // zerowy nie może być następnym
	fMatrix = (iMatrix >= 0) && (static_cast<std::size_t>(iMatrix) < MatrixCount) && m ? m + iMatrix : nullptr;

	if ((iName >= 0) && (static_cast<std::size_t>(iName) < n->size()))
	{
		pName = n->at(iName);
		if (!pName.empty())
		{ // jeśli dany submodel jest zgaszonym światłem, to
		  // domyślnie go ukrywamy
			if (pName.starts_with("Light_On"))
			{ // jeśli jest światłem numerowanym
				iVisible = 0; // to domyślnie wyłączyć, żeby się nie nakładało z obiektem "Light_Off"
			}
			else if (dynamic)
			{ // inaczej wyłączało smugę w latarniach
				if (pName.ends_with("_on"))
				{
					// jeśli jest kontrolką w stanie zapalonym to domyślnie wyłączyć,
					// żeby się nie nakładało z obiektem "_off"
					iVisible = 0;
				}
			}
			// hack: reset specular light value for shadow submodels
			if (pName == "cien")
			{
				f4Specular = glm::vec4{0.0f, 0.0f, 0.0f, 1.0f};
			}
		}
	}
	else
		pName = "";
	if (iTexture > 0)
	{ // obsługa stałej tekstury
		auto const materialindex = static_cast<std::size_t>(iTexture);
		if (materialindex < t->size())
		{
			m_materialname = t->at(materialindex);
			m_material = GfxRenderer->Fetch_Material(m_materialname);
			// if we don't have phase flags set for some reason, try to fix it
			if (!(iFlags & 0x30) && m_material != null_handle)
			{
				const IMaterial *mat = GfxRenderer->Material(m_material);
				float opacity = mat->get_or_guess_opacity();

				// set phase flag based on material opacity
				m_passguessed = true;
				if (opacity == 0.0f)
					iFlags |= 0x20; // translucent
				else
					iFlags |= 0x10; // opaque
			}

			if (m_material != null_handle)
			{
				IMaterial const *mat = GfxRenderer->Material(m_material);
				// replace submodel selfillum with material one
				if (mat->GetSelfillum())
				{
					fLight = mat->GetSelfillum().value();
				}
			}
		}
		else
		{
			ErrorLog("Bad model: reference to nonexistent texture index in sub-model" + (pName.empty() ? "" : " \"" + pName + "\""), logtype::model);
			m_material = null_handle;
		}
	}
	else
	{
		if (iTexture == 0)
			m_material = GfxRenderer->Fetch_Material("colored");
		else
			m_material = iTexture;
	}

	b_aAnim = b_Anim; // skopiowanie animacji do drugiego cyklu

	if (eType == TP_STARS)
	{
		m_material = GfxRenderer->Fetch_Material("stars");
		iFlags |= 0x10;
	}
	else if (eType == TP_FREESPOTLIGHT && iFlags & 0x10)
	{
		// we've added light glare which needs to be rendered during transparent phase,
		// but models converted to e3d before addition won't have the render flag set correctly for this
		// so as a workaround we're doing it here manually
		iFlags |= 0x20;
	}
	// intercept and fix hotspot values if specified in degrees and not directly
	if (fCosFalloffAngle > 1.0f)
	{
		fCosFalloffAngle = std::cos(glm::radians(0.5f * fCosFalloffAngle));
	}
	if (fCosHotspotAngle > 1.0f)
	{
		fCosHotspotAngle = std::cos(glm::radians(0.5f * fCosHotspotAngle));
	}
	if (eType == TP_FREESPOTLIGHT)
	{
		point_light_cones(fCosFalloffAngle, fCosHotspotAngle);
	}
	// cap specular values for legacy models
	f4Specular = glm::vec4{std::clamp(f4Specular.r, 0.0f, 1.0f), std::clamp(f4Specular.g, 0.0f, 1.0f), std::clamp(f4Specular.b, 0.0f, 1.0f), std::clamp(f4Specular.a, 0.0f, 1.0f)};

	iFlags &= ~0x0200; // wczytano z pliku binarnego (nie jest właścicielem tablic)

	if (fMatrix != nullptr)
	{
		auto const matrix = glm::make_mat4(fMatrix->readArray());
		glm::vec3 const scale{glm::length(glm::vec3(glm::column(matrix, 0))), glm::length(glm::vec3(glm::column(matrix, 1))), glm::length(glm::vec3(glm::column(matrix, 2)))};
		if (std::abs(scale.x - 1.0f) > 0.01 || std::abs(scale.y - 1.0f) > 0.01 || std::abs(scale.z - 1.0f) > 0.01)
		{
			ErrorLog("Bad model: transformation matrix for sub-model \"" + pName + "\" imposes geometry scaling (factors: " + to_string(scale) + ")", logtype::model);
			m_normalizenormals = std::abs(scale.x - scale.y) < 0.01f && std::abs(scale.y - scale.z) < 0.01f ? rescale : normalize;
		}
	}
}

bool TSubModel::HasAnyVertexUserData() const
{
	for (const TSubModel *sm = this; sm; sm = sm->Next)
	{
		if (m_geometry.handle)
		{
			if (!GfxRenderer->UserData(m_geometry.handle).empty())
				return true;
		}
		else
		{
			if (!sm->Userdata.empty())
				return true;
		}
		if (sm->Child && sm->Child->HasAnyVertexUserData())
			return true;
	}
	return false;
};

namespace
{
// the file lies in specified folder of the game, whatever the case of the names
bool starts_with_folder(std::string const &File, std::string_view const Folder)
{
	if (File.size() < Folder.size())
		return false;
	for (std::size_t i = 0; i < Folder.size(); ++i)
	{
		auto const character{File[i] == '\\' ? '/' : static_cast<char>(std::tolower(static_cast<unsigned char>(File[i])))};
		if (character != Folder[i])
			return false;
	}
	return true;
}
} // namespace

// set while a model whose geometry nobody needs in a test run without the assets is loaded (the low poly interior of a
// vehicle): it's read for its layout only, as the models of the scenery are
thread_local bool g_model_layout_only_request{false};

void TModel3d::LoadFromBinFile(std::string const &FileName, bool dynamic)
{ // wczytanie modelu z pliku binarnego
	WriteLog("Loading binary format 3d model data from \"" + FileName + "\"...", logtype::model);

	// a file damaged or cut short is told as a bad model and leaves none: the text model is read in its place, if there is one
	auto const read = [this, &FileName, dynamic](std::istream &File, std::string_view Finished) {
		uint32_t const type = sn_utils::ld_uint32(File);
		uint32_t const size = sn_utils::ld_uint32(File) - 8;
		if (type != MAKE_ID4('E', '3', 'D', '0'))
		{
			ErrorLog("Bad model: unknown main chunk in file \"" + FileName + "\"", logtype::model);
			return;
		}
		try
		{
			deserialize(File, size, dynamic);
			WriteLog(std::string{Finished} + " \"" + FileName + "\"", logtype::model);
		}
		catch (std::exception const &fault)
		{
			// besides the checks of deserialize(): sizes a file declares that pass them yet can't be made (bad_alloc, length_error)
			ErrorLog("Bad model: file \"" + FileName + "\" can't be read (" + fault.what() + ")", logtype::model);
			dropBinary();
		}
	};

	if (Global.test.skip_assets() && (g_model_layout_only_request || (false == dynamic && false == starts_with_folder(FileName, "dynamic/"))))
	{
		// a test run without the assets (test.noassets) takes of a model of the scenery what the simulation goes by: the
		// submodels, their names and transforms (the animated parts, the lights, the turntables). the chunks of the
		// geometry, most of the file, are passed over on the disk rather than read. a vehicle is read whole: the height of
		// its pantographs is measured off the geometry of their shoes (TSubModel::MaxY()), and a model of a vehicle set in
		// the scenery as decoration may be the one of a vehicle, whose instances share it
		m_layoutonly = true;
		std::ifstream file(FileName, std::ios::binary);
		if (false == file.is_open())
		{
			ErrorLog("Bad model: can't open file \"" + FileName + "\"", logtype::model);
			return;
		}
		read(file, "Finished loading the layout of 3d model");
		return;
	}

	// the file is read whole in one go and parsed from memory
	auto const filedata{read_whole_file(FileName)};
	e3d_memorybuffer buffer(filedata.data.get(), filedata.data.get() + filedata.size);
	std::istream file(&buffer);
	read(file, "Finished loading 3d model data from");
};

// what a binary file read part way left: the submodels read before the fault, their transforms and names
void TModel3d::dropBinary()
{
	// their flags are still as the file has them, and their indices share the place of the pointers: none of them owns anything
	for (auto i = 0; i < iSubModelsCount; ++i)
		Root[i].iFlags &= ~0x0200;
	delete[] Root;
	Root = nullptr;
	iSubModelsCount = 0;
	Matrices.clear();
	Textures.clear();
	Names.clear();
	m_vertexcount = 0;
	m_indexcount = 0;
}

TSubModel *TModel3d::AppendChildFromGeometry(std::string_view const name, const std::string &parent, const gfx::vertex_array &vertices, const gfx::index_array &indices)
{
	iFlags |= 0x0200;

	auto *sm = new TSubModel();
	sm->Parent = AddToNamed(parent.c_str(), sm);
	sm->m_geometry.vertex_count = static_cast<int>(vertices.size());
	sm->m_geometry.index_count = static_cast<int>(indices.size());
	sm->eType = GL_TRIANGLES;
	sm->pName = name;
	sm->m_material = GfxRenderer->Fetch_Material("colored");
	sm->fMatrix = new float4x4();
	sm->fMatrix->Identity();
	sm->iFlags |= 0x10;
	sm->iFlags |= 0x8000;
	sm->WillBeAnimated();
	if (vertices.empty())
		sm->iFlags &= ~0x3F;
	sm->Vertices = vertices;
	sm->Indices = indices;
	m_vertexcount += vertices.size();
	m_indexcount += indices.size();

	if (!Root)
		Root = sm;

	return sm;
}

void TModel3d::LoadFromTextFile(std::string const &FileName, bool dynamic)
{ // wczytanie submodelu z pliku tekstowego
	WriteLog("Loading text format 3d model data from \"" + FileName + "\"...", logtype::model);
	iFlags |= 0x0200; // wczytano z pliku tekstowego (właścicielami tablic są submodle)
	if (auto parsed{text_models_ahead::Take(FileName, dynamic)}; parsed != nullptr)
	{
		Adopt(*parsed);
	}
	else
	{
		cParser parser(FileName, cParser::buffer_FILE); // Ra: tu powinno być "models/"...
		ParseText(parser, dynamic);
	}
	// Ra: od wersji 334 przechylany jest cały model, a nie tylko pierwszy submodel
	// ale bujanie kabiny nadal używa bananów :( od 393 przywrócone, ale z dodatkowym warunkiem
	if ((Global.iConvertModels & 4) && dynamic && Root)
	{ // automatyczne banany czasem psuły przechylanie kabin...
		if (Root->NextGet()) // jeśli ma jakiekolwiek kolejne
		{ // dynamic musi mieć "banana", bo tylko pierwszy obiekt jest animowany, a następne nie
			auto *const banana{new TSubModel()}; // utworzenie pustego
			banana->ChildAdd(Root);
			Root = banana;
			++iSubModelsCount;
		}
		Root->WillBeAnimated(); // bo z tym jest dużo problemów
	}
}

std::unique_ptr<ParsedTextModel> TModel3d::ParseAhead(std::string const &File, bool const Dynamic)
{
	auto parsed{std::make_unique<ParsedTextModel>()};
	parsed->model = std::make_unique<TModel3d>();
	parsed->model->iFlags |= 0x0200;
	auto failed{false};
	{
		// ends before a failed model is dropped with its lines
		LogRecording const recording{&parsed->logs};
		parsed_ahead() = parsed.get();
		cParser::ReadAhead(true);
		try
		{
			cParser parser(File, cParser::buffer_FILE);
			parsed->model->ParseText(parser, Dynamic);
		}
		catch (std::exception const &)
		{
			failed = true;
		}
		cParser::ReadAhead(false);
		parsed_ahead() = nullptr;
	}
	if (failed)
		parsed.reset();
	return parsed;
}

void TModel3d::Adopt(ParsedTextModel &Parsed)
{
	std::span<RecordedLog const> const logs{Parsed.logs};
	std::size_t logged{0};
	for (auto const &material : Parsed.materials)
	{
		LogRecorded(logs.subspan(logged, material.logged - logged));
		logged = material.logged;
		material.submodel->FetchMaterial(material.name);
	}
	LogRecorded(logs.subspan(logged));
	auto &model{*Parsed.model};
	std::swap(Root, model.Root);
	iSubModelsCount += model.iSubModelsCount;
	m_indexcount += model.m_indexcount;
	m_vertexcount += model.m_vertexcount;
	m_lodboundsfound = false;
	state_changed();
}

std::string TModel3d::TextFileParsed(std::string const &Name, bool const TextFirst, bool const Ng3d)
{
	auto const textfile{FileCased(Name + ".t3d")};
	if (textfile.empty() || TextFirst)
		return textfile;
	auto const binaryfile{FileCased(Name + ".e3d")};
	if (false == binaryfile.empty())
		return {};
	if (auto const eu07mfile{Ng3d ? FileCased(Name + ".ng3d") : std::string{}}; (false == eu07mfile.empty()) && eu07m_up_to_date(eu07mfile, {binaryfile, textfile}))
		return {};
	return textfile;
}

void TModel3d::ParseText(cParser &parser, bool const dynamic)
{
	TSubModel *SubModel;
	std::string token = parser.getToken<std::string>();
	while (token != "" || parser.eof())
	{
		std::string parent;
		parser.getTokens(1, false); // nazwa submodelu nadrzędnego bez zmieny na małe
		parser >> parent;
		if (parent == "")
		{
			break;
		}
		SubModel = new TSubModel();
		SubModel->Parent = GetFromName(parent);

		{
			auto const [indexcount, vertexcount]{SubModel->Load(parser, dynamic)};
			m_indexcount += indexcount;
			m_vertexcount += vertexcount;
		}

		if (SubModel->Parent == nullptr && parent != "none")
			ErrorLog("Bad model: parent for sub-model \"" + SubModel->pName + "\" doesn't exist or is located later in the model data", logtype::model);
		AddTo(SubModel->Parent, SubModel);

		parser.getTokens();
		parser >> token;
	}
}

std::uint32_t TSubModel::VariantId(TSubModel const *Submodel)
{ // the seed is already well scattered, so the group is merely added to it. this way branches of one model
  // are guaranteed to land on different variants, as long as the pool holds at least as many entries as
  // the model has branches -- two containers carried by the same wagon won't come up with the same number
	return iVariantSeed + static_cast<std::uint32_t>(Submodel != nullptr ? Submodel->m_variantgroup : 0);
}

namespace
{
// two branches sitting no farther than this from each other are treated as one object.
// generous, a simplified lod mesh doesn't have to sit exactly where the detailed one does
float const variantgrouptolerance{0.25f};

// assigns provided variant group id to the submodel and all of its children
void mark_variant_group(TSubModel *Submodel, int const Group, bool const Includesiblings)
{
	while (Submodel != nullptr)
	{
		Submodel->m_variantgroup = Group;
		mark_variant_group(Submodel->ChildGet(), Group, true);
		if (false == Includesiblings)
		{
			break;
		}
		Submodel = Submodel->NextGet();
	}
}

// the corners of the bounds of the node of a submodel of a streamed model, in the space of the model
std::array<glm::vec3, 8> model_corners(TSubModel const &Submodel)
{
	float4x4 parentmatrix;
	Submodel.ParentMatrix(&parentmatrix);
	auto const transformationmatrix{glm::make_mat4(parentmatrix.readArray())};
	auto const &bounds{*Submodel.m_nodebounds};
	std::array<glm::vec3, 8> corners;
	for (std::size_t idx = 0; idx < corners.size(); ++idx)
	{
		glm::vec3 const corner{bounds[idx & 1].x, bounds[(idx >> 1) & 1].y, bounds[(idx >> 2) & 1].z};
		corners[idx] = glm::vec3{transformationmatrix * glm::vec4{corner, 1.f}};
	}
	return corners;
}

// expands provided bounding area to cover geometry carried by the submodel and all of its children
void accumulate_mesh_bounds(TSubModel const *Submodel, glm::vec3 &Minimum, glm::vec3 &Maximum, bool &Isempty, bool const Includesiblings)
{
	while (Submodel != nullptr)
	{
		if ((Submodel->m_nodebounds != nullptr) && (Submodel->m_geometry.handle != null_handle))
		{
			// a submodel of a streamed model, whose vertices may not be there: the corners of the bounds of its node
			for (auto const &corner : model_corners(*Submodel))
			{
				Minimum = glm::min(Minimum, corner);
				Maximum = glm::max(Maximum, corner);
			}
			Isempty = false;
		}
		else if (auto const &vertices{(Submodel->m_geometry.handle != null_handle ? GfxRenderer->Vertices(Submodel->m_geometry.handle) : Submodel->Vertices)};
		    false == vertices.empty())
		{
			// the transformation chain can still hold a rotation, so the vertices go through it
			// rather than get taken at their face value
			float4x4 parentmatrix;
			Submodel->ParentMatrix(&parentmatrix);
			auto const transformationmatrix{glm::make_mat4(parentmatrix.readArray())};
			for (auto const &vertex : vertices)
			{
				auto const position{glm::vec3{transformationmatrix * glm::vec4{vertex.position, 1}}};
				Minimum = glm::min(Minimum, position);
				Maximum = glm::max(Maximum, position);
			}
			Isempty = false;
		}
		accumulate_mesh_bounds(Submodel->Child, Minimum, Maximum, Isempty, true);
		if (false == Includesiblings)
		{
			break;
		}
		Submodel = Submodel->Next;
	}
}

// returns position of provided branch of the model, relative to the model root
glm::vec3 branch_position(TSubModel const *Branch)
{
	// the transformation chain is the cheap way to get there, as it doesn't touch the geometry,
	// which keeps this affordable even for models made of thousands of branches...
	auto const offset{Branch->offset()};
	if (glm::length2(offset) > variantgrouptolerance * variantgrouptolerance)
	{
		return offset;
	}
	// ...but it only tells us anything for branches which actually carry a transform. models loaded from
	// text format can have theirs baked into the vertices instead, which leaves the whole model piled up
	// at the origin and, without the fallback below, all of its branches in a single variant group.
	// NOTE: it's the centre of the bounding area we're after, and not the average vertex position offset()
	// would give us -- the latter drifts with vertex density, which puts each lod mesh of one object in
	// a group of its own and has the object change its texture variant as the lods get swapped
	glm::vec3 minimum{std::numeric_limits<float>::max()};
	glm::vec3 maximum{std::numeric_limits<float>::lowest()};
	bool isempty{true};
	accumulate_mesh_bounds(Branch, minimum, maximum, isempty, false);
	return (false == isempty ? (minimum + maximum) * 0.5f : offset);
}
} // namespace

void TModel3d::assign_variant_groups()
{ // each top level branch of the model gets a group id, which it passes down to all of its children.
  // for load models a branch is a single load chunk, and the group id is what makes two chunks of the same
  // model pick different texture variants, while keeping all parts of one chunk on the same variant.
  // the id comes from the position of the branch, not from its ordinal: lod variants of one object are
  // separate branches drawn in disjoint distance ranges, and grouping them by position is what keeps the
  // object on the same variant no matter which of them is currently on screen
	std::vector<glm::vec3> grouppositions; // position of each group, indexed by its id
	auto const groupid = [&grouppositions](TSubModel const *Branch) {
		auto const position{branch_position(Branch)};
		for (std::size_t index = 0; index < grouppositions.size(); ++index)
		{
			if (glm::length2(grouppositions[index] - position) < variantgrouptolerance * variantgrouptolerance)
			{
				return static_cast<int>(index);
			}
		}
		grouppositions.emplace_back(position);
		return static_cast<int>(grouppositions.size() - 1);
	};

	for (auto *trunk = Root; trunk != nullptr; trunk = trunk->NextGet())
	{
		// root level submodels are usually mere containers, but can carry geometry of their own
		trunk->m_variantgroup = groupid(trunk);
		for (auto *branch = trunk->ChildGet(); branch != nullptr; branch = branch->NextGet())
		{
			mark_variant_group(branch, groupid(branch), false);
		}
	}
}

// the bounding radius of a streamed model from the bounds of its nodes: the farthest corner of them from the origin of the model.
// TSubModel::create_geometry() takes it from the vertices, which a streamed model doesn't read at its load
void TModel3d::bounds_from_nodes()
{
	if (Root == nullptr)
	{
		return;
	}
	float squaredradius{0.f};
	for (int idx = 0; idx < iSubModelsCount; ++idx)
	{
		auto const &submodel{Root[idx]};
		if ((submodel.m_nodebounds == nullptr) || (submodel.m_geometry.handle == null_handle))
		{
			continue;
		}
		for (auto const &corner : model_corners(submodel))
		{
			squaredradius = std::max(squaredradius, glm::length2(corner));
		}
	}
	Root->m_boundingradius = std::max(Root->m_boundingradius, std::sqrt(squaredradius));
}

// the geometry of a streamed model loaded now and kept for good
void TModel3d::pin_geometry() const
{
	if (m_streamed && (m_geometrybank != null_handle))
	{
		GfxRenderer->Pin_Bank(m_geometrybank);
	}
}
namespace
{

// the binary copy of a text model: written under another name and given its own once the whole of it is there. a copy cut short
// (the disk full, the game stopped on the way) is so never taken for the model, which is read from the .e3d first: the text model
// stays to be read, and the copy is made again the next time. false if it couldn't be written
bool save_whole(TModel3d &Model, std::string const &FileName)
{
	auto const part{FileName + ".part"};
	std::error_code error;
	if (Model.SaveToBinFile(part))
	{
		std::filesystem::rename(part, FileName, error);
		if (!error)
		{
			return true;
		}
	}
	std::filesystem::remove(part, error);
	return false;
}

// the binary copy of a model the game made itself (a tree of TreeGenX), which nothing else can make again
void save_tree(TModel3d &Model, std::string const &FileName)
{
	if (false == save_whole(Model, FileName))
		ErrorLog("Bad file: the binary copy \"" + FileName + "\" couldn't be written, the text model stays in use", logtype::file);
}

} // namespace

void TModel3d::Init()
{ // obrócenie początkowe układu współrzędnych, dla
  // pojazdów wykonywane po analizie animacji
	if (iFlags & 0x8000)
		return; // operacje zostały już wykonane
	if (Root)
	{
		if (iFlags & 0x0200)
		{
			// jeśli wczytano z pliku tekstowego jest jakiś dziwny błąd,
			// że obkręcany ma być tylko ostatni submodel głównego łańcucha
			// argumet określa, czy wykonać pierwotny obrót
			Root->InitialRotate(true);
		}
		iFlags |= Root->FlagsCheck() | 0x8000; // flagi całego modelu
		if (m_streamed)
		{
			// the vertices of a streamed model aren't read at its load: its radius comes from the bounds of its nodes
			bounds_from_nodes();
		}
		else if (m_vertexcount)
		{
			if (m_geometrybank == null_handle)
			{
				m_geometrybank = GfxRenderer->Create_Bank();
			}
			std::size_t indexoffset = 0;
			std::size_t vertexoffset = 0;
			Root->create_geometry(indexoffset, vertexoffset, m_geometrybank);
		}
		// determine final bounding radius from the root-level siblings
		auto const *root{Root};
		while ((root = root->Next) != nullptr)
		{
			Root->m_boundingradius = std::max(Root->m_boundingradius, root->m_boundingradius);
		}

		assign_variant_groups();

		// the trees of TreeGenX (model/TreeGenXModels.cpp) are made by the game itself, as text: their binary copy is kept whatever
		// convertmodels says, so they're made and read as text only once. with treegenx.generate off the game writes nothing
		// of the trees on its own, their copy neither (convertmodels still makes it, as of any text model)
		if (auto const made_tree{Global.treegenx_generate && treegenx::is_tree(m_filename)}; made_tree && false == asBinary.empty())
		{
			save_tree(*this, asBinary);
			asBinary = "";
		}
		else if (Global.iConvertModels & 1 && false == asBinary.empty())
		{
			// a tree is written whole with treegenx.generate off too: a cut copy would be taken for it once it's on again,
			// and the text model deleted
			if (treegenx::is_tree(m_filename))
			{
				save_tree(*this, asBinary);
			}
			else
			{
				// a copy that can't be written (a folder of the game the player can't write to) is passed over, as it always was
				save_whole(*this, asBinary);
			}
			asBinary = ""; // zablokowanie powtórnego zapisu
		}
	}
	// check if the model contains particle emitters
	find_smoke_sources();
};

//-----------------------------------------------------------------------------
// 2012-02 funkcje do tworzenia terenu z E3D
//-----------------------------------------------------------------------------

int TModel3d::TerrainCount() const
{ // zliczanie kwadratów kilometrowych (główna
  // linia po Next) do tworznia tablicy
	int i = 0;
	TSubModel *r = Root;
	while (r)
	{
		r = r->NextGet();
		++i;
	}
	return i;
};
TSubModel *TModel3d::TerrainSquare(int n)
{ // pobieranie wskaźnika do submodelu (n)
	int i = 0;
	TSubModel *r = Root;
	while (i < n)
	{
		r = r->NextGet();
		++i;
	}
	r->UnFlagNext(); // blokowanie wyświetlania po Next głównej listy
	return r;
};
