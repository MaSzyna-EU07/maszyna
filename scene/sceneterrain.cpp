/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "scene/sceneterrain.h"

#include "scene/scene.h"
#include "rendering/renderer.h"
#include "rendering/nullrenderer.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "utilities/transparenthash.h"
#include "utilities/utilities.h"

#include <bit>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <stack>
#include <string_view>
#include <unordered_map>
#include <format>

/*
binary terrain file layout, all values little endian:

    uint32   file id ('EU07')
    uint32   format id ('BTF1')
    uint64   length of the source text file
    uint32   checksum (crc-32) of the source text file
    uint32   section size, uint32 cell size, uint32 number of sections along the side of the region
    uint32   material count
    uint32   section count
    uint64   vertex count
    material names, null-terminated
    section directory, per section:
        uint32 section index, uint64 offset of the section data in the file, uint32 size of the section data, float32 bounding radius of the section
    section data, per section:
        uint32   block id ('BTFS')
        uint32   section index
        uint32   shape count
        per shape:
            uint32   material index
            uint32   index of the section cell the shape is located in
            float64  squared minimum and maximum visibility range
            float32  x12 diffuse, ambient and specular colours
            float64  x3 centre, float32 bounding radius
            uint32   vertex count
            per vertex: float32 x3 position relative to the centre of the section, float32 x3 normal, float32 x2 texture coordinates

the shapes are the ones the scenery loader would put in the section cells for the same text. where the loader would merge them
further into section-wide pieces depends on the materials, which are known only at run time, so that part is left for loading.
*/

namespace scene
{

// defined along with the scenery loader code which filters out legacy switch trackbeds
extern std::vector<std::string> switchtrackbedtextures;

// data shared by the pieces of a binary terrain file put to use
struct terrain_source
{
	struct material
	{
		material_handle handle{null_handle};
		bool translucent{false};
		bool clamps{false}; // texture coordinates are kept off the edges of the texture
		bool clampt{false};
		bool skip{false}; // geometry using the material isn't loaded
	};
	std::string file;
	std::vector<material> materials;
	std::uint16_t reference{0}; // see terrain_file::reference_of()
};

namespace
{

std::uint32_t const EU07_FILEHEADER{MAKE_ID4('E', 'U', '0', '7')};
std::uint32_t const EU07_FILEVERSION_TERRAIN{MAKE_ID4('B', 'T', 'F', '2')};
std::uint32_t const EU07_TERRAINBLOCK{MAKE_ID4('B', 'T', 'F', 'S')};
std::size_t const EU07_TERRAINVERTEXSIZE{8 * sizeof(float)};

struct file_header
{
	std::uint64_t sourcesize{0};
	std::uint32_t sourcechecksum{0};
	std::uint32_t materialcount{0};
	std::uint32_t sectioncount{0};
	std::uint64_t vertexcount{0};
	std::uint64_t extraoffset{0};
	std::uint32_t extrasize{0};
};

// adds value to the data in the byte order of the file
template <typename Type_> void put(std::string &Output, Type_ Value)
{
	std::array<char, sizeof(Type_)> bytes;
	std::memcpy(bytes.data(), &Value, sizeof(Type_));
	if (std::endian::native != std::endian::little)
	{
		std::ranges::reverse(bytes);
	}
	Output.append(bytes.data(), sizeof(Type_));
}

// extracts values in the byte order of the file from a block of data, keeping track of its bounds
class data_reader
{
  public:
	data_reader(char const *Data, std::size_t const Size) : m_data(Data), m_size(Size) {}
	template <typename Type_> Type_ get()
	{
		Type_ value{};
		if (false == has(sizeof(Type_)))
		{
			m_good = false;
			m_position = m_size;
			return value;
		}
		std::array<char, sizeof(Type_)> bytes;
		std::memcpy(bytes.data(), m_data + m_position, sizeof(Type_));
		if (std::endian::native != std::endian::little)
		{
			std::ranges::reverse(bytes);
		}
		std::memcpy(&value, bytes.data(), sizeof(Type_));
		m_position += sizeof(Type_);
		return value;
	}
	std::string get_string()
	{
		std::string text;
		while (has(1) && m_data[m_position] != 0)
		{
			text += m_data[m_position++];
		}
		if (false == has(1))
		{
			m_good = false;
			return text;
		}
		++m_position; // terminator
		return text;
	}
	// extracts a series of values at once. NOTE: the caller is expected to check the data is there
	void get(float *Values, std::size_t const Count)
	{
		if (false == has(Count * sizeof(float)))
		{
			m_good = false;
			m_position = m_size;
			return;
		}
		if (std::endian::native == std::endian::little)
		{
			std::memcpy(Values, m_data + m_position, Count * sizeof(float));
			m_position += Count * sizeof(float);
		}
		else
		{
			for (std::size_t index{0}; index < Count; ++index)
			{
				Values[index] = get<float>();
			}
		}
	}
	void skip(std::size_t const Size)
	{
		if (false == has(Size))
		{
			m_good = false;
			m_position = m_size;
			return;
		}
		m_position += Size;
	}
	bool has(std::size_t const Size) const
	{
		return Size <= m_size - m_position;
	}
	bool good() const
	{
		return m_good;
	}

  private:
	char const *m_data;
	std::size_t m_size;
	std::size_t m_position{0};
	bool m_good{true};
};

// loads content of specified file into provided string. returns: true on success, false otherwise
bool read_file(std::string const &Filename, std::string &Data)
{
	std::ifstream input{Filename, std::ios::binary};
	if (input.fail())
	{
		return false;
	}
	auto const size{input.rdbuf()->pubseekoff(0, std::ios_base::end)};
	input.rdbuf()->pubseekoff(0, std::ios_base::beg);
	if (size < 0 || static_cast<std::uintmax_t>(size) >= Data.max_size())
	{
		return false;
	}
	Data.resize(static_cast<std::size_t>(size));
	input.read(Data.data(), static_cast<std::streamsize>(Data.size()));
	return static_cast<std::size_t>(std::max<std::streamsize>(0, input.gcount())) == Data.size();
}

// how much there is to read from the place the stream is at; nothing if it can't be read any more. the sizes a file gives are checked
// against it before memory is taken for them
std::size_t bytes_left(std::istream &Input)
{
	auto const position{Input.tellg()};
	if (position < std::istream::pos_type{0})
	{
		return 0;
	}
	Input.seekg(0, std::ios_base::end);
	auto const end{Input.tellg()};
	Input.seekg(position);
	return (end > position ? static_cast<std::size_t>(end - position) : 0);
}

// loads the fixed part of binary terrain file header. returns: true if the file can be used, false otherwise
bool read_header(std::istream &Input, file_header &Header)
{
	std::array<char, 60> bytes;
	Input.read(bytes.data(), bytes.size());
	if (Input.gcount() != static_cast<std::streamsize>(bytes.size()))
	{
		return false;
	}
	data_reader data{bytes.data(), bytes.size()};
	if (data.get<std::uint32_t>() != EU07_FILEHEADER || data.get<std::uint32_t>() != EU07_FILEVERSION_TERRAIN)
	{
		// wrong file type
		return false;
	}
	Header.sourcesize = data.get<std::uint64_t>();
	Header.sourcechecksum = data.get<std::uint32_t>();
	// the content is arranged for specific layout of the scene, and can't be used with any other
	if (data.get<std::uint32_t>() != static_cast<std::uint32_t>(EU07_SECTIONSIZE) || data.get<std::uint32_t>() != static_cast<std::uint32_t>(EU07_CELLSIZE) ||
	    data.get<std::uint32_t>() != static_cast<std::uint32_t>(EU07_REGIONSIDESECTIONCOUNT))
	{
		return false;
	}
	Header.materialcount = data.get<std::uint32_t>();
	Header.sectioncount = data.get<std::uint32_t>();
	Header.vertexcount = data.get<std::uint64_t>();
	Header.extraoffset = data.get<std::uint64_t>();
	Header.extrasize = data.get<std::uint32_t>();
	return data.good();
}

bool read_header(std::string const &Filename, file_header &Header)
{
	std::ifstream input{Filename, std::ios::binary};
	return (false == input.fail()) && read_header(input, Header);
}

// stand-in for the renderer used during conversion of text terrain. the conversion doesn't need
// anything of the materials but a way to tell them apart, so it goes by their names alone
class conversion_renderer : public null_renderer
{
  public:
	material_handle Fetch_Material(std::string const &Filename, bool const Loadnow = true) override
	{
		// the names are brought to the form the material manager would look them up by
		auto name{Filename};
		if (name.find("make:") != 0 && name.find("internal_src:") != 0)
		{
			if (contains(name, '|'))
			{
				name.erase(name.find('|'));
			}
			erase_extension(name);
			replace_slashes(name);
			erase_leading_slashes(name);
		}
		if (auto const lookup{m_lookup.find(name)}; lookup != m_lookup.end())
		{
			return lookup->second;
		}
		m_materials.emplace_back(std::make_unique<opengl_material>());
		m_materials.back()->name = name;
		m_names.emplace_back(name);
		m_lookup.try_emplace(name, static_cast<material_handle>(m_materials.size()));
		return static_cast<material_handle>(m_materials.size());
	}
	IMaterial const *Material(material_handle const Material) const override
	{
		return (Material > 0 && static_cast<std::size_t>(Material) <= m_materials.size() ? m_materials[Material - 1].get() : IMaterial::null_material());
	}
	// names of the materials, in the order of their handles, starting with handle 1
	std::vector<std::string> const &names() const
	{
		return m_names;
	}

  private:
	std::vector<std::unique_ptr<opengl_material>> m_materials;
	std::vector<std::string> m_names;
	std::unordered_map<std::string, material_handle, transparent_string_hash, std::equal_to<>> m_lookup;
};

// puts the stand-in renderer in place of the real one for as long as the object lives.
// the conversion is done by the code which loads scenery geometry from text, and that code asks the global renderer for the materials
class conversion_scope
{
  public:
	conversion_scope() : m_trackbeds(Global.CreateSwitchTrackbeds)
	{
		auto renderer{std::make_unique<conversion_renderer>()};
		m_materials = renderer.get();
		m_renderer = std::move(renderer);
		std::swap(GfxRenderer, m_renderer);
		// the binary file holds everything the text does. geometry of legacy switch trackbeds is filtered out on load, as that depends on the settings
		Global.CreateSwitchTrackbeds = false;
	}
	~conversion_scope()
	{
		std::swap(GfxRenderer, m_renderer);
		Global.CreateSwitchTrackbeds = m_trackbeds;
	}
	conversion_scope(conversion_scope const &) = delete;
	conversion_scope &operator=(conversion_scope const &) = delete;
	std::vector<std::string> const &materials() const
	{
		return m_materials->names();
	}

  private:
	std::unique_ptr<gfx_renderer> m_renderer;
	conversion_renderer *m_materials{nullptr};
	bool m_trackbeds;
};

// collects what the loader needs to know about the material with specified name
terrain_source::material fetch_material(std::string const &Name)
{
	terrain_source::material material;
	material.handle = GfxRenderer->Fetch_Material(Name);
	// the appearance is determined from the assigned diffuse texture, the same way it's done for the geometry loaded from text
	auto const texturehandle = material.handle != null_handle ? GfxRenderer->Material(material.handle)->GetTexture(0) : null_handle;
	auto const &texture = texturehandle ? GfxRenderer->Texture(texturehandle) : *ITexture::null_texture();
	material.clamps = texturehandle ? contains(texture.get_traits(), 's') : false;
	material.clampt = texturehandle ? contains(texture.get_traits(), 't') : false;
	material.translucent = (texturehandle != null_handle) && contains(texture.get_name(), '@') && (true == texture.get_has_alpha());
	if (Global.CreateSwitchTrackbeds)
	{
		// geometry with blacklisted texture, part of old switch trackbed
		auto const materialname{GfxRenderer->Material(material.handle)->GetName()};
		material.skip =
		    std::ranges::any_of(switchtrackbedtextures, [&](std::string const &Texture) { return contains(materialname, Texture); });
	}
	return material;
}

} // namespace

// calculates checksum (crc-32) of provided data
std::uint32_t terrain_file::checksum(char const *Data, std::size_t Size)
{
	// lookup for 8 bytes of input at a time
	static auto const tables{[]() {
		std::array<std::array<std::uint32_t, 256>, 8> lookup{};
		for (std::uint32_t index{0}; index < 256; ++index)
		{
			auto value{index};
			for (auto bit{0}; bit < 8; ++bit)
			{
				value = (value & 1 ? 0xEDB88320u ^ (value >> 1) : value >> 1);
			}
			lookup[0][index] = value;
		}
		for (std::uint32_t index{0}; index < 256; ++index)
		{
			for (std::size_t table{1}; table < lookup.size(); ++table)
			{
				lookup[table][index] = (lookup[table - 1][index] >> 8) ^ lookup[0][lookup[table - 1][index] & 0xFF];
			}
		}
		return lookup;
	}()};

	auto const *data{reinterpret_cast<unsigned char const *>(Data)};
	std::uint32_t crc{0xFFFFFFFFu};
	while (Size >= 8)
	{
		auto const low{crc ^ (static_cast<std::uint32_t>(data[0]) | (static_cast<std::uint32_t>(data[1]) << 8) | (static_cast<std::uint32_t>(data[2]) << 16) | (static_cast<std::uint32_t>(data[3]) << 24))};
		crc = tables[7][low & 0xFF] ^ tables[6][(low >> 8) & 0xFF] ^ tables[5][(low >> 16) & 0xFF] ^ tables[4][low >> 24] ^ tables[3][data[4]] ^ tables[2][data[5]] ^ tables[1][data[6]] ^ tables[0][data[7]];
		data += 8;
		Size -= 8;
	}
	while (Size-- > 0)
	{
		crc = tables[0][(crc ^ *data++) & 0xFF] ^ (crc >> 8);
	}
	return crc ^ 0xFFFFFFFFu;
}

namespace
{

// a text terrain file on its way to the binary format
struct conversion
{
	explicit conversion(std::string const &Text) : text(Text) {}

	std::string const &text;
	std::unique_ptr<basic_region> region{std::make_unique<basic_region>()}; // the geometry of the text
	std::string extra; // parts of the text meant for the editor
	std::vector<std::uint32_t> sections; // sections holding any geometry
	std::uint64_t shapecount{0};
	std::uint64_t vertexcount{0};
};

// lines of the text holding data of the editor
std::string editor_lines(std::string_view const Text)
{
	std::string extra;
	std::size_t begin{0};
	while (begin < Text.size())
	{
		auto end{Text.find('\n', begin)};
		end = (end == std::string::npos ? Text.size() : end + 1);
		if (auto const first{Text.find_first_not_of(" \t", begin)}; first < end && Text.compare(first, 3, "//$") == 0)
		{
			std::string line{Text.substr(first, end - first)};
			while (false == line.empty() && (line.back() == '\n' || line.back() == '\r'))
				line.pop_back();
			extra += line + "\n";
		}
		begin = end;
	}
	return extra;
}

// passes the sweep node starting at specified place of the text to the data of the editor, along with its offset
void convert_sweep(cParser &Input, std::size_t const Begin, scratch_data const &Scratchpad, conversion &Conversion)
{
	auto rest{Input.getToken<std::string>()};
	while (false == rest.empty() && rest != "endsweep")
		rest = Input.getToken<std::string>();
	auto const end{static_cast<std::size_t>(Input.TokenEnd())};
	auto const offset{Scratchpad.location.offset.empty() ? glm::dvec3{0.0} : Scratchpad.location.offset.top()};
	auto const placed{offset != glm::dvec3{0.0}};
	if (placed)
		Conversion.extra += std::format("origin {:f} {:f} {:f}\n", offset.x, offset.y, offset.z);
	Conversion.extra += Conversion.text.substr(Begin, end - Begin) + "\n";
	if (placed)
		Conversion.extra += "endorigin\n";
}

// takes in the node which starts with the token read last. returns: true on success, false otherwise
bool convert_node(cParser &Input, scratch_data &Scratchpad, conversion &Conversion, std::string &Message)
{
	auto const begin{static_cast<std::size_t>(Input.TokenBegin())};
	node_data nodedata;
	Input.getTokens(4);
	Input >> nodedata.range_max >> nodedata.range_min >> nodedata.name >> nodedata.type;
	if (nodedata.type == "sweep")
	{
		convert_sweep(Input, begin, Scratchpad, Conversion);
		return true;
	}
	if (nodedata.type != "triangles" && nodedata.type != "triangle_strip" && nodedata.type != "triangle_fan")
	{
		Message = std::format("node of type \"{}\" (line {}) can't be a part of binary terrain", nodedata.type, Input.Line());
		return false;
	}
	auto shape{shape_node().import_from(Input, nodedata)};
	// the shapes are all sent to the section cells, which groups them the way it'd be done for translucent geometry.
	// whether they can be merged into section-wide pieces instead is decided when the file is loaded, see the layout notes
	shape.translucent(true);
	Conversion.region->insert(shape, Scratchpad, true);
	return true;
}

// takes in the content of the text. returns: true on success, false if there's anything in it the binary terrain can't hold
bool convert_text(conversion &Conversion, std::string &Message)
{
	scratch_data scratchpad{};
	cParser input{Conversion.text, cParser::buffer_TEXT};
	// content of the files the text would include isn't covered by its checksum, so there can't be any
	input.expandIncludes = false;
	auto token{input.getToken<std::string>()};
	while (false == token.empty())
	{
		if (token == "node")
		{
			if (false == convert_node(input, scratchpad, Conversion, Message))
			{
				return false;
			}
		}
		else if (token == "origin")
		{
			glm::dvec3 offset;
			input.getTokens(3);
			input >> offset.x >> offset.y >> offset.z;
			scratchpad.location.offset.emplace(offset + (scratchpad.location.offset.empty() ? glm::dvec3() : scratchpad.location.offset.top()));
		}
		else if (token == "endorigin")
		{
			if (false == scratchpad.location.offset.empty())
			{
				scratchpad.location.offset.pop();
			}
		}
		else if (token == "rotate")
		{
			input.getTokens(3);
			input >> scratchpad.location.rotation.x >> scratchpad.location.rotation.y >> scratchpad.location.rotation.z;
		}
		else
		{
			Message = std::format("\"{}\" (line {}) can't be a part of binary terrain", token, input.Line());
			return false;
		}
		token = input.getToken<std::string>();
	}
	return true;
}

// finds the sections holding any geometry. returns: true on success, false if there's a section the file has no index for
bool list_sections(conversion &Conversion, std::string &Message)
{
	for (auto const &[key, section] : Conversion.region->all_sections())
	{
		if (false == classic_section(key))
		{
			// the indices of the file reach only as far as the classic square
			Message = "terrain beyond the square of +-250 km can't be a part of binary terrain";
			return false;
		}
		auto const index{classic_section_index(key)};
		if (std::ranges::any_of(section->m_cells, [](basic_cell const &Cell) { return false == Cell.m_shapestranslucent.empty(); }))
		{
			Conversion.sections.emplace_back(index);
		}
	}
	return true;
}

// adds data of a shape located in specified cell of the section with specified centre
void put_shape(std::string &Output, shape_node &Shape, std::size_t const Cell, glm::dvec3 const &Sectioncentre)
{
	auto const radius{Shape.radius()};
	auto const &shapedata{Shape.data()};
	put(Output, static_cast<std::uint32_t>(shapedata.material - 1));
	put(Output, static_cast<std::uint32_t>(Cell));
	put(Output, shapedata.rangesquared_min);
	put(Output, shapedata.rangesquared_max);
	for (auto const &colour : {shapedata.lighting.diffuse, shapedata.lighting.ambient, shapedata.lighting.specular})
	{
		put(Output, colour.r);
		put(Output, colour.g);
		put(Output, colour.b);
		put(Output, colour.a);
	}
	put(Output, shapedata.area.center.x);
	put(Output, shapedata.area.center.y);
	put(Output, shapedata.area.center.z);
	put(Output, radius);
	put(Output, static_cast<std::uint32_t>(shapedata.vertices.size()));
	for (auto const &vertex : shapedata.vertices)
	{
		glm::vec3 const position{vertex.position - Sectioncentre};
		put(Output, position.x);
		put(Output, position.y);
		put(Output, position.z);
		put(Output, vertex.normal.x);
		put(Output, vertex.normal.y);
		put(Output, vertex.normal.z);
		put(Output, vertex.texture.x);
		put(Output, vertex.texture.y);
	}
}

// adds data of specified section, keeping count of its shapes and their vertices
void put_section(std::string &Output, std::uint32_t const Sectionindex, basic_section &Section, conversion &Conversion)
{
	put(Output, EU07_TERRAINBLOCK);
	put(Output, Sectionindex);
	std::uint32_t sectionshapecount{0};
	for (auto const &cell : Section.m_cells)
	{
		sectionshapecount += static_cast<std::uint32_t>(cell.m_shapestranslucent.size());
	}
	put(Output, sectionshapecount);
	for (std::size_t cellindex{0}; cellindex < Section.m_cells.size(); ++cellindex)
	{
		for (auto &shape : Section.m_cells[cellindex].m_shapestranslucent)
		{
			put_shape(Output, shape, cellindex, Section.m_area.center);
			++Conversion.shapecount;
			Conversion.vertexcount += shape.data().vertices.size();
		}
	}
}

// gives up on the file being written. returns: false, for the caller to pass on
bool discard(std::ofstream &Output, std::string const &Filename)
{
	Output.close();
	std::error_code error;
	std::filesystem::remove(Filename, error);
	return false;
}

// stores what was taken in from the text in specified file. returns: true on success, false otherwise
bool write_content(conversion &Conversion, std::vector<std::string> const &Materials, std::string const &Filename, std::string &Message)
{
	std::ofstream output{Filename, std::ios::binary | std::ios::trunc};
	if (output.fail())
	{
		Message = "can't write to file \"" + Filename + "\"";
		return false;
	}

	std::string data;
	put(data, EU07_FILEHEADER);
	put(data, EU07_FILEVERSION_TERRAIN);
	put(data, static_cast<std::uint64_t>(Conversion.text.size()));
	put(data, terrain_file::checksum(Conversion.text.data(), Conversion.text.size()));
	put(data, static_cast<std::uint32_t>(EU07_SECTIONSIZE));
	put(data, static_cast<std::uint32_t>(EU07_CELLSIZE));
	put(data, static_cast<std::uint32_t>(EU07_REGIONSIDESECTIONCOUNT));
	put(data, static_cast<std::uint32_t>(Materials.size()));
	put(data, static_cast<std::uint32_t>(Conversion.sections.size()));
	auto const vertexcountposition{data.size()};
	put(data, Conversion.vertexcount); // filled in when the count is known
	auto const extraposition{data.size()};
	put(data, std::uint64_t{0});
	put(data, std::uint32_t{0});
	for (auto const &material : Materials)
	{
		data.append(material.c_str(), material.size() + 1);
	}
	auto const directoryposition{data.size()};
	// the directory is written once the section data is in place and its location known
	std::size_t const directoryentrysize{sizeof(std::uint32_t) + sizeof(std::uint64_t) + sizeof(std::uint32_t) + sizeof(float)};
	data.append(Conversion.sections.size() * directoryentrysize, '\0');
	output.write(data.data(), static_cast<std::streamsize>(data.size()));
	std::uint64_t offset{data.size()};

	std::string directory;
	for (auto const sectionindex : Conversion.sections)
	{
		auto *section{Conversion.region->find_section(classic_section_key(sectionindex))};
		data.clear();
		put_section(data, sectionindex, *section, Conversion);
		if (data.size() > std::numeric_limits<std::uint32_t>::max())
		{
			Message = "too much geometry in a single section of the scene";
			return discard(output, Filename);
		}
		output.write(data.data(), static_cast<std::streamsize>(data.size()));
		put(directory, sectionindex);
		put(directory, offset);
		put(directory, static_cast<std::uint32_t>(data.size()));
		put(directory, section->m_area.radius);
		offset += data.size();
	}
	output.write(Conversion.extra.data(), static_cast<std::streamsize>(Conversion.extra.size()));
	data.clear();
	put(data, offset);
	put(data, static_cast<std::uint32_t>(Conversion.extra.size()));
	output.seekp(static_cast<std::streamoff>(extraposition));
	output.write(data.data(), static_cast<std::streamsize>(data.size()));
	// fill in the parts left for later
	output.seekp(static_cast<std::streamoff>(directoryposition));
	output.write(directory.data(), static_cast<std::streamsize>(directory.size()));
	data.clear();
	put(data, Conversion.vertexcount);
	output.seekp(static_cast<std::streamoff>(vertexcountposition));
	output.write(data.data(), static_cast<std::streamsize>(data.size()));
	output.flush();
	if (output.fail())
	{
		Message = "can't write to file \"" + Filename + "\"";
		return discard(output, Filename);
	}
	return true;
}

} // namespace

// converts provided content of a text terrain file to binary format and stores it in specified file. returns: true on success, false otherwise
bool terrain_file::write(std::string const &Text, std::string const &Binaryfile, std::string &Message)
{
	conversion_scope const scope;
	conversion terrain{Text};
	terrain.extra = editor_lines(Text);
	if (false == convert_text(terrain, Message) || false == list_sections(terrain, Message))
	{
		return false;
	}

	auto const temporaryfile{Binaryfile + ".tmp"};
	if (false == write_content(terrain, scope.materials(), temporaryfile, Message))
	{
		return false;
	}
	// the finished file replaces the previous version in one go, so an interrupted conversion doesn't leave a broken one behind
	std::error_code error;
	std::filesystem::rename(temporaryfile, Binaryfile, error);
	if (error)
	{
		Message = "can't write to file \"" + Binaryfile + "\"";
		std::filesystem::remove(temporaryfile, error);
		return false;
	}

	Message = std::format("{} section(s), {} shape(s), {} triangle(s)", terrain.sections.size(), terrain.shapecount, terrain.vertexcount / 3);
	return true;
}

// converts specified text terrain file to binary format. returns: true on success, false otherwise
bool terrain_file::convert(std::string const &Textfile, std::string const &Binaryfile, std::string *Message)
{
	std::string message;
	std::string text;
	auto result{false};
	if (read_file(Textfile, text))
	{
		result = write(text, Binaryfile, message);
	}
	else
	{
		message = "can't read the file";
	}
	if (Message != nullptr)
	{
		*Message = message;
	}
	return result;
}

// makes sure binary version of specified text terrain file is in place and matches the text, as far as the settings ask for it
terrain_file::state terrain_file::prepare(std::string const &Textfile, std::string const &Binaryfile)
{
	file_header header;
	auto const binarypresent{read_header(Binaryfile, header)};

	std::error_code error;
	auto textsize{std::filesystem::file_size(Textfile, error)};
	std::string text;
	auto textloaded{false};
	if (error)
	{
		// with no text to check the binary file against it's taken as it is; with neither, the text of its stored file of the world
		// source (cParser::ReadStoredFiles()), if it has one
		if (binarypresent || false == cParser::ReadStored(Textfile, text))
		{
			return (binarypresent ? state::binary : state::missing);
		}
		textsize = text.size();
		textloaded = true;
	}

	// how far the check goes is up to the settings (file.binary.terrain.checksum): none at all, length of the text, or its length and checksum
	if (binarypresent && Global.file_binary_terrain_checksum <= 0)
	{
		return state::binary;
	}
	if (binarypresent && (header.sourcesize == textsize))
	{
		if (Global.file_binary_terrain_checksum == 1)
		{
			// NOTE: this takes a text changed without a change of its length for the one the binary file was made from
			return state::binary;
		}
		// the length is the same; the checksum tells whether the content is, too
		textloaded = read_file(Textfile, text);
		if (textloaded && (text.size() == header.sourcesize) && (checksum(text.data(), text.size()) == header.sourcechecksum))
		{
			return state::binary;
		}
	}
	if (false == textloaded && false == read_file(Textfile, text))
	{
		ErrorLog("Bad file: can't read terrain file \"" + Textfile + "\"");
		// NOTE: binary file which doesn't match the text isn't used, the scenery is expected to show what its files say
		return state::missing;
	}

	WriteLog("Terrain file \"" + Textfile + "\": " + (binarypresent ? "binary version doesn't match the text" : "no usable binary version found") + ", converting...");
	std::string message;
	if (write(text, Binaryfile, message))
	{
		WriteLog("Terrain file \"" + Textfile + "\": conversion done, " + message);
		return state::binary;
	}
	ErrorLog("Bad file: terrain file \"" + Textfile + "\" wasn't converted to binary format, " + message + ". The file will be loaded as text");
	if (binarypresent)
	{
		// the binary file left behind is of no use, and would be taken for the real thing if the text went missing
		std::filesystem::remove(Binaryfile, error);
	}
	return state::text;
}

std::string terrain_file::extra(std::string const &Binaryfile)
{
	std::ifstream input{Binaryfile, std::ios::binary};
	file_header header;
	if (input.fail() || false == read_header(input, header) || header.extrasize == 0)
	{
		return {};
	}
	input.seekg(static_cast<std::streamoff>(header.extraoffset));
	std::string text(std::min<std::size_t>(header.extrasize, bytes_left(input)), '\0');
	input.read(text.data(), static_cast<std::streamsize>(text.size()));
	if (static_cast<std::size_t>(std::max<std::streamsize>(0, input.gcount())) != header.extrasize)
	{
		ErrorLog("Bad file: \"" + Binaryfile + "\" is damaged, the editor data it holds can't be read");
		return {};
	}
	return text;
}

std::vector<terrain_reference> &terrain_file::references()
{
	static std::vector<terrain_reference> references;
	return references;
}

std::uint16_t terrain_file::reference_of(std::string const &File)
{
	auto file{File};
	replace_slashes(file);
	auto const &list{references()};
	for (std::size_t index{0}; index < list.size() && index < std::numeric_limits<std::uint16_t>::max(); ++index)
	{
		auto const base{Global.asCurrentSceneryPath + list[index].file};
		// the binary file of the scenery out of the classic square has an extension of its own (scene::binary_terrain_extension())
		if (file.ends_with(base + ".txtf") || file.ends_with(base + ".btf") || file.ends_with(base + scene::binary_terrain_extension()))
		{
			return static_cast<std::uint16_t>(index + 1);
		}
	}
	return 0;
}

namespace
{

// world position of a vertex of a shape placed with specified rotation and offset, the way basic_region::insert() does it
glm::dvec3 place_vertex(glm::dvec3 Position, glm::vec3 const &Rotation, glm::dvec3 const &Offset)
{
	if (Rotation != glm::vec3(0.f))
	{
		auto const rotation{glm::radians(glm::dvec3{Rotation})};
		Position = glm::rotateZ<double>(Position, rotation.z);
		Position = glm::rotateX<double>(Position, rotation.x);
		Position = glm::rotateY<double>(Position, rotation.y);
	}
	return Position + Offset;
}

// a node of the text: the triangles of it go to the visitor, anything else is skipped to its end
void visit_node_triangles(cParser &Input, terrain_file::triangle_visitor const &Visit, glm::vec3 const &Rotation, glm::dvec3 const &Offset, std::size_t &Count)
{
	node_data nodedata;
	Input.getTokens(4);
	Input >> nodedata.range_max >> nodedata.range_min >> nodedata.name >> nodedata.type;
	if (nodedata.type == "triangles" || nodedata.type == "triangle_strip" || nodedata.type == "triangle_fan")
	{
		auto const shape{shape_node().import_from(Input, nodedata)};
		auto const &data{shape.data()};
		auto const *material{GfxRenderer->Material(data.material)};
		auto const name{material != nullptr ? material->GetName() : std::string{}};
		for (std::size_t index{0}; index + 2 < data.vertices.size(); index += 3)
		{
			Visit(name, {place_vertex(data.vertices[index].position, Rotation, Offset), place_vertex(data.vertices[index + 1].position, Rotation, Offset),
			             place_vertex(data.vertices[index + 2].position, Rotation, Offset)});
			++Count;
		}
	}
	else
	{
		// anything else the file holds (the editor keeps sweeps there) is of no interest here
		auto const end{"end" + nodedata.type};
		auto rest{Input.getToken<std::string>()};
		while (false == rest.empty() && rest != end)
			rest = Input.getToken<std::string>();
	}
}

bool read_text_triangles(std::string const &Text, terrain_reference const &Reference, terrain_file::triangle_visitor const &Visit, std::string &Message)
{
	conversion_scope scope;
	std::stack<glm::dvec3> offsets;
	offsets.push(Reference.offset);
	auto rotation{Reference.rotation};
	std::size_t count{0};
	cParser input{Text, cParser::buffer_TEXT};
	input.expandIncludes = false;
	auto token{input.getToken<std::string>()};
	while (false == token.empty())
	{
		if (token == "node")
		{
			visit_node_triangles(input, Visit, rotation, offsets.top(), count);
		}
		else if (token == "origin")
		{
			glm::dvec3 offset;
			input.getTokens(3);
			input >> offset.x >> offset.y >> offset.z;
			offsets.push(offset + offsets.top());
		}
		else if (token == "endorigin")
		{
			if (offsets.size() > 1)
			{
				offsets.pop();
			}
		}
		else if (token == "rotate")
		{
			input.getTokens(3);
			input >> rotation.x >> rotation.y >> rotation.z;
		}
		token = input.getToken<std::string>();
	}
	Message = std::format("{} triangle(s)", count);
	return true;
}

// names of the materials, following the fixed part of the header. returns: true on success, false if there are fewer than there should be
bool read_materials(std::istream &Input, std::uint32_t const Count, std::vector<std::string> &Materials)
{
	for (std::uint32_t index{0}; index < Count; ++index)
	{
		std::string name;
		if (false == static_cast<bool>(std::getline(Input, name, '\0')))
		{
			return false;
		}
		Materials.emplace_back(std::move(name));
	}
	return true;
}

// goes through the triangles of a single shape. returns: true on success, false if the data is damaged
bool visit_shape(data_reader &Reader, std::vector<std::string> const &Materials, glm::dvec3 const &Centre, terrain_file::triangle_visitor const &Visit, std::size_t &Count)
{
	auto const materialindex{Reader.get<std::uint32_t>()};
	// cell, ranges, colours, centre and radius
	Reader.skip(sizeof(std::uint32_t) + 2 * sizeof(double) + 12 * sizeof(float) + 3 * sizeof(double) + sizeof(float));
	auto const vertexcount{Reader.get<std::uint32_t>()};
	if (false == Reader.good() || false == Reader.has(static_cast<std::size_t>(vertexcount) * EU07_TERRAINVERTEXSIZE) || materialindex >= Materials.size())
	{
		return false;
	}
	std::array<glm::dvec3, 3> triangle;
	for (std::uint32_t vertex{0}; vertex < vertexcount; ++vertex)
	{
		std::array<float, 8> values;
		Reader.get(values.data(), 8);
		triangle[vertex % 3] = Centre + glm::dvec3{values[0], values[1], values[2]};
		if (vertex % 3 == 2)
		{
			Visit(Materials[materialindex], triangle);
			++Count;
		}
	}
	return true;
}

// goes through the triangles of the section with specified index. returns: true on success, false if the data is damaged
bool visit_section(data_reader Reader, std::uint32_t const Sectionindex, std::vector<std::string> const &Materials, terrain_file::triangle_visitor const &Visit, std::size_t &Count)
{
	// the vertices are relative to the centre of their section, see attach()
	auto const column{static_cast<int>(Sectionindex % EU07_REGIONSIDESECTIONCOUNT)};
	auto const row{static_cast<int>(Sectionindex / EU07_REGIONSIDESECTIONCOUNT)};
	auto const centeroffset{-(EU07_REGIONSIDESECTIONCOUNT / 2 * EU07_SECTIONSIZE) + EU07_SECTIONSIZE / 2};
	glm::dvec3 const centre{static_cast<double>(centeroffset + column * EU07_SECTIONSIZE), 0.0, static_cast<double>(centeroffset + row * EU07_SECTIONSIZE)};
	if (Reader.get<std::uint32_t>() != EU07_TERRAINBLOCK)
	{
		return false;
	}
	Reader.get<std::uint32_t>(); // section index
	auto shapecount{Reader.get<std::uint32_t>()};
	while (shapecount-- > 0 && Reader.good())
	{
		if (false == visit_shape(Reader, Materials, centre, Visit, Count))
		{
			return false;
		}
	}
	return Reader.good();
}

bool read_binary_triangles(std::string const &Binaryfile, terrain_file::triangle_visitor const &Visit, std::string &Message)
{
	std::string content;
	if (false == read_file(Binaryfile, content))
	{
		Message = "can't read the file";
		return false;
	}
	std::istringstream stream{content};
	file_header header;
	if (false == read_header(stream, header))
	{
		Message = "the file is of either unrecognized type or version";
		return false;
	}
	std::vector<std::string> materials;
	if (false == read_materials(stream, header.materialcount, materials))
	{
		Message = "the file is damaged";
		return false;
	}
	auto const directorystart{static_cast<std::size_t>(stream.tellg())};
	std::size_t const entrysize{sizeof(std::uint32_t) + sizeof(std::uint64_t) + sizeof(std::uint32_t) + sizeof(float)};
	if (directorystart > content.size() || content.size() - directorystart < header.sectioncount * entrysize)
	{
		Message = "the file is damaged";
		return false;
	}
	data_reader directory{content.data() + directorystart, header.sectioncount * entrysize};
	std::size_t count{0};
	for (std::uint32_t entry{0}; entry < header.sectioncount; ++entry)
	{
		auto const sectionindex{directory.get<std::uint32_t>()};
		auto const offset{directory.get<std::uint64_t>()};
		auto const size{directory.get<std::uint32_t>()};
		directory.get<float>();
		if (false == directory.good() || sectionindex >= classic_section_count || offset > content.size() || content.size() - offset < size ||
		    false == visit_section(data_reader{content.data() + offset, size}, sectionindex, materials, Visit, count))
		{
			Message = "the file is damaged";
			return false;
		}
	}
	Message = std::format("{} triangle(s)", count);
	return true;
}

} // namespace

bool terrain_file::read_triangles(terrain_reference const &Reference, triangle_visitor const &Visit, std::string *Message, bool *Text)
{
	auto const textfile{Global.asCurrentSceneryPath + Reference.file + ".txtf"};
	auto const binaryfile{Global.asCurrentSceneryPath + Reference.file + binary_terrain_extension()};
	std::string message;
	auto result{false};
	std::string text;
	// not on the disk: the text of its stored file of the world source (cParser::ReadStoredFiles()), if it has one
	auto const fromtext{FileExists(textfile) || cParser::ReadStored(textfile, text)};
	if (fromtext)
	{
		result = (false == text.empty() || read_file(textfile, text)) && read_text_triangles(text, Reference, Visit, message);
		if (message.empty())
			message = "can't read the file";
	}
	else if (FileExists(binaryfile))
	{
		// the binary file holds the geometry where the text alone puts it; it stands in for files placed without offset or rotation only
		result = read_binary_triangles(binaryfile, Visit, message);
	}
	else
	{
		message = "the file is missing";
	}
	if (Message != nullptr)
		*Message = message;
	if (Text != nullptr)
		*Text = fromtext;
	return result;
}

// makes content of specified binary terrain file a part of provided region
bool terrain_file::attach(std::string const &Binaryfile, basic_region &Region, bool Deferred)
{
	std::ifstream input{Binaryfile, std::ios::binary};
	file_header header;
	if (input.fail() || false == read_header(input, header))
	{
		ErrorLog("Bad file: \"" + Binaryfile + "\" is of either unrecognized type or version");
		return false;
	}
	auto source{std::make_shared<terrain_source>()};
	source->file = Binaryfile;
	source->reference = reference_of(Binaryfile);
	// with fewer names than there should be the rest of the file was taken for them: none of it is a material, and there's nothing left
	// for the sections
	if (std::vector<std::string> names; read_materials(input, header.materialcount, names))
	{
		source->materials.reserve(names.size());
		std::ranges::transform(names, std::back_inserter(source->materials), fetch_material);
	}

	std::size_t const entrysize{sizeof(std::uint32_t) + sizeof(std::uint64_t) + sizeof(std::uint32_t) + sizeof(float)};
	std::string data(std::min(header.sectioncount * entrysize, bytes_left(input)), '\0');
	input.read(data.data(), static_cast<std::streamsize>(data.size()));
	data_reader reader{data.data(), static_cast<std::size_t>(std::max<std::streamsize>(0, input.gcount()))};

	std::uint32_t sectioncount{0};
	for (std::uint32_t index{0}; index < header.sectioncount && reader.good(); ++index)
	{
		auto const sectionindex{reader.get<std::uint32_t>()};
		terrain_block block;
		block.source = source;
		block.offset = reader.get<std::uint64_t>();
		block.size = reader.get<std::uint32_t>();
		auto const radius{reader.get<float>()};
		if (false == reader.good() || sectionindex >= classic_section_count)
		{
			break;
		}
		// location of the section follows from its index, see basic_region::section()
		auto const column{static_cast<int>(sectionindex % EU07_REGIONSIDESECTIONCOUNT)};
		auto const row{static_cast<int>(sectionindex / EU07_REGIONSIDESECTIONCOUNT)};
		auto const centeroffset{-(EU07_REGIONSIDESECTIONCOUNT / 2 * EU07_SECTIONSIZE) + EU07_SECTIONSIZE / 2};
		auto &section{Region.section(glm::dvec3{static_cast<double>(centeroffset + column * EU07_SECTIONSIZE), 0.0, static_cast<double>(centeroffset + row * EU07_SECTIONSIZE)})};
		// the section has to be seen as reaching as far as its geometry does, before that geometry is loaded
		section.m_area.radius = std::max(section.m_area.radius, radius);
		section.m_terrain.emplace_back(block);
		if (false == Deferred)
		{
			section.load_terrain();
		}
		++sectioncount;
	}
	if (false == reader.good() || sectioncount != header.sectioncount || source->materials.size() != header.materialcount)
	{
		ErrorLog("Bad file: \"" + Binaryfile + "\" is damaged, part of its content may be missing");
	}
	WriteLog(std::format("Terrain file \"{}\": {} section(s), {} triangle(s){}", Binaryfile, sectioncount, header.vertexcount / 3, Deferred ? ", loaded when needed" : ""));
	return true;
}

namespace
{

// loads specified piece of a binary terrain file into provided string. returns: true on success, false otherwise
bool read_block(terrain_block const &Block, std::string &Data)
{
	std::ifstream input{Block.source->file, std::ios::binary};
	input.seekg(static_cast<std::streamoff>(Block.offset));
	if (bytes_left(input) < Block.size)
	{
		return false;
	}
	Data.resize(Block.size);
	input.read(Data.data(), static_cast<std::streamsize>(Data.size()));
	return false == input.fail() && static_cast<std::size_t>(std::max<std::streamsize>(0, input.gcount())) == Data.size();
}

// visibility range, colours and bounding area of a shape
void read_properties(data_reader &Reader, shape_node::shapenode_data &Data)
{
	Data.rangesquared_min = Reader.get<double>();
	Data.rangesquared_max = Reader.get<double>();
	for (auto *colour : {&Data.lighting.diffuse, &Data.lighting.ambient, &Data.lighting.specular})
	{
		colour->r = Reader.get<float>();
		colour->g = Reader.get<float>();
		colour->b = Reader.get<float>();
		colour->a = Reader.get<float>();
	}
	Data.area.center.x = Reader.get<double>();
	Data.area.center.y = Reader.get<double>();
	Data.area.center.z = Reader.get<double>();
	Data.area.radius = Reader.get<float>();
}

// vertices of a shape using specified material, relative to the centre of its section. NOTE: the caller is expected to make room for them
void read_vertices(data_reader &Reader, terrain_source::material const &Material, glm::dvec3 const &Sectioncentre, std::vector<world_vertex> &Vertices)
{
	for (auto &vertex : Vertices)
	{
		std::array<float, 8> values;
		Reader.get(values.data(), 8);
		vertex.position = Sectioncentre + glm::dvec3{values[0], values[1], values[2]};
		vertex.normal = glm::vec3{values[3], values[4], values[5]};
		vertex.texture = glm::vec2{values[6], values[7]};
		// clamp texture coordinates if texture wrapping is off
		// NOTE: for the text this is done before a large triangle gets divided along the section borders, here it comes after.
		// the coordinates of the vertices added by the division can thus differ, by the clamp margin for a texture mapped the way clamping expects
		if (true == Material.clamps)
		{
			vertex.texture.s = std::clamp(vertex.texture.s, 0.001f, 0.999f);
		}
		if (true == Material.clampt)
		{
			vertex.texture.t = std::clamp(vertex.texture.t, 0.001f, 0.999f);
		}
	}
}

// adds the shape to specified list of the section or of its cell
void place_shape(basic_section const &Section, shape_node &Shape, std::vector<shape_node> &Shapes, glm::dvec3 const &Origin)
{
	Shape.origin(Origin);
	if (true == Section.m_geometrycreated)
	{
		// the section was put to use already, it won't prepare the geometry on its own
		Shape.create_geometry(Section.ShapeBank());
	}
	Shapes.emplace_back(std::move(Shape));
}

// adds the shape to a cell of the section, which is made to reach as far as the shape does
void place_in_cell(basic_section &Section, std::size_t const Cellindex, shape_node &Shape)
{
	auto const &shapedata{Shape.data()};
	auto &cell{Section.m_cells[Cellindex]};
	cell.m_active = true;
	cell.m_area.radius = std::max<float>(cell.m_area.radius, static_cast<float>(glm::length(cell.m_area.center - shapedata.area.center) + shapedata.area.radius));
	place_shape(Section, Shape, (shapedata.translucent ? cell.m_shapestranslucent : cell.m_shapesopaque), cell.m_area.center);
}

// makes the shape a part of the first of the shapes it can be merged with, or adds it to them if there's none
void merge_shape(std::vector<shape_node> &Shapes, shape_node &Shape)
{
	if (std::ranges::none_of(Shapes, [&Shape](shape_node &Target) { return Target.merge(Shape); }))
	{
		Shapes.emplace_back(std::move(Shape));
	}
}

} // namespace

// loads specified piece of a binary terrain file into provided section
void terrain_file::load(basic_section &Section, terrain_block const &Block)
{
	if (Block.source == nullptr)
	{
		return;
	}
	auto const &source{*Block.source};

	std::string data;
	if (false == read_block(Block, data))
	{
		ErrorLog("Bad file: failed to load terrain section from \"" + source.file + "\"");
		return;
	}
	data_reader reader{data.data(), data.size()};
	if (reader.get<std::uint32_t>() != EU07_TERRAINBLOCK)
	{
		// the file isn't what it was when its directory was read
		ErrorLog("Bad file: failed to load terrain section from \"" + source.file + "\", the file was changed");
		return;
	}
	reader.get<std::uint32_t>(); // section index
	auto shapecount{reader.get<std::uint32_t>()};

	// large pieces of opaque geometry are held by the section itself, merged by their appearance. see basic_section::insert()
	std::vector<shape_node> sectionshapes;

	while (shapecount-- > 0 && reader.good())
	{
		auto const materialindex{reader.get<std::uint32_t>()};
		auto const cellindex{reader.get<std::uint32_t>()};
		shape_node shape;
		auto &shapedata{shape.m_data};
		read_properties(reader, shapedata);
		auto const vertexcount{reader.get<std::uint32_t>()};
		if (false == reader.good() || false == reader.has(static_cast<std::size_t>(vertexcount) * EU07_TERRAINVERTEXSIZE) || materialindex >= source.materials.size() ||
		    cellindex >= Section.m_cells.size())
		{
			ErrorLog("Bad file: terrain section data in \"" + source.file + "\" is damaged");
			break;
		}
		auto const &material{source.materials[materialindex]};
		if (true == material.skip)
		{
			reader.skip(static_cast<std::size_t>(vertexcount) * EU07_TERRAINVERTEXSIZE);
			continue;
		}
		shapedata.material = material.handle;
		shapedata.translucent = material.translucent;
		shapedata.terrainfile = source.reference;
		shapedata.vertices.resize(vertexcount);
		read_vertices(reader, material, Section.m_area.center, shapedata.vertices);
		// a file written by an older build can hold the zero normals of its text
		fill_missing_normals(shapedata.vertices);

		if (true == shapedata.translucent || shapedata.rangesquared_max <= 90000.0 || shapedata.rangesquared_min > 0.0)
		{
			// small, translucent or not always visible shapes are placed in the sub-cells
			place_in_cell(Section, cellindex, shape);
		}
		else
		{
			merge_shape(sectionshapes, shape);
		}
	}
	for (auto &shape : sectionshapes)
	{
		place_shape(Section, shape, Section.m_shapes, Section.m_area.center);
	}
}

} // namespace scene

//---------------------------------------------------------------------------
