// what a draw of the insects (common/insects.vert) is given, for the vulkan 1.4 renderer: the push constants and the textures of the material set
#define INSTANCE_INDEX gl_InstanceIndex
// the parameters of the tile and of the frame in the push constants, as grass.vert has them
#define grass_tile pc.data[0]
#define grass_part pc.data[1]
#define grass_camera pc.data[2]
#define grass_wind pc.data[4]
// the butterflies of a tile or a place (the first instances), how far from the camera the insects are drawn (centimetres), and
// whether a place is drawn: data[0] its point relative to the camera and its number, data[1] the normal of the ground there
// and whether it's water, the camera at the origin
#define INSECT_BUTTERFLIES float(pc.flags)
#define INSECT_REACH (float(pc.pad1) * 0.01)
#define INSECT_PLACE (pc.pad0 != 0u)

layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 0) uniform sampler2D grass_heights; // heights of the grid points, R32F
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 1) uniform sampler2D grass_density; // densities of the kinds, RGBA8
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 2) uniform sampler2D grass_holes; // holes cut in the ground, R8
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 3) uniform sampler2D grass_kinds; // the table of the chunk (grass.vert)

vec4 grass_share;
vec4 grass_chunk;

void read_chunk()
{
	grass_share = texelFetch(grass_kinds, ivec2(0, 4), 0);
	grass_chunk = texelFetch(grass_kinds, ivec2(1, 4), 0);
}
