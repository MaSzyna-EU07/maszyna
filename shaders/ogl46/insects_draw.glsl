// what a draw of the insects (common/insects.vert) is given, for the opengl 4.6 renderer: loose uniforms
#define INSTANCE_INDEX gl_InstanceID
// the parameters of the tile, of the chunk and of the frame, at the locations grass.vert has them
layout(location = 0) uniform vec4 grass_tile;
layout(location = 1) uniform vec4 grass_part;
layout(location = 2) uniform vec4 grass_chunk;
layout(location = 3) uniform vec4 grass_camera;
layout(location = 5) uniform vec4 grass_wind;
// x: the butterflies of a tile or a place (the first instances), z: how far from the camera the insects are drawn, metres,
// w: 1 a place is drawn: grass_tile its point relative to the camera and its number, grass_part the normal of the ground there
// and whether it's water, the camera at the origin
layout(location = 24) uniform vec4 insects;
#define INSECT_BUTTERFLIES insects.x
#define INSECT_REACH insects.z
#define INSECT_PLACE (insects.w > 0.5)

layout(binding = 0) uniform sampler2D grass_heights; // heights of the grid points, R32F
layout(binding = 1) uniform sampler2D grass_density; // densities of the kinds, RGBA8
layout(binding = 2) uniform sampler2D grass_holes; // holes cut in the ground, R8

void read_chunk()
{
}
