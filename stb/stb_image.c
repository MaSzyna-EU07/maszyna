// only the formats the game and the editor read: png, jpg and bmp textures, tga (the colours of the rail materials, RailMaterials.cpp),
// the gif clips of the editor's tutorial (editorClips.cpp). the decoders of the other formats (psd, hdr, pic, pnm) aren't built: a
// file is decoded by what its content says it is, whatever its extension, so a texture named .png could reach any of them
#define STBI_ONLY_PNG
#define STBI_ONLY_JPEG
#define STBI_ONLY_BMP
#define STBI_ONLY_TGA
#define STBI_ONLY_GIF
#define STB_IMAGE_IMPLEMENTATION
#include "stb/stb_image.h"
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb/stb_image_write.h"
