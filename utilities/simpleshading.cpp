#include "stdafx.h"
#include "utilities/globalgraphics.h"

// gfx.shading simple turns off only what its shaders have no code for; everything else is set by its own keys
void GlobalGraphics::LimitToSimpleShading()
{
	if (false == gfxSimpleShading)
		return;
	gfx_ssr = 0;
	gfx_raytracing = false;
	gfx_contactshadows = 0;
	// the ambient occlusion goes on the finished image instead of into the light
	gfx_postfx_ao_lighting = false;
	gfx_cabprobe = 0;
	gfx_lights_shadows = 0;
}
