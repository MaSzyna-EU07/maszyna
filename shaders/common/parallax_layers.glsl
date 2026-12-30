// how many layers of its depth the search of the parallax mapping needs: Layers, but no more than two for each pixel the whole Shift of
// the texture coordinates spans on the screen, as the steps between them would find the same texels over again. each step reads the
// heights with the anisotropic filter, so further off they were most of the cost of the ballast. 0: the shift is under half a pixel, so
// it can be left out. Dcoorddx, Dcoorddy: the gradients of the coordinates
float parallax_layers(float layers, vec2 shift, vec2 dcoorddx, vec2 dcoorddy)
{
	float pixels = length(shift) / max(max(length(dcoorddx), length(dcoorddy)), 1e-6);
	return (pixels < 0.5) ? 0.0 : min(layers, max(4.0, ceil(2.0 * pixels)));
}
