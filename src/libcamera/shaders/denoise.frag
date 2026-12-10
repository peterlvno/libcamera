/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * denoise.frag - Edge-aware denoise of the debayered, gamma-encoded frame
 *
 * Luma: a 5x5 bilateral, tight in range, so fine grain goes and edges stay.
 * Chroma: a 5x5 bilateral at a 2-pixel stride (9x9 reach) weighted by luma
 * similarity, so colour blotches average out without bleeding across edges.
 * The result keeps the filtered luma and the filtered chroma.
 *
 * lumaSigma / chromaSigma are range tolerances in gamma-encoded units
 * (0 disables that part); the IPA raises them with sensor gain.
 */

#ifdef GL_ES
precision highp float;
#endif

uniform sampler2D tex;
uniform vec2 texel;
uniform float lumaSigma;
uniform float chromaSigma;

varying vec2 textureOut;

float luma(vec3 c)
{
	/* Symmetric in R and B, so it holds for both output orders. */
	return dot(c, vec3(0.25, 0.5, 0.25));
}

void main(void)
{
	vec3 c0 = texture2D(tex, textureOut).rgb;
	float y0 = luma(c0);

	float lumaInv = lumaSigma > 0.0 ? 0.5 / (lumaSigma * lumaSigma) : 0.0;
	float chromaInv = chromaSigma > 0.0 ? 0.5 / (chromaSigma * chromaSigma) : 0.0;

	vec3 sumL = vec3(0.0);
	float wL = 0.0;
	vec3 sumC = vec3(0.0);
	float wC = 0.0;

	for (int j = -2; j <= 2; j++) {
		for (int i = -2; i <= 2; i++) {
			vec2 o = vec2(float(i), float(j));
			float spatial = dot(o, o) / 4.5;

			vec3 s = texture2D(tex, textureOut + o * texel).rgb;
			float d = luma(s) - y0;
			float w = exp(-spatial - d * d * lumaInv);
			sumL += s * w;
			wL += w;

			vec3 s2 = texture2D(tex, textureOut + 2.0 * o * texel).rgb;
			float d2 = luma(s2) - y0;
			float w2 = exp(-spatial - d2 * d2 * chromaInv);
			sumC += s2 * w2;
			wC += w2;
		}
	}

	vec3 lumaPart = lumaSigma > 0.0 ? sumL / wL : c0;
	vec3 chromaPart = chromaSigma > 0.0 ? sumC / wC : c0;

	float y = luma(lumaPart);
	vec3 chroma = chromaPart - vec3(luma(chromaPart));
	gl_FragColor = vec4(clamp(vec3(y) + chroma, 0.0, 1.0), 1.0);
}
