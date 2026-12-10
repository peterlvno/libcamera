/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * denoise.frag - Edge-aware denoise and sharpening of the debayered,
 * gamma-encoded frame
 *
 * Luma: a 5x5 bilateral, tight in range, so fine grain goes and edges stay.
 * Chroma: a 5x5 bilateral at a 2-pixel stride (9x9 reach) weighted by luma
 * similarity, so colour blotches average out without bleeding across edges.
 * The result keeps the filtered luma and the filtered chroma.
 *
 * lumaSigma / chromaSigma are range tolerances in gamma-encoded units
 * (0 disables that part); the IPA raises them with sensor gain.
 *
 * Sharpening: an unsharp mask on the (denoised) luma against a Gaussian blur
 * of the same 5x5 taps. Detail below sharpenThreshold is cored away so the
 * remaining noise isn't amplified, and the result is held within the 3x3
 * neighbourhood's luma range plus a small margin, so edges get no halos.
 */

#ifdef GL_ES
precision highp float;
#endif

uniform sampler2D tex;
uniform vec2 texel;
uniform float lumaSigma;
uniform float chromaSigma;
uniform float sharpenAmount;
uniform float sharpenThreshold;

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
	float sumB = 0.0;
	float wB = 0.0;
	float yMin = y0;
	float yMax = y0;

	for (int j = -2; j <= 2; j++) {
		for (int i = -2; i <= 2; i++) {
			vec2 o = vec2(float(i), float(j));
			float spatial = dot(o, o) / 4.5;

			vec3 s = texture2D(tex, textureOut + o * texel).rgb;
			float ys = luma(s);
			float d = ys - y0;
			float w = exp(-spatial - d * d * lumaInv);
			sumL += s * w;
			wL += w;

			float wb = exp(-spatial);
			sumB += ys * wb;
			wB += wb;
			if (abs(i) <= 1 && abs(j) <= 1) {
				yMin = min(yMin, ys);
				yMax = max(yMax, ys);
			}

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

	if (sharpenAmount > 0.0) {
		float detail = y - sumB / wB;
		detail = sign(detail) * max(abs(detail) - sharpenThreshold, 0.0);
		const float margin = 0.02;
		y = clamp(y + sharpenAmount * detail, yMin - margin, yMax + margin);
	}

	vec3 chroma = chromaPart - vec3(luma(chromaPart));
	gl_FragColor = vec4(clamp(vec3(y) + chroma, 0.0, 1.0), 1.0);
}
