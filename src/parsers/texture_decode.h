#pragma once

#include <cstdint>
#include <cstddef>
#include <string>
#include <vector>

namespace goldsrc {

// Decode palette-indexed pixels to RGBA. Index 255 is transparent when has_transparency is set.
inline void decode_palette_pixels(
	const uint8_t *pixel_data, const uint8_t *palette,
	size_t pixel_count, bool has_transparency,
	std::vector<uint8_t> &out_rgba) {

	out_rgba.resize(pixel_count * 4);
	for (size_t j = 0; j < pixel_count; j++) {
		uint8_t idx = pixel_data[j];
		uint8_t r = palette[idx * 3 + 0];
		uint8_t g = palette[idx * 3 + 1];
		uint8_t b = palette[idx * 3 + 2];

		if (has_transparency && idx == 255) {
			out_rgba[j * 4 + 0] = 0;
			out_rgba[j * 4 + 1] = 0;
			out_rgba[j * 4 + 2] = 0;
			out_rgba[j * 4 + 3] = 0;
		} else {
			out_rgba[j * 4 + 0] = r;
			out_rgba[j * 4 + 1] = g;
			out_rgba[j * 4 + 2] = b;
			out_rgba[j * 4 + 3] = 255;
		}
	}
}

// GoldSrc's underwater fog: a liquid texture (a '!' or "water" name) carries its fog colour in
// palette entry 3 and its density in entry 4's red byte. Any other texture has none.
struct LiquidFog {
	bool present = false;
	uint8_t r = 0, g = 0, b = 0, density = 0;
};

inline LiquidFog read_liquid_fog(const std::string &name, const uint8_t *palette) {
	LiquidFog fog;
	bool water = name.size() >= 5;
	for (size_t i = 0; water && i < 5; i++) {
		water = (name[i] | 0x20) == "water"[i];
	}
	if (!water && (name.empty() || name[0] != '!')) return fog;
	fog.present = true;
	fog.r = palette[9];
	fog.g = palette[10];
	fog.b = palette[11];
	fog.density = palette[12];
	return fog;
}

} // namespace goldsrc
