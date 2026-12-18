#pragma once

#include <algorithm>

namespace viewer {

struct Box {
    float x{};
    float y{};
    float width{};
    float height{};
};

struct Layout {
    float scale{};
    Box header;
    Box ray_panel;
    Box world;
    Box image_panel;
    Box image;
    Box transport;
    Box profile;
    Box inspector;
    Box configuration;
    Box footer;
};

// Native pixel rectangles, recomputed on resize. The sonar image remains square;
// the ray viewport changes aspect and has a matching native render target.
inline Layout calculate_layout(int width, int height, bool profile_open = false, bool hide_sonar = false) {
    const float w = static_cast<float>(width);
    const float h = static_cast<float>(height);
    const float scale = std::clamp(std::min(w / 1440.0F, h / 900.0F), 0.78F, 1.45F);
    const float margin = 16 * scale;
    const float gap = 12 * scale;
    const float header_h = 64 * scale;
    const float footer_h = 34 * scale;
    const float right_w = std::clamp(w * 0.34F, 400.0F, 500.0F);
    const float left_w = w - 2 * margin;
    const float available_h = h - header_h - footer_h - 2 * margin;
    const float transport_h = 195 * scale;
    const float profile_h = profile_open ? std::clamp(available_h * 0.24F, 140.0F, 250.0F) : 0;
    const float visual_h = available_h - transport_h - profile_h - (profile_open ? 2 : 1) * gap;
    const float half_w = (left_w - gap) / 2;
    const float top = header_h;
    const Box ray{margin, top, hide_sonar ? left_w : half_w, visual_h};
    const Box image_panel{margin + half_w + gap, top, half_w, visual_h};
    const float toolbar = 2 * std::max(25.0F, 29 * scale) + 20 * scale;
    const float image_top = toolbar + 22;
    const float image_size = std::min(half_w - 28 * scale, visual_h - image_top - 32 * scale);
    const Box image{image_panel.x + (half_w - image_size) / 2, image_panel.y + image_top,
                    image_size, image_size};
    const float right_x = w - margin - right_w;
    const float drawer_h = std::min(available_h, 490.0F);
    return {scale,
            {margin, margin, w - 2 * margin, header_h - margin},
            ray,
            {ray.x + 1, ray.y + toolbar, ray.width - 2, ray.height - toolbar - 32 * scale},
            hide_sonar ? Box{} : image_panel,
            hide_sonar ? Box{} : image,
            {margin, top + visual_h + gap, left_w, transport_h},
            {margin, top + visual_h + gap + transport_h + gap, left_w, profile_h},
            {right_x, top, right_w, drawer_h},
            {right_x, top, right_w, drawer_h},
            {margin, h - footer_h, w - 2 * margin, footer_h}};
}

} // namespace viewer
