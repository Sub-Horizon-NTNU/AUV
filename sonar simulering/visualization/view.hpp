#pragma once

#include "layout.hpp"
#include "model.hpp"
#include "raylib.h"

#include <vector>

namespace viewer {

enum class SonarImageMode { Display, RawSweep, CorrectedSweep, Live, File, Map };

struct SonarTexture {
    Texture2D texture{};
    Shader shader{};
    int footprint_location{-1};
    int palette_location{-1};
    int tint_location{-1};
    unsigned revision{};
    bool front_only{};
    unsigned suppression{};
    std::bitset<400> measured;
    double range_m{};
    std::string sample_summary;
    bool native() const { return mode == SonarImageMode::Live || mode == SonarImageMode::File || mode == SonarImageMode::Map; }
    unsigned estimate_revision{};
    unsigned mission_headings{};
    double scan_reference{};
    Channel channel{Channel::Combined};
    SonarImageMode mode{SonarImageMode::Display};
    bool estimated_pool{};
    bool stacked{};
    bool history{};
    bool inverted{};
    NoiseFilter noise_filter{NoiseFilter::Off};
    bool near_filter{}, mute_hull{};
    double gain_db{};
    double dynamic_range_db{};
    // One byte per range sample, with a row per heading.
    std::vector<unsigned char> levels;
    // Original ping/bin for each reprojected cell. Empty for native polar images.
    std::vector<int> sources;
};
struct CameraInput {
    bool dragging{};
    int button{};
    Vector2 anchor{};
};
void update_camera_input(Model &model, const Layout &layout, CameraInput &input, Vector2 mouse);
void update_sonar_texture(const Model &model, SonarTexture &image,
                          SonarImageMode mode = SonarImageMode::Display);
void render_world(const Model &model, RenderTexture2D world, Font font);
void draw_interface(Model &model, RenderTexture2D world, const SonarTexture &sonar_image,
                    const SonarTexture *raw_comparison, Vector2 mouse, Font font, const Layout &layout,
                    const SonarTexture *map_scan);

} // namespace viewer
