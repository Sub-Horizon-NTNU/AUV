#include "view.hpp"
#include "sonar/robosub.hpp"
#include "guide.hpp"
#include "pool_coordinates.hpp"
#include "rlgl.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace viewer {
namespace {

constexpr Color background{13, 20, 30, 255};
constexpr Color panel{21, 32, 46, 255};
constexpr Color text{231, 239, 246, 255};
constexpr Color muted{161, 181, 200, 255};
constexpr Color cyan{74, 221, 230, 255};
constexpr Color amber{255, 192, 87, 255};
constexpr Color ghost{216, 147, 255, 255};
constexpr Color green{129, 228, 149, 255};

Color course_color(sonar::CoursePart part) {
    using Part = sonar::CoursePart;
    switch (part) {
    case Part::Gate:
    case Part::SlalomWhite: return WHITE;
    case Part::SlalomRed: return {255, 89, 85, 255};
    case Part::Path: return {255, 163, 45, 255};
    case Part::Recon: return {255, 118, 188, 255};
    case Part::Deploy: return {255, 202, 107, 255};
    case Part::Restore: return cyan;
    case Part::Pinger: return green;
    }
    return ghost;
}


constexpr char sonar_fragment_shader[] = R"glsl(#version 330
in vec2 fragTexCoord;
uniform sampler2D texture0;
uniform int rangeFootprint;
uniform vec3 stops[6];
uniform vec3 tint;
out vec4 finalColor;

void main() {
    // Sonar-local +X points up and +Y points left.
    vec2 local = vec2(1.0 - fragTexCoord.y * 2.0, 1.0 - fragTexCoord.x * 2.0);
    float radius = length(local);
    if (radius >= 1.0) {
        if (dot(tint,tint) > 0.0) discard;
        finalColor = vec4(13.0, 20.0, 30.0, 255.0) / 255.0;
        return;
    }

    ivec2 bins = textureSize(texture0, 0);
    const float tau = 6.283185307179586;
    float angle = local.x == 0.0 ? sign(local.y) * tau / 4.0 : atan(local.y, local.x);
    int heading = int(floor(mod(angle, tau) * float(bins.y) / tau + 0.5)) % bins.y;
    int bin = int(radius * float(bins.x));
    int last = min(bin + rangeFootprint, bins.x - 1);
    float level = 0.0;
    // Keep narrow peaks visible when several range samples share one screen pixel.
    for (int i = max(bin - rangeFootprint, 0); i <= last; ++i) {
        level = max(level, texelFetch(texture0, ivec2(i, heading), 0).r);
    }
    float t = level * 5.0;
    if (dot(tint,tint) > 0.0) {
        finalColor = vec4(level*tint,1.0);
        return;
    }
    int k = min(4, int(t));
    finalColor = vec4(mix(stops[k], stops[k + 1], t - float(k)), 1.0);
}
)glsl";

Box drawer_area(const Model &model, const Layout &layout) {
    if (model.display_open) {
        return {layout.ray_panel.x, layout.ray_panel.y,
                std::min(layout.configuration.width, layout.ray_panel.width),
                layout.configuration.height};
    }
    return layout.configuration;
}

std::string number(double value, int precision = 2) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(precision) << value;
    return stream.str();
}

std::string error_distance(std::optional<double> metres) {
    if (!metres) {
        return "--";
    }
    return *metres < 1 ? number(*metres * 100, 1) + " cm" : number(*metres, 2) + " m";
}

std::string rate(unsigned successes, unsigned total) {
    return total ? number(100.0 * successes / total, 1) + "%  (" +
                       std::to_string(successes) + "/" + std::to_string(total) + ")" : "--";
}

void label(Font font, const std::string &value, float x, float y, int size = 18,
           Color color = text) {
    DrawTextEx(font, value.c_str(), {x, y}, static_cast<float>(std::max(18, size)), 0.5F, color);
}

void wrapped(Font font, const std::string &value, float x, float y, float width, int size,
             Color color) {
    size = std::max(18, size);
    std::istringstream words(value);
    std::string word;
    std::string line;
    while (words >> word) {
        const std::string candidate = line.empty() ? word : line + ' ' + word;
        if (!line.empty() &&
            static_cast<float>(
                MeasureTextEx(font, candidate.c_str(), static_cast<float>(size), 0.5F).x) > width) {
            label(font, line, x, y, size, color);
            y += static_cast<float>(size + 5);
            line = word;
        } else {
            line = candidate;
        }
    }
    label(font, line, x, y, size, color);
}

// Resolve hover across all widgets before asking the OS to change cursor.
bool hand_cursor_requested{};

bool button(Font font, const char *caption, Rectangle area, Vector2 mouse, bool active = false) {
    const bool hovered = CheckCollisionPointRec(mouse, area);
    hand_cursor_requested |= hovered;
    const Color fill = hovered && IsMouseButtonDown(MOUSE_BUTTON_LEFT) ? Color{68, 99, 120, 255}
                       : active ? (hovered ? Color{37, 104, 116, 255} : Color{27, 81, 94, 255})
                       : hovered ? Color{56, 76, 99, 255} : Color{37, 51, 69, 255};
    DrawRectangleRounded(area, 0.36F, 5, fill);
    if (active || hovered) {
        DrawRectangleRoundedLinesEx(area, 0.36F, 5, 1, active ? cyan : muted);
    }
    float size = std::clamp(area.height * 0.68F, 16.0F, 23.0F);
    const float width = MeasureTextEx(font, caption, size, 0.5F).x;
    if (width > area.width - 8) size *= (area.width - 8) / width;
    const auto extent = MeasureTextEx(font, caption, size, 0.5F);
    DrawTextEx(font, caption, {area.x + (area.width - extent.x) / 2,
                              area.y + (area.height - size) / 2}, size, 0.5F,
               active ? Color{184, 251, 255, 255} : text);
    return hovered && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

double slider(Rectangle area, double value, Vector2 mouse, Color color) {
    DrawRectangleRounded({area.x, area.y + area.height / 2 - 2, area.width, 4}, 0.5F, 4,
                         Color{72, 91, 111, 255});
    DrawRectangleRec({area.x, area.y + area.height / 2 - 2,
                      static_cast<float>(value) * area.width, 4}, Fade(color, 0.8F));
    DrawCircleV({area.x + static_cast<float>(value) * area.width, area.y + area.height / 2}, 7,
                color);
    if (CheckCollisionPointRec(mouse, area) && IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
        return std::clamp(static_cast<double>((mouse.x - area.x) / area.width), 0.0, 1.0);
    }
    return value;
}

Color transport_color(Color color, double energy, bool enabled, double span_db = 60) {
    // Blending multiplies RGB by alpha. Split the display level between
    // them instead of unintentionally squaring the attenuation.
    const double level = !enabled      ? 1.0
                         : energy <= 0 ? 0.0
                                       : std::sqrt(std::clamp(1 + 10 * std::log10(energy) / span_db, 0.0, 1.0));
    color.r = static_cast<unsigned char>(color.r * level);
    color.g = static_cast<unsigned char>(color.g * level);
    color.b = static_cast<unsigned char>(color.b * level);
    color.a = static_cast<unsigned char>(color.a * level);
    return color;
}

Vector3 point(sonar::Vec3 value) {
    // Rotate from Z-up to Y-up without reflecting the horizontal plane.
    return {static_cast<float>(value.x), static_cast<float>(value.z), static_cast<float>(-value.y)};
}

void path3d(const sonar::Echo &echo, bool selected) {
    for (std::size_t index = 1; index < echo.path.size(); ++index) {
        const bool returning = index > echo.return_start_vertex;
        const Color color = selected
                                ? (returning ? amber : cyan)
                                : (returning ? Color{155, 109, 48, 170} : Color{40, 105, 116, 150});
        const auto start = point(echo.path[index - 1].position_m);
        const auto end = point(echo.path[index].position_m);
        DrawLine3D(start, end, color);
        if (selected) {
            const auto delta = echo.path[index].position_m - echo.path[index - 1].position_m;
            const double distance = sonar::length(delta);
            if (distance > 0.1) {
                const auto tip = echo.path[index - 1].position_m + delta * 0.7;
                const auto base = tip - delta * std::min(0.12, 0.15 / distance);
                DrawCylinderEx(point(base), point(tip), 0.025F, 0, 5, color);
            }
        }
    }
}

void arrow2d(Vector2 start, Vector2 end, Color color, float thickness = 2.0F) {
    const float dx = end.x - start.x;
    const float dy = end.y - start.y;
    const float distance = std::hypot(dx, dy);
    if (distance < 2.0F) {
        return;
    }
    const float ux = dx / distance;
    const float uy = dy / distance;
    const float head = std::min(9.0F, distance * 0.3F);
    DrawLineEx(start, end, thickness, color);
    DrawLineEx(end, {end.x - ux * head - uy * head * 0.5F, end.y - uy * head + ux * head * 0.5F},
               thickness, color);
    DrawLineEx(end, {end.x - ux * head + uy * head * 0.5F, end.y - uy * head - ux * head * 0.5F},
               thickness, color);
}

bool direction_sample(const WavefrontPoint &sample, const GeometricWavefront &front) {
    // A few vectors explain motion; never draw arrows on interpolated mesh seams.
    const unsigned h = sample.horizontal_index;
    const unsigned v = sample.vertical_index;
    return sample.ray_id < front.rays.size() &&
           h == front.horizontal_rays / 2 &&
           (v == 0 || v == front.vertical_rays / 4 || v == front.vertical_rays / 2 ||
            v == 3 * front.vertical_rays / 4 || v + 1 == front.vertical_rays);
}

// Both projections draw the same fan. Links carry the mesh, so only isolated
// samples need dots. Raylib's DrawPoint3D is a 0.1-unit line along world Z.
template <typename Line, typename Dot, typename Arrow>
void draw_fronts(const Model &model, double pixel_m, Line line, Dot dot, Arrow arrow) {
    std::vector<unsigned char> linked;
    const auto draw = [&](const GeometricWavefront &geometry, double age, bool trailing,
                          FrontTraceCache *cache) {
        if (age < 0) return;
        auto &frame = model.front_scratch;
        geometry.sample_into(age, frame, model.simulation_window_ms / 1000,
                             model.show_diffuse && !trailing, cache,
                             !model.full_diffuse && model.emitted_fronts.size() > 3);
        for (const auto &sample : frame.diffuse) {
            // Show energy per unit of normalized solid angle, so changing
            // the directional sample count does not change apparent brightness.
            const auto level = transport_color(green, sample.relative_energy * diffuse_directions,
                                               model.transport_fade, 90);
            if (level.a) dot(sample.position_m, Color{green.r, green.g, green.b, level.a});
        }
        linked.assign(frame.points.size(), 0);
        const auto tint = [&](bool reflected, double energy) {
            Color color = reflected ? amber : cyan;
            if (trailing) color.a = 90;
            return transport_color(color, energy, model.transport_fade);
        };
        for (const auto &[a, b] : frame.links) {
            const auto &first = frame.points[a];
            const auto &last = frame.points[b];
            linked[a] = linked[b] = 1;
            // A chord ending at the first wall is still incident on the way in.
            const Color color = tint(first.segment_index && last.segment_index,
                                     std::min(first.relative_energy, last.relative_energy));
            if (color.a) line(first.position_m, last.position_m, color);
        }
        for (std::size_t i = 0; i < frame.points.size(); ++i) {
            const auto &p = frame.points[i];
            const bool vector = !trailing && direction_sample(p, geometry);
            if (linked[i] && !vector) continue;
            const Color color = tint(p.segment_index != 0, p.relative_energy);
            if (!color.a) continue;
            if (!linked[i]) dot(p.position_m, color);
            if (!vector || p.relative_energy <= 0) continue;
            const auto hit = sonar::next_contact(p.position_m, p.direction, geometry.pool, geometry.boxes);
            const double length = std::min(16 * pixel_m, hit.distance_m);
            if (length > 2 * pixel_m) {
                arrow(p.position_m, p.position_m + p.direction * length, color);
            }
        }
    };
    const double width = model.config.settings.transmit_duration_us * 1e-6;
    const auto pulse = [&](const GeometricWavefront &geometry, double age, FrontTraceCache *cache) {
        if (width * geometry.sound_speed_m_s > pixel_m) draw(geometry, age - width, true, cache);
        draw(geometry, age, false, cache);
    };
    if (model.emitted_fronts.empty() && !model.mission.active()) {
        pulse(model.wavefront, model.playback_time_s(), &model.front_cache);
    } else {
        for (const auto &emission : model.emitted_fronts)
            pulse(emission.geometry, emission.age_s, &emission.cache);
    }
}

void draw_world3d(const Model &model, RenderTexture2D target, Font font) {
    const auto ray_config = model.ray_config();
    const auto tx = ray_config.pose.position_m;
    BeginTextureMode(target);
    ClearBackground(background);
    const auto &pool = model.config.pool;
    const bool closeup = model.vehicle_camera && model.config.auv_body;
    const float marker_scale = closeup ? 2.0F :
        static_cast<float>(std::max({pool.length_m, pool.width_m, pool.depth_m}));
    // Keep the physical pool legible; apparent echoes may extend beyond the viewport.
    const float extent = marker_scale;
    const Vector3 pool_center = point({pool.length_m / 2, pool.width_m / 2, pool.depth_m / 2});
    const Vector3 center = closeup ? point(tx -
        sonar::Vec3{0,0,model.config.mount_height_m + 0.08}) : pool_center;
    const float azimuth = (model.sonar_aligned ?
        180.F-static_cast<float>(ray_config.pose.yaw_deg)+model.orbit_deg-35.F : model.orbit_deg) * DEG2RAD;
    const float elevation = model.camera_pitch_deg * DEG2RAD;
    const float distance = extent * 1.55F * model.camera_zoom;
    Camera3D camera{};
    camera.position = {center.x + std::cos(azimuth) * std::cos(elevation) * distance,
                       center.y + std::sin(elevation) * distance,
                       center.z + std::sin(azimuth) * std::cos(elevation) * distance};
    camera.target = center;
    camera.up = {0, 1, 0};
    camera.fovy = 43;
    camera.projection = CAMERA_PERSPECTIVE;
    BeginMode3D(camera);
    DrawCube({pool_center.x, 0, pool_center.z}, static_cast<float>(pool.length_m), 0.01F,
             static_cast<float>(pool.width_m), Color{30, 49, 64, 255});
    DrawCubeWires(pool_center, static_cast<float>(pool.length_m), static_cast<float>(pool.depth_m),
                  static_cast<float>(pool.width_m), Color{110, 145, 168, 255});
    if (model.config.obstacle_count || model.config.pool_fixture || model.config.auv_body) {
        const auto boxes = sonar::scene_boxes(ray_config);
        for (std::size_t index = 0; index < boxes.size(); ++index) {
            const bool fixture = index >= model.config.obstacle_count;
            const auto &box = boxes[index];
            auto size = point(box.max_m - box.min_m);
            size.z = -size.z;
            const auto box_center = point((box.min_m + box.max_m) * 0.5);
            const bool hull = sonar::is_hull(model.config, static_cast<unsigned>(index + 1));
            const bool course_part = !fixture && sonar::is_robosub(model.config.varied_obstacles);
            const auto fill = course_part ? course_color(sonar::robosub_course(model.config.varied_obstacles).parts[index]) :
                              hull ? Color{83, 107, 131, 255} :
                              fixture ? Color{44, 82, 91, 255} : Color{70, 56, 84, 255};
            const auto wire = course_part ? fill : hull ? WHITE : fixture ? cyan :
                (model.route_pattern == RoutePattern::ObjectOrbit && model.orbit_object == index + 1)
                    ? amber : ghost;
            if (box.shape == sonar::ObstacleShape::Prism) {
                const sonar::Vec3 up{0, 0, box.max_m.z - box.min_m.z};
                for (std::size_t i = 0; i < box.rim.size(); ++i) {
                    const auto a = box.rim[i], b = box.rim[(i + 1) % box.rim.size()];
                    DrawTriangle3D(point(a), point(b), point(b + up), fill);
                    DrawTriangle3D(point(a), point(b + up), point(a + up), fill);
                    if (i > 0 && i + 1 < box.rim.size()) {
                        DrawTriangle3D(point(box.rim.front()), point(b), point(a), fill);
                        DrawTriangle3D(point(box.rim.front() + up), point(a + up), point(b + up), fill);
                    }
                    DrawLine3D(point(a), point(b), wire);
                    DrawLine3D(point(a + up), point(b + up), wire);
                    DrawLine3D(point(a), point(a + up), wire);
                }
            } else if (box.shape == sonar::ObstacleShape::Sphere) {
                DrawSphere(box_center, size.x / 2, fill);
                DrawSphereWires(box_center, size.x / 2, 8, 12, wire);
            } else if (box.shape == sonar::ObstacleShape::Cylinder) {
                const auto bottom = point({(box.min_m.x + box.max_m.x) / 2,
                                           (box.min_m.y + box.max_m.y) / 2, box.min_m.z});
                DrawCylinderEx(bottom, {bottom.x, bottom.y + size.y, bottom.z},
                               size.x / 2, size.x / 2, 24, fill);
                DrawCylinderWiresEx(bottom, {bottom.x, bottom.y + size.y, bottom.z},
                                    size.x / 2, size.x / 2, 12, wire);
            } else {
                rlPushMatrix();
                rlTranslatef(box_center.x, box_center.y, box_center.z);
                rlRotatef(static_cast<float>(std::atan2(box.yaw_sin, box.yaw_cos) * RAD2DEG), 0, 1, 0);
                DrawCube({}, size.x, size.y, size.z, fill);
                DrawCubeWires({}, size.x, size.y, size.z, wire);
                rlPopMatrix();
            }
        }
    }
    const Vector3 surface_center{pool_center.x, static_cast<float>(pool.depth_m), pool_center.z};
    DrawCubeWires(surface_center, static_cast<float>(pool.length_m), 0.001F,
                  static_cast<float>(pool.width_m), Color{49, 125, 153, 255});
    if (model.route_playing || !model.navigation_trail.empty()) {
        for (unsigned index = 0; index < Model::route_steps; index += 2) {
            DrawLine3D(point(model.route_waypoint(index)), point(model.route_waypoint(index + 1)),
                       muted);
        }
        for (std::size_t i = 1; i < model.navigation_trail.size(); ++i) {
            const auto &a = model.navigation_trail[i - 1];
            const auto &b = model.navigation_trail[i];
            DrawLine3D(point(a.actual), point(b.actual), cyan);
            DrawLine3D(point(a.estimated), point(b.estimated), amber);
        }
    }
    if (!model.wavefront_mode && model.all_returns) {
        for (std::size_t index = 0; index < model.ping.echoes.size(); ++index) {
            const auto &arrival = model.ping.echoes[index];
            if (model.received_route(arrival)) {
                path3d(arrival, index == model.selected);
                if (model.playback_time_s() < arrival.travel_time_s) {
                    const double fraction = model.route_fraction(arrival);
                    DrawSphereEx(
                        point(path_position(arrival, fraction)), marker_scale * 0.008F, 4, 4,
                        transport_color(fraction <= return_fraction(arrival) ? cyan : amber,
                                        route_transport_energy(model.config, arrival, fraction),
                                        model.transport_fade));
                }
            }
        }
    }
    if (model.show_particle_markers) {
        for (const auto &particle : model.particles) {
            DrawPoint3D(point(particle), Color{66, 106, 80, 255});
        }
    }
    if (model.config.auv_body) {
        auto mount = tx;
        mount.z -= model.config.mount_height_m;
        DrawCylinderEx(point(mount), point(tx), 0.026F, 0.026F, 16, muted);
    }
    DrawSphere(point(tx), model.config.auv_body ? 0.045F : marker_scale * 0.018F, cyan);
    DrawSphereWires(point(tx),
                    static_cast<float>(model.config.settings.receiver_radius_m), 8, 8, green);
    if (const auto *echo = model.echo();
        echo && !model.wavefront_mode && (!model.all_returns || model.received_route(*echo))) {
        if (!model.all_returns) {
            path3d(*echo, true);
        }
        const auto terminal = echo->path[echo->return_start_vertex].position_m;
        DrawSphereWires(point(terminal), marker_scale * 0.025F, 8, 8, amber);
        const auto apparent = apparent_position(*echo);
        DrawLine3D(point(echo->path.front().position_m), point(apparent), Color{110, 72, 132, 255});
        DrawSphereWires(point(apparent), marker_scale * 0.025F, 8, 8, ghost);
        DrawSphere(point(path_position(*echo, model.route_fraction(*echo))), marker_scale * 0.018F,
                   transport_color(
                       model.route_fraction(*echo) <= return_fraction(*echo) ? cyan : amber,
                       route_transport_energy(model.config, *echo, model.route_fraction(*echo)),
                       model.transport_fade));
    }
    if (model.wavefront_mode) {
        const double pixel_m = 2.0 * distance * std::tan(camera.fovy * DEG2RAD / 2) / target.texture.height;
        const sonar::Vec3 right{std::sin(azimuth), -std::cos(azimuth), 0};
        // Transparent fronts should not occlude later arrivals or each other.
        rlDrawRenderBatchActive();
        rlDisableDepthMask();
        draw_fronts(model, pixel_m,
            [](auto a, auto b, Color color) { DrawLine3D(point(a), point(b), color); },
            [&](auto p, Color color) {
                const auto offset = right * pixel_m;
                DrawLine3D(point(p - offset), point(p + offset), color);
            },
            [](auto a, auto b, Color color) {
                DrawLine3D(point(a), point(b), color);
                const auto delta = b - a;
                DrawCylinderEx(point(b - delta * 0.3), point(b),
                               static_cast<float>(sonar::length(delta) * 0.11), 0, 6, color);
            });
        rlDrawRenderBatchActive();
        rlEnableDepthMask();
    }
    EndMode3D();
    // A screen-anchored triad shows the posed SONAR axes, not the pool axes.
    const Vector2 origin{72, 72};
    const sonar::Vec3 axes[]{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const Color colors[]{RED, GREEN, BLUE};
    const char *names[]{"+X", "+Y", "+Z"};
    for (unsigned index = 0; index < 3; ++index) {
        const auto endpoint = point(tx + pose_direction(ray_config.pose, axes[index]) * extent * 0.2);
        const auto base = GetWorldToScreenEx(point(tx), camera,
                                             target.texture.width, target.texture.height);
        const auto projected =
            GetWorldToScreenEx(endpoint, camera, target.texture.width, target.texture.height);
        const float dx = projected.x - base.x;
        const float dy = projected.y - base.y;
        const float magnitude = std::hypot(dx, dy);
        if (magnitude > 1e-4F) {
            const Vector2 end{origin.x + dx / magnitude * 34, origin.y + dy / magnitude * 34};
            arrow2d(origin, end, colors[index]);
            label(font, names[index], end.x + 4, end.y - 8, 16, colors[index]);
        }
    }
    label(font, "SONAR axes / TX + RX", 14, 12, 16, muted);
    EndTextureMode();
}

constexpr Color planner_red{255, 114, 108, 255};

template<class Project>
void draw_mapped_edges(const Model &model, Project project) {
    if (!model.show_outlines) return;
    const auto &history = model.mission.outlines;
    for (std::size_t k = 0; k < history.size(); ++k) {
        const bool fresh = k + 1 == history.size();
        for (const auto &outline : history[k]) {
            if (fresh) {
                for (const auto &span : outline.shadows)
                    DrawLineEx(project(span[0]), project(span[1]), 1.5F, Fade(ghost,0.6F));
            }
            for (std::size_t j = 1; j < outline.edge.size(); ++j) {
                const auto a = project(outline.edge[j-1]), b = project(outline.edge[j]);
                DrawLineEx(a,b,fresh ? 2.6F : 1.5F, fresh ? WHITE : Fade(WHITE,0.32F));
            }
            if (fresh && outline.shadows.size() >= 2)
                DrawCircleLinesV(project(outline.centre), 4, ghost);
        }
    }
    if (history.empty()) return;
    for (const auto &track : model.object_tracks) {
        if (!track.confirmed(model.object_threshold)) continue;
        const auto p = project(PointXY{track.center_xy_m[0]+model.config.pool.length_m/2,
                                       track.center_xy_m[1]+model.config.pool.width_m/2});
        DrawRectangleLinesEx({p.x-5,p.y-5,10,10}, 1.5F, cyan);
    }
}

// Additive channels share the same native nearest-bin lookup as Raw.
void add_echo_layer(const SonarTexture &image, Vector2 centre, float radius, float rotation, Vector3 tint) {
    const int footprint = 0;
    BeginBlendMode(BLEND_ADDITIVE);
    BeginShaderMode(image.shader);
    SetShaderValue(image.shader,image.footprint_location,&footprint,SHADER_UNIFORM_INT);
    SetShaderValue(image.shader,image.tint_location,&tint,SHADER_UNIFORM_VEC3);
    DrawTexturePro(image.texture,{0,0,float(image.texture.width),float(image.texture.height)},
                   {centre.x,centre.y,2*radius,2*radius},{radius,radius},rotation,WHITE);
    EndShaderMode();
    EndBlendMode();
}

template<class Project>
void draw_course_reference(const Model &model, Project project, float scale) {
    // Render only. The planner and detectors have no access to this layer.
    if (!model.map_truth) return;
    const auto &course = sonar::robosub_course(model.config.varied_obstacles,model.config.course_seed);
    for (const auto &box : course.solids) {
        const auto centre = (box.max_m+box.min_m)*0.5, r = box.max_m-centre;
        if (box.shape == sonar::ObstacleShape::Cylinder) {
            DrawCircleLinesV(project(PointXY{centre.x,centre.y}),std::max(1.5F,float(r.x)*scale),amber);
        } else {
            Vector2 vertices[4];
            for (int k=0; k<4; ++k) {
                const auto p = centre+sonar::rotate_obstacle_offset(box,
                    {k==1 || k==2 ? r.x : -r.x,k>=2 ? r.y : -r.y,0});
                vertices[k] = project(PointXY{p.x,p.y});
            }
            for (int k=0;k<4;++k) DrawLineEx(vertices[k],vertices[(k+1)%4],1.3F,amber);
        }
    }
}

void draw_autonomy(const Model &model, Font font, Rectangle area, const SonarTexture *scan) {
    Mission preview;
    const auto layout = model.config.varied_obstacles;
    const bool live = model.mission.layout == layout && !model.mission.zones.empty();
    if (!live) preview.reset(layout);
    const auto &m = live ? model.mission : preview;
    const bool active = live && m.active() && m.task < m.zones.size();
    const bool fixed = !m.trail.empty();
    DrawRectangleRec(area, {10, 20, 31, 255});
    const auto title = !live ? "Mission preview" : std::string(m.mode());
    label(font, title + (active ? std::string("  /  ") + m.zones[m.task].name : ""),
          area.x + 12, area.y + 5, 18, cyan);
    const auto info = !live ? "Start mission to plan" :
        active && m.phase != MissionPhase::Transit ? std::to_string(m.headings) + " / 400 pings" :
        std::to_string(m.obstacles.size()) + " obstacle points";
    label(font, info, area.x + area.width - 12 - MeasureTextEx(font, info.c_str(), 18, 0.5F).x,
          area.y + 5, 18, muted);

    const float rotation = model.sonar_aligned ? static_cast<float>(model.config.pose.yaw_deg)-90.F : 0.F;
    const float c = std::cos(rotation*DEG2RAD), s = std::sin(rotation*DEG2RAD);
    const float extent_x = 50*std::abs(c)+22.86F*std::abs(s);
    const float extent_y = 50*std::abs(s)+22.86F*std::abs(c);
    const float scale = std::min((area.width - 30) / extent_x, (area.height - 65) / extent_y);
    const float left = area.x + (area.width - scale * extent_x) / 2;
    const auto offset = [&](PointXY p,PointXY origin,float px) {
        const float dx=float(p[0]-origin[0]), dy=float(p[1]-origin[1]);
        return Vector2{px*(dx*c+dy*s),px*(dx*s-dy*c)};
    };
    const auto at = [&](PointXY p) {
        const auto v=offset(p,{25,11.43},scale);
        return Vector2{area.x+area.width/2+v.x,area.y+area.height/2+v.y};
    };
    const auto corner=at({0,22.86});
    DrawRectanglePro({corner.x,corner.y,50*scale,22.86F*scale},{},rotation,{20,37,51,255});
    const auto echoes = [&](Vector2 centre,float px) {
        if (scan) add_echo_layer(*scan,centre,px*float(scan->range_m),
              rotation+90.F-float(model.mapped_yaw),{0.02F,0.74F,0.76F});
    };
    // Merge equal cells on a row into one draw call.
    using Cell = Mission::Cell;
    const float step = scale * static_cast<float>(Mission::step_m);
    for (int y = 0; !m.grid.empty() && y < Mission::grid_height; ++y) {
        const auto *row = m.grid.data() + y * Mission::grid_width;
        for (int x = 0; x < Mission::grid_width;) {
            const int first = x++;
            while (x < Mission::grid_width && row[first] == row[x]) ++x;
            if (row[first] == Cell::Unknown) continue;
            const auto color = row[first] == Cell::Blocked ? Color{101, 51, 61, 255} :
                               row[first] == Cell::Goal ? green : Color{29, 83, 100, 255};
            const auto start=at({first*Mission::step_m,(y+1)*Mission::step_m});
            DrawRectanglePro({start.x,start.y,step*float(x-first),step},{},rotation,
                             model.map_truth || scan ? Fade(color,0.38F) : color);
        }
    }
    for (int i = 5; i < 50; i += 5)
        DrawLineV(at({double(i),0}), at({double(i),sonar::course_width}), Fade(muted,0.18F));
    for (int i = 5; i < 23; i += 5)
        DrawLineV(at({0,double(i)}), at({50,double(i)}), Fade(muted,0.18F));
    echoes(at(model.mapped_origin),scale);
    draw_course_reference(model,at,scale);
    const PointXY corners[]{{0,0},{50,0},{50,22.86},{0,22.86}};
    for (int i=0;i<4;++i) DrawLineV(at(corners[i]),at(corners[(i+1)%4]),muted);
    for (const auto &p : m.obstacles) DrawCircleV(at(p), 2, planner_red);
    if (live) draw_mapped_edges(model,at);
    for (std::size_t i = 0; i < m.zones.size(); ++i) {
        // Gate and Home share a single prior.
        if ((i == 0 && m.task == m.zones.size()-1) ||
            (i == m.zones.size()-1 && m.task != i)) continue;
        const auto &z = m.zones[i];
        const auto centre = at(z.prior);
        const auto radius = scale * static_cast<float>(z.search_radius_m);
        const auto color = active && m.task == i ? ghost : muted;
        DrawCircleLinesV(centre, radius, color);
        const auto width = MeasureTextEx(font, z.name, 18, 0.5F).x;
        const float x = centre.x + radius + 3;
        const float y = centre.y - (z.kind == sonar::CoursePart::Gate ? radius : 0.0F);
        DrawRectangleRec({x-2,y-10,width+4,20}, {10,20,31,205});
        label(font, z.name, x, y-9, 18, color);
    }
    for (const auto &result : m.results)
        if (result.candidate) DrawCircleLinesV(at(*result.candidate), 5, green);
    for (const auto &h : m.hypotheses) DrawCircleV(at(h.point), 3, ghost);
    if (active && m.inspection_focus) DrawCircleLinesV(at(*m.inspection_focus),9,amber);
    for (std::size_t i = 1; i < m.trail.size(); ++i)
        DrawLineEx(at(m.trail[i-1]), at(m.trail[i]), 2, cyan);
    if (fixed) {
        auto last = at(m.position);
        if (active && m.next < m.path.size()) {
            for (auto i = m.next; i < m.path.size(); ++i) {
                const auto p = at(m.path[i]);
                DrawLineEx(last, p, 3, amber);
                last = p;
            }
            DrawCircleLinesV(last, 6, amber);
        }
        const auto vehicle = at(m.position);
        const auto forward = model.sonar_to_pool_direction({1,0,0});
        const auto axis=offset({forward.x,forward.y},{},16);
        const Vector2 nose{vehicle.x+axis.x,vehicle.y+axis.y};
        DrawLineEx(vehicle,nose,3,cyan);
        DrawCircleV(vehicle, 5, cyan);
        DrawCircleLinesV(vehicle, 8, WHITE);
        const float side = std::min({left-area.x-28, area.height-104, 290.F});
        if ((model.show_outlines || scan || model.map_truth) && side >= 168) {
            const Rectangle detail{area.x+12,area.y+(area.height-side)/2,side,side};
            const auto close_up = [&](PointXY p) {
                const auto v=offset(p,m.position,side/8);
                return Vector2{detail.x+side/2+v.x,detail.y+side/2+v.y};
            };
            label(font,"Local view   8 m",detail.x,detail.y-23,17,cyan);
            DrawRectangleRec(detail,panel);
            EndScissorMode();
            BeginScissorMode(int(detail.x),int(detail.y),int(side),int(side));
            echoes(close_up(model.mapped_origin),side/8);
            draw_course_reference(model,close_up,side/8);
            draw_mapped_edges(model,close_up);
            DrawCircleV(close_up(m.position),4,cyan);
            if (active && m.inspection_focus) DrawCircleLinesV(close_up(*m.inspection_focus),8,amber);
            EndScissorMode();
            BeginScissorMode(int(area.x),int(area.y),int(area.width),int(area.height));
            label(font,"Edge",detail.x,detail.y+side+4,16,WHITE);
            label(font,"Shadow",detail.x+47,detail.y+side+4,16,ghost);
            label(font,model.map_truth ? "Truth" : "Track",detail.x+113,detail.y+side+4,16,model.map_truth ? amber : cyan);
        }
    }
    const auto decision = !live ? "Circles show planned search zones" :
        !active ? "Mission ended" :
        !fixed ? "Waiting for two wall pairs before moving" :
        m.turn_to_deg ? "Turning before the next scan or leg" :
        m.scouting ? "Route blocked. Checking for another passage" :
        m.inspection_focus ? "Recon: checking the centre from a second angle" :
        m.phase == MissionPhase::Transit ?
            (m.retries ? "Trying a new viewpoint" : "Following the lowest-cost route to a viewing point") :
            "Holding position to check the search zone";
    label(font, decision, area.x + 12, area.y + area.height - 24, 18, text);
}

void draw_world2d(Model &model, Font font, Rectangle world_area, bool input_blocked) {
    const auto ray_config = model.ray_config();
    const auto tx = ray_config.pose.position_m;
    const bool side = model.projection == Projection::Side;
    const auto &pool = model.config.pool;
    const bool aligned = model.sonar_aligned;
    const auto basis_x = pose_direction(ray_config.pose, {1, 0, 0});
    const auto basis_y = pose_direction(ray_config.pose, {0, 1, 0});
    const auto basis_z = pose_direction(ray_config.pose, {0, 0, 1});
    const auto coordinates = [&](sonar::Vec3 value) {
        if (aligned) {
            const auto delta = value - tx;
            const sonar::Vec3 local{sonar::dot(delta, basis_x), sonar::dot(delta, basis_y), 0};
            if (side) return Vector2{static_cast<float>(local.x), static_cast<float>(sonar::dot(delta,basis_z))};
            return Vector2{static_cast<float>(-local.y), static_cast<float>(local.x)};
        }
        return Vector2{static_cast<float>(value.x), static_cast<float>(side ? value.z : value.y)};
    };
    std::array<sonar::Vec3, 8> corners;
    for (unsigned index = 0; index < 8; ++index) {
        corners[index] = {(index & 1) ? pool.length_m : 0, (index & 2) ? pool.width_m : 0,
                          (index & 4) ? pool.depth_m : 0};
    }
    double xmin = 0, xmax = pool.length_m, ymin = 0, ymax = side ? pool.depth_m : pool.width_m;
    if (aligned) {
        // Each full pool span bounds every receiver-to-wall displacement along that axis.
        // Keep scale independent of the current receiver position and displayed echoes.
        const auto span = [&](sonar::Vec3 axis) {
            return std::min(model.config.settings.max_range_m,
                            pool.length_m * std::abs(axis.x) + pool.width_m * std::abs(axis.y) +
                                pool.depth_m * std::abs(axis.z));
        };
        xmax = span(side ? basis_x : basis_y);
        ymax = span(side ? basis_z : basis_x);
        xmin = -xmax;
        ymin = -ymax;
    }
    const float scale = std::min((world_area.width - 50) / static_cast<float>(xmax - xmin),
                                 (world_area.height - 50) / static_cast<float>(ymax - ymin));
    const float left =
        world_area.x + (world_area.width - static_cast<float>(xmax - xmin) * scale) / 2;
    const float bottom =
        world_area.y + (world_area.height + static_cast<float>(ymax - ymin) * scale) / 2 - 15;
    const auto project = [&](sonar::Vec3 value) {
        const auto value2d = coordinates(value);
        return Vector2{left + (value2d.x - static_cast<float>(xmin)) * scale,
                       bottom - (value2d.y - static_cast<float>(ymin)) * scale};
    };
    const auto layout = model.config.varied_obstacles;
    const auto *course = sonar::is_robosub(layout) ? &sonar::robosub_course(layout) : nullptr;
    const bool map = course && !side && !aligned;
    if (map) {
        const bool finals = layout == sonar::robosub_2026_finals;
        const float top = project({0, pool.width_m, 0}).y;
        const auto divider = [&](double x) {
            const float sx = project({x, 0, 0}).x;
            DrawLineEx({sx, top}, {sx, bottom}, 1.6F, Color{211, 91, 101, 220});
        };
        if (!finals) divider(12.5);
        divider(25);
        divider(38.8);
        const auto zone = [&](const char *name, double x, float y) {
            const auto width = MeasureTextEx(font, name, 16, 0.5F).x;
            label(font, name, project({x, 0, 0}).x - width / 2, y, 16, text);
        };
        if (finals) {
            zone("A + B1 + B2", 12.5, top + 4);
        } else {
            zone("A", 7.5, top + 4);
            zone("B1", 18.75, top + 4);
            zone("B2", 18.75, bottom - 21);
            for (double x = 12.5; x < 38.8; x += 0.8) {
                DrawLineEx(project({x, 11.2, 0}), project({std::min(x + 0.46, 38.8), 11.2, 0}),
                           1.5F, amber);
            }
        }
        zone("C1", 31.9, top + 4);
        zone("C2", 31.9, bottom - 21);
        zone("D", 44.4, top + 4);
    }
    bool hull_hovered = false;
    if (model.config.obstacle_count || model.config.pool_fixture || model.config.auv_body) {
        const auto boxes = sonar::scene_boxes(ray_config);
        for (std::size_t index = 0; index < boxes.size(); ++index) {
            const bool fixture = index >= model.config.obstacle_count;
            const auto &box = boxes[index];
            const auto midpoint = (box.min_m + box.max_m) * 0.5;
            if (model.move_sonar_mode && sonar::is_hull(model.config, static_cast<unsigned>(index + 1))) {
                const auto mouse = GetMousePosition();
                hull_hovered |= sonar::obstacle_footprint_gap_m(box, (mouse.x - left) / scale + xmin,
                                                              (bottom - mouse.y) / scale + ymin) <= 3 / scale;
            }
            const auto center = project(midpoint);
            const bool target = model.route_pattern == RoutePattern::ObjectOrbit &&
                                model.orbit_object == index + 1;
            const bool show_id = !fixture && (target || (!course && (!model.wavefront_mode ||
                                  CheckCollisionPointCircle(GetMousePosition(), center, 10))));
            const auto wire = sonar::is_hull(model.config, static_cast<unsigned>(index+1)) ? WHITE :
                fixture ? cyan : target ? amber : course ? course_color(course->parts[index]) : ghost;
            if (course && !fixture && !side && box.shape == sonar::ObstacleShape::Cylinder) {
                const auto kind = course->parts[index];
                if (kind == sonar::CoursePart::SlalomWhite || kind == sonar::CoursePart::SlalomRed ||
                    kind == sonar::CoursePart::Pinger) {
                    DrawCircleV(center, std::clamp(scale * 0.18F, 1.5F, 3.5F), wire);
                }
            }
            if (box.shape == sonar::ObstacleShape::Prism) {
                const sonar::Vec3 up{0, 0, box.max_m.z - box.min_m.z};
                for (std::size_t i = 0; i < box.rim.size(); ++i) {
                    const auto a = box.rim[i], b = box.rim[(i + 1) % box.rim.size()];
                    DrawLineEx(project(a), project(b), 1.5F, wire);
                    DrawLineEx(project(a + up), project(b + up), 1.5F, wire);
                    DrawLineEx(project(a), project(a + up), 1.5F, wire);
                }
                if (show_id) label(font, std::to_string(index + 1), center.x, center.y, 16, wire);
                continue;
            }
            if (box.shape == sonar::ObstacleShape::Sphere ||
                box.shape == sonar::ObstacleShape::Cylinder) {
                const double r = (box.max_m.x - box.min_m.x) / 2;
                const auto ring = [&](sonar::Vec3 origin, sonar::Vec3 u, sonar::Vec3 v) {
                    auto previous = project(origin + u * r);
                    for (unsigned i = 1; i <= 24; ++i) {
                        const double a = static_cast<double>(i) * (2.0 * PI / 24);
                        const auto next = project(origin + (u * std::cos(a) + v * std::sin(a)) * r);
                        DrawLineEx(previous, next, 1.5F, wire);
                        previous = next;
                    }
                };
                if (box.shape == sonar::ObstacleShape::Sphere) {
                    ring(midpoint, {1, 0, 0}, {0, 1, 0});
                    ring(midpoint, {1, 0, 0}, {0, 0, 1});
                    ring(midpoint, {0, 1, 0}, {0, 0, 1});
                } else {
                    const sonar::Vec3 lower_cap{midpoint.x, midpoint.y, box.min_m.z};
                    const sonar::Vec3 upper_cap{midpoint.x, midpoint.y, box.max_m.z};
                    ring(lower_cap, {1, 0, 0}, {0, 1, 0});
                    ring(upper_cap, {1, 0, 0}, {0, 1, 0});
                    for (const auto offset : {sonar::Vec3{r, 0, 0}, sonar::Vec3{-r, 0, 0},
                                              sonar::Vec3{0, r, 0}, sonar::Vec3{0, -r, 0}}) {
                        DrawLineEx(project(lower_cap + offset), project(upper_cap + offset), 1.5F, wire);
                    }
                }
                if (show_id) label(font, std::to_string(index + 1), center.x, center.y, 16, wire);
                continue;
            }
            std::array<Vector2, 8> vertices;
            for (unsigned i = 0; i < vertices.size(); ++i) {
                const sonar::Vec3 local{i & 1 ? box.max_m.x : box.min_m.x,
                                        i & 2 ? box.max_m.y : box.min_m.y,
                                        i & 4 ? box.max_m.z : box.min_m.z};
                vertices[i] = project(midpoint + sonar::rotate_obstacle_offset(box, local - midpoint));
            }
            for (unsigned i = 0; i < vertices.size(); ++i) {
                for (unsigned bit : {1U, 2U, 4U}) {
                    if (!(i & bit)) {
                        DrawLineEx(vertices[i], vertices[i | bit], 1.5F, wire);
                    }
                }
            }
            if (show_id) {
                label(font, std::to_string(index + 1), center.x, center.y, 16, wire);
            }
        }
    }
    if ((model.route_playing || !model.navigation_trail.empty()) && !side) {
        for (unsigned index = 0; index < Model::route_steps; index += 2) {
            DrawLineEx(project(model.route_waypoint(index)),
                       project(model.route_waypoint((index + 1) % Model::route_steps)), 1.5F,
                       muted);
        }
        for (std::size_t i = 1; i < model.navigation_trail.size(); ++i) {
            const auto &a = model.navigation_trail[i - 1];
            const auto &b = model.navigation_trail[i];
            DrawLineEx(project(a.actual), project(b.actual), 2, cyan);
            DrawLineEx(project(a.estimated), project(b.estimated), 2, amber);
        }
    }
    const auto &mission = model.mission;
    if (!side && mission.layout == model.config.varied_obstacles && !mission.zones.empty() &&
        (mission.active() || model.transport_tab == TransportTab::Mission)) {
        const auto on_map = [&](PointXY xy) { return project({xy[0], xy[1], tx.z}); };
        draw_mapped_edges(model,on_map);
        for (std::size_t i = 1; i < mission.trail.size(); ++i)
            DrawLineEx(on_map(mission.trail[i-1]), on_map(mission.trail[i]), 2, cyan);
        if (mission.active() && mission.task < mission.zones.size()) {
            const auto &zone = mission.zones[mission.task];
            const auto centre = on_map(zone.prior);
            DrawCircleLinesV(centre, static_cast<float>(zone.stand_off_m)*scale, amber);
            auto previous = on_map(mission.position);
            for (auto i = mission.next; i < mission.path.size(); ++i) {
                const auto p = on_map(mission.path[i]);
                DrawLineEx(previous,p,2,amber);
                previous = p;
            }
        }
        for (const auto &result : mission.results)
            if (result.candidate) DrawCircleLinesV(on_map(*result.candidate), 6, green);
    }
    for (unsigned index = 0; index < 8; ++index) {
        for (unsigned axis = 0; axis < 3; ++axis) {
            const unsigned neighbor = index ^ (1U << axis);
            if (neighbor > index) {
                DrawLineEx(project(corners[index]), project(corners[neighbor]), 2,
                           Color{104, 146, 171, 255});
            }
        }
    }
    if (map) {
        using Part = sonar::CoursePart;
        constexpr std::array names{"Gate", "Path", "Slalom", "Recon", "Deploy", "Restore", "Pinger"};
        constexpr std::array parts{Part::Gate, Part::Path, Part::SlalomRed, Part::Recon, Part::Deploy,
                                   Part::Restore, Part::Pinger};
        for (std::size_t i = 0; i < names.size(); ++i) {
            const float x = world_area.x + 9 + static_cast<float>(i) * (world_area.width - 12) / names.size();
            label(font, names[i], x, world_area.y + world_area.height - 20, 14, course_color(parts[i]));
        }
    } else {
        label(font,
              aligned && side ? "SONAR frame / +X right, +Z up"
              : aligned ? "SONAR frame / +X up, +Y left"
              : side  ? "POOL frame / X right, Z up"
                      : "POOL frame / X right, Y up",
              world_area.x + 14, world_area.y + 12, 16, muted);
        const Vector2 axis_origin{world_area.x + 85, world_area.y + 85};
        const bool top_aligned = aligned && !side;
        const Vector2 axis_x{axis_origin.x + (top_aligned ? 0 : 40), axis_origin.y - (top_aligned ? 40 : 0)};
        const Vector2 axis_y{axis_origin.x - (top_aligned ? 40 : 0), axis_origin.y - (top_aligned ? 0 : 40)};
        arrow2d(axis_origin, axis_x, RED);
        arrow2d(axis_origin, axis_y, side ? BLUE : GREEN);
        label(font, "+X", axis_x.x + 4, axis_x.y - 18, 16, RED);
        label(font, side ? "+Z" : "+Y", axis_y.x - 24, axis_y.y - 18, 16, side ? BLUE : GREEN);
    }
    if (model.show_particle_markers) {
        for (const auto &particle : model.particles) {
            DrawPixelV(project(particle), Color{66, 106, 80, 255});
        }
    }
    if (!model.move_sonar_mode && !model.wavefront_mode && model.all_returns) {
        for (std::size_t route = 0; route < model.ping.echoes.size(); ++route) {
            const auto &arrival = model.ping.echoes[route];
            if (route == model.selected || !model.received_route(arrival)) {
                continue;
            }
            for (std::size_t vertex = 1; vertex < arrival.path.size(); ++vertex) {
                const bool returning = vertex > arrival.return_start_vertex;
                const Color color = returning ? Color{155, 109, 48, 130} : Color{40, 105, 116, 110};
                DrawLineV(project(arrival.path[vertex - 1].position_m),
                          project(arrival.path[vertex].position_m), color);
            }
            if (model.playback_time_s() < arrival.travel_time_s) {
                const double fraction = model.route_fraction(arrival);
                DrawCircleV(project(path_position(arrival, fraction)), 3,
                            transport_color(fraction <= return_fraction(arrival) ? cyan : amber,
                                            route_transport_energy(model.config, arrival, fraction),
                                            model.transport_fade));
            }
        }
    }
    if (const auto *echo = model.echo();
        echo && !model.move_sonar_mode && !model.wavefront_mode && (!model.all_returns || model.received_route(*echo))) {
        for (std::size_t index = 1; index < echo->path.size(); ++index) {
            arrow2d(project(echo->path[index - 1].position_m),
                    project(echo->path[index].position_m), index > echo->return_start_vertex ? amber : cyan, 2.5F);
            DrawCircleV(project(echo->path[index].position_m), 4, amber);
        }
        DrawLineEx(project(echo->path.front().position_m), project(apparent_position(*echo)), 1,
                   ghost);
        DrawCircleLinesV(project(apparent_position(*echo)), 8, ghost);
        DrawCircleV(project(path_position(*echo, model.route_fraction(*echo))), 6,
                    transport_color(
                        model.route_fraction(*echo) <= return_fraction(*echo) ? cyan : amber,
                        route_transport_energy(model.config, *echo, model.route_fraction(*echo)),
                        model.transport_fade));
        DrawCircleLinesV(project(echo->path[echo->return_start_vertex].position_m), 8, amber);
    }
    if (model.wavefront_mode && !model.move_sonar_mode) {
        draw_fronts(model, 1.0 / scale,
            [&](auto a, auto b, Color color) { DrawLineV(project(a), project(b), color); },
            [&](auto p, Color color) { DrawCircleSector(project(p), 1.25F, 0, 360, 8, color); },
            [&](auto a, auto b, Color color) { arrow2d(project(a), project(b), color); });
    }
    if (model.move_sonar_mode && !side && !aligned) {
        const Vector2 mouse = GetMousePosition();
        const Vector2 handle = project(model.config.pose.position_m);
        const bool hovered = !input_blocked && CheckCollisionPointRec(mouse, world_area) &&
                             (hull_hovered || CheckCollisionPointCircle(mouse, handle, 16));
        hand_cursor_requested |= model.position_dragging || hovered;
        const sonar::Vec3 pointer{(mouse.x - left) / scale + xmin, (bottom - mouse.y) / scale + ymin, tx.z};
        if (hovered && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            model.position_dragging = true;
            model.drag_offset = tx - pointer;
            model.set_scan_playing(false);
        }
        if (model.position_dragging) {
            const bool valid = model.preview_move(pointer + model.drag_offset);
            const auto color = valid ? cyan : RED;
            arrow2d(handle, project(model.position_preview), color);
            DrawCircleLinesV(project(model.position_preview), 13, color);
            label(font, valid ? "Release to recalculate scan" : "Blocked by object or pool boundary",
                  world_area.x + 12, world_area.y + world_area.height - 24, 18, color);
            if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
                model.position_dragging = false;
                if (!input_blocked) model.move_stationary(model.position_preview);
            }
        }
        DrawCircleLinesV(handle, 13, cyan);
    }
    DrawCircleV(project(tx), 6, cyan);
    label(font, "TX / RX", project(tx).x + 10, project(tx).y + 8, 18, cyan);
}

void inspector(Model &model, Vector2 mouse, Font font) {
    DrawRectangleRounded({978, 78, 438, 365}, 0.04F, 4, panel);
    label(font, "2  INSPECT AN ECHO", 998, 97, 20);
    if (button(font, "<", {998, 130, 36, 32}, mouse)) {
        model.cycle_echo(-1);
    }
    if (button(font, ">", {1358, 130, 36, 32}, mouse)) {
        model.cycle_echo(1);
    }
    label(font,
          "Echo " + std::to_string(model.ping.echoes.empty() ? 0 : model.selected + 1) + " / " +
              std::to_string(model.ping.echoes.size()) + "  [Up / Down]",
          1046, 138, 17, muted);
    if (const auto *echo = model.echo()) {
        label(font,
              echo->kind == sonar::EchoKind::Volume ? "VOLUME  /  particle in the water"
              : echo->is_multipath()                ? "MULTIPATH  /  reflected via more surfaces"
                                                    : "DIRECT  /  first surface contact",
              998, 178, 17,
              echo->kind == sonar::EchoKind::Volume ? green
              : echo->is_multipath()                ? amber
                                                    : cyan);
        label(font, "Total sound path", 998, 211, 18, muted);
        label(font, number(echo->total_path_m) + " m", 1260, 211, 20);
        label(font, "Range = speed x time / 2", 998, 241, 18, muted);
        label(font, number(echo->apparent_range_m) + " m", 1260, 241, 20, ghost);
        label(font, "Return time", 998, 271, 18, muted);
        label(font, number(echo->travel_time_s * 1000) + " ms", 1260, 271, 20);
        label(font,
              "RX bearing " + number(echo->arrival_azimuth_deg, 1) + " / " +
                  number(echo->arrival_elevation_deg, 1) + " deg",
              998, 305, 17, muted);
        auto route_contacts = contacts(*echo, model.config);
        if (route_contacts.size() > 70) {
            route_contacts = route_contacts.substr(0, 67) + "...";
        }
        wrapped(font, std::to_string(echo->interaction_count) + " contacts: " + route_contacts, 998,
                333, 398, 16, text);
        const char *route_name = "Legacy retrace";
        switch (echo->return_kind) {
        case sonar::ReturnKind::Reciprocal:
            break;
        case sonar::ReturnKind::SpecularReceiver:
            route_name = "Specular to RX";
            break;
        case sonar::ReturnKind::DiffuseReceiver:
            route_name = "Diffuse to RX";
            break;
        case sonar::ReturnKind::Diffracted:
            route_name = "Edge diffraction to RX";
            break;
        case sonar::ReturnKind::Refracted:
            route_name = "Refracted object echo";
            break;
        case sonar::ReturnKind::Volume:
            route_name = "Particle to RX";
            break;
        }
        label(font, std::string("Return: ") + route_name, 998, 375, 16, muted);
        label(font,
              "Out " + number(echo->outbound_path_m) + " m / back " + number(echo->return_path_m) +
                  " m",
              998, 394, 16, ghost);
        label(font,
              echo->in_receive_window ? "Arrival is inside the receive window."
                                      : "Outside receive window: geometry only.",
              998, 410, 16, echo->in_receive_window ? muted : amber);
    } else {
        wrapped(font,
                model.channel == Channel::Volume &&
                        model.config.settings.water_backscatter_per_m > 0
                    ? "Water backscatter appears in the profile. Individual paths appear for point "
                      "scatterers."
                    : "No received path in this channel at this angle. Try All or another angle.",
                998, 191, 390, 20, amber);
    }
}

void configuration(Model &model, Vector2 mouse, Font font) {
    if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) model.active_slider = -1;
    // Capture the original row until release so a diagonal drag cannot edit its neighbour.
    enum class Scale { Linear, Log, LogOff };
    const auto adjust = [&](const char *name, float y, auto &value, double low, double high,
                            double step, int decimals, Scale scale = Scale::Linear) {
        const bool logarithmic = scale != Scale::Linear;
        using Value = std::decay_t<decltype(value)>;
        const Rectangle track{1128, y+1, 129, 23};
        const auto coordinate = [&]() -> double {
            if (!logarithmic) return value;
            return value > 0 ? std::log10(value) : low;
        };
        const double current = coordinate();
        double next = current;
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(mouse,track))
            model.active_slider = y;
        if (model.active_slider == y && mouse.x > -1000) {
            const double fraction = std::clamp(double((mouse.x-track.x)/track.width),0.,1.);
            next = low + step * std::round(fraction*(high-low)/step);
            if (fraction == 1) next = high;
        }
        if (button(font,"-",{1268,y,26,24},mouse)) next -= step;
        if (button(font,"+",{1366,y,26,24},mouse)) next += step;
        if (next != current) {
            next = std::clamp(next,low,high);
            if (logarithmic) next = next <= low && scale == Scale::LogOff ? 0. : std::pow(10.,next);
            value = static_cast<Value>(next);
        }
        const float pos = static_cast<float>(std::clamp((coordinate()-low)/(high-low),0.,1.));
        const float mid = track.y + track.height/2;
        DrawRectangleRec({track.x,mid-2,track.width,4},Color{72,91,111,255});
        DrawRectangleRec({track.x,mid-2,pos*track.width,4},Fade(cyan,0.8F));
        DrawCircleV({track.x+pos*track.width,mid},5.5F,cyan);
        label(font,name,998,y+5,16,muted);
        std::ostringstream formatted;
        if (logarithmic && value>0) formatted << std::scientific << std::setprecision(1) << value;
        else formatted << (logarithmic ? "Off" : number(value,decimals));
        label(font,formatted.str(),1299,y+5,15);
    };
    DrawRectangleRounded({978, 457, 438, 406}, 0.04F, 4, panel);
    constexpr std::array tabs{SettingsTab::Pool, SettingsTab::Scattering, SettingsTab::Current,
                              SettingsTab::Receiver, SettingsTab::ObjectFilter, SettingsTab::Saved,
                              SettingsTab::Vehicle};
    constexpr std::array names{"Pool", "Scatter", "Current", "Receiver", "Object filter", "Saved", "AUV"};
    constexpr std::array widths{40.0F, 56.0F, 57.0F, 65.0F, 77.0F, 47.0F, 38.0F};
    float tab_x = 998;
    for (std::size_t index = 0; index < tabs.size(); ++index) {
        if (button(font, names[index], {tab_x, 469, widths[index], 32}, mouse,
                   model.settings_tab == tabs[index])) {
            model.settings_tab = tabs[index];
            if (tabs[index] == SettingsTab::Saved) {
                model.refresh_saved_setups(setup_directory());
            }
        }
        tab_x += widths[index] + 4;
    }
    if (model.settings_tab == SettingsTab::Presets) {
        auto root = std::filesystem::path(GetApplicationDirectory()).parent_path().parent_path();
        if (!std::filesystem::exists(root/"examples"/"pool.cfg"))
            root = std::filesystem::path(__FILE__).parent_path().parent_path();
        const auto examples = root/"examples";
        const auto study = root/"output"/"ping-study";
        label(font,"Aberdeen    /    6 x 3 m    /    7 m range",998,514,18,cyan);
        adjust("Recording",540,model.aberdeen_case,1,20,1,0);
        const auto id = std::to_string(100+model.aberdeen_case).substr(1);
        auto file = study/(id+".csv");
        if (!std::filesystem::exists(file) && std::filesystem::exists(study/(id+"_S1_G1.csv")))
            file = study/(id+"_S1_G1.csv");
        if (button(font,"Baseline",{998,573,190,31},mouse))
            model.load_pool(examples/"aberdeen-01.cfg",0,file);
        if (button(font,"RX fit to case 01",{1200,573,192,31},mouse))
            model.load_pool(examples/"aberdeen-rx.cfg",0,file);
        label(font,"Pool only. Suspended targets are omitted.",998,612,16,muted);
        label(font,"Confined-MSIS    /    5 x 5 m    /    10 m range",998,646,18,cyan);
        for (int i=0; i<7; ++i) {
            const char station = static_cast<char>('A'+i);
            const std::string name(1,station);
            if (button(font,name.c_str(),{998+57.F*static_cast<float>(i),674,51,30},mouse)) {
                auto log = study/("msis-"+name+".txt");
                if (!std::filesystem::exists(log) && std::filesystem::exists(study/"MSIS Sonar Data"/name/"result.txt"))
                    log = study/"MSIS Sonar Data"/name/"result.txt";
                model.load_pool(examples/"confined-msis.cfg",station,log);
            }
        }
        label(font,"F and G approximate. Depth and yaw assumed.",998,714,16,muted);
        label(font,"Loads local data if present. Drop .cfg for a custom pool.",998,753,15,muted);
        if (button(font,"Olympic 50 x 25 m",{998,805,190,34},mouse))
            model.load_pool(examples/"pool.cfg");
        if (button(font,"Back to draft",{1200,805,192,34},mouse)) model.settings_tab = SettingsTab::Pool;
        return;
    }
    if (model.settings_tab == SettingsTab::Saved) {
        if (button(font, "Save current setup", {998, 527, 176, 32}, mouse)) {
            model.save_setup(setup_directory());
        }
        wrapped(font, "Saves the applied scene, object filter, receiver, route and display settings. "
                      "Use Apply draft first to include pending scene changes.",
                998, 573, 394, 18, muted);
        const auto count = model.saved_setups.size();
        if (count == 0) {
            label(font, "No saved setups", 998, 657, 18, muted);
            return;
        }
        const auto &selected = model.saved_setups[model.selected_setup];
        label(font, selected.stem().string(), 998, 650, 18);
        label(font, std::to_string(model.selected_setup + 1) + " / " + std::to_string(count),
              998, 680, 18, muted);
        if (button(font, "Newer", {998, 721, 92, 32}, mouse) && model.selected_setup > 0) {
            --model.selected_setup;
        }
        if (button(font, "Older", {1098, 721, 92, 32}, mouse) && model.selected_setup + 1 < count) {
            ++model.selected_setup;
        }
        if (button(font, "Load selected", {1210, 721, 182, 32}, mouse)) {
            model.load_setup(model.saved_setups[model.selected_setup]);
        }
        return;
    }
    if (model.settings_tab == SettingsTab::ObjectFilter) {
        auto threshold = model.object_threshold*100;
        adjust("Threshold %",530,threshold,35,95,1,0);
        if (threshold != model.object_threshold*100) model.set_object_threshold(threshold/100);
        label(font, "Object evidence", 998, 577, 18, muted);
        constexpr std::array evidence{ObjectEvidence::Echo, ObjectEvidence::Shadow,
                                      ObjectEvidence::Contour};
        constexpr std::array captions{"Echo", "Shadow", "Contour"};
        for (std::size_t i = 0; i < evidence.size(); ++i) {
            const bool enabled = has_object_evidence(model.object_evidence, evidence[i]);
            const std::string caption = std::string(captions[i]) + (enabled ? " on" : " off");
            if (button(font, caption.c_str(), {998 + 133 * static_cast<float>(i), 606, 128, 30},
                       mouse, enabled)) {
                model.set_object_evidence(toggle_object_evidence(model.object_evidence, evidence[i]));
            }
        }
        if (button(font, model.object_stack ? "Use single scan" : "Stack 3 still scans",
                   {998, 652, 188, 30}, mouse, model.object_stack.has_value())) {
            model.toggle_object_stack();
        }
        if (button(font, model.inverse_object_image ? "Normal contrast" : "Invert raw contrast",
                   {1202, 652, 190, 30}, mouse, model.inverse_object_image)) {
            model.inverse_object_image = !model.inverse_object_image;
            model.set_estimated_pool(false);
            model.set_channel(Channel::Combined);
        }
        if (button(font, model.short_rescan ? "Short-pulse rescan: on" : "Short-pulse rescan: off",
                   {998, 697, 220, 30}, mouse, model.short_rescan)) {
            model.set_short_rescan(!model.short_rescan);
        }
        if (model.short_rescan) {
            label(font, model.sector.headings ? number(model.sector.pulse_us, 1) + " us / " +
                          std::to_string(model.sector.headings) + " headings" : "No sectors",
                  1230, 704, 18, muted);
        }
        label(font, "Amber: contour   |   Purple: shadow", 998, 765, 16, muted);
        if (button(font, "Locate nearest precisely", {998, 799, 236, 32}, mouse,
                   model.precise_fix.has_value())) {
            model.localize_nearest_object();
        }
        return;
    }
    if (model.settings_tab != SettingsTab::Pool && model.settings_tab != SettingsTab::Vehicle) {
        const char *caption = model.settings_tab == SettingsTab::Scattering
                                  ? "Surface and water scattering"
                              : model.settings_tab == SettingsTab::Current
                                  ? "Horizontal flow in pool coordinates"
                                  : "Return profile effects";
        label(font, caption, 998, 505, 16, muted);
    }
    if (model.settings_tab == SettingsTab::Vehicle) {
        auto &draft = model.draft;
        label(font, "Top-mounted sonar", 998, 518, 19, cyan);
        if (button(font, model.vehicle_camera ? "Pool camera" : "AUV close-up",
                   {1222, 508, 170, 31}, mouse, model.vehicle_camera)) {
            model.vehicle_camera = !model.vehicle_camera;
            model.projection = Projection::Perspective;
            model.sonar_aligned = model.move_sonar_mode = false;
            model.reset_camera();
        }
        constexpr std::array bodies{"Off", "Compact", "Twin hull", "Tapered"};
        for (unsigned i = 0; i < bodies.size(); ++i) {
            if (button(font, bodies[i], {998 + 100.0F * static_cast<float>(i), 547, 94, 32},
                       mouse, draft.auv_body == i)) draft.auv_body = i;
        }
        adjust("Deck gap (m)",595,draft.mount_height_m,0.06,0.50,0.01,2);
        adjust("Layer (m/s)",648,draft.settings.layer_speed_delta_m_s,-60,60,1,0);
        wrapped(font, "Speed change in water near object surfaces. Direct diffuse echoes only. "
                      "Zero disables this approximation.", 998, 695, 390, 17, muted);
        if (draft.settings.return_model != sonar::ReturnModel::ReceiverPaths)
            label(font, "Requires Scatter > Receiver paths", 998, 774, 16, amber);
    } else if (model.settings_tab == SettingsTab::Receiver) {
        auto &settings = model.draft.settings;
        if (button(font, "8-bit trial", {998, 538, 190, 30}, mouse)) {
            settings.speckle_strength = 0.65;
            settings.receiver_noise_mean = 1e-14;
            settings.receiver_pulse_shaping = 1;
            settings.receiver_floor = 2e-14;
            settings.receiver_span_db = 70;
            settings.beam_taper = 1;
        }
        if (button(font, "Effects off", {1202, 538, 190, 30}, mouse)) {
            settings.receiver_sampling = 0;
            settings.speckle_strength = 0;
            settings.receiver_noise_mean = 0;
            settings.receiver_pulse_shaping = 0;
            settings.receiver_span_db = 0;
            settings.beam_taper = 0;
        }
        adjust("Speckle",575,settings.speckle_strength,0,1,0.01,2);
        adjust("Noise / bin",604,settings.receiver_noise_mean,-21,0,0.2,1,Scale::LogOff);
        adjust("RX floor",633,settings.receiver_floor,-24,0,0.2,1,Scale::Log);
        label(font, "Seed " + std::to_string(settings.receiver_seed), 998, 669, 17);
        if (button(font, "Next seed", {1260, 662, 132, 30}, mouse)) {
            ++settings.receiver_seed;
        }
        if (button(font, settings.receiver_pulse_shaping ? "Shaped pulse" : "Ideal pulse",
                   {998, 700, 190, 29}, mouse, settings.receiver_pulse_shaping != 0)) {
            settings.receiver_pulse_shaping = 1 - settings.receiver_pulse_shaping;
        }
        if (button(font, settings.beam_taper ? "Beam: tapered" : "Beam: uniform",
                   {1202, 700, 190, 29}, mouse, settings.beam_taper != 0)) {
            settings.beam_taper = 1 - settings.beam_taper;
        }
        adjust("8-bit span dB",735,settings.receiver_span_db,0,120,1,0);
        if (button(font, settings.receiver_sampling ? "Live noise" : "Fixed noise",
                   {998,770,190,29},mouse,settings.receiver_sampling != 0))
            settings.receiver_sampling = 1-settings.receiver_sampling;
        label(font,"Experimental RX",1202,776,16,muted);
    } else if (model.settings_tab == SettingsTab::Current) {
        auto &settings = model.draft.settings;
        adjust("Flow X (m/s)",538,settings.water_current_x_m_s,-1,1,0.01,2);
        adjust("Flow Y (m/s)",572,settings.water_current_y_m_s,-1,1,0.01,2);
        adjust("Time (s)",606,settings.water_time_s,0,3600,10,0);
        if (button(font, "Gentle flow preset", {998, 650, 190, 32}, mouse)) {
            settings.water_current_x_m_s = 0.03;
            settings.water_current_y_m_s = 0.01;
            settings.water_time_s = 0;
        }
        if (button(font, "Advance time 10 s", {1200, 650, 192, 32}, mouse)) {
            settings.water_time_s = std::min(3600.0, settings.water_time_s + 10);
            model.draft.obstacle_time_s = std::min(86400.0, model.draft.obstacle_time_s + 10);
            model.apply(model.draft, model.ping.angle_grad);
        }
        if (model.draft.obstacle_count && !sonar::is_robosub(model.draft.varied_obstacles))
            adjust("Moving",690,model.draft.moving_obstacle_count,0,model.draft.obstacle_count,1,0);
        wrapped(font,
                "Apply a flow at t=0, then advance water time to compare snapshots. "
                "Use Model / Volume to see backscatter and Coords to compare estimates.",
                998, 726, 390, 17, muted);
    } else if (model.settings_tab == SettingsTab::Pool) {
        auto &draft = model.draft;
        const bool course = sonar::is_robosub(draft.varied_obstacles);
        if (course) {
            label(font, "Woollett  |  " + std::to_string(draft.obstacle_count) + " fixed parts",
                  998, 507, 17, cyan);
        } else {
            adjust("Objects",504,draft.obstacle_count,0,sonar::max_obstacles,1,0);
            draft.moving_obstacle_count = std::min(draft.moving_obstacle_count,draft.obstacle_count);
        }
        constexpr std::array layouts{"Layout: fixed boxes", "Layout: classic mix",
                                     "Layout: mixed materials", "Layout: irregular mix",
                                     "RoboSub: practice", "RoboSub: finals"};
        if (button(font, layouts[draft.varied_obstacles], {998, 533, 193, 25}, mouse,
                   draft.varied_obstacles != 0)) {
            const unsigned next = (draft.varied_obstacles + 1) % layouts.size();
            if (sonar::is_robosub(next)) {
                sonar::select_robosub_course(draft, next);
            } else {
                if (course) draft.obstacle_count = 0;
                draft.varied_obstacles = next;
            }
        }
        if (sonar::is_robosub(draft.varied_obstacles)) {
            const bool finals = draft.varied_obstacles == sonar::robosub_2026_finals;
            if (button(font, finals ? "Switch to practice" : "Switch to finals",
                       {1203, 533, 189, 25}, mouse)) {
                sonar::select_robosub_course(draft, finals ? sonar::robosub_2026_layout
                                                          : sonar::robosub_2026_finals);
            }
        } else if (draft.varied_obstacles &&
            button(font, ("Next seed (" + std::to_string(draft.obstacle_seed) + ")").c_str(),
                   {1203, 533, 189, 25}, mouse)) {
            ++draft.obstacle_seed;
        }
        auto &pool = draft.pool;
        auto &pose = draft.pose.position_m;
        const bool fixed = sonar::is_robosub(draft.varied_obstacles);
        const auto previous = pool;
        if (fixed) {
            label(font,"Fixed course dimensions",998,568,16,muted);
            label(font,number(pool.length_m)+" x "+number(pool.width_m)+" x "+number(pool.depth_m)+" m",
                  998,594,17);
        } else {
            adjust("Length (m)",562,pool.length_m,1,100,0.5,2);
            adjust("Width (m)",588,pool.width_m,1,100,0.5,2);
            adjust("Depth (m)",614,pool.depth_m,0.5,20,0.25,2);
        }
        if (previous.length_m != pool.length_m) pose.x *= pool.length_m/previous.length_m;
        if (previous.width_m != pool.width_m) pose.y *= pool.width_m/previous.width_m;
        if (previous.depth_m != pool.depth_m) pose.z *= pool.depth_m/previous.depth_m;
        const double gap = draft.settings.return_model == sonar::ReturnModel::ReceiverPaths
                           ? draft.settings.receiver_radius_m + 0.001 : 0.001;
        const auto position = [&](const char *name, float y, double &v, double limit) {
            const auto margin = std::ceil(gap * 100) / 100;
            if (limit <= 2*margin) return;
            adjust(name,y,v,margin,limit-margin,0.01,2);
        };
        position("Sonar X (m)",640,pose.x,pool.length_m);
        position("Sonar Y (m)",666,pose.y,pool.width_m);
        position("Z above floor",692,pose.z,pool.depth_m);
        adjust("Range (m)",718,draft.settings.max_range_m,1,50,0.5,2);
        adjust("Max hits",744,draft.settings.max_outward_hits,1,16,1,0);
        constexpr std::array fixture_labels{"Fixture: none", "Fixture: steps", "Fixture: bench"};
        if (button(font, fixture_labels[draft.pool_fixture], {998, 772, 177, 27}, mouse,
                   draft.pool_fixture != 0)) {
            draft.pool_fixture = (draft.pool_fixture + 1) % fixture_labels.size();
        }
        if (draft.pool_fixture != 0) {
            label(font, "Reflection", 1186, 778, 16, muted);
            if (button(font, "-", {1268, 772, 26, 27}, mouse)) {
                draft.fixture_reflection = std::max(0.0, draft.fixture_reflection - 0.05);
            }
            label(font, number(draft.fixture_reflection, 2), 1303, 778, 16);
            if (button(font, "+", {1362, 772, 30, 27}, mouse)) {
                draft.fixture_reflection = std::min(1.0, draft.fixture_reflection + 0.05);
            }
        }
    } else {
        auto &settings = model.draft.settings;
        const bool rough = settings.surface_model == sonar::SurfaceModel::Roughness;
        if (button(font, rough ? "Surface: roughness model" : "Surface: legacy backscatter",
                   {998, 538, 394, 32}, mouse)) {
            settings.surface_model =
                rough ? sonar::SurfaceModel::Legacy : sonar::SurfaceModel::Roughness;
        }
        if (rough) {
            double mm = settings.surface_roughness_m*1000;
            adjust("RMS (mm)",578,mm,0,10,0.01,2);
            if (mm!=settings.surface_roughness_m*1000) settings.surface_roughness_m = mm/1000;
        }
        adjust("Water (1/m)",607,settings.water_backscatter_per_m,-13,0,0.1,1,Scale::LogOff);
        if (button(font,
                   settings.volume_scatterers ? "Point-scatterer stress test: on"
                                              : "Point-scatterer stress test: off",
                   {998, 640, 394, 30}, mouse)) {
            settings.volume_scatterers = settings.volume_scatterers ? 0 : 1024;
        }
        if (settings.volume_scatterers) {
            adjust("Particles",678,settings.volume_scatterers,0,4096,32,0);
            adjust("Strength",712,settings.volume_strength,-7,0,0.1,1,Scale::LogOff);
        }
        if (button(font,
                   settings.return_model == sonar::ReturnModel::ReceiverPaths
                       ? "Routes: receiver paths"
                       : "Routes: legacy reciprocal",
                   {998, 749, 202, 32}, mouse)) {
            settings.return_model = settings.return_model == sonar::ReturnModel::ReceiverPaths
                                        ? sonar::ReturnModel::Reciprocal
                                        : sonar::ReturnModel::ReceiverPaths;
        }
        if (settings.return_model == sonar::ReturnModel::ReceiverPaths &&
            button(font, settings.edge_diffraction ? "Diffraction: on" : "Diffraction: off",
                   {1208, 749, 184, 32}, mouse, settings.edge_diffraction != 0)) {
            settings.edge_diffraction = 1 - settings.edge_diffraction;
        }
    }
    if (button(font, "Apply draft", {998, 807, 146, 36}, mouse)) {
        const bool course_changed = sonar::is_robosub(model.draft.varied_obstacles) &&
                                    model.draft.varied_obstacles != model.config.varied_obstacles;
        if (model.apply(model.draft, model.ping.angle_grad) && course_changed) {
            model.projection = Projection::Top;
            model.sonar_aligned = false;
        }
    }
    if (button(font, "Pools...", {1154, 807, 112, 36}, mouse)) model.settings_tab = SettingsTab::Presets;
    if (button(font, "Reload", {1276, 807, 116, 36}, mouse)) {
        model.reload();
    }
}

void draw_pool_coordinates(const Model &model, Vector2 tx, float radius) {
    const auto coordinates = pool_coordinates(model.estimate);
    const auto &pool = model.config.pool;
    const auto truth_center =
        model.pool_to_sonar({pool.length_m / 2, pool.width_m / 2, model.config.pose.position_m.z});
    const auto project_center = [&](double x, double y) {
        const auto pixels_per_m = radius / static_cast<float>(model.config.settings.max_range_m);
        return Vector2{tx.x - static_cast<float>(y) * pixels_per_m,
                       tx.y - static_cast<float>(x) * pixels_per_m};
    };
    const auto draw_center = [&](Vector2 center, Color color, float size) {
        if (CheckCollisionPointCircle(center, tx, radius - size)) {
            DrawLineEx({center.x - size, center.y}, {center.x + size, center.y}, 2, color);
            DrawLineEx({center.x, center.y - size}, {center.x, center.y + size}, 2, color);
        }
    };
    draw_center(project_center(truth_center.x, truth_center.y), amber, 7);
    if (coordinates.center_xy_m && !model.estimate_rejected) {
        draw_center(project_center((*coordinates.center_xy_m)[0], (*coordinates.center_xy_m)[1]),
                    WHITE, 4);
    }
    DrawCircleLinesV(tx, 5, cyan);

    const auto &scores = model.show_track_scores ? model.object_accuracy : model.candidate_accuracy;
    for (const auto &match : scores.matches) {
        const auto truth = project_center(match.truth_local[0], match.truth_local[1]);
        const auto track = project_center(match.tracked_local[0], match.tracked_local[1]);
        if (CheckCollisionPointCircle(truth, tx, radius - 5) &&
            CheckCollisionPointCircle(track, tx, radius - 5)) {
            DrawLineEx(track, truth, 1, Fade(green, 0.65F));
            draw_center(truth, green, 4);
        }
    }
}

std::array<Color, 6> palette_stops(Palette palette) {
    std::array<Color, 6> stops{{{7, 26, 67, 255}, {11, 60, 115, 255}, {28, 161, 118, 255},
                                {212, 232, 57, 255}, {255, 156, 26, 255}, {229, 38, 30, 255}}};
    if (palette != Palette::Classic) {
        for (unsigned i = 0; i < stops.size(); ++i) {
            const auto v = static_cast<unsigned char>(i * 51);
            stops[i] = palette == Palette::Grayscale ? Color{v, v, v, 255}
                : Color{static_cast<unsigned char>(v / 3), v, static_cast<unsigned char>(v * 0.9), 255};
        }
    }
    return stops;
}

void draw_sonar_image(const Model &model, const SonarTexture &image, int radius_pixels,
                      Rectangle sonar_image_area) {
    const int footprint = image.native() ? 0 : std::max(1, image.texture.width / radius_pixels);
    const auto stops = palette_stops(model.palette);
    std::array<float, 18> rgb{};
    for (unsigned i = 0; i < stops.size(); ++i) {
        rgb[3*i] = stops[i].r / 255.0F;
        rgb[3*i+1] = stops[i].g / 255.0F;
        rgb[3*i+2] = stops[i].b / 255.0F;
    }
    BeginShaderMode(image.shader);
    const Vector3 no_tint{};
    SetShaderValue(image.shader,image.tint_location,&no_tint,SHADER_UNIFORM_VEC3);
    SetShaderValueV(image.shader, image.palette_location, rgb.data(), SHADER_UNIFORM_VEC3, 6);
    SetShaderValue(image.shader, image.footprint_location, &footprint, SHADER_UNIFORM_INT);
    DrawTexturePro(image.texture,
                   {0, 0, static_cast<float>(image.texture.width), static_cast<float>(image.texture.height)},
                   sonar_image_area, {0, 0}, 0, WHITE);
    EndShaderMode();
    const Vector2 center{sonar_image_area.x + sonar_image_area.width / 2,
                         sonar_image_area.y + sonar_image_area.height / 2};
    for (int ring = 1; ring <= 4; ++ring) {
        DrawCircleLinesV(center, sonar_image_area.width * static_cast<float>(ring) / 8,
                         Color{66, 88, 111, 160});
    }
}

void sonar_panel(Model &model, const SonarTexture &image, int radius_pixels, Vector2 mouse,
                 Font font, Box panel_area, Rectangle sonar_image_area, float s, float h,
                 bool comparison, bool corrected, const SonarTexture *overlay) {
    const float x0 = panel_area.x + 12 * s, y0 = panel_area.y + 8 * s;
    const float width = panel_area.width - 24 * s;
    const float row = h + 6 * s;
    const float info_y = y0 + 2 * row - 2;
    const float footer_y = panel_area.y + panel_area.height - 27 * s;
    const auto tab = [&](int index, int count, int line) {
        const float step = (width + 6 * s) / static_cast<float>(count);
        return Rectangle{x0 + static_cast<float>(index) * step, y0 + static_cast<float>(line) * row,
                         step - 6 * s, h};
    };
    std::string filter_label;
    if (image.noise_filter != NoiseFilter::Off)
        filter_label += image.noise_filter == NoiseFilter::Light ? " | Light" : " | Strong";
    if (image.near_filter) filter_label += " | Near";
    if (image.mute_hull) filter_label += " | Hull muted";
    const auto square = sonar_image_area;
    const float r = square.width/2;
    const Vector2 origin{square.x+r,square.y+r};
    if (overlay) {
        DrawCircleV(origin,r,BLACK);
        add_echo_layer(image,origin,r,0,{0,1,1});
        add_echo_layer(*overlay,origin,r*float(overlay->range_m/image.range_m),0,{1,0,0});
    } else draw_sonar_image(model, image, radius_pixels, sonar_image_area);
    if (image.mode==SonarImageMode::File && model.analyzed_revision==image.revision) {
        const auto project=[&](PointXY p) {
            return Vector2{origin.x-r*float(p[1]/image.range_m),origin.y-r*float(p[0]/image.range_m)};
        };
        if (model.show_recorded_walls)
            for (const auto &wall : model.recording_estimate.walls)
                for (const auto &seg : wall.segments)
                    DrawLineEx(project(seg.first_xy_m),project(seg.last_xy_m),2.5F,WHITE);
        if (model.show_recorded_objects)
            for (const auto &o : model.recording_estimate.objects) {
                DrawCircleLinesV(project(o.center_xy_m),6,ghost);
                if (!o.contour) continue;
                const auto &edge=o.contour->edge;
                for (std::size_t j=1;j<edge.size();++j)
                    DrawLineEx(project(edge[j-1]),project(edge[j]),2,ghost);
            }
    }
    if (model.show_legend && !overlay) {
        const auto colors = palette_stops(model.palette);
        const int x = static_cast<int>(x0 + width) - 44;
        const int y = static_cast<int>(sonar_image_area.y + sonar_image_area.height) - 157;
        DrawRectangle(x - 4, y - 7, 48, 166, Fade(background, 0.9F));
        for (int i = 0; i < 5; ++i) {
            DrawRectangleGradientV(x, y + i * 30, 10, 30, colors[5-i], colors[4-i]);
        }
        for (int i = 0; i <= 5; ++i) {
            label(font, std::to_string(255 - i * 51), static_cast<float>(x + 13),
                  static_cast<float>(y + i * 30 - 8), 16, muted);
        }
    }
    if (comparison && image.native()) {
        const bool file = image.mode == SonarImageMode::File;
        auto &rec = model.recording;
        label(font,file ? (rec.msis ? "MSIS" : "Ping360 file") : overlay ? "Overlay" : "Simulated",x0,y0,22,cyan);
        if (file) {
            if (button(font,"Back",tab(2,3,0),mouse)) {
                model.compare_motion = false;
                model.show_recording = true;
            }
        } else if (!model.mission.active() && !model.route_calibrating &&
                   button(font,model.scan_playing ? "Pause scan" : "Scan",tab(2,3,0),mouse,model.scan_playing)) {
            model.set_scan_playing(!model.scan_playing);
        }
        const auto source = file ? rec.name.substr(0,24) : std::string(model.raw.snapshot ? "Snapshot" : "Live buffer");
        label(font,source+"   |   "+std::to_string(image.measured.count())+" pings",x0,y0+row,18,muted);
        label(font,image.sample_summary,x0,info_y,18,cyan);
        label(font,overlay ? "Cyan = sim    Red = file    White = both" :
              number(image.range_m,1)+" m   |   "+std::to_string(image.texture.width)+" bins   |   "+
              (file ? "Recorded bytes" : model.config.settings.receiver_span_db ?
                  "Simulated 8-bit RX" : "Fixed 100 dB scale"),x0,footer_y,18,muted);
        return;
    }
    if (comparison) {
        label(font, corrected ? "Corrected" : "Original headings", x0, y0, 23);
        if (corrected && model.sweep_coverage < 100 &&
            button(font, model.show_history ? "History on" : "History off", tab(1, 3, 0), mouse,
                   model.show_history)) model.show_history = !model.show_history;
        label(font, (corrected ? "Returns in the last ping's frame"
                               : "Original angles and ranges") + filter_label, x0, y0 + row, 18, muted);
        if (corrected && button(font, "Back to sonar", tab(2, 3, 0), mouse)) {
            model.compare_motion = false;
        }
        const auto range = number(model.config.settings.max_range_m, 1) + " m outer ring";
        label(font, corrected ? range + (image.history ? " | Faded history (simulated motion)" : " | Same gain and span")
                              : range + " | " + std::to_string(model.sweep->headings) +
                                " pings across " + number(model.sweep->window_seconds, 1) + " s",
              x0, footer_y, 16, muted);
        return;
    }
    if (button(font, "Raw", tab(0, 5, 0), mouse, model.raw_view && !model.filtered_view)) {
        model.raw_view = true;
        model.filtered_view = false;
        model.set_estimated_pool(false);
    }
    if (button(font, "Filtered", tab(1,5,0), mouse,model.raw_view && model.filtered_view)) {
        model.raw_view = model.filtered_view = true;
        model.set_estimated_pool(false);
    }
    if (button(font, "Model", tab(2, 5, 0), mouse, !model.raw_view && !model.estimated_pool)) {
        model.raw_view = false;
        model.set_estimated_pool(false);
    }
    if (button(font, "Estimate", tab(3, 5, 0), mouse, model.estimated_pool)) {
        model.raw_view = false;
        model.set_estimated_pool(true);
    }
    if (button(font, "Compare", tab(4, 5, 0), mouse)) {
        if (model.raw_view && !model.recording.data.empty() && !model.mission.active()) {
            model.compare_motion = true;
        } else if (model.sweep) {
            model.compare_motion = true;
        } else {
            model.status = "Compare motion needs a By angle capture. Choose it in Route.";
        }
    }
    if (image.native()) {
        const bool file = image.mode == SonarImageMode::File;
        auto &rec = model.recording;
        if (button(font,"Simulator",tab(0,4,1),mouse,!file)) model.show_recording = false;
        if (!model.mission.active() &&
            button(font,rec.data.empty() ? "Drop file" : "Recording",tab(1,4,1),mouse,file)) {
            if (rec.data.empty()) model.status = "Drop a Ping360 CSV or Confined-MSIS A-G result.txt onto this window.";
            else model.show_recording = true;
        }
        if (model.filtered_view) {
            if (button(font, "Light",tab(2,4,1),mouse,model.suppression==1)) model.suppression=1;
            if (button(font, "Strong",tab(3,4,1),mouse,model.suppression==2)) model.suppression=2;
        } else if (file) {
            label(font, rec.msis ? "Confined-MSIS" : "Ping360 CSV", tab(2,4,1).x, y0+row+4, 17, muted);
        } else {
            if (button(font,model.front_only ? "Front 180" : "Full 360",tab(2,4,1),mouse,model.front_only))
                model.front_only = !model.front_only;
            const bool automatic = model.mission.active() || model.route_calibrating;
            if (button(font,automatic ? "Auto" : model.scan_playing ? "Pause" : "Scan",tab(3,4,1),
                       mouse,automatic || model.scan_playing) && !automatic)
                model.set_scan_playing(!model.scan_playing);
        }
        const auto source = file ? "File  " + rec.name.substr(0,21) :
            std::string(model.raw.snapshot ? "Snapshot" : "Sim") +
            (model.config.settings.receiver_span_db ? "  8-bit RX" : "  fixed 100 dB");
        label(font,source+"   |   "+std::to_string(image.measured.count())+" pings",x0,info_y,18,cyan);
        label(font,number(image.range_m,1)+" m   |   "+std::to_string(image.texture.width)+
              (image.suppression ? " bins   |   Spike suppression" :
               file ? " bins   |   File order, synthetic timing" : " bins   |   No display filters"),x0,footer_y,18,muted);
        return;
    }
    if (model.estimated_pool) {
        constexpr std::array strengths{FilterStrength::Relaxed, FilterStrength::Balanced,
                                       FilterStrength::Strict};
        const char *names[]{"Relaxed", "Balanced", "Strict"};
        for (std::size_t index = 0; index < strengths.size(); ++index) {
            if (button(font, names[index], tab(static_cast<int>(index), 3, 1),
                       mouse, model.filter_strength == strengths[index])) {
                model.set_filter_strength(strengths[index]);
            }
        }
    } else {
        const char *names[]{"All", "Direct", "Multipath", "Volume"};
        for (unsigned index = 0; index < 4; ++index) {
            const auto channel = static_cast<Channel>(index);
            if (button(font, names[index], tab(static_cast<int>(index), 4, 1),
                       mouse, model.channel == channel)) {
                model.set_channel(channel);
            }
        }
    }
    const Vector2 center{sonar_image_area.x + sonar_image_area.width / 2,
                         sonar_image_area.y + sonar_image_area.height / 2};
    const float radius = sonar_image_area.width / 2;
    const auto project_object = [&](PointXY point) {
        const float scale = radius / static_cast<float>(model.config.settings.max_range_m);
        return Vector2{center.x - static_cast<float>(point[1]) * scale,
                       center.y - static_cast<float>(point[0]) * scale};
    };
    if ((!model.sweep || (model.estimated_pool &&
                           model.estimate.status != PoolInferenceStatus::Insufficient)) &&
        (model.estimated_pool || model.channel == Channel::Combined)) {
        for (const auto &object : model.estimate.objects) {
            if (!object.contour) {
                continue;
            }
            const auto &contour = *object.contour;
            for (const auto &span : contour.shadow_spans) {
                DrawLineEx(project_object(span[0]), project_object(span[1]), 1.25F, ghost);
            }
            const auto &edge = contour.edge;
            for (std::size_t i = 1; i < edge.size(); ++i) {
                DrawLineEx(project_object(edge[i - 1]), project_object(edge[i]), 2, amber);
            }
            if (contour.corner) {
                DrawCircleLinesV(project_object((*contour.corner)[1]), 4, amber);
            }
        }
    }
    if (!model.estimated_pool && model.channel == Channel::Combined &&
        (model.inverse_object_image || model.object_stack)) {
        label(font, model.object_stack
                  ? (model.inverse_object_image ? "3-scan median | Inverted" : "3-scan median")
                  : "Inverted contrast", x0, info_y, 16, muted);
    }
    const float angle = static_cast<float>(model.ping.angle_grad) * 0.9F * DEG2RAD;
    DrawLineV(center, {center.x - std::sin(angle) * radius, center.y - std::cos(angle) * radius},
              Color{200, 214, 226, 150});
    if (const auto *echo = model.echo(); echo && !model.estimated_pool) {
        const float echo_radius =
            static_cast<float>(echo->apparent_range_m / model.config.settings.max_range_m) * radius;
        DrawCircleLinesV({center.x - std::sin(angle) * echo_radius, center.y - std::cos(angle) * echo_radius}, 5,
                         WHITE);
    }
    if (model.all_returns && !model.wavefront_mode && !model.estimated_pool) {
        for (const auto &arrival : model.ping.echoes) {
            if (model.received_route(arrival) && model.playback_time_s() >= arrival.travel_time_s) {
                const float echo_radius = static_cast<float>(arrival.apparent_range_m /
                                                   model.config.settings.max_range_m) *
                                radius;
                DrawCircleV({center.x - std::sin(angle) * echo_radius, center.y - std::cos(angle) * echo_radius}, 2,
                            amber);
            }
        }
    }
    if (model.estimated_pool) {
        double residual = 0;
        unsigned support = 400;
        for (const auto &wall : model.estimate.walls) {
            residual += wall.rms_residual_m;
            support = std::min(support, wall.support_angles);
        }
        const bool insufficient = model.estimate.status == PoolInferenceStatus::Insufficient;
        const auto visible_tracks = std::count_if(model.object_tracks.begin(), model.object_tracks.end(),
                                             [&](const auto &track) {
                                                 return model.track_on_image(track).has_value();
                                             });
        const auto track_summary = " | " + std::to_string(model.estimate.objects.size()) +
                                   " candidates | " + std::to_string(visible_tracks) + " tracks";
        std::string wall_summary;
        if (insufficient) {
            wall_summary = model.estimate_rejected ? "Position jump rejected" : "Showing raw returns";
        } else if (model.estimate.held_walls) {
            wall_summary = "Previous walls | New returns filtered";
        } else {
            wall_summary = std::to_string(model.estimate.walls.size()) + " walls | " +
                           (model.estimate.incremental ? "local fit | RMS " : std::to_string(support) + "+ angles | RMS ") +
                           number(residual / static_cast<double>(model.estimate.walls.size()), 3) + " m";
        }
        label(font, wall_summary + track_summary, x0, info_y, 16,
              insufficient || model.estimate.held_walls ? amber : cyan);
        const auto project_wall = [&](const std::array<double, 2> &position) {
            return Vector2{
                center.x -
                    static_cast<float>(position[1] / model.config.settings.max_range_m) * radius,
                center.y -
                    static_cast<float>(position[0] / model.config.settings.max_range_m) * radius};
        };
        for (const auto &wall : model.estimate.walls) {
            for (const auto &segment : wall.segments) {
                DrawLineEx(project_wall(segment.first_xy_m), project_wall(segment.last_xy_m), 2,
                           WHITE);
            }
        }
        for (const auto &object : model.estimate.objects) {
            if (object.shadow_supported) {
                DrawPolyLines(project_wall(object.center_xy_m), 4, 5, 0,
                              object.echo_supported ? cyan : ghost);
            }
        }
        for (const auto &track : model.object_tracks) {
            if (const auto local = model.track_on_image(track)) {
                const auto point = project_wall(*local);
                const bool fresh = !insufficient && model.estimate.walls.size() == 4 &&
                                   track.confirmed(model.object_threshold);
                const Color marker = fresh ? amber : muted;
                DrawCircleLinesV(point, 5, marker);
                const bool hovered = CheckCollisionPointCircle(mouse, point, 12);
                if (hovered || visible_tracks <= 6) {
                    const auto score = track.unobserved_updates ? std::string("Last seen") :
                        (fresh ? "" : "~") + number(100 * track.confidence, 0) + "%";
                    label(font, score, std::min(point.x + 7, x0 + width - 66), point.y - 7, 14, marker);
                }
            }
        }
        if (model.precise_fix) {
            const auto p = project_wall(model.precise_fix->point);
            DrawCircleLinesV(p, 8, WHITE);
            DrawLineV({p.x - 11, p.y}, {p.x + 11, p.y}, WHITE);
            DrawLineV({p.x, p.y - 11}, {p.x, p.y + 11}, WHITE);
            label(font, model.precise_fix->shadow_corroborated ? "Precise echo + shadow" : "Precise echo",
                  p.x + 12, p.y - 11, 16);
        }
        // Support/residual are geometric heuristics, not calibrated confidence probabilities.

    }
    const Vector2 axes_origin{x0 + 54, sonar_image_area.y + 48};
    const Vector2 axes_x{axes_origin.x, axes_origin.y - 30};
    const Vector2 axes_y{axes_origin.x - 30, axes_origin.y};
    arrow2d(axes_origin, axes_x, RED);
    arrow2d(axes_origin, axes_y, GREEN);
    label(font, "+X", axes_x.x + 5, axes_x.y - 12, 16, RED);
    label(font, "+Y", axes_y.x - 23, axes_y.y - 16, 16, GREEN);
    if (model.transport_tab == TransportTab::Coords ||
        (model.transport_tab == TransportTab::Mission && model.mission.headings == 400)) {
        draw_pool_coordinates(model, center, radius);
    }
    label(font, "Outer ring  " + number(model.config.settings.max_range_m, 1) + " m" + filter_label,
          x0, footer_y, 16, muted);
    if (CheckCollisionPointCircle(mouse, center, radius) &&
        IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        model.select_image((center.y - mouse.y) / radius, (center.x - mouse.x) / radius);
    }
}

void draw_play_controls(Model &model, Font font, Box t, float s, float h, Vector2 content_mouse) {
    // Native timeline: scan rotation and echo propagation have independent clocks.
    float y = t.y;
    label(font, "Angle " + std::to_string(model.ping.angle_grad) + " grad / " +
                number(model.ping.angle_grad * 0.9, 1) + " deg",
            t.x, y + 4 * s, 17);
    const auto speed = "Sim speed " + std::to_string(model.simulation_speed) + "x";
    if (button(font, speed.c_str(), {t.x + 254 * s, y, 146 * s, h}, content_mouse,
               model.simulation_speed > 1)) {
        model.simulation_speed = model.simulation_speed < 16 ? 2 * model.simulation_speed : 1;
    }
    const auto angle = static_cast<unsigned>(
        std::lround(slider({t.x + t.width * .48F, y, t.width * .50F, 25 * s},
                           model.ping.angle_grad / 399.0, content_mouse, cyan) *
                    399));
    if (angle != model.ping.angle_grad) {
        model.set_angle(angle);
    }
    y += h + 6;
    if (button(font, model.scan_playing ? "Pause 360 scan" : "Play 360 scan", {t.x, y, 150 * s, h},
               content_mouse, model.scan_playing) && !model.route_calibrating) {
        model.set_scan_playing(!model.scan_playing);
    }
    if (!model.sweep_coverage && button(font, "-", {t.x + 160 * s, y, 28 * s, h}, content_mouse)) {
        model.scan_speed_grad_s = std::max(2.0, model.scan_speed_grad_s - 10);
    }
    if (!model.sweep_coverage && button(font, "+", {t.x + 196 * s, y, 28 * s, h}, content_mouse)) {
        model.scan_speed_grad_s = std::min(80.0, model.scan_speed_grad_s + 10);
    }
    label(font, number(400 / model.head_rate_grad_s(), 1) + " s/turn",
            t.x + (model.sweep_coverage ? 165 : 238) * s, y + 5 * s, 15, muted);
    y += h + 6;
    if (button(font, model.playing ? "Pause pulse" : "Play pulse", {t.x, y, 110 * s, h},
               content_mouse)) {
        if (model.progress >= 1) {
            model.progress = 0;
        }
        model.playing = !model.playing;
    }
    if (button(font, "Replay", {t.x + 120 * s, y, 80 * s, h}, content_mouse)) {
        model.restart_playback();
    }
    const double progress =
        slider({t.x + 218 * s, y, t.width - 230 * s, h}, model.progress, content_mouse, amber);
    if (progress != model.progress) {
        model.progress = progress;
        model.playing = false;
        model.emitted_fronts.clear();
        model.emission_started = false;
        model.emission_phase_s = 0;
    }
    std::string timing = "Manual angle/image selection pauses the 360 scan.";
    if (model.wavefront_mode) {
        timing = model.emitted_fronts.empty()
                     ? "Front t=" + number(model.playback_time_s() * 1000) + " ms | " +
                           number(model.playback_seconds, 1) + " s/display cycle"
                     : std::to_string(model.emitted_fronts.size()) +
                           " emitted fronts, independent ages | " +
                           number(model.playback_seconds, 1) + " s travel display";
        if (model.emitted_fronts.empty() && model.show_diffuse && !model.compare_motion &&
            model.front_scratch.centre_split) {
            const auto &split = *model.front_scratch.centre_split;
            timing += "    |    Centre hit " + std::to_string(split.contact) +
                      "    Specular " + number(split.specular * 100, 1) +
                      "%    Diffuse " + number(split.diffuse * 100, 1) +
                      "%    Other " + number(std::max(0.0, 1 - split.specular - split.diffuse) * 100, 1) + "%";
        }
    } else if (model.all_returns) {
        timing = "Received paths: " + std::to_string(model.arrived_count()) + " / " +
                 std::to_string(model.received_count()) +
                 " arrived | common t=" + number(model.playback_time_s() * 1000) + " ms";
    } else if (const auto *echo = model.echo()) {
        timing = "Echo: range " + number(echo->apparent_range_m) + " m / return " +
                 number(echo->travel_time_s * 1000) + " ms; " +
                 (model.route_fraction(*echo) <= return_fraction(*echo) ? "outward"
                                                                        : "return to receiver");
    }
    label(font, timing, t.x, t.y + t.height - 21, 14, muted);
}

void draw_play_settings(Model &model, Font font, Box area, float h, Vector2 mouse) {
    const float width = (area.width - 20) / 3;
    const auto x = [&](int column) { return area.x + static_cast<float>(column) * (width + 10); };
    const auto adjustment = [&](int column, const std::string &caption, double &value,
                                double lower, double upper, double step) {
        label(font, caption, x(column), area.y + 4, 18, muted);
        if (button(font, "-", {x(column) + width - 66, area.y, 29, h}, mouse)) {
            value = std::max(lower, value - step);
            model.restart_playback();
        }
        if (button(font, "+", {x(column) + width - 29, area.y, 29, h}, mouse)) {
            value = std::min(upper, value + step);
            model.restart_playback();
        }
    };
    adjustment(0, "Display cycle: " + number(model.playback_seconds, 0) + " s",
               model.playback_seconds, 1, 30, 1);
    adjustment(1, "View window: " + (model.simulation_window_ms == 0
                                        ? std::string("Auto")
                                        : number(model.simulation_window_ms, 0) + " ms"),
               model.simulation_window_ms, 0, 100, 1);
    adjustment(2, "TX width: " + number(model.draft.settings.transmit_duration_us, 0) + " us",
               model.draft.settings.transmit_duration_us, 1, 1000, 20);
    const float y = area.y + h + 8;
    if (button(font, model.loop_playback ? "Loop: on" : "Loop: off",
               {x(0), y, width, h}, mouse, model.loop_playback)) {
        model.loop_playback = !model.loop_playback;
    }
    if (button(font, model.transport_fade ? "Relative energy fade: on" : "Relative energy fade: off",
               {x(1), y, width, h}, mouse, model.transport_fade)) {
        model.transport_fade = !model.transport_fade;
    }
    if (button(font, "Apply draft / TX width", {x(2), y, width, h}, mouse)) {
        model.apply(model.draft, model.ping.angle_grad);
    }
}

void draw_route_controls(Model &model, Font font, Box t, float s, float h, Vector2 content_mouse) {
    const float y = t.y;
    const auto speed = "Sim speed " + std::to_string(model.simulation_speed) + "x";
    if (button(font, speed.c_str(), {t.x, y, 146 * s, h}, content_mouse, model.simulation_speed > 1))
        model.simulation_speed = model.simulation_speed < 16 ? 2 * model.simulation_speed : 1;
    if (button(font, model.route_calibrating ? "Cancel cal." : (model.route_playing ? "Pause route" : "Play route"),
               {t.x + t.width - 140 * s, y, 130 * s, h}, content_mouse,
               model.route_playing || model.route_calibrating)) {
        model.set_route_playing(!(model.route_playing || model.route_calibrating));
    }
    constexpr std::array patterns{RoutePattern::Ellipse, RoutePattern::FigureEight,
                                  RoutePattern::WallPass, RoutePattern::Zigzag, RoutePattern::ObjectOrbit};
    constexpr std::array route_names{"Ellipse", "Figure eight", "Wall pass", "Zigzag", "Object orbit"};
    const auto route = static_cast<std::size_t>(model.route_pattern);
    if (button(font, route_names[route], {t.x + t.width - 269 * s, y, 122 * s, h},
               content_mouse)) {
        model.set_route_pattern(patterns[(route + 1) % patterns.size()]);
    }
    const bool estimated_route = model.route_control == RouteControl::Estimated;
    const bool orbit = model.route_pattern == RoutePattern::ObjectOrbit;
    const std::string target = model.config.obstacle_count
        ? "Object " + std::to_string(model.orbit_object) + " / " + std::to_string(model.config.obstacle_count)
        : "No objects";
    if (button(font, orbit ? target.c_str() : estimated_route ? "Steer by estimate" : "Scripted route",
               {t.x + t.width - 467 * s, y, 190 * s, h}, content_mouse, estimated_route)) {
        if (orbit) {
            model.select_next_orbit_object();
        } else {
            model.set_route_control(estimated_route ? RouteControl::Scripted : RouteControl::Estimated);
        }
    }
    const float width = (t.width - 20) / 3;
    const auto x = [&](int column) { return t.x + static_cast<float>(column) * (width + 10); };
    const auto calibration = "Calibration: " + std::to_string(400 / model.calibration_step) + " pings";
    if (button(font, calibration.c_str(), {x(0), y + h + 6, width, h}, content_mouse,
               model.calibration_step != 1)) {
        model.calibration_step = model.calibration_step < 4 ? 2 * model.calibration_step : 1;
    }
    const auto sweep = model.sweep_coverage ? "By angle: " + std::to_string(model.sweep_coverage) + "%"
                                           : "Scan: simultaneous";
    if (button(font, sweep.c_str(), {x(1), y + h + 6, width, h}, content_mouse, model.sweep_coverage != 0)) {
        model.set_sweep_coverage(model.sweep_coverage >= 100 ? 0 : model.sweep_coverage + 25);
    }
    const float half = (width - 6) / 2;
    if (button(font, "Motion bias", {x(2), y + h + 6, half, h}, content_mouse, model.route_motion_bias)) {
        model.route_motion_bias = !model.route_motion_bias;
    }
    if (button(font, model.incremental_walls ? "Incremental fit" : "Full fit",
               {x(2) + half + 6, y + h + 6, half, h}, content_mouse, model.incremental_walls))
        model.toggle_incremental_walls();
    std::string timing = "Select a route and press Play route.";
    if (!model.navigation_trail.empty()) {
        const auto &sample = model.navigation_trail.back();
        timing = std::string(sample.fresh_fix ? "Sonar fix" : "Dead reckoning") +
                 "   |   Nav error " + error_distance(sonar::length(sample.actual - sample.estimated)) +
                 (sample.approach ? "   |   Joining route" :
                  "   |   Waypoint " + error_distance(sonar::length(sample.actual - sample.target)) +
                  "   Max " + error_distance(model.route_worst_error_m)) +
                 "   |   Dashed: plan / cyan: simulated / amber: navigation";
    }
    if (model.route_calibrating) {
        timing = "Calibrating at rest | " + std::to_string(400 / model.active_calibration_step) +
                 " pings | " + number(model.calibration_remaining_s, 1) +
                 " s simulated | " + number(model.calibration_remaining_s / model.simulation_speed, 1) +
                 " s left at " + std::to_string(model.simulation_speed) + "x";
    } else if (model.sweep && model.navigation_trail.empty()) {
        timing = std::to_string(model.sweep->headings) + "/400 headings captured in " +
                 number(model.sweep->window_seconds, 1) + " s";
    }
    if (orbit) {
        const auto &stats = model.orbit_stats;
        timing = stats.scans || model.route_playing
            ? "Orbit: " + std::to_string(stats.scans) + "/" + std::to_string(Model::route_steps) +
                " scans | Fixes " + std::to_string(stats.fixes) + " | Found " + std::to_string(stats.found)
            : model.status;
        if (stats.found) {
            timing += " | Centre last " + (stats.last_error_m ? error_distance(*stats.last_error_m) : "--") +
                      " / avg " + error_distance(stats.sum_error_m / stats.found) +
                      " / max " + error_distance(stats.worst_error_m);
        }
        if (stats.last_footprint_gap_m) {
            timing += " | Footprint " + error_distance(*stats.last_footprint_gap_m);
        }
    }
    label(font, timing, t.x, t.y + t.height - 21, 14, muted);
}

void draw_recording_controls(Model &model, Font font, Box t, float h, Vector2 mouse) {
    auto &rec = model.recording;
    const float w = (t.width - 48) / 3;
    const auto column = [&](int i) { return t.x + 12 + (w + 12) * static_cast<float>(i); };
    const auto item = [&](int col, int slot, const char *name, bool selected = false) {
        const float half = (w - 6) / 2;
        return button(font, name, {column(col) + static_cast<float>(slot) * (half + 6),
                      t.y + h + 9, half, h}, mouse, selected);
    };
    const auto hint = [&](int col, const std::string &caption) {
        label(font, caption, column(col), t.y + 2*h + 19, 16, muted);
    };
    label(font, "Recording", column(0), t.y + 8, 18, cyan);
    if (item(0,0,rec.playing ? "Pause" : rec.next == rec.rows ? "Replay" : "Resume",rec.playing)) {
        if (rec.next == rec.rows) rec.replay();
        else rec.playing = !rec.playing;
    }
    if (item(0,1,"Full file")) rec.append(rec.rows);
    hint(0, std::to_string(rec.next) + " / " + std::to_string(rec.rows) + " rows");
    label(font, "Raw comparison", column(1), t.y + 8, 18, cyan);
    const bool compatible = model.raw.range_m == rec.frame.range_m;
    if (item(1,0,"Side by side",model.comparing_recording() && (!compatible || !model.compare_overlay))) {
        model.compare_motion = true;
        model.compare_overlay = false;
    }
    if (compatible && item(1,1,"Overlay",model.comparing_recording() && model.compare_overlay)) {
        model.compare_motion = model.compare_overlay = true;
    }
    hint(1, compatible ? "Cyan sim  /  Red file  /  White both" :
         "Overlay needs " + number(rec.frame.range_m,1) + " m range");
    const bool edges = model.recording_fit == RecordingFit::Plateau;
    label(font, "File detection", column(2), t.y + 8, 18, cyan);
    if (!rec.msis && button(font, edges ? "Broad edges" : "Standard",
                            {column(2)+w-128,t.y+4,128,h},mouse,edges))
        model.analyze_file(edges ? RecordingFit::Direct : RecordingFit::Plateau);
    if (item(2,0,"Walls",model.show_recorded_walls)) model.show_recorded_walls = !model.show_recorded_walls;
    if (item(2,1,"Objects",model.show_recorded_objects)) model.show_recorded_objects = !model.show_recorded_objects;
    const auto &fit = model.recording_estimate;
    hint(2, model.analyzed_revision != rec.frame.revision ? "Pause for detection" :
         std::to_string(fit.walls.size()) + " walls  /  " + std::to_string(fit.objects.size()) + " candidates");
    label(font, "White lines are fitted walls. Purple circles are object candidates from recorded bytes.",
          column(0), t.y + t.height - 24, 15, muted);
}

void draw_mission_dashboard(const Model &model, Font font, Box area) {
    const auto &m = model.mission;
    const auto &cfg = model.config;
    Mission preview;
    if (m.zones.empty()) preview.reset(cfg.varied_obstacles);
    const auto &zones = m.zones.empty() ? preview.zones : m.zones;
    const float col = area.width / 4;
    const float row = (area.height - 29) / 4;
    const auto field = [&](int i, int j, const std::string &value, Color color = text) {
        const float x = area.x + col * static_cast<float>(i) + 10;
        const float y = area.y + static_cast<float>(j) * row;
        const float width = MeasureTextEx(font,value.c_str(),18,0.5F).x;
        const float size = std::min(18.0F, 18 * (col - 22) / std::max(1.0F,width));
        DrawTextEx(font,value.c_str(),{x,y+(row-size)/2},size,0.5F,color);
    };
    for (int i = 0; i < 4; ++i)
        DrawRectangleRec({area.x + static_cast<float>(i)*col,area.y,col-5,4*row}, {15,27,40,255});
    const bool fixed = !m.trail.empty();
    const auto &actual = cfg.pose.position_m;
    const auto xy = [](double x, double y) { return number(x)+"   /   "+number(y)+" m"; };
    const auto error = fixed ? error_distance(std::hypot(m.position[0]-actual.x,m.position[1]-actual.y)) : "--";
    const auto task = m.task < zones.size() ? std::string("  /  ")+zones[m.task].name : "";
    field(0,0,std::string(m.mode())+task,cyan);
    field(0,1,number(m.seconds,1)+" s    "+number(m.speed)+" m/s    #"+std::to_string(cfg.course_seed));
    field(0,2,m.phase == MissionPhase::Transit ?
          "Waypoints  "+std::to_string(m.next)+" / "+std::to_string(m.path.size()) :
          "Sweep  "+std::to_string(m.headings)+" / 400");
    field(0,3,"Scouts "+std::to_string(m.scouts_used)+"    Replans "+std::to_string(m.replans),muted);
    field(1,0,"Pool XY    /    error "+error,cyan);
    field(1,1,fixed ? "Est   "+xy(m.position[0],m.position[1]) : "Est   awaiting fix");
    field(1,2,"Sim  "+xy(actual.x,actual.y),amber);
    field(1,3,"Last sonar fix  "+error_distance(model.scan_position_error_m),muted);
    const auto count = model.scene_position_count;
    field(2,0,"Fixes "+std::to_string(count)+"    Rejected "+std::to_string(m.rejected_fixes),cyan);
    field(2,1,"Mean  "+(count ? error_distance(model.scene_position_error_sum_m/count) : "--")+
          "   Max  "+(count ? error_distance(model.scene_position_worst_m) : "--"));
    unsigned within = 0, measured = 0;
    double total = 0;
    for (const auto &result : m.results) if (result.error_m) {
        total += *result.error_m;
        ++measured;
        if (*result.error_m <= 1) ++within;
    }
    field(2,2,"Targets within 1 m   "+std::to_string(within)+" / "+std::to_string(m.results.size()));
    field(2,3,"Mean target error  "+(measured ? error_distance(total/measured) : "--"),muted);
    const auto confirmed = std::count_if(model.object_tracks.begin(),model.object_tracks.end(),
        [&](const auto &track) { return track.confirmed(model.object_threshold); });
    const auto &scan = model.candidate_accuracy;
    field(3,0,"Tracks   "+std::to_string(confirmed)+" / "+std::to_string(model.object_tracks.size())+" confirmed",cyan);
    field(3,1,"Scan   "+std::to_string(scan.matches.size())+" matched   "+std::to_string(scan.unmatched)+" extra");
    const auto &scores = model.scene_object_errors;
    field(3,2,"Track error  "+(scores.matched ? error_distance(scores.sum_m/scores.matched) : "--"));
    const auto edges = m.outlines.empty() ? 0 : m.outlines.back().size();
    field(3,3,std::to_string(edges)+" edges    "+std::to_string(m.obstacles.size())+" obstacles",muted);
    const float width = area.width / static_cast<float>(zones.size());
    for (std::size_t i = 0; i < zones.size(); ++i) {
        const float x = area.x + static_cast<float>(i)*width;
        const float y = area.y + area.height - 25;
        const bool active = m.active() && i == m.task;
        const auto *result = i < m.results.size() ? &m.results[i] : nullptr;
        const auto value = result ? (result->error_m ? error_distance(result->error_m) : result->outcome)
                                  : active ? std::string("active") : "--";
        const auto color = active ? cyan : !result ? muted :
            result->error_m && *result->error_m <= 1 ? green : amber;
        DrawRectangleRec({x,y,width-5,23},Fade(color,0.10F));
        const float needed = MeasureTextEx(font,zones[i].name,18,0.5F).x +
                             MeasureTextEx(font,value.c_str(),18,0.5F).x;
        const float size = std::min(18.F,18*(width-28)/needed);
        DrawTextEx(font,zones[i].name,{x+6,y+(23-size)/2},size,0.5F,color);
        DrawTextEx(font,value.c_str(),{x+width-12-MeasureTextEx(font,value.c_str(),size,0.5F).x,
                                      y+(23-size)/2},size,0.5F,color);
    }
}

void draw_coordinates(const Model &model, Font font, Box area) {
    const auto estimate = pool_coordinates(model.estimate).center_xy_m;
    const auto &pool = model.config.pool;
    const auto truth = model.pool_to_sonar({pool.length_m / 2, pool.width_m / 2,
                                           model.config.pose.position_m.z});
    const float x = area.x, y = area.y;
    label(font, "Sonar from pool centre (m)", x, y, 18, cyan);
    label(font, estimate && !model.estimate_rejected
                    ? "Estimate  X " + number(-(*estimate)[0]) + "    Y " + number(-(*estimate)[1])
                    : "Estimate unavailable",
          x, y + 19, 18);
    label(font, "Simulated  X " + number(-truth.x) + "    Y " + number(-truth.y),
          x, y + 38, 18, amber);
    const auto count = model.scene_position_count;
    label(font, "Current error: " + error_distance(model.scan_position_error_m), x, y + 57, 18);
    label(font, "Mean error: " + (count ? error_distance(model.scene_position_error_sum_m / count)
                                       : "--"), x, y + 76, 18);
    label(font, "Worst error: " + (count ? error_distance(model.scene_position_worst_m) : "--"),
          x, y + 95, 18);

    const float split = std::min(365.0F, area.width * 0.32F);
    const float object_x = x + split;
    const auto &objects = model.show_track_scores ? model.object_accuracy : model.candidate_accuracy;
    ObjectErrorTotals frame;
    frame.add(objects);
    const auto &totals = model.show_track_scores ? model.scene_object_errors : frame;
    const auto summary = std::string(model.show_track_scores ? "Tracks   " : "Scan   ") +
                         std::to_string(objects.matches.size()) + "/" +
                         std::to_string(model.config.obstacle_count) + " matched   |   " +
                         std::to_string(objects.unmatched) + " unmatched   |   " +
                         (model.show_track_scores ? "Scene mean " : "Mean ") +
                         (totals.matched ? error_distance(totals.sum_m / totals.matched) : "--") +
                         "   Max " + (totals.matched ? error_distance(totals.worst_m) : "--");
    label(font, summary, object_x, y, 18, cyan);
    const float column_width = (area.width - split) / 6;
    const auto &fix = model.precise_fix;
    const float row_height = std::min(25.0F, area.height / (fix ? 7 : 6));
    if (fix) {
        const auto &nearest = fix->nearest_box;
        const auto accuracy = nearest ? "Nearest #" + std::to_string(nearest->box_id) +
                                            " centre error " + error_distance(nearest->center_error_m)
                                      : "No simulated object";
        label(font, "Precision scan | " + accuracy + " | Spread " + error_distance(fix->spread_m),
              object_x, y + row_height, 18, cyan);
    }
    for (std::size_t i = 0; i < std::min<std::size_t>(30, objects.matches.size()); ++i) {
        const auto &match = objects.matches[i];
        const auto value = "#" + std::to_string(match.box_id) + "  " + error_distance(match.error_m);
        const float size = std::min(18.0F, (column_width - 6) * 18 /
                                              MeasureTextEx(font, value.c_str(), 18, 0.5F).x);
        DrawTextEx(font, value.c_str(),
                   {object_x + static_cast<float>(i % 6) * column_width,
                    y + static_cast<float>((fix ? 2 : 1) + i / 6) * row_height}, size, 0.5F, green);
    }
}

void draw_test_results(const Model &model, Font font, float x, float y, float width) {
    const auto &test = model.live_test;
    const auto &objects = test.object_errors;
    const bool have_box_errors = test.object_samples.size() == objects.matched;
    const auto row = [&](const std::string &value, int line, Color color = text) {
        label(font, value, x, y + 21 * static_cast<float>(line), 18, color);
    };
    if (model.test_percentiles) {
        const float position_x = x + width * 0.27F, object_x = x + width * 0.64F;
        label(font, "Position error", position_x, y, 18, cyan);
        label(font, "Object error", object_x, y, 18, cyan);
        float py = y;
        for (const unsigned percent : {50U, 90U, 95U}) {
            py += 29;
            label(font, "P" + std::to_string(percent), x, py);
            label(font, error_distance(test.position_samples.percentile(percent)), position_x, py);
            label(font, have_box_errors ? error_distance(test.object_samples.percentile(percent)) : "--",
                  object_x, py);
        }
        wrapped(font, "P90 is the error at or below which 90% of measured results fall. Position "
                      "uses valid fixes. Object error uses matched tracks.",
                x, py + 43, width, 18, muted);
        return;
    }
    row("Scans: " + std::to_string(test.samples) + "   |   Rejected jumps: " +
            std::to_string(test.rejected), 0, muted);
    row("Sonar position", 1, cyan);
    row("Fix available: " + rate(test.positions, test.samples), 2);
    row("Within 10 cm: " + rate(test.within_ten_cm, test.samples), 3);
    row("Within 1 m: " + rate(test.positions - test.over_one_m, test.samples), 4);
    row("Mean error: " + (test.positions ? error_distance(test.error_sum_m / test.positions) : "--"),
        5);
    row("Worst error: " + (test.positions ? error_distance(test.worst_error_m) : "--"), 6);
    row("Simulated objects (per scan)", 7, cyan);
    row("Matched: " + rate(objects.matched, test.object_opportunities), 8);
    row("Within 1 m of centre: " +
            (have_box_errors ? rate(test.objects_within_one_m, test.object_opportunities) : "--"), 9);
    row("Mean box error: " + (objects.matched ? error_distance(objects.sum_m / objects.matched) : "--"),
        10);
    row("Worst box error: " + (objects.matched ? error_distance(objects.worst_m) : "--"), 11);
}

} // namespace

void render_world(const Model &model, RenderTexture2D world, Font font) {
    draw_world3d(model, world, font);
}

static std::string raw_summary(const SonarTexture &image, unsigned bins) {
    // Compare identical polar samples, independent of display size and palette.
    std::array<unsigned,256> histogram{};
    const auto first = static_cast<unsigned>(std::lround(sonar::minimum_range_m*bins/image.range_m));
    unsigned count = 0;
    for (unsigned h=0; h<400; ++h) {
        if (!image.measured.test(h)) continue;
        for (unsigned i=first; i<bins; ++i) {
            ++histogram[image.levels[h*bins+i]];
            ++count;
        }
    }
    if (!count) return "Waiting for pings";
    unsigned median = 0, cumulative = histogram[0];
    while (cumulative <= count/2) cumulative += histogram[++median];
    return "From 0.75 m   |   Median "+std::to_string(median)+"   |   255: "+
           number(100.*histogram[255]/count,2)+"%";
}

static void upload_polar(SonarTexture &image, unsigned bin_count) {
    if (image.texture.id && image.texture.width == static_cast<int>(bin_count)) {
        UpdateTexture(image.texture, image.levels.data());
    } else {
        if (image.texture.id) {
            UnloadTexture(image.texture);
        }
        image.texture = LoadTextureFromImage(
            {image.levels.data(), static_cast<int>(bin_count), 400,
             1, PIXELFORMAT_UNCOMPRESSED_GRAYSCALE});
        if (!image.texture.id) {
            throw std::runtime_error("Could not create the sonar polar texture.");
        }
    }
}

void update_sonar_texture(const Model &model, SonarTexture &image, SonarImageMode mode) {
    if (mode == SonarImageMode::Display && model.raw_view)
        mode = model.show_recording ? SonarImageMode::File : SonarImageMode::Live;
    const bool native = mode == SonarImageMode::Live || mode == SonarImageMode::File || mode == SonarImageMode::Map;
    const bool display = mode == SonarImageMode::Display;
    const bool estimated = display && model.estimated_pool;
    const auto channel = display ? model.channel : Channel::Combined;
    const bool combined_raw = display && !estimated && channel == Channel::Combined;
    const bool inverted = combined_raw && model.inverse_object_image;
    const bool stacked = combined_raw && model.object_stack.has_value();
    const bool history = mode == SonarImageMode::CorrectedSweep && model.show_history &&
                         model.sweep && !model.history.empty();
    const bool mixed = combined_raw || !display;
    const auto filter = mixed ? model.noise_filter : NoiseFilter::Off;
    const bool near_filter = mixed && model.near_filter;
    const bool mute_hull = mixed && model.mute_hull && model.config.auv_body;
    const bool same_display = image.texture.id &&
        image.mode == mode && image.channel == channel && image.estimated_pool == estimated &&
        (!(estimated || stacked) || image.estimate_revision == model.estimate_revision) &&
        image.inverted == inverted && image.stacked == stacked && image.noise_filter == filter &&
        image.history == history && image.near_filter == near_filter && image.mute_hull == mute_hull &&
        image.gain_db == model.gain_db && image.dynamic_range_db == model.dynamic_range_db;
    if (!native && same_display && image.revision == model.scan_revision) {
        return;
    }
    if (image.shader.id == 0) {
        image.shader = LoadShaderFromMemory(nullptr, sonar_fragment_shader);
        image.footprint_location = GetShaderLocation(image.shader, "rangeFootprint");
        image.palette_location = GetShaderLocation(image.shader, "stops[0]");
        image.tint_location = GetShaderLocation(image.shader, "tint");
        if (image.footprint_location < 0 || image.palette_location < 0) {
            throw std::runtime_error("Could not load the sonar polar rendering shader.");
        }
    }

    if (native) {
        const auto &input = mode == SonarImageMode::File ? model.recording.frame :
                            mode == SonarImageMode::Map ? model.mapped_scan : model.raw;
        const bool front = mode == SonarImageMode::Live && (model.front_only ||
                           (model.comparing_recording() && !model.recording.msis));
        const unsigned suppression = model.filtered_view && !model.compare_motion &&
            mode!=SonarImageMode::Map ? model.suppression : 0;
        if (image.mode == mode && image.revision == input.revision && image.front_only == front &&
            image.suppression==suppression) return;
        image.suppression=suppression;
        image.mode = mode;
        image.revision = input.revision;
        image.front_only = front;
        image.range_m = input.range_m;
        image.measured = input.present;
        image.sources.clear();
        image.levels = input.bytes;
        if (front) {
            std::fill(image.levels.begin()+101*input.bins,image.levels.begin()+300*input.bins,0);
            for (unsigned h = 101; h < 300; ++h) image.measured.reset(h);
        }
        suppress_spikes(image.levels,input.bins,suppression);
        image.sample_summary = raw_summary(image,input.bins);
        upload_polar(image,input.bins);
        return;
    }
    const auto bin_count = model.config.settings.range_samples;
    // Stationary mission sweeps append contiguous bearings. Changes to the
    // reference level, cross-heading filters or sweep reset invalidate all rows.
    const bool append = same_display && model.mission.active() && combined_raw &&
        !near_filter && !stacked && !model.sweep && image.revision + 1 == model.scan_revision &&
        image.estimate_revision == model.estimate_revision && image.scan_reference == model.scan_reference &&
        image.mission_headings > 0 && model.mission.headings > image.mission_headings &&
        image.levels.size() == model.scan.size() * bin_count;
    const unsigned updated = model.mission.headings - (append ? image.mission_headings : 0U);
    if (!append) image.levels.assign(model.scan.size() * bin_count, 0);
    const bool correct = model.sweep && (mode == SonarImageMode::CorrectedSweep ||
        (estimated && model.estimate.status != PoolInferenceStatus::Insufficient));
    const double bin_width = model.config.settings.max_range_m / static_cast<double>(bin_count);
    image.sources.assign(correct ? image.levels.size() : 0, -1);
    const auto background_profile = near_filter ? near_background(stacked ? *model.object_stack : model.scan,
                                                                 mute_hull) : std::vector<double>{};
    for (unsigned heading = 0; heading < model.scan.size(); ++heading) {
        if (append && (model.ping.angle_grad + model.scan.size() - heading) % model.scan.size() >= updated)
            continue;
        const auto *past = history && model.scan[heading].empty() ? &model.history[heading] : nullptr;
        const auto pose = past ? past->pose : correct ? model.sweep->poses[heading] : HeadingPose{};
        const double bearing = (heading * 0.9 + pose.yaw_deg) * (3.14159265358979323846 / 180);
        const double x = std::cos(bearing), y = std::sin(bearing);
        const auto &profile = past ? past->samples : stacked ? (*model.object_stack)[heading] : model.scan[heading];
        const double cutoff = display_noise_cutoff(profile, filter);
        const double fade = past ? 0.75 - 0.07 * past->age : 1;
        for (std::size_t bin = 0; bin < profile.size(); ++bin) {
            double energy = mixed ? profile[bin].combined_intensity() : model.image_energy(heading, bin);
            if (mute_hull) energy -= profile[bin].hull_intensity;
            if (bin < background_profile.size()) energy -= background_profile[bin];
            auto level = static_cast<unsigned char>(255 * fade * model.display_level(energy - cutoff));
            if (inverted && model.scan[heading][bin].center_range_m >= sonar::minimum_range_m) {
                level = static_cast<unsigned char>(255 - level);
            }
            if (!correct) {
                image.levels[heading * bin_count + bin] = level;
            } else {
                const double r = profile[bin].center_range_m;
                const double px = pose.origin[0] + r * x, py = pose.origin[1] + r * y;
                const auto range_bin = static_cast<std::size_t>(std::hypot(px, py) / bin_width);
                if (range_bin < bin_count) {
                    const auto angle = (static_cast<int>(std::lround(std::atan2(py, px) *
                                         (200 / 3.14159265358979323846))) + 400) % 400;
                    const auto cell = static_cast<std::size_t>(angle) * bin_count + range_bin;
                    const int previous = image.sources[cell];
                    const auto old_age = previous < 0 ? 99U : history
                        ? model.history[static_cast<std::size_t>(previous) / bin_count].age : 0U;
                    const auto age = past ? past->age : 0U;
                    if (age < old_age || (age == old_age && level > image.levels[cell])) {
                        image.levels[cell] = level;
                        image.sources[cell] = static_cast<int>(heading * bin_count + bin);
                    }
                }
            }
        }
    }
    upload_polar(image,bin_count);
    image.revision = model.scan_revision;
    image.mission_headings = model.mission.active() ? model.mission.headings : 0;
    image.scan_reference = model.scan_reference;
    image.estimate_revision = model.estimate_revision;
    image.mode = mode;
    image.channel = channel;
    image.estimated_pool = estimated;
    image.stacked = stacked;
    image.history = history;
    image.inverted = inverted;
    image.noise_filter = filter;
    image.near_filter = near_filter;
    image.mute_hull = mute_hull;
    image.gain_db = model.gain_db;
    image.dynamic_range_db = model.dynamic_range_db;
}

// Match the shader's nearest bearing and maximum over the radial pixel footprint.
static void inspect_pixel(const Model &model, const SonarTexture &image, Box area, Rectangle square,
                          int radius_pixels, Vector2 mouse, Font font) {
    const double x = 1 - 2 * (mouse.y - square.y) / square.height;
    const double y = 1 - 2 * (mouse.x - square.x) / square.width;
    const double radius = std::hypot(x, y);
    if (radius >= 1) return;
    constexpr double pi = 3.14159265358979323846;
    const int bearing = (static_cast<int>(std::lround(std::atan2(y, x) * 200 / pi)) + 400) % 400;
    const int bins = image.texture.width;
    const int bin = static_cast<int>(radius * bins);
    const int span = image.native() ? 0 : std::max(1, bins / radius_pixels);
    int best = bearing * bins + bin;
    for (int i = std::max(0, bin - span); i <= std::min(bins - 1, bin + span); ++i) {
        const int at = bearing * bins + i;
        if (image.levels[at] > image.levels[best]) best = at;
    }
    const int source = image.sources.empty() ? best : image.sources[best];
    const float tx = mouse.x < area.x + area.width / 2 ? area.x + area.width - 235 : area.x + 8;
    const float ty = mouse.y < area.y + area.height / 2 ? area.y + area.height - 120 : area.y + 85;
    DrawRectangleRounded({tx, ty, 227, 85}, 0.14F, 4, Fade(background, 0.96F));
    if (image.native()) {
        if (!image.measured.test(bearing)) {
            label(font,"No ping here",tx+9,ty+7,18,muted);
            return;
        }
        label(font,"Sample  "+std::to_string(image.levels[best])+" / 255",tx+9,ty+7,18,cyan);
        const bool file = image.mode == SonarImageMode::File;
        label(font,std::string(file ? "File " : "Sim ")+std::to_string(file && !model.recording.msis ? (600-bearing)%400 : bearing)+
              " grad   Bin "+std::to_string(bin),tx+9,ty+32);
        label(font,number((bin+0.5)*image.range_m/bins,3)+" m",tx+9,ty+56,18,muted);
        return;
    }
    label(font, "Display  " + std::to_string(image.levels[best]) + " / 255", tx+9, ty+7, 18, cyan);
    if (source < 0 || (!image.history && model.scan[source / bins].empty())) {
        label(font, "No sample here", tx+9, ty+32, 18, muted);
        return;
    }
    const unsigned heading = static_cast<unsigned>(source / bins);
    const auto index = static_cast<std::size_t>(source % bins);
    const auto *past = image.history && model.scan[heading].empty() ? &model.history[heading] : nullptr;
    const auto &sample = past ? past->samples[index] : model.scan[heading][index];
    const double energy = image.stacked && model.object_stack ? (*model.object_stack)[heading][index].combined_intensity()
        : image.channel == Channel::Combined ? sample.combined_intensity() : model.channel_energy(sample);
    label(font, "Ping  " + number(heading * 0.9, 1) + " deg   " + number(sample.center_range_m) + " m",
          tx+9, ty+32);
    const auto db = energy > 0 && model.scan_reference > 0
        ? number(10 * std::log10(energy / model.scan_reference), 1) + " dB" : "no return";
    label(font, (past ? "Age " + std::to_string(past->age) + " scans   " :
                 image.stacked ? "Median  " : "Raw  ") + db, tx+9, ty+56, 18, past ? amber : muted);
}

void update_camera_input(Model &model, const Layout &layout, CameraInput &input, Vector2 mouse) {
    const auto drawer = drawer_area(model, layout);
    const bool over_drawer =
        (model.settings_open || model.details_open || model.display_open || model.test_open) &&
        CheckCollisionPointRec(mouse, {drawer.x, drawer.y, drawer.width, drawer.height});
    const bool enabled = IsWindowFocused() && !model.help_open &&
                         model.projection == Projection::Perspective &&
                         !(model.compare_motion && (model.sweep || model.comparing_recording()) && !model.hide_sonar);
    const Rectangle viewport{layout.world.x, layout.world.y, layout.world.width, layout.world.height};
    const auto delta = GetMouseDelta();
    const float sensitivity = 150.0F / std::min(viewport.width, viewport.height * 1.5F);
    if (input.dragging) {
        if (!enabled || !IsMouseButtonDown(input.button) || IsKeyPressed(KEY_ESCAPE)) {
            if (IsWindowFocused()) {
                SetMousePosition(static_cast<int>(input.anchor.x), static_cast<int>(input.anchor.y));
            }
            ShowCursor();
            input.dragging = false;
        } else {
            model.orbit_camera(delta.x * sensitivity, delta.y * sensitivity);
            // Keep normal pointer events (also works with absolute pointing
            // devices). Recenter only at the window edge for continuous orbit.
            if (mouse.x < 12 || mouse.y < 12 || mouse.x > static_cast<float>(GetScreenWidth()) - 12 ||
                mouse.y > static_cast<float>(GetScreenHeight()) - 12) {
                SetMousePosition(GetScreenWidth() / 2, GetScreenHeight() / 2);
            }
        }
    } else if (enabled && !over_drawer && CheckCollisionPointRec(mouse, viewport)) {
        model.zoom_camera(GetMouseWheelMove());
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) || IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) {
            input.dragging = true;
            input.button =
                IsMouseButtonPressed(MOUSE_BUTTON_LEFT) ? MOUSE_BUTTON_LEFT : MOUSE_BUTTON_RIGHT;
            input.anchor = mouse;
            // A quick drag can put both press and motion in one frame. Ignore
            // movement entering the viewport from a control or another window.
            const Vector2 previous{mouse.x - delta.x, mouse.y - delta.y};
            if (CheckCollisionPointRec(previous, viewport)) {
                model.orbit_camera(delta.x * sensitivity, delta.y * sensitivity);
                input.anchor = previous;
            }
            HideCursor();
        }
    }
    model.camera_dragging = input.dragging;
}

void draw_interface(Model &model, RenderTexture2D world, const SonarTexture &sonar_image,
                    const SonarTexture *raw_comparison, Vector2 mouse,
                    Font font, const Layout &layout, const SonarTexture *map_scan) {
    ClearBackground(background);
    hand_cursor_requested = false;
    const float s = layout.scale;
    const auto box = [](Box b) { return Rectangle{b.x, b.y, b.width, b.height}; };
    const auto text_at = [&](const std::string &value, float x, float y, int size = 18,
                             Color color = text) {
        label(font, value, x, y, std::max(18, static_cast<int>(static_cast<float>(size) * s)),
              color);
    };
    Vector2 active_mouse = model.help_open || model.camera_dragging || model.position_dragging
                               ? Vector2{-10000, -10000}
                               : mouse;
    const float h = std::max(25.0F, 29 * s);
    const Vector2 mark{layout.header.x + 20 * s, layout.header.y + 19 * s};
    DrawCircleLinesV(mark, 17 * s, cyan);
    DrawCircleLinesV(mark, 9 * s, Fade(cyan, 0.65F));
    DrawCircleSector(mark, 16 * s, -80, -35, 16, Fade(cyan, 0.55F));
    DrawCircleV(mark, 2 * s, cyan);
    text_at("Ping360", layout.header.x + 52 * s, layout.header.y + 2 * s, 30);
    const auto layout_name = model.config.varied_obstacles == sonar::robosub_2026_layout ? "RoboSub 2026  /  Practice & semis" :
                             model.config.varied_obstacles == sonar::robosub_2026_finals ? "RoboSub 2026  /  Finals" :
                             number(model.config.pool.length_m, 1) + " x " + number(model.config.pool.width_m, 1) +
                                 " m   /   " + std::to_string(model.config.obstacle_count) + " objects";
    text_at(layout_name,
            layout.header.x + 200 * s, layout.header.y + 9 * s, 18, muted);
    float header_x = layout.header.x + layout.header.width - 568 * s;
    if (button(font, "Profile", {header_x, layout.header.y, 85 * s, h}, active_mouse,
               model.profile_open)) {
        model.profile_open = !model.profile_open;
    }
    header_x += 94 * s;
    if (button(font, "Details", {header_x, layout.header.y, 85 * s, h}, active_mouse,
               model.details_open)) {
        model.details_open = !model.details_open;
        model.test_open = false;
        model.settings_open = false;
        model.display_open = false;
    }
    header_x += 94 * s;
    if (button(font, "Display", {header_x, layout.header.y, 85 * s, h}, active_mouse,
               model.display_open)) {
        model.display_open = !model.display_open;
        model.test_open = false;
        model.settings_open = false;
        model.details_open = false;
    }
    header_x += 94 * s;
    if (button(font, "Settings", {header_x, layout.header.y, 85 * s, h}, active_mouse,
               model.settings_open)) {
        model.settings_open = !model.settings_open;
        model.test_open = false;
        model.details_open = false;
        model.display_open = false;
    }
    header_x += 94 * s;
    if (button(font, model.test_recording() ? "Test REC" : "Test",
               {header_x, layout.header.y, 85 * s, h}, active_mouse, model.test_open)) {
        model.test_open = !model.test_open;
        model.settings_open = false;
        model.details_open = false;
        model.display_open = false;
    }
    header_x += 94 * s;
    if (button(font, "Help [H]", {header_x, layout.header.y, 95 * s, h}, active_mouse) ||
        IsKeyPressed(KEY_H)) {
        model.help_open = !model.help_open;
        if (model.help_open) {
            constexpr std::array topics{"Pool", "Scatter", "Current", "Receiver", "Object filter", "Saved", "AUV", "Pool"};
            if (model.settings_open) model.help_topic = topics[static_cast<unsigned>(model.settings_tab)];
            else if (model.display_open) model.help_topic = "Display";
            else if (model.details_open) model.help_topic = "Rays and waves";
            else if (!model.test_open && model.transport_tab == TransportTab::Mission) model.help_topic = "Mission";
            else if (model.test_open || model.transport_tab == TransportTab::Coords)
                model.help_topic = "Coords and Test";
            else if (model.transport_tab == TransportTab::Settings) model.help_topic = "Play and timing";
            else if (model.estimated_pool || model.compare_motion) model.help_topic = "Sonar image";
            else model.help_topic = "Start here";
        }
    }
    const bool drawer = model.settings_open || model.details_open || model.display_open || model.test_open;
    if (model.help_open || !IsWindowFocused()) {
        model.position_dragging = false;
    }
    const bool over_drawer =
        drawer && CheckCollisionPointRec(mouse, box(drawer_area(model, layout)));
    const Vector2 content_mouse =
        model.help_open || model.camera_dragging || model.position_dragging || over_drawer
            ? Vector2{-10000, -10000}
            : mouse;
    if (!model.help_open) {
        if (IsKeyPressed(KEY_LEFT)) {
            model.change_angle(-1);
        }
        if (IsKeyPressed(KEY_RIGHT)) {
            model.change_angle(1);
        }
        if (IsKeyPressed(KEY_UP)) {
            model.cycle_echo(-1);
        }
        if (IsKeyPressed(KEY_DOWN)) {
            model.cycle_echo(1);
        }
        if (IsKeyPressed(KEY_SPACE)) {
            model.playing = !model.playing;
        }
    }
    if (!raw_comparison) {
        const auto ray = layout.ray_panel;
        DrawRectangleRec(box(ray), panel);
        text_at("View", ray.x + 10 * s, ray.y + 10 * s, 18, muted);
        if (button(font, model.sonar_aligned ? "Pool frame" : "Align sonar",
                   {ray.x + 65 * s, ray.y + 5 * s, 130 * s, h}, content_mouse, model.sonar_aligned)) {
            model.move_sonar_mode = false;
            model.position_dragging = false;
            if (model.sonar_aligned) {
                model.sonar_aligned = false;
            } else {
                model.align_with_sonar();
            }
        }
        if (model.autonomy_visible()) {
            float next = ray.x + 205 * s;
            const auto layer = [&](const char *name, bool &enabled) {
                if (button(font, name, {next, ray.y + 5*s, 80*s, h}, content_mouse, enabled))
                    enabled = !enabled;
                next += 86*s;
            };
            layer("Sonar", model.map_sonar);
            layer("Edges", model.show_outlines);
            layer("Truth", model.map_truth);
        } else if (button(font, model.move_sonar_mode ? "Done moving" : "Move sonar",
                   {ray.x + 205 * s, ray.y + 5 * s, 120 * s, h}, content_mouse,
                   model.move_sonar_mode)) {
            model.move_sonar_mode = !model.move_sonar_mode;
            model.position_dragging = false;
            if (model.move_sonar_mode) {
                model.settings_open = model.details_open = model.display_open = model.test_open = false;
                model.set_route_playing(false);
                model.projection = Projection::Top;
                model.sonar_aligned = false;
                model.set_scan_playing(false);
                model.status =
                    "Drag the hull or TX / RX in Top view. Release to recalculate.";
            }
        }
        float x = ray.x + ray.width - 245 * s;
        const char *views[] = {"3D", "Top", "Side", "Reset"};
        for (int i = 0; !model.autonomy_visible() && i < 4; ++i) {
            if (button(font, views[i], {x, ray.y + 5 * s, 54 * s, h}, content_mouse,
                       i < 3 && static_cast<int>(model.projection) == i)) {
                if (i < 3) {
                    model.show_autonomy = false;
                    model.move_sonar_mode = false;
                    model.position_dragging = false;
                    model.projection = static_cast<Projection>(i);
                } else {
                    model.reset_camera();
                }
            }
            x += 60 * s;
        }
        if (button(font, "Ray paths", {ray.x + 10 * s, ray.y + h + 11 * s, 100 * s, h}, content_mouse,
                   !model.wavefront_mode && !model.autonomy_visible())) {
            model.show_autonomy = false;
            model.wavefront_mode = false;
            model.restart_playback();
        }
        if (button(font, "Wavefront", {ray.x + 118 * s, ray.y + h + 11 * s, 110 * s, h}, content_mouse,
                   model.wavefront_mode && !model.autonomy_visible())) {
            model.show_autonomy = false;
            model.wavefront_mode = true;
            model.restart_playback();
        }
        if (!model.wavefront_mode && model.sweep && !model.move_sonar_mode) {
            const auto age = -model.sweep->poses[model.ping.angle_grad].time_s;
            const std::string caption = model.live_ping_preview ? "Live ping | preview only" :
                model.ping.profile.empty() ? "Outside captured sector" :
                age > 0 ? "Captured " + number(age, 2) + " s earlier" : "Latest captured ping";
            text_at(caption, ray.x + 238 * s, ray.y + h + 15 * s, 16, muted);
        }
        if (model.wavefront_mode && !model.autonomy_visible() &&
            button(font, !model.show_diffuse ? "Diffuse: off" :
                         model.full_diffuse ? "Diffuse: full" : "Diffuse: auto",
                   {ray.x + 236 * s, ray.y + h + 11 * s, 200 * s, h}, content_mouse,
                   model.show_diffuse)) {
            if (!model.show_diffuse) model.show_diffuse = model.full_diffuse = true;
            else if (model.full_diffuse) model.full_diffuse = false;
            else model.show_diffuse = false;
        }
        if (sonar::is_robosub(model.config.varied_obstacles) &&
            button(font, "Autonomy", {ray.x+ray.width-130*s, ray.y+h+11*s, 120*s, h},
                   content_mouse, model.autonomy_visible())) {
            model.show_autonomy = !model.autonomy_visible();
            model.projection = Projection::Top;
            model.move_sonar_mode = model.position_dragging = false;
        }
        const auto area = layout.world;
        BeginScissorMode(static_cast<int>(area.x), static_cast<int>(area.y),
                         static_cast<int>(area.width), static_cast<int>(area.height));
        if (model.autonomy_visible()) {
            draw_autonomy(model, font, box(area),map_scan);
        } else if (model.projection == Projection::Perspective) {
            DrawTexturePro(world.texture,
                           {0, 0, static_cast<float>(world.texture.width),
                            -static_cast<float>(world.texture.height)},
                           box(area), {0, 0}, 0, WHITE);
        } else {
            draw_world2d(model, font, box(area), over_drawer || model.help_open || !IsWindowFocused());
        }
        EndScissorMode();
        const float legend_y = ray.y + ray.height - 27 * s;
        if (model.autonomy_visible()) {
            const auto key = [&](int column, Color color, const char *name) {
                const float left = ray.x + 12 + static_cast<float>(column) * (ray.width - 12) / 5;
                DrawCircleV({left, legend_y + 10}, 4, color);
                text_at(name, left + 9, legend_y, 16);
            };
            key(0, cyan, "Estimate");
            key(1, amber, "Route");
            key(2, green, "Stops");
            key(3, ghost, "Search");
            key(4, planner_red, "Blocked");
        } else if (model.move_sonar_mode || (!model.wavefront_mode && model.received_count() == 0)) {
            text_at(model.move_sonar_mode ? "Drag the hull or TX / RX to move"
                    : model.channel == Channel::Volume && model.config.settings.water_backscatter_per_m > 0
                        ? "Water backscatter is visible in the profile"
                        : "No returns. Try Wavefront or another angle.",
                    ray.x + 12 * s, legend_y, 16, muted);
        } else {
            const auto key = [&](float offset, Color color, const char *name) {
                const float left = ray.x + offset * s;
                DrawCircleV({left, legend_y + std::max(9.0F, 8 * s)}, 5 * s, color);
                text_at(name, left + 13 * s, legend_y, 16);
            };
            key(18, cyan, model.wavefront_mode ? "Incident" : "Outgoing");
            key(156, amber, model.wavefront_mode ? "Reflected" : "Return");
            if (!model.wavefront_mode) key(294, ghost, "Apparent range");
            else if (model.show_diffuse) key(294, green, "Diffuse samples");
        }
    }
    // Retain established controls in an independent native vector panel, not a full-window bitmap.
    const auto draw_panel = [&](Rectangle source, Box destination, const auto &draw,
                                Vector2 input) {
        DrawRectangleRec(box(destination), panel);
        const float zoom =
            std::min(destination.width / source.width, destination.height / source.height);
        Camera2D camera{};
        camera.target = {source.x, source.y};
        camera.offset = {destination.x + (destination.width - source.width * zoom) / 2,
                         destination.y};
        camera.zoom = zoom;
        const Vector2 local{source.x + (input.x - camera.offset.x) / zoom,
                            source.y + (input.y - camera.offset.y) / zoom};
        BeginScissorMode(static_cast<int>(destination.x), static_cast<int>(destination.y),
                         static_cast<int>(destination.width), static_cast<int>(destination.height));
        BeginMode2D(camera);
        draw(local);
        EndMode2D();
        EndScissorMode();
    };
    const float pixel_ratio = static_cast<float>(GetRenderWidth()) /
                              static_cast<float>(GetScreenWidth());
    const int sonar_radius_pixels =
        std::clamp(static_cast<int>(layout.image.width * pixel_ratio), 384, 2048) / 2;
    const auto scan_panel = [&](Box area, const SonarTexture &texture, bool corrected) {
        DrawRectangleRec(box(area), panel);
        BeginScissorMode(static_cast<int>(area.x), static_cast<int>(area.y),
                         static_cast<int>(area.width), static_cast<int>(area.height));
        auto square = box(layout.image);
        square.x = area.x + (area.width - square.width) / 2;
        const bool overlay = !corrected && model.comparing_recording() && model.compare_overlay &&
                             texture.range_m==sonar_image.range_m;
        sonar_panel(model, texture, sonar_radius_pixels, content_mouse, font, area, square, s, h,
                    raw_comparison != nullptr, corrected,overlay ? &sonar_image : nullptr);
        if (model.inspect_pixels) inspect_pixel(model, texture, area, square, sonar_radius_pixels,
                                                content_mouse, font);
        EndScissorMode();
    };
    if (raw_comparison) scan_panel(layout.ray_panel, *raw_comparison, false);
    if (layout.image_panel.width > 0) scan_panel(layout.image_panel, sonar_image, true);
    const auto t = layout.transport;
    DrawRectangleRec(box(t), panel);
    if (model.recording_visible() && !model.mission.active()) {
        draw_recording_controls(model, font, t, h, content_mouse);
    } else {
        const bool course_mode = sonar::is_robosub(model.config.varied_obstacles);
        if (course_mode && model.transport_tab == TransportTab::Coords) model.transport_tab = TransportTab::Mission;
        constexpr std::array tabs{TransportTab::Play, TransportTab::Settings, TransportTab::Route, TransportTab::Coords, TransportTab::Mission};
        constexpr std::array tab_names{"Scan", "Pulse", "Route", "Coords", "Mission"};
        constexpr std::array widths{73.0F, 78.0F, 84.0F, 80.0F, 100.0F};
        float tab_x = t.x + 10;
        for (std::size_t i = 0; i < tabs.size(); ++i) {
            if (course_mode && tabs[i] == TransportTab::Coords) continue;
            const bool combined = course_mode && tabs[i] == TransportTab::Mission;
            const float tab_width = combined ? 137.0F : widths[i];
            if (button(font, combined ? "Mission + XY" : tab_names[i], {tab_x, t.y + 5, tab_width * s, h}, content_mouse,
                       model.transport_tab == tabs[i])) {
                model.transport_tab = tabs[i];
            }
            tab_x += (tab_width + 8) * s;
        }
        const float tab_area = h + 12;
        const Box controls{t.x + 10, t.y + tab_area, t.width - 20, t.height - tab_area};
        switch (model.transport_tab) {
        case TransportTab::Route:
            draw_route_controls(model, font, controls, s, h, content_mouse);
            break;
        case TransportTab::Play:
            if (model.route_calibrating)
                label(font, "Calibrating sonar", tab_x + 12 * s, t.y + 8, 16, amber);
            draw_play_controls(model, font, controls, s, h, content_mouse);
            break;
        case TransportTab::Mission: {
            auto &m = model.mission;
            const bool ready = sonar::is_robosub(model.config.varied_obstacles);
            const auto action = [&](const std::string &caption, float width, bool active = false) {
                const bool click = button(font, caption.c_str(), {tab_x, t.y+5, width*s, h}, content_mouse, active);
                tab_x += (width+8)*s;
                return click;
            };
            if (!ready) {
                const bool practice = action("Load practice A", 170);
                if (practice || action("Load finals", 150)) {
                    auto cfg = model.config;
                    sonar::select_robosub_course(cfg, practice ? sonar::robosub_2026_layout : sonar::robosub_2026_finals);
                    cfg.settings.max_range_m = 50;
                    cfg.settings.range_samples = 1200;
                    cfg.settings.return_model = sonar::ReturnModel::ReceiverPaths;
                    cfg.settings.surface_model = sonar::SurfaceModel::Roughness;
                    cfg.settings.water_backscatter_per_m = 1e-8;
                    if (model.apply(cfg,0)) model.projection = Projection::Top;
                }
                label(font, "Sonar mission   /   Choose a RoboSub course", controls.x, controls.y+12, 20, cyan);
                label(font, "Calibrate, approach each task zone, stop and search with 400 pings.",
                      controls.x, controls.y + 48, 17, muted);
                break;
            }
            if (action(m.active() ? (m.paused ? "Resume" : "Pause") : "Start mission", 132, m.active())) {
                if (m.active()) m.paused = !m.paused;
                else model.start_mission();
            }
            if (action("Stop", 70)) model.stop_mission();
            if (action(number(m.speed_limit,2)+" m/s", 112))
                m.speed_limit = m.speed_limit < 0.3 ? 0.35 : m.speed_limit < 0.4 ? 0.5 : m.speed_limit < 0.6 ? 0.75 : 0.2;
            if (action("Sim "+std::to_string(model.simulation_speed)+"x", 92, model.simulation_speed>1))
                model.simulation_speed = model.simulation_speed < 16 ? 2*model.simulation_speed : 1;
            if (action("Motion bias", 126, model.route_motion_bias)) model.route_motion_bias = !model.route_motion_bias;
            if (!model.autonomy_visible() && action("Outlines", 100, model.show_outlines)) model.show_outlines = !model.show_outlines;
            if (!m.active() && action("Seed "+std::to_string(model.config.course_seed)+" >", 101)) {
                auto cfg = model.config;
                sonar::select_robosub_course(cfg, cfg.varied_obstacles);
                cfg.course_seed = (cfg.course_seed + 1) % (sonar::course_variants + 1);
                model.apply(cfg,0);
            }
            draw_mission_dashboard(model, font, controls);
            break;
        }
        case TransportTab::Settings:
            draw_play_settings(model, font, controls, h, content_mouse);
            break;
        case TransportTab::Coords:
            {
                const auto counts = [&](const char *name, const ObjectAccuracy &score) {
                    return std::string(name) + "  " + std::to_string(score.matches.size()) +
                           "/" + std::to_string(model.config.obstacle_count);
                };
                if (button(font, counts("Scan", model.candidate_accuracy).c_str(),
                           {tab_x + 12 * s, t.y + 5, 150 * s, h}, content_mouse, !model.show_track_scores)) {
                    model.show_track_scores = false;
                }
                if (button(font, counts("Tracks", model.object_accuracy).c_str(),
                           {tab_x + 170 * s, t.y + 5, 150 * s, h}, content_mouse, model.show_track_scores)) {
                    model.show_track_scores = true;
                }
            }
            draw_coordinates(model, font, controls);
            break;
        }
    }
    if (model.profile_open) {
        // Profile geometry uses its whole native width; text and the range axis stay readable.
        const auto p = layout.profile;
        DrawRectangleRec(box(p), panel);
        const auto &focused = model.sector.profiles[model.ping.angle_grad];
        const bool show_comparison = !focused.empty() && model.channel == Channel::Combined;
        text_at(show_comparison ? "ECHO PROFILE  |  grey: broad / white: short pulse"
                                : "ECHO PROFILE  |  direct / multipath / volume / noise",
                p.x + 10 * s, p.y + 7 * s, 16,
                muted);
        const Rectangle plot{p.x + 38 * s, p.y + 33 * s, p.width - 54 * s, p.height - 80 * s};
        const float base = plot.y + plot.height;
        for (int level = 0; level <= 2; ++level) {
            const float py = plot.y + static_cast<float>(level) * plot.height / 2;
            DrawLineV({plot.x, py}, {plot.x + plot.width, py}, Color{48, 65, 82, 255});
            text_at(number(-model.dynamic_range_db * level / 2 - model.gain_db, 0), p.x + 3 * s,
                    py - 6, 13, muted);
        }
        const auto plot_curve = [&](const std::vector<sonar::RangeBin> &profile, Color color) {
            Vector2 previous{};
            for (std::size_t i = 0; i < profile.size(); ++i) {
                const auto &bin = profile[i];
                const Vector2 point{plot.x + static_cast<float>(bin.center_range_m /
                                        model.config.settings.max_range_m) * plot.width,
                                    base - static_cast<float>(model.display_level(bin.combined_intensity())) * plot.height};
                if (i > 0) {
                    DrawLineV(previous, point, color);
                }
                previous = point;
            }
        };
        if (show_comparison) {
            plot_curve(model.ping.profile, muted);
            plot_curve(focused, WHITE);
        }
        for (std::size_t index = 0; !show_comparison && index < model.ping.profile.size(); ++index) {
            const auto &bin = model.ping.profile[index];
            const float px = plot.x + static_cast<float>(bin.center_range_m /
                                                         model.config.settings.max_range_m) *
                                          plot.width;
            const auto line = [&](double energy, Color color, float off) {
                DrawLineV({px + off, base},
                          {px + off,
                           base - static_cast<float>(model.display_level(energy)) * plot.height},
                          color);
            };
            if (model.channel == Channel::Combined || model.channel == Channel::Direct) {
                line(bin.direct_intensity, cyan, 0);
            }
            if (model.channel == Channel::Combined || model.channel == Channel::Multipath) {
                line(bin.multipath_intensity, amber, 1);
            }
            if (model.channel == Channel::Combined || model.channel == Channel::Volume) {
                line(bin.volume_intensity, green, 2);
            }
            if (model.channel == Channel::Combined && bin.receiver_noise > 0) {
                line(bin.receiver_noise, ghost, 3);
            }
        }
        if (model.all_returns && !model.wavefront_mode) {
            for (const auto &arrival : model.ping.echoes) {
                if (model.received_route(arrival) &&
                    model.playback_time_s() >= arrival.travel_time_s) {
                    const float arrival_x =
                        plot.x + static_cast<float>(arrival.apparent_range_m /
                                                    model.config.settings.max_range_m) *
                                     plot.width;
                    DrawCircleV({arrival_x, plot.y + 5}, 3, amber);
                }
            }
        }
        for (int tick = 0; tick <= 4; ++tick) {
            text_at(number(model.config.settings.max_range_m * tick / 4, 1),
                    plot.x + static_cast<float>(tick) * plot.width / 4 - 8, base + 3, 13, muted);
        }
        text_at("Apparent range (m); dB reference shared with scan image", p.x + 10 * s,
                p.y + p.height - 18, 13, muted);
        if (CheckCollisionPointRec(content_mouse, plot) &&
            IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            model.set_scan_playing(false);
            model.select_range((content_mouse.x - plot.x) / plot.width *
                               model.config.settings.max_range_m);
        }
    }
    if (drawer) {
        const Box p = drawer_area(model, layout);
        DrawRectangle(static_cast<int>(p.x - 5), static_cast<int>(p.y - 5),
                      static_cast<int>(p.width + 10), static_cast<int>(p.height + 10),
                      Color{3, 9, 15, 235});
        const Vector2 drawer_mouse =
            model.help_open || model.camera_dragging || model.position_dragging
                ? Vector2{-10000, -10000}
                : mouse;
        if (model.test_open) {
            DrawRectangleRec(box(p), panel);
            const float px = p.x + 18, py = p.y + 18;
            label(font, "LIVE TEST", px, py, 21);
            const auto *local = std::getenv("LOCALAPPDATA");
            const auto directory = (local && *local ? std::filesystem::path(local)
                                                     : std::filesystem::path("output")) /
                                   "Sonar" / "live-tests";
            if (button(font, model.test_recording() ? "Stop recording" : "Start recording",
                       {px, py + 37, 158, 32}, drawer_mouse, model.test_recording())) {
                if (model.test_recording()) {
                    model.stop_live_test();
                } else {
                    model.start_live_test(directory);
                }
            }
            if (!model.test_recording() &&
                button(font, "Show last result", {px + 170, py + 37, 154, 32}, drawer_mouse)) {
                model.load_latest_test(directory);
            }
            if (button(font, "Summary", {px, py + 78, 106, 28}, drawer_mouse,
                       !model.test_percentiles)) {
                model.test_percentiles = false;
            }
            if (button(font, "Percentiles", {px + 114, py + 78, 120, 28}, drawer_mouse,
                       model.test_percentiles)) {
                model.test_percentiles = true;
            }
            const auto &test = model.live_test;
            draw_test_results(model, font, px, py + 120, p.width - 36);
            if (!test.csv.empty() && button(font, "Copy CSV path",
                    {px, py + 376, 144, 30}, drawer_mouse)) {
                SetClipboardText(test.csv.string().c_str());
            }
            wrapped(font, test.error.empty()
                              ? "Object scores include visible remembered tracks."
                              : test.error,
                    px, py + 417, p.width - 36, 18, test.error.empty() ? muted : amber);
        } else if (model.display_open) {
            DrawRectangleRec(box(p), panel);
            const float px = p.x + 18;
            float py = p.y + 20;
            label(font, "DISPLAY", px, py, 21);
            if (button(font, model.hide_sonar ? "Show sonar" : "Hide sonar",
                       {p.x+p.width-277, py-4, 125, 30}, drawer_mouse, model.hide_sonar)) {
                model.hide_sonar = !model.hide_sonar;
                model.compare_motion = false;
                model.display_open = false;
            }
            if (button(font, "Autonomy", {p.x+p.width-144, py-4, 126, 30}, drawer_mouse,
                       model.show_autonomy)) {
                model.show_autonomy = !model.show_autonomy;
                if (model.show_autonomy) {
                    model.projection = Projection::Top;
                    model.move_sonar_mode = model.position_dragging = false;
                    model.compare_motion = false;
                    model.transport_tab = TransportTab::Mission;
                }
                model.display_open = false;
            }
            py += 42;
            label(font, "Sonar image", px, py, 18, cyan);
            py += 28;
            const auto brightness = [&](const std::string &caption, double &value, double low,
                                        double high, double step) {
                label(font, caption, px, py + 5, 18);
                if (button(font, "-", {p.x + p.width - 88, py, 30, 28}, drawer_mouse)) {
                    value = std::max(low, value - step);
                }
                if (button(font, "+", {p.x + p.width - 48, py, 30, 28}, drawer_mouse)) {
                    value = std::min(high, value + step);
                }
                py += 42;
            };
            constexpr std::array palettes{"Ping360 Classic", "Monochrome", "Grayscale"};
            const auto palette = static_cast<unsigned>(model.palette);
            if (button(font, palettes[palette], {px, py, p.width - 36, 30}, drawer_mouse)) {
                model.palette = static_cast<Palette>((palette + 1) % palettes.size());
            }
            py += 37;
            const float half = (p.width - 44) / 2;
            if (button(font, "Intensity legend", {px, py, half, 29}, drawer_mouse, model.show_legend))
                model.show_legend = !model.show_legend;
            if (button(font, "Pixel inspector", {px + half + 8, py, half, 29}, drawer_mouse, model.inspect_pixels))
                model.inspect_pixels = !model.inspect_pixels;
            py += 38;
            if (!model.raw_view || (model.compare_motion && !model.comparing_recording())) {
                brightness("Gain: " + number(model.gain_db, 0) + " dB", model.gain_db, -40, 60, 5);
                brightness("Span: " + number(model.dynamic_range_db, 0) + " dB", model.dynamic_range_db,
                           20, 120, 10);
                label(font, "Noise filter", px, py + 5, 18);
                constexpr std::array filters{NoiseFilter::Off, NoiseFilter::Light, NoiseFilter::Strong};
                const char *names[]{"Off", "Light", "Strong"};
                for (int i = 0; i < 3; ++i) {
                    if (button(font, names[i], {p.x + p.width - 222 + static_cast<float>(i) * 69, py, 65, 30},
                               drawer_mouse, model.noise_filter == filters[i])) {
                        model.noise_filter = filters[i];
                    }
                }
                py += 37;
                if (button(font, "Near clutter", {px, py, half, 29}, drawer_mouse, model.near_filter))
                    model.near_filter = !model.near_filter;
                if (button(font, "Mute hull (sim)", {px + half + 8, py, half, 29}, drawer_mouse, model.mute_hull))
                    model.mute_hull = !model.mute_hull;
                py += 35;
                label(font, "Model / All and Compare motion only", px, py, 16, muted);
                py += 32;
            }
            label(font, "World view", px, py, 18, cyan);
            py += 30;
            if (button(font, model.all_returns ? "All returns: on" : "All returns: off",
                       {px, py, p.width - 36, 30}, drawer_mouse, model.all_returns)) {
                model.all_returns = !model.all_returns;
                model.restart_playback();
            }
            py += 42;
            if (button(font,
                       model.show_particle_markers ? "Particle markers: on"
                                                   : "Particle markers: off",
                       {px, py, p.width - 36, 30}, drawer_mouse, model.show_particle_markers)) {
                model.show_particle_markers = !model.show_particle_markers;
            }
        } else if (model.settings_open) {
            draw_panel(
                {978, 457, 438, 406}, p, [&](Vector2 local) { configuration(model, local, font); },
                drawer_mouse);
        } else {
            draw_panel(
                {978, 78, 438, 365}, p, [&](Vector2 local) { inspector(model, local, font); },
                drawer_mouse);
        }
    }
    text_at(model.status, layout.footer.x, layout.footer.y + 3, 14, model.error ? amber : muted);
    if (model.help_open) {
        // Each level-two Markdown heading is a page. Keep the guide available offline.
        struct Page {
            std::string title;
            std::vector<std::string> lines;
        };
        static const auto pages = [] {
            std::vector<Page> result;
            std::istringstream source(controls_markdown);
            for (std::string line; std::getline(source, line);) {
                if (!line.empty() && line.back() == '\r') line.pop_back();
                if (line.rfind("## ", 0) == 0) {
                    result.push_back({line.substr(3), {}});
                } else if (!line.empty() && !result.empty()) {
                    result.back().lines.push_back(line);
                }
            }
            return result;
        }();
        DrawRectangle(0, 0, GetScreenWidth(), GetScreenHeight(), Color{0, 0, 0, 210});
        const float width = std::min(1120.0F, static_cast<float>(GetScreenWidth()) - 40);
        const float height = std::min(800.0F, static_cast<float>(GetScreenHeight()) - 36);
        const float left = (static_cast<float>(GetScreenWidth()) - width) / 2;
        const float top = (static_cast<float>(GetScreenHeight()) - height) / 2;
        DrawRectangleRounded({left, top, width, height}, .03F, 4, panel);
        label(font, "PING360 GUIDE", left + 20, top + 21, 21, muted);
        const float step = std::min(47.0F, (height - 85) / static_cast<float>(pages.size()));
        float y = top + 63;
        for (const auto &page : pages) {
            if (button(font, page.title.c_str(), {left + 18, y, 190, step - 6}, mouse,
                       model.help_topic == page.title)) {
                model.help_topic = page.title;
            }
            y += step;
        }
        const float x = left + 235;
        label(font, model.help_topic, x, top + 17, 27);
        if (button(font, "Close [H]", {left + width - 132, top + 14, 110, 32}, mouse)) {
            model.help_open = false;
        }
        const int size = height >= 760 ? 20 : 18;
        y = top + 62;
        for (const auto &page : pages) {
            if (page.title != model.help_topic) continue;
            for (const auto &body : page.lines) {
                if (body.rfind("### ", 0) == 0) {
                    label(font, body.substr(4), x, y, size + 1, cyan);
                    y += static_cast<float>(size + 10);
                    continue;
                }
                std::istringstream words(body);
                std::string word, line;
                while (words >> word) {
                    const auto next = line.empty() ? word : line + ' ' + word;
                    if (MeasureTextEx(font, next.c_str(), static_cast<float>(size), .5F).x > width - 260) {
                        label(font, line, x, y, size);
                        y += static_cast<float>(size + 5);
                        line = word;
                    } else {
                        line = next;
                    }
                }
                label(font, line, x, y, size);
                y += static_cast<float>(size + 20);
            }
        }
    }
    static int applied_cursor = -1;
    const int requested = hand_cursor_requested ? MOUSE_CURSOR_POINTING_HAND : MOUSE_CURSOR_DEFAULT;
    if (!model.camera_dragging && applied_cursor != requested) {
        SetMouseCursor(requested);
        applied_cursor = requested;
    }
}

} // namespace viewer
