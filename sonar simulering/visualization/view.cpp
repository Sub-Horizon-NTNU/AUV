#include "view.hpp"
#include "pool_coordinates.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>

namespace viewer {
namespace {

constexpr Color background{13, 20, 30, 255};
constexpr Color panel{23, 34, 48, 255};
constexpr Color text{231, 239, 246, 255};
constexpr Color muted{161, 181, 200, 255};
constexpr Color cyan{74, 221, 230, 255};
constexpr Color amber{255, 192, 87, 255};
constexpr Color ghost{216, 147, 255, 255};
constexpr Color green{129, 228, 149, 255};
constexpr Rectangle sonar_image_area{566, 172, 316, 316};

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

bool button(Font font, const char *caption, Rectangle area, Vector2 mouse, bool active = false) {
    const bool hovered = CheckCollisionPointRec(mouse, area);
    DrawRectangleRounded(area, 0.15F, 4,
                         active    ? Color{48, 93, 108, 255}
                         : hovered ? Color{55, 72, 91, 255}
                                   : Color{38, 53, 70, 255});
    DrawRectangleRoundedLinesEx(area, 0.15F, 4, 1.0F, active ? cyan : Color{67, 87, 107, 255});
    const float width = MeasureTextEx(font, caption, 18, 0.5F).x;
    label(font, caption, area.x + (area.width - static_cast<float>(width)) / 2.0F,
          area.y + (area.height - 18.0F) / 2.0F, 18);
    return hovered && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

double slider(Rectangle area, double value, Vector2 mouse, Color color) {
    DrawRectangleRounded({area.x, area.y + area.height / 2 - 2, area.width, 4}, 0.5F, 4,
                         Color{72, 91, 111, 255});
    DrawCircleV({area.x + static_cast<float>(value) * area.width, area.y + area.height / 2}, 7,
                color);
    if (CheckCollisionPointRec(mouse, area) && IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
        return std::clamp(static_cast<double>((mouse.x - area.x) / area.width), 0.0, 1.0);
    }
    return value;
}

Color transport_color(Color color, double energy, bool enabled) {
    const double level = !enabled      ? 1.0
                         : energy <= 0 ? 0.0
                                       : std::clamp((10 * std::log10(energy) + 60) / 60, 0.0, 1.0);
    color.r = static_cast<unsigned char>(color.r * level);
    color.g = static_cast<unsigned char>(color.g * level);
    color.b = static_cast<unsigned char>(color.b * level);
    color.a = static_cast<unsigned char>(color.a * level);
    return color;
}

Vector3 point(sonar::Vec3 value) {
    // Core pool coordinates are z-up; raylib's world is y-up.
    return {static_cast<float>(value.x), static_cast<float>(value.z), static_cast<float>(value.y)};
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
           (h == 0 || h == front.horizontal_rays / 2 || h + 1 == front.horizontal_rays) &&
           (v == 0 || v == front.vertical_rays / 4 || v == front.vertical_rays / 2 ||
            v == 3 * front.vertical_rays / 4 || v + 1 == front.vertical_rays);
}

void draw_world3d(const Model &model, RenderTexture2D target, Font font) {
    BeginTextureMode(target);
    ClearBackground(background);
    const auto &pool = model.config.pool;
    const float marker_scale =
        static_cast<float>(std::max({pool.length_m, pool.width_m, pool.depth_m}));
    // Keep the physical pool legible; apparent echoes may extend beyond the viewport.
    const float extent = marker_scale;
    const Vector3 center = point({pool.length_m / 2, pool.width_m / 2, pool.depth_m / 2});
    const Vector3 pool_center = point({pool.length_m / 2, pool.width_m / 2, pool.depth_m / 2});
    const float azimuth = model.orbit_deg * DEG2RAD;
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
    if (model.config.obstacle_count > 0) {
        const auto boxes = sonar::obstacle_boxes(pool);
        for (unsigned index = 0; index < model.config.obstacle_count; ++index) {
            const auto &box = boxes[index];
            const auto size = point(box.max_m - box.min_m);
            const auto box_center = point((box.min_m + box.max_m) * 0.5);
            DrawCube(box_center, size.x, size.y, size.z, Color{70, 56, 84, 255});
            DrawCubeWires(box_center, size.x, size.y, size.z, Color{218, 161, 228, 255});
        }
    }
    const Vector3 surface_center{pool_center.x, static_cast<float>(pool.depth_m), pool_center.z};
    DrawCubeWires(surface_center, static_cast<float>(pool.length_m), 0.001F,
                  static_cast<float>(pool.width_m), Color{49, 125, 153, 255});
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
    DrawSphere(point(model.config.pose.position_m), marker_scale * 0.018F, cyan);
    DrawSphereWires(point(model.config.pose.position_m),
                    static_cast<float>(model.config.settings.receiver_radius_m), 8, 8, green);
    if (const auto *echo = model.echo();
        echo && !model.wavefront_mode && (!model.all_returns || model.received_route(*echo))) {
        if (!model.all_returns) {
            path3d(*echo, true);
        }
        const auto terminal = echo->path[echo->outward_hits].position_m;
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
        const auto draw_front = [&](const GeometricWavefront &geometry, double age, bool trailing) {
            if (age < 0) {
                return;
            }
            geometry.sample_into(age, model.front_scratch, model.simulation_window_ms / 1000);
            const auto &front = model.front_scratch;
            for (const auto &link : front.links) {
                const auto &first = front.points[link.first];
                const auto &last = front.points[link.second];
                Color color = first.segment_index == 0 && last.segment_index == 0 ? cyan : amber;
                if (trailing) {
                    color.a = 90;
                }
                DrawLine3D(point(first.position_m), point(last.position_m),
                           transport_color(color,
                                           std::min(first.relative_energy, last.relative_energy),
                                           model.transport_fade));
            }
            for (const auto &sample : front.points) {
                const Color color = transport_color(sample.segment_index == 0 ? cyan : amber,
                                                    sample.relative_energy, model.transport_fade);
                DrawPoint3D(point(sample.position_m), color);
                if (!trailing && direction_sample(sample, geometry)) {
                    const auto tip = sample.position_m + sample.direction * (extent * .05);
                    DrawLine3D(point(sample.position_m), point(tip), color);
                }
            }
        };
        const double width = model.config.settings.transmit_duration_us * 1e-6;
        const auto pulse = [&](const GeometricWavefront &geometry, double age) {
            draw_front(geometry, age, false);
            if (width * model.config.settings.sound_speed_m_s > extent * .004) {
                draw_front(geometry, age - width, true);
            }
        };
        if (model.emitted_fronts.empty()) {
            pulse(model.wavefront, model.playback_time_s());
        } else {
            for (const auto &emission : model.emitted_fronts) {
                pulse(emission.geometry, emission.age_s);
            }
        }
    }
    EndMode3D();
    // A screen-anchored triad shows the posed SONAR axes, not the pool axes.
    const Vector2 origin{72, 72};
    const sonar::Vec3 axes[]{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const Color colors[]{RED, GREEN, BLUE};
    const char *names[]{"+X", "+Y", "+Z"};
    for (unsigned index = 0; index < 3; ++index) {
        const auto endpoint = point(model.config.pose.position_m +
                                    model.sonar_to_pool_direction(axes[index]) * extent * 0.2);
        const auto base = GetWorldToScreenEx(point(model.config.pose.position_m), camera,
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

void draw_world2d(Model &model, Font font, Rectangle world_area) {
    const bool side = model.projection == Projection::Side;
    const auto &pool = model.config.pool;
    const bool aligned = model.sonar_aligned && !side;
    const auto basis_x = model.sonar_to_pool_direction({1, 0, 0});
    const auto basis_y = model.sonar_to_pool_direction({0, 1, 0});
    const auto coordinates = [&](sonar::Vec3 value) {
        if (aligned) {
            const auto delta = value - model.config.pose.position_m;
            const sonar::Vec3 local{sonar::dot(delta, basis_x), sonar::dot(delta, basis_y), 0};
            return Vector2{static_cast<float>(-local.y), static_cast<float>(local.x)};
        }
        return Vector2{static_cast<float>(value.x), static_cast<float>(side ? value.z : value.y)};
    };
    std::vector<sonar::Vec3> corners;
    double xmin = 0, xmax = 0, ymin = 0, ymax = 0;
    for (unsigned index = 0; index < 8; ++index) {
        const sonar::Vec3 corner{(index & 1) ? pool.length_m : 0, (index & 2) ? pool.width_m : 0,
                                 (index & 4) ? pool.depth_m : 0};
        corners.push_back(corner);
        const auto value = coordinates(corner);
        xmin = std::min(xmin, static_cast<double>(value.x));
        xmax = std::max(xmax, static_cast<double>(value.x));
        ymin = std::min(ymin, static_cast<double>(value.y));
        ymax = std::max(ymax, static_cast<double>(value.y));
    }
    if (const auto *echo = model.echo(); echo && !model.move_sonar_mode) {
        const auto apparent = coordinates(apparent_position(*echo));
        xmin = std::min(xmin, static_cast<double>(apparent.x));
        xmax = std::max(xmax, static_cast<double>(apparent.x));
        ymin = std::min(ymin, static_cast<double>(apparent.y));
        ymax = std::max(ymax, static_cast<double>(apparent.y));
    }
    if (aligned) {
        // Same receiver-centered origin as the sonar image; fit both sides equally.
        xmax = std::max(std::abs(xmin), std::abs(xmax));
        ymax = std::max(std::abs(ymin), std::abs(ymax));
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
    if (model.config.obstacle_count > 0) {
        const auto boxes = sonar::obstacle_boxes(pool);
        for (unsigned index = 0; index < model.config.obstacle_count; ++index) {
            const auto &box = boxes[index];
            std::array<Vector2, 8> vertices;
            for (unsigned i = 0; i < vertices.size(); ++i) {
                vertices[i] =
                    project({i & 1 ? box.max_m.x : box.min_m.x, i & 2 ? box.max_m.y : box.min_m.y,
                             i & 4 ? box.max_m.z : box.min_m.z});
            }
            for (unsigned i = 0; i < vertices.size(); ++i) {
                for (unsigned bit : {1U, 2U, 4U}) {
                    if (!(i & bit)) {
                        DrawLineEx(vertices[i], vertices[i | bit], 1.5F, ghost);
                    }
                }
            }
            const auto center = project((box.min_m + box.max_m) * 0.5);
            label(font, std::to_string(index + 1), center.x, center.y, 16, ghost);
        }
    }
    if (model.route_playing && !side) {
        for (unsigned index = 0; index < Model::route_steps; index += 2) {
            DrawLineEx(project(model.route_waypoint(index)),
                       project(model.route_waypoint((index + 1) % Model::route_steps)), 1.5F,
                       Color{115, 174, 162, 160});
        }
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
    label(font,
          aligned ? "SONAR frame / +X up, +Y left"
          : side  ? "POOL frame / X right, Z up"
                  : "POOL frame / X right, Y up",
          world_area.x + 14, world_area.y + 12, 16, muted);
    const Vector2 axis_origin{world_area.x + 85, world_area.y + 85};
    const Vector2 axis_x{axis_origin.x + (aligned ? 0 : 40), axis_origin.y - (aligned ? 40 : 0)};
    const Vector2 axis_y{axis_origin.x - (aligned ? 40 : 0), axis_origin.y - (aligned ? 0 : 40)};
    arrow2d(axis_origin, axis_x, RED);
    arrow2d(axis_origin, axis_y, side ? BLUE : GREEN);
    label(font, "+X", axis_x.x + 4, axis_x.y - 18, 16, RED);
    label(font, side ? "+Z" : "+Y", axis_y.x - 24, axis_y.y - 18, 16, side ? BLUE : GREEN);
    if (model.show_particle_markers) {
        for (const auto &particle : model.particles) {
            DrawPixelV(project(particle), Color{66, 106, 80, 255});
        }
    }
    if (!model.wavefront_mode && model.all_returns) {
        for (std::size_t route = 0; route < model.ping.echoes.size(); ++route) {
            const auto &arrival = model.ping.echoes[route];
            if (!model.received_route(arrival)) {
                continue;
            }
            for (std::size_t vertex = 1; vertex < arrival.path.size(); ++vertex) {
                const bool returning = vertex > arrival.return_start_vertex;
                const Color color = route == model.selected ? (returning ? amber : cyan)
                                    : returning             ? Color{155, 109, 48, 170}
                                                            : Color{40, 105, 116, 150};
                arrow2d(project(arrival.path[vertex - 1].position_m),
                        project(arrival.path[vertex].position_m), color,
                        route == model.selected ? 2.5F : 1);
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
        echo && !model.wavefront_mode && (!model.all_returns || model.received_route(*echo))) {
        for (std::size_t index = 1; index < echo->path.size(); ++index) {
            DrawLineEx(project(echo->path[index - 1].position_m),
                       project(echo->path[index].position_m), 3,
                       index > echo->return_start_vertex ? amber : cyan);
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
        DrawCircleLinesV(project(echo->path[echo->outward_hits].position_m), 8, amber);
    }
    if (model.wavefront_mode) {
        const auto draw_front = [&](const GeometricWavefront &geometry, double age, bool trailing) {
            if (age < 0) {
                return;
            }
            geometry.sample_into(age, model.front_scratch, model.simulation_window_ms / 1000);
            const auto &front = model.front_scratch;
            for (const auto &link : front.links) {
                const auto &first = front.points[link.first];
                const auto &last = front.points[link.second];
                Color color = first.segment_index == 0 && last.segment_index == 0 ? cyan : amber;
                if (trailing) {
                    color.a = 90;
                }
                DrawLineV(project(first.position_m), project(last.position_m),
                          transport_color(color,
                                          std::min(first.relative_energy, last.relative_energy),
                                          model.transport_fade));
            }
            if (!trailing) {
                for (const auto &sample : front.points) {
                    if (direction_sample(sample, geometry)) {
                        const auto start = project(sample.position_m);
                        const auto tip = project(sample.position_m + sample.direction * .25);
                        arrow2d(start, tip,
                                transport_color(sample.segment_index == 0 ? cyan : amber,
                                                sample.relative_energy, model.transport_fade));
                    }
                }
            }
        };
        const double width = model.config.settings.transmit_duration_us * 1e-6;
        const auto pulse = [&](const GeometricWavefront &geometry, double age) {
            draw_front(geometry, age, false);
            if (width * model.config.settings.sound_speed_m_s * scale > 1) {
                draw_front(geometry, age - width, true);
            }
        };
        if (model.emitted_fronts.empty()) {
            pulse(model.wavefront, model.playback_time_s());
        } else {
            for (const auto &emission : model.emitted_fronts) {
                pulse(emission.geometry, emission.age_s);
            }
        }
    }
    if (model.move_sonar_mode && !side && !aligned) {
        const Vector2 mouse = GetMousePosition();
        const Vector2 handle = project(model.config.pose.position_m);
        const bool hovered = CheckCollisionPointCircle(mouse, handle, 16);
        if (model.position_dragging || hovered) {
            SetMouseCursor(MOUSE_CURSOR_POINTING_HAND);
        }
        const bool overlays = model.help_open || model.settings_open || model.details_open ||
                              model.playback_open || model.display_open;
        if (!overlays && hovered && CheckCollisionPointRec(mouse, world_area) &&
            IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            model.position_dragging = true;
            model.position_preview = model.config.pose.position_m;
            model.set_scan_playing(false);
        }
        if (model.position_dragging && !overlays) {
            const double margin = model.config.settings.receiver_radius_m + 0.001;
            if (pool.length_m > 2 * margin && pool.width_m > 2 * margin) {
                model.position_preview.x =
                    std::clamp(static_cast<double>((mouse.x - left) / scale) + xmin, margin,
                               pool.length_m - margin);
                model.position_preview.y =
                    std::clamp(static_cast<double>((bottom - mouse.y) / scale) + ymin, margin,
                               pool.width_m - margin);
            }
            arrow2d(handle, project(model.position_preview), cyan);
            DrawCircleLinesV(project(model.position_preview), 13, cyan);
            label(font, "Release to recalculate scan", world_area.x + 12,
                  world_area.y + world_area.height - 24, 18, cyan);
            if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
                model.position_dragging = false;
                model.move_stationary(model.position_preview);
            }
        }
        DrawCircleLinesV(handle, 13, cyan);
    }
    DrawCircleV(project(model.config.pose.position_m), 6, cyan);
    label(font, "TX / RX", project(model.config.pose.position_m).x + 10,
          project(model.config.pose.position_m).y + 8, 18, cyan);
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
        label(font, "Displayed range = path / 2", 998, 241, 18, muted);
        label(font, number(echo->apparent_range_m) + " m", 1260, 241, 20, ghost);
        label(font, "Return time", 998, 271, 18, muted);
        label(font, number(echo->travel_time_s * 1000) + " ms", 1260, 271, 20);
        label(font,
              "RX bearing " + number(echo->arrival_azimuth_deg, 1) + " / " +
                  number(echo->arrival_elevation_deg, 1) + " deg",
              998, 305, 17, muted);
        auto route_contacts = contacts(*echo);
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
    DrawRectangleRounded({978, 457, 438, 406}, 0.04F, 4, panel);
    label(font, "SETTINGS", 998, 475, 20);
    constexpr std::array tabs{SettingsTab::Pool, SettingsTab::Scattering, SettingsTab::Current};
    constexpr std::array names{"Pool", "Scattering", "Current"};
    for (std::size_t index = 0; index < tabs.size(); ++index) {
        if (button(font, names[index], {1115 + 94 * static_cast<float>(index), 469, 89, 32}, mouse,
                   model.settings_tab == tabs[index])) {
            model.settings_tab = tabs[index];
        }
    }
    label(font,
          model.settings_tab == SettingsTab::Scattering ? "Surface and water scattering"
          : model.settings_tab == SettingsTab::Current  ? "Horizontal flow in pool coordinates"
                                                        : "Distances in metres",
          998, 505, 16, muted);
    if (model.settings_tab == SettingsTab::Current) {
        auto &settings = model.draft.settings;
        const auto field = [&](const char *name, double &value, double step, double low,
                               double high, float y) {
            label(font, name, 998, y + 5, 17, muted);
            if (button(font, "-", {1238, y, 30, 28}, mouse)) {
                value = std::clamp(value - step, low, high);
            }
            label(font, number(value, step < 1 ? 2 : 0), 1276, y + 5, 17);
            if (button(font, "+", {1362, y, 30, 28}, mouse)) {
                value = std::clamp(value + step, low, high);
            }
        };
        field("Flow X (m/s)", settings.water_current_x_m_s, 0.01, -1, 1, 538);
        field("Flow Y (m/s)", settings.water_current_y_m_s, 0.01, -1, 1, 572);
        field("Water time (s)", settings.water_time_s, 10, 0, 3600, 606);
        if (button(font, "Gentle flow preset", {998, 650, 190, 32}, mouse)) {
            settings.water_current_x_m_s = 0.03;
            settings.water_current_y_m_s = 0.01;
            settings.water_time_s = 0;
        }
        if (button(font, "Advance water 10 s", {1200, 650, 192, 32}, mouse)) {
            settings.water_time_s = std::min(3600.0, settings.water_time_s + 10);
            model.apply(model.draft, model.ping.angle_grad);
        }
        wrapped(font,
                "Apply a flow at t=0, then advance water time to compare snapshots. "
                "Use Raw / Volume to see backscatter and Coords to compare estimates.",
                998, 700, 390, 17, muted);
    } else if (model.settings_tab == SettingsTab::Pool) {
        const auto count = model.draft.obstacle_count;
        const std::string obstacles = count == 0 ? "Boxes: off" : "Boxes: " + std::to_string(count);
        if (button(font, obstacles.c_str(), {1232, 503, 160, 25}, mouse, count > 0)) {
            model.draft.obstacle_count = (count + 3) % 9;
        }
        struct Field {
            const char *name;
            double *value;
            double step;
        };
        Field fields[]{{"Pool length x", &model.draft.pool.length_m, 0.5},
                       {"Pool width y", &model.draft.pool.width_m, 0.5},
                       {"Water depth z", &model.draft.pool.depth_m, 0.25},
                       {"Sonar x", &model.draft.pose.position_m.x, 0.25},
                       {"Sonar y", &model.draft.pose.position_m.y, 0.25},
                       {"Sonar z (above floor)", &model.draft.pose.position_m.z, 0.25},
                       {"Receive range", &model.draft.settings.max_range_m, 1.0}};
        float y = 535;
        for (auto &field : fields) {
            label(font, field.name, 998, y + 5, 17, muted);
            if (button(font, "-", {1238, y, 30, 26}, mouse)) {
                *field.value -= field.step;
            }
            label(font, number(*field.value), 1276, y + 5, 17);
            if (button(font, "+", {1362, y, 30, 26}, mouse)) {
                *field.value += field.step;
            }
            y += 32;
        }
        label(font, "Max outward contacts", 998, y + 5, 17, muted);
        if (button(font, "-", {1238, y, 30, 26}, mouse) &&
            model.draft.settings.max_outward_hits > 1) {
            --model.draft.settings.max_outward_hits;
        }
        label(font, std::to_string(model.draft.settings.max_outward_hits), 1295, y + 5, 17);
        if (button(font, "+", {1362, y, 30, 26}, mouse) &&
            model.draft.settings.max_outward_hits < 16) {
            ++model.draft.settings.max_outward_hits;
        }
    } else {
        auto &settings = model.draft.settings;
        const bool rough = settings.surface_model == sonar::SurfaceModel::Roughness;
        if (button(font, rough ? "Surface: roughness model" : "Surface: legacy backscatter",
                   {998, 538, 394, 32}, mouse)) {
            settings.surface_model =
                rough ? sonar::SurfaceModel::Legacy : sonar::SurfaceModel::Roughness;
        }
        label(font, "RMS roughness (mm)", 998, 587, 17, muted);
        if (button(font, "-", {1238, 580, 30, 28}, mouse)) {
            settings.surface_roughness_m -= 0.00005;
        }
        label(font, number(settings.surface_roughness_m * 1000, 2), 1276, 587, 17);
        if (button(font, "+", {1362, 580, 30, 28}, mouse)) {
            settings.surface_roughness_m += 0.00005;
        }
        if (button(font,
                   settings.volume_scatterers ? "Point-scatterer stress test: on"
                                              : "Point-scatterer stress test: off",
                   {998, 640, 394, 30}, mouse)) {
            settings.volume_scatterers = settings.volume_scatterers ? 0 : 1024;
        }
        label(font, "Water scatter (x 1e-8 / m)", 998, 612, 17, muted);
        if (button(font, "-", {1238, 606, 30, 28}, mouse)) {
            const double next = settings.water_backscatter_per_m - 1e-8;
            settings.water_backscatter_per_m = next > 1e-14 ? next : 0;
        }
        label(font, number(settings.water_backscatter_per_m / 1e-8, 1), 1276, 612, 17);
        if (button(font, "+", {1362, 606, 30, 28}, mouse)) {
            settings.water_backscatter_per_m =
                std::min(1.0, settings.water_backscatter_per_m + 1e-8);
        }
        label(font, "Particle samples", 998, 685, 17, muted);
        if (button(font, "-", {1238, 678, 30, 28}, mouse)) {
            settings.volume_scatterers =
                settings.volume_scatterers > 256 ? settings.volume_scatterers - 256 : 0;
        }
        label(font, std::to_string(settings.volume_scatterers), 1276, 685, 17);
        if (button(font, "+", {1362, 678, 30, 28}, mouse)) {
            settings.volume_scatterers = std::min(4096U, settings.volume_scatterers + 256);
        }
        label(font, "Particle strength (relative)", 998, 719, 16, muted);
        if (button(font, "-", {1238, 712, 30, 28}, mouse)) {
            settings.volume_strength = std::max(0.0, settings.volume_strength - 0.001);
        }
        label(font, number(settings.volume_strength, 3), 1276, 719, 17);
        if (button(font, "+", {1362, 712, 30, 28}, mouse)) {
            settings.volume_strength = std::min(1.0, settings.volume_strength + 0.001);
        }
        if (button(font,
                   settings.return_model == sonar::ReturnModel::ReceiverPaths
                       ? "Routes: receiver paths"
                       : "Routes: legacy reciprocal",
                   {998, 749, 394, 32}, mouse)) {
            settings.return_model = settings.return_model == sonar::ReturnModel::ReceiverPaths
                                        ? sonar::ReturnModel::Reciprocal
                                        : sonar::ReturnModel::ReceiverPaths;
        }
    }
    if (button(font, "Apply draft", {998, 807, 180, 36}, mouse)) {
        model.apply(model.draft, model.ping.angle_grad);
    }
    if (button(font, "Reload config", {1192, 807, 200, 36}, mouse)) {
        model.reload();
    }
}

void draw_pool_coordinates(const Model &model, Vector2 tx, float radius, Font font) {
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
    if (coordinates.center_xy_m) {
        draw_center(project_center((*coordinates.center_xy_m)[0], (*coordinates.center_xy_m)[1]),
                    WHITE, 4);
    }
    DrawCircleLinesV(tx, 5, cyan);

    const auto component = [&](std::size_t index, bool estimated) -> std::string {
        if (!coordinates.axes[index]) {
            return "?";
        }
        const auto &axis = *coordinates.axes[index];
        return number(estimated ? axis.sonar_from_center_m
                                : -axis.axis[0] * truth_center.x - axis.axis[1] * truth_center.y,
                      2);
    };
    DrawRectangleRec({568, 415, 310, 54}, Color{12, 18, 26, 230});
    label(font, "TX from pool center (m)", 575, 417, 16, cyan);
    if (coordinates.axes[0] || coordinates.axes[1]) {
        label(font, "Estimated  X " + component(0, true) + "   Y " + component(1, true), 575, 435,
              16, WHITE);
        label(font, "Simulated  X " + component(0, false) + "   Y " + component(1, false), 575, 452,
              16, amber);
    } else {
        label(font, "Need opposing wall candidates", 575, 435, 16, WHITE);
        label(font, "Orange cross: simulated center", 575, 452, 16, amber);
    }
}

void sonar_panel(Model &model, Texture2D texture, Vector2 mouse, Font font) {
    DrawRectangleRec({494, 112, 460, 410}, panel);
    if (button(font, "Raw returns", {504, 88, 139, 28}, mouse, !model.estimated_pool)) {
        model.set_estimated_pool(false);
    }
    if (button(font, "Estimated pool", {651, 88, 162, 28}, mouse, model.estimated_pool)) {
        model.set_estimated_pool(true);
    }
    if (button(font, "Coords", {821, 88, 119, 28}, mouse, model.show_pool_coordinates)) {
        model.show_pool_coordinates = !model.show_pool_coordinates;
    }
    if (model.estimated_pool) {
        constexpr std::array strengths{FilterStrength::Relaxed, FilterStrength::Balanced,
                                       FilterStrength::Strict};
        const char *names[]{"Relaxed", "Balanced", "Strict"};
        label(font, "Filter", 504, 126, 16, muted);
        for (std::size_t index = 0; index < strengths.size(); ++index) {
            if (button(font, names[index], {564 + static_cast<float>(index) * 126, 122, 118, 28},
                       mouse, model.filter_strength == strengths[index])) {
                model.set_filter_strength(strengths[index]);
            }
        }
    } else {
        const char *names[]{"All", "Direct", "Multipath", "Volume"};
        for (unsigned index = 0; index < 4; ++index) {
            const auto channel = static_cast<Channel>(index);
            if (button(font, names[index], {504 + static_cast<float>(index) * 110, 122, 104, 28},
                       mouse, model.channel == channel)) {
                model.set_channel(channel);
            }
        }
    }
    DrawTexturePro(texture,
                   {0, 0, static_cast<float>(texture.width), static_cast<float>(texture.height)},
                   sonar_image_area, {0, 0}, 0, WHITE);
    const Vector2 center{sonar_image_area.x + sonar_image_area.width / 2,
                         sonar_image_area.y + sonar_image_area.height / 2};
    const float radius = sonar_image_area.width / 2;
    for (int ring = 1; ring <= 4; ++ring) {
        DrawCircleLinesV(center, radius * static_cast<float>(ring) / 4, Color{66, 88, 111, 160});
    }
    const float angle = static_cast<float>(model.ping.angle_grad) * 0.9F * DEG2RAD;
    DrawLineV(center, {center.x - std::sin(angle) * radius, center.y - std::cos(angle) * radius},
              Color{200, 214, 226, 150});
    if (const auto *echo = model.echo(); echo && !model.estimated_pool) {
        const float r =
            static_cast<float>(echo->apparent_range_m / model.config.settings.max_range_m) * radius;
        DrawCircleLinesV({center.x - std::sin(angle) * r, center.y - std::cos(angle) * r}, 5,
                         WHITE);
    }
    if (model.all_returns && !model.wavefront_mode && !model.estimated_pool) {
        for (const auto &arrival : model.ping.echoes) {
            if (model.received_route(arrival) && model.playback_time_s() >= arrival.travel_time_s) {
                const float r = static_cast<float>(arrival.apparent_range_m /
                                                   model.config.settings.max_range_m) *
                                radius;
                DrawCircleV({center.x - std::sin(angle) * r, center.y - std::cos(angle) * r}, 2,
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
        label(font,
              insufficient
                  ? "Insufficient evidence: raw shown"
                  : std::to_string(model.estimate.walls.size()) + " wall candidates | " +
                        std::to_string(support) + "+ angles | RMS " +
                        number(residual / static_cast<double>(model.estimate.walls.size()), 3) +
                        " m",
              504, 153, 16, insufficient ? amber : cyan);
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
        // Support/residual are geometric heuristics, not calibrated confidence probabilities.

    } else {
        label(font, "+x / 0 grad", center.x - 37, 153, 16, muted);
    }
    label(font, "+y", 530, center.y - 10, 16, muted);
    label(font, "-y", 897, center.y - 10, 16, muted);
    const Vector2 axes_origin{sonar_image_area.x + 62, sonar_image_area.y + 64};
    const Vector2 axes_x{axes_origin.x, axes_origin.y - 30};
    const Vector2 axes_y{axes_origin.x - 30, axes_origin.y};
    arrow2d(axes_origin, axes_x, RED);
    arrow2d(axes_origin, axes_y, GREEN);
    label(font, "+X", axes_x.x + 5, axes_x.y - 12, 16, RED);
    label(font, "+Y", axes_y.x - 23, axes_y.y - 16, 16, GREEN);
    if (model.show_pool_coordinates) {
        draw_pool_coordinates(model, center, radius, font);
    }
    label(font, "Local frame; outer ring " + number(model.config.settings.max_range_m, 1) + " m",
          566, 475, 16, muted);
    if (CheckCollisionPointRec(mouse, sonar_image_area) &&
        IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        model.select_image((center.y - mouse.y) / radius, (center.x - mouse.x) / radius);
    }
}

} // namespace

void render_world(const Model &model, RenderTexture2D world, Font font) {
    draw_world3d(model, world, font);
}

void render_sonar(const Model &model, SonarTexture &image, int requested_size) {
    const int size = std::clamp(requested_size, 384, 2048);
    if (image.texture.id && image.texture.width == size && image.revision == model.scan_revision &&
        image.channel == model.channel && image.estimated_pool == model.estimated_pool &&
        (!model.estimated_pool || image.estimate_revision == model.estimate_revision) &&
        image.gain_db == model.gain_db && image.dynamic_range_db == model.dynamic_range_db) {
        return;
    }
    const std::size_t bin_count = model.scan.front().size();
    constexpr auto outside = std::numeric_limits<std::uint32_t>::max();
    const bool resized = image.texture.id == 0 || image.texture.width != size;
    if (resized || image.mapped_bins != bin_count) {
        const auto pixel_count = static_cast<std::size_t>(size) * static_cast<std::size_t>(size);
        image.sample_map.assign(pixel_count, outside);
        image.pixels.assign(pixel_count, background);
        image.mapped_bins = bin_count;
        const double half = size / 2.0;
        for (int y = 0; y < size; ++y) {
            for (int x = 0; x < size; ++x) {
                const double forward = (half - y - 0.5) / half;
                const double lateral = (half - x - 0.5) / half;
                const double radius = std::hypot(forward, lateral);
                if (radius >= 1 || bin_count == 0) {
                    continue;
                }
                double angle = std::atan2(lateral, forward) * 180 / 3.14159265358979323846;
                if (angle < 0) {
                    angle += 360;
                }
                const auto heading = static_cast<unsigned>(std::lround(angle / 0.9)) % 400;
                const auto bin = static_cast<std::size_t>(radius * static_cast<double>(bin_count));
                image.sample_map[static_cast<std::size_t>(y * size + x)] =
                    static_cast<std::uint32_t>(heading * bin_count + bin);
            }
        }
    }

    // Convert each bin once; nearest-range maximum commutes with monotonic display scaling.
    std::vector<unsigned char> levels(400 * bin_count);
    for (unsigned heading = 0; heading < model.scan.size(); ++heading) {
        for (std::size_t bin = 0; bin < bin_count; ++bin) {
            levels[heading * bin_count + bin] = static_cast<unsigned char>(
                255 * model.display_level(model.image_energy(heading, bin)));
        }
    }
    const auto footprint = std::max<std::size_t>(1, bin_count / static_cast<std::size_t>(size / 2));
    for (std::size_t pixel = 0; pixel < image.sample_map.size(); ++pixel) {
        const auto sample = image.sample_map[pixel];
        if (sample == outside) {
            continue;
        }
        const auto bin = sample % bin_count;
        const auto base = sample - bin;
        const auto first = base + (bin < footprint ? 0 : bin - footprint);
        const auto last = base + std::min(bin_count - 1, bin + footprint);
        const auto brightness = *std::max_element(levels.data() + first, levels.data() + last + 1);
        image.pixels[pixel] = {static_cast<unsigned char>(brightness / 3), brightness,
                               static_cast<unsigned char>(brightness * 0.9), 255};
    }
    if (resized) {
        if (image.texture.id) {
            UnloadTexture(image.texture);
        }
        image.texture = LoadTextureFromImage(
            {image.pixels.data(), size, size, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8});
        SetTextureFilter(image.texture, TEXTURE_FILTER_BILINEAR);
    } else {
        UpdateTexture(image.texture, image.pixels.data());
    }
    image.revision = model.scan_revision;
    image.estimate_revision = model.estimate_revision;
    image.channel = model.channel;
    image.estimated_pool = model.estimated_pool;
    image.gain_db = model.gain_db;
    image.dynamic_range_db = model.dynamic_range_db;
}

void update_camera_input(Model &model, const Layout &layout, CameraInput &input, Vector2 mouse) {
    const auto drawer = drawer_area(model, layout);
    const bool over_drawer =
        (model.settings_open || model.details_open || model.playback_open || model.display_open) &&
        CheckCollisionPointRec(mouse, {drawer.x, drawer.y, drawer.width, drawer.height});
    if (model.help_open || model.projection != Projection::Perspective) {
        input.dragging = false;
        model.camera_dragging = false;
        return;
    }
    if (input.dragging) {
        if (!IsMouseButtonDown(input.button)) {
            input.dragging = false;
        } else {
            model.orbit_camera(-(mouse.x - input.previous.x) / layout.world.width * 180,
                               (mouse.y - input.previous.y) / layout.world.height * 120);
            input.previous = mouse;
        }
    } else if (!over_drawer &&
               CheckCollisionPointRec(mouse, {layout.world.x, layout.world.y, layout.world.width,
                                              layout.world.height})) {
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) || IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) {
            input.dragging = true;
            input.button =
                IsMouseButtonPressed(MOUSE_BUTTON_LEFT) ? MOUSE_BUTTON_LEFT : MOUSE_BUTTON_RIGHT;
            input.previous = mouse;
        }
    }
    if (!over_drawer && CheckCollisionPointRec(mouse, {layout.world.x, layout.world.y,
                                                       layout.world.width, layout.world.height})) {
        model.zoom_camera(GetMouseWheelMove());
    }
    model.camera_dragging = input.dragging;
}

void draw_interface(Model &model, RenderTexture2D world, Texture2D sonar_image, Vector2 mouse,
                    Font font, const Layout &layout) {
    ClearBackground(background);
    SetMouseCursor(MOUSE_CURSOR_DEFAULT);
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
    text_at("PING360 / FOLLOW THE SOUND", layout.header.x, layout.header.y, 25);
    text_at("Compare physical paths with apparent sonar returns", layout.header.x,
            layout.header.y + 31 * s, 15, muted);
    float header_x = layout.header.x + layout.header.width - 474 * s;
    if (button(font, "Profile", {header_x, layout.header.y, 85 * s, h}, active_mouse,
               model.profile_open)) {
        model.profile_open = !model.profile_open;
    }
    header_x += 94 * s;
    if (button(font, "Details", {header_x, layout.header.y, 85 * s, h}, active_mouse,
               model.details_open)) {
        model.details_open = !model.details_open;
        model.settings_open = false;
        model.playback_open = false;
        model.display_open = false;
    }
    header_x += 94 * s;
    if (button(font, "Display", {header_x, layout.header.y, 85 * s, h}, active_mouse,
               model.display_open)) {
        model.display_open = !model.display_open;
        model.settings_open = false;
        model.details_open = false;
        model.playback_open = false;
    }
    header_x += 94 * s;
    if (button(font, "Settings", {header_x, layout.header.y, 85 * s, h}, active_mouse,
               model.settings_open)) {
        model.settings_open = !model.settings_open;
        model.details_open = false;
        model.playback_open = false;
        model.display_open = false;
    }
    header_x += 94 * s;
    if (button(font, "Help [H]", {header_x, layout.header.y, 95 * s, h}, active_mouse)) {
        model.help_open = true;
    }
    if (IsKeyPressed(KEY_H)) {
        model.help_open = !model.help_open;
    }
    const bool drawer =
        model.settings_open || model.details_open || model.playback_open || model.display_open;
    if (drawer || model.help_open) {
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
    const auto ray = layout.ray_panel;
    DrawRectangleRec(box(ray), panel);
    text_at("RAY", ray.x + 10 * s, ray.y + 8 * s, 18);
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
    if (button(font, model.move_sonar_mode ? "Done moving" : "Move sonar",
               {ray.x + 205 * s, ray.y + 5 * s, 120 * s, h}, content_mouse,
               model.move_sonar_mode)) {
        model.move_sonar_mode = !model.move_sonar_mode;
        model.position_dragging = false;
        if (model.move_sonar_mode) {
            model.set_route_playing(false);
            model.projection = Projection::Top;
            model.sonar_aligned = false;
            model.set_scan_playing(false);
            model.status =
                "Drag TX / RX in the pool top view; release to recalculate the stationary scan.";
        }
    }
    float x = ray.x + ray.width - 245 * s;
    const char *views[] = {"3D", "Top", "Side", "Reset"};
    for (int i = 0; i < 4; ++i) {
        if (button(font, views[i], {x, ray.y + 5 * s, 54 * s, h}, content_mouse,
                   i < 3 && static_cast<int>(model.projection) == i)) {
            if (i < 3) {
                model.move_sonar_mode = false;
                model.position_dragging = false;
                model.projection = static_cast<Projection>(i);
                if (i != 1) {
                    model.sonar_aligned = false;
                }
            } else {
                model.reset_camera();
            }
        }
        x += 60 * s;
    }
    if (button(font, "Ray paths", {ray.x + 10 * s, ray.y + 36 * s, 100 * s, h}, content_mouse,
               !model.wavefront_mode)) {
        model.wavefront_mode = false;
        model.restart_playback();
    }
    if (button(font, "Wavefront", {ray.x + 118 * s, ray.y + 36 * s, 110 * s, h}, content_mouse,
               model.wavefront_mode)) {
        model.wavefront_mode = true;
        model.restart_playback();
    }
    const auto area = layout.world;
    BeginScissorMode(static_cast<int>(area.x), static_cast<int>(area.y),
                     static_cast<int>(area.width), static_cast<int>(area.height));
    if (model.projection == Projection::Perspective) {
        DrawTexturePro(world.texture,
                       {0, 0, static_cast<float>(world.texture.width),
                        -static_cast<float>(world.texture.height)},
                       box(area), {0, 0}, 0, WHITE);
    } else {
        draw_world2d(model, font, box(area));
    }
    EndScissorMode();
    text_at(model.move_sonar_mode ? "Drag TX / RX; release recalculates the scan"
            : !model.wavefront_mode && model.channel == Channel::Volume &&
                    model.config.settings.water_backscatter_per_m > 0 && model.received_count() == 0
                ? "Water backscatter is visible in the profile"
            : !model.wavefront_mode && model.received_count() == 0
                ? "No returns: try Wavefront or another angle"
            : model.wavefront_mode ? "Cyan: incident / Amber: reflected"
                                   : "Cyan out / Amber return / Purple apparent",
            ray.x + 10 * s, ray.y + ray.height - 25 * s, 14, muted);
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
    draw_panel(
        {494, 78, 460, 444}, layout.image_panel,
        [&](Vector2 local) { sonar_panel(model, sonar_image, local, font); }, content_mouse);
    // Native timeline: scan rotation and echo propagation have independent clocks.
    const auto t = layout.transport;
    float y = t.y;
    text_at("Angle " + std::to_string(model.ping.angle_grad) + " grad / " +
                number(model.ping.angle_grad * 0.9, 1) + " deg",
            t.x, y + 4 * s, 17);
    const auto angle = static_cast<unsigned>(
        std::lround(slider({t.x + t.width * .48F, y, t.width * .50F, 25 * s},
                           model.ping.angle_grad / 399.0, content_mouse, cyan) *
                    399));
    if (angle != model.ping.angle_grad) {
        model.set_angle(angle);
    }
    y += 30 * s;
    if (button(font, model.scan_playing ? "Pause 360 scan" : "Play 360 scan", {t.x, y, 150 * s, h},
               content_mouse, model.scan_playing)) {
        model.set_scan_playing(!model.scan_playing);
    }
    if (button(font, "-", {t.x + 160 * s, y, 28 * s, h}, content_mouse)) {
        model.scan_speed_grad_s = std::max(2.0, model.scan_speed_grad_s - 10);
    }
    if (button(font, "+", {t.x + 196 * s, y, 28 * s, h}, content_mouse)) {
        model.scan_speed_grad_s = std::min(80.0, model.scan_speed_grad_s + 10);
    }
    if (button(font, model.route_playing ? "Pause route" : "Play route",
               {t.x + t.width - 270 * s, y, 130 * s, h}, content_mouse, model.route_playing)) {
        model.set_route_playing(!model.route_playing);
    }
    if (button(font, "Playback...", {t.x + t.width - 130 * s, y, 130 * s, h}, content_mouse,
               model.playback_open)) {
        model.playback_open = !model.playback_open;
        model.display_open = false;
        model.settings_open = false;
        model.details_open = false;
    }
    text_at(number(400 / model.scan_speed_grad_s, 1) +
                (model.route_playing ? " s/revolution (scan snapshots)"
                                     : " s/revolution (illustration, static pose)"),
            t.x + 238 * s, y + 5 * s, 15, muted);
    y += 32 * s;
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
    text_at(timing, t.x, t.y + t.height - 17 * s, 14, muted);
    if (model.profile_open) {
        // Profile geometry uses its whole native width; text and the range axis stay readable.
        const auto p = layout.profile;
        DrawRectangleRec(box(p), panel);
        text_at("ECHO PROFILE  |  direct / multipath / particles", p.x + 10 * s, p.y + 7 * s, 16,
                muted);
        const Rectangle plot{p.x + 38 * s, p.y + 33 * s, p.width - 54 * s, p.height - 80 * s};
        const float base = plot.y + plot.height;
        for (int level = 0; level <= 2; ++level) {
            const float py = plot.y + static_cast<float>(level) * plot.height / 2;
            DrawLineV({plot.x, py}, {plot.x + plot.width, py}, Color{48, 65, 82, 255});
            text_at(number(-model.dynamic_range_db * level / 2 - model.gain_db, 0), p.x + 3 * s,
                    py - 6, 13, muted);
        }
        for (const auto &bin : model.ping.profile) {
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
        if (model.display_open) {
            DrawRectangleRec(box(p), panel);
            const float px = p.x + 18;
            float py = p.y + 20;
            label(font, "DISPLAY", px, py, 21);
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
            brightness("Gain: " + number(model.gain_db, 0) + " dB", model.gain_db, -40, 60, 5);
            brightness("Span: " + number(model.dynamic_range_db, 0) + " dB", model.dynamic_range_db,
                       20, 120, 10);
            wrapped(font, "Raw and Estimated share this brightness reference.", px, py,
                    p.width - 36, 18, muted);
            py += 62;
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
            py += 46;
            wrapped(font,
                    "Drag the 3D view to orbit. Move sonar uses the pool top view; Align sonar "
                    "matches the image frame.",
                    px, py, p.width - 36, 18, muted);
        } else if (model.playback_open) {
            DrawRectangleRec(box(p), panel);
            const float px = p.x + 18;
            float py = p.y + 20;
            label(font, "PLAYBACK / TRANSMISSION", px, py, 21);
            py += 40;
            if (button(font, model.loop_playback ? "Loop: on" : "Loop: off",
                       {px, py, p.width - 36, 30}, drawer_mouse, model.loop_playback)) {
                model.loop_playback = !model.loop_playback;
            }
            py += 42;
            const auto adjustment = [&](const std::string &caption, double &value, double lower,
                                        double upper, double step) {
                label(font, caption, px, py + 5, 18, muted);
                if (button(font, "-", {p.x + p.width - 86, py, 30, 28}, drawer_mouse)) {
                    value = std::max(lower, value - step);
                    model.restart_playback();
                }
                if (button(font, "+", {p.x + p.width - 48, py, 30, 28}, drawer_mouse)) {
                    value = std::min(upper, value + step);
                    model.restart_playback();
                }
                py += 40;
            };
            adjustment("Display cycle: " + number(model.playback_seconds, 0) + " s",
                       model.playback_seconds, 1, 30, 1);
            adjustment("View window: " + (model.simulation_window_ms == 0
                                              ? std::string("Auto")
                                              : number(model.simulation_window_ms, 0) + " ms"),
                       model.simulation_window_ms, 0, 100, 1);
            label(font, "Receiver range is unchanged.", px, py, 18, muted);
            py += 34;
            if (button(font,
                       model.transport_fade ? "Relative energy fade: on"
                                            : "Relative energy fade: off",
                       {px, py, p.width - 36, 30}, drawer_mouse, model.transport_fade)) {
                model.transport_fade = !model.transport_fade;
            }
            py += 40;
            adjustment("TX width: " + number(model.draft.settings.transmit_duration_us, 0) + " us",
                       model.draft.settings.transmit_duration_us, 1, 1000, 20);
            if (button(font, "Apply draft / TX width", {px, py, p.width - 36, 30}, drawer_mouse)) {
                model.apply(model.draft, model.ping.angle_grad);
            }
            py += 40;
            wrapped(font,
                    "TX width changes the pulse. Display time slows the picture. View window never "
                    "changes receiver range. Fade is a transport proxy.",
                    px, py, p.width - 36, 18, muted);
            py += 72;
            label(font,
                  "Fronts: " + number(model.emission_rate_hz(), 2) + "/s, 8 x 64 mesh (visual)", px,
                  py, 18, muted);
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
        DrawRectangle(0, 0, GetScreenWidth(), GetScreenHeight(), Color{0, 0, 0, 210});
        const float width = std::min(850.0F, static_cast<float>(GetScreenWidth()) - 40),
                    height = std::min(600.0F, static_cast<float>(GetScreenHeight()) - 36);
        const float left = (static_cast<float>(GetScreenWidth()) - width) / 2,
                    top = (static_cast<float>(GetScreenHeight()) - height) / 2;
        DrawRectangleRounded({left, top, width, height}, .03F, 4, panel);
        text_at("READING THE SONAR", left + 20 * s, top + 18 * s, 24);
        float py = top + 62 * s;
        const auto paragraph = [&](const char *heading, const char *body) {
            text_at(heading, left + 20 * s, py, 18, cyan);
            py += 27;
            std::istringstream words(body);
            std::string word, line;
            while (words >> word) {
                const auto candidate = line.empty() ? word : line + ' ' + word;
                if (!line.empty() &&
                    MeasureTextEx(font, candidate.c_str(), 18.0F, .5F).x > width - 40 * s) {
                    text_at(line, left + 20 * s, py, 17);
                    py += 24;
                    line = word;
                } else {
                    line = candidate;
                }
            }
            text_at(line, left + 20 * s, py, 17);
            py += 38;
        };
        paragraph("Why does multipath make a larger ghost rectangle?",
                  "The sonar shows half the full sound route. A wall 4 m away gives an 8 m "
                  "roundtrip and is shown at 4 m. A reflected 12 m roundtrip is shown at 6 m along "
                  "the head bearing, even if no wall is there.");
        paragraph("Raw / Estimated and range rings",
                  "Estimated fits wall candidates to the combined scan. Relaxed accepts less "
                  "support; Strict requires more. Compare candidates with Raw returns at the "
                  "same gain and span. White segments can include coherent ghosts.");
        paragraph("One narrow fan rotates through 360 degrees",
                  "Ping360 has a nominal 2 degree horizontal by 25 degree vertical beam. One ping "
                  "illuminates that fan, not the entire circle. Play 360 scan uses an illustration "
                  "speed with a stationary vehicle.");
        paragraph("Received paths and geometric fronts",
                  "All returns shows routes that reach TX/RX, from one ping on one clock. Cyan "
                  "travels out; "
                  "amber returns. Different routes arrive at different times. Wavefront is "
                  "diagnostic geometry, not received pressure.");
        if (button(font, "Close help [H]",
                   {left + width / 2 - 80 * s, top + height - 40 * s, 160 * s, 28 * s}, mouse)) {
            model.help_open = false;
        }
    }
}

} // namespace viewer
