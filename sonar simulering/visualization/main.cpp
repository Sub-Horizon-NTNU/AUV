#include "model.hpp"
#include "view.hpp"

#include "raylib.h"

#include <algorithm>
#include <charconv>
#include <chrono>
#include <exception>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>

#ifdef _WIN32
namespace viewer {
bool memory_pressure(bool wavefront, bool scanning, bool route, std::size_t fronts);
}
#endif

namespace {

// Texture objects must be released before their window's graphics context.
struct GraphicsResources {
    RenderTexture2D world{};
    viewer::SonarTexture sonar_image;
    viewer::SonarTexture raw_comparison;
    Font font{};
    bool owns_font{};

    GraphicsResources() = default;
    GraphicsResources(const GraphicsResources &) = delete;
    GraphicsResources &operator=(const GraphicsResources &) = delete;

    ~GraphicsResources() {
        for (const auto *image : {&sonar_image, &raw_comparison}) {
            if (image->texture.id != 0) {
                UnloadTexture(image->texture);
            }
            if (image->shader.id != 0) {
                UnloadShader(image->shader);
            }
        }
        if (owns_font) {
            UnloadFont(font);
        }
        if (world.id != 0) {
            UnloadRenderTexture(world);
        }
        if (IsWindowReady()) {
            CloseWindow();
        }
    }
};

} // namespace

int main(int argc, char **argv) {
    try {
        std::filesystem::path config_path;
        std::filesystem::path recording_path;
        bool raw_view = false;
        std::filesystem::path screenshot_path;
        bool smoke_test = false;
        bool wavefront_mode = false;
        bool show_diffuse = true;
        bool scattering_controls = false;
        bool receiver_controls = false;
        bool object_filter_controls = false;
        bool saved_controls = false;
        bool restore_saved = false;
        bool short_rescan = false;
        bool pool_controls = false;
        bool align_sonar = false;
        int window_width = 1280;
        int window_height = 800;
        bool guide = false;
        bool scan = false;
        unsigned benchmark_frames = 0;
        bool history_qa = false;
        bool playback_qa = false;
        bool display_qa = false;
        bool vehicle_qa = false;
        bool denoise = false;
        bool estimated_qa = false;
        bool coordinates_qa = false;
        bool route_qa = false;
        bool estimated_route = false;
        unsigned sweep_coverage = 0;
        unsigned simulation_speed = 0;
        unsigned calibration_step = 0;
        bool precise_object = false;
        bool compare_motion = false;
        bool overlay = false, plateau = false;
        bool test_panel = false;
        bool test_percentiles = false;
        bool returns = false;
        bool details = false;
        bool move_sonar = false;
        bool mission = false;
        bool autonomy = false, hide_sonar = false;
        for (int index = 1; index < argc; ++index) {
            const std::string argument = argv[index];
            if (argument == "--ping-csv" && index + 1 < argc) {
                recording_path = argv[++index];
            } else if (argument == "--overlay") {
                overlay = true;
            } else if (argument == "--plateau") {
                plateau = true;
            } else if (argument == "--raw") {
                raw_view = true;
            } else if (argument == "--smoke-test") {
                smoke_test = true;
            } else if (argument == "--benchmark-frames" && index + 1 < argc) {
                const std::string value = argv[++index];
                const auto parsed =
                    std::from_chars(value.data(), value.data() + value.size(), benchmark_frames);
                if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size() ||
                    benchmark_frames < 1 || benchmark_frames > 10000) {
                    throw std::invalid_argument("benchmark frames must be 1..10000");
                }
            } else if (argument == "--sweep-coverage" && index + 1 < argc) {
                const std::string value = argv[++index];
                const auto parsed = std::from_chars(value.data(), value.data() + value.size(), sweep_coverage);
                if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size() ||
                    sweep_coverage < 1 || sweep_coverage > 100) {
                    throw std::invalid_argument("sweep coverage must be 1..100 percent");
                }
            } else if (argument == "--precise-object") {
                precise_object = true;
            } else if (argument == "--compare-motion") {
                compare_motion = true;
            } else if (argument == "--sim-speed" && index + 1 < argc) {
                const std::string value = argv[++index];
                const auto parsed = std::from_chars(value.data(), value.data() + value.size(), simulation_speed);
                if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size() ||
                    simulation_speed == 0 || simulation_speed > 16 ||
                    (simulation_speed & (simulation_speed - 1)) != 0) {
                    throw std::invalid_argument("simulation speed must be 1, 2, 4, 8 or 16");
                }
            } else if (argument == "--calibration-step" && index + 1 < argc) {
                const std::string value = argv[++index];
                const auto parsed = std::from_chars(value.data(), value.data() + value.size(), calibration_step);
                if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size() ||
                    (calibration_step != 1 && calibration_step != 2 && calibration_step != 4)) {
                    throw std::invalid_argument("calibration step must be 1, 2 or 4");
                }
            } else if (argument == "--estimated") {
                estimated_qa = true;
            } else if (argument == "--coordinates") {
                coordinates_qa = true;
            } else if (argument == "--test-panel") {
                test_panel = true;
            } else if (argument == "--test-percentiles") {
                test_panel = test_percentiles = true;
            } else if (argument == "--object-filter") {
                object_filter_controls = true;
            } else if (argument == "--saved-setups") {
                saved_controls = true;
            } else if (argument == "--restore-saved") {
                restore_saved = true;
            } else if (argument == "--short-rescan") {
                short_rescan = true;
            } else if (argument == "--route") {
                route_qa = true;
            } else if (argument == "--estimated-route") {
                route_qa = estimated_route = true;
            } else if (argument == "--history") {
                history_qa = true;
            } else if (argument == "--playback") {
                playback_qa = true;
            } else if (argument == "--vehicle") {
                vehicle_qa = pool_controls = true;
            } else if (argument == "--denoise") {
                denoise = true;
            } else if (argument == "--display") {
                display_qa = true;
            } else if (argument == "--align-sonar") {
                align_sonar = true;
            } else if (argument == "--wavefront") {
                wavefront_mode = true;
            } else if (argument == "--no-diffuse") {
                show_diffuse = false;
            } else if (argument == "--autonomy") {
                autonomy = true;
            } else if (argument == "--hide-sonar") {
                hide_sonar = true;
            } else if (argument == "--settings") {
                pool_controls = true;
            } else if (argument == "--receiver") {
                receiver_controls = true;
            } else if (argument == "--scattering") {
                scattering_controls = true;
            } else if (argument == "--guide") {
                guide = true;
            } else if (argument == "--mission") {
                mission = true;
            } else if (argument == "--move-sonar") {
                move_sonar = true;
            } else if (argument == "--details") {
                details = true;
            } else if (argument == "--returns") {
                returns = true;
            } else if (argument == "--scan360") {
                scan = true;
            } else if ((argument == "--width" || argument == "--height") && index + 1 < argc) {
                const std::string value = argv[++index];
                int dimension{};
                const auto parsed =
                    std::from_chars(value.data(), value.data() + value.size(), dimension);
                const int lower = argument == "--width" ? 1000 : 700;
                if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size() ||
                    dimension < lower || dimension > 4000) {
                    throw std::invalid_argument(argument + " must be an integer from " +
                                                std::to_string(lower) + " to 4000");
                }
                (argument == "--width" ? window_width : window_height) = dimension;
            } else if (argument == "--help") {
                std::cout
                    << "sonar_viewer [--config FILE] [--wavefront] [--no-diffuse] [--scattering] [--smoke-test] "
                       "[--screenshot FILE.png] [--width N --height N] [--guide] [--scan360] "
                       "[--align-sonar] [--returns] [--details] [--move-sonar] [--vehicle] "
                    "[--display] [--denoise] [--sweep-coverage N] [--compare-motion] [--mission] "
                    "[--autonomy] [--hide-sonar] [--raw] [--ping-csv FILE] [--overlay] [--plateau]\n"
                       "Interactive stationary Ping360 model. Illustrative defaults if no config.\n"
                       "Arrows: angle/echo, Space: pause, Escape: close.\n"
                       "Smoke test renders 8 frames then exits. Screenshot is written only when "
                       "requested.\n";
                return 0;
            } else if ((argument == "--config" || argument == "--screenshot") && index + 1 < argc) {
                (argument == "--config" ? config_path : screenshot_path) = argv[++index];
            } else {
                throw std::invalid_argument("unknown option or missing value: " + argument);
            }
        }
        viewer::Model model(config_path);
        model.show_diffuse = show_diffuse;
        if (restore_saved || (config_path.empty() && !smoke_test && !benchmark_frames)) {
            model.refresh_saved_setups(viewer::setup_directory());
            if (!model.saved_setups.empty()) {
                model.load_setup(model.saved_setups.front());
            }
        }
        if (simulation_speed) {
            model.simulation_speed = simulation_speed;
        }
        if (calibration_step) {
            model.calibration_step = calibration_step;
        }
        if (align_sonar) {
            model.align_with_sonar();
        }
        model.move_sonar_mode = move_sonar;
        if (move_sonar) {
            model.projection = viewer::Projection::Top;
            model.sonar_aligned = false;
        }
        if (wavefront_mode) {
            model.wavefront_mode = true;
        }
        if (returns) {
            model.all_returns = true;
        }
        if (saved_controls) {
            model.settings_tab = viewer::SettingsTab::Saved;
            model.refresh_saved_setups(viewer::setup_directory());
        } else if (object_filter_controls) {
            model.settings_tab = viewer::SettingsTab::ObjectFilter;
        } else if (receiver_controls) {
            model.settings_tab = viewer::SettingsTab::Receiver;
        } else if (scattering_controls) {
            model.settings_tab = viewer::SettingsTab::Scattering;
        }
        model.settings_open = (pool_controls || scattering_controls || receiver_controls ||
                               object_filter_controls || saved_controls) &&
                              !display_qa && !playback_qa;
        model.details_open = details && !model.settings_open && !display_qa && !playback_qa;
        if (vehicle_qa) {
            model.settings_tab = viewer::SettingsTab::Vehicle;
            model.vehicle_camera = true;
        }
        model.help_open = guide;
        model.test_open = test_panel;
        model.test_percentiles = test_percentiles;
        model.display_open = display_qa;
        if (denoise) model.noise_filter = viewer::NoiseFilter::Strong;
        if (estimated_qa) {
            model.set_estimated_pool(true);
        }
        if (short_rescan) {
            model.set_short_rescan(true);
        }
        if (sweep_coverage) {
            model.set_sweep_coverage(sweep_coverage);
        }
        if (precise_object) {
            model.localize_nearest_object();
        }
        model.hide_sonar = hide_sonar;
        model.show_autonomy = autonomy;
        if (autonomy) {
            model.projection = viewer::Projection::Top;
            model.sonar_aligned = align_sonar;
            model.transport_tab = viewer::TransportTab::Mission;
        }
        model.compare_motion = compare_motion && !hide_sonar && !autonomy;
        if (coordinates_qa) {
            model.transport_tab = viewer::TransportTab::Coords;
        } else if (playback_qa) {
            model.transport_tab = viewer::TransportTab::Settings;
        }
        const unsigned initial_scan_revision = model.scan_revision;
        if (estimated_route) {
            model.set_route_control(viewer::RouteControl::Estimated);
        }
        if (route_qa) {
            model.set_route_playing(true);
            if (smoke_test) {
                model.tick(0.5);
            }
        }
        model.set_scan_playing(scan || model.route_calibrating);
        if (mission) {
            model.transport_tab = viewer::TransportTab::Mission;
            model.start_mission();
        }
        if (smoke_test && returns) {
            model.progress = 0.3;
            model.playing = false;
        }
        if (smoke_test && wavefront_mode && !mission) {
            model.progress = 0.43;
            model.playing = false;
        }
        if (benchmark_frames && !mission) {
            model.progress = 0.43;
            model.playing = false;
            if (!model.route_calibrating) {
                model.set_scan_playing(false);
            }
        }
        if (history_qa) {
            model.wavefront_mode = true;
            model.set_scan_playing(true);
            model.playing = true;
            model.tick(4.5);
            model.playing = false;
            model.scan_playing = false;
        }
        GraphicsResources graphics;
        SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_MSAA_4X_HINT);
        if (raw_view) {
            model.raw_view = true;
            model.set_estimated_pool(false);
        }
        if (!recording_path.empty()) model.load_recording(recording_path);
        if (plateau && !model.recording.data.empty() && !model.recording.msis)
            model.analyze_file(viewer::RecordingFit::Plateau);
        model.map_truth = model.map_sonar = model.compare_overlay = overlay;
        InitWindow(window_width, window_height, "Ping360 - Follow the sound");
        if (!IsWindowReady()) {
            throw std::runtime_error("raylib could not create a graphics window");
        }
        SetWindowMinSize(1000, 700);
        SetExitKey(KEY_NULL);
        SetTargetFPS(benchmark_frames ? 0 : 60);
        // Use a locally installed UI font; other platforms retain raylib's default font.
        graphics.font = GetFontDefault();
        const char *font_path = "C:/Windows/Fonts/segoeui.ttf";
        if (FileExists(font_path)) {
            const Font loaded = LoadFontEx(font_path, 64, nullptr, 0);
            if (loaded.texture.id != 0) {
                graphics.font = loaded;
                graphics.owns_font = loaded.texture.id != GetFontDefault().texture.id;
                GenTextureMipmaps(&graphics.font.texture);
                SetTextureFilter(graphics.font.texture, TEXTURE_FILTER_TRILINEAR);
            }
        }
        viewer::CameraInput camera_input;
        unsigned frames = 0;
        double render_cpu_ms = 0;
        double submit_cpu_ms = 0;
        while (!WindowShouldClose()) {
            if (IsFileDropped()) {
                const auto files = LoadDroppedFiles();
                try {
                    if (files.count) {
                        const auto path = std::filesystem::u8path(files.paths[0]);
                        if (path.extension()==".cfg") model.load_pool(path);
                        else model.load_recording(path);
                    }
                } catch (const std::exception &e) {
                    model.status = e.what();
                }
                UnloadDroppedFiles(files);
            }
#ifdef _WIN32
            if (!smoke_test && !benchmark_frames &&
                viewer::memory_pressure(model.wavefront_mode, model.scan_playing,
                                        model.route_playing, model.emitted_fronts.size())) {
                SetWindowTitle("Ping360 - Paused at 4 GiB private memory. Escape to close");
                // Stop both rendering and simulation. Keep the window responsive.
                while (!WindowShouldClose() && !IsKeyPressed(KEY_ESCAPE)) {
                    WaitTime(0.1);
                    PollInputEvents();
                }
                return 1;
            }
#endif
            if (IsKeyPressed(KEY_ESCAPE) && !camera_input.dragging) {
                if (model.position_dragging) {
                    model.position_dragging = false;
                    model.move_sonar_mode = false;
                } else if (model.help_open) {
                    model.help_open = false;
                } else if (model.settings_open || model.details_open || model.display_open ||
                           model.test_open) {
                    model.test_open = false;
                    model.settings_open = false;
                    model.details_open = false;
                    model.display_open = false;
                } else if (model.transport_tab != viewer::TransportTab::Play) {
                    model.transport_tab = viewer::TransportTab::Play;
                } else if (model.compare_motion) {
                    model.compare_motion = false;
                } else if (model.move_sonar_mode) {
                    model.move_sonar_mode = false;
                } else {
                    break;
                }
            }
            const auto layout =
                viewer::calculate_layout(GetScreenWidth(), GetScreenHeight(), model.profile_open,
                                         model.hide_sonar);
            const int target_width = std::max(1, static_cast<int>(layout.world.width));
            const int target_height = std::max(1, static_cast<int>(layout.world.height));
            if (graphics.world.texture.width != target_width ||
                graphics.world.texture.height != target_height) {
                if (graphics.world.id) {
                    UnloadRenderTexture(graphics.world);
                }
                graphics.world = LoadRenderTexture(target_width, target_height);
                SetTextureFilter(graphics.world.texture, TEXTURE_FILTER_BILINEAR);
            }
            viewer::update_camera_input(model, layout, camera_input, GetMousePosition());
            const Vector2 mouse = GetMousePosition();
            const double elapsed = mission && benchmark_frames ? 1.0 / 60 : GetFrameTime();
            model.tick(elapsed * model.simulation_speed);
            const bool pool_pair = model.comparing_recording();
            const bool comparing = !model.hide_sonar && model.compare_motion && (model.sweep || pool_pair);
            const auto render_begin = std::chrono::steady_clock::now();
            if (!comparing && model.projection == viewer::Projection::Perspective) {
                viewer::render_world(model, graphics.world, graphics.font);
            }
            render_cpu_ms += std::chrono::duration<double, std::milli>(
                                 std::chrono::steady_clock::now() - render_begin)
                                 .count();
            if (!model.hide_sonar)
                viewer::update_sonar_texture(model, graphics.sonar_image,
                    pool_pair ? viewer::SonarImageMode::File :
                    comparing ? viewer::SonarImageMode::CorrectedSweep : viewer::SonarImageMode::Display);
            if (comparing) {
                viewer::update_sonar_texture(model, graphics.raw_comparison,
                    pool_pair ? viewer::SonarImageMode::Live : viewer::SonarImageMode::RawSweep);
            }
            const bool map_scan = !comparing && model.autonomy_visible() && model.map_sonar &&
                                  model.mapped_scan.present.any();
            if (map_scan) viewer::update_sonar_texture(model, graphics.raw_comparison, viewer::SonarImageMode::Map);
            BeginDrawing();
            viewer::draw_interface(model, graphics.world, graphics.sonar_image,
                                   comparing ? &graphics.raw_comparison : nullptr, mouse,
                                   graphics.font, layout, map_scan ? &graphics.raw_comparison : nullptr);
            submit_cpu_ms += std::chrono::duration<double, std::milli>(
                                 std::chrono::steady_clock::now() - render_begin)
                                 .count();
            EndDrawing();
            ++frames;
            const bool route_rendered = !route_qa || model.scan_revision != initial_scan_revision;
            if (smoke_test && !route_rendered && frames >= 300) {
                throw std::runtime_error("route smoke test did not render a new scan");
            }
            if ((benchmark_frames && frames >= benchmark_frames) ||
                (smoke_test && frames >= 8 && route_rendered)) {
                if (!screenshot_path.empty()) {
                    TakeScreenshot(screenshot_path.string().c_str());
                }
                break;
            }
        }
        if (benchmark_frames) {
            std::cout << "render_world CPU average " << render_cpu_ms / frames << " ms over "
                      << frames << " frames; total render CPU submission " << submit_cpu_ms / frames
                      << " ms/frame (excludes frame wait)\n";
        }
        if (!smoke_test && !benchmark_frames && !screenshot_path.empty()) {
            TakeScreenshot(screenshot_path.string().c_str());
        }
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "sonar_viewer: " << error.what() << '\n';
        return 1;
    }
}
