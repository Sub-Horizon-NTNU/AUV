#include "sonar/io.hpp"
#include "sonar/robosub.hpp"

#include <charconv>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <string>

namespace sonar {
namespace {

std::string trim(const std::string &text) {
    const auto first = text.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
        return {};
    }
    return text.substr(first, text.find_last_not_of(" \t\r\n") - first + 1);
}

double parse_number(const std::string &text) {
    std::size_t consumed = 0;
    const double result = std::stod(text, &consumed);
    if (consumed != text.size()) {
        throw std::invalid_argument("expected a number without trailing characters");
    }
    return result;
}

unsigned parse_count(const std::string &text) {
    unsigned result = 0;
    const auto parsed = std::from_chars(text.data(), text.data() + text.size(), result);
    if (parsed.ec != std::errc{} || parsed.ptr != text.data() + text.size()) {
        throw std::invalid_argument("expected a nonnegative integer");
    }
    return result;
}

std::string surface_labels(std::uint8_t mask) {
    if (mask == 0) {
        return "sonar";
    }
    std::string result;
    for (unsigned face = 0; face < 6; ++face) {
        if ((mask & (1U << face)) != 0) {
            if (!result.empty()) {
                result += '|';
            }
            result += surface_name(static_cast<Surface>(face));
        }
    }
    return result;
}

std::ofstream output_file(const std::filesystem::path &path) {
    std::ofstream stream(path);
    stream.exceptions(std::ios::badbit | std::ios::failbit);
    stream << std::setprecision(17);
    return stream;
}

template <class Scene>
auto numeric_fields(Scene &config) {
    return std::map<std::string, decltype(&config.pool.length_m)>{
        {"pool_length_m", &config.pool.length_m},
        {"pool_width_m", &config.pool.width_m},
        {"pool_depth_m", &config.pool.depth_m},
        {"wall_reflection", &config.pool.wall_reflection},
        {"floor_reflection", &config.pool.floor_reflection},
        {"surface_reflection", &config.pool.surface_reflection},
        {"sonar_x_m", &config.pose.position_m.x},
        {"sonar_y_m", &config.pose.position_m.y},
        {"sonar_z_m", &config.pose.position_m.z},
        {"sonar_roll_deg", &config.pose.roll_deg},
        {"sonar_pitch_deg", &config.pose.pitch_deg},
        {"sonar_yaw_deg", &config.pose.yaw_deg},
        {"sound_speed_m_s", &config.settings.sound_speed_m_s},
        {"max_range_m", &config.settings.max_range_m},
        {"transmit_duration_us", &config.settings.transmit_duration_us},
        {"absorption_per_m", &config.settings.absorption_per_m},
        {"backscatter_fraction", &config.settings.backscatter_fraction},
        {"frequency_hz", &config.settings.frequency_hz},
        {"surface_roughness_m", &config.settings.surface_roughness_m},
        {"volume_strength", &config.settings.volume_strength},
        {"speckle_strength", &config.settings.speckle_strength},
        {"receiver_noise_mean", &config.settings.receiver_noise_mean},
        {"receiver_floor", &config.settings.receiver_floor},
        {"mount_height_m", &config.mount_height_m},
        {"layer_speed_delta_m_s", &config.settings.layer_speed_delta_m_s},
        {"water_backscatter_per_m", &config.settings.water_backscatter_per_m},
        {"water_current_x_m_s", &config.settings.water_current_x_m_s},
        {"water_current_y_m_s", &config.settings.water_current_y_m_s},
        {"water_time_s", &config.settings.water_time_s},
        {"obstacle_time_s", &config.obstacle_time_s},
        {"fixture_reflection", &config.fixture_reflection},
        {"receiver_radius_m", &config.settings.receiver_radius_m},
    };
}

template <class Scene>
auto count_fields(Scene &config) {
    return std::map<std::string, decltype(&config.obstacle_count)>{
        {"obstacle_count", &config.obstacle_count},
        {"varied_obstacles", &config.varied_obstacles},
        {"pool_fixture", &config.pool_fixture},
        {"auv_body", &config.auv_body},
        {"beam_taper", &config.settings.beam_taper},
        {"moving_obstacle_count", &config.moving_obstacle_count},
        {"obstacle_seed", &config.obstacle_seed},
        {"course_seed", &config.course_seed},
        {"horizontal_rays", &config.settings.horizontal_rays},
        {"vertical_rays", &config.settings.vertical_rays},
        {"max_outward_hits", &config.settings.max_outward_hits},
        {"range_samples", &config.settings.range_samples},
        {"volume_scatterers", &config.settings.volume_scatterers},
        {"volume_seed", &config.settings.volume_seed},
        {"receiver_seed", &config.settings.receiver_seed},
        {"receiver_sampling", &config.settings.receiver_sampling},
        {"receiver_pulse_shaping", &config.settings.receiver_pulse_shaping},
        {"receiver_span_db", &config.settings.receiver_span_db},
        {"edge_diffraction", &config.settings.edge_diffraction},
        {"return_reflections", &config.settings.return_reflections},
    };
}

} // namespace

Config read_config(std::istream &input) {
    Config config;
    const auto numbers = numeric_fields(config);
    const auto counts = count_fields(config);

    std::set<std::string> seen;
    std::string line;
    unsigned line_number = 0;
    while (std::getline(input, line)) {
        ++line_number;
        line = trim(line.substr(0, line.find('#')));
        if (line.empty()) {
            continue;
        }
        const auto separator = line.find('=');
        if (separator == std::string::npos || line.find('=', separator + 1) != std::string::npos) {
            throw std::invalid_argument("config line " + std::to_string(line_number) +
                                        ": expected key=value");
        }
        const std::string key = trim(line.substr(0, separator));
        const std::string value = trim(line.substr(separator + 1));
        try {
            if (!seen.insert(key).second) {
                throw std::invalid_argument("duplicate key");
            }
            if (key == "return_model") {
                if (value == "reciprocal") {
                    config.settings.return_model = ReturnModel::Reciprocal;
                } else if (value == "receiver_paths") {
                    config.settings.return_model = ReturnModel::ReceiverPaths;
                } else {
                    throw std::invalid_argument("expected reciprocal or receiver_paths");
                }
            } else if (key == "surface_model") {
                if (value == "legacy") {
                    config.settings.surface_model = SurfaceModel::Legacy;
                } else if (value == "roughness") {
                    config.settings.surface_model = SurfaceModel::Roughness;
                } else {
                    throw std::invalid_argument("expected legacy or roughness");
                }
            } else if (const auto field = numbers.find(key); field != numbers.end()) {
                *field->second = parse_number(value);
            } else if (const auto count_field = counts.find(key); count_field != counts.end()) {
                *count_field->second = parse_count(value);
            } else {
                throw std::invalid_argument("unknown key");
            }
        } catch (const std::exception &error) {
            throw std::invalid_argument("config line " + std::to_string(line_number) + " (" + key +
                                        "): " + error.what());
        }
    }
    if (input.bad()) {
        throw std::runtime_error("failed while reading configuration");
    }
    if (is_robosub(config.varied_obstacles)) {
        // Also upgrade saved setups from the initial, 30-piece practice scene.
        config.obstacle_count = static_cast<unsigned>(robosub_course(config.varied_obstacles).solids.size());
    }
    validate(config);
    return config;
}

Config read_config(const std::filesystem::path &path) {
    std::ifstream input(path);
    if (!input) {
        throw std::runtime_error("cannot read config file: " + path.string());
    }
    try {
        return read_config(input);
    } catch (const std::exception &error) {
        throw std::invalid_argument(path.string() + ": " + error.what());
    }
}

void write_config(std::ostream &output, const Config &config) {
    validate(config);
    output << std::setprecision(std::numeric_limits<double>::max_digits10);
    for (const auto &[key, value] : numeric_fields(config)) {
        output << key << '=' << *value << '\n';
    }
    for (const auto &[key, value] : count_fields(config)) {
        output << key << '=' << *value << '\n';
    }
    output << "surface_model=" << (config.settings.surface_model == SurfaceModel::Roughness ? "roughness" : "legacy")
           << "\nreturn_model=" << (config.settings.return_model == ReturnModel::ReceiverPaths ? "receiver_paths" : "reciprocal")
           << '\n';
    if (!output) {
        throw std::runtime_error("failed while writing configuration");
    }
}

void write_csv(const Config &config, unsigned angle_grad, bool full_scan,
               const std::filesystem::path &directory) {
    validate(config);
    if (angle_grad > 399) {
        throw std::invalid_argument("angle_grad must be in [0,399]");
    }
    const auto echo_path = directory / "echoes.csv";
    const auto path_path = directory / "paths.csv";
    const auto profile_path = directory / "profiles.csv";
    for (const auto &path : {echo_path, path_path, profile_path}) {
        if (std::filesystem::exists(path)) {
            throw std::runtime_error("output already exists: " + path.string() +
                                     "; choose a new --output directory");
        }
    }
    std::filesystem::create_directories(directory);
    auto echoes = output_file(echo_path);
    auto paths = output_file(path_path);
    auto profiles = output_file(profile_path);
    echoes << "ping_id,angle_grad,echo_id,ray_id,launch_azimuth_deg,launch_elevation_deg,"
              "outward_hits,interaction_count,is_multipath,total_path_m,travel_time_s,"
              "apparent_range_m,relative_intensity,in_receive_window,echo_kind,scatterer_id,"
              "return_kind,return_start_vertex,outbound_path_m,return_path_m,arrival_azimuth_deg,"
              "arrival_elevation_deg\n";
    paths << "ping_id,echo_id,vertex_id,x_m,y_m,z_m,surface_mask,surfaces,vertex_kind\n";
    profiles << "ping_id,angle_grad,bin_index,center_range_m,direct_intensity,"
                "multipath_intensity,total_intensity,volume_intensity,receiver_noise\n";

    const unsigned ping_count = full_scan ? 400U : 1U;
    for (unsigned ping_id = 0; ping_id < ping_count; ++ping_id) {
        const Ping ping = simulate_ping(config, full_scan ? ping_id : angle_grad);
        for (std::size_t echo_id = 0; echo_id < ping.echoes.size(); ++echo_id) {
            const auto &echo = ping.echoes[echo_id];
            echoes << ping_id << ',' << ping.angle_grad << ',' << echo_id << ',' << echo.ray_id
                   << ',' << echo.launch_azimuth_deg << ',' << echo.launch_elevation_deg << ','
                   << echo.outward_hits << ',' << echo.interaction_count << ','
                   << echo.is_multipath() << ',' << echo.total_path_m << ',' << echo.travel_time_s
                   << ',' << echo.apparent_range_m << ',' << echo.relative_intensity << ','
                   << echo.in_receive_window << ','
                   << (echo.kind == EchoKind::Volume ? "volume" : "surface") << ',';
            if (echo.kind == EchoKind::Volume) {
                echoes << echo.scatterer_id;
            }
            echoes << ',' << return_kind_name(echo.return_kind) << ',' << echo.return_start_vertex
                   << ',' << echo.outbound_path_m << ',' << echo.return_path_m << ','
                   << echo.arrival_azimuth_deg << ',' << echo.arrival_elevation_deg << '\n';
            for (std::size_t vertex_id = 0; vertex_id < echo.path.size(); ++vertex_id) {
                const auto &vertex = echo.path[vertex_id];
                const bool fixture = vertex.obstacle_id > config.obstacle_count;
                paths << ping_id << ',' << echo_id << ',' << vertex_id << ',' << vertex.position_m.x
                      << ',' << vertex.position_m.y << ',' << vertex.position_m.z << ','
                      << static_cast<unsigned>(vertex.surface_mask) << ','
                      << (vertex.layer_boundary ? "water-layer"
                          : is_hull(config, vertex.obstacle_id) ? "auv-hull"
                          : vertex.volume_scatter ? "particle"
                          : fixture ? "fixture-" + std::to_string(vertex.obstacle_id - config.obstacle_count) +
                                          ":" + surface_labels(vertex.surface_mask)
                          : vertex.obstacle_id ? std::string(config.varied_obstacles ? "object-" : "box-") +
                                                     std::to_string(vertex.obstacle_id) + ":" +
                                                     (vertex.surface_mask ? surface_labels(vertex.surface_mask)
                                                                          : "reflector")
                                               : surface_labels(vertex.surface_mask))
                      << ','
                      << (vertex.layer_boundary ? "interface"
                          : is_hull(config, vertex.obstacle_id) ? "vehicle"
                          : vertex.volume_scatter ? "volume"
                          : fixture            ? "fixture"
                          : vertex.obstacle_id  ? "obstacle"
                          : vertex.surface_mask ? "surface"
                                                : "sonar")
                      << '\n';
            }
        }
        for (std::size_t index = 0; index < ping.profile.size(); ++index) {
            const auto &bin = ping.profile[index];
            profiles << ping_id << ',' << ping.angle_grad << ',' << index << ','
                     << bin.center_range_m << ',' << bin.direct_intensity << ','
                     << bin.multipath_intensity << ','
                     << bin.combined_intensity() << ','
                     << bin.volume_intensity << ',' << bin.receiver_noise << '\n';
        }
    }
    echoes.close();
    paths.close();
    profiles.close();
}

} // namespace sonar
