#pragma once

#include <array>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace sonar {

struct Vec3 {
    double x{};
    double y{};
    double z{};
};

Vec3 operator+(Vec3 a, Vec3 b);
Vec3 operator-(Vec3 a, Vec3 b);
Vec3 operator*(Vec3 a, double scale);
double dot(Vec3 a, Vec3 b);
double length(Vec3 a);
/// Specular reflection. The caller supplies a unit surface normal.
Vec3 reflect(Vec3 direction, Vec3 unit_normal);

enum class Surface : unsigned { XMin, XMax, YMin, YMax, Floor, WaterSurface };
const char *surface_name(Surface surface);

struct Pool {
    double length_m{10.0};
    double width_m{5.0};
    double depth_m{3.0};
    // Energy reflection coefficients. Defaults are illustrative, not material measurements.
    double wall_reflection{0.8};
    double floor_reflection{0.7};
    double surface_reflection{0.95};
};

inline constexpr double obstacle_reflection = 0.65;
inline constexpr unsigned max_obstacles = 30;
inline constexpr unsigned robosub_2026_layout = 4;
inline constexpr unsigned robosub_2026_finals = 5;

inline bool is_robosub(unsigned layout) {
    return layout == robosub_2026_layout || layout == robosub_2026_finals;
}

enum class ObstacleShape { Box, Sphere, Cylinder, Plate, Prism };

struct ObstacleBox {
    Vec3 min_m;
    Vec3 max_m;
    double reflection{obstacle_reflection};
    ObstacleShape shape{ObstacleShape::Box}; // Unrotated bounds; cylinders use the z axis.
    double yaw_cos{1};
    double yaw_sin{};
    double roughness_m{-1}; // Negative uses the scene's existing surface model.
    // Convex counterclockwise footprint in world XY. Vertices lie on the lower cap.
    std::vector<Vec3> rim{};
};
Vec3 rotate_obstacle_offset(const ObstacleBox &obstacle, Vec3 offset);

struct RayContact;
// Repeated queries borrow an immutable scene and skip groups of distant solids.
// Keep input order so tied contacts and recorded obstacle IDs stay deterministic.
class ObstacleQuery {
  public:
    explicit ObstacleQuery(const std::vector<ObstacleBox> &scene, bool index = true);
    ObstacleQuery(std::vector<ObstacleBox> &&, bool = true) = delete;
    const ObstacleBox &operator[](std::size_t i) const { return scene_[i]; }
    std::size_t size() const { return scene_.size(); }
    bool empty() const { return scene_.empty(); }
  private:
    friend RayContact next_contact(Vec3, Vec3, const Pool &, const ObstacleQuery &);
    friend bool obstacle_blocks_segment(const ObstacleQuery &, Vec3, Vec3);
    template<class Visitor> bool visit(Vec3 start, Vec3 end, Visitor visit_candidate) const;
    const std::vector<ObstacleBox> &scene_;
    struct Bounds { Vec3 lo, hi; };
    std::vector<Bounds> groups_;
};

// Shared by echo tracing and the diagnostic wavefront. Direction is a unit vector.
RayContact next_contact(Vec3 origin, Vec3 direction, const Pool &pool, const ObstacleQuery &boxes);
bool obstacle_blocks_segment(const ObstacleQuery &boxes, Vec3 start, Vec3 end);

struct RayContact {
    Vec3 position_m;
    double distance_m{};
    std::uint8_t mask{};
    Surface primary{};
    unsigned obstacle_id{};
    double obstacle_reflection{};
    Vec3 curved_normal{}; // Unit outward normal when no pool-axis face is recorded.
    double obstacle_roughness_m{-1};
    unsigned facet{}; // Identifies a prism face for front connectivity.
};
RayContact next_contact(Vec3 origin, Vec3 direction, const Pool &pool,
                        const std::vector<ObstacleBox> &boxes);
bool obstacle_blocks_segment(const std::vector<ObstacleBox> &boxes, Vec3 start, Vec3 end);
// Conservative candidates for any segment inside the axis-aligned bounds.
std::vector<ObstacleBox> obstacles_in_bounds(const std::vector<ObstacleBox> &boxes, Vec3 lo, Vec3 hi);

struct Pose {
    // Right-handed pool frame: x/y horizontal, z up; floor z=0, surface z=depth_m.
    Vec3 position_m{5.0, 2.5, 1.5};
    // Local-to-pool rotation Rz(yaw) Ry(pitch) Rx(roll), right-hand-positive angles.
    double roll_deg{};
    double pitch_deg{};
    double yaw_deg{};
};

enum class SurfaceModel { Legacy, Roughness };
enum class EchoKind { Surface, Volume };
enum class ReturnModel { Reciprocal, ReceiverPaths };
enum class ReturnKind { Reciprocal, SpecularReceiver, DiffuseReceiver, Volume, Diffracted, Refracted };
const char *return_kind_name(ReturnKind kind);

struct Settings {
    double sound_speed_m_s{1480.0};
    double max_range_m{20.0};
    double transmit_duration_us{20.0};
    // Energy loss exp(-absorption_per_m * total_path_m), excluding boundary losses.
    double absorption_per_m{0.01};
    // Legacy: R*B supplies backscatter and R*(1-B) continues specularly.
    // Roughness: B controls only the diffuse return share; coherent return is angle dependent.
    double backscatter_fraction{0.1};
    unsigned horizontal_rays{3};
    unsigned vertical_rays{11};
    // Reciprocal: outbound contact budget. ReceiverPaths: total outbound+return contacts.
    unsigned max_outward_hits{4};
    unsigned range_samples{600};
    SurfaceModel surface_model{SurfaceModel::Legacy};
    double frequency_hz{750000.0};
    double surface_roughness_m{0.0002};
    // Sparse single-scattering proxies, not homogeneous water reflectors.
    unsigned volume_scatterers{};
    unsigned volume_seed{42};
    double volume_strength{0.001};
    // Uniform volume backscatter coefficient (1/m), scaled to the relative energy model.
    double water_backscatter_per_m{};
    // Horizontal advection in pool axes at a fixed scan snapshot time.
    double water_current_x_m_s{};
    double water_current_y_m_s{};
    double water_time_s{};
    double speckle_strength{}; // Blend between unit gain and correlated intensity fluctuations.
    double receiver_noise_mean{}; // Additive mean in relative energy per bin.
    unsigned receiver_seed{42};
    unsigned receiver_sampling{}; // 1: post-envelope noise and stochastic water return.
    unsigned receiver_pulse_shaping{}; // 0: ideal bins, 1: experimental causal envelope response.
    ReturnModel return_model{ReturnModel::Reciprocal};
    // Effective geometric capture aperture, NOT a measured Ping360 transducer radius.
    double receiver_radius_m{0.05};
    // Diffuse next-event return paths may use zero or one extra specular wall.
    unsigned return_reflections{1};
    unsigned beam_taper{}; // 0: uniform fan, 1: cosine-squared power pattern.
    double receiver_floor{2e-14}; // Fixed intensity threshold in simulation units.
    unsigned receiver_span_db{}; // Zero bypasses the experimental 8-bit log receiver.
    unsigned edge_diffraction{}; // Single-edge detour on blocked diffuse return legs.
    double layer_speed_delta_m_s{}; // Speed offset in a local water layer at an object.
};

struct SurfaceResponse {
    double coherent_share{};
    double specular_return{};
    double diffuse_return{};
    double continuation{};
};

/// Heuristic reflected-energy shares before multiplying by the material energy coefficient R.
/// Reciprocal mode uses a Gaussian coherent factor and fixed 1 degree acceptance lobe.
/// ReceiverPaths uses coherent_share only; its receiver is tested geometrically instead.
/// Return + continuation <= 1; unreceived diffuse energy is discarded, not branched.
SurfaceResponse surface_response(const Settings &settings, double incidence_cosine);
SurfaceResponse contact_surface_response(const Settings &settings, const RayContact &hit,
                                         double incidence_cosine);
/// Receiver-path diffuse fraction including material reflection and incidence,
/// before outgoing angular weighting, spreading and receiver aperture.
double diffuse_fraction(const Settings &settings, const Pool &pool, const RayContact &hit,
                        double incidence_cosine);

struct Config {
    Pool pool;
    Pose pose;
    Settings settings;
    unsigned obstacle_count{};
    unsigned moving_obstacle_count{}; // First N boxes follow seeded paths.
    unsigned obstacle_seed{42};
    unsigned course_seed{}; // 0 preserves the handbook placement.
    double obstacle_time_s{};
    unsigned varied_obstacles{}; // 0–3: generic layouts, 4–5: RoboSub practice and finals.
    unsigned pool_fixture{}; // 0: none, 1: steps, 2: wall bench.
    double fixture_reflection{0.75};
    unsigned auv_body{}; // 0 off, 1 compact, 2 twin hull, 3 tapered.
    double mount_height_m{0.09}; // Acoustic centre above deck.
};

inline bool is_hull(const Config &config, unsigned id) {
    const unsigned fixtures = config.pool_fixture == 1 ? 3U : config.pool_fixture == 2 ? 1U : 0U;
    return config.auv_body && id > config.obstacle_count + fixtures;
}

inline constexpr double horizontal_beam_width_deg = 2.0;
inline constexpr double vertical_beam_width_deg = 25.0;
inline constexpr double minimum_range_m = 0.75;

/// Throws std::invalid_argument for non-finite values or unsupported bounds.
void validate(const Config &config);

std::vector<ObstacleBox> obstacle_boxes(const Config &config);
// Test obstacles first, then pool fixtures and finally the attached hull.
std::vector<ObstacleBox> scene_boxes(const Config &config);
double obstacle_footprint_gap_m(const ObstacleBox &obstacle, double x, double y);
double beam_extent_scale(const Settings &settings);
double beam_gain(const Settings &settings, double azimuth_offset_deg, double elevation_deg);

struct PathVertex {
    Vec3 position_m;
    // Bit i marks Surface i. Curved/rotated faces use the obstacle ID instead.
    std::uint8_t surface_mask{};
    bool volume_scatter{};  // With mask zero, distinguishes a particle from the sonar endpoints.
    unsigned obstacle_id{}; // 0 for pool faces, otherwise one-based box index.
    double obstacle_reflection{-1}; // Contact material; older diagnostic paths may omit it.
    bool layer_boundary{};
};

struct Echo {
    unsigned ray_id{};
    unsigned outward_hits{};
    // Surface contact locations on the full path; reciprocal mode uses 2*outward_hits-1.
    unsigned interaction_count{};
    double launch_azimuth_deg{};
    double launch_elevation_deg{};
    double total_path_m{};
    double travel_time_s{};
    double apparent_range_m{};
    double relative_intensity{};
    bool in_receive_window{};
    // Complete route from TX to RX. ReceiverPaths routes are not constructed by reversal;
    // Sampled specular multipath ends at closest approach inside the effective
    // aperture. Direct specular, diffuse and volume returns end at the center.
    std::vector<PathVertex> path;
    EchoKind kind{EchoKind::Surface};
    unsigned scatterer_id{}; // Meaningful only for Volume echoes; ray_id is then UINT_MAX.
    ReturnKind return_kind{ReturnKind::Reciprocal};
    // Index of the terminal diffuse event or final specular reflection before reception.
    std::size_t return_start_vertex{};
    double outbound_path_m{};
    double return_path_m{};
    // Receiver-to-last-leg direction in the local sonar frame, degrees.
    double arrival_azimuth_deg{};
    double arrival_elevation_deg{};
    double layer_speed_ratio{1}; // Inside / outside, for playback of refracted segments.

    bool is_multipath() const;
};

struct RangeBin {
    double center_range_m{};
    // Integrated relative energy in this bin; values are not hardware uint8 strengths.
    double direct_intensity{};
    double multipath_intensity{};
    double volume_intensity{};
    double receiver_noise{};
    // Diagnostic subset of the mixed signal. Never add it to combined_intensity().
    double hull_intensity{};

    double combined_intensity() const {
        return direct_intensity + multipath_intensity + volume_intensity + receiver_noise;
    }
};

struct Ping {
    unsigned angle_grad{};
    std::vector<Echo> echoes;
    std::vector<RangeBin> profile;
};

/**
 * Deterministic geometric approximation for a stationary monostatic sonar.
 * Reciprocal (default) mode constructs a reversed backscatter route at every hit.
 * ReceiverPaths mode evaluates single-wall specular returns analytically and
 * samples higher-order specular returns using an effective receiver aperture.
 * It also evaluates diffuse next-event connections directly or via one image-source
 * wall. Both transmit and receive beam fans apply. The first eligible sampled
 * specular return per launched ray is retained. Total route is limited to 2*max_range_m.
 * Optional volume echoes remain straight single-particle roundtrips. Surface shares,
 * aperture and scattering strengths are uncalibrated geometric energy approximations.
 * Interference, diffraction, side lobes and a frequency-dependent wave field are absent.
 * All interfaces use SI units except explicitly named angles.
 * Throws std::invalid_argument for invalid config or angle_grad outside [0,399].
 */
// Short sector probes can reduce signal energy before receiver clipping.
Ping simulate_ping(const Config &config, unsigned angle_grad, double signal_ratio = 1.0,
                   std::uint64_t acquisition = 0);

/// Deterministic sparse point cloud inside the pool. MT19937 output is mapped explicitly
/// to open-unit coordinates so the same seed produces the same positions across libraries.
std::vector<Vec3> volume_points(const Config &config);

} // namespace sonar
