#pragma once

#include "sonar/simulator.hpp"

#include <array>
#include <cstddef>
#include <optional>
#include <utility>
#include <vector>

namespace viewer {

struct WavefrontPoint {
    unsigned ray_id{};
    unsigned horizontal_index{};
    unsigned vertical_index{};
    unsigned segment_index{}; // Number of crossed planes; zero is the incident front.
    sonar::Vec3 position_m;
    sonar::Vec3 direction; // Instantaneous propagation direction; zero for mesh seam vertices.
    // Relative geometric transport energy, not pressure or received-profile intensity.
    // Seam vertices interpolate adjacent physical-ray energies for display continuity.
    double relative_energy{};
};

struct DiffuseSample {
    sonar::Vec3 position_m;
    double relative_energy{}; // One equal-solid-angle cell, before display gain.
};

inline constexpr unsigned diffuse_directions = 64;

struct ContactSplit {
    unsigned contact{};
    double specular{};
    double diffuse{};
};

struct WavefrontFrame {
    std::vector<WavefrontPoint> points;
    // Point-index pairs. Empty-pool chords split at every unfolded wall crossing,
    // so reflected patches meet at the wall. Pool-only folds also work with
    // objects present. Object reflections require matching surfaces and a
    // resolved gap. Links crossing solids are discarded.
    std::vector<std::pair<std::size_t, std::size_t>> links;
    std::vector<DiffuseSample> diffuse;
    std::optional<ContactSplit> centre_split;
};

struct WavefrontRay {
    unsigned ray_id{};
    sonar::Vec3 direction; // Unit launch direction in the pool frame.
    // Cached logarithms of coherent energy survival at xmin,xmax,ymin,ymax,floor,surface.
    std::array<double, 6> log_face_survival{};
    std::array<double, 3> coherent{};
    double launch_gain{1.0};
};

// Render-thread scratch owned by one immutable emission. Never reuse it for
// another heading or scene. Deeper paths still trace exactly without caching.
struct FrontTraceCache {
    std::array<std::vector<sonar::RayContact>, 4> contacts;
    struct DiffuseStops {
        unsigned ray_id, segment;
        std::array<double, diffuse_directions> distances;
    };
    std::vector<DiffuseStops> stops;
};

/**
 * Low-resolution GEOMETRIC wavefront in the Ping360 fan, not acoustic pressure,
 * an omnidirectional wave, interference, diffraction or a wave-equation solution.
 * Cache launch directions once per configuration/angle. Sampling folds straight
 * propagation through mirrored copies of an empty rectangular pool. Scenes with
 * boxes follow piecewise specular rays through the frozen geometry. Every ray persists
 * until the chosen diagnostic horizon (Rmax/c by default), including travel
 * before/after contacts retained by the echo model, up to a diagnostic contact guard.
 * Geometry ignores the echo hit budget. A relative transport-energy proxy combines
 * one-way absorption, inverse-square spreading and coherent material survival at each
 * crossed face. Zero energy does not erase geometry. Optional one-hop diffuse
 * samples are separate from specular mesh topology and receiver predictions.
 */
struct GeometricWavefront {
    unsigned horizontal_rays{};
    unsigned vertical_rays{};
    double sound_speed_m_s{};
    double max_range_m{};
    sonar::Vec3 origin_m;
    sonar::Vec3 dimensions_m;
    std::vector<WavefrontRay> rays;
    double absorption_per_m{};
    sonar::Pool pool;
    std::vector<sonar::ObstacleBox> boxes; // Frozen at launch for this diagnostic.
    sonar::Settings settings;


    /// One-way propagation window Rmax/c seconds, independent of any selected echo.
    /// horizon_s=0 retains Rmax/c. An explicit 0.001..0.1 s horizon changes only this
    /// geometric diagnostic's lifetime, never the numerical receiver range cutoff.
    double duration_s(double horizon_s = 0) const;
    /// Traveled distance = c*time_s. Returns empty after the propagation window.
    /// The first rays.size() points are ray samples; subsequent points split wall seams
    /// and carry UINT_MAX for ray/grid indices. Negative/non-finite time throws
    /// std::invalid_argument. A fixed seam-work guard throws std::runtime_error if exceeded.
    WavefrontFrame sample_at_time(double time_s, double horizon_s = 0) const;
    /// Same result as sample_at_time, retaining output vector capacities between calls.
    void sample_into(double time_s, WavefrontFrame &frame, double horizon_s = 0,
                     bool include_diffuse = false, FrontTraceCache *cache = nullptr,
                     bool sparse_diffuse = false) const;
};

/// Uses an independent 32 x 192 fan by default, with at most 262144 rays.
/// The pose and midpoint beam sampling match the core; no echo simulation is needed.
/// Throws std::invalid_argument for invalid configuration, angle or resolution.
GeometricWavefront make_wavefront(const sonar::Config &config, unsigned angle_grad,
                                  unsigned horizontal_rays = 32, unsigned vertical_rays = 192);

} // namespace viewer
