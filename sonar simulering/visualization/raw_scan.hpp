#pragma once

#include "inference.hpp"

#include <array>
#include <bitset>
#include <filesystem>
#include <istream>
#include <string>

namespace viewer {

// A polar display buffer, independent of localization, stacking and scene redraws.
struct RawScan {
    std::vector<unsigned char> bytes;
    std::bitset<400> present;
    unsigned bins{}, revision{};
    double range_m{};
    bool snapshot{};
    void clear(unsigned samples, double range);
    void receive(unsigned heading, const std::vector<sonar::RangeBin> &profile,
                 const sonar::Settings &settings);
};

struct PoolRecording {
    unsigned rows{201}, samples{1200};
    double range_m{7};
    bool msis{};
    std::vector<unsigned char> data;
    std::vector<unsigned> headings;
    RawScan frame;
    unsigned next{};
    double elapsed{};
    bool playing{};
    std::string name;
    void load(std::istream &input, std::string filename);
    void read_msis(std::istream &input);
    void read_csv(std::istream &input);
    void replay();
    void advance(double seconds);
    void append(unsigned count);
};

// No simulator geometry, body pose, path labels or tracking prior.
enum class RecordingFit { Direct, Plateau };
PoolEstimate analyze_recording(const RawScan &frame, RecordingFit method, bool sparse = false);
void suppress_spikes(std::vector<unsigned char> &codes, unsigned bins, unsigned strength);

} // namespace viewer
