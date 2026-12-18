#include "raw_scan.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace viewer {

void RawScan::clear(unsigned samples, double range) {
    bins = samples;
    range_m = range;
    bytes.assign(400 * bins, 0);
    present.reset();
    snapshot = false;
    ++revision;
}

void RawScan::receive(unsigned heading, const std::vector<sonar::RangeBin> &profile,
                      const sonar::Settings &settings) {
    if (profile.empty()) return;
    if (heading >= 400 || profile.size() != settings.range_samples)
        throw std::invalid_argument("Invalid raw sonar row");
    if (bins != settings.range_samples || range_m != settings.max_range_m)
        clear(settings.range_samples, settings.max_range_m);
    auto *out = bytes.data() + heading * bins;
    // In ideal-energy mode this is a fixed display scale only. Never derive
    // it from another heading or feed the conversion back into inference.
    const double span = settings.receiver_span_db ? settings.receiver_span_db : 100;
    for (unsigned i = 0; i < bins; ++i) {
        const double value = profile[i].combined_intensity();
        const double ratio = value / settings.receiver_floor;
        out[i] = ratio < 1.-1e-10 ? 0 : static_cast<unsigned char>(
            1 + std::lround(std::clamp(2540 * std::log10(ratio) / span,0.,254.)));
    }
    present.set(heading);
    ++revision;
}

void PoolRecording::read_msis(std::istream &input) {
    msis = true;
    std::string line;
    const auto read = [&](const std::string &prefix) {
        if (!std::getline(input,line) || line.rfind(prefix,0)!=0)
            throw std::invalid_argument("Expected Confined-MSIS A-G field " + prefix);
        return line.substr(prefix.size());
    };
    while (std::getline(input,line)) {
        if (line.find_first_not_of(" \t\r")==std::string::npos) continue;
        if (line.rfind("PingData",0)!=0 || headings.size()>=10000)
            throw std::invalid_argument("Invalid or oversized MSIS recording");
        const auto interval = std::stod(read("Angle interval: "));
        const auto angle = std::stod(read("Angle: "));
        const auto low = std::stod(read("Min Range(dm): "));
        const auto high = std::stod(read("Max Range(dm): "));
        const int n = std::stoi(read("Data Count: "));
        if (interval!=3.6 || !(angle>=0 && angle<360) || low!=0 || high!=100 || n!=237 ||
            std::abs(angle-0.9*std::round(angle/0.9))>0.001)
            throw std::invalid_argument("Expected A-G data with 3.6 degree steps and 237 bins at 10 m");
        samples = 237;
        range_m = 10;
        headings.push_back(static_cast<unsigned>(std::lround(angle/0.9))%400);
        std::istringstream values(read("Beam Data: "));
        for (unsigned i=0; i<samples; ++i) {
            unsigned value{};
            if (!(values>>value) || value>255) throw std::invalid_argument("Invalid MSIS intensity");
            data.push_back(static_cast<unsigned char>(value));
        }
        if (!(values>>std::ws).eof()) throw std::invalid_argument("Extra MSIS samples");
    }
    rows = static_cast<unsigned>(headings.size());
    if (!rows || input.bad()) throw std::invalid_argument("Missing MSIS pings");
}

void PoolRecording::load(std::istream &input, std::string filename) {
    PoolRecording candidate;
    candidate.name = std::move(filename);
    if (input.peek()=='P') {
        candidate.read_msis(input);
    } else {
        candidate.read_csv(input);
    }
    candidate.frame.revision = frame.revision;
    candidate.frame.clear(candidate.samples,candidate.range_m);
    candidate.append(candidate.rows);
    *this = std::move(candidate);
}

void PoolRecording::read_csv(std::istream &input) {
    std::string line;
    std::bitset<400> seen;
    unsigned row = 0;
    const auto invalid = [] { throw std::invalid_argument("Expected Ping360 pool CSV: 100..300 grad, 1200 bytes per row"); };
    while (std::getline(input,line)) {
        if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
        if (!row && line.find("Angle (gradian);Intensity (0-255)") != std::string::npos) continue;
        if (row == rows) invalid();
        std::string_view rest(line);
        for (unsigned col = 0; col <= samples; ++col) {
            const auto split = rest.find(';');
            if ((col == samples) != (split == rest.npos)) invalid();
            auto field = rest.substr(0,split);
            const auto first = field.find_first_not_of(" \t\r");
            if (first == field.npos) invalid();
            field = field.substr(first, field.find_last_not_of(" \t\r")-first+1);
            unsigned n{};
            const auto result = std::from_chars(field.data(),field.data()+field.size(),n);
            if (result.ec != std::errc{} || result.ptr != field.data()+field.size()) invalid();
            if (!col) {
                if (n < 100 || n > 300 || seen.test(n)) invalid();
                seen.set(n);
                // Convention for this dataset: 200 forward, 100 left.
                headings.push_back((600-n)%400);
            } else {
                if (n > 255) invalid();
                data.push_back(static_cast<unsigned char>(n));
            }
            if (split != rest.npos) rest.remove_prefix(split+1);
        }
        ++row;
    }
    if (input.bad() || row != rows) invalid();
}

void PoolRecording::append(unsigned count) {
    const auto end = next + std::min(count,rows-next);
    for (; next < end; ++next) {
        const auto h = headings[next];
        std::copy_n(data.data()+next*samples,samples,frame.bytes.data()+h*samples);
        frame.present.set(h);
        ++frame.revision;
    }
    if (next == rows) playing = false;
}

void PoolRecording::replay() {
    if (data.empty()) return;
    frame.clear(samples,range_m);
    next = 0;
    elapsed = 0;
    playing = true;
}

void PoolRecording::advance(double seconds) {
    if (!playing) return;
    // These exports have no timestamps. Playback uses file order at 40 rows/s.
    elapsed = std::min(double(rows),elapsed+40*seconds);
    const auto count = static_cast<unsigned>(elapsed);
    elapsed -= count;
    append(count);
}

PoolEstimate analyze_recording(const RawScan &frame, RecordingFit method, bool sparse) {
    InferenceOptions options;
    options.object_evidence = ObjectEvidence::All;
    if (sparse) {
        options.minimum_support_angles = 8;
        options.maximum_gap_angles = 3;
    }
    ScanProfiles profiles;
    for (unsigned h=0; h<400; ++h) {
        if (!frame.present[h]) continue;
        auto &row = profiles[h];
        row.resize(frame.bins);
        for (unsigned i=0; i<frame.bins; ++i) {
            row[i].center_range_m = (i+0.5)*frame.range_m/frame.bins;
            // This slot only carries a scalar into combined_intensity().
            // No path class can be inferred from a recorded byte.
            row[i].direct_intensity = frame.bytes[h*frame.bins+i]/255.;
        }
    }
    if (method == RecordingFit::Direct) return infer_pool(profiles,options);
    // A broad clipped echo disappears in the narrow-peak extractor.
    // Encode its leading edge for wall voting, retaining raw data for contours.
    auto fronts = profiles;
    const auto run = static_cast<unsigned>(std::ceil(0.09*frame.bins/frame.range_m));
    const auto gap = static_cast<unsigned>(std::ceil(0.055*frame.bins/frame.range_m));
    for (auto &row : fronts) {
        unsigned hold = 0;
        for (unsigned i=0; i<row.size(); ++i) {
            bool strong = i+run<=row.size() && row[i].direct_intensity>=0.92;
            for (unsigned k=1; strong && k<run; ++k) strong = row[i+k].direct_intensity>0.80;
            row[i].direct_intensity = strong && !hold ? 1. : 0.;
            if (strong) hold = gap;
            else if (hold) --hold;
        }
    }
    options.object_evidence = ObjectEvidence::None;
    auto fit = infer_pool(fronts,options);
    options.object_evidence = ObjectEvidence::All;
    fit.objects = infer_sector_objects(profiles,fit,options);
    return fit;
}

void suppress_spikes(std::vector<unsigned char> &codes, unsigned bins, unsigned strength) {
    if (!strength || bins<3) return;
    const unsigned radius = strength==1 ? 1U : 2U;
    // One-sided median limiter. A pixel can only dim. Never borrow an
    // unscanned angle, bridge a zero or compensate motion.
    std::vector<unsigned char> row(bins);
    for (std::size_t base=0; base+bins<=codes.size(); base+=bins) {
        std::copy_n(codes.data()+base,bins,row.data());
        for (unsigned i=radius; i+radius<bins; ++i) {
            if (!row[i]) continue;
            std::array<unsigned char,5> window{};
            std::copy_n(row.data()+i-radius,2*radius+1,window.data());
            std::sort(window.begin(),window.begin()+2*radius+1);
            codes[base+i]=std::min(row[i],window[radius]);
        }
    }
}

} // namespace viewer
