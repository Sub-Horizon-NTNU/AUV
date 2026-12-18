// Keep Windows headers separate from raylib's conflicting API names.
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <psapi.h>

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>

namespace viewer {

static std::uint64_t reserved_bytes() {
    std::uintptr_t address = 0;
    std::uint64_t reserved = 0;
    MEMORY_BASIC_INFORMATION region{};
    while (VirtualQuery(reinterpret_cast<const void *>(address), &region, sizeof(region))) {
        if (region.State == MEM_RESERVE) reserved += region.RegionSize;
        const auto next = reinterpret_cast<std::uintptr_t>(region.BaseAddress) + region.RegionSize;
        if (next <= address) break;
        address = next;
    }
    return reserved;
}

bool memory_pressure(bool wavefront, bool scanning, bool route, std::size_t fronts) {
    using Clock = std::chrono::steady_clock;
    static const auto start = Clock::now();
    static auto next = start;
    const auto now = Clock::now();
    if (now < next) return false;
    next = now + std::chrono::seconds(1);

    PROCESS_MEMORY_COUNTERS_EX usage{};
    if (!GetProcessMemoryInfo(GetCurrentProcess(),
            reinterpret_cast<PROCESS_MEMORY_COUNTERS *>(&usage), sizeof(usage))) return false;

    // Private commit includes paged-out allocations. Virtual address reservations
    // alone can be very large even in a healthy graphics process.
    constexpr std::uint64_t mib = 1024 * 1024;
    constexpr auto limit = 4096 * mib;
    const bool high = usage.PrivateUsage >= limit;
    static auto report = start;
    if (now >= report || high) {
        report = now + std::chrono::minutes(1);
        // Retain evidence across restarts without growing an unbounded log.
        constexpr auto path = "output/viewer-memory.csv";
        std::error_code ec;
        std::filesystem::create_directories("output", ec);
        if (!ec) {
            const auto bytes = std::filesystem::file_size(path, ec);
            const bool reset = !ec && bytes >= 256 * 1024;
            std::ofstream log(path, reset ? std::ios::trunc : std::ios::app);
            if (reset || ec || !bytes)
                log << "pid,seconds,private_bytes,resident_bytes,reserved_bytes,io_write_bytes,"
                       "wavefront,scan360,route,fronts,paused\n";
            IO_COUNTERS io{};
            GetProcessIoCounters(GetCurrentProcess(), &io);
            log << GetCurrentProcessId() << ','
                << std::chrono::duration_cast<std::chrono::seconds>(now - start).count() << ','
                << usage.PrivateUsage << ',' << usage.WorkingSetSize << ','
                << reserved_bytes() << ',' << io.WriteTransferCount << ',' << wavefront << ','
                << scanning << ',' << route << ',' << fronts << ',' << high << '\n';
        }
    }
    if (high) std::cerr << "Viewer paused at " << usage.PrivateUsage / mib << " MiB private memory.\n";
    return high;
}

} // namespace viewer
