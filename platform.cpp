#include "platform.h"

#include <cstdlib>
#include <string>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <fstream>
#endif

namespace platform {

uint64_t available_ram_bytes() {
    constexpr uint64_t FALLBACK = 1024ULL * 1024ULL * 1024ULL;
#ifdef _WIN32
    MEMORYSTATUSEX st{};
    st.dwLength = sizeof(st);
    return GlobalMemoryStatusEx(&st) ? (uint64_t)st.ullAvailPhys : FALLBACK;
#else
    std::ifstream in("/proc/meminfo");
    std::string key;
    uint64_t kb = 0;
    while (in >> key >> kb) {
        if (key == "MemAvailable:") return kb * 1024ULL;
        in.ignore(1024, '\n');
    }
    return FALLBACK;
#endif
}

std::tm local_time(std::time_t t) {
    std::tm tm{};
#ifdef _WIN32
    localtime_s(&tm, &t);
#else
    localtime_r(&t, &tm);
#endif
    return tm;
}

std::tm utc_time(std::time_t t) {
    std::tm tm{};
#ifdef _WIN32
    gmtime_s(&tm, &t);
#else
    gmtime_r(&t, &tm);
#endif
    return tm;
}

long utc_offset_seconds(std::time_t t) {
    std::tm tm = local_time(t);
#ifdef _WIN32
    return (long)(_mkgmtime(&tm) - t);
#else
    return tm.tm_gmtoff;
#endif
}

bool camera_library_available(const char* dll_name) {
#ifdef _WIN32
    return LoadLibraryA(dll_name) != nullptr;  // stays loaded
#else
    (void)dll_name;
    return true;
#endif
}

bool has_fpack_tool() {
#ifdef _WIN32
    return std::system("where fpack >nul 2>&1") == 0;
#else
    if (std::system("command -v fpack >/dev/null 2>&1") == 0) return true;
    return std::system("fpack -V >/dev/null 2>&1") == 0;
#endif
}

int run_fpack(const std::filesystem::path& fits) {
#ifdef _WIN32
    const std::wstring cmd = L"fpack -D \"" + fits.wstring() + L"\" >nul 2>&1";
    return _wsystem(cmd.c_str());
#else
    const std::string cmd = "fpack -D \"" + fits.string() + "\" >/dev/null 2>&1";
    return std::system(cmd.c_str());
#endif
}

void replace_file(const std::filesystem::path& from, const std::filesystem::path& to,
                  std::error_code& ec) {
#ifdef _WIN32
    ec.clear();
    if (!MoveFileExW(from.c_str(), to.c_str(), MOVEFILE_REPLACE_EXISTING)) {
        ec.assign((int)GetLastError(), std::system_category());
    }
#else
    std::filesystem::rename(from, to, ec);
#endif
}

}  // namespace platform
