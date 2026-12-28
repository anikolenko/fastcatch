#pragma once

// Everything that differs between Linux and Windows.

#include <cstdint>
#include <ctime>
#include <filesystem>
#include <system_error>

namespace platform {

uint64_t available_ram_bytes();

std::tm local_time(std::time_t t);
std::tm utc_time(std::time_t t);
long utc_offset_seconds(std::time_t t);  // local time minus UTC

bool has_fpack_tool();
// Compresses a FITS file to <file>.fz and deletes the source. 0 on success.
int run_fpack(const std::filesystem::path& fits);

// Windows: true if the vendor DLL can be loaded (the SDK functions are
// delay-loaded and must not be called otherwise). Linux: always true.
bool camera_library_available(const char* dll_name);

// Renames "from" to "to", replacing "to" if it exists.
void replace_file(const std::filesystem::path& from, const std::filesystem::path& to,
                  std::error_code& ec);

}  // namespace platform
