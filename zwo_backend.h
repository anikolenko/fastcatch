#pragma once

#include "camera_backend.h"
#include <memory>

std::unique_ptr<ICameraBackend> create_zwo_backend();