#pragma once

#include "camera_backend.h"

std::unique_ptr<ICameraBackend> create_ids_backend();
