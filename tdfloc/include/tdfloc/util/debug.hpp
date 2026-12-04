#pragma once

#include <spdlog/spdlog.h>

namespace tdfloc {

void print_system_info(std::shared_ptr<spdlog::logger> logger);

}