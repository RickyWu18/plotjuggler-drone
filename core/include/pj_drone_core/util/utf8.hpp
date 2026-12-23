// SPDX-License-Identifier: MIT

#pragma once

#include <string>
#include <string_view>

namespace pj_drone::util {

/// `raw` as valid UTF-8 that can be shown and stored: invalid bytes, control characters and a '%' that reads like an
/// escape become %XX. Distinct inputs give distinct results.
std::string escapeToUtf8(std::string_view raw);

}  // namespace pj_drone::util
