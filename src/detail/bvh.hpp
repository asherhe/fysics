#pragma once

#include "fysics/types.hpp"

namespace fysics::detail {

bool aabb_overlap(const AABB&, const AABB&);
AABB aabb_union(const AABB&, const AABB&);

} // namespace fysics::detail