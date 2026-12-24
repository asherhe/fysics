#pragma once

#include "fysics/types.hpp"

namespace fysics {

bool aabb_overlap(const AABB& a, const AABB& b) {
  if (a.max.x < b.min.x || b.max.x < a.min.x || 
      a.max.y < b.min.y || b.max.y < a.min.y) {
    return false;
  }
  return true;
}

} // namespace fysics

namespace fysics::detail {



} // namespace fysics