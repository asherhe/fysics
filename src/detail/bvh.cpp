#include "fysics/types.hpp"

namespace fysics::detail {

bool aabb_overlap(const AABB& a, const AABB& b) {
  if (a.max.x < b.min.x || b.max.x < a.min.x || 
      a.max.y < b.min.y || b.max.y < a.min.y) {
    return false;
  }
  return true;
}

AABB aabb_union(const AABB& a, const AABB& b) {
  Vec2 min = Vec2(std::min(a.min.x, b.min.x), std::min(a.min.y, b.min.y));
  Vec2 max = Vec2(std::max(a.max.x, b.max.x), std::max(a.max.y, b.max.y));
  return AABB{min, max};
}

} // namespace fysics::detail