#include "bvh.hpp"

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

static TreeIndex build_node(
  std::vector<Node>& nodes, 
  const std::vector<std::pair<Id, AABB>>& bodies, 
  std::size_t l, std::size_t r
) {
  TreeIndex i = static_cast<TreeIndex>(nodes.size());
  nodes.push_back({});
  if (r - l == 1) {
    nodes[i].box = bodies[l].second;
    nodes[i].id  = bodies[l].first;
    return i;
  }
  std::size_t mid = l + (r - l) / 2;
  TreeIndex lid = build_node(nodes, bodies, l, mid);
  TreeIndex rid = build_node(nodes, bodies, mid, r);

  nodes[i].box   = aabb_union(nodes[lid].box, nodes[rid].box);
  nodes[i].left  = lid;
  nodes[i].right = rid;
  return i;
}

void Bvh::build(const std::vector<std::pair<Id, AABB>>& bodies) {
  nodes.clear();
  root = NULL_NODE;
  if (bodies.empty()) return;
  nodes.reserve(2*bodies.size());
  root = build_node(nodes, bodies, 0, bodies.size());
}

void Bvh::query_pairs(std::vector<std::pair<Id, Id>>& ids) const {
  
}

} // namespace fysics::detail