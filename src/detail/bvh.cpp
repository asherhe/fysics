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
  return AABB{ min, max };
}

// recursively builds nodes in BVH given bodies interval [l, r)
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

// queries nodes in two different subtrees for AABB overlaps
static void query_cross(
  const std::vector<Node>& nodes, 
  TreeIndex i, TreeIndex j, 
  std::vector<std::pair<Id, Id>>& ids
) {
  if (!aabb_overlap(nodes[i].box, nodes[j].box)) return;

  if (nodes[i].is_leaf() && nodes[j].is_leaf()) {
    ids.push_back({ nodes[i].id, nodes[j].id });
    return;
  }
  if (nodes[i].is_leaf()) {
    query_cross(nodes, i, nodes[j].left, ids);
    query_cross(nodes, i, nodes[j].right, ids);
  } else {
    query_cross(nodes, nodes[i].left, j, ids);
    query_cross(nodes, nodes[i].right, j, ids);
  }
}

// searches a single subtree for AABB overlaps in order to reach all nodes
// calls query_cross for actual overlaps
static void query_self(
  const std::vector<Node>& nodes, 
  TreeIndex i,  
  std::vector<std::pair<Id, Id>>& ids
) {
  if (nodes[i].is_leaf()) return;
  query_cross(nodes, nodes[i].left, nodes[i].right, ids);
  query_self(nodes, nodes[i].left, ids);
  query_self(nodes, nodes[i].right, ids);
}

void Bvh::query_pairs(std::vector<std::pair<Id, Id>>& ids) const {
  if (root == NULL_NODE || nodes[root].is_leaf()) return;
  query_self(nodes, root, ids);
}

} // namespace fysics::detail