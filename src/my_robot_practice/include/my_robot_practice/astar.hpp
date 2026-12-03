#pragma once
#include <vector>
#include <queue>
#include <functional>
#include <cstdlib>     // std::abs
#include <limits>
#include <algorithm>   // std::reverse

namespace my_robot_practice {

struct Node {
  int idx;
  int f;
  bool operator>(const Node & other) const { return f > other.f; }
};

// h: రెండు గడుల మధ్య Manhattan దూరం
inline int manhattan(int a, int b, int width)
{
  // TODO 1: a, b ని (x, y) గా మార్చు (% మరియు /), return |ax − bx| + |ay − by|
  int ax = a % width;
  int ay = a / width;
  int bx = b % width;
  int by = b / width;
  return std::abs(ax - bx) + std::abs(ay - by);
}

inline std::vector<int> astar(const std::vector<int> & grid, int width, int height,
                              int start, int goal)
{
  const int N = width * height;
  const int INF = std::numeric_limits<int>::max();
  std::vector<int> g(N, INF);        // S నుంచి ప్రతి గడికి అడుగులు (మొదట "అనంతం")
  std::vector<int> parent(N, -1);    // ఎక్కడి నుంచి వచ్చాను (-1 = తెలియదు)
  std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;   // min-heap

  g[start] = 0;
  open.push({start, manhattan(start, goal, width)});

  const int dx[4] = {1, -1, 0, 0};   // కుడి, ఎడమ, కింద, పైన
  const int dy[4] = {0, 0, 1, -1};

  while (!open.empty()) {
    Node cur = open.top();
    open.pop();
    if (cur.idx == goal) break;                       // దొరికింది

    int cx = cur.idx % width;
    int cy = cur.idx / width;

    for (int k = 0; k < 4; ++k) {
      int nx = cx + dx[k];
      int ny = cy + dy[k];
      // TODO 2: (nx, ny) map బయట అయితే continue   (x < 0, x >= width, y < 0, y >= height)
      if (nx < 0 || nx >= width || ny < 0 || ny >= height) continue;
      int n = ny * width + nx;
      // TODO 3: grid[n] గోడ (1) అయితే continue
      if (grid[n] == 1) continue;
      int new_g = g[cur.idx] + 1;
      // TODO 4: new_g < g[n] అయితే: g[n] = new_g, parent[n] = cur.idx,
      //         open లో push: {n, new_g + manhattan(n, goal, width)}
        if (new_g < g[n]) {
            g[n] = new_g;
            parent[n] = cur.idx;
            open.push({n, new_g + manhattan(n, goal, width)});
        }
    }
  }

  // TODO 5: g[goal] ఇంకా INF అయితే దారి లేదు → return {}
  //         లేకపోతే goal నుంచి parent లు follow చేస్తూ (-1 వచ్చేదాకా) vector లో push,
  //         చివరికి std::reverse (G→S ని S→G గా)
  if (g[goal] == INF) {
    return {};
  }
  std::vector<int> path;
  int current = goal;
  while (current != -1) {
    path.push_back(current);
    current = parent[current];
  }
  std::reverse(path.begin(), path.end());
  return path;
}

}  // namespace my_robot_practice