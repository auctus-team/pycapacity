#include "pycapacity_cpp/combinations.hpp"

void CombinationRepetition(std::vector<std::vector<int>> &combinations, int n,
                           int r) {
  combinations.clear();
  if (r < 0 || r > n)
    return;
  std::vector<int> c(r);
  for (int i = 0; i < r; ++i)
    c[i] = i;
  while (true) {
    combinations.push_back(c);
    // find the rightmost index that can still be increased
    int i = r - 1;
    while (i >= 0 && c[i] == n - r + i)
      --i;
    if (i < 0)
      return;
    ++c[i];
    for (int j = i + 1; j < r; ++j)
      c[j] = c[j - 1] + 1;
  }
}
