#pragma once
#include <vector>

/**
 All combinations of r distinct indices out of {0, ..., n-1}, in
 lexicographic order (same order as Python's itertools.combinations).
 @param combinations - output, one combination per entry
 @param n - number of elements
 @param r - length of each combination
**/
void CombinationRepetition(std::vector<std::vector<int>> &combinations, int n,
                           int r);
