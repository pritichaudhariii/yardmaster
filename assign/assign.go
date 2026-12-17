// Package assign matches robots to tasks at minimum total cost.
package assign

import (
	"errors"
	"math"
)

// ErrShape is returned for ragged matrices or more rows than columns.
var ErrShape = errors.New("assign: need a rectangular matrix with rows <= columns")

// Hungarian returns, for each row, the column it is matched to, such that the
// summed cost is minimal. It runs in O(rows^2 * columns).
func Hungarian(cost [][]int) ([]int, error) {
	n := len(cost)
	if n == 0 {
		return nil, nil
	}
	m := len(cost[0])
	if n > m {
		return nil, ErrShape
	}
	for _, row := range cost {
		if len(row) != m {
			return nil, ErrShape
		}
	}
	// Shortest augmenting paths with row/column potentials; index 0 is a
	// sentinel, so rows and columns are 1-based here.
	u, v := make([]int, n+1), make([]int, m+1)
	rowOf, prev := make([]int, m+1), make([]int, m+1)
	for i := 1; i <= n; i++ {
		rowOf[0] = i
		j0 := 0
		slack := make([]int, m+1)
		used := make([]bool, m+1)
		for j := range slack {
			slack[j] = math.MaxInt
		}
		for rowOf[j0] != 0 {
			used[j0] = true
			i0, delta, j1 := rowOf[j0], math.MaxInt, 0
			for j := 1; j <= m; j++ {
				if used[j] {
					continue
				}
				if cur := cost[i0-1][j-1] - u[i0] - v[j]; cur < slack[j] {
					slack[j], prev[j] = cur, j0
				}
				if slack[j] < delta {
					delta, j1 = slack[j], j
				}
			}
			for j := 0; j <= m; j++ {
				if used[j] {
					u[rowOf[j]] += delta
					v[j] -= delta
				} else {
					slack[j] -= delta
				}
			}
			j0 = j1
		}
		for j0 != 0 {
			rowOf[j0] = rowOf[prev[j0]]
			j0 = prev[j0]
		}
	}
	out := make([]int, n)
	for j := 1; j <= m; j++ {
		if rowOf[j] != 0 {
			out[rowOf[j]-1] = j - 1
		}
	}
	return out, nil
}
