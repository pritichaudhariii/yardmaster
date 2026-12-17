package assign

import (
	"errors"
	"math"
	"math/rand/v2"
	"testing"
)

func brute(cost [][]int, row int, used []bool) int {
	if row == len(cost) {
		return 0
	}
	best := math.MaxInt
	for j := range used {
		if !used[j] {
			used[j] = true
			best = min(best, cost[row][j]+brute(cost, row+1, used))
			used[j] = false
		}
	}
	return best
}

func TestHungarianMatchesBruteForce(t *testing.T) {
	rng := rand.New(rand.NewPCG(1, 2))
	for trial := 0; trial < 500; trial++ {
		n := 1 + rng.IntN(6)
		m := n + rng.IntN(2)
		cost := make([][]int, n)
		for i := range cost {
			cost[i] = make([]int, m)
			for j := range cost[i] {
				cost[i][j] = rng.IntN(20)
			}
		}
		got, err := Hungarian(cost)
		if err != nil {
			t.Fatal(err)
		}
		sum, seen := 0, map[int]bool{}
		for i, j := range got {
			if seen[j] {
				t.Fatalf("column %d used twice: %v", j, got)
			}
			seen[j] = true
			sum += cost[i][j]
		}
		if want := brute(cost, 0, make([]bool, m)); sum != want {
			t.Fatalf("cost %d, optimum %d for %v", sum, want, cost)
		}
	}
}

func TestHungarianRejectsBadShapes(t *testing.T) {
	for _, c := range [][][]int{{{1}, {2}}, {{1, 2}, {3}}} {
		if _, err := Hungarian(c); !errors.Is(err, ErrShape) {
			t.Errorf("%v: got %v", c, err)
		}
	}
}
