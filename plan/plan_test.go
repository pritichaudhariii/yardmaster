package plan

import (
	"errors"
	"math/rand/v2"
	"testing"

	"github.com/pritichaudhariii/yardmaster/grid"
)

func FuzzFleetHasNoConflicts(f *testing.F) {
	for s := uint64(0); s < 40; s++ {
		f.Add(s, uint8(s), uint8(s*7), s%2 == 0)
	}
	f.Fuzz(func(t *testing.T, seed uint64, robots, walls uint8, gapped bool) {
		rng := rand.New(rand.NewPCG(seed, 1))
		g, err := grid.New(4+rng.IntN(7), 4+rng.IntN(7))
		if err != nil {
			t.Fatal(err)
		}
		for i := 0; i < int(walls)%(g.Cells()/4); i++ {
			g.Block(grid.Cell(rng.IntN(g.Cells())))
		}
		var free []grid.Cell
		for _, c := range rng.Perm(g.Cells()) {
			if g.Free(grid.Cell(c)) {
				free = append(free, grid.Cell(c))
			}
		}
		n := min(1+int(robots)%8, len(free)/2)
		req := Request{Starts: free[:n], Goals: free[n : 2*n], Horizon: 60}
		if gapped {
			req.Gap = 1
		}
		paths, err := Fleet(g, req)
		if errors.Is(err, ErrNoPath) {
			return // arbitrary maps can be unsolvable; that must be said, not hidden
		}
		if err != nil {
			t.Fatal(err)
		}
		if err := Verify(g, paths, req.Gap); err != nil {
			t.Fatal(err)
		}
		for i, p := range paths {
			if p[0] != req.Starts[i] || p[len(p)-1] != req.Goals[i] {
				t.Fatalf("robot %d: wrong endpoints", i)
			}
		}
	})
}

func TestVerifyCatchesConflicts(t *testing.T) {
	g, _ := grid.New(3, 1)
	for name, tc := range map[string]struct {
		paths []Path
		gap   int
	}{
		"vertex": {[]Path{{0, 1}, {2, 1}}, 0},
		"swap":   {[]Path{{0, 1}, {1, 0}}, 0},
		"gap":    {[]Path{{0, 1}, {1, 2}}, 1},
		"jump":   {[]Path{{0, 2}}, 0},
		"parked": {[]Path{{1}, {0, 0, 1}}, 0},
	} {
		if Verify(g, tc.paths, tc.gap) == nil {
			t.Errorf("%s conflict not detected", name)
		}
	}
	if err := Verify(g, []Path{{0, 1}, {1, 2}}, 0); err != nil {
		t.Errorf("following is legal without a gap: %v", err)
	}
}

func TestUnreachableGoalIsReported(t *testing.T) {
	g, _ := grid.New(3, 1)
	g.Block(1)
	_, err := Fleet(g, Request{Starts: []grid.Cell{0}, Goals: []grid.Cell{2}, Horizon: 10})
	if !errors.Is(err, ErrNoPath) {
		t.Fatalf("got %v", err)
	}
}
