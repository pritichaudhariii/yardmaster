// Package plan finds timed routes for a fleet with prioritised space-time A*.
package plan

import (
	"container/heap"
	"errors"
	"fmt"
	"sort"

	"github.com/pritichaudhariii/yardmaster/grid"
)

// ErrNoPath means a robot had no conflict-free route within the horizon.
var ErrNoPath = errors.New("plan: no path within horizon")

// Path is a robot's cell at each tick from 0. It stays at the last cell.
type Path []grid.Cell

// At returns the position at tick t, holding the goal after arrival.
func (p Path) At(t int) grid.Cell {
	if t >= len(p) {
		return p[len(p)-1]
	}
	return p[t]
}

// Request is one planning problem. All starts and goals must be distinct,
// except that a robot's own goal may equal its start.
type Request struct {
	Starts, Goals []grid.Cell
	// Horizon is the last tick a robot may arrive at.
	Horizon int
	// Gap is how many ticks a cell must stay empty between two robots: 0
	// allows one robot to follow directly behind another, 1 does not.
	Gap int
}

type reservations struct {
	cells, ticks int
	by           []bool
}

func (r *reservations) taken(c grid.Cell, t int) bool {
	if t < 0 {
		return false
	}
	return r.by[min(t, r.ticks-1)*r.cells+int(c)]
}

// Fleet plans robots one at a time, farthest first; each avoids all robots
// planned before it. Cells used as a start or goal are closed to every other
// robot, so a robot not planned yet, or already parked, cannot be run over.
func Fleet(g *grid.Grid, req Request) ([]Path, error) {
	n := len(req.Starts)
	if len(req.Goals) != n || req.Horizon < 1 || req.Gap < 0 || req.Gap > 1 {
		return nil, fmt.Errorf("plan: invalid request: %d starts, %d goals, horizon %d, gap %d",
			n, len(req.Goals), req.Horizon, req.Gap)
	}
	owner := make(map[grid.Cell]int, 2*n)
	for i := range req.Starts {
		for _, c := range []grid.Cell{req.Starts[i], req.Goals[i]} {
			if !g.Free(c) {
				return nil, fmt.Errorf("plan: robot %d: cell %d is not free", i, c)
			}
			if o, ok := owner[c]; ok && o != i {
				return nil, fmt.Errorf("plan: robots %d and %d both claim cell %d", o, i, c)
			}
			owner[c] = i
		}
	}
	dist := make([][]int, n)
	order := make([]int, n)
	for i := range order {
		order[i] = i
		dist[i] = g.Distances(req.Goals[i], func(c grid.Cell) bool {
			o, ok := owner[c]
			return ok && o != i
		})
	}
	sort.SliceStable(order, func(a, b int) bool {
		return dist[order[a]][req.Starts[order[a]]] > dist[order[b]][req.Starts[order[b]]]
	})

	// One spare layer lets the gap rule look one tick past the horizon.
	res := &reservations{cells: g.Cells(), ticks: req.Horizon + 2}
	res.by = make([]bool, res.cells*res.ticks)
	paths := make([]Path, n)
	for _, i := range order {
		p := search(g, res, dist[i], req, req.Starts[i], req.Goals[i])
		if p == nil {
			return nil, fmt.Errorf("robot %d, %d to %d: %w", i, req.Starts[i], req.Goals[i], ErrNoPath)
		}
		for t := 0; t < res.ticks; t++ {
			res.by[t*res.cells+int(p.At(t))] = true
		}
		paths[i] = p
	}
	return paths, nil
}

type node struct {
	cell grid.Cell
	t, f int
}

type frontier []node

func (q frontier) Len() int { return len(q) }
func (q frontier) Less(a, b int) bool {
	if q[a].f != q[b].f {
		return q[a].f < q[b].f
	}
	if q[a].t != q[b].t {
		return q[a].t > q[b].t
	}
	return q[a].cell < q[b].cell // total order keeps plans reproducible
}
func (q frontier) Swap(a, b int) { q[a], q[b] = q[b], q[a] }
func (q *frontier) Push(x any)   { *q = append(*q, x.(node)) }
func (q *frontier) Pop() any {
	old := *q
	x := old[len(old)-1]
	*q = old[:len(old)-1]
	return x
}

func search(g *grid.Grid, res *reservations, dist []int, req Request, start, goal grid.Cell) Path {
	if dist[start] == grid.Unreachable {
		return nil
	}
	// The goal is private, so nobody else ever reserves it; holding it from
	// the arrival tick onward is therefore always safe.
	open := func(from, to grid.Cell, t int) bool {
		if res.taken(to, t) {
			return false
		}
		if req.Gap == 1 {
			return !res.taken(to, t-1) && !res.taken(to, t+1)
		}
		// Swap: somebody stood on `to` and now stands on `from`. Occupancy
		// alone cannot tell which robot, so this is slightly conservative.
		return from == to || !(res.taken(to, t-1) && res.taken(from, t))
	}
	key := func(c grid.Cell, t int) int { return t*res.cells + int(c) }
	parent := map[int]grid.Cell{key(start, 0): start}
	q := &frontier{{start, 0, dist[start]}}
	var buf [5]grid.Cell
	for q.Len() > 0 {
		cur := heap.Pop(q).(node)
		if cur.cell == goal {
			p := make(Path, cur.t+1)
			for c, t := cur.cell, cur.t; t >= 0; t-- {
				p[t] = c
				c = parent[key(c, t)]
			}
			return p
		}
		t := cur.t + 1
		for _, c := range append(g.Neighbors(cur.cell, buf[:0]), cur.cell) {
			if dist[c] == grid.Unreachable || t+dist[c] > req.Horizon || !open(cur.cell, c, t) {
				continue
			}
			if _, seen := parent[key(c, t)]; seen {
				continue
			}
			parent[key(c, t)] = cur.cell
			heap.Push(q, node{c, t, t + dist[c]})
		}
	}
	return nil
}

// Verify checks paths independently of the planner: legal steps, no two
// robots in one cell, no swaps, and the requested gap.
func Verify(g *grid.Grid, paths []Path, gap int) error {
	end := 0
	for i, p := range paths {
		if len(p) == 0 {
			return fmt.Errorf("robot %d: empty path", i)
		}
		end = max(end, len(p))
		for t, c := range p {
			if !g.Free(c) {
				return fmt.Errorf("robot %d enters wall %d at %d", i, c, t)
			}
			if t > 0 && c != p[t-1] && !g.Adjacent(c, p[t-1]) {
				return fmt.Errorf("robot %d jumps at %d", i, t)
			}
		}
	}
	for t := 0; t <= end; t++ {
		for i := range paths {
			for j := range paths {
				if i == j {
					continue
				}
				if paths[i].At(t) == paths[j].At(t) {
					return fmt.Errorf("vertex conflict: robots %d and %d at tick %d", i, j, t)
				}
				follows := paths[i].At(t+1) == paths[j].At(t)
				if follows && gap == 1 {
					return fmt.Errorf("gap conflict: robots %d and %d at tick %d", i, j, t)
				}
				if follows && paths[j].At(t+1) == paths[i].At(t) {
					return fmt.Errorf("swap conflict: robots %d and %d at tick %d", i, j, t)
				}
			}
		}
	}
	return nil
}
