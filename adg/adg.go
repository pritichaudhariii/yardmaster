// Package adg turns timed paths into an action dependency graph: who must
// have left a cell before the next robot may enter it. Executing the graph
// keeps the order in which robots use each cell and drops the clock.
package adg

import (
	"errors"
	"sort"

	"github.com/pritichaudhariii/yardmaster/grid"
	"github.com/pritichaudhariii/yardmaster/plan"
)

// ErrCycle means the plan has robots rotating through each other's cells in
// one tick. No order of single moves can execute that.
var ErrCycle = errors.New("adg: dependency cycle")

// Dep says robot Robot must have completed at least Step moves.
type Dep struct{ Robot, Step int }

// Graph holds, per robot, its route without waits and the dependencies of
// each move.
type Graph struct {
	Routes [][]grid.Cell
	deps   [][][]Dep // deps[r][k] guard the move into Routes[r][k]
}

type visit struct{ robot, step, enter int }

// Build derives the graph from conflict-free paths. Plans made with Gap 1
// are always acyclic: each dependency then points strictly back in time.
func Build(paths []plan.Path) (*Graph, error) {
	g := &Graph{Routes: make([][]grid.Cell, len(paths)), deps: make([][][]Dep, len(paths))}
	visits := map[grid.Cell][]visit{}
	for r, p := range paths {
		for t, c := range p {
			if t > 0 && c == p[t-1] {
				continue
			}
			visits[c] = append(visits[c], visit{r, len(g.Routes[r]), t})
			g.Routes[r] = append(g.Routes[r], c)
		}
		g.deps[r] = make([][]Dep, len(g.Routes[r]))
	}
	for _, vs := range visits {
		sort.Slice(vs, func(a, b int) bool { return vs[a].enter < vs[b].enter })
		// Only the previous visitor matters: it waited for the one before it.
		for i := 1; i < len(vs); i++ {
			prev, cur := vs[i-1], vs[i]
			if prev.robot != cur.robot {
				g.deps[cur.robot][cur.step] = append(g.deps[cur.robot][cur.step], Dep{prev.robot, prev.step + 1})
			}
		}
	}
	if !g.acyclic() {
		return nil, ErrCycle
	}
	return g, nil
}

// Ready reports whether robot r may make its next move, given how many moves
// each robot has completed.
func (g *Graph) Ready(r int, done []int) bool {
	next := done[r] + 1
	if next >= len(g.Routes[r]) {
		return false
	}
	for _, d := range g.deps[r][next] {
		if done[d.Robot] < d.Step {
			return false
		}
	}
	return true
}

// acyclic plays the graph forward with no stalls. Moves only ever enable
// other moves, so getting stuck here is equivalent to having a cycle.
func (g *Graph) acyclic() bool {
	done := make([]int, len(g.Routes))
	for {
		moved, finished := false, true
		for r := range g.Routes {
			for g.Ready(r, done) {
				done[r]++
				moved = true
			}
			finished = finished && done[r] == len(g.Routes[r])-1
		}
		if finished || !moved {
			return finished
		}
	}
}
