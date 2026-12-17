// Package sim runs a simulated robot fleet through waves of pick tasks.
package sim

import (
	"errors"
	"fmt"
	"math/rand/v2"

	"github.com/pritichaudhariii/yardmaster/adg"
	"github.com/pritichaudhariii/yardmaster/assign"
	"github.com/pritichaudhariii/yardmaster/bus"
	"github.com/pritichaudhariii/yardmaster/grid"
	"github.com/pritichaudhariii/yardmaster/plan"
	"github.com/pritichaudhariii/yardmaster/robot"
)

// TicksPerHour fixes the time scale: one cell per tick, one tick per second.
const TicksPerHour = 3600

// Config of one run. The same config always gives the same Result.
type Config struct {
	Robots, Waves  int
	RackRows, Bays int
	Stall          float64 // probability that a move takes one extra tick
	Gap            int     // see plan.Request
	Mode           Mode
	Seed           uint64
	// BlockWave is the wave before which Blocked random aisle cells close; 0
	// means never.
	BlockWave, Blocked int
}

// Result of one run.
type Result struct {
	Tasks, Ticks, Stalls         int
	VertexCollisions, SwapEvents int
	PlanFailures, CyclicPlans    int // waves skipped, with the reason
	Stranded                     int // robots cut off by blocked aisles at the end
}

// Collisions is the number of contacts of either kind.
func (r Result) Collisions() int { return r.VertexCollisions + r.SwapEvents }

// PerHour scales a count to one simulated hour.
func (r Result) PerHour(n int) float64 {
	if r.Ticks == 0 {
		return 0
	}
	return float64(n) * TicksPerHour / float64(r.Ticks)
}

// Run executes waves: draw tasks, assign, plan, execute, pick. Task draws use
// their own random stream, so modes are compared on the same task lists.
func Run(cfg Config, b bus.Bus) (Result, error) {
	var res Result
	g, err := grid.Warehouse(cfg.RackRows, cfg.Bays)
	if err != nil {
		return res, err
	}
	if cfg.Robots < 1 || 2*cfg.Robots > len(g.Picks) {
		return res, fmt.Errorf("sim: %d robots need at least twice as many pick cells, have %d", cfg.Robots, len(g.Picks))
	}
	if cfg.Stall < 0 || cfg.Stall >= 1 {
		return res, fmt.Errorf("sim: stall probability %v outside [0,1)", cfg.Stall)
	}
	if cfg.Mode != Timed && cfg.Mode != ADG {
		return res, fmt.Errorf("sim: unknown mode %q", cfg.Mode)
	}
	rng := rand.New(rand.NewPCG(cfg.Seed, 0))
	starts := make([]grid.Cell, cfg.Robots)
	for i, p := range rng.Perm(len(g.Picks))[:cfg.Robots] {
		starts[i] = g.Picks[p]
	}
	run := fmt.Sprintf("%s-%d-%d", cfg.Mode, cfg.Gap, cfg.Seed)
	f, err := newFleet(b, run, g, starts, cfg.Stall, cfg.Seed)
	if err != nil {
		return res, err
	}
	defer f.close()

	for wave := 1; wave <= cfg.Waves; wave++ {
		if wave == cfg.BlockWave {
			aisles := g.Aisles()
			for _, i := range rng.Perm(len(aisles))[:min(cfg.Blocked, len(aisles))] {
				g.Block(aisles[i])
			}
		}
		ids, goals, err := tasks(g, f.at, rng)
		if err != nil {
			return res, err
		}
		res.Stranded = cfg.Robots - len(ids)
		from := make([]grid.Cell, len(ids))
		for k, id := range ids {
			from[k] = f.at[id]
		}
		paths, err := plan.Fleet(g, plan.Request{Starts: from, Goals: goals, Horizon: 4 * (g.W + g.H), Gap: cfg.Gap})
		if errors.Is(err, plan.ErrNoPath) {
			res.PlanFailures++
			continue
		}
		if err != nil {
			return res, err
		}
		if err := plan.Verify(g, paths, cfg.Gap); err != nil {
			return res, fmt.Errorf("sim: wave %d: unsafe plan: %w", wave, err)
		}
		out, err := f.execute(cfg.Mode, ids, paths)
		if errors.Is(err, adg.ErrCycle) {
			res.CyclicPlans++
			continue
		}
		if err != nil {
			return res, fmt.Errorf("sim: wave %d: %w", wave, err)
		}
		res.Ticks += out.ticks
		res.Stalls += out.stalls
		res.VertexCollisions += out.vertex
		res.SwapEvents += out.swap
		if err := errors.Join(f.all(robot.Pick, ids), f.all(robot.Release, ids)); err != nil {
			return res, err
		}
		res.Tasks += len(ids)
	}
	return res, nil
}

// tasks draws one pick per mobile robot among the empty, reachable pick cells
// and assigns them at minimum total distance. Robots cut off by blocked aisles
// get no task.
func tasks(g *grid.Grid, at []grid.Cell, rng *rand.Rand) (ids []int, goals []grid.Cell, err error) {
	taken := make(map[grid.Cell]bool, len(at))
	for _, c := range at {
		taken[c] = true
	}
	// After a blockage only robots in the largest connected part get tasks.
	main := largest(g)
	for r, c := range at {
		if main[c] {
			ids = append(ids, r)
		}
	}
	var open []grid.Cell
	for _, i := range rng.Perm(len(g.Picks)) {
		if c := g.Picks[i]; !taken[c] && main[c] {
			open = append(open, c)
		}
	}
	if len(open) < len(ids) {
		return nil, nil, fmt.Errorf("sim: %d robots but only %d reachable empty pick cells", len(ids), len(open))
	}
	open = open[:len(ids)]
	cost := make([][]int, len(ids))
	for k, r := range ids {
		d := g.Distances(at[r], nil)
		cost[k] = make([]int, len(open))
		for j, c := range open {
			cost[k][j] = d[c]
		}
	}
	match, err := assign.Hungarian(cost)
	if err != nil {
		return nil, nil, err
	}
	for _, j := range match {
		goals = append(goals, open[j])
	}
	return ids, goals, nil
}

// largest marks the cells of the biggest connected part of the map.
func largest(g *grid.Grid) []bool {
	seen := make([]bool, g.Cells())
	var best []bool
	size := 0
	for c := grid.Cell(0); int(c) < g.Cells(); c++ {
		if seen[c] || !g.Free(c) {
			continue
		}
		part, n := make([]bool, g.Cells()), 0
		for i, d := range g.Distances(c, nil) {
			if d != grid.Unreachable {
				part[i], seen[i] = true, true
				n++
			}
		}
		if n > size {
			best, size = part, n
		}
	}
	return best
}
