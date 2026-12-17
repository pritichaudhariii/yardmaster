package sim

import (
	"errors"
	"fmt"
	"math/rand/v2"
	"testing"

	"github.com/pritichaudhariii/yardmaster/adg"
	"github.com/pritichaudhariii/yardmaster/bus"
	"github.com/pritichaudhariii/yardmaster/grid"
	"github.com/pritichaudhariii/yardmaster/plan"
)

func small(mode Mode, gap int, seed uint64) Config {
	return Config{Robots: 40, Waves: 5, RackRows: 4, Bays: 5, Stall: 0.05, Gap: gap, Mode: mode, Seed: seed}
}

func mustRun(t *testing.T, cfg Config, b bus.Bus) Result {
	t.Helper()
	r, err := Run(cfg, b)
	if err != nil {
		t.Fatal(err)
	}
	return r
}

func TestStallsBreakTimedPlansButNotADG(t *testing.T) {
	timed := 0
	for seed := uint64(1); seed <= 5; seed++ {
		timed += mustRun(t, small(Timed, 0, seed), bus.NewLocal()).Collisions()
		r := mustRun(t, small(ADG, 1, seed), bus.NewLocal())
		if r.Collisions() != 0 || r.Stalls == 0 || r.PlanFailures != 0 || r.Tasks != 200 {
			t.Errorf("seed %d: adg run %+v", seed, r)
		}
	}
	if timed == 0 {
		t.Error("timed execution survived the stalls; the experiment shows nothing")
	}
}

func TestTimedPlanIsSafeWithoutStalls(t *testing.T) {
	cfg := small(Timed, 0, 3)
	cfg.Stall = 0
	if r := mustRun(t, cfg, bus.NewLocal()); r.Collisions() != 0 {
		t.Fatalf("%+v", r)
	}
}

func TestNATSAndLocalBusGiveTheSameRun(t *testing.T) {
	n, err := bus.Embedded()
	if err != nil {
		t.Fatal(err)
	}
	defer n.Close()
	for _, mode := range []Mode{Timed, ADG} {
		cfg := small(mode, 1, 7)
		local := mustRun(t, cfg, bus.NewLocal())
		if again := mustRun(t, cfg, bus.NewLocal()); again != local {
			t.Fatalf("%s: same seed, different result: %+v vs %+v", mode, again, local)
		}
		if over := mustRun(t, cfg, n); over != local {
			t.Fatalf("%s: over NATS %+v, in process %+v", mode, over, local)
		}
	}
}

func TestBlockedAislesAreRoutedAround(t *testing.T) {
	cfg := small(ADG, 1, 2)
	cfg.BlockWave, cfg.Blocked = 3, 4
	r := mustRun(t, cfg, bus.NewLocal())
	if r.Collisions() != 0 || r.PlanFailures != 0 || r.Tasks != 2*40+3*(40-r.Stranded) {
		t.Fatalf("%+v", r)
	}
}

func TestCollisionCounting(t *testing.T) {
	touching := map[[2]int]bool{}
	if v, s := collisions([]grid.Cell{0, 1}, []grid.Cell{1, 0}, touching); v != 0 || s != 1 {
		t.Errorf("swap counted as %d/%d", v, s)
	}
	if v, _ := collisions([]grid.Cell{0, 2}, []grid.Cell{1, 1}, touching); v != 1 {
		t.Errorf("shared cell counted %d times", v)
	}
	if v, _ := collisions([]grid.Cell{1, 1}, []grid.Cell{1, 1}, touching); v != 0 {
		t.Error("a lasting overlap must count once")
	}
}

// Any plan the planner returns, executed as a graph under any stall rate,
// finishes without two robots touching.
func FuzzADGExecution(f *testing.F) {
	for s := uint64(0); s < 30; s++ {
		f.Add(s, uint8(s*9), s%2 == 0)
	}
	f.Fuzz(func(t *testing.T, seed uint64, stall uint8, gapped bool) {
		rng := rand.New(rand.NewPCG(seed, 2))
		g, err := grid.New(5+rng.IntN(5), 5+rng.IntN(5))
		if err != nil {
			t.Fatal(err)
		}
		cells := rng.Perm(g.Cells())
		n := 2 + rng.IntN(6)
		req := plan.Request{Horizon: 60}
		ids := make([]int, n)
		for i := range ids {
			ids[i] = i
			req.Starts = append(req.Starts, grid.Cell(cells[i]))
			req.Goals = append(req.Goals, grid.Cell(cells[n+i]))
		}
		if gapped {
			req.Gap = 1
		}
		paths, err := plan.Fleet(g, req)
		if errors.Is(err, plan.ErrNoPath) {
			return
		}
		if err != nil {
			t.Fatal(err)
		}
		fl, err := newFleet(bus.NewLocal(), fmt.Sprint(seed), g, req.Starts, float64(stall%128)/256, seed)
		if err != nil {
			t.Fatal(err)
		}
		defer fl.close()
		out, err := fl.execute(ADG, ids, paths)
		if errors.Is(err, adg.ErrCycle) && !gapped {
			return
		}
		if err != nil {
			t.Fatal(err)
		}
		if out.vertex+out.swap != 0 {
			t.Fatalf("collisions: %+v", out)
		}
		for i, c := range fl.at {
			if c != req.Goals[i] {
				t.Fatalf("robot %d stopped at %d, goal %d", i, c, req.Goals[i])
			}
		}
	})
}
