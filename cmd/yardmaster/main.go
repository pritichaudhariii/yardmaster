// Command yardmaster runs the simulated fleet and the stall experiment.
package main

import (
	"errors"
	"flag"
	"fmt"
	"os"
	"path/filepath"
	"runtime"
	"strings"
	"time"

	"github.com/pritichaudhariii/yardmaster/bus"
	"github.com/pritichaudhariii/yardmaster/sim"
)

func main() {
	err := errors.New("usage: yardmaster run|experiment [flags]")
	if len(os.Args) > 1 {
		switch os.Args[1] {
		case "run":
			err = run(os.Args[2:])
		case "experiment":
			err = experiment(os.Args[2:])
		}
	}
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
}

func warehouse(robots, waves int) sim.Config {
	return sim.Config{Robots: robots, Waves: waves, RackRows: 10, Bays: 5}
}

func run(args []string) error {
	fs := flag.NewFlagSet("run", flag.ContinueOnError)
	mode := fs.String("mode", "adg", "timed or adg")
	busName := fs.String("bus", "nats", "nats (embedded server), local, or a nats:// URL")
	robots := fs.Int("robots", 100, "fleet size")
	waves := fs.Int("waves", 10, "waves of tasks, one task per robot each")
	stall := fs.Float64("stall", 0.01, "probability that a move takes one extra tick")
	gap := fs.Int("gap", 1, "ticks a cell stays empty between robots in the plan, 0 or 1")
	seed := fs.Uint64("seed", 1, "random seed")
	blocked := fs.Int("block", 0, "aisle cells that close halfway through the run")
	if err := fs.Parse(args); err != nil {
		return err
	}
	cfg := warehouse(*robots, *waves)
	cfg.Mode, cfg.Stall, cfg.Gap, cfg.Seed = sim.Mode(*mode), *stall, *gap, *seed
	if *blocked > 0 {
		cfg.Blocked, cfg.BlockWave = *blocked, *waves/2+1
	}
	b, err := openBus(*busName)
	if err != nil {
		return err
	}
	defer b.Close()
	began := time.Now()
	r, err := sim.Run(cfg, b)
	if err != nil {
		return err
	}
	fmt.Printf("mode=%s gap=%d seed=%d bus=%s\n", cfg.Mode, cfg.Gap, cfg.Seed, *busName)
	fmt.Printf("tasks %d  ticks %d  stalls %d\n", r.Tasks, r.Ticks, r.Stalls)
	fmt.Printf("collisions %d (%d same cell, %d swap), %.0f per simulated hour\n",
		r.Collisions(), r.VertexCollisions, r.SwapEvents, r.PerHour(r.Collisions()))
	fmt.Printf("plan failures %d  cyclic plans %d  stranded robots %d\n", r.PlanFailures, r.CyclicPlans, r.Stranded)
	fmt.Printf("wall time %s\n", time.Since(began).Round(time.Millisecond))
	return nil
}

func openBus(name string) (bus.Bus, error) {
	switch name {
	case "local":
		return bus.NewLocal(), nil
	case "nats":
		return bus.Embedded()
	}
	if !strings.HasPrefix(name, "nats://") {
		return nil, fmt.Errorf("unknown bus %q", name)
	}
	return bus.Dial(name)
}

type arm struct {
	name    string
	mode    sim.Mode
	gap     int
	stall   float64
	blocked int
}

type total struct {
	sim.Result
	minC, maxC float64 // collisions per hour, over seeds
}

func experiment(args []string) error {
	fs := flag.NewFlagSet("experiment", flag.ContinueOnError)
	check := fs.Bool("check", false, "small run that fails unless the conclusion holds; writes nothing")
	out := fs.String("out", "results", "output directory")
	seeds := fs.Int("seeds", 10, "seeds per row")
	waves := fs.Int("waves", 20, "waves per seed")
	if err := fs.Parse(args); err != nil {
		return err
	}
	if *check {
		*seeds, *waves = 2, 6
	}
	if *seeds < 1 || *waves < 2 {
		return errors.New("experiment: need at least 1 seed and 2 waves")
	}
	arms := []arm{
		{name: "timed, no stalls", mode: sim.Timed},
		{name: "timed", mode: sim.Timed, stall: 0.01},
		{name: "timed, plan with gap", mode: sim.Timed, gap: 1, stall: 0.01},
		{name: "adg, plan with gap", mode: sim.ADG, gap: 1, stall: 0.01},
		{name: "adg, no stalls", mode: sim.ADG, gap: 1},
		{name: "adg, plan without gap", mode: sim.ADG, stall: 0.01},
		{name: "adg, gap, 10% stalls", mode: sim.ADG, gap: 1, stall: 0.10},
		{name: "adg, gap, 8 aisle cells blocked", mode: sim.ADG, gap: 1, stall: 0.01, blocked: 8},
	}
	b := bus.NewLocal()
	totals := make([]total, len(arms))
	var csv, md strings.Builder
	fmt.Fprintln(&csv, "arm,seed,tasks,ticks,stalls,vertex_collisions,swap_collisions,collisions_per_hour,plan_failures,cyclic_plans,stranded")
	for i, a := range arms {
		for s := 1; s <= *seeds; s++ {
			cfg := warehouse(100, *waves)
			cfg.Mode, cfg.Gap, cfg.Stall, cfg.Seed = a.mode, a.gap, a.stall, uint64(s)
			if a.blocked > 0 {
				cfg.Blocked, cfg.BlockWave = a.blocked, *waves/2+1
			}
			r, err := sim.Run(cfg, b)
			if err != nil {
				return fmt.Errorf("%s, seed %d: %w", a.name, s, err)
			}
			rate := r.PerHour(r.Collisions())
			fmt.Fprintf(&csv, "%q,%d,%d,%d,%d,%d,%d,%.1f,%d,%d,%d\n", a.name, s, r.Tasks, r.Ticks, r.Stalls,
				r.VertexCollisions, r.SwapEvents, rate, r.PlanFailures, r.CyclicPlans, r.Stranded)
			t := &totals[i]
			if s == 1 {
				t.minC, t.maxC = rate, rate
			}
			t.minC, t.maxC = min(t.minC, rate), max(t.maxC, rate)
			t.Tasks += r.Tasks
			t.Ticks += r.Ticks
			t.Stalls += r.Stalls
			t.VertexCollisions += r.VertexCollisions
			t.SwapEvents += r.SwapEvents
			t.PlanFailures += r.PlanFailures
			t.CyclicPlans += r.CyclicPlans
			t.Stranded += r.Stranded
		}
	}
	fmt.Fprintf(&md, "100 robots, %d waves, %d seeds per row, %s %s/%s. One tick is one cell of travel and counts as one second.\n\n",
		*waves, *seeds, runtime.Version(), runtime.GOOS, runtime.GOARCH)
	fmt.Fprintln(&md, "| run | collisions/hour (min-max by seed) | collisions | tasks/hour | ticks per wave | waves skipped: no path / cycle | stranded robots, all seeds |")
	fmt.Fprintln(&md, "|---|---|---|---|---|---|---|")
	for i, a := range arms {
		t := totals[i]
		executed := *seeds**waves - t.PlanFailures - t.CyclicPlans
		fmt.Fprintf(&md, "| %s | %.0f (%.0f-%.0f) | %d | %.0f | %.1f | %d / %d of %d | %d |\n", a.name,
			t.PerHour(t.Collisions()), t.minC, t.maxC, t.Collisions(), t.PerHour(t.Tasks),
			float64(t.Ticks)/float64(max(executed, 1)), t.PlanFailures, t.CyclicPlans, *seeds**waves, t.Stranded)
	}
	fmt.Print(md.String())
	if *check {
		return verdict(arms, totals)
	}
	if err := os.MkdirAll(*out, 0o755); err != nil {
		return err
	}
	for name, body := range map[string]string{"stalls.csv": csv.String(), "stalls.md": md.String()} {
		if err := os.WriteFile(filepath.Join(*out, name), []byte(body), 0o644); err != nil {
			return err
		}
	}
	return nil
}

func verdict(arms []arm, totals []total) error {
	var errs []error
	for i, a := range arms {
		c := totals[i].Collisions()
		breaks := a.mode == sim.Timed && a.stall > 0 && a.gap == 0
		if breaks && c == 0 {
			errs = append(errs, fmt.Errorf("%s: expected collisions, got none", a.name))
		}
		if (a.mode == sim.ADG || a.stall == 0) && c != 0 {
			errs = append(errs, fmt.Errorf("%s: %d collisions, want 0", a.name, c))
		}
		if a.gap == 1 && totals[i].CyclicPlans != 0 {
			errs = append(errs, fmt.Errorf("%s: cyclic plan despite the gap", a.name))
		}
		if totals[i].Tasks == 0 && a.gap == 1 {
			errs = append(errs, fmt.Errorf("%s: no tasks completed", a.name))
		}
	}
	return errors.Join(errs...)
}
