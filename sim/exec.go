package sim

import (
	"encoding/json"
	"fmt"
	"time"

	"github.com/pritichaudhariii/yardmaster/adg"
	"github.com/pritichaudhariii/yardmaster/bus"
	"github.com/pritichaudhariii/yardmaster/grid"
	"github.com/pritichaudhariii/yardmaster/plan"
	"github.com/pritichaudhariii/yardmaster/robot"
)

// Mode selects how a plan is executed.
type Mode string

const (
	// Timed follows the planned clock. A stalled robot resends its move and
	// skips later planned waits to catch up, but nobody else is told.
	Timed Mode = "timed"
	// ADG moves a robot only when the robots due in the cell before it have left.
	ADG Mode = "adg"
)

const reportTimeout = 10 * time.Second

// fleet is the coordinator's view of the robots. It knows only what they
// report over the bus.
type fleet struct {
	b       bus.Bus
	run     string
	at      []grid.Cell
	seq     int
	reports chan robot.Report
	stops   []func() error
}

func newFleet(b bus.Bus, run string, g *grid.Grid, starts []grid.Cell, stall float64, seed uint64) (*fleet, error) {
	f := &fleet{b: b, run: run, at: append([]grid.Cell(nil), starts...), reports: make(chan robot.Report, 2*len(starts)+1)}
	stop, err := b.Subscribe(robot.ReportSubject(run), func(data []byte) {
		var rep robot.Report
		if err := json.Unmarshal(data, &rep); err != nil {
			rep = robot.Report{Tick: -1, Err: "bad report: " + err.Error()}
		}
		f.reports <- rep
	})
	if err != nil {
		return nil, err
	}
	f.stops = append(f.stops, stop)
	for i, c := range starts {
		stop, err := robot.New(i, g, c, stall, seed).Attach(b, run)
		if err != nil {
			f.close()
			return nil, err
		}
		f.stops = append(f.stops, stop)
	}
	return f, nil
}

func (f *fleet) close() {
	for _, stop := range f.stops {
		_ = stop() // the bus may already be closed; nothing left to do
	}
}

// send issues one batch of commands and waits for every report, so a tick is
// a barrier and results do not depend on delivery order.
func (f *fleet) send(cmds map[int]robot.Command) error {
	f.seq++
	for r, cmd := range cmds {
		cmd.Tick = f.seq
		data, err := json.Marshal(cmd)
		if err != nil {
			return err
		}
		if err := f.b.Publish(robot.CommandSubject(f.run, r), data); err != nil {
			return fmt.Errorf("sim: command robot %d: %w", r, err)
		}
	}
	timeout := time.NewTimer(reportTimeout)
	defer timeout.Stop()
	for got := 0; got < len(cmds); got++ {
		select {
		case rep := <-f.reports:
			if rep.Err != "" {
				return fmt.Errorf("sim: robot %d: %s", rep.Robot, rep.Err)
			}
			if rep.Tick != f.seq {
				return fmt.Errorf("sim: robot %d answered %d during %d", rep.Robot, rep.Tick, f.seq)
			}
			f.at[rep.Robot] = rep.Cell
		case <-timeout.C:
			return fmt.Errorf("sim: %d of %d robots did not report", len(cmds)-got, len(cmds))
		}
	}
	return nil
}

func (f *fleet) all(kind robot.Kind, robots []int) error {
	cmds := make(map[int]robot.Command, len(robots))
	for _, r := range robots {
		cmds[r] = robot.Command{Kind: kind}
	}
	return f.send(cmds)
}

type outcome struct {
	ticks, stalls int
	vertex, swap  int
}

// execute drives the robots listed in ids along their paths; paths[k] belongs
// to ids[k]. parked robots are not involved and do not move.
func (f *fleet) execute(mode Mode, ids []int, paths []plan.Path) (outcome, error) {
	var out outcome
	var graph *adg.Graph
	if mode == ADG {
		var err error
		if graph, err = adg.Build(paths); err != nil {
			return out, err
		}
	}
	done := make([]int, len(ids)) // adg: moves made; timed: index into path
	last := func(k int) int {
		if mode == ADG {
			return len(graph.Routes[k]) - 1
		}
		return len(paths[k]) - 1
	}
	limit := 1000
	for _, p := range paths {
		limit += 50 * len(p)
	}
	touching := map[[2]int]bool{}
	for tick := 1; ; tick++ {
		finished := true
		for k := range ids {
			finished = finished && done[k] == last(k)
		}
		if finished {
			return out, nil
		}
		if tick > limit {
			return out, fmt.Errorf("sim: no progress after %d ticks", limit)
		}
		cmds := map[int]robot.Command{}
		want := make([]grid.Cell, len(ids))
		var movers []int
		for k, id := range ids {
			if mode == ADG {
				if !graph.Ready(k, done) {
					continue
				}
				want[k] = graph.Routes[k][done[k]+1]
			} else {
				p := paths[k]
				for done[k] < tick-1 && done[k] < last(k) && p[done[k]+1] == p[done[k]] {
					done[k]++ // running late: skip the planned wait
				}
				if done[k] == last(k) {
					continue
				}
				if p[done[k]+1] == p[done[k]] {
					done[k]++
					continue
				}
				want[k] = p[done[k]+1]
			}
			cmds[id] = robot.Command{Kind: robot.Move, To: want[k]}
			movers = append(movers, k)
		}
		before := append([]grid.Cell(nil), f.at...)
		if err := f.send(cmds); err != nil {
			return out, err
		}
		out.ticks++
		for _, k := range movers {
			if f.at[ids[k]] == want[k] {
				done[k]++
			} else {
				out.stalls++
			}
		}
		v, s := collisions(before, f.at, touching)
		out.vertex += v
		out.swap += s
	}
}

// collisions counts new contacts of this tick over the whole fleet. Two
// robots that overlap for several ticks count once. Robots are not stopped by
// a collision: the simulation lets them pass through each other.
func collisions(before, after []grid.Cell, touching map[[2]int]bool) (vertex, swap int) {
	in := map[grid.Cell][]int{}
	for r, c := range after {
		in[c] = append(in[c], r)
	}
	now := map[[2]int]bool{}
	for _, rs := range in {
		for i := range rs {
			for j := i + 1; j < len(rs); j++ {
				pair := [2]int{rs[i], rs[j]}
				now[pair] = true
				if !touching[pair] {
					vertex++
				}
			}
		}
	}
	was := map[grid.Cell][]int{}
	for r, c := range before {
		was[c] = append(was[c], r)
	}
	for r, c := range after {
		if c == before[r] {
			continue
		}
		for _, o := range was[c] {
			if o > r && after[o] == before[r] {
				swap++
			}
		}
	}
	clear(touching)
	for p := range now {
		touching[p] = true
	}
	return vertex, swap
}
