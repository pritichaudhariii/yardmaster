// Package robot simulates one robot: a state machine driven by bus messages.
package robot

import (
	"encoding/json"
	"fmt"
	"math/rand/v2"

	"github.com/pritichaudhariii/yardmaster/bus"
	"github.com/pritichaudhariii/yardmaster/grid"
)

// State of a robot.
type State string

const (
	Idle    State = "idle"
	Moving  State = "moving"
	Stalled State = "stalled" // the last move did not happen; waiting for a resend
	Picking State = "picking"
)

// Kind of command.
type Kind string

const (
	Move    Kind = "move"
	Pick    Kind = "pick"
	Release Kind = "release" // pick finished, ready for the next task
)

// Command is sent by the coordinator. Tick increases with every command to
// one robot; the robot ignores repeats.
type Command struct {
	Tick int       `json:"tick"`
	Kind Kind      `json:"kind"`
	To   grid.Cell `json:"to"`
}

// Report answers one command.
type Report struct {
	Robot int       `json:"robot"`
	Tick  int       `json:"tick"`
	State State     `json:"state"`
	Cell  grid.Cell `json:"cell"`
	Err   string    `json:"err,omitempty"`
}

// CommandSubject and ReportSubject name the subjects of one run.
func CommandSubject(run string, id int) string { return fmt.Sprintf("yard.%s.robot.%d.cmd", run, id) }
func ReportSubject(run string) string          { return "yard." + run + ".report" }

// Robot is owned by its subscription goroutine once Attach has been called.
type Robot struct {
	id       int
	g        *grid.Grid
	cell     grid.Cell
	state    State
	stall    float64
	rng      *rand.Rand
	lastTick int
}

// New places a robot. Each move stalls for one tick with probability stall,
// drawn from the robot's own seeded stream, so message timing between robots
// cannot change the outcome.
func New(id int, g *grid.Grid, at grid.Cell, stall float64, seed uint64) *Robot {
	return &Robot{id: id, g: g, cell: at, state: Idle, stall: stall,
		rng: rand.New(rand.NewPCG(seed, uint64(id)+1)), lastTick: -1}
}

// Attach subscribes the robot to its commands.
func (r *Robot) Attach(b bus.Bus, run string) (func() error, error) {
	return b.Subscribe(CommandSubject(run, r.id), func(data []byte) {
		var cmd Command
		var rep Report
		if err := json.Unmarshal(data, &cmd); err != nil {
			rep = Report{Robot: r.id, Tick: -1, State: r.state, Cell: r.cell, Err: err.Error()}
		} else if cmd.Tick <= r.lastTick {
			return
		} else {
			r.lastTick = cmd.Tick
			rep = r.Handle(cmd)
		}
		out, err := json.Marshal(rep)
		if err == nil {
			// A lost report surfaces as a timeout at the coordinator.
			_ = b.Publish(ReportSubject(run), out)
		}
	})
}

// Handle applies one command and returns the resulting report.
func (r *Robot) Handle(cmd Command) Report {
	rep := Report{Robot: r.id, Tick: cmd.Tick}
	switch {
	case cmd.Kind == Move && r.state != Picking && r.g.Free(cmd.To) && r.g.Adjacent(r.cell, cmd.To):
		if r.rng.Float64() < r.stall {
			r.state = Stalled
		} else {
			r.state, r.cell = Moving, cmd.To
		}
	case cmd.Kind == Pick && (r.state == Idle || r.state == Moving):
		r.state = Picking
	case cmd.Kind == Release && r.state == Picking:
		r.state = Idle
	default:
		rep.Err = fmt.Sprintf("%s to %d not allowed while %s at %d", cmd.Kind, cmd.To, r.state, r.cell)
	}
	rep.State, rep.Cell = r.state, r.cell
	return rep
}
