package robot

import (
	"testing"

	"github.com/pritichaudhariii/yardmaster/grid"
)

func TestStateMachine(t *testing.T) {
	g, _ := grid.New(4, 1)
	r := New(0, g, 0, 0, 1)
	steps := []struct {
		cmd  Command
		want State
		bad  bool
	}{
		{Command{Kind: Move, To: 2}, Idle, true}, // not adjacent
		{Command{Kind: Release}, Idle, true},
		{Command{Kind: Move, To: 1}, Moving, false},
		{Command{Kind: Pick}, Picking, false},
		{Command{Kind: Move, To: 2}, Picking, true}, // must be released first
		{Command{Kind: Release}, Idle, false},
	}
	for i, s := range steps {
		rep := r.Handle(s.cmd)
		if rep.State != s.want || (rep.Err != "") != s.bad {
			t.Fatalf("step %d: got %+v, want %s", i, rep, s.want)
		}
	}
}

func TestStalledRobotStaysPutAndCannotPick(t *testing.T) {
	g, _ := grid.New(2, 1)
	r := New(0, g, 0, 1, 1)
	if rep := r.Handle(Command{Kind: Move, To: 1}); rep.State != Stalled || rep.Cell != 0 {
		t.Fatalf("got %+v", rep)
	}
	if rep := r.Handle(Command{Kind: Pick}); rep.Err == "" {
		t.Fatal("picked while stalled short of the goal")
	}
}
