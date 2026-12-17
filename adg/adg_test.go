package adg

import (
	"errors"
	"testing"

	"github.com/pritichaudhariii/yardmaster/grid"
	"github.com/pritichaudhariii/yardmaster/plan"
)

func TestOrderAtSharedCellIsKept(t *testing.T) {
	// Robot 0 crosses cell 1 first, robot 1 second.
	g, err := Build([]plan.Path{{0, 1, 2}, {4, 4, 4, 1, 7}})
	if err != nil {
		t.Fatal(err)
	}
	if g.Ready(1, []int{1, 0}) {
		t.Error("robot 1 may enter while robot 0 is still in the cell")
	}
	if !g.Ready(1, []int{2, 0}) {
		t.Error("robot 1 must be free to go once robot 0 has left")
	}
}

func TestRotationIsRejected(t *testing.T) {
	g, _ := grid.New(2, 2)
	paths := []plan.Path{{0, 1}, {1, 3}, {3, 2}, {2, 0}}
	if err := plan.Verify(g, paths, 0); err != nil {
		t.Fatalf("a rotation is a legal timed plan: %v", err)
	}
	if _, err := Build(paths); !errors.Is(err, ErrCycle) {
		t.Fatalf("got %v, want ErrCycle", err)
	}
}
