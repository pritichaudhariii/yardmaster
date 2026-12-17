package grid

import "testing"

func TestWarehousePicksAreDeadEnds(t *testing.T) {
	g, err := Warehouse(10, 5)
	if err != nil {
		t.Fatal(err)
	}
	if len(g.Picks) != 250 {
		t.Fatalf("got %d pick cells, want 250", len(g.Picks))
	}
	pick := map[Cell]bool{}
	for _, p := range g.Picks {
		pick[p] = true
	}
	for _, p := range g.Picks {
		if n := g.Neighbors(p, nil); len(n) != 1 || pick[n[0]] {
			t.Errorf("pick %d opens onto %v, want one aisle cell", p, n)
		}
	}
	// Well formed: every pick reaches every other without crossing a third.
	for _, p := range g.Picks {
		d := g.Distances(p, func(c Cell) bool { return false })
		for _, q := range g.Picks {
			if d[q] == Unreachable {
				t.Fatalf("%d cannot reach %d", p, q)
			}
		}
	}
}

func TestBlockReroutes(t *testing.T) {
	g, _ := New(3, 3)
	if d := g.Distances(g.At(0, 1), nil)[g.At(2, 1)]; d != 2 {
		t.Fatalf("open distance %d", d)
	}
	g.Block(g.At(1, 1))
	if d := g.Distances(g.At(0, 1), nil)[g.At(2, 1)]; d != 4 {
		t.Fatalf("detour distance %d", d)
	}
}
