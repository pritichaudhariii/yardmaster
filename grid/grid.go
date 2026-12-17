// Package grid holds the warehouse map and shortest-path distances on it.
package grid

import "fmt"

// Unreachable is the distance reported for cells that cannot be reached.
const Unreachable = -1

// Cell is an index into a grid: y*W + x.
type Cell int

// Grid is a 4-connected map. The zero value is not usable; see New.
type Grid struct {
	W, H  int
	wall  []bool
	Picks []Cell // alcoves where robots park and pick
}

// New returns a grid with no walls.
func New(w, h int) (*Grid, error) {
	if w < 1 || h < 1 {
		return nil, fmt.Errorf("grid: bad size %dx%d", w, h)
	}
	return &Grid{W: w, H: h, wall: make([]bool, w*h)}, nil
}

// Warehouse builds rows of racks between one-cell-wide, two-way aisles.
//
// Pick cells are dead-end alcoves that open onto exactly one aisle cell. A
// robot parked in one is never on another robot's way, which keeps the
// planning problem well formed: waiting in an alcove is always safe.
func Warehouse(rackRows, bays int) (*Grid, error) {
	if rackRows < 1 || bays < 1 {
		return nil, fmt.Errorf("grid: bad warehouse %d rows, %d bays", rackRows, bays)
	}
	const bayWidth = 8 // one cross aisle, then seven rack cells
	g, err := New(bays*bayWidth+1, rackRows*3+1)
	if err != nil {
		return nil, err
	}
	for y := 0; y < g.H; y++ {
		if y%3 == 0 {
			continue
		}
		for x := 0; x < g.W; x++ {
			// The two rack rows of a block stand back to back, so their alcoves
			// are staggered; in line they would join up into a through route.
			col := x % bayWidth
			switch {
			case col == 0:
			case y%3 == 1 && (col == 2 || col == 4 || col == 6),
				y%3 == 2 && (col == 3 || col == 5):
				g.Picks = append(g.Picks, g.At(x, y))
			default:
				g.Block(g.At(x, y))
			}
		}
	}
	return g, nil
}

// At returns the cell at (x, y).
func (g *Grid) At(x, y int) Cell { return Cell(y*g.W + x) }

// Cells is the number of cells, walls included.
func (g *Grid) Cells() int { return g.W * g.H }

// Free reports whether c is on the map and not a wall.
func (g *Grid) Free(c Cell) bool { return c >= 0 && int(c) < len(g.wall) && !g.wall[c] }

// Block makes c impassable.
func (g *Grid) Block(c Cell) { g.wall[c] = true }

// Aisles lists the free cells that are not pick cells.
func (g *Grid) Aisles() []Cell {
	pick := make(map[Cell]bool, len(g.Picks))
	for _, p := range g.Picks {
		pick[p] = true
	}
	var out []Cell
	for c := Cell(0); int(c) < g.Cells(); c++ {
		if g.Free(c) && !pick[c] {
			out = append(out, c)
		}
	}
	return out
}

// Neighbors appends the free cells next to c to buf.
func (g *Grid) Neighbors(c Cell, buf []Cell) []Cell {
	x, y := int(c)%g.W, int(c)/g.W
	if x > 0 && g.Free(c-1) {
		buf = append(buf, c-1)
	}
	if x < g.W-1 && g.Free(c+1) {
		buf = append(buf, c+1)
	}
	if y > 0 && g.Free(c-Cell(g.W)) {
		buf = append(buf, c-Cell(g.W))
	}
	if y < g.H-1 && g.Free(c+Cell(g.W)) {
		buf = append(buf, c+Cell(g.W))
	}
	return buf
}

// Adjacent reports whether a and b share an edge.
func (g *Grid) Adjacent(a, b Cell) bool {
	dx := int(a)%g.W - int(b)%g.W
	dy := int(a)/g.W - int(b)/g.W
	return dx*dx+dy*dy == 1
}

// Distances runs a breadth-first search from src. Cells for which avoid
// returns true are not entered; avoid may be nil.
func (g *Grid) Distances(src Cell, avoid func(Cell) bool) []int {
	dist := make([]int, g.Cells())
	for i := range dist {
		dist[i] = Unreachable
	}
	if !g.Free(src) {
		return dist
	}
	dist[src] = 0
	queue := []Cell{src}
	var buf [4]Cell
	for len(queue) > 0 {
		c := queue[0]
		queue = queue[1:]
		for _, n := range g.Neighbors(c, buf[:0]) {
			if dist[n] == Unreachable && (avoid == nil || !avoid(n)) {
				dist[n] = dist[c] + 1
				queue = append(queue, n)
			}
		}
	}
	return dist
}
