100 robots, 20 waves, 10 seeds per row, go1.27.5 darwin/arm64. One tick is one cell of travel and counts as one second.

| run | collisions/hour (min-max by seed) | collisions | tasks/hour | ticks per wave | waves skipped: no path / cycle | stranded robots, all seeds |
|---|---|---|---|---|---|---|
| timed, no stalls | 0 (0-0) | 0 | 14607 | 24.6 | 0 / 0 of 200 | 0 |
| timed | 215 (165-246) | 298 | 14446 | 24.9 | 0 / 0 of 200 | 0 |
| timed, plan with gap | 11 (0-22) | 16 | 14345 | 25.1 | 0 / 0 of 200 | 0 |
| adg, plan with gap | 0 (0-0) | 0 | 14291 | 25.2 | 0 / 0 of 200 | 0 |
| adg, no stalls | 0 (0-0) | 0 | 14513 | 24.8 | 0 / 0 of 200 | 0 |
| adg, plan without gap | 0 (0-0) | 0 | 13748 | 26.2 | 0 / 0 of 200 | 0 |
| adg, gap, 10% stalls | 0 (0-0) | 0 | 12629 | 28.5 | 0 / 0 of 200 | 0 |
| adg, gap, 8 aisle cells blocked | 0 (0-0) | 0 | 13506 | 26.5 | 0 / 0 of 200 | 15 |
