"""Run from 03-autonomous-exploration after building trace.so."""
import sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from measure import Grid, evaluation_cells, histories, replay, target

integrate = Grid.integrate
tracked = []


def count_updates(grid, free_points, hit_points):
    if grid.s == .1:
        if not hasattr(grid, 'hits'):
            grid.hits = np.zeros(len(grid.centers), dtype=int)
            grid.misses = np.zeros_like(grid.hits)
            grid.events = []
            tracked.append(grid)
        hits = np.unique(grid.indices(hit_points))
        misses = np.setdiff1d(grid.indices(free_points), hits)
        grid.hits[hits] += 1
        grid.misses[misses] += 1
        if grid.hexagonal:
            if 6669 in hits:
                grid.events.append('+')
            elif 6669 in misses:
                grid.events.append('-')
    return integrate(grid, free_points, hit_points)


def inspect_trial(world):
    tracked.clear()
    path = Path(f'runs/{world}_1.npz')
    Grid.integrate = count_updates
    try:
        replay(np.load(path))
    finally:
        Grid.integrate = integrate
    x, y = (-1.1, -1.1) if world == 1 else (0., .22)
    from measure import AXIS
    region = np.ix_(abs(AXIS-y) < .45, abs(AXIS-x) < .45)
    truth = target(world-1)[region]
    for k, grid in enumerate(tracked, 2):
        ids = evaluation_cells(k)[region]
        states = grid.state()
        assert np.array_equal(states, histories(path)[f'arr_{k}'][-1])
        print(world, k, 'FN cm² (unknown, free, never observed subset of unknown)',
              *[round(np.count_nonzero(truth & mask)*.04, 2) for mask in
                (states[ids] == -1, states[ids] == 0, ~grid.observed[ids])])
        if world == 1:
            for i in np.unique(ids[truth]):
                print(i, grid.centers[i].round(3), grid.hits[i], grid.misses[i],
                      round(grid.logodds[i], 2), states[i])
            if grid.hexagonal:
                print('6669, last 20 updates', ''.join(grid.events[-20:]))


def decompose(world):
    truth = target(world-1)
    for k in (2, 3):
        ids = evaluation_cells(k)
        n = np.bincount(ids.ravel())
        inside = np.bincount(ids[truth], minlength=len(n))
        outside = n - inside
        best = np.minimum(inside, outside).sum()
        rows = []
        for trial in range(1, 6):
            states = histories(Path(f'runs/{world}_{trial}.npz'))[f'arr_{k}'][-1]
            occupied = states[:len(n)] == 100
            over = np.maximum(outside-inside, 0)[occupied].sum()
            under = np.maximum(inside-outside, 0)[~occupied].sum()
            assert best + over + under == outside[occupied].sum() + inside[~occupied].sum()
            rows.append([best, over, under, best+over+under])
        print(world, k, 'minimum, excess occupied, excess missed, total (m²)',
              np.mean(rows, axis=0)*4e-6)


if __name__ == '__main__':
    for world in (4, 5):
        decompose(world)
    for world in (1, 4, 5):
        inspect_trial(world)
