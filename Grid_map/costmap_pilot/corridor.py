"""정사각형과 정육각형 costmap 비교용 가상 복도. Python 3, numpy, scipy."""
import csv
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree

W, R, INFL, K = 0.70, 0.20, 0.55, 5.0  # m, m, m, 1/m
SCALES = (0.05, 0.10, 0.15, 0.20)
ANGLES = range(0, 180, 15)
N = 30
SEED = 6221
X, Y = np.meshgrid(np.arange(100) * .02 - .99, (np.arange(140) + .5) * .005)
POINTS = np.column_stack((X.ravel(), Y.ravel()))
TRUE_D = np.minimum(POINTS[:, 1], W - POINTS[:, 1])
UNSAFE = TRUE_D <= R
def cost(d):
    # 반경 경계에서 부동소수점 반올림 오차를 보정한다.
    return np.select([d <= 1e-10, d <= R + 1e-10, d <= INFL + 1e-10],
                     [254, 253, np.floor(252 * np.exp(-K * (d - R)))], default=0)
TRUTH = cost(TRUE_D)
def lattice(s, shape, angle, shift):
    # 정삼각 격자의 Voronoi 영역은 정육각형. 두 기저행렬의 행렬식은 모두 s².
    h = np.sqrt(3) / 2
    basis = s * (np.eye(2) if shape == 'square' else
                 np.array([[1., 0.], [.5, h]]) / np.sqrt(h))
    a = np.deg2rad(angle)
    b = basis @ np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]])
    assert np.isclose(np.linalg.det(b), s*s)
    # 평가 영역 바깥으로 충분히 확장해 복도 끝과 경계의 영향을 제거한다.
    corners = np.array([[x,y] for x in (-2,2) for y in (-1,1)]) @ np.linalg.inv(b)
    m, n = np.ceil(np.max(np.abs(corners), axis=0)).astype(int) + 2
    i,j = np.meshgrid(np.arange(-m,m+1), np.arange(-n,n+1))
    xy = (np.column_stack((i.ravel(), j.ravel())) + shift) @ b + [0, W/2]
    return xy[(np.abs(xy[:,0]) < 2) & (np.abs(xy[:,1]-W/2) < 1)]
def run(s, shape, angle, shift):
    cells = lattice(s, shape, angle, shift)
    wall_dist = np.minimum(cells[:,1], W-cells[:,1])
    # 동일한 월드 좌표에서 그 점을 포함하는 셀의 값을 읽는다.
    idx = cKDTree(cells).query(POINTS)[1]
    # 대조군은 실제 벽까지 거리를 셀 중심에서 직접 계산.
    # 실험군은 중심이 벽 안에 있는 셀을 점유 처리한 후 가장 가까운 점유 중심까지의 거리 사용.
    occ = cells[wall_dist <= 0]
    d = cKDTree(occ).query(cells)[0]
    for source, distances in [('exact_wall', wall_dist), ('occupied_centers', d)]:
        c = cost(distances)[idx]
        blocked = c >= 253
        yield [source, np.mean(np.abs(c - TRUTH)), 100*np.mean(~blocked[UNSAFE]),
               100*np.mean(blocked[~UNSAFE]), 100*np.mean(blocked != UNSAFE)]
def main():
    global R, TRUTH, UNSAFE
    rng = np.random.default_rng(SEED)
    rows = []
    for s in SCALES:
        for angle in ANGLES:
            for n, shift in enumerate(rng.random((N,2))):
                for shape in ['square','hex']:
                    for R in ((0.20, 0.22) if s == 0.20 else (0.20,)):
                        TRUTH = cost(TRUE_D)
                        UNSAFE = TRUE_D <= R
                        for row in run(s,shape,angle,shift):
                            rows.append([s,angle,n,*shift,shape,row[0],R,*row[1:]])
    header = ['s_m','angle_deg','trial','u','v','shape','source','radius_m','cost_mae',
              'false_safe_pct','false_blocked_pct','disagreement_pct']
    out = Path(__file__).resolve().parent.parent / "results" / "costmap_pilot"
    out.mkdir(parents=True, exist_ok=True)
    with (out/'trials.csv').open('w',newline='') as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)
    with (out/'summary.csv').open('w',newline='') as f:
        w = csv.writer(f)
        w.writerow([header[0],*header[5:]])
        for src in ('exact_wall','occupied_centers'):
            for s, radius in [(t,0.20) for t in SCALES] + [(0.20,0.22)]:
                for shape in ('square','hex'):
                    values = [r[-4:] for r in rows if (r[0],r[5],r[6],r[7]) == (s,shape,src,radius)]
                    assert len(values) == len(ANGLES)*N
                    result = [s,shape,src,radius,*np.mean(values,axis=0).round(5)]
                    print(*result)
                    w.writerow(result)
if __name__ == '__main__':
    main()
