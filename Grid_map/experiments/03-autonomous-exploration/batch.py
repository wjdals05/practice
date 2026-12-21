from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys


def run(pair):
    index, trial = pair
    name = f'{index+1}_{trial}'
    if Path(f'runs/{name}.npz').exists():
        return
    with open(f'logs/{name}.log','w') as log:
        result = subprocess.run([sys.executable,'explore.py',str(index),str(trial)],
                                stdout=log,stderr=subprocess.STDOUT)
    print(name, result.returncode, flush=True)
    result.check_returncode()


Path('logs').mkdir(exist_ok=True)
with ThreadPoolExecutor(4) as pool:
    list(pool.map(run, [(i,j) for j in range(1,6) for i in range(6)]))
