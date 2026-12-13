import json
from pathlib import Path
from kinematics import inverse, top_down, forward
import numpy as np
layout=json.loads((Path(__file__).resolve().parents[1]/'config/layout.json').read_text())
count=0
for fruit, points in layout.items():
    for name, xyz in points.items():
        target=top_down(*xyz)
        solutions=inverse(target)
        assert solutions, (fruit,name)
        assert all(np.allclose(forward(q),target,atol=1e-7,rtol=0) for q in solutions)
        print(f'{fruit:14} {name:10} {len(solutions)} solutions')
        count+=1
print(f'{count}/{count} reachable targets (kinematics only)')
