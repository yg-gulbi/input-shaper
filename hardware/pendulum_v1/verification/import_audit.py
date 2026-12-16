"""Count exact duplicate input triangles before loading the Blender illustration."""
from pathlib import Path
import numpy as np
import sys
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(Path.home()/'workspace/rg2_scraper_v1'))
from verify_geometry import read_stl
sources=list((root/'print').glob('*.stl'))+list(Path(sys.argv[1]).glob('*_half.stl'))
sources.append(root.parents[2]/'ws_dsr/src/onrobot-ros2/onrobot_rg_description/meshes/rg2/visual/inner_finger.stl')
for src in sources:
    geometry=read_stl(src)
    _, idx=np.unique(geometry.reshape(-1,3),axis=0,return_inverse=True)
    triangles=np.sort(idx.reshape(-1,3),axis=1)
    copies=len(triangles)-len(np.unique(triangles,axis=0))
    print(src.name,'faces',len(triangles),'duplicates',copies)
    if src.name!='inner_finger.stl':
        assert copies==0
