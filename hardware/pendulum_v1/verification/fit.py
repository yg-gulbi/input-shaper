"""Check exact STEP solids and compare both grip pockets with the local RG2 mesh."""
import sys, logging
from pathlib import Path
import numpy as np
from shapely import affinity
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'cad'),str(Path.home()/'workspace/rg2_scraper_v1')]
from build import read_step, check, raised
from finger_fit import span_hull, read_stl, project_floor

def overlap(a,b):
    op = BRepAlgoAPI_Common(a,b)
    assert op.IsDone()
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(op.Shape(),props)
    return abs(props.Mass())

def test():
    h,b,c = [read_step(ROOT/'cad'/f'{name}.step') for name in ['rg2_handle','ball_24','goal_cup']]
    for f in ['suspended','seated']:
        group = read_step(ROOT/'assembly'/f'{f}.step')
        check(group,4)
        it, parts = TopExp_Explorer(group,TopAbs_SOLID), []
        while it.More():
            parts.append(it.Current())
            it.Next()
        for i,a in enumerate(parts):
            for j in range(i):
                common = overlap(a,parts[j])
                print(f'{f} solids {i} and {j}, overlap={common:.9f} mm3')
                assert common < 1e-5
    # A vertical insertion of the actual ball from z=45 to z=14.
    for z in range(45,13,-1):
        assert overlap(c,raised(b,z-11)) < 1e-5, z
    print('PASS centerline insertion, 32 poses in 1 mm steps, ball center z=45 to z=14')
    from OCP.gp import gp_Vec, gp_Trsf
    from OCP.TopLoc import TopLoc_Location
    for x in [7.9, 8.1]:
        tr=gp_Trsf()
        tr.SetTranslation(gp_Vec(x,0,10))
        vol=overlap(c,b.Moved(TopLoc_Location(tr)))
        print(f'cup rim z=21, offset={x}, penetration volume={vol:.5f} mm3')
        assert (vol < 1e-6) == (x < 8)
    source=ROOT.parents[2]/'ws_dsr/src/onrobot-ros2/onrobot_rg_description/meshes/rg2/visual/inner_finger.stl'
    mesh=read_stl(ROOT/'print/rg2_handle.stl')
    finger=read_stl(source)*1000.
    face_y=finger[:,:,1].max()
    pad=finger[np.isclose(finger[:,:,1],face_y,atol=.0003)]
    x=(pad[:,0].min()+pad[:,0].max())/2
    tip=finger[:,:,2].max()
    print('RG2 model',source,'center, face, tip mm',x,face_y,tip)
    finger[:,:,0]-=x
    finger[:,:,1]=9.8+face_y-finger[:,:,1]
    finger[:,:,2]=4+tip-finger[:,:,2]
    zone=span_hull(finger,11)
    for side in [1,-1]:
        floor=project_floor(mesh,side*9.8)
        jaw=affinity.scale(zone,xfact=side,yfact=1,origin=(0,0))
        assert floor.contains(jaw)
        print('Seated RG2 side',side, 'min perimeter gap mm',floor.boundary.distance(jaw))
        for angle in [1,2]:
            print('angle deg',angle,'projection seated',floor.contains(affinity.rotate(jaw,angle,origin=(0,18.9))))
    print('PASS static nominal fit only. No claim for approach, tolerance, cord knots, material or motion.')

if __name__=='__main__':
    test()
