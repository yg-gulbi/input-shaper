"""Millimetre, Z-up CAD. Run with Python 3.12 and cadquery-ocp-novtk 8.0.1.1.0."""
import math, logging
from pathlib import Path
from OCP.BRep import BRep_Builder
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire, BRepBuilderAPI_MakeFace
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepPrimAPI import BRepPrimAPI_MakeRevol
from OCP.GC import GC_MakeArcOfCircle
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_Writer, STEPControl_Reader, STEPControl_AsIs
from OCP.StlAPI import StlAPI_Writer
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS_Compound
from OCP.gp import gp_Pnt, gp_Dir, gp_Ax1, gp_Trsf, gp_Vec

ROOT = Path(__file__).resolve().parents[1]
BORE, R, LENGTH = 1.1, 12., 150.
AXIS = gp_Ax1(gp_Pnt(), gp_Dir(0,0,1))

def turn(profile):
    """Revolve a closed radial contour. Four numbers mean an arc via an intermediate point."""
    def p(r,z): return gp_Pnt(r,0,z)
    wire = BRepBuilderAPI_MakeWire()
    prev = p(*profile[0])
    for entry in profile[1:] + profile[:1]:
        end = p(*entry[-2:])
        if len(entry) == 4:
            arc = GC_MakeArcOfCircle(prev, p(*entry[:2]), end).Value()
            edge = BRepBuilderAPI_MakeEdge(arc)
        else:
            edge = BRepBuilderAPI_MakeEdge(prev, end)
        wire.Add(edge.Edge())
        prev = end
    face = BRepBuilderAPI_MakeFace(wire.Wire()).Face()
    return BRepPrimAPI_MakeRevol(face, AXIS).Shape()

def read_step(path):
    rd = STEPControl_Reader()
    assert rd.ReadFile(str(path)) == IFSelect_RetDone and rd.TransferRoots() == 1
    return rd.OneShape()

def check(shape, count=1):
    assert BRepCheck_Analyzer(shape).IsValid()
    it = TopExp_Explorer(shape, TopAbs_SOLID)
    n = 0
    while it.More():
        n += 1
        it.Next()
    assert n == count, (n,count)
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape,props)
    assert props.Mass()>0
    return props.Mass()

def save(name, shape, count=1):
    vol = check(shape,count)
    path = ROOT/('cad' if count==1 else 'assembly')/(name+'.step')
    wr = STEPControl_Writer()
    assert wr.Transfer(shape,STEPControl_AsIs)==IFSelect_RetDone
    assert wr.Write(str(path))==IFSelect_RetDone
    newvol = check(read_step(path),count)
    assert math.isclose(vol,newvol,rel_tol=1e-6)
    if count==1:
        assert BRepMesh_IncrementalMesh(shape,0.012,False,0.06,False).IsDone()
        stl = StlAPI_Writer()
        stl.ASCIIMode = False
        assert stl.Write(shape,str(ROOT/'print'/(name+'.stl')))
    logging.info('%s valid STEP readback solids=%d volume=%.4f mm3 STL=%s',name,count,vol,count==1)

def handle():
    coupon = read_step(ROOT/'cad/reference/rg2_grip_coupon_v1.step')
    # R1.2 lower guide, 2.2 through hole, 8 x 6 pocket for the top stopper.
    hole = turn([(0,-1),(2.3,-1),(2.3,0),(1.4514718626,.3514718626,BORE,1.2),
                 (BORE,32),(4,32),(4,37.6),(4.4,38),(4.4,39),(0,39)])
    return BRepAlgoAPI_Cut(coupon,hole).Shape()

def ball():
    # Spherical equator. Small bottom flat around the recessed knot, chamfer at the top.
    return turn([(math.sqrt(R*R-11**2),0),(R,11,1.6,11+math.sqrt(R*R-1.6**2)),
                 (BORE,22.36),(BORE,5),(3.5,5),(3.5,.3),(3.8,0)])

def cup():
    # Straight inner diameter 40. Outer R1 lip, inner R2 floor, tapered foot.
    return turn([(0,0),(27.5,0),(28,.5),(28,2.2),(27.2,3),(24.5,3),
                 (23.43933983,3.43933983,23,4.5),(23,20),
                 (22.70710678,20.70710678,22,21),(20,21),(20,5),
                 (19.41421356,3.58578644,18,3),(0,3)])

def raised(shape,z):
    tr = gp_Trsf()
    tr.SetTranslation(gp_Vec(0,0,z))
    return shape.Moved(TopLoc_Location(tr))

def assembly(h,b,c,z):
    # One reference cord with stop envelopes, not printed. Z origin at cup base.
    line = turn([(0,-9.5),(2,-9.5),(2,-6),(.5,-6),(.5,LENGTH+32),
                 (2,LENGTH+32),(2,LENGTH+35.5),(0,LENGTH+35.5)])
    shape, builder = TopoDS_Compound(), BRep_Builder()
    builder.MakeCompound(shape)
    for part in (raised(h,z+LENGTH),raised(line,z),raised(b,z-11),c):
        builder.Add(shape,part)
    return shape

if __name__=='__main__':
    logging.basicConfig(level=logging.INFO,format='%(asctime)s %(levelname)s %(message)s')
    logging.info('START mm, D_bore=%.1f D_ball=%g L=%g',2*BORE,2*R,LENGTH)
    try:
        h,b,c = handle(),ball(),cup()
        for name,part in [('rg2_handle',h),('ball_24',b),('goal_cup',c)]:
            save(name,part)
        for state,z in [('suspended',45),('seated',14)]:
            save(state,assembly(h,b,c,z),4)
    except Exception:
        logging.exception('Build failed')
        raise
    finally:
        logging.info('END')
