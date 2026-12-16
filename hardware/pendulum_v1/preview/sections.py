"""Make half sections for CAD illustration only, outside the print directory."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'cad'))
from build import ROOT, read_step, check, gp_Pnt, BRepAlgoAPI_Cut, BRepMesh_IncrementalMesh, StlAPI_Writer
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
block=BRepPrimAPI_MakeBox(gp_Pnt(-50,-50,-10),100,50,90).Shape()
for part in ('ball_24','goal_cup'):
    obj=BRepAlgoAPI_Cut(read_step(ROOT/'cad'/(part+'.step')),block).Shape()
    print(part,check(obj),'mm3 in section')
    assert BRepMesh_IncrementalMesh(obj,0.012,False,.06,False).IsDone()
    stl=StlAPI_Writer()
    stl.ASCIIMode=False
    assert stl.Write(obj,str(Path(sys.argv[1])/(part+'_half.stl')))
