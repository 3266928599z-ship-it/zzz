"""Offline visual proxy in mm. Requires gmsh 4.13.1."""
import gmsh as g
from pathlib import Path
import os
os.chdir(Path(__file__).resolve().parent)
g.initialize()
g.option.setNumber('General.Terminal',0)
o=g.model.occ
x,y=-0.065,-0.103
plate=o.addCylinder(0,0,0,0,0,10,32)
pieces=[o.addCylinder(x,y,10,0,0,26,16),o.addCone(x,y,36,0,0,14,16,6),o.addCylinder(x,y,50,0,0,180,6),o.addCone(x,y,230,0,0,20,6,0)]
o.fuse([(3,plate)],[(3,p) for p in pieces])
o.synchronize()
g.write('TCP250.step')
g.clear()
o.importShapes('TCP250.step')
o.synchronize()
assert len(g.model.getEntities(3))==1
points=[list(g.model.getValue(0,t,[])) for _,t in g.model.getEntities(0)]
tip=max(points,key=lambda p:p[2])
assert max(abs(a-b) for a,b in zip(tip,[x,y,250]))<1e-6
assert abs(min(p[2] for p in points))<1e-6
print(tip)
g.option.setNumber('Mesh.MeshSizeMax',3)
g.option.setNumber('Mesh.MeshSizeMin',1.2)
g.option.setNumber('Mesh.Binary',1)
g.model.mesh.generate(2)
g.write('TCP250.stl')
g.finalize()
