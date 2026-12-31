"""Concept layout only. Dimensions in mm, tabletop centre at the origin."""
import gmsh
gmsh.initialize()
gmsh.option.setNumber("General.Terminal",0)
occ=gmsh.model.occ
from pathlib import Path
L,W,H,T=1600,1000,800,30
mount=(-550,0)
parts=[]
def box(x,y,z,a,b,h):
    parts.append(occ.addBox(x-a/2,y-b/2,z,a,b,h))
holes=[(x,y) for x in range(-750,751,100) for y in range(-450,451,100)
       if abs(x-mount[0])>180 or abs(y-mount[1])>180]
top=occ.addBox(-L/2,-W/2,-T,L,W,T)
cutters=[(3,occ.addCylinder(x,y,-T-1,0,0,T+2,8)) for x,y in holes]
result,_=occ.cut([(3,top)],cutters)
assert len(result)==1
parts.append(result[0][1])
box(*mount,0,360,360,20)
a,b=L/2-100,W/2-100
for i in (-1,1):
    for j in (-1,1):
        box(i*a,j*b,-H,140,140,15)
        box(i*a,j*b,15-H,90,90,H-15-T)
    for z,h in [(-T-100,100),(150-H,60)]:
        box(0,i*b,z,2*a-90,60,h)
        box(i*a,0,z,60,2*b-90,h)
for x in (mount[0],0,500):
    box(x,0,-T-100,60,2*b-60,100)
occ.synchronize()
out=Path(__file__).with_name('WeldingTable.step')
gmsh.write(str(out))
gmsh.clear()
occ.importShapes(str(out))
occ.synchronize()
solids=gmsh.model.getEntities(3)
assert len(solids)==len(parts)
assert all(occ.getMass(3,t)>0 for _,t in solids)
assert sum(gmsh.model.getType(2,t)=="Cylinder" for _,t in gmsh.model.getEntities(2))==len(holes)
print(len(parts),len(holes),gmsh.model.getBoundingBox(-1,-1),gmsh.__version__)
gmsh.finalize()
