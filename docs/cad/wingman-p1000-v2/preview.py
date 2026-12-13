"""CAD illustrations with VTK offscreen rendering. All grey reference parts are approximate."""
import vtk
from vtk.util.numpy_support import numpy_to_vtk,numpy_to_vtkIdTypeArray
import numpy as np
from compact import *
def actor(shape,color):
    v,f=shape.tessellate(.045,.12)
    pts=vtk.vtkPoints()
    pts.SetData(numpy_to_vtk(np.asarray([p.toTuple() for p in v],float),deep=True))
    tri=vtk.vtkCellArray()
    tri.SetData(3,numpy_to_vtkIdTypeArray(np.asarray(f,dtype=np.int64).ravel(),deep=True))
    poly=vtk.vtkPolyData();poly.SetPoints(pts);poly.SetPolys(tri)
    normals=vtk.vtkPolyDataNormals();normals.SetInputData(poly);normals.SetFeatureAngle(45);normals.Update()
    mapper=vtk.vtkPolyDataMapper();mapper.SetInputData(normals.GetOutput())
    a=vtk.vtkActor();a.SetMapper(mapper)
    p=a.GetProperty();p.SetColor(*colors[color]);p.SetAmbient(.32);p.SetDiffuse(.76);p.SetSpecular(.16);p.SetSpecularPower(19);p.SetInterpolationToPhong()
    return a
def render(name,direction,focus,span,cutaway=False):
    r=vtk.vtkRenderer();w=vtk.vtkRenderWindow();w.SetOffScreenRendering(1)
    w.SetSize(1740,860);w.SetMultiSamples(4);w.AddRenderer(r)
    r.SetBackground(.935,.944,.954);r.SetBackground2(.99,.991,.994);r.GradientBackgroundOn()
    hidden={'01_coupler','02_upper','03_lower'} if cutaway else set()
    for n,s in parts.items():
        if n not in hidden:r.AddActor(actor(s,paint[n]))
    for n,(s,c) in refs.items():
        if (not cutaway and n not in ('PMP1000_proxy',)) or (cutaway and c=='board'):continue
        r.AddActor(actor(s,c))
    if not cutaway:
        # Optional infill paint in the molded index. The collar uses colored filament.
        for i in range(3):
            index=roundbox(-1.35,1.35,28,28.3,-4.6,4.6,1.3,'|Y').rotate((0,0,0),(0,1,0),-24).translate((-78+5*i,0,axis-10))
            for x in [index,index.mirror('XZ')]:r.AddActor(actor(x,'turquoise'))
        for x,y in bolts():r.AddActor(actor(Z(10,17,5,x,y),'metal'))
    cam=r.GetActiveCamera();cam.SetFocalPoint(*focus);cam.SetPosition(*(np.array(focus)+1000*np.array(direction)));cam.SetViewUp(0,0,-1);cam.ParallelProjectionOn();cam.SetParallelScale(span)
    r.ResetCameraClippingRange();w.Render()
    img=vtk.vtkWindowToImageFilter();img.SetInput(w);img.ReadFrontBufferOff();img.Update()
    writer=vtk.vtkPNGWriter();writer.SetInputConnection(img.GetOutputPort());writer.SetFileName(str(ROOT/name));writer.Write();w.Finalize()
if __name__=='__main__':
    design()
    render('compact.png',(-.55,1,-.46),(-1,0,61),77)
    render('inside.png',(-.25,1,1.45),(-11,0,77),68,True)
