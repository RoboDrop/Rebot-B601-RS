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
        if (not cutaway and n not in ('E_collar','cone')) or (cutaway and c=='board'):continue
        r.AddActor(actor(s,c))
    if not cutaway:
        # Optional painted index, and visible fixing heads.
        for t in index():
            r.AddActor(actor(down(t.intersect(B(-58,-23,46,46.24,-25,0))),'turquoise'))
        for x,y in fasteners(px):
            r.AddActor(actor(down(Z(-38,-36,3.1,x,y).cut(Z(-39,-37,1.4,x,y))),'slate'))
        for x,y in bolts():r.AddActor(actor(Z(10,17,5,x,y),'metal'))
    cam=r.GetActiveCamera();cam.SetFocalPoint(*focus);cam.SetPosition(*(np.array(focus)+1000*np.array(direction)));cam.SetViewUp(0,0,-1);cam.ParallelProjectionOn();cam.SetParallelScale(span)
    r.ResetCameraClippingRange();w.Render()
    img=vtk.vtkWindowToImageFilter();img.SetInput(w);img.ReadFrontBufferOff();img.Update()
    writer=vtk.vtkPNGWriter();writer.SetInputConnection(img.GetOutputPort());writer.SetFileName(str(ROOT/name));writer.Write();w.Finalize()
if __name__=='__main__':
    design()
    render('compact.png',(-.54,1,-.55),(26,0,69),101)
    render('inside.png',(.50,1,.33),(19,0,79),86,True)
