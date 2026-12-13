"""CAD illustrations with VTK offscreen rendering. All grey reference parts are approximate."""
import vtk
from vtk.util.numpy_support import numpy_to_vtk,numpy_to_vtkIdTypeArray
import numpy as np
from build import *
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
    w.SetSize(1800,830 if not cutaway else 990);w.SetMultiSamples(4);w.AddRenderer(r)
    r.SetBackground(.955,.97,.985)
    for key,obj in parts.items():
        if key.startswith('gauge') or (cutaway and key=='10_board_tray'):continue
        r.AddActor(actor(obj,category(key)))
    for key,(obj,color) in refs.items():
        if color=='tip' or (cutaway and color=='board'):continue
        r.AddActor(actor(obj,color))
    for x,y in boltholes():r.AddActor(actor(cz(5,10,17,x,y),'motor'))
    for i in D['clamp_stations_from_button']:
        for y in (-22,22):
            r.AddActor(actor(cz(2,z-18,z+17,x0-i,y).fuse(cz(3.7,z+17,z+21,x0-i,y)),'metal'))
    cam=r.GetActiveCamera();cam.SetFocalPoint(*focus);cam.SetPosition(*(np.array(focus)+1000*np.array(direction)));cam.SetViewUp(0,0,-1);cam.ParallelProjectionOn();cam.SetParallelScale(span)
    r.ResetCameraClippingRange();w.Render()
    img=vtk.vtkWindowToImageFilter();img.SetInput(w);img.ReadFrontBufferOff();img.Update()
    writer=vtk.vtkPNGWriter();writer.SetInputConnection(img.GetOutputPort());writer.SetFileName(str(ROOT/name));writer.Write();w.Finalize()
if __name__=='__main__':
    design()
    render('overview.png',(.42,1,-.54),(-21,0,67),104)
    render('drive.png',(-.19,1,.17),(54,0,66),65,True)
