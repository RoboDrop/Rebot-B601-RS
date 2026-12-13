from build import *
import tempfile,vtk
def actor(shape,color):
    with tempfile.TemporaryDirectory() as tmp:
        file=str(Path(tmp)/'part.stl')
        shape.exportStl(file,tolerance=.04,angularTolerance=.13,relative=False,parallel=False)
        reader=vtk.vtkSTLReader();reader.SetFileName(file);reader.Update()
        poly=reader.GetOutput()
    normals=vtk.vtkPolyDataNormals();normals.SetInputData(poly);normals.SetFeatureAngle(45);normals.Update()
    mapper=vtk.vtkPolyDataMapper();mapper.SetInputData(normals.GetOutput())
    a=vtk.vtkActor();a.SetMapper(mapper)
    p=a.GetProperty();p.SetColor(*colors[color]);p.SetAmbient(.32);p.SetDiffuse(.76);p.SetSpecular(.16);p.SetSpecularPower(19);p.SetInterpolationToPhong()
    return a
def render(name,direction,focus,span,cutaway=False):
    r=vtk.vtkRenderer();w=vtk.vtkRenderWindow();w.SetOffScreenRendering(1)
    w.SetSize(1480,810);w.SetMultiSamples(4);w.AddRenderer(r)
    r.SetBackground(.935,.944,.954);r.SetBackground2(.99,.991,.994);r.GradientBackgroundOn()
    hidden={'01_flange','02_neck','03_deck','12_guard'} if cutaway else set()
    for n,s in parts.items():
        if n not in hidden:r.AddActor(actor(s,paint[n]))
    for n,(s,c) in refs.items():
        if cutaway and n.startswith('M4'):continue
        r.AddActor(actor(s,c))
    if not cutaway:
        for x,y in bolts():r.AddActor(actor(Z(10,17,5,x,y).cut(Z(16,19,2.7,x,y)),'metal'))
        for x,y in covers+mounts+caseboard:
            r.AddActor(actor(Z(49.25,51,2.9,x,y).cut(Z(48,50.5,1.2,x,y)),'metal'))
        for x in [-61,-55,-49]:
            r.AddActor(actor(box(x-1.36,x+1.36,43.02,43.2,77.1,94.9,1.25,'|Y').rotate((x,0,86),(x,1,86),-26),'aqua'))
    cam=r.GetActiveCamera();cam.SetFocalPoint(*focus);cam.SetPosition(*(np.array(focus)+1000*np.array(direction)));cam.SetViewUp(0,0,-1);cam.ParallelProjectionOn();cam.SetParallelScale(span)
    r.ResetCameraClippingRange();w.Render()
    img=vtk.vtkWindowToImageFilter();img.SetInput(w);img.ReadFrontBufferOff();img.Update()
    writer=vtk.vtkPNGWriter();writer.SetInputConnection(img.GetOutputPort());writer.SetFileName(str(ROOT/name));writer.Write();w.Finalize()

if __name__=='__main__':
    design()
    render('assembly.png',(-.46,1,-.43),(3,-4,74),102)
    render('mechanism.png',(.51,1,.36),(8,0,90),97,True)

def detail():
    design()
    # Remove the opaque back wall visually to expose both guide rods and motors.
    parts['08_drive_cage']=parts['08_drive_cage'].cut(B(52,141,-52,-42.01,52,122))
    for k in [n for n in parts if n.startswith(('11_', '04_', '05_'))]:del parts[k]
    for k in [n for n in refs if n.startswith(('stud_', 'perfboard_','nozzle','E_sleeve'))]:del refs[k]
    refs['fixed_handle']=(refs['fixed_handle'][0].cut(B(-150,-34,-20,65,43,145)),'grip')
    render('drives.png',(-.34,-1,.28),(60,-8,88),66,True)
if __name__=='__main__':detail()

def cradle():
    design()
    for k in list(parts):del parts[k]
    for k in list(refs):
        if k not in ('fixed_handle','P_button','E_button','E_sleeve','nozzle'):del refs[k]
    parts['B_handle_datum']=tests['B_handle_datum']
    paint['B_handle_datum']='aqua'
    for k in ['E_button','P_button']:refs[k]=(refs[k][0],'amber')
    # Turn the bench fixture base down, hook towards the bed.
    for k in parts:parts[k]=parts[k].rotate((0,19,87),(1,19,87),180)
    for k,(s,c) in refs.items():refs[k]=(s.rotate((0,19,87),(1,19,87),180),c)
    render('check_donor.png',(.60,1,-.5),(-16,19,97),84,True)
if __name__=='__main__':cradle()
