"""双柱前倾近场模拟，假设水平视场 100°、16:9、无畸变。"""
from math import atan, degrees, radians, tan, sin, cos
import vtk
from p5_camera.two_post import MOVING
import cadquery as cq

def draw(parts,pieces,target):
    scene=vtk.vtkRenderer()
    scene.SetBackground(.85,.88,.9)
    window=vtk.vtkRenderWindow()
    window.SetOffScreenRendering(True)
    window.SetSize(1280,720)
    window.AddRenderer(scene)
    pivot=next(s.moved(loc).BoundingBox().center for s,n,loc,_ in parts
               if n.endswith('/P5_camera/unit_18'))
    for s,n,loc,color in (*parts,*(v for v in pieces if '/piece_' in v[1])):
        obj=s.moved(loc)
        if '/P5_camera/unit_' in n and int(n.split('_')[-1]) in MOVING:
            obj=obj.rotate(pivot,pivot+cq.Vector(0,1,0),45)
        if n.endswith('/P5_camera/unit_13'):
            eye=min((e.arcCenter().toTuple() for e in obj.Edges()
                     if e.geomType()=='CIRCLE' and abs(e.radius()-7)<1e-5),key=lambda v:v[2])
        mapper=vtk.vtkPolyDataMapper()
        mapper.SetInputData(obj.toVtkPolyData(.08,.15))
        mapper.ScalarVisibilityOff()
        actor=vtk.vtkActor()
        actor.SetMapper(mapper)
        actor.GetProperty().SetColor(*(color.toTuple()[:3] if color else (.5,.5,.5)))
        actor.GetProperty().SetAmbient(.34)
        scene.AddActor(actor)
    camera=scene.GetActiveCamera()
    camera.SetPosition(*eye)
    a=radians(74.012)
    camera.SetFocalPoint(eye[0]+cos(a),eye[1],eye[2]-sin(a))
    camera.SetViewUp(sin(a),0,cos(a))
    camera.SetViewAngle(degrees(2*atan(tan(radians(50))*9/16)))
    camera.SetClippingRange(.2,5000)
    window.Render()
    grab=vtk.vtkWindowToImageFilter()
    grab.SetInput(window)
    grab.Update()
    writer=vtk.vtkPNGWriter()
    writer.SetFileName(str(target))
    writer.SetInputConnection(grab.GetOutputPort())
    writer.Write()
    window.Finalize()
    print(target)
