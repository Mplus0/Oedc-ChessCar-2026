"""离屏读取 STEP 并渲染 V3 装配与贴壁棋子。"""
from pathlib import Path
from functools import lru_cache
import cadquery as cq
import vtk
import numpy as np
from vtk.util.numpy_support import vtk_to_numpy
from p1_pusher.build_p1_pusher import VARIANTS
from p5_camera.two_post import MOVING

CAD=Path(__file__).resolve().parent

@lru_cache(maxsize=2)
def read_parts(source):
    return tuple(cq.Assembly.load(str(source)))

def render(source, target, top=False, pieces=None, detail=None):
    scene=vtk.vtkRenderer()
    scene.SetBackground(.94,.96,.98)
    scene.SetBackground2(1,1,1)
    scene.GradientBackgroundOn()
    window=vtk.vtkRenderWindow()
    window.SetOffScreenRendering(True)
    window.SetSize(1800,1500)
    window.SetMultiSamples(4)
    window.AddRenderer(scene)
    parts=list(read_parts(source))
    if detail in ('pitch','far'):
        pivot=next(s.moved(loc).BoundingBox().center for s,n,loc,_ in parts
                   if n.endswith('/P5_camera/unit_18'))
        tilting={f'unit_{i}' for i in MOVING}
    if pieces:
        parts.extend(part for part in cq.Assembly.load(str(pieces))
                     if part[1].split('/')[-1].startswith('piece_'))
    points=[]
    for shape,name,loc,color in parts:
        if name.endswith('/ground'):
            continue
        if detail in ('tray','release','bottom'):
            label=name.split('/')[-1]
            if detail=='tray' and label not in ('tray','battery','strap_0','strap_1'):
                continue
            if detail=='release' and label.startswith('lock_'):
                continue
        if detail=='camera' and '/P5_' not in name:
            continue
        if detail and detail not in ('pitch','far','tray','release','bottom') and '/stack/' not in name:
            continue
        if detail=='middle' and ('/P5_' in name or name.endswith(('/SSD','/Jetson_PCB')) or shape.moved(loc).BoundingBox().zmin>=88-1e-5):
            continue
        mapper=vtk.vtkPolyDataMapper()
        placed=shape.moved(loc)
        if detail=='release' and label in ('tray','battery','strap_0','strap_1'):
            placed=placed.translate((0,5.5,-55))
        if detail in ('pitch','far') and name.split('/')[-1] in tilting:
            placed=placed.rotate(pivot,pivot+cq.Vector(0,1,0),45 if detail=='pitch' else -20)
        mapper.SetInputData(placed.toVtkPolyData(.08,.15))
        points.append(vtk_to_numpy(mapper.GetInput().GetPoints().GetData()))
        mapper.ScalarVisibilityOff()
        actor=vtk.vtkActor()
        actor.SetMapper(mapper)
        prop=actor.GetProperty()
        prop.SetColor(*(color.toTuple()[:3] if color else (.65,.7,.76)))
        prop.SetAmbient(.28)
        prop.SetDiffuse(.78)
        prop.SetSpecular(.14)
        prop.SetSpecularPower(24)
        scene.AddActor(actor)
    lights=vtk.vtkLightKit()
    lights.AddLightsToRenderer(scene)
    camera=scene.GetActiveCamera()
    camera.ParallelProjectionOn()
    camera.SetPosition(*((0,0,1) if top else (.8,-1.3,1.05)))
    camera.SetViewUp(*((0,1,0) if top else (0,0,1)))
    if detail in ('pitch','far'):
        camera.SetPosition(.12,-1,.22)
    if detail=='bottom':
        camera.SetPosition(0,0,-1)
        camera.SetViewUp(1,0,0)
    if detail=='tray':
        camera.SetPosition(1.15,-.55,.85)
    if detail=='release':
        camera.SetPosition(1,-.45,.28)
    if detail=='side':
        camera.SetPosition(0,-1,.06)
    if detail=='rear':
        camera.SetPosition(-1.15,1.4,1.0)
    if detail=='camera':
        camera.SetPosition(1.5,-.9,.52)
    scene.ResetCamera()
    # 按实际投影居中，避免高云台使深铲在轴测图下沿被裁掉。
    camera.OrthogonalizeViewUp()
    up=np.array(camera.GetViewUp())
    right=np.cross(camera.GetDirectionOfProjection(),up)
    basis=np.stack((right,up))
    xy=(np.vstack(points)-camera.GetFocalPoint()) @ basis.T
    shift=(xy.max(axis=0)+xy.min(axis=0)) @ basis/2
    camera.SetPosition(*(camera.GetPosition()+shift))
    camera.SetFocalPoint(*(camera.GetFocalPoint()+shift))
    w,h=np.ptp(xy,axis=0)
    camera.SetParallelScale(.55*max(h,w*1500/1800))
    scene.ResetCameraClippingRange()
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

if __name__=='__main__':
    for code in VARIANTS:
        folder=CAD/'p1_pusher'
        render(folder/'step'/f'{code}_on_P2_preview.step',folder/f'{code}.png')
    for top in (False,True):
        folder=CAD/'assembly'
        render(folder/'step'/'P1E_full.step',folder/('top.png' if top else 'assembly.png'),top)
    render(folder/'step'/'P1E_full.step',folder/'four.png',top=True,
           pieces=CAD/'p1_pusher'/'step'/'P1E_on_P2_preview.step')
    for view in ('side','middle','rear','camera'):
        render(folder/'step'/'P1E_full.step',folder/(view+'.png'),
               top=view=='middle',detail=view)

    render(folder/'step'/'P1E_full.step',folder/'pitch.png',detail='pitch',
           pieces=CAD/'p1_pusher'/'step'/'P1E_on_P2_preview.step')

    render(folder/'step'/'P1E_full.step',folder/'far.png',detail='far')
    from p5_camera.compare import draw
    draw(read_parts(folder/'step'/'P1E_full.step'),read_parts(CAD/'p1_pusher/step/P1E_on_P2_preview.step'),folder/'near.png')

    for view in ('bottom','tray','release'):
        render(CAD/'p2_chassis/step/P2_assembly_preview.step',folder/(view+'.png'),detail=view)
