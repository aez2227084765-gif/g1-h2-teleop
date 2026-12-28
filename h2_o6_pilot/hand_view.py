"""Visual-only open BrainCo hands. Never used by the solver or clearance checks."""
from wrist_audit import *
from preview import Render,ui,W,H,Image
from types import SimpleNamespace

def vec(a):return ' '.join(map(str,a))

def visual():
    xml=ET.parse(H2)
    directory=H2.parent/xml.find('compiler').attrib.pop('meshdir')
    for mesh in xml.findall('asset/mesh'):
        mesh.set('file',str(directory/mesh.get('file')))
    for side,sign in zip(SIDES,[-1,1]):
        wrist=xml.find(f".//body[@name='{side}_wrist_yaw_link']")
        for g in wrist.findall('geom'):g.set('rgba','0 0 0 0')
        def geom(name,**kw):
            ET.SubElement(wrist,'geom',name=side+'_'+name,contype='0',conaffinity='0',density='0',group='1',**kw)
        geom('adapter',type='cylinder',fromto='-.013 0 0 .058 0 0',size='.033')
        path=assets/f'brainco_hand/brainco_{side}.urdf'
        hand=ET.parse(path)
        # Hypothesis: fingers along wrist X, palms forward at recorded baseline.
        mount=np.eye(4)
        mount[:3,:3]=[[0,0,1],[sign,0,0],[0,sign,0]]
        mount[0,3]=.058
        frames={side+'_base_link':mount}
        for j in hand.findall('joint'):
            child=j.find('child').get('link')
            if child not in frames:
                frames[child]=frames[j.find('parent').get('link')]@origin(j)
                if "thumb" in child and j.get("type")!="fixed":
                    angle=.60 if "metacarpal" in child else .42  # visual hypothesis only
                    axis=np.fromstring(j.find("axis").get("xyz"),sep=" ")
                    frames[child][:3,:3]=frames[child][:3,:3]@rotation(axis,angle)
        for link in hand.findall('link'):
            name=link.get('name')
            for v in link.findall('visual'):
                mesh=v.find('geometry/mesh')
                if mesh is None:continue
                T=frames[name]@origin(v)
                quat=np.empty(4)
                mj.mju_mat2Quat(quat,T[:3,:3].flatten())
                ET.SubElement(xml.find('asset'),'mesh',name=name,file=str(path.parent/mesh.get('filename')))
                geom(name,type='mesh',mesh=name,pos=vec(T[:3,3]),quat=vec(quat))
    m=mj.MjModel.from_xml_string(ET.tostring(xml.getroot(),encoding='unicode'))
    return SimpleNamespace(m=m,d=mj.MjData(m))

def sync(model,h):
    assert model.m.nq==h.m.nq
    model.d.qpos[:]=h.d.qpos
    for axis,val in [('pitch',.8346),('yaw',.2037)]:
        model.d.joint('head_'+axis+'_joint').qpos[0]=val
    mj.mj_forward(model.m,model.d)

def view(model):
    r=Render(model,True)
    for i in range(model.m.ngeom):
        name=model.m.geom(i).name.lower()
        if name:
            dark=any(k in name for k in ('base_link','adapter','distal','tip'))
            model.m.geom_rgba[i,:3]=[.15,.16,.19] if dark else [.73,.74,.75]
    r.cam.distance=1.50
    r.cam.elevation=-10
    r.cam.lookat[:]=model.d.body('torso_link').xpos+[0,0,.135]
    return r

def still():
    p=Pair()
    a,l=load_baseline(baseline)
    set_body(p,l)
    p.h.set(a)
    v=visual()
    sync(v,p.h)
    sync(p.h,p.h)
    im=Image.new('RGB',(2*W+2,H+130),ui.BG)
    for i,(m,title) in enumerate([(p.h,'原模型 · 腕与固定手型一体'),(v,'BrainCo V2 · 假设安装角与张开手型')]):
        r=view(m)
        x=i*(W+2)
        ui.put(im,x+18,26,title,19,ui.TEXT,True)
        im.paste(r.frame(180),(x,52))
        r.close()
    ui.put(im,18,H+76,'同一组 H2 实测腰腿、双臂中位角   /   正面视角   /   青色为机器人左臂',17,ui.MINT,True)
    ui.put(im,18,H+107,'头部来自较早的预检。掌根偏移、转角与手指姿势均未标定。仅供视觉核对，不能用来判断碰撞。',16,ui.AMBER)
    im.save(ROOT.parent/'02_视频和截图/H2_手腕对照.png')

if __name__=='__main__':still()
