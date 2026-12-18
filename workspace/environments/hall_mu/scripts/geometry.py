"""Small deterministic mesh/MJCF helpers for the hall; no modelling dependencies."""
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np

ROOT=Path(__file__).resolve().parents[1]


def vec(v):return ' '.join(f'{float(x):.8g}' for x in v)


def write_xml(path,root):
    ET.indent(root);ET.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)


def write_obj(path,vertices,faces,uv=None,normals=None):
    with path.open('w') as f:
        f.write('# Deterministic procedural geometry for Hall MU. See component provenance.\n')
        for v in vertices:f.write('v '+vec(v)+'\n')
        if uv is not None:
            for v in uv:f.write('vt '+vec(v)+'\n')
        if normals is not None:
            for v in normals:f.write('vn '+vec(v)+'\n')
        for face in faces:
            tokens=[]
            for i in face:
                n=i+1;tokens.append(f'{n}/{n}/{n}' if normals is not None and uv is not None else f'{n}/{n}' if uv is not None else f'{n}//{n}' if normals is not None else str(n))
            f.write('f '+' '.join(tokens)+'\n')


def rounded_box(path,dimensions,radius,n=8):
    d=np.array(dimensions,float)/2;r=min(radius,float(d.min())*.95);inner=d-r;vertices=[];faces=[];uv=[];normals=[]
    bases=[([1,0,0],[0,1,0],[0,0,1]),([-1,0,0],[0,-1,0],[0,0,1]),
           ([0,1,0],[-1,0,0],[0,0,1]),([0,-1,0],[1,0,0],[0,0,1]),
           ([0,0,1],[1,0,0],[0,1,0]),([0,0,-1],[-1,0,0],[0,1,0])]
    for normal,u,v in bases:
        normal,u,v=map(np.array,(normal,u,v));axis=np.argmax(abs(normal));du=float(abs(u)@d);dv=float(abs(v)@d);start=len(vertices)
        for j in range(n+1):
            for i in range(n+1):
                point=normal*d[axis]+u*du*(2*i/n-1)+v*dv*(2*j/n-1);clamped=np.clip(point,-inner,inner);delta=point-clamped;direction=delta/np.linalg.norm(delta)
                vertices.append(clamped+direction*r);normals.append(direction);uv.append([i/n,j/n])
        for j in range(n):
            for i in range(n):
                a=start+j*(n+1)+i;faces.extend([(a,a+1,a+n+2),(a,a+n+2,a+n+1)])
    write_obj(path,vertices,faces,uv,normals)


def chair_shell(path):
    # Forward is local +X. Seat sweeps continuously into a curved back.
    vertices=[];uv=[];faces=[];N,M=22,18
    for side in [0,1]:
        for j in range(N+1):
            t=j/N
            if t<=.45:x=.25-(t/.45)*.48;z=.44+.025*(1-t/.45)**2
            elif t<.57:
                theta=(t-.45)/.12*math.pi/2;x=-.23-.075*math.sin(theta);z=.44+.075*(1-math.cos(theta))
            else:s=(t-.57)/.43;x=-.305-.05*s;z=.515+.34*s
            width=.235*(.96+.09*math.sin(t*math.pi))
            for i in range(M+1):
                across=2*i/M-1;zz=z+.043*abs(across)**3*(1-t*.5);xx=x-.035*across**2*max(0,t-.45)
                vertices.append([xx+(side*.009 if t>.48 else 0),across*width,zz-side*.009]);uv.append([i/M,t])
    count=(N+1)*(M+1)
    for side in [0,1]:
        start=side*count
        for j in range(N):
            for i in range(M):
                a=start+j*(M+1)+i;pair=[(a,a+1,a+M+2),(a,a+M+2,a+M+1)]
                faces.extend(pair if side==0 else [tuple(reversed(x)) for x in pair])
    perimeter=list(range(M+1))+[j*(M+1)+M for j in range(1,N+1)]+list(range(N*(M+1)+M-1,N*(M+1)-1,-1))+[j*(M+1) for j in range(N-1,0,-1)]
    for i,a in enumerate(perimeter):b=perimeter[(i+1)%len(perimeter)];faces.extend([(a,a+count,b+count),(a,b+count,b)])
    write_obj(path,vertices,faces,uv)


def tub_lounge(path,width,piping=False,*,height_scale=1.0):
    """Continuous flared upholstered tub, local seating direction +Y (N040)."""
    a=width/2-.11;r=min(.24,a*.65);points=[]
    points.extend([[-a,y] for y in np.linspace(.29,-.15,10)])
    points.extend([[-a+r+r*math.cos(t),-.15+r*math.sin(t)] for t in np.linspace(math.pi,1.5*math.pi,12)[1:]])
    points.extend([[x,-.15-r] for x in np.linspace(-a+r,a-r,26)[1:]])
    points.extend([[a-r+r*math.cos(t),-.15+r*math.sin(t)] for t in np.linspace(-math.pi/2,0,12)[1:]])
    points.extend([[a,y] for y in np.linspace(-.15,.29,10)[1:]])
    points=np.array(points);tangent=np.gradient(points,axis=0);n=np.column_stack([tangent[:,1],-tangent[:,0]]);n/=np.linalg.norm(n,axis=1)[:,None]
    verts=[];uv=[];faces=[];arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))]
    M=6 if piping else 24
    for i,(p,out) in enumerate(zip(points,n)):
        height=.77-.09*max(0,(p[1]+.05)/.34)
        if piping:
            for j in range(M):
                t=math.tau*j/M;v=p+out*(.08+.0035*math.cos(t));verts.append([*v,height-.025+.0035*math.sin(t)]);uv.append([arc[i],j/M])
        else:
            from scipy.interpolate import CubicSpline
            profile=np.array([(.07,.06),(.115,.30),(.10,height-.055),(.06,height),(-.02,height+.007),(-.075,height-.03),(-.105,.46),(-.075,.15)])
            curve=CubicSpline(np.arange(9),np.vstack([profile,profile[0]]),bc_type='periodic')(np.linspace(0,8,M,endpoint=False))
            for j,(offset,zz) in enumerate(curve):
                v=p+out*offset;verts.append([*v,zz]);uv.append([arc[i]/1.8,j/M])
    for i in range(len(points)-1):
        for j in range(M):
            k=(j+1)%M;a0=i*M+j;b0=i*M+k;c0=(i+1)*M+k;d0=(i+1)*M+j;faces.extend([(a0,b0,c0),(a0,c0,d0)])
    for end in [0,len(points)-1]:
        for j in range(1,M-1):f=(end*M,end*M+j,end*M+j+1);faces.append(tuple(reversed(f)) if end==0 else f)
    # This sweep's (path, profile) parameterization points inward. Back-face
    # culling made the rear transparent, exposing the seat as a second seat.
    # Reverse the complete closed mesh, including its end caps.
    write_obj(path,[(x,y,z*height_scale) for x,y,z in verts],[tuple(reversed(f)) for f in faces],uv)


def mapped_box(path,dimensions,tile=None):
    d=np.array(dimensions,float)/2;vertices=[];faces=[];uv=[];normals=[]
    bases=[([1,0,0],[0,1,0],[0,0,1]),([-1,0,0],[0,-1,0],[0,0,1]),([0,1,0],[-1,0,0],[0,0,1]),
           ([0,-1,0],[1,0,0],[0,0,1]),([0,0,1],[1,0,0],[0,1,0]),([0,0,-1],[-1,0,0],[0,1,0])]
    for normal,u,v in bases:
        normal,u,v=map(np.array,(normal,u,v));axis=np.argmax(abs(normal));du=float(abs(u)@d);dv=float(abs(v)@d);start=len(vertices)
        vertices.extend([normal*d[axis]-u*du-v*dv,normal*d[axis]+u*du-v*dv,normal*d[axis]+u*du+v*dv,normal*d[axis]-u*du+v*dv])
        uu,vv=(2*du/tile[0],2*dv/tile[1]) if tile else (1,1);uv.extend([[0,0],[uu,0],[uu,vv],[0,vv]]);normals.extend([normal]*4)
        faces.extend([(start,start+1,start+2),(start,start+2,start+3)])
    write_obj(path,vertices,faces,uv,normals)


class Scene:
    def __init__(self):
        self.asset=ET.Element('asset');self.modules={};self.meshes={};self.manifest=[];self.counter=0;self.collision_parents={}
        self.object_instances={}
        (ROOT/'assets/meshes').mkdir(parents=True,exist_ok=True)
        (ROOT/'assets/objects').mkdir(parents=True,exist_ok=True)

    def world(self,module):
        if module not in self.modules:self.modules[module]=ET.Element('worldbody')
        return self.modules[module]

    def mesh(self,name,create):
        if name not in self.meshes:
            path=ROOT/'assets/meshes'/(name+'.obj');create(path);ET.SubElement(self.asset,'mesh',name='hm_'+name,file='meshes/'+path.name)
            self.meshes[name]=path
        return 'hm_'+name

    def body(self,module,name,pos=(0,0,0),yaw=0):
        return ET.SubElement(self.world(module),'body',name='hm_'+name,pos=vec(pos),euler=f'0 0 {yaw:.8g}')

    def object_body(self,asset_type,instance_id,pos=(0,0,0),yaw=0):
        elem=ET.SubElement(self.world('furniture'),'body',name='hm_'+instance_id,pos=vec(pos),euler=f'0 0 {yaw:.8g}')
        self.object_instances[elem]=dict(id=instance_id,body='hm_'+instance_id,asset_type=asset_type,
                                         pos=[float(x) for x in pos],yaw_rad=float(yaw))
        return elem

    def _name(self,name):
        self.counter+=1;return f'hm_{name}_{self.counter:04}'

    def collision_parent(self,parent,module):
        if parent in self.object_instances:return parent
        if parent is self.world(module):return self.world('collision')
        if parent not in self.collision_parents:
            attrs={k:v for k,v in parent.attrib.items() if k in ['pos','euler','quat','axisangle']};attrs['name']=parent.attrib['name']+'_collision'
            self.collision_parents[parent]=ET.SubElement(self.world('collision'),'body',**attrs)
        return self.collision_parents[parent]

    def box(self,module,name,center,dimensions,material,*,yaw=0,collision=True,group=1,parent=None,rounding=0):
        parent=self.world(module) if parent is None else parent;name=self._name(name);dims=np.array(dimensions,float)
        if np.any(dims<=0):raise ValueError(f'Nonpositive box {name}: {dims}')
        attrs=dict(name=name,pos=vec(center),euler=f'0 0 {yaw:.8g}',material='hm_'+material,group=str(group),contype='0',conaffinity='0')
        if rounding:
            key='round_'+hashlib.sha1(vec([*dims,rounding]).encode()).hexdigest()[:12]
            attrs.update(type='mesh',mesh=self.mesh(key,lambda p:rounded_box(p,dims,rounding)))
        elif material in ['oak','osb','floor','plaster','concrete','carpet','metal','cork','courtyard','exterior_facade','exit','wc','fire_sign','screen','brick','kitchen_tile','ceiling_panel']:
            tile={'oak':(2.4,1.2),'osb':(.9,1.1),'floor':(1.2,1.2),'plaster':(2,2),'concrete':(2,2),'carpet':(.8,.8),'metal':(1,1),
                  'cork':(.6,.6),'courtyard':(2,2),'exterior_facade':(8,15),'brick':(1.2,.3),'kitchen_tile':(.6,.6),'ceiling_panel':(1.2,.6)}.get(material)
            key='mapped_'+hashlib.sha1((vec(dims)+material).encode()).hexdigest()[:12]
            attrs.update(type='mesh',mesh=self.mesh(key,lambda p:mapped_box(p,dims,tile)))
        else:attrs.update(type='box',size=vec(dims/2))
        ET.SubElement(parent,'geom',**attrs)
        record=dict(name=name,module=module,type='box',center=list(map(float,center)),dimensions=dims.tolist(),yaw_rad=float(yaw),material=material,visual_group=group,collision=collision)
        if collision:
            # Same local transform as visual, slightly inset for rounded padding.
            dims_col=dims-np.minimum(rounding*.5,dims*.10) if rounding else dims
            ET.SubElement(self.collision_parent(parent,module),'geom',name=name+'_col',type='box',pos=vec(center),size=vec(dims_col/2),euler=f'0 0 {yaw:.8g}',**self.collision_attrs())
        self.manifest.append(record);return name

    @staticmethod
    def collision_attrs():return dict(group='3',contype='1',conaffinity='1',rgba='0 0 0 0',friction='.8 .02 .01')

    def cylinder(self,module,name,a,b,radius,material,*,collision=True,parent=None,group=1):
        parent=self.world(module) if parent is None else parent;name=self._name(name)
        attrs=dict(type='cylinder',fromto=vec([*a,*b]),size=str(radius),group=str(group),material='hm_'+material,contype='0',conaffinity='0')
        ET.SubElement(parent,'geom',name=name,**attrs)
        if collision:ET.SubElement(self.collision_parent(parent,module),'geom',name=name+'_col',type='cylinder',fromto=attrs['fromto'],size=str(radius),**self.collision_attrs())
        self.manifest.append(dict(name=name,module=module,type='cylinder',a=list(map(float,a)),b=list(map(float,b)),radius=float(radius),material=material,collision=collision))

    def sphere(self,module,name,center,radius,material,*,parent=None,group=1):
        ET.SubElement(self.world(module) if parent is None else parent,'geom',name=self._name(name),type='sphere',pos=vec(center),size=str(radius),material='hm_'+material,contype='0',conaffinity='0',group=str(group))

    def quad(self,module,name,corners,material,*,repeat=(1,1),parent=None,group=1,uv_rect=None,alpha=None,uv_corners=None):
        # Thin closed mesh avoids degenerate volume while retaining precise UVs.
        p=np.array(corners,float);n=np.cross(p[1]-p[0],p[2]-p[0]);n/=np.linalg.norm(n);v=np.vstack([p,p-n*.001])
        faces=[(0,1,2),(0,2,3),(4,6,5),(4,7,6),(0,4,5),(0,5,1),(1,5,6),(1,6,2),(2,6,7),(2,7,3),(3,7,4),(3,4,0)]
        u,w=repeat;u0,v0,u1,v1=uv_rect if uv_rect is not None else (0,0,u,w);uv=(uv_corners if uv_corners is not None else [[u0,v0],[u1,v0],[u1,v1],[u0,v1]])*2;key='panel_'+hashlib.sha1(np.array([*v.reshape(-1),*np.array(uv).reshape(-1)],float).tobytes()).hexdigest()[:14]
        mesh=self.mesh(key,lambda path:write_obj(path,v,faces,uv))
        attrs=dict(name=self._name(name),type='mesh',mesh=mesh,material='hm_'+material,group=str(group),contype='0',conaffinity='0')
        if alpha is not None:attrs['rgba']=vec([1,1,1,alpha])
        ET.SubElement(self.world(module) if parent is None else parent,'geom',**attrs)

    def finish(self):
        self.batch_details()
        used={g.get('mesh') for world in self.modules.values() for g in world.iter('geom') if g.get('mesh')}
        for element in list(self.asset):
            if element.tag=='mesh' and element.get('name') not in used:self.asset.remove(element)
        root=ET.Element('mujocoinclude');root.append(self.asset);write_xml(ROOT/'scene/meshes.xml',root)
        for name,world in self.modules.items():
            root=ET.Element('mujocoinclude');root.append(world);write_xml(ROOT/'scene'/f'{name}.xml',root)
        self.export_object_assets()
        (ROOT/'scene/components.json').write_text(json.dumps(self.manifest,indent=2))

    def export_object_assets(self):
        obj_dir=ROOT/'assets/objects'
        for old in obj_dir.glob('*.xml'):old.unlink()
        archetypes={}
        instances=[]
        for elem,info in self.object_instances.items():
            atype=info['asset_type']
            instances.append(info)
            if atype in archetypes:continue
            prefab=ET.Element('mujocoinclude')
            body=ET.SubElement(prefab,'body',name=atype)
            v_count=0;c_count=0
            for idx,g in enumerate(elem.findall('geom')):
                clone=ET.SubElement(body,'geom',**{k:v for k,v in g.attrib.items() if k!='name'})
                is_col=g.get('group')=='3'
                clone.set('name',f"{atype}_{'col' if is_col else 'vis'}_{idx:02d}")
                if is_col:c_count+=1
                else:v_count+=1
            out_xml=obj_dir/f'{atype}.xml'
            write_xml(out_xml,prefab)
            archetypes[atype]=dict(asset_type=atype,mjcf=f'assets/objects/{atype}.xml',visual_geoms=v_count,collision_geoms=c_count)
        catalog=dict(schema=1,archetypes=list(archetypes.values()),instances=instances)
        (obj_dir/'catalog.json').write_text(json.dumps(catalog,indent=2))

    def batch_details(self):
        """Batch static visual detail by material; colliders/robot stay separate."""
        manifests=[]
        for module in ['details','roof','exterior','furniture']:
            if module not in self.modules:continue
            world=self.modules[module]
            for parent in [world,*list(world.iter('body'))]:
                groups={};parent_name=parent.get('name','root')
                obj_info=self.object_instances.get(parent)
                for geom in list(parent):
                    if geom.tag!='geom' or geom.get('group')=='3' or geom.get('rgba') or geom.get('material') in ['hm_glass','hm_acrylic'] or geom.get('type')=='plane':continue
                    groups.setdefault((geom.get('material'),geom.get('group','1')),[]).append(geom)
                for (material,group),geoms in groups.items():
                    minimum=3 if parent is not world else 7
                    if len(geoms)<minimum:continue
                    vertices=[];faces=[];uv=[];normals=[];included=[]
                    for geom in geoms:
                        v,f,t,n=self.geom_triangles(geom)
                        if v is None:continue
                        faces.extend((f+len(vertices)).tolist());vertices.extend(v);uv.extend(t);normals.extend(n);included.append(geom)
                    if len(included)<minimum:continue
                    mesh_Base=f"batch_obj_{obj_info['asset_type']}_{material}_{group}" if obj_info else f'batch_{module}_{parent_name}_{material}_{group}'
                    mesh=self.mesh(mesh_Base,lambda path,v=vertices,f=faces,t=uv,n=normals:write_obj(path,v,f,t,n))
                    geom_name=f"hm_{parent_name}_{material}_vis" if obj_info else 'hm_'+mesh_Base
                    for geom in included:parent.remove(geom)
                    ET.SubElement(parent,'geom',name=geom_name,type='mesh',mesh=mesh,material=material,group=group,contype='0',conaffinity='0')
                    manifests.append(dict(batch=geom_name,module=module,parent=parent_name,material=material,members=[g.get('name') for g in included],triangles=len(faces),physics_changed=False))
        (ROOT/'scene/batches.json').write_text(json.dumps(manifests,indent=2))

    def geom_triangles(self,geom):
        kind=geom.get('type','sphere');pos=np.fromstring(geom.get('pos','0 0 0'),sep=' ');euler=np.fromstring(geom.get('euler','0 0 0'),sep=' ')
        angle=euler[2];c,ss=math.cos(angle),math.sin(angle);rotation=np.array([[c,-ss,0],[ss,c,0],[0,0,1.]])
        v=[];f=[];uv=[];n=[]
        if kind=='mesh':
            name=geom.get('mesh').removeprefix('hm_');path=self.meshes[name]
            for line in path.read_text().splitlines():
                parts=line.split()
                if not parts:continue
                if parts[0]=='v':v.append(list(map(float,parts[1:4])))
                elif parts[0]=='vt':uv.append(list(map(float,parts[1:3])))
                elif parts[0]=='vn':n.append(list(map(float,parts[1:4])))
                elif parts[0]=='f':f.append([int(x.split('/')[0])-1 for x in parts[1:4]])
        elif kind=='box':
            dims=np.fromstring(geom.get('size'),sep=' ');v=np.array([[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],[-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]])*dims
            f=[(0,2,1),(0,3,2),(4,5,6),(4,6,7),(0,1,5),(0,5,4),(1,2,6),(1,6,5),(2,3,7),(2,7,6),(3,0,4),(3,4,7)]
        elif kind=='cylinder' and geom.get('fromto'):
            endpoints=np.fromstring(geom.get('fromto'),sep=' ').reshape(2,3);axis=endpoints[1]-endpoints[0];length=np.linalg.norm(axis);axis/=length;pos=endpoints.mean(0)
            cross=np.cross([0,0,1],axis);K=np.array([[0,-cross[2],cross[1]],[cross[2],0,-cross[0]],[-cross[1],cross[0],0]])
            rotation=np.diag([1,-1,-1]) if axis[2]<-.999999 else np.eye(3)+K+K@K/(1+axis[2])
            r=float(geom.get('size'));steps=12
            for z in [-length/2,length/2]:
                for a in np.linspace(0,math.tau,steps,endpoint=False):v.append([r*math.cos(a),r*math.sin(a),z]);uv.append([a/math.tau,z+length/2]);n.append([math.cos(a),math.sin(a),0])
            v.extend([[0,0,-length/2],[0,0,length/2]]);uv.extend([[.5,.5],[.5,.5]]);n.extend([[0,0,-1],[0,0,1]])
            for i in range(steps):j=(i+1)%steps;f.extend([(i,j,j+steps),(i,j+steps,i+steps),(2*steps,j,i),(2*steps+1,i+steps,j+steps)])
        elif kind=='sphere':
            r=float(geom.get('size'));M,N=12,8
            for j in range(N+1):
                a=math.pi*j/N
                for i in range(M):
                    b=math.tau*i/M;normal=np.array([math.sin(a)*math.cos(b),math.sin(a)*math.sin(b),math.cos(a)]);v.append(normal*r);n.append(normal);uv.append([i/M,j/N])
            for j in range(N):
                for i in range(M):a=j*M+i;b=j*M+(i+1)%M;f.extend([(a,b,b+M),(a,b+M,a+M)])
        else:return None,None,None,None
        v=np.array(v,float);f=np.array(f,int)
        if len(uv)!=len(v):uv=np.zeros((len(v),2))
        if len(n)!=len(v):
            n=np.zeros_like(v);normal=np.cross(v[f[:,1]]-v[f[:,0]],v[f[:,2]]-v[f[:,0]])
            for col in range(3):np.add.at(n,f[:,col],normal)
            n/=np.maximum(np.linalg.norm(n,axis=1)[:,None],1e-12)
        n=np.array(n,float);valid=np.linalg.norm(np.cross(v[f[:,1]]-v[f[:,0]],v[f[:,2]]-v[f[:,0]]),axis=1)>1e-12
        return v@rotation.T+pos,f[valid],np.array(uv),n@rotation.T
