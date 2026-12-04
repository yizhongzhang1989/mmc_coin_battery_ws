import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import URDFLoader from '/calibration-assets/vendor/URDFLoader.js';

// Rendering only: robot kinematics/models remain in the controller dependency.
export class CalibrationScene {
  constructor(canvas, container, status) {
    this.status=status;this.models=new Map();this.modelErrors=new Map();this.generation=0;this.robotId=null;this.last=null;
    this.scene=new THREE.Scene();this.scene.background=new THREE.Color('#101b28');
    this.camera=new THREE.PerspectiveCamera(42,1,.005,30);this.camera.up.set(0,0,1);
    this.renderer=new THREE.WebGLRenderer({canvas,antialias:true});
    this.renderer.setPixelRatio(Math.min(devicePixelRatio,2));
    this.controls=new OrbitControls(this.camera,canvas);this.controls.enableDamping=true;
    this.scene.add(new THREE.HemisphereLight('#e4f4ff','#53627b',2.4));
    const light=new THREE.DirectionalLight('#ffffff',3);light.position.set(1,-2,3);this.scene.add(light);
    const grid=new THREE.GridHelper(2,20,'#446078','#24384a');grid.rotation.x=Math.PI/2;this.scene.add(grid);
    this.scene.add(new THREE.AxesHelper(.15));
    this.tcp=new THREE.AxesHelper(.08);this.scene.add(this.tcp);this.tcp.visible=false;
    this.cameraGroup=new THREE.Group();this.cameraGroup.add(new THREE.AxesHelper(.09));
    const body=new THREE.Mesh(new THREE.BoxGeometry(.045,.03,.025),new THREE.MeshStandardMaterial({color:'#3dcac9'}));body.position.z=-.015;this.cameraGroup.add(body);
    const points=[0,0,0,-.08,-.06,.16, 0,0,0,.08,-.06,.16, 0,0,0,.08,.06,.16, 0,0,0,-.08,.06,.16, -.08,-.06,.16,.08,-.06,.16, .08,-.06,.16,.08,.06,.16, .08,.06,.16,-.08,.06,.16, -.08,.06,.16,-.08,-.06,.16];
    const frustum=new THREE.BufferGeometry();frustum.setAttribute('position',new THREE.Float32BufferAttribute(points,3));this.cameraGroup.add(new THREE.LineSegments(frustum,new THREE.LineBasicMaterial({color:'#5bd1dc'})));this.cameraGroup.visible=false;this.scene.add(this.cameraGroup);
    this.board=new THREE.Group();this.board.add(new THREE.AxesHelper(.08));this.board.visible=false;this.scene.add(this.board);this.pattern=null;
    const resize=()=>{const {width,height}=container.getBoundingClientRect();this.renderer.setSize(width,height,false);this.camera.aspect=width/height;this.camera.updateProjectionMatrix();};new ResizeObserver(resize).observe(container);resize();this.reset();
    this.renderer.setAnimationLoop(()=>{this.controls.update();this.renderer.render(this.scene,this.camera);});
  }
  invalidate(){this.last=null;for(const model of this.models.values())if(model)model.visible=false;for(const object of this.extrinsics?.values()||[])object.visible=false;this.tcp.visible=false;this.status('等待新鲜状态；旧位姿已隐藏');}
  reset(){this.camera.position.set(.9,-1.05,.8);this.controls.target.set(.15,0,.25);this.controls.update();}
  transform(object,matrix){object.matrixAutoUpdate=false;object.matrix.set(...matrix.flat());object.matrixWorldNeedsUpdate=true;}
  async load(robot){
    if(!robot.model_url||this.models.has(robot.id))return;
    this.models.set(robot.id,null);
    const manager=new THREE.LoadingManager();
    const loader=new URDFLoader(manager);
    const root=robot.model_url.slice(0,robot.model_url.lastIndexOf('/')+1);
    loader.packages=()=>root;
    try{
      const model=await new Promise((resolve,reject)=>{
        let parsed;
        manager.onLoad=()=>parsed&&resolve(parsed);
        manager.onError=url=>reject(Error('资源不可用：'+url));
        loader.load(robot.model_url,value=>{parsed=value;},undefined,reject);
      });
      let meshes=0;
      model.traverse(o=>{if(o.isMesh){meshes++;const color=o.material?.color||new THREE.Color('#9cabb6');o.material=new THREE.MeshStandardMaterial({color,metalness:.15,roughness:.5});}});
      if(!meshes)throw Error('模型没有可显示的网格');
      model.visible=false;this.models.set(robot.id,model);this.scene.add(model);
      window.calibrationSceneModels=[...this.models].filter(([,m])=>m).map(([id])=>id);
      if(this.last)this.update(this.last);
    }catch(e){this.modelErrors.set(robot.id,e.message);this.status('模型加载失败：'+e.message);}
  }
  update(data){
    this.last=data;
    const id=data.selected?.robot_id||data.robots[0]?.id;
    const root=data.scene?.root||`robot/${id}/base`;
    const graph=new Map();
    const add=(a,b,m)=>{if(!graph.has(a))graph.set(a,[]);graph.get(a).push([b,m]);};
    for(const edge of data.scene?.edges||[]){
      const m=new THREE.Matrix4().set(...edge.matrix.flat());
      add(edge.parent,edge.child,m);add(edge.child,edge.parent,m.clone().invert());
    }
    const poses=new Map([[root,new THREE.Matrix4()]]),queue=[root],conflicts=[];
    while(queue.length){const parent=queue.shift();for(const [child,edge]of graph.get(parent)||[]){
      const next=poses.get(parent).clone().multiply(edge);
      if(poses.has(child)){
        const difference=next.elements.reduce((sum,v,i)=>sum+Math.abs(v-poses.get(child).elements[i]),0);
        if(difference>.03)conflicts.push(child);
      }else{poses.set(child,next);queue.push(child);}
    }}
    const place=(object,m)=>{object.matrixAutoUpdate=false;object.matrix.copy(m);object.matrixWorldNeedsUpdate=true;object.visible=true;};
    for(const model of this.models.values())if(model)model.visible=false;
    const visibleRobots=[];
    for(const robot of data.robots){
      this.load(robot);
      const model=this.models.get(robot.id),pose=poses.get(`robot/${robot.id}/base`);
      if(!model||!pose||!robot.state)continue;
      place(model,pose);visibleRobots.push(robot.id);
      robot.state.joint_names.forEach((name,i)=>model.setJointValue(name,robot.state.positions[i]+(robot.info.angle_offsets?.[i]||0)));
      if(Number.isFinite(robot.state.gripper?.width)){model.setJointValue('joint7',robot.state.gripper.width/2);model.setJointValue('joint8',-robot.state.gripper.width/2);}
    }
    const selectedRobot=data.robots.find(r=>r.id===id);
    this.tcp.visible=!!selectedRobot?.state?.tcp_pose;
    if(this.tcp.visible){const p=selectedRobot.state.tcp_pose;this.tcp.position.fromArray(p.position);this.tcp.quaternion.fromArray(p.orientation);}
    if(!this.extrinsics)this.extrinsics=new Map();
    for(const object of this.extrinsics.values())object.visible=false;
    const localized=[];
    for(const device of [...data.scene?.cameras||[],...data.scene?.boards||[]]){
      const pose=poses.get(device.frame);if(!pose)continue;
      let object=this.extrinsics.get(device.frame);
      if(!object){
        if(device.frame.startsWith('camera/'))object=this.cameraGroup.clone();
        else{
          object=new THREE.Group();object.add(new THREE.AxesHelper(.08));
          if(device.points?.length){
            const bounds=new THREE.Box3().setFromPoints(device.points.map(p=>new THREE.Vector3(...p)));
            const size=new THREE.Vector3(),centre=new THREE.Vector3();bounds.getSize(size);bounds.getCenter(centre);
            const plane=new THREE.Mesh(new THREE.PlaneGeometry(size.x+.01,size.y+.01),new THREE.MeshStandardMaterial({color:'#ddb26b',side:THREE.DoubleSide,transparent:true,opacity:.65}));
            plane.position.copy(centre);object.add(plane);
          }
        }
        this.extrinsics.set(device.frame,object);this.scene.add(object);
      }
      place(object,pose);localized.push(device.frame);
    }
    const unlocated=data.robots.filter(r=>!poses.has(`robot/${r.id}/base`)).map(r=>r.id);
    const message=conflicts.length?'坐标闭环不一致，请检查标定与安装身份':`${id||'机器人'} 基座 · ${localized.length} 个相机 / 标定板已定位${unlocated.length?' · 其它机械臂待定位：'+unlocated.join(', '):''}`;
    this.status(message+(this.modelErrors.has(id)?' · 模型不可用：'+this.modelErrors.get(id):(!selectedRobot?.model_url?' · 此设备尚未接入模型资源':'')));document.getElementById('scene-note').textContent=localized.length?'候选标定 · 单位 m · Z 向上':'实测机器人 · 相机 / 标定板待标定';
    window.calibrationSceneState={robots:visibleRobots,frames:localized,conflicts,localized:localized.length>0};
  }
}
