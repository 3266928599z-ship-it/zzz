const T=THREE,V=(...p)=>new T.Vector3(...p),pi=Math.PI,rad=pi/180,icon=n=>'<i data-lucide="'+n+'"></i>',icons=()=>lucide.createIcons()
function log(s){feed.insertAdjacentHTML('beforeend','<div><code>'+new Date().toTimeString().slice(0,8)+'</code><em>INFO</em>'+s+'</div>');feed.scrollTop=feed.scrollHeight}
function info(s='左右视图可独立拖动和缩放。选择工件调整位置或翻面，点击路径规划选择示例焊缝，再播放仿真。点云由模型采样生成，未接入设备、碰撞检查或实机运动。'){titlebox.textContent='离线工作站预览';note.textContent=s;dlg.showModal()}
let timer;function toast(s){tip.textContent=s;tip.hidden=false;clearTimeout(timer);timer=setTimeout(()=>tip.hidden=true,2300);log(s)}
const scenes=[],cams=[],renders=[],views=[],dirty=[true,true]
function view(i){views[i]={a:i?.58:.48,e:i?.52:.38,k:1};dirty[i]=true}
function expand(i){[right,left][i].classList.toggle('hide')}
function panel(){side.classList.toggle('hide')}
for(let [i,host] of [cad,scan].entries()){
 const s=new T.Scene(),c=new T.OrthographicCamera(-1,1,1,-1,1,15000),r=new T.WebGLRenderer({antialias:true,alpha:true,preserveDrawingBuffer:true})
 r.setPixelRatio(Math.min(devicePixelRatio,1.7));host.append(r.domElement);scenes.push(s);cams.push(c);renders.push(r);view(i)
 c.up.set(0,0,1);let drag=false,el=r.domElement
 el.onpointerdown=e=>{drag=true;el.setPointerCapture(e.pointerId)};el.onlostpointercapture=()=>drag=false
 el.onpointermove=e=>{if(drag){let o=views[i];o.a-=e.movementX*.008;o.e=T.MathUtils.clamp(o.e+e.movementY*.008,-1.45,1.55);dirty[i]=true}}
 el.onwheel=e=>{e.preventDefault();let o=views[i];o.k=T.MathUtils.clamp(o.k*Math.exp(-.001*e.deltaY),.3,7);dirty[i]=true}
 new ResizeObserver(()=>{if(host.clientWidth){r.setSize(host.clientWidth,host.clientHeight,false);dirty[i]=true}}).observe(host)
 host.insertAdjacentHTML('beforeend','<svg class="axis" viewBox="0 0 70 70"><path stroke="#478dff" stroke-width="2" d="M25 44V13"/><path stroke="#ef6860" stroke-width="2" d="M25 44L57 54"/><path stroke="#2bb68c" stroke-width="2" d="M25 44L8 33"/><g font-size="11" font-weight="bold"><text x="21" y="11" fill="#4289ff">Z</text><text x="59" y="60" fill="#ec6760">X</text><text x="2" y="30" fill="#2ab289">Y</text></g></svg>')
 let grid=new T.GridHelper(i?2000:9000,i?40:90,i?0x355478:0xa3b2c6,i?0x28405a:0xb3c4d7);grid.rotation.x=pi/2;grid.position.z=i?-5:-802;grid.material.transparent=true;grid.material.opacity=i?.38:.36;s.add(grid)
}
const [scene,cloud]=scenes,group=p=>{let g=new T.Group();p.add(g);return g},table=group(scene),robot=group(scene),part=group(scene),data=group(cloud)
scene.add(new T.HemisphereLight(0xffffff,0xb0becf,1.8));for(let [x,y,z,p] of [[-2,-4,6,2],[3,2,3,1.3]]){let l=new T.DirectionalLight(0xffffff,p);l.position.set(x,y,z);scene.add(l)}
function mesh(g,geo,color,x=0,y=0,z=0,edge=false){let m=new T.Mesh(geo,new T.MeshStandardMaterial({color,metalness:.31,roughness:.46,side:T.DoubleSide}));m.position.set(x,y,z);g.add(m);if(edge)m.add(new T.LineSegments(new T.EdgesGeometry(geo,35),new T.LineBasicMaterial({color:0x445368,transparent:true,opacity:.65})));return m}
function box(g,w,d,h,x,y,z,col){return mesh(g,new T.BoxGeometry(w,d,h),col,x,y,z,true)}
let steel=0x52657a
box(table,1600,1000,30,0,0,-15,0x9baabd);box(table,360,360,20,-550,0,10,steel)
for(let i of [-1,1]){
 for(let j of [-1,1]){box(table,90,90,755,700*i,400*j,-407.5,steel);box(table,140,140,15,700*i,400*j,-792.5,0x263747)}
 for(let [z,h] of [[-80,100],[-620,60]]){box(table,1310,60,h,0,i*400,z,steel);box(table,60,710,h,i*700,0,z,steel)}
}
let holes=new T.InstancedMesh(new T.CircleGeometry(9,12),new T.MeshBasicMaterial({color:0x283747}),148),n=0;for(let x=-750;x<800;x+=100)for(let y=-450;y<500;y+=100)if(Math.abs(x+550)>180||Math.abs(y)>180)holes.setMatrixAt(n++,new T.Matrix4().makeTranslation(x,y,1));table.add(holes)
let shadow=document.createElement('canvas');shadow.width=shadow.height=256;let ctx=shadow.getContext('2d'),grad=ctx.createRadialGradient(128,128,0,128,128,128);grad.addColorStop(0,'#13223980');grad.addColorStop(1,'#13223900');ctx.fillStyle=grad;ctx.fillRect(0,0,256,256);let shade=new T.Mesh(new T.PlaneGeometry(2600,1850),new T.MeshBasicMaterial({map:new T.CanvasTexture(shadow),transparent:true,depthWrite:false}));shade.position.z=-800;table.add(shade)
function stl(buf,k){let d=new DataView(buf),cnt=d.getUint32(80,true);if(!cnt||cnt>1e6||84+50*cnt>buf.byteLength)throw Error();let a=new Float32Array(cnt*9);for(let i=0;i<cnt;i++)for(let j=0;j<9;j++)a[i*9+j]=k*d.getFloat32(96+i*50+j*4,true);let g=new T.BufferGeometry();g.setAttribute('position',new T.BufferAttribute(a,3));g.computeVertexNormals();return g}
let links=[robot],joints=[],torch;robot.position.set(-550,0,20)
for(let [x,z,rx] of [[0,0,0],[0,180,90],[-700,0,0],[-586,0,0],[0,159,90],[0,114,-90]]){
 let mount=group(links.at(-1));mount.position.set(x,0,z);mount.rotation.x=rx*rad;let q=group(mount);links.push(q);joints.push(q)
}
torch=group(links[6]);torch.position.z=106
Promise.all([...links,torch].map(async(g,i)=>{let b=await (await fetch(i==7?'TCP250.stl':i?'j'+i+'_Link.STL':'base_link.STL')).arrayBuffer();let m=mesh(g,stl(b,i==7?1:1000),[0x354353,0x2476cd,0xe3e8ef,0xe3e8ef,0x2876cd,0xc8d3e1,0x34465a,0x34435a][i]);dirty[0]=true})).then(()=>log('FR10 V6.0 与 TCP250 模型已加载')).catch(()=>toast('模型载入异常，请刷新'))
let tipBall=mesh(torch,new T.SphereGeometry(7),0xff7521,0,0,250);tipBall.material.emissive.set(0xff6200)
// Offline illustration only. D points from flange toward the tip.
function move(p,D=V(0,0,-1)){
 const wrist=p.clone().addScaledVector(D,-356).sub(robot.position)
 const {x,y,z}=wrist, r2=x*x+y*y-159**2
 const r=Math.sqrt(Math.max(0,r2)), a=Math.atan2(y,x)+Math.atan2(159,r)
 const dr=D.x*Math.cos(a)+D.y*Math.sin(a), dt=-D.x*Math.sin(a)+D.y*Math.cos(a)
 const s=Math.atan2(-D.z,-dr), q5=Math.acos(T.MathUtils.clamp(-dt,-1,1))
 const b=r-114*Math.sin(s),h=z-180+114*Math.cos(s)
 const cosQ=(b*b+h*h-700**2-586**2)/(2*700*586)
 const q=Math.acos(T.MathUtils.clamp(cosQ,-1,1))
 const u=Math.atan2(-h,-b)+Math.atan2(586*Math.sin(q),700+586*Math.cos(q))
 const angles=[a,u,-q,s-u+q-2*pi,q5,0]
 joints.forEach((g,i)=>g.rotation.z=angles[i])
 coords.textContent='TCP   X '+p.x.toFixed(1)+'   Y '+p.y.toFixed(1)+'   Z '+p.z.toFixed(1)+' mm'
 if(r2<0||Math.abs(cosQ)>1)phase.textContent='超出示意范围'
 dirty[0]=true
}
let base=group(part),weld=group(part),paths=[],selected=[],custom=false,span=800
function sample(){
 base.clear();custom=false;box(base,620,380,30,0,0,15,0x658bb5);box(base,580,26,220,0,50,140,0x6996c6)
 paths=[[V(-290,37,30),V(290,37,30)],[V(290,63,30),V(-290,63,30)]]
 prepare()
}
function prepare(){
 data.clear();weld.clear();selected=paths.map(()=>true);let pts=[],colors=[],bounds=new T.Box3().setFromObject(base,true);base.updateMatrixWorld(true)
 let inv=part.matrixWorld.clone().invert()
 for(let obj of base.children){let a=obj.geometry.attributes.position,m=inv.clone().multiply(obj.matrixWorld);for(let i=0;i<a.count;i+=3){
 let p=V().fromBufferAttribute(a,i).applyMatrix4(m),u=V().fromBufferAttribute(a,i+1).applyMatrix4(m).sub(p),v=V().fromBufferAttribute(a,i+2).applyMatrix4(m).sub(p),size=u.clone().cross(v).length()/34
 for(let j=0;j<Math.floor(size+Math.random())&&pts.length<300000;j++){let f=Math.random(),l=Math.random();if(f+l>1){f=1-f;l=1-l}let w=p.clone().addScaledVector(u,f).addScaledVector(v,l);pts.push(...w.toArray());colors.push(...new T.Color().setHSL(.605-.105*Math.min(1,Math.max(0,w.z/200)),.94,.5+Math.random()*.27).toArray())}
 }}
 let g=new T.BufferGeometry();g.setAttribute('position',new T.Float32BufferAttribute(pts,3));g.setAttribute('color',new T.Float32BufferAttribute(colors,3));g.computeBoundingSphere();span=Math.max(80,g.boundingSphere.radius*2.55);data.position.copy(g.boundingSphere.center).multiplyScalar(-1);data.position.z=0
 data.add(new T.Points(g,new T.PointsMaterial({size:1.55,vertexColors:true,sizeAttenuation:false})));count.textContent=(pts.length/3).toLocaleString()+' 点　·　模拟点云'
 for(let [a,b] of paths){for(let parent of [weld,data]){let line=new T.Mesh(new T.CylinderGeometry(4,4,a.distanceTo(b),12),new T.MeshBasicMaterial({color:0xff8a23,depthTest:parent===weld}));line.renderOrder=3;line.quaternion.setFromUnitVectors(V(0,1,0),b.clone().sub(a).normalize());line.position.lerpVectors(a,b,.5);parent.add(line)}}
 dirty[1]=true;log('工件载入完成，已生成模拟点云')
}
let t=0,playing=false,step=10,current=3,prev=0
function btn(s,fn,cl=''){return '<button class="'+cl+'" onclick="'+fn+'">'+s+'</button>'}
function stop(){playing=false;run.innerHTML=icon('play');icons()}
function seek(v){stop();t=v;update()}
function toggle(){if(!selected.some(Boolean))return toast('请先选择示例焊缝');if(playing){stop();log('已暂停仿真');return}if(t>=1)t=0;playing=true;run.innerHTML=icon('pause');icons();log('开始离线仿真')}
function update(){
 range.value=t*1000;clock.textContent='00:'+String(Math.floor(24*t)).padStart(2,'0')
 let seq=paths.map((_,i)=>i).filter(i=>selected[i])
 if(!seq.length){phase.textContent='无轨迹';move(V(200,0,350));return}
 const val=t*seq.length,k=Math.min(seq.length-1,Math.floor(val)),f=val-k,id=seq[k]
 const [a,b]=paths[id],sign=id===0?-1:1
 const clearance=V(0,sign*90,300),dest=a.clone()
 let angle=sign*pi/4
 if(k>0&&f<.18){
   const u=f/.18,blend=u*u*(3-2*u)
   dest.lerpVectors(paths[seq[k-1]][1],a,blend).add(V(0,sign*90*(2*blend-1),300))
   angle*=2*blend-1
 }else if(f<.32)dest.addScaledVector(clearance,(.32-f)/(k?.14:.32))
 else if(f<.84)dest.lerp(b,(f-.32)/.52)
 else dest.copy(b).addScaledVector(clearance,(f-.84)/.16)
 const D=V(0,-Math.sin(angle),-Math.cos(angle)).applyQuaternion(part.quaternion)
 const stage=k>0&&f<.18?'转场':f<.32?'接近':f<.84?'跟踪':'退出'
 phase.textContent=t==0?'准备就绪':t==1?'仿真结束':(id?'背面':'正面')+' · '+stage
 move(part.localToWorld(dest),D)
}
function place(){part.position.z=0;part.updateMatrixWorld(true);part.position.z=-new T.Box3().setFromObject(base,true).min.z}
function reset(){part.rotation.set(0,0,0);part.position.set(200,0,0);place();seek(0);show(3)}
function shift(i,d){part.position.setComponent(i,part.position.getComponent(i)+d*step);seek(0);show(3)}
function spin(i){part.rotateOnWorldAxis([V(1,0,0),V(0,1,0),V(0,0,1)][i],pi/2);place();seek(0);show(3)}
function setLine(i){selected[i]=!selected[i];weld.children[i].visible=data.children[i+1].visible=selected[i];dirty[1]=true;seek(0)}
function show(i){current=i;side.classList.remove('hide');let names=['FR10 机械臂','模拟焊枪','焊接工作台',custom?'导入工件':'T 形焊件','焊缝轨迹']
tree.innerHTML=names.map((s,j)=>btn(icon(['bot','pen-tool','table-2','box','route'][j])+s+icon('chevron-right'),'show('+j+')',i==j?'active':'')).join('')
heading.textContent=['机械臂参数','工具参数','工作台参数','工件调姿','路径规划'][i]
let str=''
if(i<3){let rows=[[['型号','FR10 V6.0'],['自由度','6 轴'],['基座 X','−550 mm'],['基座 Y','0 mm'],['基座 Z','20 mm']],[['工具','TCP250'],['长度','250 mm'],['安装方向','法兰 +Z'],['类型','直杆示意']],[['长度','1600 mm'],['宽度','1000 mm'],['高度','800 mm'],['定位孔','148 个']]][i]
 str=rows.map(([a,b])=>'<div class="row">'+a+'<b style="width:auto">'+b+'</b></div>').join('')+'<br>'+btn('查看工作站全景','view(0)')}
if(i==3){str='<div class="sub">位置 <small>mm</small><div class="grow"></div><small>步长</small><select onchange="step=+value">'+[1,5,10,50].map(v=>'<option '+(step==v?'selected':'')+'>'+v+'</option>').join('')+'</select></div>'
for(let j=0;j<3;j++)str+='<div class="row"><b style="color:'+['#d54d50','#199c76','#286be2'][j]+'">'+'XYZ'[j]+'</b>'+btn('−','shift('+j+',-1)','n')+'<input aria-label="'+'XYZ'[j]+'" type="number" value="'+Number(part.position.getComponent(j).toFixed(2))+'" onchange="part.position.setComponent('+j+',+value);seek(0)">'+btn('+','shift('+j+',1)','n')+'</div>'
str+='<div class="sub">旋转与翻面</div><div class="row">'+[0,1,2].map(j=>btn('XYZ'[j]+' 90°','spin('+j+')')).join('')+'</div><div class="row">'+btn(icon('align-end-vertical')+'贴台','place();seek(0);show(3)')+btn('复位','reset()')+'</div>'}
if(i==4){str=paths.length?'<div class="sub">双面角焊 <small>工作角 45°</small></div>'+paths.map(([a,b],j)=>'<label class="row"><input style="flex:none;width:16px;accent-color:#2166e4" type="checkbox" '+(selected[j]?'checked':'')+' onchange="setLine('+j+')">'+(j?'背面焊缝':'正面焊缝')+'<div class="grow"></div><small>'+Math.round(a.distanceTo(b))+' mm</small></label>').join('')+btn('播放已选焊缝','seek(0);toggle()','primary'):'导入的 STL 仅支持调姿，切换示例可体验焊缝仿真。<br><br>'+btn('恢复示例','demo()')}
params.innerHTML=str;icons();side.scrollTop=i>=3?side.scrollHeight:0}
function demo(){sample();reset();view(1)}
file.onchange=async()=>{if(!file.files[0])return;try{let g=stl(await file.files[0].arrayBuffer(),1);g.center();g.computeBoundingBox();if(!Number.isFinite(g.boundingBox.max.x))throw Error();g.translate(0,0,-g.boundingBox.min.z);base.clear();mesh(base,g,0x6b96c0);custom=true;paths=[];prepare();reset();view(1)}catch{toast('请使用有效的二进制 STL 文件')}file.value=''}
let menus={'文件':[['导入二进制 STL','file.click()'],['恢复示例','demo()']],'视图':[['操作面板','panel()'],['视图复位','view(0);view(1)'],['恢复双视图','right.classList.remove(\'hide\');left.classList.remove(\'hide\')']],'工作站':[['机械臂参数','show(0)'],['焊枪参数','show(1)'],['工作台参数','show(2)']],'工件':[['工件调姿','show(3)'],['重置位置','reset()']],'路径规划':[['选择焊缝','show(4)']],'仿真':[['播放 / 暂停','toggle()'],['回到起点','seek(0)']],'通信':[['设备未连接','info(\'网页预览使用本地模型和模拟点云，不连接相机或机器人。\')']],'执行':[['实机执行未启用','info(\'请使用离线仿真查看轨迹。\')']],'帮助':[['预览说明','info()']]}
nav.innerHTML=Object.keys(menus).map((s,i)=>btn(s,'menu('+i+',this)')).join('')
function menu(i,el){drop.innerHTML=Object.values(menus)[i].map(([s,f])=>btn(s,f)).join('');drop.style.left=Math.max(5,Math.min(el.getBoundingClientRect().left,innerWidth-195))+'px';drop.hidden=false}
document.addEventListener('click',e=>{if(!nav.contains(e.target))drop.hidden=true})
tools.innerHTML=[['panel-left','', 'panel()'],['folder-open','导入工件','file.click()'],['rotate-ccw','视图复位','view(0);view(1)'],null,['move-3d','工件调姿','show(3)'],['route','路径规划','show(4)'],['columns-2','双视图','left.classList.remove(\'hide\');right.classList.remove(\'hide\')']].map(x=>x?btn(icon(x[0])+x[1],x[2]):'<hr>').join('')+'<div class="grow"></div>'+btn(icon('play')+'仿真预览','toggle()','primary')
demo();side.scrollTop=0;log('示例任务已就绪，正背面各 1 条焊缝，示意工作角 45°')
function frame(ms){if(playing){t=Math.min(1,t+(ms-prev)/24000*speed.value);update();if(t==1){stop();log('仿真完成')}}prev=ms
 for(let i=0;i<2;i++)if(dirty[i]){
 let c=cams[i],r=renders[i],el=r.domElement,w=el.clientWidth,h=el.clientHeight;if(!w||!h)continue
 let {a,e,k}=views[i],size=Math.max((i?span:2100)*h/w,i?span*.78:2280)/k/2
 c.top=size;c.bottom=-size;c.left=-size*w/h;c.right=-c.left;c.updateProjectionMatrix()
 let target=V(0,0,i?data.position.z+100:-20);c.position.copy(target).add(V(Math.sin(a)*Math.cos(e),-Math.cos(a)*Math.cos(e),Math.sin(e)).multiplyScalar(5000));c.lookAt(target);r.render(scenes[i],c);dirty[i]=false}
 requestAnimationFrame(frame)}
requestAnimationFrame(frame)
// Repaint after the embedded browser attaches or restores its drawing surfaces.
function refreshViews(){dirty[0]=dirty[1]=true}
for(const event of ['pageshow','focus','resize'])window.addEventListener(event,refreshViews)
document.addEventListener('visibilitychange',refreshViews)
for(const ms of [250,800,1800,3500])setTimeout(refreshViews,ms)
