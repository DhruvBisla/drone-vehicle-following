import * as THREE from './vendor/three/three.module.js';
import { OrbitControls } from './vendor/three/OrbitControls.js';
import { meshFromMuJoCo, verifyProjection } from './replay.js';

const $=s=>document.querySelector(s), V=p=>new THREE.Vector3(...p.slice(0,3));
const Q=q=>new THREE.Quaternion(q[1],q[2],q[3],q[0]);
const colors={current_cv:'#985c40',causal_ctrv:'#35647c'};
let dataset, current, views=[], playing=false, elapsed=0, previous=performance.now();
let selectedIndex=0, maxSteps=0;
let chartLeft=48, chartSpan=920;

function trajectory(points,color){
  return new THREE.Line(new THREE.BufferGeometry().setFromPoints(points.map(V)),new THREE.LineBasicMaterial({color,transparent:true,opacity:.65}));
}

function makeView(mode,data,model){
  const element=document.createElement('article');element.className='run';element.dataset.mode=mode;
  element.innerHTML=`<h2>${mode==='current_cv'?'Constant velocity':'Causal CTRV'}</h2><p class="subtitle"></p>
    <canvas class="world" tabindex="0" aria-label="${mode} recorded world view"></canvas>
    <div class="lower"><div><p class="view-title">Rigid camera · 70° × 45°</p><div class="camera-wrap"><canvas class="camera" aria-label="${mode} recorded rigid-camera view"></canvas><span class="crosshair" aria-hidden="true"></span></div></div>
    <dl class="metrics"><div><dt>Bearing</dt><dd data-field="bearing"></dd></div><div><dt>Requested</dt><dd data-field="requested"></dd></div><div><dt>Whole car</dt><dd data-field="box"></dd></div><div><dt>Recorded state</dt><dd data-field="record"></dd></div></dl></div><p class="timing"></p>`;
  $('#pair').append(element);
  const scene=new THREE.Scene();scene.background=new THREE.Color(0xe2e7e4);
  scene.add(new THREE.HemisphereLight(0xffffff,0xb3b5b1,1.7));
  const sun=new THREE.DirectionalLight(0xffffff,1.8);sun.position.set(-10,-10,20);scene.add(sun);
  const bodies={};
  for(const body of model.bodies){const g=new THREE.Group();g.position.copy(V(body.position));g.quaternion.copy(Q(body.quaternion_wxyz));for(const geom of body.geometries)g.add(meshFromMuJoCo(geom));scene.add(g);bodies[body.name]=g;}
  const trail=trajectory(data.drone,colors[mode]);scene.add(trail);
  const referenceTrail=trajectory(data.pattern_reference_position_world,'#96a39d');scene.add(referenceTrail);
  const marker=new THREE.Mesh(new THREE.SphereGeometry(.18,12,8),new THREE.MeshBasicMaterial({color:0x799181,wireframe:true}));scene.add(marker);
  const worldCanvas=element.querySelector('.world'),cameraCanvas=element.querySelector('.camera');
  const renderers=[worldCanvas,cameraCanvas].map(canvas=>{const r=new THREE.WebGLRenderer({canvas,antialias:true,preserveDrawingBuffer:true});r.setPixelRatio(Math.min(devicePixelRatio,2));r.outputColorSpace=THREE.SRGBColorSpace;r.toneMapping=THREE.ACESFilmicToneMapping;r.toneMappingExposure=1;return r;});
  const outside=new THREE.PerspectiveCamera(45,1,.05,600);outside.up.set(0,0,1);
  const tilt=THREE.MathUtils.degToRad(data.camera.tilt_deg), hx=Math.tan(THREE.MathUtils.degToRad(data.camera.fov_h_deg/2)),hy=Math.tan(THREE.MathUtils.degToRad(data.camera.fov_v_deg/2));
  const camera=new THREE.PerspectiveCamera(data.camera.fov_v_deg,hx/hy,.025,500);
  const basis=new THREE.Matrix4().makeBasis(new THREE.Vector3(0,-1,0),new THREE.Vector3(Math.sin(tilt),0,Math.cos(tilt)),new THREE.Vector3(-Math.cos(tilt),0,Math.sin(tilt)));
  const mount=new THREE.Quaternion().setFromRotationMatrix(basis);
  const controls=new OrbitControls(outside,worldCanvas);controls.enableDamping=true;controls.minDistance=3;controls.maxDistance=120;controls.maxPolarAngle=Math.PI*.49;
  let index=0;
  const middle=()=>V(data.drone[index]).add(V(data.car[index])).multiplyScalar(.5);
  const reset=top=>{controls.target.copy(middle());outside.position.copy(middle()).add(top?new THREE.Vector3(.01,-.01,30):new THREE.Vector3(-15,-19,15));controls.update();};
  function setIndex(sharedIndex){
    const old=middle();index=Math.min(sharedIndex,data.drone.length-1);
    if($('#follow').checked){const delta=middle().sub(old);outside.position.add(delta);controls.target.add(delta);}
    bodies.drone.position.copy(V(data.drone[index]));bodies.drone.quaternion.copy(Q(data.quaternion_wxyz[index]));
    bodies.car.position.copy(V(data.car[index]));bodies.car.rotation.z=data.car[index][6];
    camera.position.copy(V(data.drone[index]));camera.quaternion.copy(Q(data.quaternion_wxyz[index])).multiply(mount);camera.updateMatrixWorld(true);
    marker.position.copy(V(data.pattern_reference_position_world[index]));
    trail.geometry.setDrawRange(0,index+1);referenceTrail.geometry.setDrawRange(0,index+1);
    element.querySelector('[data-field="bearing"]').textContent=`${data.metrics.actual_bearing_deg[index].toFixed(2)}°`;
    element.querySelector('[data-field="requested"]').textContent=`${data.metrics.requested_bearing_deg[index].toFixed(1)}°`;
    const box=element.querySelector('[data-field="box"]');box.textContent=data.metrics.box_visible[index]?'In frame':'Clipped';box.classList.toggle('unavailable',!data.metrics.box_visible[index]);
    const ended=sharedIndex>=data.drone.length-1;
    element.querySelector('[data-field="record"]').textContent=ended?(data.completed?'Completed':'Stopped'):`${data.time_s[index].toFixed(1)} s`;
    const t=data.timeline[index];
    element.querySelector('.timing').textContent=ended?`End of saved record at ${data.time_s[index].toFixed(1)} s.`:t.active_decision<0?`Initial hover. First command ready at ${(t.pending_ready_s??data.delay_s).toFixed(1)} s.`:t.pending_ready_s!==null?`Holding the active input. Pending solve: ${t.pending_submit_s.toFixed(1)} → ${t.pending_ready_s.toFixed(1)} s.`:'Holding the last applied input.';
    element.dataset.sampleIndex=String(index);
  }
  function draw(){
    controls.update();
    for(const [i,canvas] of [worldCanvas,cameraCanvas].entries())if(canvas.width!==Math.round(canvas.clientWidth*renderers[i].getPixelRatio())||canvas.height!==Math.round(canvas.clientHeight*renderers[i].getPixelRatio()))renderers[i].setSize(canvas.clientWidth,canvas.clientHeight,false);
    outside.aspect=worldCanvas.clientWidth/Math.max(1,worldCanvas.clientHeight);outside.updateProjectionMatrix();
    renderers[0].render(scene,outside);
    bodies.drone.visible=trail.visible=referenceTrail.visible=marker.visible=false;
    renderers[1].render(scene,camera);
    bodies.drone.visible=trail.visible=referenceTrail.visible=marker.visible=true;
  }
  const projectionError=verifyProjection(data);element.dataset.projectionError=String(projectionError);
  element.querySelector('.subtitle').textContent=`Full-record bearing RMS ${data.metrics.bearing_rms_deg.toFixed(2)}° · ${data.completed?'complete':'partial'} ${data.time_s.at(-1).toFixed(1)} s`;
  reset(false);setIndex(0);
  return {setIndex,draw,reset,dispose(){controls.dispose();renderers.forEach(r=>r.dispose());scene.traverse(o=>{o.geometry?.dispose();if(o.material)for(const m of Array.isArray(o.material)?o.material:[o.material])m.dispose();});}};
}

function chart(){
  const runs=Object.values(current.runs),end=Math.max(...runs.map(r=>r.time_s.at(-1)));
  // One SVG unit matches one CSS pixel, including on narrow screens. Scaling a
  // fixed desktop viewBox made the old axis labels only 4 px tall on mobile.
  const width=Math.max(280,Math.round($('#bearing').clientWidth));
  $('#bearing').setAttribute('viewBox',`0 0 ${width} 225`);
  chartLeft=48;chartSpan=width-chartLeft-16;
  const values=runs.flatMap(r=>[...r.metrics.actual_bearing_deg,...r.metrics.requested_bearing_deg]);
  const bound=Math.max(5,Math.ceil(Math.max(...values.map(Math.abs))/5)*5),x=t=>chartLeft+t/end*chartSpan,y=v=>100-v/bound*73;
  let text='';
  for(const value of [-bound,0,bound])text+=`<line x1="${chartLeft}" y1="${y(value)}" x2="${width-16}" y2="${y(value)}" stroke="#dce2df"/><text x="${chartLeft-10}" y="${y(value)+4}" text-anchor="end" fill="#617075">${value}°</text>`;
  for(const value of [0,6,12,18].filter(t=>t<=end))text+=`<text x="${x(value)}" y="193" text-anchor="middle" fill="#617075">${value} s</text>`;
  for(const [mode,d] of Object.entries(current.runs)){
    const path=d.time_s.map((t,i)=>`${i?'L':'M'}${x(t).toFixed(2)},${y(d.metrics.actual_bearing_deg[i]).toFixed(2)}`).join(' ');
    text+=`<path d="${path}" fill="none" stroke="${colors[mode]}" stroke-width="2.5"/>`;
  }
  const requested=runs[0].time_s.map((t,i)=>`${i?'L':'M'}${x(t).toFixed(2)},${y(runs[0].metrics.requested_bearing_deg[i]).toFixed(2)}`).join(' ');
  text+=`<path d="${requested}" fill="none" stroke="#62736a" stroke-width="1.5" stroke-dasharray="5 4"/><line id="chart-cursor" x1="${chartLeft}" y1="18" x2="${chartLeft}" y2="177" stroke="#273b47" stroke-width="1"/>`;
  text+='<text x="48" y="219" fill="#985c40">CV</text><text x="85" y="219" fill="#35647c">Causal CTRV</text><text x="185" y="219" fill="#62736a">- - Requested</text>';
  $('#bearing').innerHTML=`<g font-family="system-ui,sans-serif" font-size="13">${text}</g>`;
}

function setIndex(k){selectedIndex=k;views.forEach(v=>v.setIndex(k));$('#time').value=k;const t=k*.1;$('#clock').textContent=`${t.toFixed(1)} / ${(maxSteps*.1).toFixed(1)} s`;const x=chartLeft+k/Math.max(1,maxSteps)*chartSpan;$('#chart-cursor')?.setAttribute('x1',x);$('#chart-cursor')?.setAttribute('x2',x);}
function play(value){playing=value;$('#play').textContent=value?'Pause':'Play';$('#play').setAttribute('aria-pressed',String(value));previous=performance.now();}
function selectRoute(){
  play(false);views.forEach(v=>v.dispose());views=[];$('#pair').replaceChildren();
  current=dataset.routes.find(r=>r.id===$('#route').value);
  for(const [mode,data] of Object.entries(current.runs))views.push(makeView(mode,data,current.scene));
  maxSteps=Math.max(...Object.values(current.runs).map(r=>r.drone.length-1));$('#time').max=maxSteps;
  const delay=Object.values(current.runs)[0].delay_s;
  $('#conditions').textContent=`Rear shot · ${Math.round(delay*1000)} ms prescribed compute delay · ${Math.round(Math.max(.1,delay)*1000)} ms control update · 100 ms vehicle messages`;
  $('#timing-description').textContent=delay?`Each optimization starts with the newest available state and predicts through the ${Math.round(delay*1000)} ms waiting interval under the held input. Its plan begins at command application. Inputs are held in ${Math.round(delay*1000)} ms blocks to match execution. The physical simulation keeps advancing during the wait.`:'This development data set has zero prescribed compute delay and 100 ms control updates. It is not the combined delay validation.';
  $('#provenance').textContent=`Archive: ${dataset.study}. Audit SHA-256: ${dataset.audit_sha256}.`;
  chart();elapsed=0;setIndex(0);$('#status').textContent='';document.body.dataset.ready='true';
}

async function initialize(){
  try{const response=await fetch('assets/delay-demo/comparison.json');if(!response.ok)throw new Error('Audited comparison data are not available yet.');dataset=await response.json();if(dataset.kind!=='audited recorded CV/CTRV comparison')throw new Error('Unknown comparison format.');selectRoute();$('#play').disabled=$('#time').disabled=false;}
  catch(e){$('#status').textContent=`Replay unavailable: ${e.message}`;document.body.dataset.ready='false';console.error(e);}
}
$('#route').addEventListener('change',selectRoute);$('#play').addEventListener('click',()=>{if(selectedIndex===maxSteps){elapsed=0;setIndex(0);}play(!playing);});
$('#time').addEventListener('input',()=>{play(false);elapsed=Number($('#time').value)*.1;setIndex(Number($('#time').value));});
$('#reset').addEventListener('click',()=>views.forEach(v=>v.reset(false)));$('#top').addEventListener('click',()=>views.forEach(v=>v.reset(true)));
new ResizeObserver(()=>{if(current){chart();setIndex(selectedIndex);}}).observe($('#bearing'));
function frame(now){const delta=Math.max(0,Math.min((now-previous)/1000,.1));previous=now;if(!document.hidden){if(playing){elapsed=Math.min(maxSteps*.1,elapsed+delta*Number($('#speed').value));const index=Math.min(maxSteps,Math.floor((elapsed+1e-9)/.1));if(index!==selectedIndex)setIndex(index);if(index===maxSteps)play(false);}views.forEach(v=>v.draw());}requestAnimationFrame(frame);}
initialize();requestAnimationFrame(frame);
