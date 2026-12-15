import * as T from './vendor/three.module.min.js';
import { GLTFLoader } from './vendor/GLTFLoader.js';
import { softwareRenderer } from './software.js';
import { rotate, simulateFlight, strike } from './flight.js';

const vector = values => new T.Vector3(...values);
const vec = (x, y, z) => new T.Vector3(x, y, z);
const drawSize = new T.Vector2();
const diffuse = (color, options = {}) => new T.MeshStandardMaterial({ color, roughness: .88, ...options });
const ink = (color, options = {}) => new T.MeshBasicMaterial({ color, ...options });

export async function makeStudio(canvas) {
  const shot = await new GLTFLoader().loadAsync('./kick-smash.glb?revision=kick-flight');
  const clip = shot.animations[0];
  const swingStops = shot.scene.userData.phases.slice(0,5);
  const radius = shot.scene.userData.ballRadius;
  const [start, setup, , impact, release] = swingStops;
  const duration = clip.duration;
  shot.scene.traverse(mesh => { if (mesh.isSkinnedMesh) mesh.frustumCulled = false; });
  const mixer = new T.AnimationMixer(shot.scene);
  const action = mixer.clipAction(clip).play();
  action.paused = true;
  function pose(time) {
    // LoopOnce with an explicit local time keeps the last pose and makes seeking reversible.
    action.time = time;
    mixer.update(0);
    shot.scene.updateMatrixWorld(true);
  }
  const head = shot.scene.getObjectByName('RacketHead');
  const surface = shot.scene.getObjectByName('ContactSurface');
  const outward = shot.scene.getObjectByName('ContactNormal');
  const at = node => node.getWorldPosition(new T.Vector3());
  const hips = shot.scene.getObjectByName('Pelvis');
  pose(impact-.11);
  const startBrush = at(surface);
  pose(impact);
  // Read the exported markers before attaching the scene to the reflected court.
  const face = at(surface);
  const normal = at(outward).sub(face).normalize();
  const contact = face.clone().addScaledVector(normal,radius);

  const incoming = [vec(.70,1.32,6.00), vec(-1.23,4.78,-.77), contact];
  const lob = new T.CatmullRomCurve3(incoming, false, 'catmullrom', .47);
  const initialBall = incoming[0].clone().addScaledVector(lob.getTangent(0),-1.6);
  const incomingSegments = [
    { start, end: setup, curve: new T.LineCurve3(initialBall,incoming[0]) },
    { start: setup, end: impact, curve: lob },
  ];
  const incomingSpin = [0,0,5];
  const contactOrientation = [Math.sin(.18),0,0,Math.cos(.18)];
  const tangentWindow = .0001;
  const incomingVelocity = contact.clone().sub(lob.getPoint(1-tangentWindow))
    .multiplyScalar(1/((impact-setup)*tangentWindow));
  const launch = strike(incomingVelocity.toArray(),incomingSpin,normal.toArray(),
    face.sub(startBrush).toArray(),radius);
  const flight = simulateFlight({ time:impact, until:duration, position:contact.toArray(),
    ...launch, orientation:contactOrientation, radius });
  const { floor, glass, exit } = flight.events;
  const stops = [...swingStops,floor.after.time,glass.after.time,exit.after.time];

  function ballAt(time) {
    if (time>=impact) return flight.at(time);
    const segment = time<=setup ? incomingSegments[0] : incomingSegments[1];
    const u = T.MathUtils.clamp((time-segment.start)/(segment.end-segment.start), 0, 1);
    return {
      position:segment.curve.getPoint(u).toArray(),
      orientation:rotate(contactOrientation,incomingSpin,time-impact),
    };
  }

  const context = canvas.getContext('2d');
  const webCanvas = document.createElement('canvas');
  let renderer;
  if (!new URLSearchParams(location.search).has('software')) {
    try {
      const gl = webCanvas.getContext('webgl2', { alpha: true, antialias: true })
        || webCanvas.getContext('webgl', { alpha: true, antialias: true });
      if (gl) renderer = new T.WebGLRenderer({ canvas: webCanvas, context: gl, alpha: true, antialias: true });
    } catch (error) {
      console.warn('Using the software renderer.', error);
    }
  }
  webCanvas.addEventListener('webglcontextlost', event => {
    event.preventDefault();
    renderer = undefined;
    if (lastView) render(lastView);
  });
  const scene = new T.Scene();
  const camera = new T.PerspectiveCamera(20,1,1,90);
  const court = new T.Group();
  scene.add(court);
  // Court X is hitter-right. Reflect court-forward into the right-handed camera space.
  court.scale.z = -1;
  const equipment = new T.Group();
  court.add(equipment, shot.scene);
  action.setLoop(T.LoopOnce, 1);
  action.clampWhenFinished = true;
  scene.add(new T.HemisphereLight(0xfffbf4,0xa0c9d4,1.85));
  for (const [x,y,z,brightness] of [[4,7,3,2],[-3,4,-4,1.4]]) {
    const lamp = new T.DirectionalLight(0xfff9e9,brightness);
    lamp.position.set(x,y,z);
    scene.add(lamp);
  }

  function box(size, position, material, parent=court) {
    const mesh = new T.Mesh(new T.BoxGeometry(...size), material);
    mesh.position.copy(vector(position));
    parent.add(mesh);
    return mesh;
  }
  const deepTeal = diffuse(0x287a7d);
  const turf = diffuse(0x3c9394);
  const stripes = diffuse(0x3e9596);
  const lines = diffuse(0xe4f6e8);
  const frame = diffuse(0x3c656a);
  const glassMaterial = ink(0x5ca7ac, { transparent: true, opacity: .14, depthWrite: false, side: T.DoubleSide });
  box([10.24,.15,20.24],[0,-.085,0],deepTeal);
  box([10,.012,20],[0,-.008,0],turf);
  for (let z=-9;z<10;z+=2) box([9.99,.001,.99],[0,.0001,z-.5],stripes);
  for (const z of [-6.95,6.95]) box([10,.002,.045],[0,.002,z],lines);
  box([.045,.002,13.9],[0,.002,0],lines);

  function grid(segments, color, opacity) {
    const geometry = new T.BufferGeometry();
    geometry.setAttribute('position',new T.Float32BufferAttribute(segments.flat(2),3));
    return new T.LineSegments(geometry,new T.LineBasicMaterial({color,transparent:true,opacity}));
  }
  const walls = [];
  function wall(a, b, name, rear) {
    const group = new T.Group();
    group.name = name;
    court.add(group);
    const [x0,z0] = a, [x1,z1] = b;
    const length = Math.hypot(x1-x0,z1-z0);
    const east = x1!==x0;
    const line = (distance,y) => [T.MathUtils.lerp(x0,x1,distance/length),y,T.MathUtils.lerp(z0,z1,distance/length)];
    const glassLength = rear ? length : 4;
    const glassStart = length-glassLength;
    walls.push({group, a:line(0,0), b:line(length,0), center:line(length*.5,0),
      glassStart:line(glassStart,0), rear});
    box(east?[glassLength,3,.018]:[.018,3,glassLength],line(glassStart+glassLength/2,1.5),glassMaterial,group);
    const top = rear ? 4 : 3;
    for (let p=0; p<=length; p+=2) box([.048,top,.048],line(p,top/2),frame,group);
    box(east?[length,.044,.040]:[.040,.044,length],line(length*.5,top),frame,group);
    const rails = [];
    if (rear) rails.push([line(0,3),line(length,3)]);
    group.add(grid(rails,0x214950,.65));
    const segments = [];
    const panel = (lo,hi,y0,y1) => {
      for (let x=lo; x<=hi+.01; x+=.16) segments.push([line(x,y0),line(x,y1)]);
      for (let y=y0; y<y1; y+=.16) segments.push([line(lo,y),line(hi,y)]);
    };
    if (rear) panel(0,length,3,4);
    else panel(0,glassStart,.08,top);
    group.add(grid(segments,0x24656a,.38));
  }
  // The court is open behind the hitter and along both sides up to the net.
  wall([-5,10],[5,10],'Rear glass · opposing end',true);
  wall([-5,0],[-5,10],'Left side enclosure · opposing half',false);
  wall([5,0],[5,10],'Right side enclosure · opposing half',false);

  const net = new T.Group();
  net.name = 'Net';
  court.add(net);
  const netHeight = x => .88+.04*(x/5)**2;
  for (const x of [-5,5]) box([.065,.97,.065],[x,.485,0],frame,net);
  const meshLines = [];
  for (let i=-50; i<=50; i++) meshLines.push([[i/10,.02,0],[i/10,netHeight(i/10),0]]);
  for (let j=1; j<=8; j++) meshLines.push([[-5,j*.1,0],[5,j*.1,0]]);
  net.add(grid(meshLines,0x173f47,.53));
  const tape = Array.from({length:25}, (_,i) => vec(-5+i*10/24,netHeight(-5+i*10/24),0));
  function tube(points, size, material, parent=court, segments=points.length-1) {
    const curve = new T.CatmullRomCurve3(points);
    const object = new T.Mesh(new T.TubeGeometry(curve,segments,size,5),material);
    parent.add(object);
    return object;
  }
  tube(tape,.021,lines,net);
  const shadowCanvas = document.createElement('canvas');
  shadowCanvas.width = shadowCanvas.height = 64;
  const shadowContext = shadowCanvas.getContext('2d');
  const fade = shadowContext.createRadialGradient(32,32,1,32,32,32);
  fade.addColorStop(0,'rgba(8,28,30,.43)');
  fade.addColorStop(1,'rgba(8,28,30,0)');
  shadowContext.fillStyle = fade;
  shadowContext.fillRect(0,0,64,64);
  const shadowTex = new T.CanvasTexture(shadowCanvas);
  shadowTex.colorSpace = T.SRGBColorSpace;
  const shadow = new T.Mesh(new T.PlaneGeometry(1.80,1.15),
    ink(0xffffff,{map:shadowTex,transparent:true,depthWrite:false,side:T.DoubleSide}));
  shadow.rotation.x = -Math.PI/2;
  court.add(shadow);

  const trace = new T.Group();
  const sampleFrom = impact-.13;
  const sampleUntil = release+.23;
  const traceCount = 49;
  const samples = [];
  for (let i=0; i<traceCount; i++) {
    pose(T.MathUtils.lerp(sampleFrom,sampleUntil,i/(traceCount-1)));
    samples.push(court.worldToLocal(at(head)));
  }
  court.add(trace);
  const annotation = ink(0xec641f,{depthTest:false,depthWrite:false,transparent:true,opacity:.93});
  const brushCurve = new T.CatmullRomCurve3(samples);
  // Tube rings follow equally spaced animation samples rather than equal distances.
  brushCurve.getPointAt = (t, target) => brushCurve.getPoint(t,target);
  brushCurve.getTangentAt = (t, target) => brushCurve.getTangent(t,target);
  const brushGeometry = new T.TubeGeometry(brushCurve,traceCount-1,.0038,6);
  const brush = new T.Mesh(brushGeometry,annotation);
  brush.renderOrder = 5;
  trace.add(brush);
  const tipLength = .035;
  const brushTip = new T.Mesh(new T.ConeGeometry(.012,tipLength,12),annotation);
  brushTip.renderOrder = 5;
  trace.add(brushTip);
  const traceUp = vec(0,1,0);

  const ballPath = new T.Group();
  const thinPath = new T.Group();
  const limePath = ink(0xd2ef47);
  const lobPath = ink(0x346380);
  court.add(ballPath,thinPath);
  const pathStops = [impact,floor.after.time,glass.after.time,Math.min(duration,exit.after.time+.22)];
  const ballCurves = incomingSegments.map(({curve}) => curve.getPoints(85));
  for (let i=1; i<pathStops.length; i++) {
    const from = pathStops[i-1], to = pathStops[i];
    const steps = Math.ceil((to-from)/.012);
    ballCurves.push(Array.from({length:steps+1},(_,j) =>
      vector(flight.at(T.MathUtils.lerp(from,to,j/steps)).position)));
  }
  ballCurves.forEach((points,i) => {
    if (i<2) {
      for (let j=0; j<points.length-4; j+=5) tube(points.slice(j,j+3),.020,lobPath,ballPath);
    } else {
      tube(points,.023,limePath,ballPath);
    }
    const geometry = new T.BufferGeometry().setFromPoints(points);
    const material = i < 2
      ? new T.LineDashedMaterial({color:0x365f7a,dashSize:.14,gapSize:.13,transparent:true,opacity:.50})
      : new T.LineBasicMaterial({color:0xc2e143,transparent:true,opacity:.75});
    const line = new T.Line(geometry,material);
    line.computeLineDistances();
    thinPath.add(line);
  });
  const bounceRing = new T.Mesh(new T.TorusGeometry(.165,.021,8,36),limePath);
  bounceRing.rotation.x = Math.PI/2;
  bounceRing.position.fromArray(floor.after.position).setY(.014);
  ballPath.add(bounceRing);
  const glassRing = bounceRing.clone();
  glassRing.rotation.x = 0;
  glassRing.position.fromArray(glass.after.position);
  ballPath.add(glassRing);
  const ringCurves = [bounceRing,glassRing].map(ring => Array.from({length:29},(_,i) => {
    const angle = 2*Math.PI*i/28;
    return vec(.165*Math.cos(angle),.165*Math.sin(angle),0)
      .applyQuaternion(ring.quaternion).add(ring.position);
  }));

  const ball = new T.Group();
  ball.name = 'Padel ball';
  const felt = new T.Mesh(new T.SphereGeometry(radius,24,16),diffuse(0xdafa22));
  ball.add(felt);
  const seam = ink(0xffffd6);
  for (const sign of [-1,1]) {
    const points = Array.from({length:37},(_,i) => {
      const theta = i*Math.PI*2/36;
      const x = sign*(.47+.12*Math.cos(2*theta));
      const span = Math.sqrt(1-x*x);
      return vec(x,span*Math.sin(theta),span*Math.cos(theta)).multiplyScalar(radius);
    });
    tube(points,.0012,seam,ball);
  }
  equipment.add(ball);
  const markerImage = document.createElement('canvas');
  markerImage.width = markerImage.height = 32;
  const markerPaint = markerImage.getContext('2d');
  markerPaint.fillStyle = '#224544';
  markerPaint.beginPath();
  markerPaint.arc(16,16,15,0,Math.PI*2);
  markerPaint.fill();
  markerPaint.fillStyle = '#e9ff70';
  markerPaint.beginPath();
  markerPaint.arc(16,16,11,0,Math.PI*2);
  markerPaint.fill();
  const markerTexture = new T.CanvasTexture(markerImage);
  markerTexture.colorSpace = T.SRGBColorSpace;
  const lead = new T.Sprite(new T.SpriteMaterial({
    map:markerTexture,depthTest:false,depthWrite:false,sizeAttenuation:false,
  }));
  lead.name = 'Full court ball marker';
  lead.renderOrder = 8;
  court.add(lead);

  const soil = new T.Group();
  soil.add(shot.scene, equipment);
  court.add(soil);
  const cpu = softwareRenderer(soil,camera);
  const bg = [0xdef0e9,0x9bceca];
  let lastView;
  function render(view) {
    lastView = view;
    const {time, preset, yaw, pitch, target, zoom, path} = view;
    const {width:w, height:h} = canvas.getBoundingClientRect();
    if (w<1 || h<1) return;
    const density = Math.min(window.devicePixelRatio || 1, 2);
    const dw = Math.round(w*density), dh = Math.round(h*density);
    if (canvas.width!==dw || canvas.height!==dh) {
      canvas.width = dw;
      canvas.height = dh;
    }
    const mobile = matchMedia('(max-width:680px)').matches;
    const area = mobile?w:w*.68;
    const full = preset==='court';
    const close = preset==='racket';
    const base = zoom*(full ? Math.min(area/26,h/22.6) : close ? Math.min(area/1.05,h/1.25) : Math.min(area/2.92,h/3.03));
    const focus = vector(target);
    const eye = vec(Math.sin(yaw)*Math.cos(pitch),Math.sin(pitch),-Math.cos(yaw)*Math.cos(pitch));
    const right = vec(Math.cos(yaw),0,Math.sin(yaw));
    const up = eye.clone().cross(right).negate();
    const distance = 25;
    camera.position.copy(focus).addScaledVector(eye,distance);
    camera.position.z *= -1;
    camera.lookAt(focus.x,focus.y,-focus.z);
    camera.fov = T.MathUtils.radToDeg(2*Math.atan(h/(2*distance*base)));
    camera.aspect = w/h;
    camera.setViewOffset(w,h,area*.51-w*.5,h*.01,w,h);
    camera.updateProjectionMatrix();
    camera.updateMatrixWorld();

    pose(time);
    court.updateMatrixWorld(true);
    shadow.position.copy(at(hips));
    shadow.position.z *= -1;
    shadow.position.y = .008;
    const ballPose = ballAt(time);
    ball.position.fromArray(ballPose.position);
    ball.quaternion.fromArray(ballPose.orientation);
    lead.position.copy(ball.position);
    lead.scale.setScalar(12/h * 2*Math.tan(T.MathUtils.degToRad(camera.fov)/2));
    lead.visible = full;
    ballPath.visible = path && full;
    thinPath.visible = path && !full;
    for (const wall of walls) {
      const front = new T.Vector3(...wall.center).sub(focus).dot(eye)>0;
      wall.group.visible = !front || (full && !wall.rear);
    }
    trace.visible = time>=impact-.087 && time<=release+.34;
    if (trace.visible) {
      const t = Math.min(sampleUntil,Math.max(impact+.024,time));
      const progress = (t-sampleFrom)/(sampleUntil-sampleFrom);
      const segments = Math.floor(progress*(traceCount-1));
      brushGeometry.setDrawRange(0,segments*36);
      const tangent = brushCurve.getTangent(progress);
      const point = t===time ? court.worldToLocal(at(head)) : brushCurve.getPoint(progress);
      brushTip.position.copy(point).addScaledVector(tangent,-tipLength/2);
      brushTip.quaternion.setFromUnitVectors(traceUp,tangent);
    }

    context.setTransform(density,0,0,density,0,0);
    const gradient = context.createLinearGradient(0,0,0,h);
    gradient.addColorStop(0,'#def0e9');
    gradient.addColorStop(1,'#9bceca');
    context.fillStyle = gradient;
    context.fillRect(0,0,w,h);
    canvas.dataset.renderer = renderer?'webgl':'software';
    if (renderer) {
      renderer.getSize(drawSize);
      if (drawSize.x!==dw || drawSize.y!==dh) renderer.setSize(dw,dh,false);
      renderer.render(scene,camera);
      context.drawImage(webCanvas,0,0,w,h);
      return;
    }
    const project = point => {
      const p = vector(point).sub(focus);
      const ratio = base*distance/(distance-p.dot(eye));
      return [w-area*.51+p.dot(right)*ratio,h*.49-p.dot(up)*ratio];
    };
    drawCourt2d(context,project,walls,full);
    const polyline = (positions, paint, width) => {
      context.beginPath();
      positions.forEach((p,i) => {
        const [x,y] = project(p.toArray());
        if (i) context.lineTo(x,y); else context.moveTo(x,y);
      });
      context.lineWidth = width;
      context.strokeStyle = paint;
      context.stroke();
    };
    if (path) {
      context.setLineDash([4,5]);
      ballCurves.slice(0,2).forEach(curve => polyline(curve,'#416b85',1.5));
      context.setLineDash([]);
      ballCurves.slice(2).forEach(curve => polyline(curve,'#d7fa58',2));
      if (full) ringCurves.forEach(curve => polyline(curve,'#d7fa58',2));
    }
    scene.updateMatrixWorld(true);
    cpu(context,w,h,density);
    if (trace.visible) {
      const end = brushTip.position.clone().addScaledVector(traceUp.clone().applyQuaternion(brushTip.quaternion),tipLength/2);
      const segments = brushGeometry.drawRange.count/36;
      polyline([...samples.slice(0,segments+1),end],'#ee6f29',2.5);
      const [x,y] = project(end.toArray()), [px,py] = project(brushTip.position.toArray());
      const a = Math.atan2(y-py,x-px);
      context.fillStyle = '#ee6f29';
      context.beginPath();
      context.moveTo(x,y);
      context.lineTo(x-8*Math.cos(a-.45),y-8*Math.sin(a-.45));
      context.lineTo(x-8*Math.cos(a+.45),y-8*Math.sin(a+.45));
      context.closePath();
      context.fill();
    }
    if (full) {
      const [x,y] = project(ball.position.toArray());
      context.fillStyle = '#e8ff66';
      context.beginPath();
      context.arc(x,y,5.5,0,Math.PI*2);
      context.fill();
      context.strokeStyle = '#224544';
      context.lineWidth = 1.4;
      context.stroke();
    }
  }

  return { stops, duration, render };
}

function drawCourt2d(ctx, project, walls, full) {
  const poly = (pts,color,open=false) => {
    ctx.beginPath();
    for (let i=0;i<pts.length;i++) {
      const [x,y] = project(pts[i]);
      if (i) ctx.lineTo(x,y); else ctx.moveTo(x,y);
    }
    if (open) { ctx.strokeStyle = color; ctx.stroke(); }
    else { ctx.closePath(); ctx.fillStyle = color; ctx.fill(); }
  };
  const corners = (s,l,y=0) => [[-s,y,-l],[s,y,-l],[s,y,l],[-s,y,l]];
  poly(corners(5.12,10.12,-.06),'#367c80');
  poly(corners(5,10),'#60a9a8');
  for (let i=-10;i<10;i+=2) poly([[-5,.001,i],[5,.001,i],[5,.001,i+1],[-5,.001,i+1]],'#ffffff0c');
  ctx.lineWidth = 1.4;
  for (const z of [-6.95,6.95]) poly([[-5,0,z],[5,0,z]],'#e5fbef',true);
  poly([[0,0,-6.95],[0,0,6.95]],'#e5fbef',true);
  for (const wall of walls) {
    if (!wall.group.visible) continue;
    const {a,b,glassStart} = wall;
    const y = wall.rear ? 4 : 3;
    poly([glassStart,b,[b[0],3,b[2]],[glassStart[0],3,glassStart[2]]],'#376a6d13');
    poly([[a[0],y,a[2]],[b[0],y,b[2]]],'#3e6e72a0',true);
    for(let i=0;i<=5;i++) {
      const t=i/5;
      const p=[T.MathUtils.lerp(a[0],b[0],t),0,T.MathUtils.lerp(a[2],b[2],t)];
      poly([p,[p[0],y,p[2]]],'#3e6e7273',true);
    }
  }
  if (full) poly([[-5,0,0],[5,0,0],[5,.92,0],[-5,.92,0]],'#28545165');
  poly([[-5,.92,0],[0,.88,0],[5,.92,0]],'#f7ffec',true);
}
