import * as T from './vendor/three.module.min.js';

// The fallback skins and rasterizes the exported athlete, racket and ball at the current pose.
export function softwareRenderer(group, camera) {
  const surface = document.createElement('canvas');
  const paint = surface.getContext('2d');
  const images = new WeakMap();
  const meshCaches = new WeakMap();
  const model = new T.Vector3(), point = new T.Vector3(), normal = new T.Vector3();
  const light = new T.Vector3(.45,.81,.39).normalize();
  const matrix = new T.Matrix4(), rotation = new T.Matrix3();
  let output, depthBuffer;

  function texture(map) {
    if (!map?.image) return null;
    if (images.has(map)) return images.get(map);
    const image = map.image;
    const source = document.createElement('canvas');
    const {width,height} = image;
    source.width = width;
    source.height = height;
    const read = source.getContext('2d',{willReadFrequently:true});
    read.drawImage(image,0,0);
    const sample = {width,height,texels:read.getImageData(0,0,width,height).data,flipY:map.flipY};
    images.set(map,sample);
    return sample;
  }

  return function render(ctx,w,h,density) {
    const ratio = Math.min(density,1.30);
    const width = Math.round(w*ratio), height = Math.round(h*ratio);
    if (!output || width!==surface.width || height!==surface.height) {
      surface.width = width;
      surface.height = height;
      output = paint.createImageData(width,height);
      depthBuffer = new Float32Array(width*height);
    }
    const pixels = output.data;
    pixels.fill(0);
    depthBuffer.fill(Infinity);
    group.traverseVisible(mesh => {
      if (!mesh.isMesh) return;
      const {geometry, material} = mesh;
      const {position, normal:normals, uv} = geometry.attributes;
      const indices = geometry.index?.array;
      const data = texture(material.map);
      const color = material.color.clone().convertLinearToSRGB().multiplyScalar(255);
      matrix.multiplyMatrices(camera.projectionMatrix,camera.matrixWorldInverse).multiply(mesh.matrixWorld);
      rotation.getNormalMatrix(mesh.matrixWorld);
      let vertices = meshCaches.get(mesh);
      if (!vertices) {
        vertices = new Float32Array(position.count*6);
        meshCaches.set(mesh,vertices);
      }
      if (mesh.isSkinnedMesh) mesh.skeleton.update();
      for (let i=0; i<position.count; i++) {
        model.fromBufferAttribute(position,i);
        normal.fromBufferAttribute(normals,i);
        if (mesh.isSkinnedMesh) {
          point.copy(model).addScaledVector(normal,.025);
          mesh.applyBoneTransform(i,model);
          mesh.applyBoneTransform(i,point);
          normal.copy(point).sub(model);
        }
        point.copy(model).applyMatrix4(matrix);
        normal.applyMatrix3(rotation).normalize();
        const j=i*6;
        vertices[j]=(point.x+1)*width/2;
        vertices[j+1]=(1-point.y)*height/2;
        vertices[j+2]=point.z;
        vertices[j+3]=.75+.32*Math.max(0,normal.dot(light))+.11*normal.y;
        vertices[j+4]=uv?.getX(i)??0;
        vertices[j+5]=uv?.getY(i)??0;
      }
      const count = indices ? indices.length : position.count;
      for (let i=0; i<count; i+=3) {
        const a=6*(indices?indices[i]:i), b=6*(indices?indices[i+1]:i+1), c=6*(indices?indices[i+2]:i+2);
        const ax=vertices[a],ay=vertices[a+1],bx=vertices[b],by=vertices[b+1],cx=vertices[c],cy=vertices[c+1];
        const area=(by-cy)*(ax-cx)+(cx-bx)*(ay-cy);
        if (Math.abs(area)<.00001) continue;
        const left=Math.max(0,Math.ceil(Math.min(ax,bx,cx))),right=Math.min(width-1,Math.floor(Math.max(ax,bx,cx)));
        const top=Math.max(0,Math.ceil(Math.min(ay,by,cy))),bottom=Math.min(height-1,Math.floor(Math.max(ay,by,cy)));
        for (let y=top; y<=bottom; y++) {
          for (let x=left; x<=right; x++) {
            const u=((by-cy)*(x-cx)+(cx-bx)*(y-cy))/area;
            const v=((cy-ay)*(x-cx)+(ax-cx)*(y-cy))/area;
            const k=1-u-v;
            if (u<0 || v<0 || k<0) continue;
            const index=y*width+x;
            const z=u*vertices[a+2]+v*vertices[b+2]+k*vertices[c+2];
            if (z>=depthBuffer[index]) continue;
            depthBuffer[index]=z;
            const lighting=u*vertices[a+3]+v*vertices[b+3]+k*vertices[c+3];
            let r=color.r,g=color.g,blue=color.b;
            if (data) {
              const uu = T.MathUtils.clamp(u*vertices[a+4]+v*vertices[b+4]+k*vertices[c+4],0,1);
              const vv = T.MathUtils.clamp(u*vertices[a+5]+v*vertices[b+5]+k*vertices[c+5],0,1);
              const tx = Math.round((data.width-1)*uu);
              const ty = Math.round((data.height-1)*(data.flipY?1-vv:vv));
              const offset=4*(ty*data.width+tx);
              r=data.texels[offset];g=data.texels[offset+1];blue=data.texels[offset+2];
            }
            pixels[4*index]=r*lighting;
            pixels[4*index+1]=g*lighting;
            pixels[4*index+2]=blue*lighting;
            pixels[4*index+3]=255;
          }
        }
      }
    });
    paint.putImageData(output,0,0);
    ctx.drawImage(surface,0,0,w,h);
  };
}
