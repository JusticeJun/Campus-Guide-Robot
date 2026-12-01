// Shared projection for labels, live Nav2 paths, pose, and map goal editing.
export function projectMap(p,m){
 const dx=p.x-m.origin[0],dy=p.y-m.origin[1],a=m.origin[2];
 // SVG image coordinates measure from pixel edges. Cell i is centred at i + 0.5.
 const u=(Math.cos(a)*dx+Math.sin(a)*dy)/m.resolution;
 const v=m.height-(-Math.sin(a)*dx+Math.cos(a)*dy)/m.resolution;
 return m.display?.rotation_deg===-90?[v,m.width-u]:[u,v];
}
export function unprojectMap([u,v],m){
 if(m.display?.rotation_deg===-90)[u,v]=[m.width-v,u];
 const x=u*m.resolution,y=(m.height-v)*m.resolution,a=m.origin[2];
 return {x:m.origin[0]+Math.cos(a)*x-Math.sin(a)*y,y:m.origin[1]+Math.sin(a)*x+Math.cos(a)*y};
}
