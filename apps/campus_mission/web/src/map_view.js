// SVG uses xMidYMid meet: include its letterboxing when limiting the camera,
// otherwise a wide or tall viewport can still expose a large empty area.
export function constrainMapView(view,{left,width,height},viewport){
 const {zoom,offset}=view;
 const boxWidth=width/zoom,boxHeight=height/zoom;
 const scale=Math.min(viewport.width/boxWidth,viewport.height/boxHeight);
 if(!(scale>0))return view;
 const visible=[viewport.width/scale,viewport.height/scale];
 const center=[offset[0]+left/zoom+boxWidth/2,offset[1]+boxHeight/2];
 const bounded=center.map((value,i)=>{
  const start=i===0?left:0,extent=i===0?width:height;
  // Lock an axis in the center while the whole map fits on that axis.
  if(visible[i]>=extent)return start+extent/2;
  const margin=Math.min(24,(i===0?viewport.width:viewport.height)*.04)/scale;
  return Math.max(start+visible[i]/2-margin,Math.min(start+extent-visible[i]/2+margin,value));
 });
 const next=[bounded[0]-left/zoom-boxWidth/2,bounded[1]-boxHeight/2];
 return next.every((v,i)=>Math.abs(v-offset[i])<1e-7)?view:{zoom,offset:next};
}
