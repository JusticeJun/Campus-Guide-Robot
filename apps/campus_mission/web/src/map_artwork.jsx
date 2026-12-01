import React from 'react';
import {projectMap} from './map_coordinates.js';

// This illustration shares the ROS world projection with every route and marker.
// Rounded edges / roof details are cartographic symbols, never occupancy data.
function rounded(points,radius=22){
 const corners=points.map((p,i)=>{
  const before=points[(i+points.length-1)%points.length],after=points[(i+1)%points.length];
  const a=Math.hypot(before[0]-p[0],before[1]-p[1]),b=Math.hypot(after[0]-p[0],after[1]-p[1]);
  const r=Math.min(radius,a/3,b/3);
  return {p,enter:p.map((v,j)=>v+(before[j]-v)*r/(a||1)),exit:p.map((v,j)=>v+(after[j]-v)*r/(b||1))};
 });
 return corners.map((c,i)=>`${i?'L':'M'} ${c.enter} Q ${c.p} ${c.exit}`).join(' ')+' Z';
}

export function MapArtwork({map,width,height,occupancyUrl}){
 const regions=(map.display?.regions||[]).map(r=>({...r,xy:r.points.map(([x,y])=>projectMap({x,y},map))}));
 const paving=regions.filter(r=>r.kind==='walkway'||r.kind==='plaza').map(r=>rounded(r.xy,32));
 const ordered=['paving_layer','gray_plaza','island','landscape_obstacle','planter','rotary','parking','building','context_building','entrance'].flatMap(kind=>kind==='paving_layer'?[{kind}]:regions.filter(r=>r.kind===kind));
 return <g className="campus-artwork" pointerEvents="none" aria-label="캠퍼스 안내 지도">
  <defs>
   <filter id="campus-known-free" colorInterpolationFilters="sRGB"><feComponentTransfer><feFuncR type="discrete" tableValues="0 0 0 0 0 0 0 0 0 1"/><feFuncG type="discrete" tableValues="0 0 0 0 0 0 0 0 0 1"/><feFuncB type="discrete" tableValues="0 0 0 0 0 0 0 0 0 1"/></feComponentTransfer></filter>
   <mask id="campus-known-ground" maskUnits="userSpaceOnUse" x="0" y="0" width={width} height={height} style={{maskType:'luminance'}}>{occupancyUrl&&<image href={occupancyUrl} width={map.width} height={map.height} transform={map.display?.rotation_deg===-90?`translate(0 ${map.width}) rotate(-90)`:undefined} filter="url(#campus-known-free)"/>}</mask>
   <mask id="campus-paving-union" maskUnits="userSpaceOnUse" x={-width} y={-height} width={width*3} height={height*3}>{paving.map((d,i)=><path key={i} d={d} fill="white"/>)}</mask>
   <pattern id="campus-paving" width="95" height="95" patternUnits="userSpaceOnUse"><path d="M 95 0 H 0 V 95" fill="none" stroke="#dbd9cc" strokeWidth="2" opacity=".4"/></pattern>
   <pattern id="campus-stone" width="72" height="108" patternUnits="userSpaceOnUse"><rect width="72" height="108" fill="#d9dfdd"/><path d="M 0 0 H 72 M 0 54 H 72 M 0 0 V 54 M 36 54 V 108" fill="none" stroke="#c2cbc9" strokeWidth="3"/><path d="M 3 3 H 69 M 3 57 H 69" stroke="#eef1ef" strokeWidth="3" opacity=".6"/></pattern>
   <pattern id="campus-parking" width="78" height="210" patternUnits="userSpaceOnUse"><path d="M 5 0 V 64 H 72 V 0 M 5 210 V 146 H 72 V 210" fill="none" stroke="#fff" strokeWidth="5" opacity=".7"/></pattern>
   <pattern id="campus-garden" width="128" height="142" patternUnits="userSpaceOnUse"><circle cx="40" cy="42" r="24" fill="#b4cdb0"/><circle cx="92" cy="111" r="20" fill="#c2d5b9"/></pattern>
  </defs>
  <rect x={-width} y={-height} width={width*3} height={height*3} fill="#edf0ef"/>
  {occupancyUrl&&<rect className="art-known-ground" width={width} height={height} fill="#f4f2e9" mask="url(#campus-known-ground)"/>}
  {ordered.map((r,i)=>{
   // One paving surface: junctions inherit the same fill and texture, without
   // bright rectangular end caps or interior polygon borders at plaza joins.
   if(r.kind==='paving_layer')return <g key={i} className="art-paving" mask="url(#campus-paving-union)"><rect x={-width} y={-height} width={width*3} height={height*3} fill="#f4f2e9"/><rect x={-width} y={-height} width={width*3} height={height*3} fill="url(#campus-paving)"/></g>;
   const d=rounded(r.xy,r.kind==='planter'?4:r.kind==='island'?70:r.kind==='rotary'?35:22);
   const xs=r.xy.map(p=>p[0]),ys=r.xy.map(p=>p[1]);const x=Math.min(...xs),y=Math.min(...ys),w=Math.max(...xs)-x,h=Math.max(...ys)-y;
   if(r.kind==='building'||r.kind==='context_building')return <g key={i} className={r.kind==='context_building'?'art-building context-building':'art-building'}>
    <path d={d} fill="#a4b4b4" opacity=".22" transform="translate(13 23)"/>
    <path d={d} fill="#d6e2e9" stroke="#91a9ba" strokeWidth="6"/>
    <path d={d} fill="none" stroke="#fff" strokeWidth="12" transform={`translate(${x*.025+w*.0125} ${y*.12+h*.06}) scale(.975 .88)`} opacity=".65"/>
   </g>;
   if(r.kind==='gray_plaza')return <path key={i} className="art-gray-plaza" d={d} fill="url(#campus-stone)"/>;
   if(r.kind==='planter')return <g key={i} className="art-planter"><path d={d} fill="#aab4a7" stroke="#879480" strokeWidth="2"/><path d={d} fill="#91ad7d" transform={`translate(${(x+w/2)*.10} ${(y+h/2)*.015}) scale(.90 .985)`}/><path d={`M ${x+w*.35} ${y+12} V ${y+h-12}`} stroke="#c5d4b4" strokeWidth="3" opacity=".65"/></g>;
   if(r.kind==='landscape_obstacle')return <g key={i} className="art-landscape-obstacle"><path d={d} fill="#bac5b4" stroke="#92a48b" strokeWidth="3"/><path d={d} fill="#b4c8a1" transform={`translate(${(x+w/2)*.12} ${(y+h/2)*.12}) scale(.88)`}/><ellipse cx={x+w*.43} cy={y+h*.43} rx={w*.24} ry={h*.25} fill="#94af83"/><ellipse cx={x+w*.61} cy={y+h*.58} rx={w*.20} ry={h*.21} fill="#c2d1ae"/><ellipse cx={x+w*.39} cy={y+h*.64} rx={w*.11} ry={h*.10} fill="#a0b68e"/></g>;
   if(r.kind==='entrance')return <g key={i} className="art-entrance"><path d={d} fill="#b98b58" stroke="#fff7e8" strokeWidth="8"/><path d={`M ${x+w*.5} ${y+8} V ${y+h-8}`} stroke="#fff7e8" strokeWidth="4"/></g>;
   if(r.kind==='parking')return <g key={i} className="art-parking"><path d={d} fill="#dbe2e9" stroke="#bccad4" strokeWidth="5"/><path d={d} fill="url(#campus-parking)"/></g>;
   if(r.kind==='island')return <g key={i}><path d={d} fill="#d1dfc8" stroke="#b5cbaa" strokeWidth="5"/><path d={d} fill="url(#campus-garden)"/></g>;
   if(r.kind==='rotary')return <g key={i}><path d={d} fill="#e5e7dc" stroke="#c5cebf" strokeWidth="7"/><ellipse cx={x+w/2} cy={y+h/2} rx={w*.37} ry={h*.37} fill="#f7f5ec" stroke="#fff" strokeWidth="16"/><ellipse cx={x+w/2} cy={y+h/2} rx={w*.3} ry={h*.3} fill="none" stroke="#d4d8ca" strokeWidth="5"/><path d={`M ${x+w*.48} ${y+h*.28} L ${x+w*.53} ${y+h*.65} L ${x+w*.42} ${y+h*.7} Z`} fill="#a3b9c2"/></g>;
   return <g key={i}><path d={d} fill={r.kind==='plaza'?'#f7f4e8':'#fcfcf7'} stroke="#dce2d6" strokeWidth="7"/>{r.kind==='plaza'&&<path d={d} fill="url(#campus-paving)"/>}</g>;
  })}
 </g>;
}

export function MapLabels({map,size}){
 return <g className="campus-labels" pointerEvents="none">{(map.display?.labels||[]).map((label,i)=>{
  const [x,y]=projectMap(label,map),parking=label.kind==='parking',cafe=label.kind==='cafe',building=label.kind==='building'||cafe,plaza=label.kind==='plaza';
  const font=parking||cafe?size*.84:plaza?size*.94:size;
  const labelWidth=(label.name.length*.94+(parking?1.8:0))*font;
  return <g key={i} transform={`translate(${x} ${y})`}>
   {parking&&<rect x={-labelWidth/2-font*.45} y={-font*.95} width={labelWidth+font*.9} height={font*1.9} rx={font*.45} fill="#f8fbfd" opacity=".96"/>}
   {parking&&<g transform={`translate(${-labelWidth/2+font*.32} 0)`}><rect x={-font*.6} y={-font*.65} width={font*1.2} height={font*1.3} rx={font*.23} fill="#537896"/><text textAnchor="middle" dy=".36em" fontSize={font*.9} fontWeight="750" fill="#fff">P</text></g>}
   {building&&label.code&&<text textAnchor="middle" y={-font*.8} fontSize={font*.64} letterSpacing={font*.09} fill="#63849b" fontWeight="650">{label.code}</text>}
   <text textAnchor="middle" x={parking?font*.8:0} dy={building?'.6em':'.36em'} fontSize={font} fontWeight={plaza?'800':'700'} fill={cafe?'#876440':plaza?'#526761':'#36576d'} stroke={parking?'none':building?'#e4edf2':'#faf9ef'} strokeWidth={font*.16} paintOrder="stroke">{label.name}</text>
  </g>;
 })}</g>;
}
