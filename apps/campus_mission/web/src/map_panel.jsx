import {PlanOverlay,ClarificationOverlay,PoseMarker} from './mission_plan';
import React,{useState,useEffect,useLayoutEffect,useRef} from 'react';
import {Plus,Minus,LocateFixed} from 'lucide-react';
import {projectMap,unprojectMap} from './map_coordinates.js';
import {MapArtwork,MapLabels} from './map_artwork.jsx';
import {constrainMapView} from './map_view.js';
import {RegionOverlay} from './map_selection.jsx';
import {currentClarification,mapPresentation,finitePose} from './map_state.mjs';
import {api} from './dashboard_api.js';

const StaticMapArtwork=React.memo(MapArtwork);

function MapPanel({data,connected,selected,edit,onMapPose,plan:preview,clarification,onConfirm,locked,editLocked,picking,onPick,selectionTools}){
 const [mapStyle,setMapStyle]=useState('display');
 const [viewport,setViewport]=useState({width:800,height:560});
 const svg=useRef(); const [view,setView]=useState({zoom:1,offset:[0,0]});const {zoom,offset}=view;const drag=useRef();const origin=useRef();const selectionDrag=useRef();const [image,setImage]=useState(null),[imageAttempt,setImageAttempt]=useState(0);
 const m=data.map, rover=data.rover;const schematic=mapStyle==='display'&&m.display?.style==='schematic';const rotated=m.display?.rotation_deg===-90;const w=rotated?m.height:m.width,h=rotated?m.width:m.height;
 const rasterKey=mapStyle==='display'&&!schematic?'/api/map-display.png?v='+m.display?.revision:'/api/map.png?v='+m.fingerprint;
 const url=image?.key===rasterKey?image.url:'';
 const imageFailed=image?.key===rasterKey&&image.failed;
 const mapVisible=schematic||!!url;
 const choice=currentClarification(clarification,m);
 const hasPins=choice?.options.some(o=>o.position);
 const [,setDisplayTick]=useState(0);
 useEffect(()=>{if(connected)return;const timer=setInterval(()=>setDisplayTick(n=>n+1),500);return()=>clearInterval(timer);},[connected]);
 const {pose,plan,path:livePath,trackingPath,lastPose,lastPath,lastPoseAge}=mapPresentation(data,preview,connected);
 const contextLeft=schematic?Math.min(0,...(m.display?.regions||[]).filter(r=>r.kind==='context_building').flatMap(r=>r.points.map(([x,y])=>projectMap({x,y},m)[0])))-25:0;const viewWidth=w-contextLeft;
 useEffect(()=>{const observer=new ResizeObserver(([entry])=>{const {width,height}=entry.contentRect;if(width&&height)setViewport({width,height});});observer.observe(svg.current);return()=>observer.disconnect();},[]);
 const labelSize=(viewport.width<480?11:13)*Math.max(viewWidth/viewport.width,h/viewport.height)/zoom;
 useEffect(()=>{let objectUrl='';const controller=new AbortController();
  setImage(null);
  api(rasterKey,{signal:controller.signal}).then(r=>r.blob()).then(blob=>{
   if(controller.signal.aborted)return;
   objectUrl=URL.createObjectURL(blob);setImage({key:rasterKey,url:objectUrl});
  }).catch(()=>{if(!controller.signal.aborted)setImage({key:rasterKey,url:'',failed:true});});
  return()=>{controller.abort();if(objectUrl)URL.revokeObjectURL(objectUrl);};
 },[rasterKey,imageAttempt]);
 useEffect(()=>{setView({zoom:1,offset:[0,0]});},[m.fingerprint]);
 const project=p=>projectMap(p,m);
 const world=p=>unprojectMap(p,m);
 const pt=e=>{const p=svg.current.createSVGPoint();p.x=e.clientX;p.y=e.clientY;const r=p.matrixTransform(svg.current.getScreenCTM().inverse());return [r.x,r.y];};
 const vb=[offset[0]+contextLeft/zoom,offset[1],viewWidth/zoom,h/zoom];
 const constrain=v=>constrainMapView(v,{left:contextLeft,width:viewWidth,height:h},viewport);
 const panFrame=useRef(0),pendingPan=useRef(null);
 function flushPan(){cancelAnimationFrame(panFrame.current);panFrame.current=0;const next=pendingPan.current;pendingPan.current=null;if(next)setView(next);}
 function cancelDrag(){cancelAnimationFrame(panFrame.current);panFrame.current=0;pendingPan.current=null;drag.current=null;origin.current=null;selectionDrag.current=null;}
 useEffect(()=>{window.addEventListener('blur',cancelDrag);return()=>{window.removeEventListener('blur',cancelDrag);cancelDrag();};},[]);
 useLayoutEffect(()=>{cancelDrag();setView(constrain);},[contextLeft,viewWidth,h,viewport.width,viewport.height]);
 useEffect(()=>{cancelDrag();},[picking?.kind,picking?.pan]);
 function rectangle(e,done=false){const d=selectionDrag.current;if(!d)return;
  const [x1,y1]=d.start,[x2,y2]=pt(e);
  const points=[[x1,y1],[x2,y1],[x2,y2],[x1,y2]].map(p=>{const v=world(p);return [v.x,v.y]});
  const enough=Math.abs(e.clientX-d.x)>6&&Math.abs(e.clientY-d.y)>6;
  onPick({points:enough?points:[],closed:done&&enough,point:null});
 }
 function down(e){if(e.button!==0||e.isPrimary===false)return;e.preventDefault();
  if(!mapVisible||(picking&&locked)||(edit&&editLocked))return;
  if(picking?.kind==='rectangle'&&!picking.pan){selectionDrag.current={id:e.pointerId,start:pt(e),x:e.clientX,y:e.clientY};e.currentTarget.setPointerCapture(e.pointerId);return;}
  if(edit){origin.current=pt(e);}else{
   // Snapshot screen coordinates and the linear transform once. Never read a
   // mutable drag ref from a React updater that may run after pointerup.
   drag.current={id:e.pointerId,x:e.clientX,y:e.clientY,initial:[e.clientX,e.clientY],moved:false,view:{zoom,offset:[...offset]},matrix:svg.current.getScreenCTM().inverse()};
  }e.currentTarget.setPointerCapture(e.pointerId);
 }
 function move(e){if(selectionDrag.current){if(e.pointerId===selectionDrag.current.id)rectangle(e);return;}const d=drag.current;if(!d||d.id!==e.pointerId)return;
  const dx=e.clientX-d.x,dy=e.clientY-d.y,a=d.matrix;
  if(Math.hypot(e.clientX-d.initial[0],e.clientY-d.initial[1])>5)d.moved=true;
  const next=constrain({zoom:d.view.zoom,offset:[d.view.offset[0]-a.a*dx-a.c*dy,d.view.offset[1]-a.b*dx-a.d*dy]});
  // Rebase at the limit so reversing the drag responds immediately, even
  // after the pointer has travelled far beyond the map's edge.
  d.x=e.clientX;d.y=e.clientY;d.view=next;pendingPan.current=next;
  if(!panFrame.current)panFrame.current=requestAnimationFrame(flushPan);
 }
 function up(e){if(selectionDrag.current){if(e.pointerId!==selectionDrag.current.id)return;rectangle(e,true);selectionDrag.current=null;if(e.currentTarget.hasPointerCapture(e.pointerId))e.currentTarget.releasePointerCapture(e.pointerId);return;}if(drag.current&&drag.current.id!==e.pointerId)return;
  if(edit&&!editLocked&&origin.current){const a=world(origin.current),b=world(pt(e));const dist=Math.hypot(a.x-b.x,a.y-b.y);onMapPose({...a,yaw:dist>.1?Math.atan2(b.y-a.y,b.x-a.x):(edit?.observation_pose?.yaw||0)});}
  else if(drag.current){const click=!drag.current.moved&&Math.hypot(e.clientX-drag.current.initial[0],e.clientY-drag.current.initial[1])<=5;move(e);flushPan();if(picking&&!picking.pan&&click&&!locked){
   const point=world(pt(e));
   onPick({point});
  }}
  drag.current=null;origin.current=null;if(e.currentTarget.hasPointerCapture(e.pointerId))e.currentTarget.releasePointerCapture(e.pointerId);
 }
 function zoomAt(factor,clientX,clientY){
  if(drag.current||origin.current||selectionDrag.current)return;
  const rect=svg.current.getBoundingClientRect();const anchor=pt({clientX:clientX??rect.left+rect.width/2,clientY:clientY??rect.top+rect.height/2});
  setView(v=>{const z=Math.max(1,Math.min(6,v.zoom*factor));if(z===v.zoom)return v;const ratio=v.zoom/z;
   return constrain({zoom:z,offset:[anchor[0]-(anchor[0]-v.offset[0]-contextLeft/v.zoom)*ratio-contextLeft/z,anchor[1]-(anchor[1]-v.offset[1])*ratio]});});
 }
 const zoomHandler=useRef();zoomHandler.current=zoomAt;
 useEffect(()=>{
  const node=svg.current;let frame=0,delta=0,cursor;
  function wheel(e){e.preventDefault();e.stopPropagation();delta+=e.deltaY*(e.deltaMode===1?16:e.deltaMode===2?node.clientHeight:1);cursor=[e.clientX,e.clientY];
   if(!frame)frame=requestAnimationFrame(()=>{frame=0;zoomHandler.current(Math.exp(-Math.max(-160,Math.min(160,delta))*.0018),...cursor);delta=0;});
  }
  node.addEventListener('wheel',wheel,{passive:false});return()=>{node.removeEventListener('wheel',wheel);cancelAnimationFrame(frame);};
 },[]);
 const locationReady=!!pose;
 const path=livePath.map(p=>project(p).join(',')).join(' ');
 const tracking=trackingPath.map(p=>project(p).join(',')).join(' ');
 const historicalPath=lastPath.map(p=>project(p).join(',')).join(' ');
 const markedTarget=picking?picking.point:plan?.plan?.map_fingerprint===m.fingerprint?(plan.plan.user_destination||plan.plan.user_target):null;
 return <section className="card map-card"><div className="card-head"><div><span className="eyebrow">CAMPUS NAVIGATION</span><h2>{m.display?.title||'캠퍼스 지도'} <span className="map-tag">{schematic?'CAMPUS GUIDE':'MAP'}</span></h2></div><span className="legend">{selected&&!edit&&<><i/>선택한 등록 장소</>}{tracking&&<><i className="mint"/>현재 추종 구간</>}{locationReady&&!!rover.front_scan?.points?.length&&<><i style={{background:"#e64615"}}/>전방 라이다</>}</span></div>
 {selectionTools}
 <div className={'map-stage '+(schematic?'schematic ':'')+(edit||picking?'editing':'')}><svg ref={svg} viewBox={vb.join(' ')} onPointerDown={down} onPointerMove={move} onPointerUp={up} onPointerCancel={cancelDrag} onLostPointerCapture={cancelDrag} aria-label={m.map_id+" 목적지와 차량 위치 지도"}>
 {schematic?<StaticMapArtwork map={m} width={w} height={h} occupancyUrl={url}/>:url&&<image href={url} width={m.width} height={m.height} transform={rotated?`translate(0 ${m.width}) rotate(-90)`:undefined}/>}
 {mapVisible&&<g>{mapStyle==='display'&&<MapLabels map={m} size={labelSize}/>}
 {path&&<polyline points={path} fill="none" stroke="white" strokeWidth={6} vectorEffect="non-scaling-stroke" strokeLinecap="round" strokeLinejoin="round" opacity={rover.path_age>10?.2:.85}/>}
 {path&&<polyline aria-label="전체 계획 경로" points={path} fill="none" stroke="#648d91" strokeWidth={2} strokeDasharray="6 5" vectorEffect="non-scaling-stroke" strokeLinecap="round" strokeLinejoin="round" opacity={rover.path_age>10?.3:.65}/>}
 {tracking&&<g aria-label="현재 제어기가 추종하는 구간"><polyline points={tracking} fill="none" stroke="white" strokeWidth={7} vectorEffect="non-scaling-stroke" strokeLinecap="round" strokeLinejoin="round"/><polyline points={tracking} fill="none" stroke="#0c9e91" strokeWidth={4} vectorEffect="non-scaling-stroke" strokeLinecap="round" strokeLinejoin="round"/></g>}
 {path&&(()=>{const [x,y]=project(livePath[livePath.length-1]);return <circle cx={x} cy={y} r={labelSize*.4} fill="#0c9e91" stroke="white" strokeWidth={2} vectorEffect="non-scaling-stroke"/>;})()}
 {historicalPath&&<polyline aria-label="마지막 수신 경로 · 현재 경로 아님" points={historicalPath} fill="none" stroke="#7c878a" strokeWidth={2} strokeDasharray="3 6" opacity=".4" vectorEffect="non-scaling-stroke"/>}
 {m.places.filter(p=>p.id===selected&&!edit).map(p=>{const [x,y]=project(p.observation_pose);return <g key={p.id} aria-label={p.name+' 선택 위치'} className="map-pin selected" pointerEvents="none">
  <PoseMarker pose={{...p.observation_pose,kind:'registered'}} map={m} size={labelSize} tone="#467d99" label={p.name}/>
  <text x={x} y={y+labelSize*1.7} textAnchor="middle" fontSize={labelSize*.8} fill="#163a54" stroke="white" strokeWidth="3" paintOrder="stroke" vectorEffect="non-scaling-stroke">{p.name}</text></g>;})}
 {locationReady&&rover.front_scan?.points?.length>0&&<path aria-label="전방 라이다 관측점" fill="none" stroke="#e64615" strokeWidth={3.5} strokeLinecap="round" vectorEffect="non-scaling-stroke"
  d={rover.front_scan.points.map(([x,y])=>{const [u,v]=project({x,y});return `M${u} ${v}h0.01`;}).join(' ')}/>}
 {locationReady&&<PoseMarker pose={{...pose,kind:'live'}} map={m} size={labelSize}/>}
 {lastPose&&<g opacity=".55" aria-label="통신 지연 전 마지막 수신 위치"><PoseMarker pose={{...lastPose,kind:'last'}} map={m} size={labelSize} tone="#7c878a" label="마지막 수신 위치"/></g>}

 {edit&&finitePose(edit.observation_pose)&&(()=>{const [x,y]=project(edit.observation_pose);return <g transform={`translate(${x} ${y}) rotate(${-(edit.observation_pose.yaw-m.origin[2])*180/Math.PI+(rotated?-90:0)})`}><circle r="32" fill="none" stroke="#f28c28" strokeWidth="5"/><path d="M 0 0 L 90 0 M 70 -14 L 90 0 L 70 14" fill="none" stroke="#f28c28" strokeWidth="6"/></g>;})()}
 <ClarificationOverlay pending={picking?null:choice} map={m} size={labelSize} onConfirm={onConfirm} disabled={locked||!!edit}/>
 <g opacity={picking?.points?.length?.25:1}><PlanOverlay plan={plan} map={m} size={labelSize}/></g>
 <RegionOverlay selection={picking?{...picking,editing:true}:plan?.plan?.map_fingerprint===m.fingerprint?plan.plan.user_region:null} map={m} size={labelSize}/>
 {markedTarget&&(()=>{const [x,y]=project(markedTarget);return <g aria-label="사용자가 표시한 관찰 대상" pointerEvents="none" transform={`translate(${x} ${y})`}><path d={`M 0 ${-labelSize*.6} L ${labelSize*.6} 0 L 0 ${labelSize*.6} L ${-labelSize*.6} 0 Z`} fill="#fff4dd" stroke="#a65300" strokeWidth="1.6" vectorEffect="non-scaling-stroke"/><title>선택한 도착점 · 바라볼 방향은 자동으로 계산해요</title></g>;})()}
 <g transform={`translate(${offset[0]+contextLeft/zoom+labelSize*.65} ${offset[1]+h/zoom-labelSize*1.8})`} aria-label="지도 축척 10미터"><path d={`M 0 ${-labelSize*.25} V 0 H ${10/m.resolution} V ${-labelSize*.25}`} fill="none" stroke="#738578" strokeWidth={1} vectorEffect="non-scaling-stroke"/><text y={labelSize} fontSize={labelSize*.7} fill="#738578">10 m</text></g>
 </g>}</svg><div className="map-topnote" role="status"><span className="dot"/>{!mapVisible?(imageFailed?'지도 이미지를 불러오지 못했어요.':'지도 이미지를 불러오는 중이에요.'):!connected?(lastPose?`통신 지연 · ${Math.floor(lastPoseAge)}초 전 수신 위치`:'웹 연결 끊김 · 차량 위치를 확인할 수 없습니다'):picking?(picking.pan?'지도 이동':picking.kind==='rectangle'?'드래그로 탐색 범위 지정':'도착할 지점을 눌러주세요 · 드래그로 지도 이동'):(edit)?'지도에서 목적지를 누르고 바라볼 방향으로 드래그':hasPins?'장소 확인 · 지도에 표시한 후보':plan?.approval==='revision_requested'?'수정 전 목적지 · 위치나 방향을 다시 지정해 주세요':locationReady?'확인된 현재 차량 위치':'확인된 차량 위치가 없어요.'}</div><div className="map-controls"><button aria-label="확대" onClick={()=>zoomAt(1.2)}><Plus size={18}/></button><button aria-label="축소" onClick={()=>zoomAt(1/1.2)}><Minus size={18}/></button><button aria-label="전체 지도" onClick={()=>setView({zoom:1,offset:[0,0]})}><LocateFixed size={18}/></button></div></div>
 {imageFailed&&<p className="warning" role="status">{schematic?'안내도에 겹쳐 표시하는 지면 영상을 불러오지 못했어요. ':''}<button type="button" onClick={()=>setImageAttempt(n=>n+1)}>지도 이미지 다시 불러오기</button></p>}
 <div className="map-footer"><div className="map-style-switch" role="group" aria-label="지도 표시 방식"><button aria-pressed={mapStyle==='display'} onClick={()=>setMapStyle('display')}>안내 지도</button><button aria-pressed={mapStyle==='occupancy'} onClick={()=>setMapStyle('occupancy')}>주행 원본</button></div>{schematic?<span className="art-legend"><i className="map-swatch stone"/>광장 <i className="map-swatch plaza"/>보행로 <i className="map-swatch garden"/>화단·녹지 <i className="map-swatch building"/>건물 <i className="map-swatch parking"/>주차장</span>:mapStyle==='occupancy'?<span>원본 점유 격자</span>:<span><i className="map-swatch free"/>확인된 지면 <i className="map-swatch unknown"/>미확인 <i className="map-swatch occupied"/>장애물</span>}</div>
 {(path||tracking||historicalPath)&&<div className="route-key map-route-key" aria-label="주행 경로 표시 안내">{path&&<span>점선 · 전체 계획</span>}{tracking&&<span>진한 선 · 현재 추종 구간</span>}{historicalPath&&<span>회색 · 마지막 수신 기록</span>}</div>}
 {plan?.plan?.map_fingerprint===m.fingerprint&&!plan.location_unverified&&!!plan.route?.legs?.length&&<div className="route-key map-route-key" aria-label="경로 표시 안내"><span><i/>전진</span><span><i className="reverse"/>후진</span><span>계획 경로 {plan.route.legs.reduce((total,leg)=>total+leg.length_m,0).toFixed(1)} m</span></div>}{m.display?.attribution&&<small className="map-attribution">{m.display.attribution}</small>}{m.display?.warning&&<p className="warning">{m.display.warning}</p>}</section>;
}

export {MapPanel};
