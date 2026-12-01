import React from 'react';
import {MapPin,Route,ArrowRight,Map} from 'lucide-react';
import {projectMap} from './map_coordinates';
import {currentClarification,finitePose,planActionLabel} from './map_state.mjs';

export function PlanConfirmation({plan,live,disabled,onConfirm,onMap,onChooseTarget,selectionKind}){
 const destination=plan.approval==='destination_pending';
 const locating=plan.location_unverified;
 const retry=destination&&['failed','waiting_for_location'].includes(plan.route?.status);
 const reviewedRoute=plan.route?.status==='planned';
 const unavailable=!destination&&!reviewedRoute;
 const viewOnly=!live&&!destination;
 const Icon=destination?MapPin:Route;
 const action=planActionLabel(plan);
 const region=selectionKind==='rectangle'||['suggested_observation_area','user_map_region'].includes(plan.plan.source);
 const multiple=(plan.plan.stops||[]).filter(stop=>stop.role!=='exit').length>1;
 return <section className="plan-confirmation" aria-label={destination?'목적지 확인':'주행 계획 확인'}>
  <div className="plan-confirmation-heading"><span className="plan-confirmation-icon"><Icon size={19}/></span><div><span className="plan-confirmation-step">{destination?'목적지 확인':unavailable||viewOnly?'경로 확인':'주행 허가'}</span><h3>{retry?'같은 목적지로 경로를 다시 계산할까요?':destination?(multiple?'이 지점들로 계획할까요?':'이곳으로 갈까요?'):unavailable?'주행 경로를 확인할 수 없어요':viewOnly?'주행 경로 미리보기':locating?'위치 확인 후 이 목적지로 출발할까요?':'이 경로로 출발할까요?'}</h3></div></div>
  <p className="plan-confirmation-target">{plan.plan.target_name}<span> · {plan.plan.views_pending_location?'현재 위치 확인 후 촬영 지점 표시':plan.plan.capture_track?`직선 ${Math.round(plan.plan.capture_track.length_m)}m · 촬영 ${plan.plan.capture_track.frames.length}곳 · 우선 판독 최대 ${plan.plan.capture_track.review_percentages.length}장`:`${plan.plan.stops?.length||0}개 지점`}</span></p>
  {action&&<p className="plan-confirmation-task">요청 작업 · {action}</p>}
  <div className="plan-confirmation-actions">
   {!unavailable&&!viewOnly&&<button className="plan-confirmation-primary" disabled={disabled} onClick={onConfirm}><ArrowRight size={16}/>{retry?'같은 목적지로 다시 계산':destination?'맞아요, 경로 계산':locating?'준비 후 같은 목적지로 주행 허가':'이 경로로 주행 허가'}</button>}
   <button onClick={onMap}><Map size={16}/>지도에서 확인</button>
   {onChooseTarget&&<button disabled={disabled} onClick={onChooseTarget}><MapPin size={16}/>{region?'다른 영역 직접 표시':'다른 위치 직접 표시'}</button>}
  </div>
  {retry&&plan.route.message&&<p className="warning" role="status">{plan.route.message}</p>}
  {plan.route?.partial&&<p className="warning">선택한 영역 중 경로를 계산한 구간만 포함돼요.</p>}
  {onChooseTarget&&<p className="plan-confirmation-note">{region?'제안한 촬영 지점들이 원하는 범위와 다르면, 다른 영역을 직접 표시해 주세요.':'제안한 위치가 다르면, 다른 위치를 직접 표시해 주세요.'}</p>}
  <p className="plan-confirmation-note">{unavailable?'목적지를 수정해 경로를 다시 요청해 주세요.':viewOnly?'실차 모드에서 주행을 허가할 수 있어요.':retry?'목적지는 유지했어요. 다시 계산하면 필요한 위치 복구부터 진행하고 경로를 보여드릴게요. 출발은 그다음 허가를 받아요.':destination?'목적지를 확인하면 경로를 보여드릴게요. 출발은 그다음 허가를 받아요.':locating?'이전 출발 위치를 확인할 수 없어요. 허가하면 현재 위치를 확인하고 같은 목적지로 경로를 갱신한 뒤 출발해요.':'허가하면 준비 상태를 확인하고, 필요한 준비를 마친 뒤 출발해요.'}</p>
 </section>;
}

export function ClarificationOverlay({pending,map,size,onConfirm,disabled}){
 if(!currentClarification(pending,map))return null;
 return <g aria-label="확인할 장소 후보">{pending.options.filter(o=>o.position).map(o=>{const [x,y]=projectMap(o.position,map);return <g key={o.id} transform={`translate(${x} ${y})`} role="button" tabIndex={disabled?-1:0} aria-disabled={disabled} aria-label={`지도 후보 ${o.number}번 ${o.name}`} style={{cursor:disabled?'default':'pointer'}} onPointerDown={e=>e.stopPropagation()} onClick={()=>!disabled&&onConfirm(o)} onKeyDown={e=>{if(!disabled&&['Enter',' '].includes(e.key)){e.preventDefault();onConfirm(o);}}}>
  <circle r={size*1.45} fill="#f59e0b" opacity=".2"/>
  <circle r={size} fill="#fff7e6" stroke="#a65300" strokeWidth="2" strokeDasharray={o.approximate?'3 2':undefined} vectorEffect="non-scaling-stroke"/>
  <text textAnchor="middle" dominantBaseline="central" fontSize={size*1.15} fontWeight="800" fill="#8a4500">{o.number}</text>
  <title>{o.name} · 장소 확인용{ o.approximate?' · 대략적인 위치':''}</title>
 </g>;})}</g>;
}

function RouteLine({leg,map}){
 // Render the planner's motion segments without simplifying their geometry.
 const segments=leg.motion_segments?.length?leg.motion_segments:[{direction:'unknown',path:leg.path||[]}];
 return <g aria-label="계획 경로">{segments.map((s,i)=><polyline key={i} data-motion={s.direction} aria-label={s.direction==='reverse'?'후진 구간':s.direction==='forward'?'전진 구간':'이동 구간'} points={s.path.map(p=>projectMap(p,map).join(',')).join(' ')} fill="none" stroke={s.direction==='reverse'?'#b66f27':'#9988bb'} strokeOpacity={s.direction==='reverse'?.95:.78} strokeWidth={s.direction==='reverse'?2:1.6} strokeDasharray={s.direction==='reverse'?'4 3':undefined} vectorEffect="non-scaling-stroke" strokeLinejoin="round" strokeLinecap="round"/>)}</g>;
}

export function PoseMarker({pose,map,size,tone,label}){
 if(!finitePose(pose))return null;
 const p=pose,[x,y]=projectMap(p,map),[tx,ty]=projectMap({x:p.x+Math.cos(p.yaw),y:p.y+Math.sin(p.yaw)},map);
 const a=Math.atan2(ty-y,tx-x)*180/Math.PI,isStart=p.kind==='start',isVehicle=isStart||p.kind==='live'||p.kind==='last';
 const color=tone||(p.kind==='live'?'#23867e':isStart?'#526775':p.kind==='exit'?'#397f7b':'#7962ab'),numbered=!!p.sequence;
 const radius=size*(isVehicle?.52:.63);
 const title=label||(p.kind==='live'?'현재 위치':isStart?'출발점':p.kind==='exit'?'주차장 밖 · 관찰 종료':numbered?`${p.sequence}번 확인 지점`:'도착점');
 // A compact compass tip replaces the detached shaft. The disk centre stays
 // on the exact pose, and only its heading rotates; labels remain upright.
 return <g transform={`translate(${x} ${y})`} data-pose-kind={p.kind} data-stop-index={p.index} aria-label={`${title} · ${isVehicle?'차체 방향':'바라보는 방향'}`} style={{filter:'drop-shadow(0 1px 1.5px #20334830)'}}>
  <title>{title} · {isVehicle?'차체 방향':'바라보는 방향'}</title>
  <g transform={`rotate(${a})`} data-pose-heading="true"><path d={`M ${radius-size*.08} ${-size*.25} L ${radius+size*.52} 0 L ${radius-size*.08} ${size*.25} Z`} fill={color} stroke="white" strokeWidth="1.2" strokeLinejoin="round" vectorEffect="non-scaling-stroke"/></g>
  <circle data-start-anchor={isStart?'true':undefined} r={radius} fill={color} stroke="white" strokeWidth="1.6" vectorEffect="non-scaling-stroke"/>
  {isVehicle?<g transform={`rotate(${a})`}><path d={`M ${size*.28} 0 L ${-size*.2} ${-size*.22} L ${-size*.1} 0 L ${-size*.2} ${size*.22} Z`} fill="white"/></g>:numbered?<text fontSize={size*.78} fontWeight="600" fontFamily="Inter, system-ui, sans-serif" textAnchor="middle" dominantBaseline="central" fill="white">{p.sequence}</text>:<g fill="none" stroke="white" strokeWidth="1.25" strokeLinecap="round" strokeLinejoin="round" vectorEffect="non-scaling-stroke"><path d={`M ${-size*.2} ${size*.3} V ${-size*.3} H ${size*.25} L ${size*.14} ${-size*.1} L ${size*.25} ${size*.09} H ${-size*.2}`} vectorEffect="non-scaling-stroke"/></g>}
 </g>;
}

export function PlanOverlay({plan,map,size}){
 if(plan?.plan?.map_fingerprint!==map.fingerprint)plan=null;
 const stops=plan?.plan?.stops||[];
 const points=stops.map((s,i)=>({...s.pose,kind:s.role==='exit'?'exit':'stop',index:i+1,sequence:stops.filter(s=>s.role!=='exit').length>1&&s.role!=='exit'?i+1:null}));
 if(plan?.start)points.unshift({...plan.start,kind:'start'});
 return <g aria-label="요청 목적지와 계획 경로" pointerEvents="none">
  {plan?.plan?.views_pending_location&&(()=>{const [x,y]=projectMap(plan.plan.destination_pin,map);
   return <circle cx={x} cy={y} r={size*.65} fill="#7962ab" stroke="white" strokeWidth="1.6" vectorEffect="non-scaling-stroke" aria-label="요청 목적지"><title>{plan.plan.target_name}</title></circle>;
  })()}
  {(plan?.route?.legs||[]).map((leg,i)=><RouteLine key={i} leg={leg} map={map}/>)}
  {plan?.plan?.capture_track?.frames?.map((frame,i)=>{
   const [x,y]=projectMap(frame.pose,map);
   return <circle key={'frame-'+i} cx={x} cy={y} r={size*.22} fill="#7962ab"><title>{i+1}번 촬영 위치</title></circle>;
  })}
  {points.map((p,i)=><PoseMarker key={i} pose={p} map={map} size={size}/>)}
 </g>;
}

