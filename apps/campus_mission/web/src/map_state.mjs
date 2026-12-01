// Map presentation follows current localization and goal ownership. It grants no
// motion permission and never supplies a default vehicle position.
export const finitePose=p=>!!p&&['x','y','yaw'].every(k=>typeof p[k]==='number'&&Number.isFinite(p[k]));

export function displayGeometryKey(map){
 const display=map?.display;
 return map?.fingerprint&&display?.revision&&Array.isArray(display.regions)&&Array.isArray(display.labels)
  ?map.fingerprint+'.'+display.revision:'';
}

export function restoreDisplayGeometry(map,previous){
 if(!map?.display?.geometry_cached)return map;
 if(displayGeometryKey(previous)!==map.fingerprint+'.'+map.display.revision)
  throw Error('지도 표시 정보를 다시 불러오고 있어요.');
 const {geometry_cached,...display}=map.display;
 return {...map,display:{...display,regions:previous.display.regions,labels:previous.display.labels}};
}

export function planActionLabel(preview){
 const task=preview.decision?.task, plan=preview.plan;
 if(task==='navigate')return '이동만';
 if(!plan||!['photograph','inspect'].includes(task))return '';
 if(plan.views_pending_location)return task==='inspect'?'현장 촬영 및 확인':'현장 촬영';
 const moving=plan.capture_mode==='on_route';
 const multiple=(plan.stops||[]).filter(stop=>stop.role!=='exit').length>1;
 if(task==='inspect'){
  if(moving)return '이동 중 구간 촬영 및 현장 확인';
  if(['user_map_region','suggested_observation_area'].includes(plan.source))return '구간 촬영 및 현장 확인';
  return multiple?'관찰 지점마다 촬영 및 현장 확인':'도착 후 촬영 및 현장 확인';
 }
 const quantity=plan.photo_quantity;
 const count=plan.photo_count;
 let capture=moving?'이동 중 촬영':multiple?'관찰 지점마다 촬영':'도착 후 촬영';
 if(!quantity)return capture;
 if(moving&&quantity.scope==='per_stop')capture='이동 중 지점마다 촬영';
 if(moving&&quantity.scope==='total')capture+=' 총 '+quantity.count+'장';
 else if((!moving||quantity.scope==='per_stop')&&[1,2].includes(count))capture+=' '+count+'장';
 if(!moving&&multiple&&quantity.scope==='total')capture+=' · 총 '+quantity.count+'장';
 return capture;
}

// Rectangles are drawn in screen space, then submitted as four world points.
// Use the same area limits as MapTargetInput, including when the map is rotated.
export function selectionIssue(selection){
 if(selection?.kind!=='rectangle'||!selection.closed)return '';
 const points=selection.points;
 if(points?.length!==4||!points.every(p=>p.length===2&&p.every(Number.isFinite)))return '네 모서리가 보이도록 영역을 다시 그려주세요.';
 const area=Math.abs(points.reduce((sum,[x,y],i)=>{
  const [nextX,nextY]=points[(i+1)%4];
  return sum+x*nextY-y*nextX;
 },0))/2;
 const xs=points.map(p=>p[0]),ys=points.map(p=>p[1]);
 const boundsArea=(Math.max(...xs)-Math.min(...xs))*(Math.max(...ys)-Math.min(...ys));
 if(area<2)return '영역이 너무 작아요. 2㎡ 이상으로 그려주세요.';
 if(area>1000||boundsArea>1600)return '영역이 너무 넓어요. 범위를 작게 나눠서 그려주세요.';
 return '';
}

export function selectionReady(s){
 if(s?.context?.selection_kind==='rectangle'&&s.kind!=='rectangle')return false;
 if(s?.kind==='point')return Number.isFinite(s.point?.x)&&Number.isFinite(s.point?.y);
 return s?.kind==='rectangle'&&s.closed===true&&!selectionIssue(s);
}

export function currentClarification(pending,map){
 if(!pending?.id||!map?.fingerprint||pending.map_fingerprint!==map.fingerprint)return null;
 if(pending.inferred&&(!map.display?.revision||pending.display_revision!==map.display.revision))return null;
 if(!Array.isArray(pending.options)||!pending.options.length||!pending.options.every(o=>
  o?.id&&o.name&&Number.isInteger(o.number)&&(!o.position||(Number.isFinite(o.position.x)&&Number.isFinite(o.position.y)))))return null;
 return pending;
}

export function currentVehiclePose(data, connected=true){
 const r=data.rover||{};
 const valid=r.pose_valid===undefined?r.ready&&!r.external_navigation?.fault_latched&&!r.reason?.startsWith('stop_latched:'):r.pose_valid===true;
 return connected&&r.connected&&r.map_match&&valid&&finitePose(r.pose)?r.pose:null;
}

export function sameOrigin(a,b){
 return finitePose(a)&&finitePose(b)&&Math.hypot(a.x-b.x,a.y-b.y)<=.5&&Math.abs(Math.atan2(Math.sin(a.yaw-b.yaw),Math.cos(a.yaw-b.yaw)))<=.15;
}

export function mapPresentation(data, preview, connected=true, now=Date.now()){
 const r=data.rover||{}, active=data.active, pose=currentVehiclePose(data,connected);
 let plan=preview?.plan?.map_fingerprint===data.map.fingerprint?preview:null;
 if(plan?.plan.source==='suggested_observation_area'&&(!plan.plan.display_revision||plan.plan.display_revision!==data.map.display?.revision))plan=null;
 // Opening an archived conversation must not restore its route on the live map.
 if((active&&plan?.mission_id!==active.id)||(plan?.mission_id&&!active)||(!plan?.mission_id&&r.external_goal))plan=null;
 if(plan){
  const originCurrent=!!pose&&plan.start_source==='live'&&sameOrigin(plan.start,pose)&&!plan.location_unverified;
  const showPreviewRoute=!plan.mission_id&&originCurrent&&plan.route?.status==='planned'&&['approved','pending'].includes(plan.approval);
  const needsLocation=!plan.mission_id&&!originCurrent&&['pending','approved'].includes(plan.approval);
  if(!plan.mission_id&&!pose&&plan.plan.destination_pin){
   plan={...plan,plan:{...plan.plan,views_pending_location:true,stops:[],capture_track:null}};
  }
  plan={...plan,location_unverified:!!plan.location_unverified||needsLocation,start:showPreviewRoute?plan.start:null,
   route:{...plan.route,legs:showPreviewRoute?(plan.route?.legs||[]):[]}};
 }
 const owned=!!r.path_goal_id&&(active?.nav_goal_id===r.path_goal_id||(!active&&r.external_goal));
 const following=active?['planning','navigating','paused','pausing','canceling'].includes(active.state):r.external_goal;
 const path=pose&&owned&&following&&Array.isArray(r.path)&&r.path.every(finitePose)?r.path:[];
 const trackingOwned=!!r.tracking_path_goal_id&&(active?.nav_goal_id===r.tracking_path_goal_id||(!active&&r.external_goal));
 const trackingPath=pose&&trackingOwned&&following&&
  typeof r.tracking_path_age==='number'&&r.tracking_path_age>=-.2&&r.tracking_path_age<=1.5&&
  Array.isArray(r.tracking_path)&&r.tracking_path.every(finitePose)?r.tracking_path:[];
 // A failed HTTP poll must not make the vehicle vanish without explanation.
 // This marker is explicitly historical and never becomes a live origin.
 const receivedAge=typeof data.received_at==='number'?(now-data.received_at)/1000:Infinity;
 const lastPose=!connected&&receivedAge>=0&&receivedAge<=10?currentVehiclePose(data,true):null;
 const lastPath=lastPose&&owned&&following&&Array.isArray(r.path)&&r.path.every(finitePose)?r.path:[];
 return {pose,plan,path,trackingPath,lastPose,lastPath,lastPoseAge:lastPose?receivedAge:null};
}
