import {currentVehiclePose} from './map_state.mjs';

export const preparationPhases=['starting','localizing','recovering','arming','canceling'];

const titles={interpreting:'요청 이해 중',locating:'목적지 확인 중',searching:'정보 검색 중',answering:'답변 준비 중',preparing:'출발 준비 중',planning:'경로 계산 중',executing:'출발 중',navigating:'주행 중',capturing:'촬영 중',analyzing:'분석 중',paused:'일시정지',pausing:'정지 확인 중',canceling:'취소 확인 중'};

function preparationProgress(startup){
 const phase=startup.phase;
 const title={starting:'센서·지도 시작 중',localizing:startup.arm_requested?'현재 위치 확인 중':'경로 계산 전 위치 확인 중',recovering:startup.arm_requested?'주행 상태 복구 중':'현재 위치 복구 중',arming:'시동 준비 중',canceling:'준비 취소 중',failed:'준비 실패',cancel_failed:'취소 확인 필요',canceled:'준비 취소됨'}[phase]||'준비 상태 확인 중';
 return {phase,title,message:startup.message,elapsed_seconds:startup.elapsed_seconds||0,running:preparationPhases.includes(phase),failed:['failed','cancel_failed'].includes(phase)};
}

// The header and chat show the same task and the same live preparation cause.
export function missionProgress(data, now=Date.now()/1000){
 const chat=data.chat||{}, startup=data.startup||{}, active=data.active;
 const elapsed=Math.max(0,Math.floor(now-(chat.started_at||now)));
 if(active){
  const phase=active.state;
  return {phase,title:titles[phase]||'임무 진행 중',message:active.message||({navigating:'승인한 목적지로 이동하고 있습니다.',paused:'임무가 일시정지되어 있습니다.'}[phase]||'승인한 임무를 진행하고 있습니다.'),elapsed_seconds:Number.isFinite(active.created_at)?Math.max(0,Math.floor(now-active.created_at)):null,running:phase!=='paused'};
 }
 if(data.edge?.thermal?.phase==='cooling' && (chat.busy||data.edge.busy||data.edge.preloading))return {phase:'cooling',title:'기기 온도 확인 중',message:'기기가 식기를 기다리고 있습니다.',elapsed_seconds:chat.busy?elapsed:null,running:true};
 if(data.edge?.phase==='releasing_navigation'&&(chat.busy||data.edge.busy))return {phase:'request_preparing',title:'요청 준비 중',message:'요청을 처리할 준비를 하고 있습니다.',elapsed_seconds:elapsed,running:true};
 if(chat.busy){
  if(chat.phase==='preparing'&&[...preparationPhases,'failed','cancel_failed','canceled'].includes(startup.phase))return preparationProgress(startup);
  return {phase:chat.phase,title:titles[chat.phase]||'요청 처리 중',message:chat.message,elapsed_seconds:elapsed,running:true};
 }
 if(preparationPhases.includes(startup.phase))return preparationProgress(startup);
 return null;
}

export function departureReady(data, connected=true){
 if(!data)return false;
 const r=data.rover||{}, f=r.fcu||{}, ext=r.external_navigation||{};
 if(r.telemetry_fresh===false||!currentVehiclePose(data,connected)||!r.ready||ext.fault_latched||r.reason?.startsWith('stop_latched:'))return false;
 if(!data.startup)return true;
 if([...preparationPhases,'failed','cancel_failed','canceled'].includes(data.startup.phase))return false;
 const departure=data.startup.checks?.find(check=>check.id==='departure');
 return !!(f.connected&&f.armed&&f.mode==='GUIDED'&&ext.fresh&&ext.ready&&departure?.ok===true);
}

// A request may be available while departure is not. The status banner uses
// the same live work and preparation cause as chat, then actual position and
// departure evidence, rather than the availability of a request button.
export function serviceNotice(data, connected=true, now=Date.now()/1000){
 if(!connected)return '연결 끊김 · 상태를 다시 확인하고 있습니다';
 if(data.offline_gpu_busy)return '오프라인 작업이 GPU를 사용 중이에요 · 작업이 끝나면 대화와 주행 준비를 이용할 수 있어요';
 if(data.mode==='preview')return '화면 미리보기 · 실제 차량을 움직이지 않습니다';
 const progress=missionProgress(data,now);
 if(progress)return [progress.title,progress.message].filter(Boolean).join(' · ');
 if(data.edge?.preloading)return '대화 모델 준비 중 · 요청을 보내면 준비가 끝나는 대로 답변합니다';
 if(data.edge?.memory_blocked)return data.edge.message||'모델 메모리 해제 상태를 확인해 주세요';
 if(data.edge?.busy)return data.edge.message||'요청 처리 중';
 const startup=data.startup||{}, r=data.rover||{};
 if(['failed','cancel_failed'].includes(startup.phase)){
  const failed=preparationProgress(startup);
  return [failed.title,failed.message].filter(Boolean).join(' · ');
 }
 if(r.external_goal)return '외부 주행 요청 진행 중 · 종료 후 새 요청을 보낼 수 있습니다';
 if(!r.connected||r.telemetry_fresh===false)return '차량 상태 수신 대기 · 현재 위치와 시동 상태를 확인할 수 없습니다';
 if(!r.map_match)return '지도 확인 대기 · 차량과 웹의 지도 일치를 확인하지 못했습니다';
 if(r.external_navigation?.fault_latched||r.reason?.startsWith('stop_latched:'))return '위치 복구 필요 · 다시 준비하면 현재 위치부터 확인합니다';
 if(!currentVehiclePose(data,connected))return '현재 위치 확인 대기 · 확인된 위치에서 경로와 출발 준비를 이어갑니다';
 if(departureReady(data,connected))return '출발 준비 완료 · 목적지와 경로를 확인해 주세요';
 if(startup.phase==='canceled')return '준비 취소됨 · 현재 위치는 확인됐으며 주행은 시작하지 않습니다';
 return '현재 위치 확인 완료 · 출발 준비가 필요합니다';
}

// These fields identify the exact backend operation that the operator saw.
export function requestCancellation(chat) {
 if (!chat?.busy || !chat.operation_id || !chat.request_key || !chat.conversation_id) return null;
 const body = {conversation_id: chat.conversation_id, request_key: chat.request_key, operation_id: chat.operation_id};
 if (chat.plan_operation) body.plan_operation = chat.plan_operation;
 return body;
}

export function requestBlocked(data) {
 return !!(data.offline_gpu_busy || data.chat?.busy || data.active || data.rover?.external_goal ||
  (data.edge?.busy && !data.edge.preloading) ||
  preparationPhases.includes(data.startup?.phase));
}
