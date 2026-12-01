import test from 'node:test';
import assert from 'node:assert/strict';
import {missionProgress,departureReady,serviceNotice} from '../src/mission_flow.mjs';

test('route preparation reports localization without claiming drive permission',()=>{
 const data={chat:{busy:true,phase:'preparing',message:'주행 준비',started_at:10},startup:{phase:'localizing',arm_requested:false,message:'카메라와 지도를 맞추는 중',elapsed_seconds:4}};
 const progress=missionProgress(data,100);
 assert.equal(progress.title,'경로 계산 전 위치 확인 중');
 assert.equal(progress.message,data.startup.message);
 assert.equal(progress.elapsed_seconds,4);
 assert.equal(progress.running,true);
});

test('arming and failure replace stale generic chat preparation immediately',()=>{
 const data={chat:{busy:true,phase:'preparing',message:'현재 위치 확인 중'},startup:{phase:'arming',arm_requested:true,message:'PreArm: VisOdom: yaw diff'}};
 assert.equal(missionProgress(data).title,'시동 준비 중');
 data.startup={phase:'failed',message:'지도 프로세스가 종료됐습니다.'};
 const progress=missionProgress(data);
 assert.equal(progress.title,'준비 실패');
 assert.equal(progress.message,data.startup.message);
 assert.equal(progress.running,false);
 assert.equal(progress.failed,true);
});

test('new destination work is not hidden by a previous failed preparation',()=>{
 const data={chat:{busy:true,phase:'locating',message:'누리관 정문을 표시합니다.'},startup:{phase:'failed',message:'이전 준비 실패'}};
 assert.equal(missionProgress(data).title,'목적지 확인 중');
 assert.equal(missionProgress(data).message,data.chat.message);
});

test('manual preparation and active mission share actual backend messages',()=>{
 const data={chat:{busy:false},startup:{phase:'starting',message:'센서·지도 실행 상태 확인',elapsed_seconds:7}};
 assert.equal(missionProgress(data).message,data.startup.message);
 data.active={state:'navigating',message:'누리관 정문으로 이동합니다.'};
 assert.equal(missionProgress(data).title,'주행 중');
 assert.equal(missionProgress(data).message,data.active.message);
});

test('completed or canceled work never appears to keep preparing',()=>{
 for(const phase of ['idle','localized','ready','canceled','failed'])
  assert.equal(missionProgress({chat:{busy:false,phase:'completed'},startup:{phase}}),null);
});

function live(){
 return {mode:'live',map:{fingerprint:'campus'},chat:{busy:false},startup:{phase:'ready',checks:[{id:'departure',ok:true}]},
  rover:{connected:true,map_match:true,ready:true,pose_valid:true,pose:{x:21,y:-17,yaw:-1.5},
   fcu:{connected:true,armed:true,mode:'GUIDED'},external_navigation:{fresh:true,ready:true}}};
}

test('banner follows the same preparation, dialogue and active mission cause as chat',()=>{
 const data=live();
 data.chat={busy:true,phase:'preparing',message:'주행 준비'};
 data.startup={phase:'localizing',arm_requested:false,message:'카메라와 지도 위치 확인 중'};
 assert.equal(serviceNotice(data),missionProgress(data).title+' · '+data.startup.message);
 data.startup={phase:'failed',message:'지도 프로세스가 종료됐습니다.'};
 assert.equal(serviceNotice(data),'준비 실패 · 지도 프로세스가 종료됐습니다.');
 data.chat={busy:true,phase:'locating',message:'누리관 정문을 표시합니다.'};
 assert.equal(serviceNotice(data),'목적지 확인 중 · 누리관 정문을 표시합니다.');
 data.active={state:'paused',message:'운전자가 임무를 일시정지했습니다.'};
 assert.equal(serviceNotice(data),'일시정지 · 운전자가 임무를 일시정지했습니다.');
});

test('matching map and available requests never imply verified position or departure readiness',()=>{
 const data=live();
 assert.equal(departureReady(data),true);
 assert.match(serviceNotice(data),/^출발 준비 완료/);
 data.rover.pose_valid=false;
 assert.equal(departureReady(data),false);
 assert.match(serviceNotice(data),/^현재 위치 확인 대기/);
 data.rover.pose_valid=true;
 data.rover.fcu={connected:true,armed:false,mode:'MANUAL'};
 assert.equal(departureReady(data),false);
 assert.equal(serviceNotice(data),'현재 위치 확인 완료 · 출발 준비가 필요합니다');
 data.rover.fcu={connected:true,armed:true,mode:'GUIDED'};
 data.startup.checks[0].ok=false;
 assert.equal(departureReady(data),false);
 assert.doesNotMatch(serviceNotice(data),/^출발 준비 완료/);
 data.startup.checks[0].ok=true;
 data.rover.external_navigation.fresh=false;
 assert.equal(departureReady(data),false);
 assert.equal(departureReady(data,false),false);
 assert.match(serviceNotice(data,false),/^연결 끊김/);
});

test('failed and canceled preparation remain explicit after the worker finishes',()=>{
 const data=live();
 // A leftover ready bit must not override the preparation outcome.
 data.startup={phase:'failed',message:'새 정합 위치를 확인하지 못했습니다.'};
 assert.equal(serviceNotice(data),'준비 실패 · 새 정합 위치를 확인하지 못했습니다.');
 assert.equal(departureReady(data),false);
 data.startup={phase:'cancel_failed',message:'준비 프로세스 종료를 확인 중입니다.'};
 assert.equal(serviceNotice(data),'취소 확인 필요 · 준비 프로세스 종료를 확인 중입니다.');
 data.startup={phase:'canceled'};
 assert.match(serviceNotice(data),/^준비 취소됨/);
 assert.equal(departureReady(data),false);
 data.rover.pose_valid=false;
 assert.match(serviceNotice(data),/^현재 위치 확인 대기/);
});

test('lost position with a latched fault gives a recovery action and shares recovery progress',()=>{
 const data=live();
 data.rover.pose_valid=false;
 data.rover.ready=false;
 data.rover.external_navigation={fresh:true,fault_latched:true,coordinate_fault:true};
 assert.match(serviceNotice(data),/^위치 복구 필요/);
 assert.match(serviceNotice(data),/다시 준비/);
 assert.equal(departureReady(data),false);
 data.chat={busy:true,phase:'preparing'};
 data.startup={phase:'recovering',arm_requested:false,message:'현재 위치를 다시 확인하고 있습니다.'};
 const progress=missionProgress(data);
 assert.equal(progress.title,'현재 위치 복구 중');
 assert.equal(progress.running,true);
 assert.equal(serviceNotice(data),progress.title+' · '+progress.message);
 assert.equal(departureReady(data),false);
});

test('only a live operation yields a cancellation binding, including retries of one plan',async()=>{
 const {requestCancellation}=await import('../src/mission_flow.mjs');
 const chat={busy:true,conversation_id:'one',request_key:'p',operation_id:'retry-2',plan_operation:'route'};
 assert.deepEqual(requestCancellation(chat),{conversation_id:'one',request_key:'p',operation_id:'retry-2',plan_operation:'route'});
 for(const missing of Object.keys(chat).filter(k=>k!=='plan_operation')){
  assert.equal(requestCancellation({...chat,[missing]:undefined}),null);
 }
});

test('prewarming accepts a conversation, external goals and vehicle preparation block submission',async()=>{
 const {requestBlocked}=await import('../src/mission_flow.mjs');
 const data={edge:{busy:true,preloading:true}};
 assert.equal(requestBlocked(data),false);
 assert.match(serviceNotice(data),/대화 모델 준비/);
 for(const state of [{edge:{busy:true}}, {chat:{busy:true}}, {active:{id:'m'}}, {rover:{external_goal:true}}, {startup:{phase:'arming'}}])
  assert.equal(requestBlocked(state),true);
});

test('active mission elapsed time uses mission creation, idle thermal history never implies current processing',()=>{
 const data={chat:{started_at:89},edge:{thermal:{phase:'cooling'}}};
 assert.equal(missionProgress(data,100),null);
 data.active={state:'paused',created_at:70};
 assert.equal(missionProgress(data,100).elapsed_seconds,30);
 assert.equal(missionProgress(data,100).running,false);
 const state=live();
 state.startup.checks=[];
 assert.equal(departureReady(state),false);
});


test('exclusive GPU evaluation reports the actual blocker until it releases',async()=>{
 const {requestBlocked}=await import('../src/mission_flow.mjs');
 const data={...live(),offline_gpu_busy:true};
 assert.ok(requestBlocked(data));
 assert.match(serviceNotice(data),/오프라인 작업이 GPU를 사용 중/);
 assert.match(serviceNotice(data,false),/연결 끊김/);
 data.offline_gpu_busy=false;
 assert.equal(requestBlocked(data),false);
});
