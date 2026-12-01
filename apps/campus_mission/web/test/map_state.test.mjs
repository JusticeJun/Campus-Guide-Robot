import test from 'node:test';
import assert from 'node:assert/strict';
import {currentVehiclePose,mapPresentation,currentClarification,selectionIssue,selectionReady,planActionLabel,displayGeometryKey,restoreDisplayGeometry} from '../src/map_state.mjs';

test('a poll reuses only labels and regions from the exact displayed map',()=>{
 const previous={fingerprint:'field',places:['old'],display:{revision:'a',labels:['gate'],regions:[[1,2]],warning:'old'}};
 const partial={fingerprint:'field',places:['new'],display:{revision:'a',geometry_cached:true,warning:'new'}};
 const full={fingerprint:'field',places:['new'],display:{revision:'a',labels:['gate'],regions:[[1,2]],warning:'new'}};
 assert.equal(displayGeometryKey(previous),'field.a');
 assert.equal(displayGeometryKey(partial),'');
 assert.deepEqual(restoreDisplayGeometry(partial,previous),full);
 assert.equal(restoreDisplayGeometry(full,null),full);
 for(const other of [null,partial,{...previous,fingerprint:'other'},{...previous,display:{...previous.display,revision:'b'}}])
  assert.throws(()=>restoreDisplayGeometry(partial,other));
});

test('approval describes the per-stop count and requested total for static and moving photography',()=>{
 const plan={photo_count:1,photo_quantity:{count:2,scope:'total'},stops:[{},{},{role:'exit'}]};
 const preview={decision:{task:'photograph'},plan};
 assert.equal(planActionLabel(preview),'관찰 지점마다 촬영 1장 · 총 2장');
 plan.capture_mode='on_route';
 assert.equal(planActionLabel(preview),'이동 중 촬영 총 2장');
 plan.photo_quantity={count:1,scope:'per_stop'};
 assert.equal(planActionLabel(preview),'이동 중 지점마다 촬영 1장');
 delete plan.photo_quantity;
 assert.equal(planActionLabel(preview),'이동 중 촬영');
 preview.decision.task='navigate';
 assert.equal(planActionLabel(preview),'이동만');
});

test('inspection approval describes the observation and reserves frame counts for the actual report',()=>{
 const plan={stops:[{}, {role:'exit'}],photo_count:2,photo_quantity:{count:2,scope:'per_stop'}};
 const preview={decision:{task:'inspect'},plan};
 assert.equal(planActionLabel(preview),'도착 후 촬영 및 현장 확인');
 plan.stops.unshift({});
 assert.equal(planActionLabel(preview),'관찰 지점마다 촬영 및 현장 확인');
 plan.source='user_map_region';
 assert.equal(planActionLabel(preview),'구간 촬영 및 현장 확인');
 plan.capture_mode='on_route';
 assert.equal(planActionLabel(preview),'이동 중 구간 촬영 및 현장 확인');
 preview.decision.task='photograph';
 delete plan.capture_mode;
 assert.equal(planActionLabel(preview),'관찰 지점마다 촬영 2장');
 delete plan.photo_quantity;
 assert.equal(planActionLabel(preview),'관찰 지점마다 촬영');
});

const pose={x:21,y:-17,yaw:-1.5};
const path=[pose,{x:21,y:-30,yaw:-1.5}];
function sample(){return {map:{fingerprint:'campus'},rover:{connected:true,map_match:true,ready:true,pose_valid:true,pose:{...pose},path,path_goal_id:'goal-1',navigation:'executing'},active:{id:'mission-1',nav_goal_id:'goal-1',state:'navigating'}};}
function preview(){return {start:{...pose},start_source:'live',approval:'pending',plan:{map_fingerprint:'campus',stops:[{pose:path.at(-1)}]},route:{status:'planned',legs:[{path}]}};}

test('pause, disarm and goal completion preserve the live vehicle while ending its route',()=>{
 const data=sample(), plan={...preview(),mission_id:'mission-1'};
 for(const phase of ['navigating','paused','pausing']){
  data.active.state=phase; data.rover.ready=false;
  data.rover.fcu={armed:false,mode:'MANUAL'};
  const shown=mapPresentation(data,plan);
  assert.deepEqual(shown.pose,pose);
  assert.deepEqual(shown.path,path);
  assert.equal(shown.plan.start,null);
  assert.equal(shown.plan.location_unverified,false);
  assert.deepEqual(shown.plan.route.legs,[]);
 }
 data.active=null;
 const ended=mapPresentation(data,plan);
 assert.deepEqual(ended.pose,pose);
 assert.equal(ended.plan,null);
 assert.deepEqual(ended.path,[]);
});

test('failed or canceled old conversation cannot put its origin or destination back on current map',()=>{
 for(const status of ['succeeded','failed','canceled','interrupted']){
  const data=sample(); data.active=null;
  const plan={...preview(),mission_id:'old-mission',state:status};
  assert.equal(mapPresentation(data,plan).plan,null);
  data.active={id:'new-mission',nav_goal_id:'new-goal',state:'planning'};
  assert.equal(mapPresentation(data,plan).plan,null);
  assert.deepEqual(mapPresentation(data,plan).path,[]);
 }
});

test('unknown location, new session or broken web connection never fall back to zero or old pose',()=>{
 const data=sample(); data.active=null;
 for(const patch of [{pose_valid:false},{connected:false},{map_match:false},{pose:null},{pose:{x:NaN,y:0,yaw:0}},{pose:{x:0,y:Infinity,yaw:0}}]){
  const changed={...data,rover:{...data.rover,...patch}};
  const shown=mapPresentation(changed,preview());
  assert.equal(shown.pose,null);
  assert.equal(shown.plan.start,null);
  assert.equal(shown.plan.location_unverified,true);
  assert.deepEqual(shown.plan.route.legs,[]);
  assert.deepEqual(shown.path,[]);
  assert.equal(shown.plan.plan.stops.length,1); // The requested destination survives.
 }
 assert.equal(currentVehiclePose(data,false),null);
 assert.equal(mapPresentation(data,preview(),false).plan.start,null);
});

test('moving rover while an LLM request is busy hides its obsolete preview immediately',()=>{
 const data=sample(); data.active=null; data.chat={busy:true,phase:'planning'};
 const plan=preview();
 assert.equal(mapPresentation(data,plan).plan.route.legs.length,1);
 data.rover.pose={x:32,y:-26,yaw:-1.5};
 const shown=mapPresentation(data,plan);
 assert.deepEqual(shown.pose,data.rover.pose);
 assert.equal(shown.plan.start,null);
 assert.equal(shown.plan.location_unverified,true);
 assert.deepEqual(shown.plan.route.legs,[]);
 assert.deepEqual(plan.start,pose); // Never mutate the conversation's approved destinations.
 data.rover.pose={...pose,yaw:0};
 assert.equal(mapPresentation(data,plan).plan.start,null);
});

test('unrelated planner paths and old map previews cannot become the active route',()=>{
 const data=sample();
 data.rover.path_goal_id='old-goal';
 assert.deepEqual(mapPresentation(data,preview()).path,[]);
 const wrong=preview(); wrong.plan.map_fingerprint='previous-map';
 assert.equal(mapPresentation(data,wrong).plan,null);
 data.active=null; data.rover.external_goal=true;
 assert.deepEqual(mapPresentation(data,null).path,path);
});

test('current controller path is separate from a stale global planner candidate',()=>{
 const data=sample(), local=[pose,{x:22,y:-19,yaw:-1.2}];
 Object.assign(data.rover,{path_age:23,tracking_path:local,tracking_path_age:.4,tracking_path_goal_id:'goal-1'});
 const shown=mapPresentation(data,null);
 assert.deepEqual(shown.path,path);
 assert.deepEqual(shown.trackingPath,local);
 assert.deepEqual(mapPresentation({...data,rover:{...data.rover,path:[],path_goal_id:null}},null).trackingPath,local);
 for(const change of [{tracking_path_age:2},{tracking_path_age:null},{tracking_path_goal_id:'old-goal'},{pose_valid:false}]){
  assert.deepEqual(mapPresentation({...data,rover:{...data.rover,...change}},null).trackingPath,[]);
 }
 data.active=null;
 assert.deepEqual(mapPresentation(data,null).trackingPath,[]);
});

test('brief web timeout shows only a historical marker, then expires and recovers',()=>{
 const data=sample();data.received_at=10000;
 const disconnected=mapPresentation(data,null,false,13000);
 assert.equal(disconnected.pose,null);
 assert.deepEqual(disconnected.lastPose,pose);
 assert.equal(disconnected.lastPoseAge,3);
 assert.deepEqual(disconnected.path,[]);
 assert.deepEqual(disconnected.lastPath,path);
 assert.deepEqual(disconnected.trackingPath,[]);
 assert.equal(mapPresentation(data,null,false,20001).lastPose,null);
 assert.deepEqual(mapPresentation(data,null,false,20001).lastPath,[]);
 assert.deepEqual(mapPresentation(data,null,true,21000).pose,pose);
 assert.equal(mapPresentation(data,null,true,21000).lastPose,null);
 for(const patch of [{pose_valid:false},{map_match:false},{connected:false},{pose:null}]){
  assert.equal(mapPresentation({...data,rover:{...data.rover,...patch}},null,false,13000).lastPose,null);
 }
 delete data.received_at;
 assert.equal(mapPresentation(data,null,false,13000).lastPose,null);
});


test('a superseded approval or failed calculation cannot paint a drivable route',()=>{
 const data=sample();data.active=null;
 for(const patch of [{approval:'revision_requested'},{approval:'destination_pending'},{route:{status:'failed',legs:[{path}]}}]){
  const shown=mapPresentation(data,{...preview(),...patch});
  assert.equal(shown.plan.start,null);
  assert.deepEqual(shown.plan.route.legs,[]);
 }
 assert.equal(mapPresentation({...data,active:{id:'other'}},preview()).plan,null);
 assert.equal(mapPresentation({...data,rover:{...data.rover,external_goal:true}},preview()).plan,null);
});

test('suggested observation stops are bound to the displayed artwork revision',()=>{
 const data=sample();data.active=null;data.map.display={revision:'r1'};
 const p=preview();p.plan={...p.plan,source:'suggested_observation_area',display_revision:'r1'};
 assert.ok(mapPresentation(data,p).plan);
 assert.equal(mapPresentation({...data,map:{...data.map,display:{revision:'r2'}}},p).plan,null);
 assert.equal(mapPresentation(data,{...p,plan:{...p.plan,display_revision:null}}).plan,null);
});

test('inferred map pins use the displayed artwork revision and semantic candidates may have no pin',()=>{
 const map={fingerprint:'current',display:{revision:'r1'}};
 const p={id:'offer',map_fingerprint:'current',inferred:true,display_revision:'r1',
  options:[{number:1,id:'one',name:'청운관 접근 후보',position:{x:0,y:1}}]};
 assert.equal(currentClarification(p,map),p);
 for (const next of [{fingerprint:'old',display:{revision:'r1'}},{...map,display:{revision:'r2'}},{fingerprint:'current'}]){
  assert.equal(currentClarification(p,next),null);
 }
 assert.equal(currentClarification({...p,options:[]},map),null);
 const manual={...p,inferred:false,options:[{...p.options[0],position:null}]};
 assert.equal(currentClarification(manual,map),manual);
});

test('SVG raster cell centres round trip across image rotation and nonzero map origin',async()=>{
 const {projectMap,unprojectMap}=await import('../src/map_coordinates.js');
 for (const rotation_deg of [0,-90]){
  const m={origin:[15,-9,Math.PI/2],width:7,height:5,resolution:.2,display:{rotation_deg}};
  const world={x:15-.5*.2,y:-9+.5*.2};
  const [u,v]=projectMap(world,m);
  const expected=rotation_deg===0?[.5,4.5]:[4.5,6.5];
  assert.ok(Math.abs(u-expected[0])<1e-10&&Math.abs(v-expected[1])<1e-10);
  const restored=unprojectMap(expected,m);
  assert.ok(Math.abs(restored.x-world.x)<1e-10&&Math.abs(restored.y-world.y)<1e-10);
 }
});


test('map selection checks explicit points and valid world area before submit',()=>{
 const box=(w,h)=>({kind:'rectangle',closed:true,points:[[0,0],[w,0],[w,h],[0,h]]});
 assert.equal(selectionReady({kind:'point',point:{x:0,y:0}}),true);
 assert.equal(selectionReady({kind:'point',point:null}),false);
 assert.equal(selectionReady(box(1,1)),false);
 assert.match(selectionIssue(box(1,1)),/작아요/);
 assert.equal(selectionReady(box(1,2)),true);
 assert.equal(selectionReady(box(40,25)),true);
 assert.equal(selectionReady(box(40,25.1)),false);
 assert.equal(selectionReady({...box(4,4),closed:false}),false);
 const required={selection_kind:'rectangle'};
 assert.equal(selectionReady({context:required,kind:'point',point:{x:0,y:0}}),false);
 assert.equal(selectionReady({...box(2,2),context:required}),true);
});

test('an inspection without a current pose displays only its destination pin',()=>{
 const p=preview();
 p.decision={task:'inspect'};
 p.plan.destination_pin={x:3,y:2};
 p.plan.capture_track={frames:[{pose}]};
 const shown=mapPresentation({map:{fingerprint:'campus'},rover:{}},p,false).plan;
 assert.deepEqual(shown.plan.destination_pin,{x:3,y:2});
 assert.ok(shown.plan.views_pending_location);
 assert.deepEqual(shown.plan.stops,[]);
 assert.equal(shown.plan.capture_track,null);
 assert.deepEqual(shown.route.legs,[]);
});
