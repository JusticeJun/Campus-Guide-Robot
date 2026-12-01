import {useState,useEffect,useLayoutEffect,useRef} from 'react';
import {createRoot} from 'react-dom/client';
import {Waves,Compass,MapPin,Camera,Navigation,Play,Square,ArrowUpRight,Plus,LocateFixed,Settings2,History,Check,AlertCircle,Radio,Eye,X,RefreshCw,Pencil,Trash2} from 'lucide-react';
import roverMascot from './assets/baekgyeong-rover.png';
import {lockPageZoom} from './dashboard_gestures.js';
import {ConversationHistory} from './conversation_history.jsx';
import {MapSelectionPanel,selectionReady} from './map_selection.jsx';
import {missionProgress,preparationPhases,departureReady,serviceNotice,requestCancellation} from './mission_flow.mjs';
import {currentVehiclePose,finitePose,displayGeometryKey,restoreDisplayGeometry} from './map_state.mjs';
import {api,json,uid,submitLocationChoice} from './dashboard_api.js';
import {CameraPanel,ConversationMissions} from './mission_display.jsx';
import {MapPanel} from './map_panel.jsx';
import {ChatPanel} from './chat_panel.jsx';

lockPageZoom();

function WebUpdateNotice(){
 const [available,setAvailable]=useState(false);
 useEffect(()=>{
  const version=document.querySelector('meta[name="campus-web-build"]')?.content;
  if(!version)return;
  let stopped=false,checking=false;
  async function check(){
   if(document.hidden||checking)return;
   checking=true;
   try{
    const response=await fetch('/index.html',{cache:'no-store'});
    if(!response.ok)return;
    const html=new DOMParser().parseFromString(await response.text(),'text/html');
    const next=html.querySelector('meta[name="campus-web-build"]')?.content;
    if(!stopped&&next&&next!==version)setAvailable(true);
   }catch{}finally{checking=false;}
  }
  check();const timer=setInterval(check,30000);
  document.addEventListener('visibilitychange',check);
  return()=>{stopped=true;clearInterval(timer);document.removeEventListener('visibilitychange',check);};
 },[]);
 return available&&<div className="notice web-update" role="status"><span>화면이 업데이트됐어요. 새로고침하면 새 기능을 사용할 수 있어요.</span><button className="secondary" onClick={()=>location.reload()}><RefreshCw size={15}/>새로고침</button></div>;
}

function StartupPanel({data,busy,connected,conversation,action,tell}){
 const s=data.startup, f=data.rover.fcu, phase=s.phase;
 const preparing=preparationPhases.includes(phase);
 const failed=['failed','cancel_failed'].includes(phase);
 const recoveryNeeded=data.rover.external_navigation?.fault_latched||data.rover.reason?.startsWith('stop_latched:');
 const elapsed=Math.max(0,s.elapsed_seconds||0);
 const labels={idle:'출발 준비',starting:'차량 연결 중',localizing:'현재 위치 확인 중',localized:'현재 위치 확인 완료',recovering:'위치 다시 확인 중',arming:'출발 준비 중',ready:'준비 절차 완료',failed:'준비 확인 필요',canceling:'준비 취소 확인 중',canceled:'준비 취소됨',cancel_failed:'취소 확인 필요'};
 const flow=connected?missionProgress(data):null;
 const telemetryCurrent=connected&&data.rover.connected&&data.rover.telemetry_fresh!==false;
 const outdatedLocation=phase==='localized'&&!currentVehiclePose(data,connected);
 const chatPreparing=data.chat?.busy&&data.chat.phase==='preparing';
 const otherOwner=chatPreparing&&data.chat.conversation_id!==conversation;
 const cancelBody=chatPreparing?requestCancellation(data.chat):s.request_id?{request_id:s.request_id}:null;
 const vehicleReady=departureReady(data,connected);
 return <section className={'card vehicle-controls startup-panel '+(failed?'startup-failed':'')} aria-busy={preparing}>
  <div className="startup-main"><div className="startup-heading"><h3><Radio size={17}/>{!connected?'차량 상태 확인 대기':flow?flow.title:recoveryNeeded&&!preparing?'주행 중단 · 복구 필요':vehicleReady&&!preparing?'준비 완료':outdatedLocation?'현재 위치 재확인':phase==='ready'?'출발 준비 재확인':labels[phase]||'주행 서비스'}</h3>{preparing&&connected&&<span className="startup-clock"><RefreshCw className="startup-spin" size={14}/>{Math.floor(elapsed/60)}분 {elapsed%60}초 경과</span>}</div>
  <p className="startup-message" role="status">{!connected?'웹 연결이 끊겨 현재 차량 상태를 확인할 수 없습니다.':flow?flow.message:recoveryNeeded&&!preparing?(data.rover.external_navigation?.coordinate_fault||data.rover.external_navigation?.reason?.includes('discontinuity')?'위치가 갑자기 달라져 멈췄습니다. 다시 준비를 눌러 주세요.':'주행을 계속할 수 없어 멈췄습니다. 다시 준비를 눌러 주세요.'):vehicleReady&&!preparing?'출발할 수 있습니다. 지도에서 목적지와 경로를 확인해 주세요.':outdatedLocation?'이전에 확인한 위치를 다시 확인해야 합니다.':phase==='ready'&&!vehicleReady?'준비 상태가 바뀌었습니다. 다시 준비를 눌러 주세요.':s.message}</p>
  <div className="startup-checks">{(s.checks||[]).map(c=><span key={c.id} className={telemetryCurrent&&c.ok?'verified':'pending'}><i>{telemetryCurrent&&c.ok?<Check size={12}/>:<span/>}</i>{c.label}<small>{!telemetryCurrent?'미확인':c.ok?'확인':'대기'}</small></span>)}</div>
  <div className="startup-footer"><span>{!telemetryCurrent||f?.connected&&typeof f.armed!=='boolean'?'시동 상태 미확인':f?.connected?(f.armed?'시동 켜짐':'시동 꺼짐'):'차량 연결 대기'}</span><span>{!connected?'웹 연결 끊김 · 재연결 중':telemetryCurrent?'차량 상태 수신 중':'차량 상태 수신 대기'}</span></div></div>
  <div className="vehicle-buttons"><button className="primary" disabled={!connected||busy||data.offline_gpu_busy||data.chat?.busy||(data.edge?.busy&&!data.edge.preloading)||!!data.rover.external_goal||!!data.active||preparing||vehicleReady||phase==='cancel_failed'} onClick={()=>action(async()=>{await json(recoveryNeeded?'/api/vehicle/recover':'/api/vehicle/prepare',{});tell(recoveryNeeded?'오류 복구를 시작합니다. 이전 목적지는 자동 재개하지 않습니다.':'출발 준비를 시작합니다.');})}><Play size={15}/>{vehicleReady?'준비 완료':recoveryNeeded?'다시 준비':['ready','failed','canceled'].includes(phase)?'다시 준비':'출발 준비'}</button>
  {(preparing||phase==='cancel_failed')&&!otherOwner&&<button className="secondary" disabled={!connected||busy||phase==='canceling'||!cancelBody} onClick={()=>action(async()=>{await json(chatPreparing?'/api/cancel':'/api/vehicle/cancel-prepare',cancelBody);tell('준비 취소를 요청했습니다. 센서와 지도는 유지됩니다.');})}><Square size={15}/>{phase==='canceling'?'취소 확인 중':'준비 취소'}</button>}
  <button className="secondary" disabled={!telemetryCurrent||busy||!f?.connected||phase==='canceling'} onClick={()=>action(async()=>{await json('/api/vehicle/disarm',{});tell('시동을 해제했습니다. 지도·센서는 유지됩니다.');})}>시동 해제</button></div>
 </section>;
}

function PlaceEditor({edit,setEdit,existing,disabled,busy,poseAvailable,onSave,onPose}){
 const [aliases,setAliases]=useState(edit.aliases.join(', '));
 const categories={landmark:'주요 지점',building_entrance:'건물 입구',cafe:'카페',parking:'주차장',smoking_area:'흡연 구역',trash_bin:'쓰레기통'};
 return <form className="edit-panel" aria-label={existing?'장소 수정':'장소 등록'} onSubmit={e=>{e.preventDefault();if(!disabled&&finitePose(edit.observation_pose))onSave({...edit,name:edit.name.trim(),aliases:[...new Set(aliases.split(/[,，]/).map(a=>a.trim()).filter(Boolean))]});}}>
  <div className="card-head"><h3><MapPin size={18}/>{existing?'장소 수정':'새 장소 등록'}</h3><button type="button" aria-label="편집 닫기" disabled={busy} onClick={()=>setEdit(null)}><X size={20}/></button></div>
  <p>지도에서 위치를 누르고 바라볼 방향으로 드래그하세요. 이름과 설명도 함께 저장됩니다.</p>
  <label>장소 이름<input autoFocus required maxLength={80} value={edit.name} onChange={e=>setEdit({...edit,name:e.target.value})}/></label>
  <label>다른 이름 <span>· 쉼표로 구분</span><input value={aliases} placeholder="예: 누리관 입구, 누리" onChange={e=>setAliases(e.target.value)}/></label>
  <label>분류<select value={edit.category} onChange={e=>setEdit({...edit,category:e.target.value})}>{!categories[edit.category]&&<option value={edit.category}>{edit.category}</option>}{Object.entries(categories).map(([value,label])=><option key={value} value={value}>{label}</option>)}</select></label>
  <label>장소 설명<textarea aria-label="장소 설명" maxLength={500} rows={2} value={edit.note} placeholder="어디를 바라보는 지점인지 적어 주세요" onChange={e=>setEdit({...edit,note:e.target.value})}/></label>
  <div className="edit-coords">{['x','y','yaw'].map(k=><label key={k}>{k==='yaw'?'방향 (°)':k.toUpperCase()+' (m)'}<input required type="number" step="any" value={Number.isFinite(edit.observation_pose?.[k])?Number((edit.observation_pose[k]*(k==='yaw'?180/Math.PI:1)).toFixed(3)):''} onChange={e=>setEdit({...edit,observation_pose:{...edit.observation_pose,[k]:e.target.value===''?null:Number(e.target.value)*(k==='yaw'?Math.PI/180:1)},approximate:true,source:'operator'})}/></label>)}</div>
  <button type="button" className="secondary full" disabled={disabled||!poseAvailable} onClick={onPose}><LocateFixed size={16}/>현재 로버 위치·방향 가져오기</button>
  <button className="primary full" disabled={disabled||!edit.name.trim()||!finitePose(edit.observation_pose)}><Check size={16}/>변경사항 저장</button>
 </form>;
}

function DeletePlaceDialog({place,busy,disabled,onClose,onDelete}){
 const dialog=useRef();
 useEffect(()=>{const d=dialog.current;d.showModal();return()=>d.close();},[]);
 return <dialog ref={dialog} className="delete-dialog" aria-labelledby="delete-place-title" aria-describedby="delete-place-description" onCancel={e=>{e.preventDefault();if(!busy)onClose();}}>
  <div className="delete-symbol"><Trash2 size={24}/></div><h2 id="delete-place-title">{place.name}을(를) 삭제할까요?</h2>
  <p id="delete-place-description">이 지도의 목적지 목록에서 삭제됩니다.<br/>이전 임무 기록과 촬영한 사진은 그대로 남습니다.</p>
  <div className="dialog-actions"><button autoFocus className="secondary" disabled={busy} onClick={onClose}>유지하기</button><button className="danger" disabled={disabled} onClick={onDelete}>{busy?'삭제 중…':'장소 삭제'}</button></div>
 </dialog>;
}

function App(){
 const [data,setData]=useState(null),[selected,setSelected]=useState(''),[busy,setBusy]=useState(false),[toast,setToast]=useState(''),[edit,setEdit]=useState(null),[tab,setTab]=useState('mission'),[connected,setConnected]=useState(false),[deleting,setDeleting]=useState(null),[plan,setPlan]=useState(null),[clarification,setClarification]=useState(null);
 const [chatCurrent,setChatCurrent]=useState(false),[revision,setRevision]=useState(0);
 const [connectionError,setConnectionError]=useState(''),[visible,setVisible]=useState(!document.hidden);
 const actionInFlight=useRef(false),stateSequence=useRef(0),previousMap=useRef(null);
 const [thread,setThread]=useState(null),[missionHistory,setMissionHistory]=useState(null);
 const [mapContext,setMapContext]=useState(null),[picking,setPicking]=useState(null);
 function chooseTarget(){if(!chatCurrent||!connected||!mapContext||mapContext.map_fingerprint!==data?.map.fingerprint)return;setEdit(null);setPicking({context:mapContext,kind:mapContext.selection_kind==='rectangle'||['suggested_observation_area','user_map_region'].includes(plan?.plan?.source)?'rectangle':'point',point:null,points:[],closed:false,pan:false});document.querySelector('.map-card')?.scrollIntoView({behavior:'smooth',block:'center'});}
 async function submitTarget(){if(!selectionReady(picking)||selectionLocked||picking.context.id!==mapContext?.id||picking.context.map_fingerprint!==data?.map.fingerprint)return;const geometry=picking.kind==='point'?picking.point:{kind:picking.kind,points:picking.points};await action(async()=>{await json('/api/requests',{text:picking.kind==='point'?'지도에 표시한 지점에 도착하도록 이어서 계획해 줘':'지도에 그린 구간을 탐색하도록 이어서 계획해 줘',request_key:uid(),conversation_id:conversation,map_target:{...geometry,context_id:picking.context.id,map_fingerprint:picking.context.map_fingerprint}});setPicking(null);continueConversation();});}
 const [reviewing,setReviewing]=useState(()=>sessionStorage.getItem('campus-reviewing-conversation')===sessionStorage.getItem('campus-active-conversation')&&!!sessionStorage.getItem('campus-active-conversation'));
 const [conversation,setConversation]=useState(()=>sessionStorage.getItem('campus-active-conversation')||uid());
 useEffect(()=>{setPicking(null);},[conversation,mapContext?.id,data?.map.fingerprint]);
 useEffect(()=>{sessionStorage.setItem('campus-active-conversation',conversation);},[conversation]);
 function openConversation(id,saved=null){setChatCurrent(false);setReviewing(!!saved);if(saved)sessionStorage.setItem('campus-reviewing-conversation',id);else sessionStorage.removeItem('campus-reviewing-conversation');setThread(saved);setMissionHistory(null);setPlan(null);setClarification(null);setMapContext(null);setPicking(null);setSelected('');setConversation(id);setTab('mission');window.scrollTo({top:0});}
 function newConversation(){openConversation(uid());}
 function continueConversation(){setReviewing(false);sessionStorage.removeItem('campus-reviewing-conversation');setThread(t=>t?{...t,closed_at:null}:t);}
 const toastTimer=useRef();
 function tell(s){setToast(s);clearTimeout(toastTimer.current);toastTimer.current=setTimeout(()=>setToast(''),7000);}
 useEffect(()=>{
  const changed=()=>{
   setVisible(!document.hidden);
   if(document.hidden){stateSequence.current++;setConnected(false);setChatCurrent(false);}
  };
  document.addEventListener('visibilitychange',changed);return()=>document.removeEventListener('visibilitychange',changed);
 },[]);
 async function refresh(){
  if(document.hidden)return;
  const sequence=++stateSequence.current;
  const cachedMap=previousMap.current, key=displayGeometryKey(cachedMap);
  try{
   const query='/api/state?include_history=false'+(key?'&known_display='+encodeURIComponent(key):'');
   const snapshot=await (await api(query,{signal:AbortSignal.timeout(3500),cache:'no-store'})).json();
   if(sequence===stateSequence.current){
    snapshot.map=restoreDisplayGeometry(snapshot.map,cachedMap);previousMap.current=snapshot.map;
    setData({...snapshot,received_at:Date.now()});setConnected(true);setConnectionError('');
   }
  }catch(error){
   if(sequence===stateSequence.current){previousMap.current=null;setConnected(false);setConnectionError(error.message);}
  }
 }
 useEffect(()=>{
  if(!visible)return;
  let stopped=false,timer;
  async function poll(){await refresh();if(!stopped)timer=setTimeout(poll,1000);}
  poll();return()=>{stopped=true;stateSequence.current++;clearTimeout(timer);};
 },[visible]);
 useEffect(()=>{if(data&&!data.map.places.some(p=>p.id===selected))setSelected('');},[data?.map.places,selected]);
 async function action(fn){
  if(actionInFlight.current)return;
  actionInFlight.current=true;setBusy(true);
  try{await fn();}catch(e){tell(e.message);}
  finally{
   setChatCurrent(false);setRevision(v=>v+1);
   await refresh();actionInFlight.current=false;setBusy(false);
  }
 }
 async function start(task){await action(async()=>{await json('/api/missions',{conversation_id:conversation,request_key:uid(),place_id:selected,task,question:task==='inspect'?'현재 보이는 현장 상태를 사진 근거로 설명해 줘.':''});continueConversation();tell(`${place?.name||'목적지'} 요청을 보냈어요.`);});}
 const place=data?.map.places.find(p=>p.id===selected), active=data?.active;
 const placesLocked=busy||!connected||!!active||!!data?.chat?.busy;
 const selectionLocked=placesLocked||data?.offline_gpu_busy||!chatCurrent||!!data?.edge?.busy||!!data?.rover?.external_goal;
 const editFingerprint=useRef(null);
 function editOnMap(place){
  editFingerprint.current=data.map.fingerprint;
  setPicking(null);setEdit(place);
 }
 function deleteOnMap(place){
  editFingerprint.current=data.map.fingerprint;
  setDeleting(place);
 }
 useLayoutEffect(()=>{
  setEdit(null);setDeleting(null);setSelected('');setPicking(null);
 },[data?.map.fingerprint]);
 const canMove=connected&&!data?.offline_gpu_busy&&data?.mode==='live'&&!data?.rover.external_goal&&!active&&!data?.chat?.busy&&!data?.edge?.busy&&!['starting','localizing','recovering','arming','canceling','cancel_failed'].includes(data?.startup?.phase);
 return <div className="shell"><aside className="sidebar"><div className="brand"><div className="brand-mark"><img src={roverMascot} alt="로버를 타고 길을 안내하는 백경이"/></div><div className="brand-type"><strong>PKNU</strong><span className="brand-name">백경누비</span><span className="brand-subtitle">CAMPUS ROVER</span></div></div><div className="side-caption">CAMPUS ASSISTANT</div><button className={tab==='mission'?'side-item chosen':'side-item'} onClick={()=>setTab('mission')}><Compass size={20}/>임무 관제</button><button className={tab==='history'?'side-item chosen':'side-item'} onClick={()=>setTab('history')}><History size={20}/>대화 기록</button><div className="sidebar-bottom"><div className="orbit"><Navigation size={26}/></div><strong>Explore. Observe.</strong><p>백경이와 함께 누비는<br/>부경대학교의 오늘.</p><small>PKNU · 백경누비</small></div></aside>
 <main><header className="topbar">
  <div className="hero-copy"><span className="hero-kicker"><Waves size={16}/> PUKYONG NATIONAL UNIVERSITY</span><h1>{tab==='mission'?'백경누비':'백경이와 나눈 대화'}</h1><p>{tab==='mission'?'백경이와 로버가 함께 누비는 부경대학교.':'지난 이야기를 다시 열고 이어가 보세요.'}<span>{tab==='mission'?'자율주행으로 찾아가고, 새로운 시선으로 탐사해요.':'새로운 이야기는 대화창의 새 대화 버튼으로 시작해요.'}</span></p></div>
  <div className="hero-journey" aria-hidden="true"><div className="journey-line"><span><MapPin size={17}/></span><i/><span><Navigation size={20}/></span><i/><span><Waves size={19}/></span></div><span className="journey-caption">EXPLORE OUR CAMPUS</span></div>
 </header>
 <WebUpdateNotice/>
 {!data?<div className="loading"><Waves size={42}/><h2>{connectionError?'서비스 연결을 확인해 주세요':'캠퍼스 지도를 불러오고 있어요'}</h2>{connectionError&&<p role="alert">{connectionError}</p>}</div>:<>
 <div className={'notice '+(!connected?'offline':data.mode==='preview'?'preview':'')} role="status"><Radio size={16}/><span>{serviceNotice(data,connected)}</span></div>
 {tab==='mission'&&data.startup&&<StartupPanel data={data} conversation={conversation} busy={busy} connected={connected} action={action} tell={tell}/>}
 {tab==='mission'?<><ChatPanel onMapContext={setMapContext} onChooseTarget={chooseTarget} conversation={conversation} thread={thread} reviewing={reviewing} onContinue={continueConversation} onThread={setThread} onMissions={setMissionHistory} onNew={newConversation} chatCurrent={chatCurrent} onFresh={setChatCurrent} revision={revision} visible={visible} onClarification={setClarification} onPlan={setPlan} key={data.map.fingerprint+conversation} data={data} connected={connected} busy={busy} action={action} tell={tell}/>
 <div className="workspace"><div className="left-column"><MapPanel connected={connected} selectionTools={picking&&<MapSelectionPanel selection={picking} onChange={patch=>setPicking(current=>current?{...current,...patch}:null)} onSubmit={submitTarget} onCancel={()=>setPicking(null)} disabled={selectionLocked}/>} picking={picking} onPick={patch=>setPicking(current=>current?{...current,...patch}:null)} clarification={chatCurrent?clarification:null} locked={selectionLocked} editLocked={placesLocked} onConfirm={o=>action(()=>submitLocationChoice(clarification.conversation_id,clarification.id,o))} plan={chatCurrent?plan:null} data={data} selected={selected} edit={edit} onMapPose={p=>setEdit({...edit,observation_pose:p,approximate:true,source:'operator'})}/>{!picking&&chatCurrent&&mapContext?.map_fingerprint===data.map.fingerprint&&<div className="map-target-offer"><button className="secondary" disabled={selectionLocked} onClick={chooseTarget}><MapPin size={15}/>지도에서 대상 표시</button><span>지점이나 탐색할 구간을 표시해 주세요.</span></div>}<div className="section-title"><h2>캠퍼스 목적지 <span>{data.map.places.length}</span></h2><button disabled={placesLocked} onClick={()=>editOnMap({id:'place_'+Date.now(),name:'',aliases:[],category:'landmark',observation_pose:null,note:'',source:'operator',approximate:true,tasks:['navigate','photograph','inspect']})}><Plus size={15}/> 장소 등록</button></div><div className="places">{data.map.places.map((p,i)=><article key={p.id} className={'place-card '+(selected===p.id?'active':'')}>
  <button className="place-select" aria-pressed={selected===p.id} onClick={()=>setSelected(v=>v===p.id?'':p.id)}><span className="place-number">{String(i+1).padStart(2,'0')}</span><div><strong>{p.name}</strong><small>{p.note||'캠퍼스 관찰 지점'}</small></div><ArrowUpRight size={17}/></button>
  <div className="place-actions"><button disabled={placesLocked} aria-label={p.name+' 수정'} onClick={()=>{setSelected(p.id);editOnMap(structuredClone(p));}}><Pencil size={13}/>수정</button><button disabled={placesLocked} aria-label={p.name+' 삭제'} onClick={()=>deleteOnMap(p)}><Trash2 size={13}/>삭제</button></div>
 </article>)}{!data.map.places.length&&<p className="places-empty">아직 목적지가 없습니다. 장소를 등록해 첫 목적지를 만들어 보세요.</p>}</div></div>
 <aside className="right-column"><section className="card destination"><div className="card-head"><span className="eyebrow">DESTINATION</span><MapPin size={18}/></div><h2>{place?.name||'목적지를 선택하세요'}</h2><p>{place?'저장된 장소의 위치와 방향이에요. 주행할 지점은 요청 후 지도에서 확인해 주세요.':'지도 아래의 등록 장소를 선택해 주세요.'}</p>{place&&<><div className="coordinates"><span>X <b>{place.observation_pose.x.toFixed(2)}</b></span><span>Y <b>{place.observation_pose.y.toFixed(2)}</b></span><span>방향 <b>{Math.round(place.observation_pose.yaw*180/Math.PI)}°</b></span></div><button className="primary full" disabled={!canMove||busy||!place.tasks.includes('navigate')} onClick={()=>start('navigate')}><Navigation size={17}/>이곳으로 이동<ArrowUpRight size={17}/></button><div className="two-buttons"><button disabled={!canMove||busy||!place.tasks.includes('photograph')} onClick={()=>start('photograph')}><Camera size={16}/>이동 후 촬영</button><button disabled={!canMove||busy||!data.ai_enabled||!place.tasks.includes('inspect')} onClick={()=>start('inspect')}><Eye size={16}/>현장 분석</button></div><button className="text-btn" disabled={placesLocked} onClick={()=>editOnMap(structuredClone(place))}><Settings2 size={14}/>장소 정보·관찰 방향 수정</button></>}</section>
 <CameraPanel rover={data.rover} connected={connected}/></aside></div>
 <ConversationMissions chatCurrent={chatCurrent} history={missionHistory?.conversation===conversation?missionHistory.items:null} data={data} busy={busy} connected={connected} action={action} tell={tell}/>
 </>:<ConversationHistory api={json} onOpen={openConversation}/>}
 <footer><span><Waves size={14}/> PKNU · 백경누비</span><span>{data.mode==='live'?'실차 연결 모드':'미리보기 모드'} · {data.ai_enabled?(data.ai_provider==='ollama'?'Jetson 로컬 AI':'클라우드 AI'):'AI 미설정'} · 대화·임무 관제</span></footer>
 </>}
 </main>
 {edit&&<PlaceEditor key={edit.id} edit={edit} setEdit={setEdit} existing={data?.map.places.some(p=>p.id===edit.id)} disabled={placesLocked} busy={busy} poseAvailable={!!currentVehiclePose(data,connected)}
  onPose={()=>action(async()=>{const p=await json('/api/current-pose');setEdit(current=>current?.id===edit.id?{...current,observation_pose:p,approximate:false,source:'live_tf'}:current);})}
  onSave={value=>action(async()=>{const fingerprint=editFingerprint.current;await json('/api/places?map_fingerprint='+encodeURIComponent(fingerprint),value);setSelected(value.id);setEdit(null);tell('장소를 저장했습니다.');await refresh();})}/>}
 {deleting&&<DeletePlaceDialog place={deleting} busy={busy} disabled={placesLocked} onClose={()=>setDeleting(null)} onDelete={()=>action(async()=>{await api('/api/places/'+encodeURIComponent(deleting.id)+'?map_fingerprint='+encodeURIComponent(editFingerprint.current),{method:'DELETE'});if(edit?.id===deleting.id)setEdit(null);setDeleting(null);tell('목적지 목록에서 삭제했습니다.');await refresh();})}/>}

 {toast&&<div role="status" className="toast"><AlertCircle size={18}/>{toast}<button onClick={()=>setToast('')}><X size={16}/></button></div>}
 </div>;
}

createRoot(document.getElementById('root')).render(<App/>);
