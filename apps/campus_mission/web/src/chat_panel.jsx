import {PlanConfirmation} from './mission_plan';
import {useState,useEffect,useLayoutEffect,useRef} from 'react';
import {Waves,MapPin,Send,Pause,Square,Plus,AlertCircle,RefreshCw} from 'lucide-react';
import readyMascot from './assets/baekgyeong-ready.png';
import {missionProgress,requestBlocked,requestCancellation} from './mission_flow.mjs';
import {currentClarification,mapPresentation} from './map_state.mjs';
import {json,uid,submitLocationChoice} from './dashboard_api.js';
import {ChatText,clock,MissionAttachment,AnalysisReport} from './mission_display.jsx';

function BaekgyeongAvatar(){
 return <span className="message-avatar"><img src={readyMascot} alt="백경이 프로필" draggable={false}/></span>;
}

function ChatPanel({conversation,thread,reviewing,onContinue,onThread,onMissions,onNew,data,connected,busy,action,tell,onPlan,onClarification,onMapContext,onChooseTarget,chatCurrent,onFresh,revision,visible}){
 const draftKey='campus-draft-'+conversation;
 const [prompt,setPrompt]=useState(()=>sessionStorage.getItem(draftKey)||'');
 const [chat,setChat]=useState({messages:[]}),[chatError,setChatError]=useState('');
 const followTail=useRef(true), transcript=useRef(), olderCursor=useRef(undefined), restoreScroll=useRef(null), alive=useRef(true);
 const attemptKey='campus-submit-'+conversation;
 function getAttempt(){
  try{return JSON.parse(sessionStorage.getItem(attemptKey));}catch{return null;}
 }
 function acknowledge(key,text){
  if(getAttempt()?.key!==key)return;
  sessionStorage.removeItem(attemptKey);
  if((sessionStorage.getItem(draftKey)||'').trim()===text)sessionStorage.removeItem(draftKey);
  if(alive.current){lifecycle.current.onContinue();setPrompt(current=>current.trim()===text?'':current);}
 }
 const [loadingOlder,setLoadingOlder]=useState(false);
 function writePrompt(value){setPrompt(value);if(value)sessionStorage.setItem(draftKey,value);else sessionStorage.removeItem(draftKey);}
 useEffect(()=>{alive.current=true;return()=>{alive.current=false;};},[]);
 const mergeMessages=(old,latest)=>[...new Map([...old,...latest].map(m=>[m.id,m])).values()].sort((a,b)=>a.created_at-b.created_at);
 useEffect(()=>{
  if(!visible)return;
  let stopped=false,timer;
  async function load(){
   let interval=1250;
   try{
    const c=await json('/api/chat?conversation_id='+encodeURIComponent(conversation));
    if(stopped)return;
    if(c.busy)interval=500;
    const attempt=getAttempt();
    if(attempt&&c.state?.request_key===attempt.key)acknowledge(attempt.key,attempt.text);
    onThread(c.conversation);onMissions({conversation,items:c.missions||[]});onMapContext(c.map_context);
    if(!c.messages.length)olderCursor.current=undefined;
    setChat(old=>({...c,messages:c.messages.length?mergeMessages(old.messages,c.messages):[],next_before:olderCursor.current===undefined?c.next_before:olderCursor.current}));
    onPlan(c.preview?{...c.preview,conversation_id:conversation}:null);
    onClarification(c.clarification?{...c.clarification,conversation_id:conversation}:null);
    setChatError('');onFresh(true);
   }catch(error){
    if(!stopped){setChatError(error.message);onFresh(false);onPlan(null);onClarification(null);onMapContext(null);}
   }finally{if(!stopped)timer=setTimeout(load,interval);}
  }
  load();return()=>{stopped=true;clearTimeout(timer);onFresh(false);};
 },[conversation,revision,visible]);
 useLayoutEffect(()=>{if(restoreScroll.current&&transcript.current){const [height,top]=restoreScroll.current;transcript.current.scrollTop=top+transcript.current.scrollHeight-height;restoreScroll.current=null;}},[chat.messages]);
 useLayoutEffect(()=>{
  const el=transcript.current;
  if(!el||!followTail.current)return;
  const last=el.lastElementChild;
  if(last?.classList.contains('has-analysis')&&last.offsetHeight>el.clientHeight){
   el.scrollTop+=last.getBoundingClientRect().top-el.getBoundingClientRect().top;
  }else el.scrollTop=el.scrollHeight;
 },[chat.messages.at(-1)?.id,chat.state?.draft_reply]);
 async function loadOlder(){setLoadingOlder(true);try{const c=await json('/api/chat?conversation_id='+encodeURIComponent(conversation)+'&before='+encodeURIComponent(chat.next_before));if(!alive.current)return;olderCursor.current=c.next_before;restoreScroll.current=[transcript.current.scrollHeight,transcript.current.scrollTop];setChat(old=>({...old,messages:mergeMessages(c.messages,old.messages),next_before:c.next_before}));}catch(e){if(alive.current)tell(e.message);}finally{if(alive.current)setLoadingOlder(false);}}
 const working=requestBlocked(data);
 const fresh=chatCurrent&&connected&&!!chat.messages&&chat.busy!==undefined;
 const locked=working||chat.busy||busy||!fresh;
 const choices=fresh?currentClarification(chat.clarification,data.map):null;
 const activityKey='campus-activity-'+conversation;
 const lastActivity=useRef(Number(sessionStorage.getItem(activityKey))||0),lifecycle=useRef();lifecycle.current={onNew,onContinue};
 useEffect(()=>{const touch=()=>{const now=Date.now();if(now-lastActivity.current>1000){lastActivity.current=now;sessionStorage.setItem(activityKey,String(now));}};for(const event of ['pointerdown','keydown','wheel'])window.addEventListener(event,touch,{passive:true});return()=>{for(const event of ['pointerdown','keydown','wheel'])window.removeEventListener(event,touch);};},[conversation]);
 const pendingSession=!!chat.clarification||!!(chat.preview&&!chat.preview.mission_id&&['destination_pending','destination_confirmed','pending','revision_requested','approved'].includes(chat.preview.approval));
 useEffect(()=>{
  if(!fresh||!thread?.closed_at||reviewing||working||busy||data.active||prompt.trim()||pendingSession)return;
  const timer=setTimeout(()=>lifecycle.current.onNew(),Math.max(0,thread.closed_at*1000+2500-Date.now()));return()=>clearTimeout(timer);
 },[thread?.closed_at,reviewing,working,busy,!!data.active,!!prompt.trim(),pendingSession,fresh]);
 useEffect(()=>{
  if(!thread||thread.closed_at||reviewing||working||busy||data.active||prompt.trim()||pendingSession||!fresh)return;
  let stopped=false,inFlight=false;
  async function check(){if(inFlight||Date.now()-Math.max(lastActivity.current,thread.updated_at*1000)<1800000)return;inFlight=true;try{const r=await json('/api/conversations/expire',{conversation_id:conversation});if(!stopped&&r.closed)lifecycle.current.onNew();}catch{}finally{inFlight=false;}}
  check();const timer=setInterval(check,10000);return()=>{stopped=true;clearInterval(timer);};
 },[conversation,thread?.updated_at,thread?.closed_at,reviewing,working,busy,!!data.active,!!prompt.trim(),pendingSession,fresh]);
 async function send(e){
  e.preventDefault();const text=prompt.trim();
  if(!text||locked||!data.ai_enabled)return;
  const previous=getAttempt();
  const key=previous?.text===text&&previous.key?previous.key:uid();
  sessionStorage.setItem(attemptKey,JSON.stringify({key,text}));
  await action(async()=>{
   await json('/api/requests',{text,request_key:key,conversation_id:conversation});
   acknowledge(key,text);
  });
 }
 const active=data.active;
 const ownRequest=chat.state?.conversation_id===conversation?chat.state:null;
 const ownBusy=fresh&&chat.busy&&!!ownRequest;
 const currentOperation=ownBusy && data.chat?.busy && data.chat.operation_id===ownRequest.operation_id;
 const cancelBody=currentOperation?requestCancellation({...ownRequest,busy:ownBusy}):null;
 const otherConversation=!!(data.chat?.busy&&data.chat.conversation_id!==conversation)||
  !!(active&&chat.missions&&!chat.missions.some(m=>m.id===active.id));
 const progress=connected?missionProgress(data.chat?.conversation_id===conversation&&fresh?{...data,chat:{...ownRequest,busy:ownBusy}}:data):null;
 const confirmationPlan=fresh?mapPresentation(data,chat.preview,connected).plan:null;
 const review=confirmationPlan?.review_id?{conversation_id:conversation,request_key:confirmationPlan.request_key,review_id:confirmationPlan.review_id}:null;
 const elapsed=progress?.elapsed_seconds;
 const previousPlan=chat.preview;
 const stoppedMission=previousPlan?.mission_id&&chat.missions?.find(m=>m.id===previousPlan.mission_id);
 const canReplan=fresh&&connected&&!working&&!choices&&previousPlan?.review_id&&
  previousPlan.plan?.map_fingerprint===data.map.fingerprint&&['canceled','failed'].includes(stoppedMission?.state)&&!stoppedMission.cancel_unconfirmed;
 const lastMissionMessage=new Map(chat.messages.filter(m=>m.mission_id).map(m=>[m.mission_id,m.id]));
 const reportedMissions=new Set(chat.messages.filter(m=>m.analysis_report).map(m=>m.mission_id));
 const lastUser=[...chat.messages].reverse().find(m=>m.role==='user');
 return <section className="card conversation-card" aria-label="백경이와 대화">
  <div className="card-head"><div className="conversation-heading"><span className="eyebrow">백경이와 대화</span><h2><Waves size={22}/><span>{thread?.title||'백경이와 대화하기'}</span></h2>{thread&&<small>{new Date(thread.created_at*1000).toLocaleString('ko-KR',{timeZone:'Asia/Seoul'})}에 시작한 대화</small>}</div><button className="secondary" onClick={onNew}><Plus size={16}/>새 대화</button></div>
  <div className="chat-transcript" ref={transcript} onScroll={e=>{const el=e.currentTarget;followTail.current=el.scrollHeight-el.scrollTop-el.clientHeight<40;}} role="log" aria-live="polite">
   {chat.next_before&&<button className="secondary" disabled={loadingOlder} onClick={loadOlder}>{loadingOlder?'불러오는 중…':'이전 메시지 더 보기'}</button>}
   {chatError&&<p className="warning" role="alert">대화 기록을 갱신하지 못했어요. {chatError} 다시 연결하고 있어요.</p>}
   {!chatError&&chat.busy===undefined&&<p role="status">대화 기록을 불러오고 있어요.</p>}
   {fresh&&!chat.messages.length&&<div className="chat-welcome"><div className="chat-avatar"><img src={readyMascot} alt="로버 옆에 서서 출발을 기다리는 백경이"/></div><strong>캠퍼스에서 어떤 곳을 탐사할까요?</strong><p>부경대학교 곳곳, 백경이가 함께 누빌게요. 가 보고 싶은 곳이나 궁금한 풍경을 알려 주세요.</p></div>}
   {chat.messages.map(m=>{
    const result=m.mission_id&&chat.missions?.find(mission=>mission.id===m.mission_id);
    const report=m.role==='assistant'&&m.analysis_report;
    // Historical records did not record which photos went into the model.
    const attach=result&&!reportedMissions.has(result.id)&&!result.result?.input_files?.length
     &&!result.result?.views?.some(v=>v.result?.input_files?.length)
     &&!!(result.photos?.length||result.result)&&lastMissionMessage.get(result.id)===m.id;
    return <div key={m.id} className={'chat-row '+m.role+(report?' has-analysis':'')}>
     {m.role!=='user'&&<BaekgyeongAvatar/>}
     <span className="chat-speaker">{m.role==='user'?'나':'백경이'}{m.role==='system'&&<small>상태 안내</small>} <small>{clock(m.created_at)}</small></span>
     <div className="chat-bubble">{report?<AnalysisReport report={report} text={m.text}/>:<ChatText text={m.text}/>}</div>
     {attach&&<MissionAttachment mission={result}/>}
     {result?.photos?.length>0 && lastMissionMessage.get(result.id)===m.id && result.task==='inspect' &&
       <button className="secondary" disabled={locked||!data.ai_enabled} onClick={()=>action(()=>json('/api/requests',{
         text:'이때 찍은 사진으로 원래 질문을 다시 판독해 줘.',request_key:uid(),conversation_id:conversation,reanalyze_mission_id:result.id
       }))}><RefreshCw size={13}/>저장 사진 다시 판독</button>}
    </div>;
   })}
   {ownBusy&&ownRequest.draft_reply&&<div className="chat-row assistant" aria-label="작성 중인 답변"><BaekgyeongAvatar/><span className="chat-speaker">백경이 <small>답변 작성 중</small></span><div className="chat-bubble"><ChatText text={ownRequest.draft_reply}/></div></div>}
  </div>
  {progress&&<div className="chat-working" role="status" aria-label="백경이 진행 상황">{progress.failed?<AlertCircle size={15}/>:progress.running?<RefreshCw className="startup-spin" size={15}/>:<Pause size={15}/>}<div><strong>{otherConversation?'다른 대화의 요청 처리 중':progress.title}</strong>{Number.isFinite(elapsed)&&<span className="progress-time" aria-hidden="true"> · {Math.floor(elapsed/60)}분 {elapsed%60}초</span>}<div>{otherConversation?'다른 대화의 요청을 처리하고 있어요. 끝나면 여기서 새로 이야기할 수 있어요.':progress.message}</div></div></div>}
  {data.edge?.memory_blocked&&!working&&<p className="warning">요청을 처리할 준비가 아직 끝나지 않았어요. 현재 상태를 확인해 주세요.</p>}
   {choices&&<section className="plan-confirmation" aria-label="장소 확인 후보">
    <h3>{choices.options.some(o=>o.position)?'지도에서 번호를 누르거나 아래에서 골라주세요.':'아래에서 장소 후보를 골라주세요.'}</h3>
    {choices.options.filter(o=>o.location_note).map(o=><p key={o.id} className="plan-confirmation-target">{o.number}. {o.name}<span> · {o.location_note}</span></p>)}
    <div className="plan-confirmation-actions choice-actions">{choices.options.map(o=><button className="plan-confirmation-primary" key={o.id} title={o.name} disabled={locked} onClick={()=>action(()=>submitLocationChoice(conversation,choices.id,o))} aria-label={'위치 후보 '+o.number+'번 '+o.name}><span>{o.number}. {o.name}</span></button>)}
     <button disabled={locked} onClick={()=>action(()=>json('/api/requests',{text:'여기는 아니야',request_key:uid(),conversation_id:conversation,clarification_id:choices.id,choice_id:'none'}))}>여기는 아니에요</button>
     {chat.map_context?.map_fingerprint===data.map.fingerprint&&<button disabled={locked} onClick={onChooseTarget}><MapPin size={16}/>{chat.map_context.selection_kind==='rectangle'?'다른 영역 직접 표시':'다른 위치 직접 표시'}</button>}
    </div>
   </section>}
  {canReplan&&<button className="secondary" disabled={locked} onClick={()=>action(()=>json('/api/plans/replan',{conversation_id:conversation,request_key:previousPlan.request_key,review_id:previousPlan.review_id}))}><RefreshCw size={13}/>현재 위치에서 경로 다시 계산</button>}
  {confirmationPlan&&!confirmationPlan.mission_id&&!choices&&['destination_pending','pending'].includes(confirmationPlan.approval)&&<PlanConfirmation plan={confirmationPlan} live={data.mode==='live'} disabled={locked||!review} selectionKind={chat.map_context?.selection_kind} onChooseTarget={chat.map_context?.map_fingerprint===data.map.fingerprint?onChooseTarget:undefined} onMap={()=>document.querySelector('.map-card')?.scrollIntoView({behavior:'smooth',block:'start'})} onConfirm={()=>action(()=>json(confirmationPlan.approval==='destination_pending'?'/api/plans/confirm-destination':'/api/plans/execute',review))}/>}
  {fresh&&chat.map_notice&&<p className="warning" role="status">{chat.map_notice}</p>}
  {fresh&&chat.preview?.plan?.map_fingerprint===data.map.fingerprint&&chat.preview.approval==='revision_requested'&&!working&&<p className="muted" role="status">이전 계획은 멈췄어요. 바꾸고 싶은 위치나 방향을 아래에 알려주세요.</p>}
  {fresh&&chat.map_context?.map_fingerprint===data.map.fingerprint&&!working&&!active&&<div className="map-target-offer"><span>말로 설명하기 어려우면 지도에 표시해 주세요.</span><button className="secondary" disabled={busy||!connected} onClick={onChooseTarget}><MapPin size={15}/>지도에서 대상 표시</button></div>}
  <form onSubmit={send} className="chat-compose"><textarea aria-label="백경이에게 요청하기" value={prompt} onChange={e=>writePrompt(e.target.value)} onKeyDown={e=>{if(e.key==='Enter'&&!e.shiftKey&&!e.nativeEvent.isComposing){e.preventDefault();send(e);}}} rows={2} maxLength={2000} placeholder="백경이와 탐사할 곳이나 궁금한 점을 입력하세요"/>
   <button className="primary" aria-label="대화 전송" disabled={locked||!data.ai_enabled||!prompt.trim()}><Send size={18}/></button></form>
  <div className="chat-bottom"><span>{!connected?'웹에 다시 연결하면 요청을 보낼 수 있어요.':data.offline_gpu_busy?'오프라인 작업이 끝나면 대화를 이어갈 수 있어요.':!data.ai_enabled?'대화 모델이 설정되면 요청을 보낼 수 있어요.':data.rover.external_goal?'다른 주행 요청이 끝나면 대화를 이어갈 수 있어요.':data.ai_provider==='ollama'?'목적지를 먼저 확인하고 경로를 보여드려요. 주행을 허가하면 준비부터 출발까지 이어서 진행해요.':'궁금한 점을 묻거나 이동·촬영·관찰을 부탁해 보세요.'}</span><div className="mission-controls">{cancelBody&&<button className="cancel" disabled={busy||!connected||ownRequest.phase==='canceling'} onClick={()=>action(async()=>tell((await json('/api/cancel',cancelBody)).message))}><Square size={13}/>{ownRequest.phase==='canceling'?'취소 확인 중':'요청 취소'}</button>}{!working&&fresh&&lastUser&&['failed','canceled','interrupted','analysis_failed'].includes(ownRequest?.phase)&&<button className="secondary" disabled={busy} onClick={()=>writePrompt(lastUser.text)}><RefreshCw size={13}/>다시 요청하기</button>}</div></div>
 </section>;
}

export {ChatPanel};
