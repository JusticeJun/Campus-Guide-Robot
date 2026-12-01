import {useState,useEffect,useRef} from 'react';
import {Camera,Pause,Play,Square,History,Download} from 'lucide-react';
import {departureReady} from './mission_flow.mjs';
import {api,json} from './dashboard_api.js';

function ChatText({text}){
 return text.split(/(https?:\/\/[^\s<>]+)/g).map((part,i)=>/^https?:\/\//.test(part)?<a key={i} href={part} target="_blank" rel="noopener noreferrer">{part}</a>:part);
}

const stateNames={planning:'경로 준비',navigating:'이동 중',capturing:'현장 촬영',analyzing:'AI 분석',succeeded:'임무 완료',failed:'실행 실패',analysis_failed:'분석 재확인 필요',pausing:'정지 확인 중',paused:'일시정지',canceling:'취소 중',canceled:'취소됨',interrupted:'중단됨'};
const clock=t=>Number.isFinite(t)&&t>0?new Date(t*1000).toLocaleTimeString('ko-KR',{timeZone:'Asia/Seoul',hour:'2-digit',minute:'2-digit',second:'2-digit'}):'시간 미확인';

function ProtectedImage({url,refresh=0,alt,onFrame}){
 const [frame,setFrame]=useState(null),[error,setError]=useState(false);
 useEffect(()=>{
  let stopped=false,object='',timer;
  setFrame(null);setError(false);
  async function load(){
   try{
    const r=await api(url,{signal:AbortSignal.timeout(6000)}),blob=await r.blob();
    if(stopped)return;
    const next=URL.createObjectURL(blob);
    if(object)URL.revokeObjectURL(object);
    object=next;setFrame({url,src:next,stamp:Number(r.headers.get('X-Capture-Time'))});setError(false);
   }catch{
    if(!stopped){setFrame(null);setError(true);onFrame?.(null);}
   }finally{if(refresh&&!stopped)timer=setTimeout(load,refresh);}
  }
  load();return()=>{stopped=true;clearTimeout(timer);if(object)URL.revokeObjectURL(object);};
 },[url,refresh,onFrame]);
 if(frame?.url===url&&!error)return <img src={frame.src} alt={alt} onLoad={()=>onFrame?.(frame.stamp||null)} onError={()=>{setError(true);onFrame?.(null);}}/>;
 return <div className="image-empty"><Camera size={30}/><span>{error?'이미지를 불러오지 못했어요.':'이미지를 불러오는 중이에요.'}</span></div>;
}

function CameraPanel({rover,connected}){
 const [stamp,setStamp]=useState(null);
 const available=!!(connected&&rover.connected&&rover.telemetry_fresh!==false&&Number.isFinite(rover.camera_age)&&rover.camera_age>=0&&rover.camera_age<3);
 useEffect(()=>{if(!available)setStamp(null);},[available]);
 return <section className="card camera-card"><div className="card-head"><h3><Camera size={17}/> 로버의 시선</h3>
  <span className="live-label">{available&&stamp?'최근 촬영 '+clock(stamp):'영상 대기'}</span></div>
  {available?<ProtectedImage url="/api/camera.jpg" refresh={1500} alt="로버 카메라에서 수신한 영상" onFrame={setStamp}/>:<div className="image-empty"><Camera size={30}/><span>{connected?'최근 카메라 영상이 없습니다.':'웹 연결이 끊겨 영상을 확인할 수 없습니다.'}</span></div>}
  <div className="camera-caption">저대역폭 미리보기 · 관찰 사진은 별도 저장</div>
 </section>;
}

const missionDate=t=>t?new Date(t*1000).toLocaleString('ko-KR',{timeZone:'Asia/Seoul',month:'long',day:'numeric',year:'numeric',hour:'2-digit',minute:'2-digit'}):'시간 정보 없음';
const missionTasks={navigate:'이동',photograph:'이동 · 촬영',inspect:'이동 · 관찰'};
function MissionRecord({mission,live,waiting}){
 const [expanded,setExpanded]=useState(false);
 const ended=['succeeded','failed','canceled','interrupted','analysis_failed'].includes(mission.state);
 const target=mission.observation_plan?.target_name||mission.place_name||(ended?'목적지 기록 없음':'목적지 확인 중');
 return <article className={'mission-record'+(live?' is-live':'')}>
  <div className="mission-record-heading"><div><strong>{target}</strong><span className="mission-record-task">{missionTasks[mission.task]||'임무'}</span></div><span className={'state-tag '+mission.state}>{!ended&&!live?'마지막 기록 · ':''}{waiting?'이동 임무 · 현재 정지':stateNames[mission.state]||'상태 확인 중'}</span></div>
  <div className="mission-record-time"><time dateTime={mission.created_at?new Date(mission.created_at*1000).toISOString():undefined}>{missionDate(mission.created_at)} 접수</time>{ended&&mission.updated_at&&<span>종료 {missionDate(mission.updated_at)}</span>}</div>
  {mission.question&&<p className="mission-record-request">{mission.question}</p>}
  {live&&<p className="mission-record-message">{mission.message}</p>}
  {mission.cancel_unconfirmed&&<p className="warning">정지 완료를 확인하지 못했습니다. 차량 상태를 직접 확인하세요.</p>}
  <details onToggle={e=>setExpanded(e.currentTarget.open)}><summary>{live?'진행 내역 보기':'결과 · 상세 보기'}</summary>{expanded&&<div className="mission-record-detail">
   {!live&&<p>{mission.message}</p>}
   {!!mission.events?.length&&<ol>{mission.events.map((event,i)=><li key={i}><time>{clock(event.at)}</time><span>{stateNames[event.state]||'상태 확인 중'}</span></li>)}</ol>}
   <Result mission={mission}/>
  </div>}</details>
 </article>;
}
function ConversationMissions({history,data,busy,connected,action,tell,chatCurrent}){
 const active=connected?data.active:null;
 const ownActive=chatCurrent&&history?.some(m=>m.id===active?.id)?active:null;
 const waiting=ownActive?.state==='navigating'&&connected&&data.rover.connected&&data.rover.telemetry_fresh!==false&&data.rover.stationary===true;
 return <section className="card activity conversation-missions" aria-label="이 대화의 주행·탐사 기록">
  <div className="card-head"><h3><History size={18}/>이 대화의 주행·탐사 기록{history&&<span className="mission-record-count">{history.length}</span>}</h3></div>
  {active&&<div className="mission-history-controls">
   <span>{history===null||!chatCurrent?'진행 중인 임무를 확인하고 있어요.':ownActive?'지금 진행 중인 임무':'현재 다른 대화 또는 별도 요청의 임무가 진행 중입니다.'}</span>
   {ownActive&&<div className="mission-controls">{active.state==='paused'?<button className="secondary" disabled={busy||data.offline_gpu_busy||!departureReady(data,connected)||!!data.rover.external_goal} onClick={()=>action(async()=>tell((await json('/api/resume',{mission_id:active.id})).message))}><Play size={15}/>임무 재개</button>:<button className="secondary" disabled={busy||!connected||!['planning','navigating'].includes(active.state)} onClick={()=>action(async()=>tell((await json('/api/pause',{mission_id:active.id})).message))}><Pause size={15}/>{active.state==='pausing'?'정지 확인 중':'일시정지'}</button>}
   <button className="cancel" disabled={busy||!connected||active.state==='canceling'} onClick={()=>action(async()=>tell((await json('/api/cancel',{mission_id:active.id})).message))}><Square size={15}/>임무 취소</button></div>}
  </div>}
  {!chatCurrent&&history?.length>0&&<p className="muted">마지막으로 불러온 임무 기록이에요.</p>}
  {history===null||(!chatCurrent&&!history.length)?<p className="muted">이 대화의 기록을 확인 중이에요.</p>:history.length?<div className="mission-records">{history.map(m=><MissionRecord key={m.id} mission={ownActive?.id===m.id?ownActive:m} live={ownActive?.id===m.id} waiting={ownActive?.id===m.id&&waiting}/>)}</div>:<p className="muted">이 대화에서 실행한 주행·탐사가 아직 없어요. 주행을 허가하고 임무가 시작되면 여기에 기록돼요.</p>}
 </section>;
}

function MissionAttachment({mission}){
 const [open,setOpen]=useState(false);
 return <details className="chat-bubble" onToggle={e=>setOpen(e.currentTarget.open)}>
  <summary>이 임무의 저장 사진·기록 보기 · {missionDate(mission.created_at)}</summary>
  {open&&<Result mission={mission}/>}
 </details>;
}
function AnalysisReport({report,text}){
 const views=report.views||[];
 const pointSummaries=new Set(views.map(v=>'지점 '+(v.stop_index+1)+': '+v.summary));
 const summary=text.split('\n').filter(line=>!pointSummaries.has(line.trim())).join('\n').trim();
 // Multi-point results can also carry the same per-view findings at the top level.
 function additional(field){
  const shown=new Set();
  for(const view of views){
   for(const line of view[field]||[]){
    shown.add(line);
    shown.add('지점 '+(view.stop_index+1)+' · '+line);
   }
  }
  return (report[field]||[]).filter(line=>!shown.has(line));
 }
 const overallEvidence=additional('evidence');
 const overallLimits=additional('limitations');
 return <section className="analysis-report" aria-label="백경이의 사진 분석">
  {summary&&<p><ChatText text={summary}/></p>}
  {overallEvidence.length>0&&<ul>{overallEvidence.map((e,i)=><li key={i}>{e}</li>)}</ul>}
  {views.map(view=>{
   const label=views.length>1?'관찰 지점 '+(view.stop_index+1):'관찰 사진';
   return <section key={view.stop_index} className="analysis-view" aria-label={label}>
    {views.length>1&&<strong>{label}</strong>}
    {view.summary&&view.summary!==summary&&<p>{view.summary}</p>}
    <PhotoGallery photos={(view.files||[]).map(file=>({file}))} analysisLabel={label}/>
    {!!view.evidence?.length&&<ul aria-label="판단 근거">{view.evidence.map((e,i)=><li key={i}>{e}</li>)}</ul>}
    {!!view.limitations?.length&&<p className="analysis-limit">{view.limitations.join(' · ')}</p>}
   </section>;
  })}
  {overallLimits.length>0&&<p className="analysis-limit">{overallLimits.join(' · ')}</p>}
 </section>;
}

function ReportImage({url,alt}){
 const frame=useRef(null),[near,setNear]=useState(false);
 useEffect(()=>{
  const element=frame.current;
  if(!window.IntersectionObserver){setNear(true);return;}
  const observer=new IntersectionObserver(entries=>{
   if(entries.some(e=>e.isIntersecting)){setNear(true);observer.disconnect();}
  },{root:element.closest('.chat-transcript'),rootMargin:'320px'});
  observer.observe(element);
  return()=>observer.disconnect();
 },[]);
 return <div className="analysis-image" ref={frame}>{near&&<ProtectedImage url={url} alt={alt}/>}</div>;
}

function PhotoGallery({photos,analysisLabel}){
 const [downloadError,setDownloadError]=useState('');
 async function download(photo){
  setDownloadError('');
  try{
   const r=await api('/api/photos/'+encodeURIComponent(photo.file),{signal:AbortSignal.timeout(15000)});
   const url=URL.createObjectURL(await r.blob());
   const a=document.createElement('a');a.href=url;a.download=photo.file;a.click();
   setTimeout(()=>URL.revokeObjectURL(url),5000);
  }catch(error){setDownloadError(error.message);}
 }
 return <>
  {!!photos?.length&&<div className="photos">{photos.map((p,i)=>{
   const url='/api/photos/'+encodeURIComponent(p.file);
   return <figure key={p.file}>
    {analysisLabel?<ReportImage url={url} alt={analysisLabel+'에서 판단에 사용한 사진 '+(i+1)}/>:<ProtectedImage url={url} alt="이 임무에서 저장한 관찰 사진"/>}
    <figcaption>{analysisLabel?'판단에 사용한 사진':clock(p.stamp)+' 촬영'} <button onClick={()=>download(p)}><Download size={14}/>저장</button></figcaption>
   </figure>;
  })}</div>}
  {downloadError&&<p className="warning" role="alert">사진을 저장하지 못했어요. {downloadError}</p>}
 </>;
}
function Result({mission}){
 return <>
  <PhotoGallery photos={mission.photos}/>
  {mission.result&&<div className="result"><span className="eyebrow">임무 당시 분석 · {mission.result.verdict==='observed'?'관찰 근거 있음':'판단 불확실'}</span>
   <p>{mission.result.summary}</p><ul>{(mission.result.evidence||[]).map((e,i)=><li key={i}>{e}</li>)}</ul>
   {!!mission.result.limitations?.length&&<small>관찰 한계 · {mission.result.limitations.join(' · ')}</small>}
  </div>}
 </>;
}

export {ChatText, clock, CameraPanel, ConversationMissions, MissionAttachment, AnalysisReport};
