
const incomingAccess=new URLSearchParams(location.hash.slice(1)).get('access');
if(incomingAccess){sessionStorage.setItem('campus-token',incomingAccess);history.replaceState(null,'',location.pathname+location.search);}
const accessKey=sessionStorage.getItem('campus-token')||'';
async function api(url, options={}){
 let r;
 try{r=await fetch(url,{...options,headers:{Authorization:'Bearer '+accessKey,'Content-Type':'application/json',...options.headers}});}catch(error){throw Error(options.method&&options.method!=='GET'?'요청의 처리 여부를 확인할 수 없어요. 현재 진행 상태를 확인해 주세요.':['TimeoutError','AbortError'].includes(error.name)?'서버 응답이 지연되고 있어요.':'서버에 연결할 수 없어요. 연결 상태를 확인해 주세요.');}
 if(r.status===401)throw Error('전달받은 제어 링크로 접속해 주세요.');
 if(!r.ok){const j=await r.json().catch(()=>({}));throw Error(typeof j.detail==='string'?j.detail:Array.isArray(j.detail)?j.detail.map(e=>e.msg?.replace(/^Value error, /,'')).filter(Boolean).join(' · ')||'입력 내용을 확인해 주세요.':'요청을 처리하지 못했습니다. 잠시 후 다시 시도해 주세요.');}
 return r;
}
async function json(url,body){
 if(!body)return (await api(url,{cache:'no-store',signal:AbortSignal.timeout(5000)})).json();
 const isSubmission=url==='/api/requests'||url==='/api/missions'||url.startsWith('/api/plans/');
 const options={method:'POST',body:JSON.stringify(body),signal:AbortSignal.timeout(isSubmission?8000:120000)};
 return (await api(url,options)).json();
}
const uid=()=>globalThis.crypto?.randomUUID?.()||Date.now().toString(36)+'-'+Math.random().toString(36).slice(2);
function submitLocationChoice(conversation,clarificationId,option){
 return json('/api/requests',{text:`${option.number}번 ${option.name} 맞아요`,
  request_key:uid(),conversation_id:conversation,clarification_id:clarificationId,choice_id:option.id});
}

export {api, json, uid, submitLocationChoice};
