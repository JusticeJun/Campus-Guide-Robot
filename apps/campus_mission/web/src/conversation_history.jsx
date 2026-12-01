import React,{useEffect,useState} from 'react';
import {History,ArrowUpRight} from 'lucide-react';

export function ConversationHistory({api,onOpen}){
 const [items,setItems]=useState([]),[next,setNext]=useState(null);
 const [page,setPage]=useState({offset:0}),[loading,setLoading]=useState(true),[error,setError]=useState('');
 useEffect(()=>{
  let stopped=false;
  async function load(){
   try{
    const result=await api('/api/conversations'+(page.offset?'?offset='+page.offset:''));
    if(stopped)return;
    setItems(old=>[...new Map([...(page.offset?old:[]),...result.conversations].map(item=>[item.id,item])).values()]);
    setNext(result.next_offset);
   }catch(error){if(!stopped)setError(error.message);}
   finally{if(!stopped)setLoading(false);}
  }
  load();return()=>{stopped=true;};
 },[api,page]);
 function requestPage(offset){setError('');setLoading(true);setPage({offset});}
 return <section className="conversation-history" aria-label="저장된 대화 기록">
  <div className="section-title"><h2>대화 기록</h2></div>
  {error&&<div role="alert" className="warning">{error} <button className="secondary" onClick={()=>requestPage(page.offset)}>기록 다시 불러오기</button></div>}
  {!loading&&!error&&!items.length&&<div className="card empty-history"><History size={40}/><h2>아직 대화 기록이 없어요</h2><p>임무 관제에서 백경이에게 말을 걸면 여기에 남아요.</p></div>}
  <div className="conversation-history-list">{items.map(c=><button key={c.id} className="card conversation-history-item" onClick={()=>onOpen(c.id,c)} aria-label={'대화 열기: '+c.title}>
   <div><h3>{c.title}</h3><p>{c.excerpt}</p><small>{new Date(c.updated_at*1000).toLocaleString('ko-KR',{timeZone:'Asia/Seoul'})} · 메시지 {c.message_count}개</small></div><ArrowUpRight size={20}/>
  </button>)}</div>
  {loading&&<p role="status">대화 기록을 불러오고 있어요.</p>}
  {next!==null&&!error&&<button className="secondary" disabled={loading} onClick={()=>requestPage(next)}>이전 대화 더 보기</button>}
 </section>;
}
