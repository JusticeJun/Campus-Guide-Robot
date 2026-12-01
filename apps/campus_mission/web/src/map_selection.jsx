import React from 'react';
import {projectMap} from './map_coordinates';
import {selectionIssue,selectionReady} from './map_state.mjs';
export {selectionReady};

export function MapSelectionPanel({selection:s,onChange,onSubmit,onCancel,disabled}){
 const issue=selectionIssue(s);
 return <div className="map-selection-panel" aria-label="관찰 대상 지정">
  <div className="selection-toolbar"><div className="map-style-switch" role="group" aria-label="탐색 범위 선택 도구">{[['point','지점'],['rectangle','영역']].filter(([kind])=>s.context?.selection_kind!=='rectangle'||kind==='rectangle').map(([kind,label])=><button key={kind} disabled={disabled} aria-pressed={s.kind===kind&&!s.pan} onClick={()=>onChange({kind,point:null,points:[],closed:false,pan:false})}>{label}</button>)}</div><button className="secondary" disabled={disabled} aria-pressed={!!s.pan} onClick={()=>onChange({pan:!s.pan})}>지도 이동</button><button className="secondary" disabled={disabled} onClick={onCancel}>표시 취소</button></div>
  <p>{s.pan?'지도를 드래그해서 이동하세요. 지도 이동 버튼을 다시 누르면 범위를 그릴 수 있어요.':s.kind==='point'?'로버가 도착할 지점을 눌러주세요. 좌표는 그대로 쓰고 바라볼 방향만 계산해요.':'모서리에서 반대쪽 모서리까지 드래그해 탐색 범위를 그려주세요. 다시 드래그하면 범위를 바꿀 수 있어요.'}</p>
  <div className="selection-actions">{s.kind==='rectangle'&&<small role="status">{issue||'선택한 영역을 나눠 살펴볼 경로를 계획해요.'}</small>}<button className="primary" disabled={disabled||!selectionReady(s)} onClick={onSubmit}>{s.kind==='point'?'이 지점으로 계획':'이 구간으로 계획'}</button></div>
 </div>;
}

export function RegionOverlay({selection,map,size}){
 if(!selection?.points?.length)return null;
 const points=selection.points.map(([x,y])=>projectMap({x,y},map));
 return <g aria-label="선택한 탐색 구간" pointerEvents="none">
  <polygon points={points.map(p=>p.join(',')).join(' ')} fill="#df9b3b" fillOpacity=".16" stroke="#ab752e" strokeWidth="1.7" strokeDasharray={selection.closed===false?'5 3':undefined} vectorEffect="non-scaling-stroke" strokeLinejoin="round"/>
  {selection.editing&&points.map(([x,y],i)=><circle key={i} cx={x} cy={y} r={size*.24} fill="white" stroke="#ab752e" strokeWidth="1.3" vectorEffect="non-scaling-stroke"/>)}
 </g>;
}
