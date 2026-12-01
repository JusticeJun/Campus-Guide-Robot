// Keep browser zoom gestures inside the map's own camera. Ordinary page
// scrolling and editing shortcuts still work outside the map.
export function lockPageZoom(){
 const prevent=e=>e.preventDefault();
 const wheel=e=>{if(e.ctrlKey||e.metaKey)e.preventDefault();};
 const key=e=>{if((e.ctrlKey||e.metaKey)&&['+','=','-','_','0'].includes(e.key))e.preventDefault();};
 const touch=e=>{if(e.touches.length>1)e.preventDefault();};
 document.addEventListener('wheel',wheel,{capture:true,passive:false});
 document.addEventListener('keydown',key,{capture:true});
 document.addEventListener('touchmove',touch,{capture:true,passive:false});
 for(const name of ['gesturestart','gesturechange','gestureend'])document.addEventListener(name,prevent,{capture:true,passive:false});
 return ()=>{
  document.removeEventListener('wheel',wheel,true);
  document.removeEventListener('keydown',key,true);
  document.removeEventListener('touchmove',touch,true);
  for(const name of ['gesturestart','gesturechange','gestureend'])document.removeEventListener(name,prevent,true);
 };
}
