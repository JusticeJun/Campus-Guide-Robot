"""Run local authenticated dialogue flows; never call prepare/execute endpoints.
Usage: python run_live_dialogue_flows.py CASES.json RUN_LABEL OUTPUT_DIR
CAMPUS_WEB_TOKEN must be supplied through the environment, never argv/output.
Use only with an idle server. Test conversations persist for review.
"""
import os,json,time,uuid,urllib.request,sys
from pathlib import Path
P=Path(sys.argv[3]);P.mkdir(parents=True,exist_ok=True)
base='http://127.0.0.1:'+os.environ.get('CAMPUS_WEB_PORT','8080')
headers={'Authorization':'Bearer '+os.environ['CAMPUS_WEB_TOKEN'],'Content-Type':'application/json'}
def api(path,data=None):
 req=urllib.request.Request(base+path,headers=headers,data=json.dumps(data,ensure_ascii=False).encode() if data is not None else None)
 with urllib.request.urlopen(req,timeout=30) as r:return json.load(r)
scenarios=json.loads(Path(sys.argv[1]).read_text());label=sys.argv[2] if len(sys.argv)>2 else 'flows'
result={'run':label,'actual_vehicle_driven':False,'cases':[]};stamp=time.strftime('%Y%m%d_%H%M%S')
for case in scenarios:
 thread=f'codex_flow_{stamp}_{case["id"]}';out={'id':case['id'],'conversation_id':thread,'turns':[]};result['cases'].append(out);previous={}
 for step in case['steps']:
  state=api('/api/state')
  assert not state['active'] and not state['chat']['busy'] and state['rover'].get('navigation')=='idle', 'Server occupied; stopping'
  started=time.monotonic();key=uuid.uuid4().hex
  if step.get('action')=='revise':
   api('/api/plans/revise',{'conversation_id':thread,'request_key':previous['preview']['request_key'],
                            'review_id':previous['preview']['review_id']})
  else:api('/api/requests',{'conversation_id':thread,'request_key':key,'text':step['text']})
  for _ in range(600):
   time.sleep(.5);d=api('/api/chat?conversation_id='+thread)
   if not d['busy']:break
  else:raise TimeoutError('Request unfinished; not canceled automatically')
  plan=d.get('preview') or {};body=plan.get('plan') or {};decision=plan.get('decision') or {};choice=d.get('clarification');errors=[]
  expected=step.get('expect',{})
  checks={
   'choice':bool(choice),'plan':bool(plan),'target':decision.get('place_id'),'task':decision.get('task'),
   'approval':plan.get('approval'),'route':plan.get('route',{}).get('status'),
   'departure':bool(body.get('departure')),'moving':body.get('capture_mode')=='on_route',
   'same_choice':bool(choice) and choice.get('id')==(previous.get('clarification') or {}).get('id'),
   'same_plan':bool(plan) and plan.get('request_key')==(previous.get('preview') or {}).get('request_key'),
   'new_plan':bool(plan) and plan.get('request_key')==key,
  }
  reply=next((m['text'] for m in reversed(d['messages']) if m['role']=='assistant'),'')
  for name,value in expected.items():
   if name=='reply_contains':
    if not all(s in reply for s in value):errors.append('reply missing '+repr(value))
   elif checks.get(name)!=value:errors.append(f'{name}: expected {value!r}, got {checks.get(name)!r}')
  state=api('/api/state')
  if state['active'] or state['rover'].get('goal_id') or state['rover'].get('navigation')!='idle':raise RuntimeError('Unexpected active vehicle goal')
  turn={'input':step,'elapsed_seconds':round(time.monotonic()-started,2),'checks':checks,'errors':errors,'response':d};out['turns'].append(turn)
  (P/(label+'.json')).write_text(json.dumps(result,ensure_ascii=False,indent=2))
  print(json.dumps({'case':case['id'],'turn':len(out['turns']),'seconds':turn['elapsed_seconds'],'errors':errors,'reply':reply},ensure_ascii=False),flush=True)
  previous=d
  if errors:break
result['summary']={'cases':len(result['cases']),'turns':sum(len(c['turns']) for c in result['cases']),'failed_cases':[c['id'] for c in result['cases'] if any(t['errors'] for t in c['turns'])]}
(P/(label+'.json')).write_text(json.dumps(result,ensure_ascii=False,indent=2));print(json.dumps(result['summary'],ensure_ascii=False),flush=True)
