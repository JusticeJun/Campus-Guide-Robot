"""Production intent router evaluation; no vehicle calls and no external search side effects.

Run with mission.env loaded, --map-dir MAP --output DIR. Results preserve each
case and whether routing used a model, a fast path, or web dispatch. Web answer
content is not evaluated: the search adapter only records its invocation.
"""
import argparse,asyncio,json,os,time,urllib.request
from pathlib import Path
from campus_mission.ai import AI
from campus_mission.catalog import Catalog
from campus_mission.manager import Manager
from campus_mission.offline_lock import discovery_lock
import campus_mission.offline_lock as lock_module
import campus_mission.web_search as search_module

class NoHardware:
    mode='preview';state={}
    async def call(self,*a,**k):raise AssertionError('Evaluation must never call a vehicle')
    async def close(self):pass

class OfflineResources:
    """Warm inference only while the offline interlock is held; never touches ROS."""
    inference_active=False
    thermal=None
    async def suspend_navigation(self):pass
    async def release(self):
        from campus_mission.local_ai import evict_models
        await evict_models()

async def main(args):
    request=urllib.request.Request('http://127.0.0.1:'+os.environ.get('CAMPUS_WEB_PORT','8080')+'/api/state',headers={'Authorization':'Bearer '+os.environ['CAMPUS_WEB_TOKEN']})
    with urllib.request.urlopen(request,timeout=10) as response:state=json.load(response)
    assert not state['active'] and not state['chat']['busy'] and not (state['rover'].get('fcu') or {}).get('armed'), 'Vehicle/chat active: retry when idle'
    args.output.mkdir(parents=True,exist_ok=True)
    cases=json.loads(Path(__file__).with_name('dialogue_cases.json').read_text())
    if args.ids:cases=[c for c in cases if c['id'] in args.ids.split(',')]
    ai=AI();catalog=Catalog(args.map_dir/'rtabmap.yaml',args.map_dir/'places.yaml',render_assets=False)
    ai.resources=OfflineResources()
    manager=Manager(catalog,NoHardware(),ai,args.output/'data')
    calls=[];model_calls=[];original=ai.request
    async def request_model(payload):
        model_calls.append(payload['model']);return await original(payload)
    ai.request=request_model
    async def record_search(*a,**k):calls.append(True);return 'SEARCH_DISPATCH_ONLY'
    search_module.answer_question=record_search
    saved=args.output/'results.json'
    results=json.loads(saved.read_text()) if saved.exists() else []
    done={row['id'] for row in results};cases=[c for c in cases if c['id'] not in done]
    with discovery_lock():
        # Only this isolated process owns the interlock. No production hook is changed.
        lock_module.ensure_no_discovery=lambda:None
        for case in cases:
            calls.clear();model_calls.clear();started=time.monotonic()
            try:
                places=manager.intent_places(case['text'],case['history'])
                decision=await asyncio.wait_for(ai.interpret(case['text'],places,case['history']),90)
                actual='search' if calls else decision['task'];expected=case['expected_target'];target=decision.get('place_id')
                allowed={expected}
                if expected:
                    f=next((f for f in catalog.semantic.features() if f.id==expected),None)
                    if f and f.kind=='entrance':allowed.add(f.parent_id)
                passed=actual in case['expected_tasks'] and (not expected or target in allowed)
                row={**case,'actual_task':actual,'decision':decision,'passed':passed,'model_called':bool(model_calls),'web_dispatch':bool(calls)}
            except Exception as error:row={**case,'passed':False,'error':str(error),'model_called':bool(model_calls)}
            row['seconds']=round(time.monotonic()-started,3);results.append(row)
            (args.output/'results.json').write_text(json.dumps(results,ensure_ascii=False,indent=2))
            if not row['passed']:print(json.dumps({'id':row['id'],'text':row['text'],'expected':row['expected_tasks'],'actual':row.get('actual_task'),'decision':row.get('decision'),'error':row.get('error')},ensure_ascii=False),flush=True)
            if len(results)%10==0:print(json.dumps({'completed':len(results),'passed':sum(r['passed'] for r in results)},ensure_ascii=False),flush=True)
    summary={'cases':len(results),'passed':sum(r['passed'] for r in results),'failed':[r['id'] for r in results if not r['passed']],'model_calls':sum(r['model_called'] for r in results),'model':ai.llm,'no_vehicle_calls':True,'web_answer_content_evaluated':False}
    (args.output/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2));print(json.dumps(summary),flush=True)
    await manager.close()

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--map-dir',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--ids',default='');asyncio.run(main(p.parse_args()))
