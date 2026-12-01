"""Continuous live-model + metric-planner evaluation, isolated from vehicle/history.
Run with mission.env loaded. All routes use the native static planner; no drive/capture.
Each scenario gets a new persisted conversation; turns read its actual prior replies.
"""
import argparse,asyncio,json,os,time,urllib.request
from pathlib import Path
from campus_mission.ai import AI
from campus_mission.catalog import Catalog
from campus_mission.manager import Manager
from campus_mission.conversation import Conversation
from campus_mission.offline_lock import discovery_lock
import campus_mission.offline_lock as lock_module
from run_dialogue import NoHardware,OfflineResources

class OfflineBridge(NoHardware):
    # Exercise live readiness guards, but expose no connection or vehicle calls.
    mode='live'
    state={'connected':False,'ready':False,'map_match':False,'external_goal':False}

async def main(args):
    req=urllib.request.Request('http://127.0.0.1:8080/api/state',headers={'Authorization':'Bearer '+os.environ['CAMPUS_WEB_TOKEN']})
    with urllib.request.urlopen(req,timeout=10) as r:state=json.load(r)
    assert not state['active'] and not state['chat']['busy'] and not (state['rover'].get('fcu') or {}).get('armed')
    args.output.mkdir(parents=True,exist_ok=True)
    catalog=Catalog(args.map_dir/'rtabmap.yaml',args.map_dir/'places.yaml',render_assets=False)
    ai=AI();ai.resources=OfflineResources();m=Manager(catalog,OfflineBridge(),ai,args.output/'data');chat=Conversation(m,None,ai)
    cases=json.loads(Path(__file__).with_name('conversation_flows.json').read_text())
    if args.ids:cases=[s for s in cases if s['id'] in args.ids.split(',')]
    rows=[]
    import campus_mission.web_search as web
    real_search=web.answer_question;search_calls=[]
    async def tracked_search(*a,**kw):
        search_calls.append(True);return await real_search(*a,**kw)
    web.answer_question=tracked_search
    with discovery_lock():
        lock_module.ensure_no_discovery=lambda:None
        try:
            for scenario in cases:
                for i,turn in enumerate(scenario['turns']):
                    search_calls.clear()
                    before=chat.preview(scenario['id']);started=time.monotonic();key=f"{scenario['id']}-{i}"
                    try:
                        if turn['text']=='<revise>':
                            assert before;await chat.revise_plan(scenario['id'],before['request_key'])
                        else:
                            await chat.submit(turn['text'],key,scenario['id']);await asyncio.wait_for(chat.task,200)
                        plan=chat.preview(scenario['id']);reply=chat.history(scenario['id'])[-1]['text'];checks={}
                        expect=turn['expect']
                        if expect=='plan':
                            checks['new_plan']=bool(plan and plan['request_key']==key)
                            checks['native_route']=bool(plan and plan['route']['status']=='planned')
                            checks['approval_pending']=bool(plan and plan['approval']=='pending')
                        if expect=='preserve':checks['preserved']=bool(before and plan and before['request_key']==plan['request_key'])
                        if expect=='clear':checks['no_plan']=plan is None
                        if expect=='clarify':checks['location_question']=bool(chat.clarification(scenario['id']))
                        if expect=='revision':checks['approval_revoked']=bool(plan and plan['approval']=='revision_requested')
                        if expect=='no_plan':checks['no_new_plan']=not plan or plan['request_key']!=key
                        if turn.get('task'):checks['task']=bool(plan and plan['decision']['task']==turn['task'])
                        if turn.get('target'):checks['target']=bool(plan and plan['decision']['place_id']==turn['target'])
                        if turn.get('objective'):checks['objective']=bool(plan and plan['plan'].get('observation_task',{}).get('objective')==turn['objective'])
                        if turn.get('frontal'):
                            checks['frontal']=bool(plan and plan['plan'].get('observation_task',{}).get('frontal_view'))
                            checks['angles']=bool(plan and all(s['view_quality']['image_center_error_deg']<=5 and (s['view_quality']['surface_view_angle_deg'] or 0)<=10 for s in plan['plan']['stops']))
                        if turn.get('contains'):checks['answer_content']=all(t in reply for t in turn['contains'])
                        if turn.get('min_stops'):checks['coverage']=bool(plan and len(plan['plan']['stops'])>=turn['min_stops'])
                        if turn.get('no_search'):checks['no_search']=not search_calls
                        checks['natural_error']=not any(t in reply for t in ('요청을 완료하지 못했습니다:','하위 시설','영상 발견 후보','포즈가','API 오류','GUIDED'))
                        checks['no_hardware']=not m.history()
                        row={'scenario':scenario['id'],'turn':i,'request':turn['text'],'expect':turn,'reply':reply,'checks':checks,'passed':all(checks.values()),'phase':chat.state['phase'],'plan':plan,'clarification':chat.clarification(scenario['id'])}
                    except Exception as e:row={'scenario':scenario['id'],'turn':i,'request':turn['text'],'passed':False,'error':str(e)}
                    row['seconds']=round(time.monotonic()-started,2);rows.append(row)
                    (args.output/'results.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2))
                    print(json.dumps({k:v for k,v in row.items() if k in ('scenario','turn','request','reply','checks','passed','seconds','error')},ensure_ascii=False),flush=True)
        finally:
            await chat.close();await m.close();await ai.resources.release()
    summary={'scenarios':len(cases),'turns':len(rows),'passed':sum(r['passed'] for r in rows),'failed':[f"{r['scenario']}:{r['turn']}" for r in rows if not r['passed']], 'native_routes':True,'actual_llm':ai.llm,'actual_search':True,'vehicle_calls':0}
    (args.output/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2));print(summary,flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--map-dir',type=Path,default=Path(os.environ['CAMPUS_MAP_DIR']));p.add_argument('--output',type=Path,required=True);p.add_argument('--ids');asyncio.run(main(p.parse_args()))
