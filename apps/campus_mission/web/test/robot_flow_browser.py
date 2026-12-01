"""Serve the production dashboard against the real API and a simulated vehicle.

The two dialogue turns replay previously recorded local-model decisions. The
browser drives every submission/approval. ROS, systemd and inference are absent.
"""
import argparse
import asyncio
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import re
import socket
import sys
import tempfile
from unittest.mock import patch
from urllib.parse import urlsplit

import uvicorn
from playwright.async_api import async_playwright, expect

APP = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(APP))
sys.path.insert(0, str(APP/'tests'))
from campus_mission.app import create_app
from campus_mission.runtime import Runtime
from test_mission import FakeBridge, catalog, config

# Copies of the decisions at 03_capabilities_learn_then_cancel/1 and
# 03_capabilities_photo_then_ask/1 in llm_dialogue_full240_r1_20261118.
TURNS = [
    ('03_capabilities_learn_then_cancel','그럼 누리관으로 가봐',
     dict(task='navigate',place_id='nuri',category='',nearest=False,question='누리관으로 이동',
          reply='누리관으로 가는 길을 확인해 드릴게요. 그런데 지금 보여주는 지점이 누리관이에요? 네, 지금 보여주는 누리관 지점이 맞나요?')),
    ('03_capabilities_photo_then_ask','그러면 누리관에서 한 장 찍어줘',
     dict(task='photograph',place_id='nuri',category='',nearest=False,question='누리관에서 한 장 찍기',
          reply='누리관 외부를 조망하는 위치에서 한 장 찍어드릴게요. 네, 현재 표시된 누리관 위치가 맞아요?')),
]


class RecordedAI:
    model_dialogue=True
    enabled=True
    provider='fixture'
    llm='recorded-decisions'

    def __init__(self):
        self.turns=[]

    async def interpret(self, prompt, places, history):
        _, text, decision = TURNS[len(self.turns) % len(TURNS)]
        assert prompt==text and any(p.id==decision['place_id'] for p in places)
        state=next(json.loads(m['content'].split(': ',1)[1]) for m in history if m['content'].startswith('dialogue_state '))
        if decision['task']=='photograph':
            assert state['pending_plan']['task']=='navigate' and state['pending_plan']['place_id']=='nuri'
        self.turns.append(prompt)
        return copy.deepcopy(decision)

    async def analyze(self,*args,**kwargs):
        raise AssertionError('Photo-only requests cannot invoke image analysis')


class Vehicle(FakeBridge):
    def __init__(self):
        super().__init__()
        self.state.update(stationary=True,pose_valid=True,external_navigation={'fresh':True,'ready':True},
                          fcu={'connected':True,'mode':'MANUAL','armed':False})
        self.goal=None

    async def call(self,op,**params):
        if op in ('runtime','prepare_vehicle','navigate','stop_motion'):
            self.calls.append((op,copy.deepcopy(params)))
            if op=='runtime': return {'nodes':['/bt_navigator']}
            if op=='prepare_vehicle':
                self.state['fcu'].update(mode='GUIDED',armed=True)
                return {'armed':True}
            if op=='navigate':
                self.goal=copy.deepcopy(params)
                self.state.update(goal_id=params['goal_id'],navigation='executing',stationary=False)
                return {'goal_id':params['goal_id']}
            self.state['stationary']=True
            return {'accepted':True}
        if op not in ('status','plan','cancel','capture','pose'):
            raise AssertionError('Unexpected simulated-vehicle request: '+op)
        return await super().call(op,**params)

    def arrive(self):
        self.state.update(pose=copy.deepcopy(self.goal['pose']),navigation='succeeded',stationary=True)


class SimulatedNavigation:
    async def status(self):return 'active'


async def wait_state(predicate):
    async def poll():
        while not predicate(): await asyncio.sleep(.05)
    await asyncio.wait_for(poll(),12)


async def scenario(browser,root,canceled,ai=None,decisions=None):
    root.mkdir()
    settings=config.__wrapped__(root)
    settings['service_controls']=True
    catalog(settings)
    vehicle=Vehicle()
    if ai is None:
        ai=RecordedAI()
    sock=socket.socket();sock.bind(('127.0.0.1',0));sock.listen()
    host,port=sock.getsockname();origin=f'http://{host}:{port}'
    app=create_app(settings,bridge=vehicle,ai=ai)
    server=uvicorn.Server(uvicorn.Config(app,log_level='warning',access_log=False))
    context=await browser.new_context(viewport={'width':1280,'height':900},service_workers='block')
    page=await context.new_page();page.set_default_timeout(12000)
    page_errors=[];page.on('pageerror',lambda e:page_errors.append(str(e)))
    posts=[]
    async def only_local(route):
        req=route.request;url=urlsplit(req.url)
        if url.netloc != f'{host}:{port}': return await route.abort()
        if req.method=='POST': posts.append((url.path,req.post_data_json))
        await route.continue_()
    await context.route('**/*',only_local)
    task=asyncio.create_task(server.serve(sockets=[sock]))
    try:
        await wait_state(lambda:server.started)
        await page.goto(origin+'/#access='+settings['token'])
        box=page.get_by_role('textbox',name='백경이에게 요청하기')
        submit=page.get_by_role('button',name='대화 전송')
        card=page.locator('.plan-confirmation')
        for index,(_,prompt,decision) in enumerate(TURNS):
            await box.fill(prompt);await submit.click()
            await expect(page.locator('.chat-row.user .chat-bubble',has_text=prompt)).to_have_count(1)
            if decisions is not None:
                key=next(body['request_key'] for path,body in reversed(posts) if path=='/api/requests')
                async def completed():
                    while app.state.conversation.busy or app.state.conversation.state.get('request_key')!=key:
                        await asyncio.sleep(.1)
                await asyncio.wait_for(completed(),90)
                assert app.state.conversation.state['phase']=='completed',app.state.conversation.state['phase']
                await expect(card.locator('.plan-confirmation-task')).to_contain_text(
                    '이동만' if index==0 else '도착 후 촬영 1장')
                decision=decisions[-1]['decision']
            await expect(page.locator('.chat-row.assistant .chat-bubble',has_text=decision['reply'])).to_have_count(1)
            await expect(card.locator('.plan-confirmation-target')).to_contain_text('누리관')
            await expect(card.locator('.plan-confirmation-task')).to_contain_text('이동만' if index==0 else '도착 후 촬영 1장')
            assert not any(op in ('navigate','capture','prepare_vehicle') for op,_ in vehicle.calls)
        cid=next(body['conversation_id'] for path,body in posts if path=='/api/requests')
        await card.get_by_role('button',name='맞아요, 경로 계산').click()
        approval=card.get_by_role('button',name='이 경로로 주행 허가')
        await expect(approval).to_be_enabled()
        await expect(card.locator('.plan-confirmation-task')).to_contain_text('도착 후 촬영 1장')
        await expect(page.locator('[aria-label="계획 경로"] polyline').first).to_be_visible()
        plan=app.state.conversation.preview(cid)
        assert plan['approval']=='pending' and plan['decision']['task']=='photograph' and plan['plan']['photo_count']==1
        pose=plan['plan']['stops'][0]['pose'];assert len(plan['plan']['stops'])==1
        marker=page.locator('[data-pose-kind="stop"][data-stop-index="1"]')
        await expect(marker).to_be_visible()
        x,y=map(float,re.fullmatch(r'translate\(([-.\d]+) ([-.\d]+)\)',await marker.get_attribute('transform')).groups())
        # The temporary map is unrotated, resolution=.1 and origin=(-5,-5).
        assert math.isclose(x,(pose['x']+5)/.1) and math.isclose(y,100-(pose['y']+5)/.1)
        heading=await marker.locator('[data-pose-heading]').get_attribute('transform')
        assert math.isclose(float(heading[7:-1]),-math.degrees(pose['yaw']),abs_tol=1.e-5)
        assert not any(op in ('navigate','capture','prepare_vehicle') for op,_ in vehicle.calls)
        await approval.click()
        await wait_state(lambda:vehicle.goal is not None)
        assert vehicle.goal['pose']==pose and vehicle.goal['observation']
        assert any(op=='prepare_vehicle' for op,_ in vehicle.calls)
        assert next(i for i,(op,_) in enumerate(vehicle.calls) if op=='prepare_vehicle')<next(i for i,(op,_) in enumerate(vehicle.calls) if op=='navigate')
        assert not any(op=='capture' for op,_ in vehicle.calls)
        await expect(page.get_by_role('button',name='임무 취소',exact=True)).to_be_enabled()
        if canceled:
            await page.get_by_role('button',name='임무 취소',exact=True).click()
        else:
            vehicle.arrive()
        await wait_state(lambda:app.state.manager.active is None and not app.state.conversation.busy)
        mission=app.state.conversation.missions(cid)[0]
        assert mission['state']==('canceled' if canceled else 'succeeded')
        assert mission['task']=='photograph' and len(mission['photos'])==(0 if canceled else 1)
        assert not mission.get('result') and all(event['state']!='analyzing' for event in mission['events'])
        await expect(page.locator('.chat-row.system .chat-bubble').filter(has_text=mission['message']).first).to_be_visible()
        await expect(page.get_by_role('button',name='임무 취소',exact=True)).to_have_count(0)
        await expect(approval).to_have_count(0)
        if canceled:
            assert any(op=='cancel' and args['goal_id']==vehicle.goal['goal_id'] for op,args in vehicle.calls)
            vehicle.arrive()  # A late action completion cannot resurrect capture/another goal.
            await asyncio.sleep(1)
            await expect(page.locator('.chat-row details')).to_have_count(0)
        else:
            attach=page.locator('.chat-row.system details')
            await expect(attach).to_have_count(1)
            await attach.locator('summary').click()
            img=attach.get_by_alt_text(re.compile('저장한 관찰 사진'));await expect(img).to_be_visible()
            await page.wait_for_function('document.querySelector(".chat-row details img")?.naturalWidth > 0')
        ops=[op for op,_ in vehicle.calls]
        assert ops.count('navigate')==1 and ops.count('capture')==(0 if canceled else 1)
        assert not page_errors
        return {'outcome':mission['state'],'request_tasks':['navigate',mission['task']],
                'reviewed_goal':pose,'sent_goal':vehicle.goal['pose'],'photo_files':len(mission['photos']),
                'bridge_actions':[op for op in ops if op not in ('status','runtime')],
                'web_posts':[path for path,_ in posts],'hardware_calls':0,
                'model_calls':sum(len(t['allocations']) for t in decisions[-2:]) if decisions is not None else 0}
    finally:
        await context.close()
        server.should_exit=True
        await asyncio.wait_for(task,12)
        sock.close()


async def main(replay):
    if replay:
        records={(r['flow_id'],r['turn_index']):r for r in map(json.loads,replay.read_text().splitlines())}
        for flow,text,decision in TURNS:
            row=records[(flow,1)]
            assert row['input']==text and row['decision']==decision
    with tempfile.TemporaryDirectory() as tmp:
        root=Path(tmp)
        with patch('campus_mission.offline_lock.lock_path',lambda:root/'fixture-gpu.lock'), \
             patch('campus_mission.app.Runtime',lambda b,m:Runtime(b,m,SimulatedNavigation(),wait_seconds=8)), \
             patch.dict(os.environ,{'CAMPUS_FIELD_WEB_ROOT':'','CAMPUS_EVALUATION_LOG':'false'}):
            async with async_playwright() as pw:
                browser=await pw.chromium.launch(args=['--disable-gpu'])
                try:
                    normal=await scenario(browser,root/'normal',False)
                    cancel=await scenario(browser,root/'cancel',True)
                finally:await browser.close()
    return {'bundle_sha256':hashlib.sha256((APP/'web/dist/app.js').read_bytes()).hexdigest(),
            'decision_source':'recorded GPU decisions; combined into a browser regression',
            'source_log_verified':bool(replay),'normal':normal,'cancel':cancel}


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--replay',type=Path,help='Optionally verify the two copied decisions against the source JSONL.')
    parser.add_argument('--output',type=Path)
    args=parser.parse_args(); result=json.dumps(asyncio.run(main(args.replay)),ensure_ascii=False,indent=2)
    if args.output:args.output.write_text(result+'\n')
    print(result)
