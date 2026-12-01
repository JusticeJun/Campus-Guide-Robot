"""Run with Playwright Chromium. The dashboard and every API response are local fixtures."""
import argparse
import asyncio
import base64
from pathlib import Path
import time
from urllib.parse import parse_qs, urlsplit

from playwright.async_api import async_playwright, expect


WEB = Path(__file__).resolve().parents[1]
PIXEL = base64.b64decode('iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVQIHWP4z8DwHwAFgAI/ScLbtAAAAABJRU5ErkJggg==')


async def check(bundle, evidence=None):
    sent, canceled, failures = [], [], []
    lost_submission_keys=[]
    requests_pending = asyncio.Event()
    allow_request = asyncio.Event()
    snapshot = dict(mode='live', ai_enabled=True, ai_provider='ollama', active=None, startup=None,
                    rover=dict(connected=False, ready=False, map_match=False, camera_age=None),
                    edge=dict(busy=False, phase='idle'), chat=dict(busy=False, phase='idle'),
                    map=dict(fingerprint='fixture', map_id='test', width=32, height=32,
                             resolution=1., origin=[0, 0, 0], places=[], display={'revision': '1'}))
    now = int(time.time())
    threads = {'archive': dict(id='archive', title='저장된 이야기', excerpt='이전 답변',
                               message_count=2, created_at=now, updated_at=now)}
    records = {'archive': [dict(id='arch1', role='assistant', created_at=now, text='이전 답변'),
                           dict(id='arch-system', role='system', created_at=now, text='이전 요청을 완료하지 못했어요.')]}
    error = dict(state=401, chat=True, history=True)
    settled, missions, previews, notices, contexts, choices = {}, {}, {}, {}, {}, {}
    map_submissions=[]
    choice_submissions=[]
    polls={'state':0,'chat':0}
    plan_controls=[]
    mission_controls = []
    report_photos = {}
    fetched_photos = []

    async def intercept(route):
        request = route.request
        url = urlsplit(request.url)
        path = url.path
        if url.netloc != 'dashboard.test':
            failures.append('unexpected network destination')
            return await route.abort()
        if path == '/':
            return await route.fulfill(content_type='text/html',
                body='<meta charset="utf-8"><link rel="stylesheet" href="/style.css"><link rel="stylesheet" href="/midnight.css"><div id="root"></div><script src="/bundle.js"></script>')
        if path == '/bundle.js':
            return await route.fulfill(content_type='text/javascript', path=bundle)
        if path in ('/style.css', '/midnight.css'):
            return await route.fulfill(path=WEB/'src'/path.lstrip('/'), content_type='text/css')
        if path.startswith('/assets/'):
            asset=WEB/'dist/assets'/Path(path).name
            if asset.is_file():
                return await route.fulfill(path=asset,content_type='image/png')
            failures.append('missing bundled asset: '+path)
            return await route.abort()
        if path.startswith('/api/map') or path.endswith('.png'):
            return await route.fulfill(content_type='image/png', body=PIXEL)
        if path == '/api/state':
            assert parse_qs(url.query).get('include_history') == ['false']
            polls['state']+=1
            if error['state']:
                return await route.fulfill(status=error['state'], json={'detail': 'fixture'})
            return await route.fulfill(json=snapshot)
        if path == '/api/chat':
            polls['chat']+=1
            if error['chat']:
                return await route.fulfill(status=503,json={'detail':'테스트 연결 오류'})
            cid = parse_qs(url.query)['conversation_id'][0]
            current=snapshot['chat']
            own=current if current.get('conversation_id')==cid else settled.get(cid, {'phase':'idle'})
            return await route.fulfill(json=dict(messages=records.get(cid, []), next_before=None,
                conversation=threads.get(cid), missions=missions.get(cid, []), preview=previews.get(cid), clarification=choices.get(cid), map_notice=notices.get(cid),
                map_context=contexts.get(cid), state={k:v for k,v in own.items() if k!='busy'},busy=own.get('busy', False)))
        if path == '/api/conversations':
            if error['history']:
                return await route.fulfill(status=503,json={'detail':'기록 연결 오류'})
            return await route.fulfill(json={'conversations':list(threads.values()),'next_offset':None})
        if path == '/api/requests' and request.method=='POST':
            body = request.post_data_json
            if body.get('choice_id'):
                cid=body['conversation_id']
                assert body['clarification_id']==choices[cid]['id']
                assert body['choice_id']==choices[cid]['options'][0]['id']
                choice_submissions.append(body)
                choices[cid]=None
                records[cid].append(dict(id=body['request_key'],role='user',created_at=now+3,text=body['text']))
                return await route.fulfill(json={'accepted':True,'request_key':body['request_key']})
            if body.get('map_target'):
                map_submissions.append(body)
                return await route.fulfill(json={'accepted':True,'request_key':body['request_key']})
            if body['text']=='응답 유실 재시도':
                lost_submission_keys.append(body['request_key'])
                if len(lost_submission_keys)==1:
                    return await route.abort()
                return await route.fulfill(json={'accepted':True,'request_key':body['request_key']})
            sent.append(body)
            text,cid=body['text'],body['conversation_id']
            records[cid]=[dict(id='u1',role='user',created_at=now,text=text)]
            threads[cid]=dict(id=cid,title=text,excerpt=text,created_at=now,updated_at=now,message_count=1)
            snapshot['chat']=dict(busy=True,conversation_id=cid,request_key=body['request_key'],
                                  operation_id='operation1',phase='interpreting', message='해석 중',draft_reply='쓰고 있어요')
            requests_pending.set()
            await allow_request.wait()
            return await route.fulfill(json={'accepted':True,'request_key':body['request_key']})
        if path.startswith('/api/plans/'):
            body=request.post_data_json
            cid=body['conversation_id']
            assert body=={'conversation_id':cid,'request_key':'p1','review_id':previews[cid]['review_id']}
            plan_controls.append(path)
            if path.endswith('confirm-destination'):
                previews[cid].update(approval='pending',review_id='route-review-2',route={'status':'planned','legs':[]})
            else:
                previews[cid]=None
                notices[cid]='지도 정보가 바뀌어 목적지를 다시 확인해 주세요.'
            return await route.fulfill(json={'accepted':True})
        if path.startswith('/api/photos/'):
            file = path.rsplit('/', 1)[-1]
            if file in report_photos:
                assert request.headers.get('authorization') == 'Bearer fixture-access'
                fetched_photos.append(file)
                return await route.fulfill(content_type='image/png', body=report_photos[file])
            return await route.fulfill(status=404,json={'detail':'저장 파일 없음'})
        if path in ('/api/pause','/api/resume') and request.method=='POST':
            assert request.post_data_json=={'mission_id':snapshot['active']['id']}
            mission_controls.append(path)
            snapshot['active']['state']='paused' if path=='/api/pause' else 'navigating'
            return await route.fulfill(json={'message':'기록됨'})
        if path == '/api/vehicle/cancel-prepare' and request.method=='POST':
            assert request.post_data_json=={'request_id':snapshot['startup']['request_id']}
            mission_controls.append(path)
            snapshot['startup']['phase']='canceled'
            return await route.fulfill(json={'message':'기록됨'})
        if path == '/api/cancel' and request.method=='POST':
            body=request.post_data_json
            canceled.append(body)
            current=snapshot['chat']
            assert body=={k:current[k] for k in ('conversation_id','operation_id','request_key')}
            state={'conversation_id':current['conversation_id'],'phase':'canceled','busy':False}
            snapshot['chat']=state
            settled[state['conversation_id']]=state
            records[state['conversation_id']].append(dict(id='sys',role='system',created_at=now+1,text='취소됐어요'))
            return await route.fulfill(json={'message':'취소를 접수했어요'})
        failures.append(path)
        await route.abort()

    async with async_playwright() as pw:
        browser=await pw.chromium.launch(args=['--disable-gpu'])
        page=await browser.new_page(viewport={'width':1000,'height':900})
        page.on('pageerror',lambda exc: failures.append(str(exc)))
        await page.route('**/*',intercept)
        await page.goto('http://dashboard.test/')
        await expect(page.get_by_role('alert')).to_have_text('전달받은 제어 링크로 접속해 주세요.')
        error['state']=0
        textbox=page.get_by_role('textbox',name='백경이에게 요청하기')
        send=page.get_by_role('button',name='대화 전송')
        await expect(page.get_by_role('alert')).to_contain_text('대화 기록을 갱신하지 못했어요')
        await expect(page.locator('.chat-welcome')).to_have_count(0)
        await textbox.fill('하이')
        await expect(send).to_be_disabled()
        error['chat']=False
        await expect(send).to_be_enabled()
        await send.click()
        await requests_pending.wait()
        # The user can type the next message before the first POST resolves.
        await textbox.fill('이어 쓸 이야기')
        await textbox.press('Enter')
        allow_request.set()
        await expect(textbox).to_have_value('이어 쓸 이야기')
        await expect(page.get_by_label('작성 중인 답변')).to_contain_text('쓰고 있어요')
        draft_avatar=page.get_by_label('작성 중인 답변').get_by_alt_text('백경이 프로필')
        await expect(draft_avatar).to_be_visible()
        await expect(draft_avatar).to_have_js_property('naturalWidth',1536)
        await expect(page.locator('.chat-row.user .message-avatar')).to_have_count(0)
        cancel=page.get_by_role('button',name='요청 취소',exact=True)
        await expect(cancel).to_be_enabled()
        await page.get_by_role('button',name='대화 기록',exact=True).click()
        await expect(page.get_by_role('alert')).to_contain_text('기록 연결 오류')
        error['history']=False
        await page.get_by_role('button',name='기록 다시 불러오기').click()
        await page.get_by_role('button',name='대화 열기: 저장된 이야기').click()
        await expect(page.get_by_text('이전 답변',exact=True)).to_be_visible()
        await expect(page.locator('.chat-row.system .chat-speaker')).to_contain_text('백경이')
        await expect(page.locator('.chat-row.system .chat-speaker')).to_contain_text('상태 안내')
        await expect(page.locator('.chat-row.system .chat-speaker')).not_to_contain_text('시스템')
        for role in ('assistant','system'):
            avatar=page.locator('.chat-row.'+role+' .message-avatar img').first
            await expect(avatar).to_be_visible()
            await expect(avatar).to_have_js_property('naturalWidth',1536)
        await expect(page.locator('.chat-row:not(.user)')).to_have_count(2)
        await expect(page.locator('.chat-row:not(.user) .message-avatar')).to_have_count(2)
        if evidence:
            evidence.mkdir(parents=True,exist_ok=True)
            await page.locator('.conversation-card').screenshot(path=evidence/'avatar_desktop.png')
            await page.set_viewport_size({'width':390,'height':844})
            avatar=page.locator('.chat-row.system .message-avatar')
            await expect(avatar).to_be_visible()
            size=await avatar.bounding_box()
            bubble=await page.locator('.chat-row.system .chat-bubble').bounding_box()
            assert size['width']>=32 and size['height']>=32
            assert bubble['x']>=size['x']+size['width']+6
            await page.locator('.conversation-card').screenshot(path=evidence/'avatar_mobile.png')
            await page.set_viewport_size({'width':1000,'height':900})
        await expect(textbox).to_have_value('')
        await expect(page.get_by_label('작성 중인 답변')).to_have_count(0)
        await expect(cancel).to_have_count(0)
        await expect(page.get_by_text('다른 대화의 요청 처리 중',exact=True)).to_be_visible()
        await page.get_by_role('button',name='대화 기록',exact=True).click()
        await page.get_by_role('button',name='대화 열기: 하이').click()
        await expect(textbox).to_have_value('이어 쓸 이야기')
        await cancel.click()
        await expect(page.locator('.chat-row.system')).to_contain_text('백경이')
        await expect(page.locator('.chat-row.system')).to_contain_text('상태 안내')
        await expect(page.locator('.chat-row.system .chat-bubble')).to_contain_text('취소됐어요')
        await expect(page.get_by_label('작성 중인 답변')).to_have_count(0)
        await expect(page.get_by_role('button',name='다시 요청하기')).to_be_visible()
        await expect(send).to_be_enabled()
        error['state']=503
        await expect(page.locator('.notice.offline')).to_be_visible()
        await expect(send).to_be_disabled()
        await expect(page.locator('.camera-card')).not_to_contain_text('LIVE')
        error['state']=0
        await expect(send).to_be_enabled()
        await page.reload()
        await expect(textbox).to_have_value('이어 쓸 이야기')
        await expect(send).to_be_enabled()
        cid=sent[0]['conversation_id']
        m=dict(id='m1',task='inspect',state='succeeded',created_at=now-100,updated_at=now-70,
               place_name='기록 장소',message='이전 임무 완료',photos=[dict(file='saved.jpg',stamp=now-72)],
               result=dict(verdict='uncertain',summary='임무 당시 관찰',evidence=[],limitations=[]))
        missions[cid]=[m]
        records[cid].append(dict(id='answer',role='assistant',created_at=now+2,mission_id=m['id'],text='다시 분석한 답변'))
        reply=page.get_by_text('다시 분석한 답변',exact=True)
        await expect(reply).to_be_visible()
        await expect(reply).not_to_contain_text(m['result']['summary'])
        await page.locator('.chat-row details summary').click()
        await expect(page.locator('.chat-row details')).to_contain_text('임무 당시 분석')
        await page.locator('.chat-row details').get_by_role('button',name='저장',exact=True).click()
        await expect(page.locator('.chat-row details').get_by_role('alert')).to_contain_text('사진을 저장하지 못했어요')
        snapshot['startup']=dict(phase='localized',checks=[dict(id='departure',label='출발 준비',ok=True)])
        snapshot['rover'].update(connected=True,telemetry_fresh=False,pose_valid=False,camera_age=0,
                                 fcu={'connected':True,'armed':True,'mode':'GUIDED'})
        panel=page.locator('.startup-panel')
        await expect(panel).to_contain_text('현재 위치 재확인')
        await expect(panel).to_contain_text('시동 상태 미확인')
        await expect(panel.locator('.startup-checks')).not_to_contain_text('출발 준비확인')
        await expect(page.locator('.camera-card')).to_contain_text('최근 카메라 영상이 없습니다')
        snapshot['startup'].update(phase='localizing',request_id='prepare-1')
        await panel.get_by_role('button',name='준비 취소',exact=True).click()
        await expect(panel.get_by_role('button',name='준비 취소',exact=True)).to_have_count(0)
        snapshot['rover'].update(connected=True,telemetry_fresh=True,ready=True,pose_valid=True,map_match=True,
                                 pose={'x':0,'y':0,'yaw':0},external_navigation={'fresh':True,'ready':True},
                                 camera_age=None,stationary=True)
        snapshot['startup']['phase']='ready'
        snapshot['active']={**m,'state':'navigating','message':'경로 탐색','photos':[],'result':None}
        await expect(page.get_by_text('이동 임무 · 현재 정지',exact=True)).to_be_visible()
        await page.get_by_role('button',name='일시정지',exact=True).click()
        await page.get_by_role('button',name='임무 재개',exact=True).click()
        await expect(page.get_by_text('이동 임무 · 현재 정지',exact=True)).to_be_visible()
        snapshot['active']=None
        cafe='파라다이스카페'
        contexts[cid]=dict(id='p1',task='inspect',question='파라다이스카페 영업 중인지 확인',map_fingerprint='fixture')
        previews[cid]=dict(approval='destination_pending',request_key='p1',review_id='pin-review-1',
                           decision={'task':'inspect'},
                           plan=dict(map_fingerprint='fixture',target_name=cafe+' 중앙 유리 출입부',
                                     stops=[{'pose':{'x':2,'y':4,'yaw':.2}}],photo_count=2),
                           route=dict(status='pending',legs=[]),start=snapshot['rover']['pose'],start_source='live')
        for index,source in enumerate(('위치 후보','지도 후보')):
            choices[cid]=dict(id=f'cafe-{index}',map_fingerprint='fixture',
                              options=[dict(id='cafe',number=1,name=cafe,position=dict(x=2,y=4))])
            button=page.get_by_role('button',name=f'{source} 1번 {cafe}',exact=True)
            await expect(button).to_be_visible()
            await button.focus()
            await button.press('Enter')
            await expect(page.locator('.chat-row.user .chat-bubble',has_text='1번 파라다이스카페 맞아요')).to_have_count(index+1)
        assert [body['choice_id'] for body in choice_submissions]==['cafe','cafe']
        for region,primary in (('목적지 확인','맞아요, 경로 계산'),('주행 계획 확인','이 경로로 주행 허가')):
            card=page.get_by_role('region',name=region,exact=True)
            actions=card.get_by_role('button')
            await expect(card.locator('.plan-confirmation-task')).to_have_text('요청 작업 · 도착 후 촬영 및 현장 확인')
            await expect(actions).to_have_text([primary,'지도에서 확인','다른 위치 직접 표시'])
            for width in (390,1000):
                await page.set_viewport_size({'width':width,'height':900})
                bounds=await actions.evaluate_all('(buttons)=>buttons.map(b=>b.getBoundingClientRect().toJSON())')
                if width==390:
                    assert all(a['bottom']<=b['top'] and abs(a['width']-b['width'])<1 for a,b in zip(bounds,bounds[1:]))
                    assert all(0<=b['left']<b['right']<=width for b in bounds)
                else:
                    assert all(abs(a['top']-b['top'])<1 and a['right']<=b['left'] for a,b in zip(bounds,bounds[1:]))
                if evidence and region=='목적지 확인':
                    await card.screenshot(path=evidence/f'cafe-review-{width}.png')
            primary_button=card.get_by_role('button',name=primary,exact=True)
            await primary_button.focus()
            await page.keyboard.press('Tab')
            await expect(card.get_by_role('button',name='지도에서 확인')).to_be_focused()
            await page.keyboard.press('Tab')
            await expect(card.get_by_role('button',name='다른 위치 직접 표시')).to_be_focused()
            await primary_button.press('Enter')
        await expect(page.get_by_text('지도 정보가 바뀌어 목적지를 다시 확인해 주세요.')).to_be_visible()
        assert plan_controls==['/api/plans/confirm-destination','/api/plans/execute']
        # Browser tabs stop polling when hidden, and immediately refresh when re-opened.
        await page.evaluate("Object.defineProperty(document,'hidden',{configurable:true,value:true});document.dispatchEvent(new Event('visibilitychange'))")
        await expect(send).to_be_disabled()
        await asyncio.sleep(.4)
        before=dict(polls)
        await asyncio.sleep(1.4)
        assert polls==before,(before,polls)
        await page.evaluate("delete document.hidden;document.dispatchEvent(new Event('visibilitychange'))")
        await expect(send).to_be_enabled()
        assert all(polls[k]>before[k] for k in polls)
        await textbox.fill('응답 유실 재시도')
        await send.click()
        await expect(page.locator('.toast')).to_contain_text('처리 여부를 확인할 수 없어요')
        await page.reload()
        await expect(textbox).to_have_value('응답 유실 재시도')
        await send.click()
        await expect(textbox).to_have_value('')
        assert len(lost_submission_keys)==2 and len(set(lost_submission_keys))==1
        assert mission_controls==['/api/vehicle/cancel-prepare','/api/pause','/api/resume']
        await textbox.fill('평가 후 대화')
        snapshot['offline_gpu_busy']=True
        await expect(page.locator('.notice')).to_contain_text('오프라인 작업이 GPU를 사용 중')
        await expect(send).to_be_disabled()
        await expect(panel.get_by_role('button',name='시동 해제')).to_be_enabled()
        await page.get_by_role('button',name='대화 기록',exact=True).click()
        await expect(page.get_by_role('button',name='대화 열기: 하이')).to_be_visible()
        await page.get_by_role('button',name='대화 열기: 하이').click()
        await expect(send).to_be_disabled()
        snapshot['offline_gpu_busy']=False
        await expect(send).to_be_enabled()
        assert len(sent)==len(canceled)==1

        # Both registered and inferred proposals offer direct correction in
        # their own card. These controls send bound geometry, not another
        # natural-language interpretation of the original observation task.
        contexts[cid]=dict(id='registered-proposal',task='inspect',question='청운관 정문 사람 확인',map_fingerprint='fixture')
        previews[cid]=dict(approval='destination_pending',request_key='registered-proposal',review_id='registered-review',
                           plan=dict(map_fingerprint='fixture',target_name='청운관 정문',stops=[dict(pose=dict(x=4,y=4,yaw=0))]),
                           route=dict(status='awaiting_destination',legs=[]),start=snapshot['rover']['pose'],start_source='live')
        card=page.get_by_role('region',name='목적지 확인')
        await expect(card.get_by_role('button',name='다른 위치 직접 표시',exact=True)).to_be_enabled()
        measure = "(button) => [button.offsetHeight, button.offsetWidth, getComputedStyle(button).backgroundColor]"
        primary_style = await card.locator('.plan-confirmation-primary').evaluate(measure)
        other_style = await card.get_by_role('button',name='다른 위치 직접 표시',exact=True).evaluate(measure)
        await card.get_by_role('button',name='다른 위치 직접 표시',exact=True).click()
        selection=page.get_by_label('관찰 대상 지정')
        await expect(selection.get_by_role('button',name='지점',exact=True)).to_have_attribute('aria-pressed','true')
        svg=page.get_by_label('test 목적지와 차량 위치 지도')
        box=await svg.bounding_box()
        await svg.click(position={'x':box['width']*.55,'y':box['height']*.55})
        await expect(selection.get_by_role('button',name='이 지점으로 계획')).to_be_enabled()
        await selection.get_by_role('button',name='이 지점으로 계획').click()
        assert map_submissions[-1]['map_target']['context_id']=='registered-proposal'
        assert map_submissions[-1]['map_target']['map_fingerprint']=='fixture'
        assert 'x' in map_submissions[-1]['map_target'] and 'points' not in map_submissions[-1]['map_target']

        previews[cid]=None
        choices[cid]=dict(id='inferred-proposal',inferred=True,display_revision='1',map_fingerprint='fixture',
                          task='photograph',request='청운관 정문 사진 한 장',
                          options=[dict(id='candidate',number=1,name='청운관 정문 접근 후보',position=dict(x=6,y=6))])
        contexts[cid]=dict(id='inferred-proposal',task='photograph',question='청운관 정문 사진 한 장',map_fingerprint='fixture')
        offered=page.get_by_label('장소 확인 후보')
        await expect(offered.get_by_role('button',name='다른 위치 직접 표시',exact=True)).to_be_enabled()
        assert await offered.get_by_role('button',name='위치 후보 1번 청운관 정문 접근 후보').evaluate(measure) == primary_style
        assert await offered.get_by_role('button',name='여기는 아니에요').evaluate(measure) == other_style
        await offered.get_by_role('button',name='다른 위치 직접 표시',exact=True).click()
        await expect(selection.get_by_role('button',name='지점',exact=True)).to_have_attribute('aria-pressed','true')
        box=await svg.bounding_box()
        await svg.click(position={'x':box['width']*.65,'y':box['height']*.6})
        await selection.get_by_role('button',name='이 지점으로 계획').click()
        assert map_submissions[-1]['map_target']['context_id']=='inferred-proposal'
        assert len(map_submissions)==2

        choices[cid]=None
        contexts[cid]=dict(id='wide-proposal',task='inspect',question='청운관 주변 전체 사람 확인',
                          map_fingerprint='fixture',selection_kind='rectangle')
        await page.get_by_role('button',name='지도에서 대상 표시',exact=True).first.click()
        await expect(selection.get_by_role('button',name='영역',exact=True)).to_have_attribute('aria-pressed','true')
        await expect(selection.get_by_role('button',name='지점',exact=True)).to_have_count(0)
        await svg.hover(position={'x':100,'y':100})
        box=await svg.bounding_box()
        await page.mouse.move(box['x']+box['width']*.4,box['y']+box['height']*.4)
        await page.mouse.down()
        await page.mouse.move(box['x']+box['width']*.6,box['y']+box['height']*.6,steps=5)
        await page.mouse.up()
        await expect(selection.get_by_role('button',name='이 구간으로 계획')).to_be_enabled()
        await selection.get_by_role('button',name='이 구간으로 계획').click()
        assert map_submissions[-1]['map_target']['kind']=='rectangle'
        assert len(map_submissions[-1]['map_target']['points'])==4
        assert map_submissions[-1]['map_target']['context_id']=='wide-proposal'
        assert len(map_submissions)==3 and len(sent)==1

        # A proposed area displays every viewing stop before destination
        # approval; direct correction starts with the same rectangle contract.
        contexts[cid]=dict(id='area-proposal',task='inspect',question='정문 주변 사람 확인',
                          map_fingerprint='fixture',selection_kind='rectangle')
        previews[cid]=dict(approval='destination_pending',request_key='area-proposal',review_id='area-review',
                           decision=dict(task='inspect'),
                           plan=dict(map_fingerprint='fixture',target_name='청운관 정문 주변 관찰 후보',
                                     source='suggested_observation_area',display_revision='1',photo_count=1,
                                     stops=[dict(pose=dict(x=x,y=6,yaw=.5)) for x in (4,8,12)]),
                           route=dict(status='awaiting_destination',legs=[]),
                           start=snapshot['rover']['pose'],start_source='live')
        await expect(card).to_contain_text('3개 지점')
        await expect(card.locator('.plan-confirmation-task')).to_have_text('요청 작업 · 구간 촬영 및 현장 확인')
        await expect(page.locator('[data-pose-kind="stop"]')).to_have_count(3)
        await expect(card).to_contain_text('제안한 촬영 지점들이 원하는 범위와 다르면')
        await card.get_by_role('button',name='다른 영역 직접 표시',exact=True).click()
        await expect(selection.get_by_role('button',name='영역',exact=True)).to_have_attribute('aria-pressed','true')
        await expect(selection.get_by_role('button',name='지점',exact=True)).to_have_count(0)
        await svg.hover(position={'x':100,'y':100})
        box=await svg.bounding_box()
        await page.mouse.move(box['x']+box['width']*.35,box['y']+box['height']*.35)
        await page.mouse.down()
        await page.mouse.move(box['x']+box['width']*.65,box['y']+box['height']*.65,steps=5)
        await page.mouse.up()
        await selection.get_by_role('button',name='이 구간으로 계획').click()
        assert map_submissions[-1]['map_target']['context_id']=='area-proposal'
        assert map_submissions[-1]['map_target']['kind']=='rectangle'
        assert len(map_submissions)==4 and len(sent)==1
        # Saved reports keep their own exact inputs even if the next reply refers to the same mission.
        files=[f'{1:032x}_{n}.jpg' for n in range(5)]
        for index,file in enumerate(files):
            encoded=await page.evaluate("""index=>{
              const c=document.createElement('canvas');c.width=c.height=1;
              const ctx=c.getContext('2d');ctx.fillStyle='rgb('+index+',64,128)';
              ctx.fillRect(0,0,1,1);return c.toDataURL().split(',')[1];
            }""",index)
            report_photos[file]=base64.b64decode(encoded)
        def view(stop, selected, summary, evidence):
            return dict(stop_index=stop, files=selected, summary=summary, evidence=[evidence],
                        limitations=[], verdict='observed')
        s=view(0,[files[1]],'영업 중으로 보여요.','좌석 쪽 사람과 켜진 실내 조명이 보여요.')
        a=view(0,[files[2]],'오른쪽 주차열에 빈 공간이 보여요.','주차 차량 사이에 한 대가 들어갈 간격이 보여요.')
        b=view(1,[files[3],files[4]],'이 구간은 확인하기 어려워요.','다른 차량이 안쪽을 가리고 있어요.')
        single={**s,'views':[s]}
        area=dict(summary='살펴본 구간에서 빈자리가 보여요.', evidence=[], limitations=['촬영한 구간만 확인했어요.'],
                  views=[a,b],verdict='observed')
        mid='documented-mission'
        missions['archive']=[{**m,'id':mid,'photos':[dict(file=f,stamp=now) for f in files],
                              'result':{**single,'input_files':s['files']}}]
        records['archive']=[
            dict(id='s',role='assistant',created_at=now,mission_id=mid,text=single['summary'],analysis_report=single),
            dict(id='a',role='assistant',created_at=now+1,mission_id=mid,
                 text=area['summary']+'\n지점 1: '+a['summary']+'\n지점 2: '+b['summary'],analysis_report=area),
            dict(id='later',role='assistant',created_at=now+2,mission_id=mid,text='다른 질문에 대한 답변이에요.')]
        await page.evaluate("sessionStorage.setItem('campus-token','fixture-access')")
        await page.reload()
        await page.get_by_role('button',name='대화 기록',exact=True).click()
        await page.get_by_role('button',name='대화 열기: 저장된 이야기').click()
        for reopen in (False,True):
            if reopen:
                await page.set_viewport_size({'width':390,'height':800})
                await page.reload()
            reports=page.get_by_label('백경이의 사진 분석')
            await expect(reports).to_have_count(2)
            await expect(page.locator('.chat-row details')).to_have_count(0)
            for report, label, expected in ((reports.nth(0),'관찰 사진',s),
                    (reports.nth(1),'관찰 지점 1',a),(reports.nth(1),'관찰 지점 2',b)):
                block=report.get_by_role('region',name=label,exact=True)
                await expect(block).to_contain_text(expected['evidence'][0])
                for index, file in enumerate(expected['files']):
                    frame=block.locator('.analysis-image').nth(index)
                    await frame.scroll_into_view_if_needed()
                    img=frame.get_by_role('img',name=f'{label}에서 판단에 사용한 사진 {index+1}',exact=True)
                    await expect(img).to_be_visible()
                    pixel=await img.evaluate("""async img=>{
                      await img.decode();
                      const c=document.createElement('canvas');c.width=c.height=1;
                      const ctx=c.getContext('2d');ctx.drawImage(img,0,0);
                      return Array.from(ctx.getImageData(0,0,1,1).data);
                    }""")
                    assert pixel==[files.index(file),64,128,255],(file,pixel)
                await expect(block.locator('.analysis-image')).to_have_count(len(expected['files']))
            await expect(reports.nth(0).get_by_text(s['summary'],exact=True)).to_have_count(1)
            await expect(reports.nth(1).get_by_text(a['summary'],exact=True)).to_have_count(1)
            await expect(reports.nth(1)).to_contain_text(area['limitations'][0])
        assert set(fetched_photos)==set(files[1:]),fetched_photos
        print('Verified per-message and per-view evidence photos, authenticated image bytes, archive reopen, mobile reload and exclusion of unused frames.')
        assert not failures,failures
        await browser.close()
        print('Mock browser passed: auth, history failure/retry, drafts/streaming, bound cancellation, reconnect, mission/plan bindings, historical status notices, registered/inferred direct point correction, required region correction, all proposed viewing stops and direct area correction; all API responses intercepted, no model or vehicle calls.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bundle',type=Path,default=WEB/'dist/app.js')
    parser.add_argument('--evidence-dir',type=Path)
    args=parser.parse_args()
    asyncio.run(check(args.bundle.resolve(),args.evidence_dir))
