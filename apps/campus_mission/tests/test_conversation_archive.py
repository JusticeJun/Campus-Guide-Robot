import asyncio
from fastapi.testclient import TestClient
from campus_mission.app import create_app
from campus_mission.manager import Manager
from campus_mission.conversation import Conversation
from test_mission import config,catalog,FakeBridge,FakeAI


def test_archive_existing_messages_pagination_and_restart(config):
    async def run():
        m=Manager(catalog(config),FakeBridge(),FakeAI(),config['data_dir']);c=Conversation(m,None,m.ai)
        ids=[c.message('older','user' if i%2==0 else 'assistant',f'이전 메시지 {i}') for i in range(165)]
        c.message('newer','user','새로운 질문이에요');c.message('newer','assistant','답변이에요')
        c.message('orphan','assistant','사용자가 시작하지 않은 알림')
        listing=c.threads(limit=1);assert listing['conversations'][0]['id']=='newer' and listing['next_offset']==1
        old=c.threads(offset=1,limit=1);assert old['conversations'][0]['title']=='이전 메시지 0' and old['conversations'][0]['message_count']==165 and old['next_offset'] is None
        assert c.history('empty')==[] and c.preview('empty') is None
        p=c.message_page('older');p2=c.message_page('older',p['next_before']);p3=c.message_page('older',p2['next_before'])
        assert [r['id'] for r in p3['messages']+p2['messages']+p['messages']]==ids
        assert p3['next_before'] is None
        import pytest
        with pytest.raises(ValueError):c.message_page('newer',ids[0])
        assert not m.history()
        await c.close();await m.close()
        m=Manager(catalog(config),FakeBridge(),FakeAI(),config['data_dir']);c=Conversation(m,None,m.ai)
        assert len(c.threads()['conversations'])==2 and c.history('newer')[0]['text']=='새로운 질문이에요'
        await c.close();await m.close()
    asyncio.run(run())


def test_archive_http_auth_and_parameter_validation(config):
    catalog(config);app=create_app(config,bridge=FakeBridge(),ai=FakeAI())
    headers={'Authorization':'Bearer test-secret'}
    with TestClient(app) as client:
        assert client.get('/api/conversations').status_code==401
        assert client.get('/api/conversations?limit=101',headers=headers).status_code==422
        assert client.get('/api/conversations?offset=-1',headers=headers).status_code==422
        assert client.get('/api/conversations',headers=headers).json()=={'conversations':[],'next_offset':None}
        c=app.state.conversation;client.portal.call(c.message,'old-thread','user','기존 대화를 열어 주세요');client.portal.call(c.message,'other-thread','user','별도 대화')
        rows=client.get('/api/conversations',headers=headers).json()['conversations']
        assert [r['id'] for r in rows]==['other-thread','old-thread']
        r=client.get('/api/chat?conversation_id=old-thread',headers=headers).json()
        assert r['messages'][0]['text']=='기존 대화를 열어 주세요' and r['next_before'] is None
        assert r['missions']==[]
        assert r['conversation']['id']=='old-thread' and r['conversation']['title']=='기존 대화를 열어 주세요'
        assert client.get('/api/chat?conversation_id=new-draft',headers=headers).json()['conversation'] is None
        assert client.get('/api/chat?conversation_id=other-thread&before='+r['messages'][0]['id'],headers=headers).status_code==400
        assert not client.get('/api/state',headers=headers).json()['history']


def test_session_finish_timeout_and_resume(config,monkeypatch):
    import time
    from campus_mission.dialogue_grounding import ends_conversation
    assert ends_conversation('고마워, 오늘은 여기까지!')
    assert not any(ends_conversation(t) for t in ('고마워','안녕','대화 끝나면 카페 가줘','오늘은 여기까지 가서 사진 찍어줘'))
    async def run():
        class Chat(FakeAI):
            async def interpret(self,*a,**k):return dict(task='chat',place_id='',category='',nearest=False,question='',reply='이어서 이야기해요.')
        m=Manager(catalog(config),FakeBridge(),Chat(),config['data_dir']);c=Conversation(m,None,m.ai)
        await c.submit('고마워, 오늘은 여기까지!','session-close-1','session');await c.task
        assert c.thread('session')['close_reason']=='farewell' and len(c.history('session'))==2
        await c.submit('다시 이야기하자','session-resume-1','session');await c.task
        assert c.thread('session')['closed_at'] is None and len(c.history('session'))==4
        assert not c.expire_session('session')['closed']
        c.db.execute('UPDATE chat_messages SET created=? WHERE conversation=?',(time.time()-1801,'session'));c.db.commit()
        c.save_plan('session',{'approval':'pending'})
        assert not c.expire_session('session')['closed']
        await c.submit('오늘은 여기까지','session-wait-plan','session');await c.task
        assert c.thread('session')['closed_at'] is None
        c.db.execute('DELETE FROM plan_previews');c.db.execute('UPDATE chat_messages SET created=?',(time.time()-1801,));c.db.commit()
        m.active={'id':'busy'};assert not c.expire_session('session')['closed'];m.active=None
        assert c.expire_session('session')['closed'] and c.thread('session')['close_reason']=='idle'
        assert len(c.threads()['conversations'])==1 and not m.history()
        await c.close();await m.close()
    asyncio.run(run())


def test_missions_are_scoped_persistent_and_not_limited_by_message_page(config):
    async def run():
        m=Manager(catalog(config),FakeBridge(),FakeAI(),config['data_dir']);c=Conversation(m,None,m.ai)
        old={'id':'old-run','request_key':'old-key','state':'failed','created_at':1,'place_name':'누리관','task':'navigate'}
        m.persist(old)
        c.message('first','assistant','출발할게요.',old['id'])
        c.message('first','assistant','이동에 실패했어요.',old['id'])
        for i in range(90):c.message('first','user',f'추가 질문 {i}')
        # This run is absent from both the latest chat page and global history.
        for i in range(45):
            unrelated={'id':f'other-{i}','request_key':f'other-key-{i}','state':'succeeded','created_at':i+2}
            m.persist(unrelated)
            c.message('second','assistant','도착했어요.',unrelated['id'])
        latest={'id':'new-run','request_key':'new-key','state':'succeeded','created_at':100,'place_name':'도서관','task':'photograph'}
        m.persist(latest);c.message('first','assistant','촬영했어요.',latest['id'])
        m.persist({'id':'unlinked','request_key':'unlinked-key','state':'succeeded'})
        c.message('first','assistant','삭제된 기록','missing-mission')
        assert not any(r['id']==old['id'] for r in m.history())
        assert not any(r['mission_id']==old['id'] for r in c.history('first'))
        assert [r['id'] for r in c.missions('first')]==['new-run','old-run']
        assert len(c.missions('second'))==45 and c.missions('empty')==[]
        old['message']='실패 원인 확인';m.persist(old)
        assert c.missions('first')[1]['message']=='실패 원인 확인'
        await c.close();await m.close()
        m=Manager(catalog(config),FakeBridge(),FakeAI(),config['data_dir']);c=Conversation(m,None,m.ai)
        assert [r['id'] for r in c.missions('first')]==['new-run','old-run']
        await c.close();await m.close()
    asyncio.run(run())


def test_chat_api_only_returns_missions_linked_to_requested_conversation(config):
    catalog(config);app=create_app(config,bridge=FakeBridge(),ai=FakeAI())
    headers={'Authorization':'Bearer test-secret'}
    with TestClient(app) as client:
        async def seed():
            c=app.state.conversation
            for thread in ('first','second'):
                c.manager.persist({'id':thread+'-run','request_key':thread+'-key','state':'succeeded'})
                c.message(thread,'user','이동해 줘')
                c.message(thread,'assistant','출발할게요.',thread+'-run')
                c.message(thread,'assistant','도착했어요.',thread+'-run')
        client.portal.call(seed)
        for thread in ('first','second'):
            result=client.get('/api/chat',params={'conversation_id':thread},headers=headers).json()
            assert [m['id'] for m in result['missions']]==[thread+'-run']
        assert client.get('/api/chat?conversation_id=new-draft',headers=headers).json()['missions']==[]


def test_chat_cancellation_is_bound_to_visible_operation_and_hides_foreign_draft(config):
    class WaitingAI(FakeAI):
        model_dialogue = True
        async def interpret(self, *args, **kwargs):
            self.partial_reply('이 대화에만 보이는 초안')
            await asyncio.Event().wait()

    catalog(config)
    app = create_app(config, bridge=FakeBridge(), ai=WaitingAI())
    with TestClient(app) as client:
        client.headers['Authorization'] = 'Bearer test-secret'
        def submit(key):
            assert client.post('/api/requests', json={
                'conversation_id':'first-thread', 'request_key':key, 'text':'대화해 줘'}).is_success
            state = client.get('/api/chat?conversation_id=first-thread').json()['state']
            assert state['request_key'] == key and state['draft_reply']
            return {k:state[k] for k in ('conversation_id','request_key','operation_id')}
        previous = submit('first-request')
        assert client.post('/api/cancel', json=previous).is_success
        client.portal.call(lambda: app.state.conversation.task)
        current = submit('second-request')
        assert current['operation_id'] != previous['operation_id']
        other = client.get('/api/chat?conversation_id=second-thread')
        assert other.headers['cache-control'] == 'no-store'
        assert not other.json()['busy'] and other.json()['state']['phase'] == 'idle'
        assert 'draft_reply' not in other.json()['state']
        assert 'draft_reply' not in client.get('/api/state').json()['chat']
        for stale in (previous, {**current, 'operation_id':previous['operation_id']},
                      {**current, 'conversation_id':'second-thread'}, {**current, 'plan_operation':'route'}):
            assert client.post('/api/cancel', json=stale).status_code == 409
        assert client.post('/api/cancel', json={}).status_code == 422
        assert client.get('/api/state').json()['chat']['busy']
        assert client.post('/api/cancel', json=current).is_success
        client.portal.call(lambda: app.state.conversation.task)
        assert app.state.conversation.state['phase'] == 'canceled'
        assert client.post('/api/requests', json={'conversation_id':'another', 'request_key':'third-request',
                                                 'text':'다른 사용자 대화'}).is_success
        archived = client.get('/api/chat?conversation_id=first-thread').json()
        assert archived['state']['phase'] == 'canceled' and not archived['busy']
        assert archived['state']['request_key'] == 'second-request' and 'draft_reply' not in archived['state']


def test_stale_mission_and_place_controls_have_no_effect(config):
    initial = catalog(config)
    bridge = FakeBridge()
    app = create_app(config, bridge=bridge, ai=FakeAI())
    with TestClient(app) as client:
        client.headers['Authorization'] = 'Bearer test-secret'
        for op in ('cancel','pause','resume'):
            assert client.post('/api/'+op, json={'mission_id':'completed-mission'}).status_code == 409
            assert client.post('/api/'+op, json={}).status_code == 422
        assert not bridge.calls
        original = initial.places['nuri'].model_dump()
        assert client.post('/api/places?map_fingerprint=outdated', json={**original,'name':'다른 장소'}).status_code == 409
        assert client.delete('/api/places/nuri?map_fingerprint=outdated').status_code == 409
        assert client.get('/api/state').json()['map']['places'][0] == original


def test_exclusive_offline_gpu_lock_is_reported_and_denies_only_new_work(config):
    from campus_mission.offline_lock import discovery_lock
    catalog(config); app=create_app(config,bridge=FakeBridge(),ai=FakeAI())
    with TestClient(app) as client:
        client.headers['Authorization']='Bearer test-secret'
        with discovery_lock():
            assert client.get('/api/state').json()['offline_gpu_busy']
            r=client.post('/api/requests',json={'request_key':'offline-block','text':'사진 볼까요?'})
            assert r.status_code==400 and '오프라인 작업' in r.json()['detail']
            assert not client.get('/api/chat').json()['messages']
            # The safety control still reaches the mission identity check.
            assert client.post('/api/cancel',json={'mission_id':'old'}).status_code==409
        assert not client.get('/api/state').json()['offline_gpu_busy']


def test_restart_restores_unstarted_approval_but_recovers_already_created_mission(config):
    async def run():
        m=Manager(catalog(config), FakeBridge(), FakeAI(), config['data_dir'])
        c=Conversation(m,None,m.ai)
        for thread in ('before','after'):
            c.save_plan(thread,{'request_key':thread, 'approval':'approved'})
        m.persist({'id':'created-mission','request_key':'after-execute','state':'planning'})
        await m.close()
        m=Manager(catalog(config), FakeBridge(), FakeAI(), config['data_dir'])
        c=Conversation(m,None,m.ai)
        assert c.preview('before')['approval']=='pending'
        assert c.preview('after')['mission_id']=='created-mission'
        assert c.missions('after')[0]['state']=='interrupted'
        assert c.history('after')[-1]['role']=='system'
        assert len(c.history('after'))==1 and not m.bridge.calls
        await m.close()
    asyncio.run(run())


def test_prepare_cancellation_is_bound_and_reported_checks_use_fresh_telemetry(config):
    import time
    from campus_mission.runtime import Runtime
    catalog(config)
    bridge=FakeBridge()
    bridge.state.update(status_monotonic=time.monotonic()-10,stationary=True,camera_age=.1,
                        fcu={'connected':True,'mode':'GUIDED','armed':True})
    app=create_app(config,bridge=bridge,ai=FakeAI())
    with TestClient(app) as client:
        client.headers['Authorization']='Bearer test-secret'
        runtime=Runtime(bridge,app.state.manager)
        app.state.runtime=runtime
        runtime.state={'phase':'arming','message':'차량 시동 중'}
        runtime.request_id='current-preparation'
        state=client.get('/api/state').json()
        assert not state['rover']['telemetry_fresh'] and state['rover']['fcu'] is None
        assert state['startup']['request_id']=='current-preparation'
        assert not any(check['ok'] for check in state['startup']['checks'])
        assert client.post('/api/vehicle/cancel-prepare',json={'request_id':'old-preparation'}).status_code==409
        assert not bridge.calls and runtime.state['phase']=='arming'
