import asyncio
import base64
import io
import json
import os
import time

from PIL import Image

from campus_mission.evaluation import EvaluationRecorder, context
from campus_mission.manager import Manager
from campus_mission.conversation import Conversation
from campus_mission.ai import AI
from test_mission import FakeBridge, FakeAI, catalog, config


def records(root):
    return [json.loads(line) for p in root.glob('events*.jsonl*') for line in p.read_text().splitlines()]


def test_bounded_logs_redact_secrets_and_keep_context(tmp_path):
    r=EvaluationRecorder(tmp_path,enabled=True,max_bytes=2048,backups=2)
    token=context.set({'request_key':'one'})
    for i in range(80):
        r.record('test',number=i,text='가'*80,authorization='secret',
                 payload={'image_url':'data:image/jpeg;base64,AAAA','api_key':'sk-test-secret'})
    context.reset(token);r.close()
    assert sum(p.stat().st_size for p in tmp_path.glob('events.jsonl*')) <= 3*2048
    data=records(tmp_path)
    assert data and all(x['request_key']=='one' for x in data)
    assert 'sk-test-secret' not in str(data) and 'base64' not in str(data)
    assert r.dropped >= 0


def test_disabled_and_io_failure_never_raise(tmp_path):
    r=EvaluationRecorder(tmp_path/'disabled',enabled=False)
    r.record('x');r.photo('bad');r.close()
    assert not (tmp_path/'disabled').exists()
    blocked=tmp_path/'file';blocked.write_text('not a directory')
    r=EvaluationRecorder(blocked,enabled=True)
    r.record('x');r.close()
    assert r.errors>0


def test_field_archive_keeps_earlier_service_sessions_and_photos(tmp_path, monkeypatch):
    monkeypatch.setenv('CAMPUS_FIELD_WEB_ROOT', str(tmp_path/'field/web'))
    roots = []
    for number in range(2):
        r = EvaluationRecorder(tmp_path/'legacy', enabled=True, max_bytes=200, image_bytes=1, days=0)
        roots.append(r.root)
        stream = io.BytesIO()
        Image.new('RGB', (32, 32), 'blue').save(stream, format='JPEG')
        photo = r.photo(base64.b64encode(stream.getvalue()).decode())
        r.record('field_test', number=number, photo=photo)
        r.close()
        assert (r.root/photo).is_file()
        assert any(x['event']=='field_test' for x in records(r.root))
    assert roots[0] != roots[1]
    assert all(list(root.glob('events.*.jsonl')) for root in roots)


def test_image_quota_expiry_and_no_full_image_in_json(tmp_path):
    images=tmp_path/'images';images.mkdir()
    old=images/('a'*64+'.jpg');old.write_bytes(b'expired')
    os.utime(old,(time.time()-15*86400,)*2)
    r=EvaluationRecorder(tmp_path,enabled=True,image_bytes=5000)
    for color in ['red','green','blue']:
        stream=io.BytesIO();Image.new('RGB',(1280,720),color).save(stream,format='JPEG')
        ref=r.photo(base64.b64encode(stream.getvalue()).decode())
        r.record('vision_input',photos=[{'review_image':ref}])
    r.close()
    assert not old.exists()
    assert sum(p.stat().st_size for p in images.glob('*.jpg'))<=5000
    assert all(max(Image.open(p).size)<=640 for p in images.glob('*.jpg'))
    assert 'base64' not in str(records(tmp_path))


def test_conversation_links_decision_execution_and_terminal_result(config):
    async def run():
        class IntentAI(FakeAI):
            async def interpret(self,*args,**kwargs):
                return {'task':'navigate','place_id':'nuri','nearest':False,'category':'',
                        'question':'','reply':'누리관으로 이동하겠습니다.'}
        m=Manager(catalog(config),FakeBridge(),IntentAI(),config['data_dir'])
        c=Conversation(m,None,m.ai)
        await c.submit('누리관으로 가줘','case-one','chat-one');await c.task
        assert not m.history()
        await c.confirm_destination('chat-one','case-one');await c.task
        assert c.preview('chat-one')['approval']=='pending' and not m.history()
        await c.execute_plan('chat-one','case-one');await c.task
        await c.close();await m.close()
        data=records(m.root/'evaluation')
        linked=[d for d in data if d.get('request_key')=='case-one' or d.get('plan_request_key')=='case-one']
        kinds={d['event'] for d in linked}
        assert {'request_started','request_decision','mission_started','plan_attempt',
                'plan_approved','goal_selected','navigation_sample','mission_finished','request_finished'}<=kinds
        approval=next(d for d in linked if d['event']=='plan_approved')
        assert approval['execution_request_key']=='case-one-execute'
        finish=next(d for d in linked if d['event']=='mission_finished')
        assert finish['request_key']==approval['execution_request_key']
        assert finish['conversation_id']=='chat-one' and finish['plan_request_key']=='case-one'
        assert finish['state']=='succeeded' and finish['human_correctness']=='not_reviewed'
        assert finish['nav_goal_id'] and finish['mission_id']
        assert not context.get()
    asyncio.run(run())


def test_photo_only_mission_records_review_image_without_vlm(config):
    async def run():
        m=Manager(catalog(config),FakeBridge(),FakeAI(),config['data_dir'])
        await m.start({'request_key':'photo-only','place_id':'nuri','task':'photograph'})
        await m.runner;await m.close()
        data=records(m.root/'evaluation')
        captures=[d for d in data if d['event']=='photo_captured']
        assert len(captures)==2
        assert all((m.root/'evaluation'/d['photos'][0]['review_image']).is_file() for d in captures)
        assert not any(d['event']=='vision_input' for d in data)
    asyncio.run(run())


def test_malformed_model_response_keeps_evidence_before_rejection(tmp_path, monkeypatch):
    async def run():
        r=EvaluationRecorder(tmp_path,enabled=True)
        ai=AI();ai.provider='ollama';ai.evaluation=r
        def rpc(*args,**kwargs):
            if args[0]=='/api/ps':return {'models':[{'name':'fake-local','size_vram':100}]}
            return {'done':True,'model':'fake-local','message':{'content':'not json'},
                    'eval_count':7}
        async def evict():pass
        monkeypatch.setattr('campus_mission.local_ai.rpc',rpc)
        monkeypatch.setattr('campus_mission.local_ai.evict_models',evict)
        try:
            await ai.request({'model':'fake-local','instructions':'test','input':'hi',
                              'text':{'format':{'schema':{'type':'object'}}}})
        except json.JSONDecodeError:
            pass
        else:
            raise AssertionError('Invalid response must still fail')
        r.close();data=records(tmp_path)
        raw=next(d for d in data if d['event']=='local_model_raw_response')
        assert raw['content']=='not json' and raw['metrics']['eval_count']==7
        assert any(d['event']=='model_error' for d in data)
    asyncio.run(run())
