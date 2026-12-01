"""A failed old-photo analysis must not become a new plan or erase old evidence."""
import asyncio
import base64
import json

import pytest

from campus_mission.conversation import Conversation
from campus_mission.manager import Manager
from test_conversation_live_report import entrance_service
from test_mission import FakeAI, FakeBridge, catalog, config


class PhotoAI(FakeAI):
    model_dialogue = True

    async def interpret(self, *args, **kwargs):
        return dict(task='analyze_last', place_id='', category='', nearest=False,
                    question='', reply='이전에 저장한 사진을 다시 살펴볼게요.')


def saved_photo(chat, manager, result=True):
    name = 'previous.jpg'
    (manager.root/name).write_bytes(b'original-photo')
    mission = dict(id='previous', request_key='previous', task='photograph', state='succeeded',
                   message='사진 촬영 완료', created_at=1.,
                   photos=[dict(file=name, stamp=1., pose={})])
    if result:
        mission['result'] = dict(verdict='uncertain', summary='이전 사진의 관찰 기록', evidence=['기존 근거'], limitations=[])
    manager.persist(mission)
    chat.message('thread', 'system', '이 대화의 저장 사진 기록', mission['id'])
    return manager.db.execute('SELECT body FROM missions WHERE id=?', (mission['id'],)).fetchone()[0]


def assert_saved_unchanged(manager, original):
    assert manager.db.execute('SELECT body FROM missions WHERE id=?', ('previous',)).fetchone()[0] == original
    assert (manager.root/'previous.jpg').read_bytes() == b'original-photo'
    assert not manager.bridge.calls


@pytest.mark.parametrize('old_result', [False, True])
@pytest.mark.parametrize('error', [RuntimeError('사진 모델 응답이 지연되어 중단했어요.'), TimeoutError()])
def test_reanalysis_failure_explains_current_error_and_preserves_old_photo_and_result(config, old_result, error):
    async def run():
        ai = PhotoAI()
        async def fail(*args):
            raise error
        ai.analyze = fail
        manager = Manager(catalog(config), FakeBridge(), ai, config['data_dir'])
        chat = Conversation(manager, None, ai)
        original = saved_photo(chat, manager, old_result)
        await chat.submit('그때 찍은 사진을 다시 분석해줘', 'reanalyze', 'thread'); await chat.task
        assert chat.state['phase'] == 'failed'
        assert manager.db.execute('SELECT state FROM chat_requests WHERE key=?', ('reanalyze',)).fetchone()[0] == 'failed'
        message = chat.history('thread')[-1]
        assert message['role'] == 'system' and message['mission_id'] == 'previous'
        assert message['text'].startswith('저장 사진 재분석을 완료하지 못했어요.')
        assert (str(error) or '사진 분석 응답을 받지 못했어요.') in message['text']
        assert ('이전 분석 결과' in message['text']) == old_result
        assert '기존 사진 기록' in message['text']
        assert all(term not in message['text'] for term in ('계획', '출발', '이동하거나 촬영하지'))
        assert chat.preview('thread') is None and chat.state['message'] == message['text']
        assert_saved_unchanged(manager, original)
        await chat.close(); await manager.close()
    asyncio.run(run())


def test_canceling_reanalysis_is_canceled_and_keeps_the_previous_evidence(config):
    async def run():
        ai = PhotoAI(); started = asyncio.Event()
        async def waiting(*args):
            started.set()
            await asyncio.Event().wait()
        ai.analyze = waiting
        manager = Manager(catalog(config), FakeBridge(), ai, config['data_dir'])
        chat = Conversation(manager, None, ai)
        original = saved_photo(chat, manager)
        await chat.submit('기존 사진 다시 분석해줘', 'cancel-analysis', 'thread')
        await asyncio.wait_for(started.wait(), 2)
        await chat.cancel()
        await chat.task
        assert chat.state['phase'] == 'canceled'
        assert manager.db.execute('SELECT state FROM chat_requests WHERE key=?', ('cancel-analysis',)).fetchone()[0] == 'canceled'
        assert '취소' in chat.history('thread')[-1]['text']
        assert not any('재분석을 완료하지 못했어요' in m['text'] for m in chat.history('thread'))
        assert_saved_unchanged(manager, original)
        await chat.close(); await manager.close()
    asyncio.run(run())


def test_new_registered_inspect_failure_is_not_labeled_old_photo_reanalysis(config, monkeypatch):
    async def run():
        chat, manager = entrance_service(config)
        original = saved_photo(chat, manager)
        inspect_answer = dict(manager.ai.answer)
        manager.ai.answer.update(task='analyze_last', place_id='', question='')
        async def unavailable(*args):
            raise RuntimeError('사진 모델 응답을 받지 못했어요.')
        manager.ai.analyze = unavailable
        await chat.submit('기존 사진을 다시 분석해줘', 'old-analysis', 'thread'); await chat.task
        assert chat.history('thread')[-1]['mission_id'] == 'previous'
        assert '재분석을 완료하지 못했어요' in chat.history('thread')[-1]['text']
        manager.ai.answer = inspect_answer
        def blocked(*args, **kwargs):
            raise ValueError('선택한 도착점에는 로버가 안전하게 설 공간이 부족해요.')
        monkeypatch.setattr(manager, 'observation_plan', blocked)
        await chat.submit('청운관 정문 쪽 사람이 많은지 확인해줘', 'new-inspection', 'thread'); await chat.task
        assert chat.state['phase'] == 'failed'
        message = chat.history('thread')[-1]
        assert message['role'] == 'system' and message['mission_id'] is None
        assert message['text'] == '선택한 도착점에는 로버가 안전하게 설 공간이 부족해요.'
        assert '재분석' not in message['text']
        assert_saved_unchanged(manager, original)
        await chat.close(); await manager.close()
    asyncio.run(run())


def test_bound_retry_uses_original_question_and_saved_bytes_after_departure(config):
    async def run():
        ai = PhotoAI()
        manager = Manager(catalog(config), FakeBridge(), ai, config['data_dir'])
        chat = Conversation(manager, None, ai)
        original = json.loads(saved_photo(chat, manager))
        original.update(task='inspect', question='주차열에 빈자리가 보이나요?', departure_confirmed_at=5.,
                        observation_plan={'departure':{'required':True}})
        manager.persist(original)
        newer = {**original,'id':'newer','request_key':'newer','question':'다른 주행의 질문'}
        manager.persist(newer)
        chat.message('thread','system','다음 주행',newer['id'])
        async def inspect(question, place, photos):
            assert question == original['question']
            assert base64.b64decode(photos[0]['jpeg']) == b'original-photo'
            return {'summary':'사진에서 주차면이 보여요.', 'verdict':'observed','input_files':['previous.jpg']}
        ai.analyze = inspect
        await chat.submit('이때 찍은 사진으로 원래 질문을 다시 판독해 줘.', 'retry-specific', 'thread',
                          direct={'task':'analyze_last','mission_id':'previous'})
        await chat.task
        last = chat.history('thread')[-1]
        assert last['mission_id']=='previous' and last['analysis_report']['views'][0]['files']==['previous.jpg']
        assert not manager.bridge.calls
        assert manager.history()[-1]['result']==original['result']
        await chat.close()
        await manager.close()
    asyncio.run(run())


def test_unclear_survey_retries_other_archived_views(config):
    async def run():
        manager = Manager(catalog(config), FakeBridge(), PhotoAI(), config['data_dir'])
        chat = Conversation(manager,None,manager.ai)
        mission = json.loads(saved_photo(chat,manager))
        mission.update(task='inspect',question='주차장에 빈자리가 있나요?')
        for i in range(3):
            name = f'row-{i}.jpg'
            (manager.root/name).write_bytes(bytes([i]))
        mission['photos'] = [dict(file=f'row-{i}.jpg',stamp=i,stop_index=i,track_frame=True) for i in range(3)]
        manager.persist(mission)
        def result(files,basis):
            return dict(summary='판독 결과',verdict='uncertain' if basis=='unclear' else 'observed',basis=basis,
                        representative_file=files[0],views=[{'result':{'input_files':[name]}} for name in files])
        chat.report_analysis('thread',mission,result(['row-0.jpg','row-1.jpg'],'unclear'))
        async def inspect(question,place,photos):
            assert [p['file'] for p in photos]==['row-2.jpg']
            return result(['row-2.jpg'],'visible_empty_bay')
        manager.ai.analyze=inspect
        for _ in range(2):
            await chat.analyze_last('thread','다시 판독해줘',mission['id'])
            report=chat.history('thread')[-1]['analysis_report']
            assert report['views']==[{'stop_index':2,'files':['row-2.jpg']}]
        assert len(manager.history()[0]['photos'])==3
        await chat.close()
        await manager.close()
    asyncio.run(run())
