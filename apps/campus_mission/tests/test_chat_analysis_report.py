import asyncio
import base64
import json
import io

import pytest
from PIL import Image
from campus_mission.ai import AI
from campus_mission.conversation import Conversation, analysis_report
from campus_mission.manager import Manager
from test_mission import FakeBridge, catalog, config


@pytest.mark.parametrize('stop_count', [1, 2])
def test_inspection_posts_used_frames_and_reasons_in_its_own_chat_message(config, stop_count):
    async def run():
        class Camera(FakeBridge):
            captures = 0

            async def call(self, op, **kw):
                reply = await super().call(op, **kw)
                if op == 'capture':
                    self.captures += 1
                    image = io.BytesIO()
                    Image.new('RGB', (20, 20), (self.captures * 40, 30, 9)).save(image, 'JPEG')
                    reply.update(stamp=float(self.captures), jpeg=base64.b64encode(image.getvalue()).decode())
                return reply

        ai = AI()
        ai.provider = 'ollama'
        bridge = Camera()
        manager = Manager(catalog(config), bridge, ai, config['data_dir'])
        chat = Conversation(manager, None, ai)
        transmitted = []

        async def reply(payload):
            if payload['model']==ai.llm:
                facts = json.loads(payload['input'])
                return {'output':[{'type':'message','content':[{'type':'output_text','text':json.dumps({
                    'photo':len(facts['findings']), 'reason':f'판독 근거 {len(transmitted)}',
                    'conclusion':'표지판이 보여요.'})}]}]}
            content = payload['input'][0]['content']
            frames = [base64.b64decode(item['image_url'].split(',', 1)[1])
                      for item in content if item['type'] == 'input_image']
            transmitted.append(frames)
            answer = dict(verdict='observed', summary=f'{len(transmitted)}번 화면에 표지판이 보여요.',
                          evidence=[f'관찰 근거 {len(transmitted)}'], limitations=[])
            return {'output': [{'type':'message','content':[{'type':'output_text','text':json.dumps(answer)}]}]}

        ai.request = reply
        question = '표지판이 보이는지 살펴봐 줘.'
        stops = [{'pose':{'x':float(i+1),'y':1.,'yaw':1.57},'sample_ids':[]} for i in range(stop_count)]
        plan = {'target_name':'누리관','target_id':'nuri','stops':stops,'map_fingerprint':manager.catalog.fingerprint}
        decision = {'task':'inspect','place_id':'nuri','question':question}
        approved = {'decision':decision,'request':question,'request_key':'review','approval':'approved','plan':plan}
        # Use the same execution/arrival/report path as the web's approved plan.
        assert await chat.execute_approved_result('thread', approved, 'execute') == 'completed'
        mission = manager.history()[0]
        assert len(mission['photos']) == 2 * stop_count
        messages = chat.history('thread')
        last = messages[-1]
        assert last['role'] == 'assistant' and last['text'] == last['analysis_report']['summary']
        views = last['analysis_report']['views']
        assert len(transmitted) == stop_count
        assert len(views)==1 and len(views[0]['files'])==1
        index = stop_count-1
        assert views[0]['stop_index']==index and views[0]['files']==[mission['photos'][2*index+1]['file']]
        assert (manager.root/views[0]['files'][0]).read_bytes()==transmitted[index][0]
        if stop_count==1:
            assert last['text']=='관찰 근거 1 1번 화면에 표지판이 보여요.'
        else:
            assert last['text']==f'판독 근거 {stop_count} 표지판이 보여요.'
        assert all('analysis_report' not in m for m in messages[:-1])
        await chat.analyze_last('thread', question)
        newer = chat.history('thread')[-1]
        assert newer['analysis_report']['summary'] != last['analysis_report']['summary']
        assert manager.history()[0]['result'] == mission['result']
        for _ in range(82):
            chat.message('thread','user','다음 대화')
        reopened = Conversation(manager,None,ai)
        first_page = reopened.message_page('thread')
        earlier = reopened.message_page('thread', first_page['next_before'])['messages']
        assert last in earlier and newer in earlier
        assert not reopened.history('other')
        await manager.close()
    asyncio.run(run())


def test_cafe_arrival_delivers_visual_conclusion_and_used_photo_without_text_reload(config):
    async def run():
        bridge = FakeBridge()
        bridge.arrival_offset = {'x': -.033, 'y': -.346, 'yaw': -.160}
        ai = AI()
        ai.provider = 'ollama'
        manager = Manager(catalog(config), bridge, ai, config['data_dir'])
        chat = Conversation(manager, None, ai)
        frames = []

        async def vision(payload):
            assert payload['model'] == ai.vlm
            inputs = payload['input'][0]['content']
            frames.extend(base64.b64decode(item['image_url'].split(',', 1)[1])
                          for item in inputs if item['type'] == 'input_image')
            cues = dict(view='interior_details_visible', lighting='interior_lit',
                        activity='no_visible_person', setup='arranged_seating')
            return {'output': [{'type': 'message', 'content': [
                {'type': 'output_text', 'text': json.dumps(cues)}]}]}

        ai.request = vision
        text = '백경아 지금 파라다이스카페 영업중인지 확인해줘'
        target = '파라다이스카페 중앙 유리 출입부'
        plan = {'target_name': target, 'target_id': 'cafe', 'map_fingerprint': manager.catalog.fingerprint,
                'stops': [{'pose': {'x': -58.44, 'y': 47.65, 'yaw': 1.70}, 'sample_ids': []}]}
        approved = {'decision': {'task': 'inspect', 'place_id': 'cafe', 'question': text},
                    'request': text, 'request_key': 'review', 'approval': 'approved', 'plan': plan}
        try:
            assert await chat.execute_approved_result('cafe-thread', approved, 'execute') == 'completed'
            mission = manager.history()[0]
            states = [event['state'] for event in mission['events']]
            assert states.index('navigating') < states.index('capturing') < states.index('analyzing') < states.index('succeeded')
            last = chat.message_page('cafe-thread')['messages'][-1]
            report = last['analysis_report']
            assert last['role'] == 'assistant' and last['text'] == report['summary']
            assert report['verdict'] == 'uncertain' and '조명' in ' '.join(report['evidence'])
            name = mission['photos'][-1]['file']
            assert report['views'][0]['files'] == [name]
            assert frames == [(manager.root / name).read_bytes()]
        finally:
            await manager.close()
    asyncio.run(run())


def test_missing_or_mismatched_source_does_not_invent_an_attachment():
    result = dict(summary='결과', verdict='uncertain', evidence=[], limitations=[])
    photos = [{'file':'one.jpg','stop_index':0}]
    assert analysis_report(result, photos) is None
    assert analysis_report({**result, 'input_files':['elsewhere.jpg']}, photos) is None
    assert analysis_report({**result, 'views':[{'stop_index':1,'result':{
        **result, 'input_files':['one.jpg']}}]}, photos) is None


def test_committed_analysis_is_delivered_once_if_web_restarts_before_posting(config):
    manager = Manager(catalog(config), FakeBridge(), AI(), config['data_dir'])
    chat = Conversation(manager, None, manager.ai)
    mission_id = 'e' * 32
    name = mission_id + '_0.jpg'
    result = dict(verdict='observed', summary='좌석이 보여요.', evidence=['탁자 옆 의자'], limitations=[], input_files=[name])
    manager.persist(dict(id=mission_id, request_key='review-execute', state='succeeded', result=result,
                         photos=[{'file':name,'stop_index':0}]))
    chat.begin_operation('thread', 'review', 'execute')
    opened = Conversation(manager, None, manager.ai)
    messages = opened.history('thread')
    assert len(messages) == 1 and messages[0]['analysis_report']['views'][0]['files'] == [name]
    assert opened.thread_state('thread')['state']['phase'] == 'completed'
    # Even if a process lost its connection after posting but before settling
    # the phase, a subsequent restart must not post the same report twice.
    opened.begin_operation('thread', 'review', 'execute')
    again = Conversation(manager, None, manager.ai)
    assert again.history('thread') == messages
    asyncio.run(manager.close())
