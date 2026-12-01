import asyncio

import pytest

from campus_mission.conversation import Conversation
from campus_mission.manager import Manager
from test_mission import catalog, config, FakeAI, FakeBridge


@pytest.mark.parametrize('text,task', [('안녕','chat'),('하이','chat'),('고마워','chat'),('도착했어?','status'),('취소해줘','cancel')])
def test_model_wording_is_preserved_for_natural_language_turns(config,text,task):
    async def run():
        class ModelAI(FakeAI):
            model_dialogue=True
            async def interpret(self,prompt,places,history):
                assert 'runtime_state' in history[-1]['content']
                return dict(task=task,place_id='',category='',nearest=False,question='',reply='모델이 이 상황에 맞춰 직접 생성한 답변입니다.')
        ai=ModelAI();m=Manager(catalog(config),FakeBridge(),ai,config['data_dir']);c=Conversation(m,None,ai)
        await c.submit(text,'model-language','thread');await c.task
        response=c.history('thread')[-1]
        assert response['role']=='assistant' and response['text']=='모델이 이 상황에 맞춰 직접 생성한 답변입니다.'
        assert not m.bridge.calls and not m.history()
        c.message('thread','assistant','연결이 끊겼습니다.')
        assert c.history('thread')[-1]['role']=='system'
        await c.close();await m.close()
    asyncio.run(run())


def test_saved_destination_plan_preserves_model_confirmation_question(config):
    async def run():
        reply='누리관으로 이동해서 사진을 찍는 계획입니다. 지도에 표시한 목적지가 맞나요?'
        class ModelAI(FakeAI):
            model_dialogue=True
            async def interpret(self,*args,**kwargs):
                return dict(task='photograph',place_id='nuri',category='',nearest=False,question='',reply=reply)
        ai=ModelAI();m=Manager(catalog(config),FakeBridge(),ai,config['data_dir']);c=Conversation(m,None,ai)
        await c.submit('누리관 사진 찍어줘','model-destination','thread');await c.task
        assert c.preview('thread')['approval']=='destination_pending'
        assert c.history('thread')[-1]['role']=='assistant'
        assert c.history('thread')[-1]['text']==reply
        assert not m.bridge.calls and not m.history()
        await c.close();await m.close()
    asyncio.run(run())
