"""Replay destination changes recorded in the GPU service runs."""
import asyncio
import json

import pytest

from campus_mission.ai import AI
from campus_mission.catalog import Catalog, Place, Pose
from campus_mission.conversation import Conversation
from campus_mission.manager import Manager
from test_mission import FakeBridge, config


CH='place_1794893985199'
NU='place_1794902433600'


def reply(intent,target,objective,text):
    return dict(intent=intent,target=target,objective=objective,reply=text)


def service(config, answers):
    catalog=Catalog(config['map_yaml'],config['places_file'])
    for place_id,name,x in [(CH,'청운관',1.),(NU,'누리관',-1.)]:
        catalog.save(Place(id=place_id,name=name,note='정문',aliases=[name+' 정문'],category='building_entrance',
                           observation_pose=Pose(x=x,y=1.,yaw=1.57)))
    ai=AI()
    payloads=[]
    async def request(payload):
        payloads.append(payload)
        answer=answers.pop(0)
        return {'output':[{'type':'function_call','name':'propose_mission','arguments':json.dumps(answer)}]}
    ai.request=request
    bridge=FakeBridge()
    manager=Manager(catalog,bridge,ai,config['data_dir'])
    return Conversation(manager,None,ai),manager,bridge,payloads


V3 = [
    ('photograph','아, 청운관 말고 누리관 정문이야. 사진은 그대로 부탁해.',
     reply('correct_origin',NU,'누리관 정문 촬영','알겠습니다! 누리관 정문으로 변경하고 사진 촬영을 준비할게요. 이번엔 누리관 정문이 맞나요?'),
     reply('correct_origin',NU,'누리관 정문 촬영','오, 누리관 정문이었어요! 제가 청운관 정문으로 오다가 실수했네요. 😅 이제 누리관 정문으로 바로 이동하고 사진 찍어드릴게요. 도착점이 맞는지 확인하고 출발할까요?')),
    ('navigate','아니, 누리관 정문으로 바꿔줘.',
     reply('revise_plan',CH,'누리관 정문 도착 확인','알겠습니다! 이제 누리관 정문으로 가요. 도착 지점이 맞나요?'),
     reply('revise_plan',NU,'누리관 정문 도착 확인', "네, 누리관 정문으로 변경해 드릴게요. 이동만 바꾸니 목적지는 유지하고, 도착 지점이 맞다고 생각되면 'confirm_destination'을 말씀해 주세요!")),
]


@pytest.mark.parametrize('task,utterance,initial,old_retry', V3)
def test_argument_bearing_v3_controls_cannot_invalidate_origin_or_drop_the_replacement(config,task,utterance,initial,old_retry):
    async def run():
        purpose='누리관 정문 촬영' if task=='photograph' else '누리관 정문 이동'
        corrected=reply(task,NU,purpose,'지도에 표시한 누리관 정문이 맞나요?')
        answers=[reply(task,CH,'청운관 정문','청운관 정문이 맞나요?'),initial,old_retry,corrected]
        chat,manager,bridge,payloads=service(config,answers)
        await chat.submit('청운관 정문에서 사진 하나 찍어줘' if task=='photograph' else '청운관 정문으로 가줘.','original','thread')
        await chat.task
        assert chat.preview('thread')['plan']['target_id']==CH
        await chat.submit(utterance,'change','thread')
        await chat.task
        assert not answers
        assert len(payloads)==4
        for payload in payloads[2:]:
            props=payload['tools'][0]['parameters']['properties']
            assert not {'correct_origin','revise_plan','confirm_destination','approve_drive'}.intersection(props['intent']['enum'])
            assert CH not in props['target']['enum'] and NU in props['target']['enum']
        pending=chat.preview('thread')
        assert pending['approval']=='destination_pending' and pending['plan']['target_id']==NU
        assert pending['decision']['task']==task and pending['plan']['stops'][0]['pose']['x']==-1.
        if task=='photograph':assert pending['plan']['photo_count']==1
        assert not bridge.calls and not manager.history()
        assert chat.history('thread')[-1]['text']==corrected['reply']
        with pytest.raises(ValueError):
            await chat.confirm_destination('thread','original')
        await chat.close()
        await manager.close()
    asyncio.run(run())


def test_unresolved_repeated_origin_tool_cannot_leave_previous_approval_open(config):
    async def run():
        raw=V3[0][2]
        answers=[reply('photograph',CH,'청운관 사진','청운관 정문이 맞나요?'),raw,raw,raw]
        chat,manager,bridge,_=service(config,answers)
        await chat.submit('청운관 사진을 찍어줘','original','thread')
        await chat.task
        await chat.confirm_destination('thread','original')
        await chat.task
        assert chat.preview('thread')['approval']=='pending' and [op for op,_ in bridge.calls]==['plan']
        await chat.submit(V3[0][1],'change','thread')
        await chat.task
        assert not answers and [op for op,_ in bridge.calls]==['plan'] and not manager.history()
        assert chat.preview('thread')['approval']=='revision_requested'
        with pytest.raises(ValueError):
            await chat.execute_plan('thread','original')
        assert chat.history('thread')[-1]['role']=='system'
        with pytest.raises(ValueError):
            await chat.confirm_destination('thread','original')
        await chat.close()
        await manager.close()
    asyncio.run(run())


def test_bare_origin_control_only_corrects_a_previously_displayed_live_start(config):
    async def run():
        origin=reply('correct_origin','','','출발 위치를 다시 확인할게요.')
        answers=[reply('navigate',CH,'청운관 이동','청운관 정문이 맞나요?'),origin,origin]
        chat,manager,bridge,_=service(config,answers)
        await chat.submit('청운관으로 가줘','original','thread')
        await chat.task
        await chat.submit('표시한 출발 위치가 틀렸어','origin','thread')
        await chat.task
        assert not answers and [op for op,_ in bridge.calls]==['invalidate_position']
        assert chat.preview('thread')['start'] is None and chat.preview('thread')['start_source']=='unknown' and not manager.history()
        await chat.close()
        await manager.close()
    asyncio.run(run())


def test_new_destination_can_change_operation_and_count_together(config):
    async def run():
        answers=[reply('navigate',CH,'청운관 이동','청운관 정문이 맞나요?'),
                 reply('revise_plan',NU,'누리관 사진 촬영','누리관으로 바꿀게요.'),
                 reply('photograph',NU,'누리관 사진 촬영','지도에 표시한 누리관 정문이 맞나요?')]
        chat,manager,bridge,_=service(config,answers)
        await chat.submit('청운관으로 가줘','original','thread')
        await chat.task
        await chat.submit('누리관으로 바꿔서 거기서 사진 한 장만 찍어','change','thread')
        await chat.task
        plan=chat.preview('thread')
        assert plan['approval']=='destination_pending'
        assert plan['decision']['task']=='photograph' and plan['plan']['target_id']==NU and plan['plan']['photo_count']==1
        assert not answers and not bridge.calls and not manager.history()
        await chat.close()
        await manager.close()
    asyncio.run(run())


V4_CLARIFICATIONS = [
    reply('clarify',NU,'누리관 정문 촬영','누리관 정문으로 이동하고 사진을 찍어드릴게요. 도착점이 맞는지 다시 한번 확인하고 출발할까요?'),
    reply('clarify',NU,'누리관 정문 도착 확인',"누리관 정문으로 변경하시겠습니까? 기존 계획의 작업과 수량은 유지하고, 도착점을 '누리관'으로 수정하겠습니다."),
]


@pytest.mark.parametrize('scenario',range(2))
@pytest.mark.parametrize('resolution',['keep_task','recorded_clarify','unresolved'])
def test_verified_replacement_retires_old_review_before_second_response(config,scenario,resolution):
    async def run():
        task,utterance,initial,_=V3[scenario]
        focused=V4_CLARIFICATIONS[scenario]
        if resolution!='recorded_clarify':
            focused={**focused,'intent':resolution,'reply':'지도에 표시한 누리관 정문이 맞나요?'}
        answers=[reply(task,CH,'청운관 정문','청운관 정문이 맞나요?'),initial,focused]
        chat,manager,bridge,payloads=service(config,answers)
        await chat.submit('청운관 정문에 가서 사진 하나 부탁해.' if task=='photograph' else '청운관 정문으로 가줘.','original','thread')
        await chat.task
        old=chat.preview('thread')
        await chat.confirm_destination('thread','original')
        await chat.task
        assert chat.preview('thread')['approval']=='pending'
        original_request=chat.ai.request
        entered,release=asyncio.Event(),asyncio.Event()
        async def paused_request(payload):
            if len(answers)==1:
                entered.set()
                await release.wait()
            return await original_request(payload)
        chat.ai.request=paused_request
        await chat.submit(utterance,'change','thread')
        await asyncio.wait_for(entered.wait(),3)
        assert chat.preview('thread')['approval']=='revision_requested'
        with pytest.raises(ValueError):
            chat.validate_execution('thread','original')
        release.set()
        await chat.task
        assert len(payloads)==3 and not answers
        props=payloads[-1]['tools'][0]['parameters']['properties']
        assert 'keep_task' in props['intent']['enum'] and 'clarify' not in props['intent']['enum']
        assert NU in props['target']['enum'] and CH not in props['target']['enum']
        current=chat.preview('thread')
        if resolution=='keep_task':
            assert current['approval']=='destination_pending' and current['plan']['target_id']==NU
            assert current['decision']['task']==task and current['request_key']=='change'
            if task=='photograph':
                assert current['plan']['photo_count']==old['plan']['photo_count']==1
        else:
            assert current['approval']=='revision_requested' and chat.history('thread')[-1]['role']=='system'
            assert chat.history('thread')[-1]['text']!=focused['reply']
        with pytest.raises(ValueError):
            await chat.execute_plan('thread','original')
        assert [op for op,_ in bridge.calls]==['plan'] and not manager.history()
        await chat.close()
        await manager.close()
    asyncio.run(run())


@pytest.mark.parametrize('scenario,focused_reply,expected',[
    (0,'네, 알겠습니다! 목적지를 **누리관 정문**으로 변경하고, 사진 촬영 수량은 기존과 같이 1 장으로 유지할게요. 새로운 계획대로 진행할까요?',
     '이번엔 누리관 정문이 맞나요?'),
    (1,"네, 목적지를 '누리관 정문'으로 변경해 드릴게요. 기존 계획에 따라 이동, 촬영, 현장 분석 작업을 유지하고, 새 도착점이 맞는지 확인해 볼까요?",
     '새 도착점이 맞는지 확인해 볼까요?'),
    (1,'아직 도착할 청운관 정문의 위치를 확인해 보셨나요?',None),
])
def test_web_review_uses_grounded_question_or_only_the_card(config,scenario,focused_reply,expected):
    async def run():
        task,utterance,initial,_=V3[scenario]
        if expected is None:
            initial={**initial,'reply':'확인해볼게요.'}
        answers=[reply(task,CH,'청운관 정문','청운관 정문이 맞나요?'),initial,
                 reply('keep_task',NU,'누리관 정문',focused_reply)]
        chat,manager,bridge,payloads=service(config,answers)
        await chat.submit('청운관 정문에 가서 사진 하나 부탁해.' if task=='photograph' else '청운관 정문으로 가줘.','original','thread')
        await chat.task
        await chat.submit(utterance,'change','thread');await chat.task
        assert not answers and len(payloads)==3
        last=chat.history('thread')[-1]
        if expected:
            assert last['role']=='assistant' and last['text']==expected
        else:
            assert last['role']=='user' and last['text']==utterance
        card=chat.preview('thread')
        assert card['approval_message_id']==last['id'] and card['plan']['target_id']==NU and card['decision']['task']==task
        assert card['approval']=='destination_pending' and not bridge.calls
        if task=='photograph':
            assert card['plan']['photo_count']==1
        await chat.close();await manager.close()
    asyncio.run(run())


def test_card_only_edit_stays_bound_to_request_when_a_status_message_arrives(config):
    async def run():
        task, change, initial, _ = V3[1]
        answers = [reply(task, CH, '청운관 정문', '청운관 정문이 맞나요?'),
                   {**initial, 'reply': '확인해볼게요.'},
                   reply('keep_task', NU, '누리관 정문', '아직 도착할 청운관 정문의 위치를 확인해 보셨나요?')]
        chat, manager, bridge, _ = service(config, answers)
        await chat.submit('청운관 정문으로 가줘.', 'first', 'thread')
        await chat.task
        request = chat.ai.request

        async def request_with_status(payload):
            if len(answers) == 1:
                chat.message('thread', 'system', '위치 수신 상태가 갱신됐어요.')
            return await request(payload)

        chat.ai.request = request_with_status
        await chat.submit(change, 'edit', 'thread')
        await chat.task
        user, status = chat.history('thread')[-2:]
        assert (user['role'], user['text'], status['role']) == ('user', change, 'system')
        card = chat.preview('thread')
        assert card['plan']['target_id'] == NU and card['approval_message_id'] == user['id']
        assert not bridge.calls
        await chat.close()
        await manager.close()
    asyncio.run(run())
