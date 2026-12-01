import asyncio
import json
import sys

import pytest

from campus_mission.ai import AI
from campus_mission import web_search as web
from test_mission import catalog, config


SOURCES = [{'id': 1, 'title': '오시는 길', 'url': 'https://www.pknu.ac.kr/main/132',
            'content': '대연캠퍼스 주소: 부산광역시 남구 용소로 45입니다.'}]


def answer(**changes):
    return {'supported': True, 'answer': '대연캠퍼스는 부산광역시 남구 용소로 45에 있습니다.',
            'evidence': [{'source_id': 1, 'quote': '부산광역시 남구 용소로 45'}], **changes}


def response(data):
    return {'output': [{'type': 'message', 'content': [{'type': 'output_text', 'text': json.dumps(data)}]}]}


def test_result_parser_excludes_ads_menus_and_preserves_source_pairing():
    parser = web.NaverResults()
    parser.feed('''<a href="https://evil.example/" data-nlog-area="ad.link">광고 주장</a>
      <a href="https://www.pknu.ac.kr/main/132" data-nlog-area="urB.w.link">
      <span class="sds-comps-text-type-headline1">오시는 길</span></a>
      <a href="https://www.pknu.ac.kr/main/132" data-nlog-area="urB.w.link">
      부산광역시 <mark>남구</mark> 용소로 45<span>새 창 열림</span></a>
      <a href="http://127.0.0.1/" data-nlog-area="urB.w.link">로컬 서비스</a>''')
    assert list(parser.rows.values()) == [{'url': SOURCES[0]['url'], 'title': '오시는 길',
                                          'content': '부산광역시 남구 용소로 45'}]


@pytest.mark.parametrize('url', ['javascript:alert(1)', 'http://localhost/', 'http://10.0.0.1/',
                                'http://127.0.0.1/', 'https://user:secret@example.com/',
                                'http://device.local/', 'http://example.com:8080/'])
def test_non_public_result_links_rejected(url):
    assert not web.public_url(url)


def test_school_domain_is_not_substring_allowlist():
    assert web.school_url('https://libweb.pknu.ac.kr/')
    assert not web.school_url('https://pknu.ac.kr.attacker.example/')


@pytest.mark.parametrize('bad', [
    {'supported': False}, {'evidence': []}, {'answer': '주소는 용소로 999입니다.'},
    {'answer': 'https://invented.example 확인'},
    {'evidence': [{'source_id': 9, 'quote': '부산광역시 남구 용소로 45'}]},
    {'evidence': [{'source_id': 1, 'quote': '서울특별시 강남구에 있습니다'}]},
    {'evidence': [{'source_id': True, 'quote': '부산광역시 남구 용소로 45'}]},
    {'evidence': [{'source_id': 1, 'quote': '!!!!!!!!'}]},
])
def test_unsupported_answers_and_fabricated_citations_fail_closed(bad):
    with pytest.raises(web.SearchAnswerError) as failed:
        web.render_answer(answer(**bad), SOURCES)
    assert failed.value.code in ('no_evidence', 'invalid_answer', 'unsupported_claim')
    assert failed.value.as_dict() == {'code': failed.value.code, 'notice': failed.value.notice}


def test_verified_quote_uses_server_source_url():
    result = web.render_answer(answer(), SOURCES)
    assert '부산광역시' in result and SOURCES[0]['url'] in result
    assert '검색 결과 발췌 기준' in result


def test_cited_filename_number_stays_out_of_the_answer_and_cannot_support_a_claim():
    sources = [{**SOURCES[0], 'title':'guide2025.pdf'}]
    suffix = ' (출처: guide2025.pdf)'
    text = answer()['answer']
    result = web.render_answer(answer(answer=text + suffix), sources)
    assert result.startswith(text + '\n') and result.count('guide2025.pdf') == 1
    with pytest.raises(web.SearchAnswerError, match='검색 자료'):
        web.render_answer(answer(answer='2025년에 이전했어요.' + suffix), sources)


@pytest.mark.parametrize('suffix', [
    " (출처: '오시는 길', id: 1)", ' (출처： “오시는 길”, source_id: 1)', ' [1]',
])
def test_citation_number_is_metadata_only_for_its_verified_source(suffix):
    text = answer()['answer']
    assert web.render_answer(answer(answer=text + suffix), SOURCES).startswith(text + '\n')
    for bad in (text + suffix.replace('1', '9'), '1년에 설립됐어요.' + suffix):
        with pytest.raises(web.SearchAnswerError) as failed:
            web.render_answer(answer(answer=bad), SOURCES)
        assert failed.value.code == 'unsupported_claim'


def test_bracketed_copy_of_verified_quote_is_displayed_only_once():
    text = answer()['answer']
    quote = answer()['evidence'][0]['quote']
    result = web.render_answer(answer(answer=f'{text} [{quote}]'), SOURCES)
    assert result.startswith(text + '\n') and result.count(quote) == 1


def test_search_answer_separates_untrusted_sources_from_instructions(monkeypatch):
    async def scenario():
        ai = AI(); events = []; seen = []
        ai.progress = lambda phase, message: events.append(phase)
        async def search(query, school):
            assert query == '부경대학교 위치 주소' and school
            return SOURCES
        async def model(payload):
            seen.append(payload)
            return response(answer())
        monkeypatch.setattr(web, 'search', search); ai.request = model
        result = await web.answer_question(ai, '부경대 어디야?', '부경대학교 위치 주소', True)
        assert '용소로 45' in result and events == ['searching', 'answering']
        assert 'ONLY the provided' in seen[0]['instructions']
        assert SOURCES[0]['content'] not in seen[0]['instructions']
        assert not seen[0].get('tools')  # Search results have no mission tool.
    asyncio.run(scenario())


@pytest.mark.parametrize('offline', [True, False])
def test_search_failure_never_asks_model_to_invent_answer(monkeypatch, offline):
    async def scenario():
        ai = AI()
        async def search(*args):
            if offline:
                raise RuntimeError('provider secret error body')
            return []
        async def model(*args):
            pytest.fail('No evidence must not invoke generation')
        monkeypatch.setattr(web, 'search', search); ai.request = model
        with pytest.raises(web.SearchAnswerError) as failed:
            await web.answer_question(ai, '모르는 질문', '검색어')
        assert failed.value.code == ('search_unavailable' if offline else 'no_evidence')
        assert 'secret' not in failed.value.notice
    asyncio.run(scenario())


def test_cancel_reaps_search_process(monkeypatch):
    async def scenario():
        original = asyncio.create_subprocess_exec
        children = []; started = asyncio.Event()
        async def create(*args, **kwargs):
            child = await original(sys.executable, '-c', 'import time; time.sleep(30)', **kwargs)
            children.append(child); started.set(); return child
        monkeypatch.setattr(web.asyncio, 'create_subprocess_exec', create)
        task = asyncio.create_task(web.search('test'))
        await started.wait(); task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
        assert children[0].returncode is not None
    asyncio.run(scenario())


@pytest.mark.parametrize('task', ['search', 'locate'])
def test_model_classification_precedes_search_and_grounded_generation(config, monkeypatch, task):
    async def scenario():
        ai = AI(); calls = []
        async def model(payload):
            if payload.get('tools'):
                calls.append('intent')
                return {'output': [{'type': 'function_call', 'name': 'propose_mission',
                    'arguments': json.dumps({'task': task, 'place_id': '', 'category': '', 'nearest': False,
                        'question': '부경대학교 위치 주소', 'reply': '검색 자료를 살펴볼게요.'})}]}
            calls.append('grounded_answer')
            assert calls == ['intent', 'search', 'grounded_answer']
            return response(answer())
        async def search(query, school):
            calls.append('search')
            assert calls == ['intent', 'search']
            assert query == '부경대학교 위치 주소' and school
            return SOURCES
        ai.request = model
        monkeypatch.setattr(web, 'search', search)
        result = await ai.interpret('부경대를 설명해줘', list(catalog(config).places.values()))
        assert result['task'] == 'chat' and not result['place_id']
        assert '부산' in result['reply'] and '서울' not in result['reply']
        assert result['reply'].startswith(answer()['answer']) and SOURCES[0]['url'] in result['reply']
        assert calls == ['intent', 'search', 'grounded_answer']
    asyncio.run(scenario())


@pytest.mark.parametrize('text,task,reply', [
    ('부경대는 어디 있어?', 'clarify', '어느 캠퍼스를 찾으세요?'),
    ('오 좀 빠른데', 'chat', '알아봐 주셔서 좋아요!'),
])
def test_question_words_do_not_override_model_classification(monkeypatch, text, task, reply):
    async def scenario():
        ai = AI(); requests = []
        async def model(payload):
            requests.append(payload)
            return {'output': [{'type': 'function_call', 'name': 'propose_mission',
                'arguments': json.dumps({'task': task, 'place_id': '', 'category': '', 'nearest': False,
                                        'question': '', 'reply': reply})}]}
        async def answer_question(*args):
            pytest.fail('The model did not request a search')
        ai.request = model
        monkeypatch.setattr(web, 'answer_question', answer_question)
        result = await ai.interpret(text, [])
        assert len(requests) == 1 and requests[0]['input'][-1]['content'] == text
        assert result['task'] == task and result['reply'] == reply
    asyncio.run(scenario())


def test_ranking_retains_relevant_official_result_beyond_first_four(monkeypatch):
    rows = [{'url': f'https://www.pknu.ac.kr/menu/{i}', 'title': '안내',
             'content': '교육 연구와 대학생활에 관한 일반적인 안내입니다.'} for i in range(4)]
    rows += [{'url': 'https://www.pknu.ac.kr/main/124', 'title': '마스코트 안내',
              'content': '대학교 마스코트 이름과 캐릭터에 대한 상세 안내입니다.'}]
    monkeypatch.setenv('CAMPUS_SEARCH_PROVIDER', 'ollama')
    monkeypatch.setenv('OLLAMA_API_KEY', 'fake-test-key')
    monkeypatch.setattr(web, 'read_response', lambda req: json.dumps({'results': rows}).encode())
    result = web.search_sync('부경대학교 마스코트', True)
    assert result[0]['url'].endswith('/124') and len(result) == 4
    assert [r['id'] for r in result] == [1, 2, 3, 4]


def test_quote_typography_can_vary_but_words_cannot():
    result = web.render_answer(answer(evidence=[{'source_id': 1, 'quote': '부산광역시 남구: 용소로 45'}]), SOURCES)
    assert result.startswith(answer()['answer'])
    with pytest.raises(web.SearchAnswerError):
        web.render_answer(answer(evidence=[{'source_id': 1, 'quote': '부산광역시 북구 용소로 45'}]), SOURCES)


def test_empty_official_selection_retries_site_search_only_once(monkeypatch):
    calls = []
    def results(query):
        calls.append(query)
        if 'site:pknu.ac.kr' in query:
            return SOURCES
        return [{'title': '비공식 답변', 'url': 'https://example.org/',
                 'content': '검색 첫 페이지에 나온 비공식 설명은 학교 지식 근거에서 제외합니다.'}]
    monkeypatch.setattr(web, 'provider_results', results)
    assert web.search_sync('부경대학교 학교 역사', True)[0]['url'] == SOURCES[0]['url']
    assert calls == ['부경대학교 학교 역사', '부경대학교 학교 역사 site:pknu.ac.kr']
    calls.clear()
    assert web.search_sync('일반 지식 질문')[0]['url'] == 'https://example.org/'
    assert calls == ['일반 지식 질문']


def test_official_result_does_not_trigger_extra_search(monkeypatch):
    calls = []
    def results(query):
        calls.append(query)
        return SOURCES
    monkeypatch.setattr(web, 'provider_results', results)
    assert web.search_sync('부경대학교 주소', True)
    assert len(calls) == 1


def test_explicit_inspection_keeps_mission_path(config, monkeypatch):
    async def scenario():
        ai = AI()
        reply = '누리관 입구를 살펴볼 계획이에요. 지도에서 이 위치가 맞나요?'
        async def model(payload):
            return {'output': [{'type': 'function_call', 'name': 'propose_mission',
                'arguments': json.dumps({'task': 'inspect', 'place_id': 'nuri', 'category': '',
                    'nearest': False, 'question': '누리관 입구 현재 상태 확인', 'reply': reply})}]}
        async def search(*args):
            pytest.fail('Explicit observation must use the physical mission path')
        ai.request = model; monkeypatch.setattr(web, 'answer_question', search)
        result = await ai.interpret('누리관 입구 현재 상태를 분석해줘', list(catalog(config).places.values()))
        assert result['task'] == 'inspect' and result['place_id'] == 'nuri'
        assert result['reply'] == reply
    asyncio.run(scenario())



def test_query_bounds_do_not_reinterpret_korean_subject_or_intent():
    assert web.search_terms('  우리학교  파라다이스카페는 언제 생겼어?  ') == '우리학교 파라다이스카페는 언제 생겼어?'
    assert web.search_terms('부경대학교 파라다이스 카페 개점 개업') == '부경대학교 파라다이스 카페 개점 개업'
    assert len(web.search_terms('가'*400)) == 300


def test_short_gallery_event_title_is_not_dropped_and_outranks_generic_articles(monkeypatch):
    calls=[]
    def provider(query):
        calls.append(query)
        if '"가오픈"' in query:
            return [{'title':'파라다이스 카페 가오픈(2019. 12. 23)','content':'2021.04.13.',
                     'url':'https://www.pknu.ac.kr/main/45?action=view&no=700619'}]
        return [{'title':'파라다이스 카페 내부 사진','content':'부경대학교 파라다이스 카페의 내부를 소개하는 사진 모음입니다.',
                 'url':'https://www.pknu.ac.kr/main/51?action=view&no=1'}]
    monkeypatch.setattr(web,'provider_results',provider)
    rows=web.search_sync('부경대학교 파라다이스 카페 개점 개업',True)
    assert len(calls)<=3 and rows[0]['url'].endswith('700619')
    result=web.render_answer({'supported':True,'answer':'2019년 12월 23일 가오픈한 기록이 있어요.',
        'evidence':[{'source_id':1,'quote':'파라다이스 카페 가오픈(2019. 12. 23)'}]},rows)
    assert result.startswith('2019년 12월 23일 가오픈한 기록이 있어요.') and '700619' in result



def test_explicit_event_title_becomes_structured_evidence_not_a_canned_answer():
    sources=[{'id':1,'title':'달빛 카페 가오픈(2018. 3. 2)','content':'2022.04.13.',
              'url':'https://www.pknu.ac.kr/main/45?action=view&no=1'}]
    assert web.event_date_evidence(sources) == [{'source_id': 1, 'subject': '달빛 카페',
        'event': '가오픈', 'year': 2018, 'month': 3, 'day': 2, 'quote': sources[0]['title']}]
    assert web.event_date_evidence([{**sources[0], 'title': '달빛 카페 가오픈(2018. 2. 30)'}]) == []
    assert web.event_date_evidence([{**sources[0], 'url': 'https://example.org/post'}]) == []


def test_dated_event_answer_still_uses_model_wording_and_verified_event_quote(monkeypatch):
    async def scenario():
        sources = [{'id': 1, 'title': '달빛 카페 가오픈(2018. 3. 2)', 'content': '게시일 2022.04.13.',
                    'url': 'https://www.pknu.ac.kr/main/45?action=view&no=1'}]
        wording = '달빛 카페는 2018년 3월 2일에 가오픈한 기록이 있어요.'
        ai = AI(); seen = []
        async def search(*args): return sources
        async def model(payload):
            seen.append(payload)
            data = json.loads(payload['input'][0]['content'])
            assert data['explicit_event_dates'] == web.event_date_evidence(sources)
            assert data['sources'] == sources
            return response({'supported': True, 'answer': wording,
                             'evidence': [{'source_id': 1, 'quote': sources[0]['title']}]})
        ai.request = model; monkeypatch.setattr(web, 'search', search)
        result = await web.answer_question(ai, '달빛 카페는 언제 생겼어?', '부경대학교 달빛 카페 개점', True)
        assert len(seen) == 1 and result.startswith(wording)
        assert '2022년' not in result and sources[0]['url'] in result
        with pytest.raises(web.SearchAnswerError) as failed:
            web.render_answer({'supported': True, 'answer': '2022년에 가오픈했어요.',
                               'evidence': [{'source_id': 1, 'quote': sources[0]['title']}]}, sources)
        assert failed.value.code == 'unsupported_claim'
    asyncio.run(scenario())


def test_numeric_claims_require_the_actual_quote_not_unquoted_page_numbers():
    sources = [{**SOURCES[0], 'content': SOURCES[0]['content']+' 전화번호는 051입니다.'}]
    with pytest.raises(web.SearchAnswerError) as failed:
        web.render_answer(answer(answer='전화번호는 051이에요.'), sources)
    assert failed.value.code == 'unsupported_claim'


@pytest.mark.parametrize('claim', [
    '이미 확인했어요.', '제가 직접 다녀왔어요.', '사진으로 찍었어요.',
    '사진을 카메라로 담았어요.', '누리관에 도착했어요.', '지금 이동 중이에요.',
    '현장을 촬영했습니다.', 'I have already visited the building.',
])
def test_search_snippets_never_authorize_rover_execution_claims(claim):
    # An otherwise valid address quote must not launder an unrelated claim
    # about a rover action that never happened.
    with pytest.raises(web.SearchAnswerError) as failed:
        web.render_answer(answer(answer=claim), SOURCES)
    assert failed.value.code == 'unsupported_claim'


def test_no_model_is_a_structured_failure_before_search(monkeypatch):
    class DisabledAI:
        enabled = False
        async def request(self, payload): pytest.fail('No model is configured')
    async def search(*args): pytest.fail('No answer model must not trigger a web request')
    monkeypatch.setattr(web, 'search', search)
    async def scenario():
        with pytest.raises(web.SearchAnswerError) as failed:
            await web.answer_question(DisabledAI(), '질문', '검색어')
        assert failed.value.code == 'model_unavailable'
        assert failed.value.as_dict()['notice'] == failed.value.notice
    asyncio.run(scenario())


@pytest.mark.parametrize('failure', ['model_exception', 'invalid_json', 'unsupported', 'empty_answer'])
def test_failed_generation_never_returns_a_canned_assistant_answer(monkeypatch, failure):
    async def scenario():
        ai = AI()
        async def search(*args): return SOURCES
        async def model(payload):
            if failure == 'model_exception': raise RuntimeError('provider secret body')
            if failure == 'invalid_json':
                return {'output': [{'type': 'message', 'content': [{'type': 'output_text', 'text': 'not-json'}]}]}
            if failure == 'unsupported': return response({'supported': False, 'answer': '', 'evidence': []})
            return response(answer(answer=''))
        ai.request = model; monkeypatch.setattr(web, 'search', search)
        with pytest.raises(web.SearchAnswerError) as failed:
            await web.answer_question(ai, '질문', '검색어')
        expected = {'model_exception': 'model_failed', 'invalid_json': 'invalid_answer',
                    'unsupported': 'no_evidence', 'empty_answer': 'invalid_answer'}
        assert failed.value.code == expected[failure]
        assert 'secret' not in failed.value.notice
    asyncio.run(scenario())


def test_model_generation_cancellation_remains_cancellation(monkeypatch):
    async def scenario():
        ai = AI(); started = asyncio.Event()
        async def search(*args): return SOURCES
        async def model(payload):
            started.set()
            await asyncio.Event().wait()
        ai.request = model; monkeypatch.setattr(web, 'search', search)
        task = asyncio.create_task(web.answer_question(ai, '질문', '검색어'))
        await started.wait(); task.cancel()
        with pytest.raises(asyncio.CancelledError): await task
    asyncio.run(scenario())


@pytest.mark.parametrize('failure', ['provider', 'model', 'execution_claim'])
def test_search_failures_are_system_events_without_fixed_assistant_replies(config, monkeypatch, failure):
    from campus_mission.conversation import Conversation
    from campus_mission.manager import Manager
    from test_mission import FakeBridge

    async def scenario():
        ai = AI(); calls = []
        async def model(payload):
            calls.append('intent' if payload.get('tools') else 'answer')
            if payload.get('tools'):
                return {'output': [{'type': 'function_call', 'name': 'propose_mission',
                    'arguments': json.dumps({'task': 'search', 'place_id': '', 'category': '',
                        'nearest': False, 'question': '부경대학교 위치 주소',
                        'reply': '자료를 찾아볼게요.'})}]}
            if failure == 'model': raise RuntimeError('private provider response')
            return response(answer(answer='제가 직접 다녀왔어요.'))
        async def search(*args):
            if failure == 'provider': raise RuntimeError('private provider response')
            return SOURCES
        ai.request = model; monkeypatch.setattr(web, 'search', search)
        manager = Manager(catalog(config), FakeBridge(), ai, config['data_dir'])
        chat = Conversation(manager, None, ai)
        try:
            await chat.submit('부경대 위치를 알려줘', 'web-failure', 'thread'); await chat.task
            messages = chat.history('thread')
            assert not any(m['role'] == 'assistant' for m in messages)
            assert messages[-1]['role'] == 'system'
            code = {'provider': 'search_unavailable', 'model': 'model_failed',
                    'execution_claim': 'unsupported_claim'}[failure]
            if failure == 'provider':
                assert messages[-1]['text'] == web.SearchAnswerError(code).notice
            else:
                assert messages[-1]['text'] == web.SearchAnswerError(code, SOURCES).notice
                assert SOURCES[0]['url'] in messages[-1]['text']
            assert chat.state['phase'] == 'completed'
            assert 'private' not in messages[-1]['text']
            assert calls == {'provider':['intent'], 'model':['intent','answer'],
                             'execution_claim':['intent','answer','answer']}[failure]
            assert not manager.bridge.calls and not manager.history()
        finally:
            await chat.close(); await manager.close()
    asyncio.run(scenario())


def test_verified_evidence_tuple_is_metadata_and_unknown_claims_remain_blocked():
    sources = [{**SOURCES[0], 'title':'캠퍼스 교통 안내'}]
    quote = sources[0]['title']
    def result(text, pair):
        return web.render_answer({'supported':True, 'answer': text+' (evidence: '+json.dumps(pair,ensure_ascii=False)+')',
            'evidence':[{'source_id':sources[0]['id'],'quote':quote}]}, sources)
    assert result('캠퍼스 교통 안내가 있어요.', [quote, 1]).startswith('캠퍼스 교통 안내가 있어요.\n')
    for text, pair in [('버스는 53대예요.',[quote,1]), ('교통 안내예요.',[quote,2])]:
        with pytest.raises(web.SearchAnswerError):
            result(text, pair)


def test_grounded_repair_uses_only_verified_quotes_without_repeating_search(monkeypatch):
    async def scenario():
        ai = AI()
        calls = []
        async def search(query, school):
            calls.append('search')
            return SOURCES
        async def model(payload):
            calls.append('model')
            if len(calls) == 2:
                return response(answer(answer='도로명 주소는 용소로 999입니다.'))
            facts = json.loads(payload['input'])
            assert facts['verified_quotes'] == answer()['evidence']
            return response(answer())
        monkeypatch.setattr(web, 'search', search)
        ai.request = model
        reply = await web.answer_question(ai, '주소 알려줘', '캠퍼스 주소', True)
        assert reply.startswith(answer()['answer']) and '999' not in reply
        assert calls == ['search', 'model', 'model']
    asyncio.run(scenario())
