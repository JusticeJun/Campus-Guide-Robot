"""Loopback-only Ollama adapter with verified model eviction before driving."""
import asyncio
import base64
from contextvars import ContextVar
import http.client
import io
import json
import os
import re
import socket
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from PIL import Image


_active_abort = ContextVar('local_ai_abort', default=None)
_stream_content = ContextVar('local_ai_stream_content', default=None)
_warm_allocation = None


class _RequestAbort:
    """Interrupt a blocking HTTP read, including before response headers arrive."""
    def __init__(self):
        self.lock = threading.Lock()
        self.cancelled = False
        self.socket = None

    def attach(self, connection):
        with self.lock:
            self.socket = connection
            if self.cancelled:
                self._close()
                raise OSError('Local inference canceled')

    def _close(self):
        if self.socket is not None:
            try:
                self.socket.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            self.socket.close()
            self.socket = None

    def cancel(self):
        with self.lock:
            self.cancelled = True
            self._close()


def _interruptible_rpc(parsed, path, body, timeout, abort):
    # Bound connection establishment separately; shutdown interrupts the much
    # longer inference wait. Retain the socket even if HTTPConnection detaches
    # it while reading a Connection: close response.
    connection = http.client.HTTPConnection(parsed.hostname, parsed.port or 80,
                                             timeout=min(timeout, 2))
    try:
        if abort.cancelled:
            raise OSError('Local inference canceled')
        connection.connect()
        abort.attach(connection.sock)
        connection.sock.settimeout(timeout)
        connection.request('POST', parsed.path.rstrip('/') + path,
                           body=json.dumps(body).encode(),
                           headers={'Content-Type': 'application/json', 'Connection': 'close'})
        with connection.getresponse() as response:
            if response.status >= 400:
                raise urllib.error.HTTPError('', response.status, '', {},
                                             io.BytesIO(response.read(8192)))
            if not body.get('stream'):
                return json.load(response)
            content = ''
            thinking_characters = 0
            for line in response:
                if not line.strip():
                    continue
                part = json.loads(line)
                if part.get('error'):
                    raise _server_error(str(part['error']))
                content += part.get('message', {}).get('content', '')
                thinking_characters += len(part.get('message', {}).get('thinking', ''))
                callback = _stream_content.get()
                if callback and part.get('message', {}).get('content'):
                    callback(content)
                if part.get('done'):
                    return {**part, 'thinking_characters': thinking_characters,
                            'message': {**part.get('message', {}), 'content': content}}
            # A disconnected stream must go through the failed inference
            # cleanup before the navigation interlock is released.
            raise RuntimeError('로컬 모델 응답이 완료되지 않았습니다. 요청을 짧게 다시 입력하세요.')
    finally:
        connection.close()


class LocalModelMemoryError(RuntimeError):
    """Model allocation failed; callers may retry with smaller GPU workspace."""


class LocalModelWeightMemoryError(LocalModelMemoryError):
    """CUDA could not allocate the model weight buffer during loading."""


def _server_error(detail, status=None):
    detail = detail.lower()
    if 'context size' in detail or 'context length' in detail:
        return RuntimeError('요청이나 사진이 모델 처리 길이를 초과했습니다. 요청을 짧게 다시 입력하세요.')
    if 'error loading model' in detail and re.search(r'unable to allocate cuda\d+ buffer', detail):
        return LocalModelWeightMemoryError('모델 가중치를 위한 GPU 메모리를 확보하지 못했습니다.')
    if 'out of memory' in detail or 'requires more system memory' in detail:
        return LocalModelMemoryError('로컬 AI 실행 메모리를 확보하지 못했습니다. 사용하지 않는 프로그램을 닫고 다시 요청하세요.')
    return RuntimeError(f'로컬 모델 요청 실패 ({status}). 모델 설치와 campus-ai 서비스를 확인하세요.'
                        if status else '로컬 모델의 응답 생성을 완료하지 못했습니다.')


def _bounded_option(name, default, maximum):
    value = os.environ.get(name, str(default)).strip()
    try:
        parsed = int(value) if re.fullmatch(r'[0-9]+', value) else 0
    except ValueError:
        parsed = 0
    if not 1 <= parsed <= maximum:
        raise ValueError(f'{name}는 1~{maximum} 범위의 정수로 설정해 주세요.')
    return parsed


def model_options(max_output=0):
    layers = int(os.environ.get('CAMPUS_AI_GPU_LAYERS', '99'))
    if layers <= 0:
        raise ValueError('로컬 AI는 GPU 사용이 필요해요. CAMPUS_AI_GPU_LAYERS를 1 이상으로 설정해 주세요.')
    return {'num_ctx': int(os.environ.get('CAMPUS_AI_CONTEXT', '2048')),
            'num_predict': max_output, 'temperature': 0,
            'num_thread': _bounded_option('CAMPUS_AI_THREADS', 2, 6),
            'num_gpu': layers, 'num_batch': _bounded_option('CAMPUS_AI_BATCH', 8, 128),
            'use_mmap': False}


async def _vision_options(model, max_output, require_vision=False):
    # The partial text offload keeps this model's image encoder on CPU.
    # Four CPU threads shorten full-size field reports within the HTTP budget.
    options = model_options(max_output)
    response = await asyncio.to_thread(rpc, '/api/show', {'model': model}, 2)
    if require_vision and 'vision' not in (response.get('capabilities') or ()):
        raise RuntimeError('지정한 로컬 모델의 이미지 입력 지원을 확인하지 못했습니다.')
    info = response.get('model_info', {})
    blocks = info.get(str(info.get('general.architecture'))+'.block_count')
    if not isinstance(blocks, int) or isinstance(blocks, bool) or blocks <= 0:
        raise RuntimeError('사진 모델의 레이어 구성을 확인하지 못해 분석을 시작하지 않았습니다.')
    return {**options, 'num_gpu': min(options['num_gpu'], 4, max(1, blocks//4)),
            'num_batch': 2, 'num_thread': 4}


def dialogue_keep_alive():
    value = os.environ.get('CAMPUS_AI_KEEP_ALIVE', '-1')
    return -1 if value == '-1' else value


async def preload_model(model, thermal=None):
    """Load weights only, using the same GPU/cancel/eviction lifecycle as chat."""
    body = {'model': model, 'messages': [], 'think': False, 'stream': False,
            'keep_alive': dialogue_keep_alive(), 'options': model_options()}
    result, _ = await _gpu_request(body, thermal, keep_warm=True, interactive=True)
    return result


async def _verify_gpu(model, request):
    while True:
        models = (await asyncio.to_thread(rpc, '/api/ps', None, 2)).get('models', [])
        loaded = next((item for item in models if item.get('name', item.get('model')) == model), None)
        if loaded:
            if loaded.get('size_vram', 0) <= 0:
                raise LocalModelMemoryError('GPU에 모델을 올리지 못해 추론을 중단했어요. 메모리를 확보한 뒤 다시 요청해 주세요.')
            return loaded
        if request.done():
            raise RuntimeError('GPU 모델 적재 상태를 확인하지 못했습니다.')
        await asyncio.sleep(.2)


def inference_image(data_url, max_edge=672):
    with Image.open(io.BytesIO(base64.b64decode(data_url.split(',', 1)[1], validate=True))) as image:
        if image.mode == 'RGB':
            # Decode at full resolution before thumbnail() can request a
            # lower-resolution JPEG draft. Keep the original model pixels.
            image.load()
        else:
            image = image.convert('RGB')
        if max_edge == 672:
            image.thumbnail((672, 672))
        else:
            image.thumbnail((max_edge, max_edge), Image.LANCZOS)
        out = io.BytesIO()
        image.save(out, format='JPEG', quality=85)
        return base64.b64encode(out.getvalue()).decode()


def rpc(path, body=None, timeout=180):
    base = os.environ.get('CAMPUS_OLLAMA_URL', 'http://127.0.0.1:11435').rstrip('/')
    parsed = urllib.parse.urlparse(base)
    if parsed.scheme != 'http' or parsed.hostname not in ('127.0.0.1', 'localhost', '::1'):
        raise ValueError('로컬 AI 주소는 Jetson의 loopback HTTP 주소여야 합니다.')
    try:
        abort = _active_abort.get() if path == '/api/chat' else None
        if abort is not None:
            return _interruptible_rpc(parsed, path, body, timeout, abort)
        request = urllib.request.Request(base + path, data=None if body is None else json.dumps(body).encode(),
                                         headers={'Content-Type': 'application/json'})
        with urllib.request.urlopen(request, timeout=timeout) as response:
            return json.load(response)
    except urllib.error.HTTPError as error:
        # Translate known failures without reflecting prompts/server bodies.
        detail = error.read(8192).decode('utf-8', errors='replace').lower()
        raise _server_error(detail, error.code) from None
    except (OSError, TimeoutError, http.client.HTTPException):
        raise RuntimeError('로컬 AI 서버 응답이 없습니다. campus-ai 서비스 상태를 확인하세요.') from None


async def evict_models():
    global _warm_allocation
    _warm_allocation = None
    models = (await asyncio.to_thread(rpc, '/api/ps', None, 10)).get('models', [])
    for model in models:
        await asyncio.to_thread(rpc, '/api/generate', {'model': model['name'], 'keep_alive': 0}, 30)
    for _ in range(50):
        if not (await asyncio.to_thread(rpc, '/api/ps', None, 10)).get('models'):
            return
        await asyncio.sleep(.2)
    raise RuntimeError('AI 모델 메모리 해제를 확인하지 못해 주행 준비를 시작하지 않았습니다.')


async def _chat_attempt(body, thermal=None, keep_warm=False, on_content=None, verify_gpu=False):
    success = False
    cancelled = False
    abort = _RequestAbort()
    loop = asyncio.get_running_loop()
    accepting = True
    def deliver(content):
        if accepting and not abort.cancelled and on_content:
            on_content(content)
    token = _active_abort.set(abort)
    stream_token = _stream_content.set(lambda content: loop.call_soon_threadsafe(deliver, content))
    try:
        operation = asyncio.to_thread(rpc, '/api/chat', body)
        task = asyncio.create_task(thermal.run_inference(operation) if thermal else operation)
    finally:
        _active_abort.reset(token)
        _stream_content.reset(stream_token)
    gpu_check = asyncio.create_task(_verify_gpu(body['model'], task)) if verify_gpu else None
    try:
        if gpu_check:
            done, _ = await asyncio.wait((task, gpu_check), return_when=asyncio.FIRST_COMPLETED)
            if task in done:
                # An allocation failure can finish before /api/ps ever sees a runner.
                task.result()
            if gpu_check in done:
                gpu_check.result()
        result = await asyncio.shield(task)
        if gpu_check:
            result = {**result, '_gpu_resident': await asyncio.shield(gpu_check)}
        success = True
        return result
    except asyncio.CancelledError:
        cancelled = True
        abort.cancel()
        raise
    except Exception:
        if not task.done():
            abort.cancel()
        raise
    finally:
        accepting = False
        async def cleanup():
            # Keep the navigation interlock until both the HTTP worker and
            # server-side model eviction finish. A UI cancel aborts the socket
            # instead of waiting for the model to generate its full response.
            if gpu_check:
                gpu_check.cancel()
                await asyncio.gather(gpu_check, return_exceptions=True)
            await asyncio.gather(task, return_exceptions=True)
            if abort.cancelled or not (success and keep_warm):
                await evict_models()
        pending = asyncio.create_task(cleanup())
        while not pending.done():
            try:
                await asyncio.shield(pending)
            except asyncio.CancelledError:
                cancelled = True
                abort.cancel()
        pending.result()
        if cancelled:
            raise asyncio.CancelledError


def _resident_identity(model):
    return tuple(model.get(key) for key in ('name','digest','size_vram','context_length'))


async def _weight_retry_layers(model, layers, timeout):
    # num_gpu=99 conventionally requests all layers. Reducing 99 to 66 would
    # still load all of a 30-block model. Use this GGUF's real block count.
    try:
        response = await asyncio.to_thread(rpc, '/api/show', {'model':model}, min(2., timeout))
        info = response.get('model_info', {})
        blocks = info.get(str(info.get('general.architecture'))+'.block_count')
        if isinstance(blocks, int) and not isinstance(blocks, bool) and blocks > 0:
            return max(1, min(layers, blocks+1)*2//3)
    except RuntimeError:
        pass
    # Unknown architecture: retain the requested offload rather than guessing
    # at model depth. The bounded smaller-batch retry still applies.
    return layers


async def _gpu_request(body, thermal, *, keep_warm, interactive, on_content=None, progress=None):
    global _warm_allocation
    from .evaluation import active_recorder
    recorder = active_recorder.get()
    model, configured = body['model'], body['options']
    # Only runner-loading options belong in the key; different answers have
    # different num_predict and share the same loaded runner.
    key = (os.environ.get('CAMPUS_OLLAMA_URL'), model, configured['num_gpu'], configured['num_batch'],
           configured['num_ctx'], configured['num_thread'], configured['use_mmap'])
    layers, batch = configured['num_gpu'], configured['num_batch']
    if keep_warm:
        models = (await asyncio.to_thread(rpc, '/api/ps', None, 3)).get('models', [])
        if any(m.get('name') != model for m in models):
            await evict_models()
        elif (_warm_allocation and _warm_allocation[0] == key and
              any(_resident_identity(m) == _warm_allocation[1] for m in models)):
            layers, batch = _warm_allocation[2:]
        else:
            _warm_allocation = None
    else:
        await evict_models()
    deadline = time.monotonic()+float(os.environ.get('CAMPUS_AI_RESPONSE_TIMEOUT', '25'))
    for attempt in range(2):
        options = {**configured, 'num_gpu':layers, 'num_batch':batch}
        if thermal:
            await thermal.wait_ready()
        try:
            operation = _chat_attempt({**body,'options':options}, thermal, keep_warm=keep_warm,
                                      on_content=on_content, verify_gpu=True)
            if interactive:
                result = await asyncio.wait_for(operation, max(.001, deadline-time.monotonic()))
            else:
                result = await operation
        except asyncio.TimeoutError:
            raise RuntimeError('답변 준비가 지연되어 중단했어요. 잠시 후 다시 말씀해 주세요.') from None
        except LocalModelMemoryError as error:
            if attempt:
                raise
            previous_layers, previous_batch = layers, batch
            if isinstance(error, LocalModelWeightMemoryError):
                remaining = max(.001, deadline-time.monotonic()) if interactive else 2.
                layers = await _weight_retry_layers(model, layers, remaining)
            # Keep one effective GPU workspace retry even when starting with
            # a small Jetson batch; never repeat the same failed allocation.
            batch = max(1, min(8, batch//2))
            if (layers,batch)==(previous_layers,previous_batch):
                raise
            if recorder:
                recorder.record('local_model_memory_retry', model=model, requested_gpu_layers=configured['num_gpu'],
                                from_gpu_layers=previous_layers, to_gpu_layers=layers, from_batch=previous_batch,
                                to_batch=batch, reason='weights' if isinstance(error,LocalModelWeightMemoryError) else 'workspace')
            if progress:
                progress('inference', '기기 메모리가 부족해 GPU를 유지하면서 메모리 사용을 줄여 다시 시도하고 있습니다.')
            continue
        resident = result.get('_gpu_resident', {})
        if keep_warm and (layers,batch)!=(configured['num_gpu'],configured['num_batch']) and resident.get('size_vram',0)>0:
            _warm_allocation = key, _resident_identity(resident), layers, batch
        if recorder:
            recorder.record('local_model_allocation', model=model, requested_gpu_layers=configured['num_gpu'],
                            effective_num_gpu=layers, effective_num_batch=batch, size_vram=resident.get('size_vram'))
        return result, options


async def local_request(payload, thermal=None, keep_warm=False, progress=None, on_content=None, interactive=False):
    messages = [{'role': 'system', 'content': payload['instructions']}]
    source = payload['input']
    if isinstance(source, str):
        messages.append({'role': 'user', 'content': source})
    else:
        for message in source:
            parts = message['content']
            if isinstance(parts, str):
                messages.append({'role':message['role'], 'content':parts})
                continue
            messages.append({'role': message['role'],
                'content': '\n'.join(p['text'] for p in parts if p['type'] == 'input_text'),
                'images': [p['image_url'] for p in parts if p['type'] == 'input_image']})
    context_size = int(os.environ.get('CAMPUS_AI_CONTEXT', '2048'))
    max_output = payload.get('_max_tokens', 256 if interactive else 512)
    if interactive and not any(m.get('images') for m in messages):
        # Korean chars cost considerably more tokens than ASCII. Reserve the
        # output and system/current request before retaining recent whole turns;
        # never rely on Ollama silently truncating the identity/instructions.
        def estimate(message):
            content=message['content']
            return 12+sum(.28 if ord(c)<128 else .95 for c in content)
        remaining=context_size-max_output-64-estimate(messages[0])-estimate(messages[-1])
        from .dialogue_history import recent_messages
        messages = [messages[0], *recent_messages(messages[1:-1], remaining, estimate), messages[-1]]
    tool = (payload.get('tools') or [None])[0]
    schema = tool['parameters'] if tool else payload['text']['format']['schema']
    model = payload['model']
    if any(message.get('images') for message in messages):
        preferred = payload.get('_preferred_vision_model')
        if preferred and preferred != model:
            try:
                options = await _vision_options(preferred, max_output, True)
            except RuntimeError:
                options = await _vision_options(model, max_output)
            else:
                model = preferred
        else:
            options = await _vision_options(model, max_output)
        overview = payload.get('_overview_vision') and model=='qwen3.5:2b-q4_K_M'
        if overview:
            options['num_batch'] = min(8,model_options(max_output)['num_batch'])
        for message in messages:
            if message.get('images'):
                message['images'] = [inference_image(url,320) if overview else inference_image(url)
                                     for url in message['images']]
    else:
        options = model_options(max_output)
    # Avoid a large mapped weight working set alongside CUDA allocations on
    # shared Jetson RAM. Bound prompt-processing buffers without reducing
    # context length or changing quantization/model quality.
    body = {'model': model, 'messages': messages, 'format': schema,
            'think': False, 'stream': bool(on_content),
            'keep_alive': dialogue_keep_alive() if keep_warm else '5s',
            'options': options}
    from .evaluation import active_recorder
    recorder = active_recorder.get()
    result, actual_options = await _gpu_request(body, thermal, keep_warm=keep_warm, interactive=interactive,
                                               on_content=on_content, progress=progress)
    if recorder:
        result['thinking_characters'] = result.get('thinking_characters',len(result.get('message',{}).get('thinking','')))
        recorder.record('local_model_raw_response', model=result.get('model', model),
                        options=actual_options, content=result.get('message', {}).get('content'),
                        metrics={k:result.get(k) for k in ('done','done_reason','total_duration',
                            'load_duration','prompt_eval_count','prompt_eval_duration','eval_count','eval_duration','thinking_characters')})
    if not result.get('done') or result.get('done_reason') == 'length':
        raise RuntimeError('로컬 모델 응답이 완료되지 않았습니다. 요청을 짧게 다시 입력하세요.')
    content = result['message']['content']
    json.loads(content)  # Reject malformed output before the mission validator.
    return {'output': [{'type': 'function_call', 'name': tool['name'], 'arguments': content}]
            if tool else [{'type': 'message', 'content': [{'type': 'output_text', 'text': content}]}]}
