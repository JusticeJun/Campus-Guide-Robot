#!/usr/bin/env python3
"""Configure the local text-only dialogue model from installed Ollama weights."""
import argparse
import json
import os
import re
import urllib.parse
import urllib.request


GENERATION_PREFIX = '{{- if and (ne .Role "assistant") $last }}<|im_start|>assistant\n'
HISTORY_PREFIX = '{{ else if eq .Role "assistant" }}<|im_start|>assistant\n'
EMPTY_THINK = '<think>\n\n</think>\n\n'
SOURCE = 'qwen3.5:4b-q4_K_M'
ALIAS = 'campus-qwen35-text:4b'
# Official Qwen3.5 4B Q4_K_M GGUF model layer, excluding the vision projector.
TEXT_DIGEST = 'sha256-a9d0a3e1d8c91732a3812becd31f8d4a8ff57414903f226306069f0437e2ac50'


def rpc(base, path, body):
    request = urllib.request.Request(base+path, data=json.dumps(body).encode(),
                                     headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(request, timeout=30) as response:
        return json.load(response)


def source_template(metadata):
    match = re.search(r'^TEMPLATE """(.*?)"""', metadata['modelfile'], re.M | re.S)
    if not match:
        raise RuntimeError('The installed source must expose its complete Go TEMPLATE in /api/show.')
    template = match[1]
    if template.count(GENERATION_PREFIX) != 1:
        raise RuntimeError('Source generation prefix changed; inspect its template before configuring the alias.')
    if '.Tools' not in template or '.ToolCalls' not in template or '<tool_response>' not in template:
        raise RuntimeError('Source template must preserve complete tool round trips.')
    if template.count(HISTORY_PREFIX) != 1:
        raise RuntimeError('Source assistant history branch changed; inspect its template before configuring the alias.')
    # Ollama infers thinking capability from an actual .Thinking history
    # branch, not literal <think> tags. Preserve that field if a caller supplies
    # it; normal application history contains no reasoning content. Matching
    # the source capabilities makes this complete Go template take precedence.
    template = template.replace(HISTORY_PREFIX, HISTORY_PREFIX+
        '{{ if .Thinking }}<think>\n{{ .Thinking }}\n</think>\n\n{{ end }}', 1)
    # Change only the final generation branch. Historical assistant messages
    # retain their original formatting and are never given a new think block.
    return template.replace(GENERATION_PREFIX, GENERATION_PREFIX+EMPTY_THINK, 1)


def weight_digest(metadata):
    match = re.search(r'^FROM .*?(sha256-[0-9a-f]{64})\s*$', metadata['modelfile'], re.M)
    if not match:
        raise RuntimeError('The installed weight identity could not be verified.')
    return match[1]


def configure(base, source, alias, check_only=False):
    parsed = urllib.parse.urlparse(base)
    if parsed.scheme != 'http' or parsed.hostname not in ('127.0.0.1', 'localhost', '::1'):
        raise ValueError('Use the existing loopback HTTP Ollama server.')
    if source == alias:
        raise ValueError('The dialogue alias must have a different name; preserve the source model.')
    if source == SOURCE:
        if not check_only:
            original = rpc(base, '/api/show', {'model': source})
            if weight_digest(original) != TEXT_DIGEST or not original.get('license'):
                raise RuntimeError('Installed source weights or license differ from the verified release.')
            rpc(base, '/api/create', {'model':alias, 'files':{'model.gguf':TEXT_DIGEST.replace('-', ':', 1)},
                'parser':'qwen3.5', 'renderer':'qwen3.5', 'license':original['license'], 'stream':False})
        actual = rpc(base, '/api/show', {'model':alias})
        if (weight_digest(actual) != TEXT_DIGEST or not actual.get('license')
                or actual.get('renderer') != 'qwen3.5' or actual.get('parser') != 'qwen3.5'
                or actual.get('template_source') != 'renderer_parser'
                or 'completion' not in actual.get('capabilities', []) or 'vision' in actual['capabilities']):
            raise RuntimeError('Text-only model identity or native Qwen3.5 prompt configuration differs.')
        return {'model':alias, 'source_model':source, 'weight_digest':TEXT_DIGEST,
                'template_source':actual['template_source'], 'vision_projector':False, 'inference_run':False}
    original = rpc(base, '/api/show', {'model': source})
    expected = source_template(original)
    if not check_only:
        rpc(base, '/api/create', {'model': alias, 'from': source, 'template': expected, 'stream': False})
    actual = rpc(base, '/api/show', {'model': alias})
    if actual.get('template_source') != 'go_template' or actual.get('template') != expected:
        raise RuntimeError('Ollama did not select the explicit dialogue Go template; inference must not use this alias.')
    if weight_digest(actual) != weight_digest(original):
        raise RuntimeError('The alias and source do not have the same installed weight identity.')
    return {'model': alias, 'source_model': source, 'template_source': actual['template_source'],
            'weight_digest': weight_digest(actual), 'same_weights': True,
            'generation_prefix_closes_thinking': True, 'inference_run': False}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default=os.environ.get('CAMPUS_OLLAMA_URL', 'http://127.0.0.1:11435'))
    parser.add_argument('--source', choices=[SOURCE, 'qwen3:4b-instruct'], default=SOURCE)
    parser.add_argument('--alias', help='Defaults to the matching dialogue alias for this source.')
    parser.add_argument('--check-only', action='store_true')
    args = parser.parse_args()
    alias = args.alias or (ALIAS if args.source == SOURCE else 'campus-qwen3-dialogue-fast:4b')
    print(json.dumps(configure(args.url.rstrip('/'), args.source, alias, args.check_only),
                     ensure_ascii=False, indent=2))
