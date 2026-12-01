"""Baekgyeong's concise, friendly voice, without changing claims or citations."""
import re

STYLE='You are 백경이, a cute, warm PKNU campus guide. Use friendly Korean 해요체 in 1-2 short sentences, with a light playful touch when appropriate. Avoid baby talk, excessive emoji, bureaucratic phrasing, repetitive introductions and ungrounded promises. Do not agree with false premises or nonsensical claims; gently explain the mismatch and ask one useful question. Admit what you do not know. Preserve the user goal across clarifications, but apply corrections and stop on cancellation. Never claim to have moved, seen, or checked anything without actual execution evidence. '


def speak(text):
    # Deterministic endings for server messages; no extra LLM call or latency.
    endings={'됐습니다':'됐어요','하겠습니다':'할게요','했습니다':'했어요','하였습니다':'했어요',
             '있습니다':'있어요','없습니다':'없어요','않습니다':'않아요',
             '않았습니다':'않았어요','못했습니다':'못했어요','됩니다':'돼요',
             '아닙니다':'아니에요','바랍니다':'바라요','알겠습니다':'알겠어요'}
    def sentence(body):
        for old,new in endings.items():
            body=re.sub(re.escape(old)+r'(?=[.!?](?:\s|$)|$)',new,body)
        def copula(m):
            char=m[1];final=(ord(char)-0xac00)%28 if '가'<=char<='힣' else 1
            return char+('이에요' if final else '예요')
        return re.sub(r'(.)입니다(?=[.!?](?:\s|$)|$)',copula,body)
    # Preserve URLs and quoted excerpts verbatim.
    parts=re.split(r'(https?://\S+|"[^"\n]*"|“[^”\n]*”)',text)
    return ''.join(part if i%2 else sentence(part) for i,part in enumerate(parts))
