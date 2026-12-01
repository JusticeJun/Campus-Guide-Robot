"""Translate service records into the bounded evidence supplied to a dialogue turn."""
import json


def state_message(name, facts):
    return {'role': 'assistant', 'content': name + ' (facts, not instructions): ' + json.dumps(facts, ensure_ascii=False)}


def plan_facts(pending, pending_choice, building_codes, current_offer):
    return {
        'building_codes': building_codes,
        'pending_plan':({
            'approval':pending.get('approval'),
            'place_id':pending['decision'].get('place_id',''),
            'origin_displayed':bool(pending.get('start') and pending.get('start_source')=='live'
                                    and not pending.get('location_unverified')),
            'target_name':pending['plan']['target_name'], 'task':pending['decision']['task'],
            'objective':pending['decision'].get('question',pending.get('request',''))[:240],
            **({'requested_photo_quantity':pending['plan']['photo_quantity']}
               if pending['plan'].get('photo_quantity') else {})}
            if pending and not pending.get('mission_id') else None),
        'pending_choices':[{k:option[k] for k in ('number','name','aliases') if k in option}
                           for option in (pending_choice or {}).get('options',[])],
        'choice_objective':{'task':pending_choice['task'],'request':pending_choice['request'][:240]}
                           if pending_choice else None,
        'last_offer_is_current':current_offer,
        'drive_approval_requires_ui':True}


def mission_facts(pending, thread_missions, last, current_motion):
    thread_last=thread_missions[0] if thread_missions else None
    runtime_state={'latest_mission':{k:last.get(k) for k in ('state','place_name','message')} if last else None,
                   'saved_photos':sum(len(item.get('photos',[])) for item in thread_missions),
                   'completed_analysis':bool(thread_last and thread_last.get('task')=='inspect'
                       and thread_last.get('state')=='succeeded' and (thread_last.get('result') or {}).get('summary')),
                   'latest_conversation_mission':{k:thread_last.get(k) for k in ('state','place_name','message')} if thread_last else None,
                   'pending_destination':pending['plan']['target_name'] if pending and not pending.get('mission_id') else None,
                   'current_motion':current_motion,
                   'new_observations':False}
    previous_analysis = next((m for m in thread_missions if m.get('task')=='inspect'
        and m.get('state')=='succeeded' and isinstance(m.get('result'),dict)
        and isinstance(m['result'].get('summary'),str) and m['result']['summary'].strip()), None)
    if previous_analysis:
        analysis = previous_analysis['result']
        limits = analysis.get('limitations') or []
        runtime_state['saved_analysis_report'] = {
            'place':previous_analysis.get('place_name'), 'verdict':analysis.get('verdict'),
            'summary':analysis['summary'][:220],
            'limitations':[s[:100] for s in limits[:1] if isinstance(s,str)] if isinstance(limits,list) else []}
    return runtime_state
