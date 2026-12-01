"""Fit recent user requests and their replies into the local text model's context."""


def recent_messages(messages, budget, cost, limit=12):
    """Prefer a recent request to its long reply; never cross a discarded turn."""
    retained = []
    end = len(messages)
    while end and len(retained) < limit:
        start = end - 1
        while start and messages[start]['role'] != 'user':
            start -= 1
        turn = messages[start:end]
        if len(turn) + len(retained) <= limit:
            turn_cost = sum(map(cost, turn))
            if turn_cost <= budget:
                retained = turn + retained
                budget -= turn_cost
                end = start
                continue
        # Keeping a reply alone can make “거기” refer to an older destination.
        if turn[0]['role'] == 'user' and cost(turn[0]) <= budget:
            retained.insert(0, turn[0])
        break
    return retained
