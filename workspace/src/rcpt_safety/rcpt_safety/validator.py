"""Policy applied to every intent before anything acts on it. Pure functions, no ROS."""
from __future__ import annotations

import re
from dataclasses import dataclass

from rcpt_common.floor_map import FloorMap

# 'stop'/'resume' come from fixed commands (rcpt_nlu.commands), not from the SLM.
ALLOWED_ACTIONS = ('directions', 'escort', 'question', 'greeting', 'remark', 'request', 'abuse', 'unknown_place', 'unclear',
                   'stop', 'resume',
                   # the conversation backend's confirm_place: the robot asks "Do you mean {place}?" first; yes/no are
                   # fixed answers from the NLU (rcpt_nlu.commands.match_answer)
                   'confirm_directions', 'confirm_escort', 'yes', 'no',
                   'clarify_directions', 'clarify_escort', 'answer')
_ROUTE = {'directions': 'directions', 'escort': 'escort', 'confirm_directions': 'directions', 'confirm_escort': 'escort'}


@dataclass
class Verdict:
    action: str
    destination: str
    reason: str = ''      # non-empty = the intent was changed (counts towards the hallucination/unsafe rate)
    item: str = ''


def _words(text: str) -> str:
    """Casefolded, punctuation as spaces, single spaces (typed lines keep punctuation, ASR output has none)."""
    return ' '.join(re.sub(r'[^\w.]+|(?<!\d)\.|\.(?!\d)', ' ', text.casefold()).split())


def item_in(item: str, said: str) -> bool:
    """The item is copied from the words (data/validate.py's rule: a casefolded substring), here also ignoring
    punctuation and spacing, and on word boundaries ("tea" is not in "steak"). "9.99" keeps its dot."""
    words, utterance = _words(item), _words(said)
    return bool(words) and re.search(rf'(?<!\w){re.escape(words)}(?!\w)', utterance) is not None


def validate(action: str, destination: str, fm: FloorMap, escort_places: list[str] | None = None,
             item: str = '', said: str = '') -> Verdict:
    """`item`/`said`: the NLU's item and the words it came from. An item that does not occur in them (the model
    invented or "corrected" it) is cleared, with a reason; the action stands, since nothing acts on the item yet."""
    v = _validate(action, destination, fm, escort_places)
    if item and v.action in ('directions', 'escort', 'confirm_directions', 'confirm_escort', 'unknown_place'):
        if item_in(item, said):
            v.item = item
        else:
            v.reason = '; '.join(r for r in (v.reason, f'item {item!r} is not in what was said') if r)
    return v


def _validate(action: str, destination: str, fm: FloorMap, escort_places: list[str] | None) -> Verdict:
    if action not in ALLOWED_ACTIONS:
        return Verdict('request', '', f'action {action!r} is not allowed')
    if action in ('clarify_escort', 'clarify_directions'):
        # A family is a question, never a physical goal. The selected canonical
        # destination must traverse this gate again before the robot can move.
        if not destination:
            return Verdict(action, '')
        group = fm.resolve_group(destination)
        if group is None:
            return Verdict('unknown_place', '', f'unknown destination family {destination!r}')
        return Verdict(action, group)
    if action not in _ROUTE:
        return Verdict(action, '')
    place = fm.resolve(destination)
    if place is None:
        return Verdict('unknown_place', '', f'unknown destination {destination!r}')
    if _ROUTE[action] == 'escort' and escort_places:
        allowed = {fm.resolve(p) for p in escort_places}
        if place not in allowed:
            downgraded = 'confirm_directions' if action == 'confirm_escort' else 'directions'
            return Verdict(downgraded, place, f'escorting to {place} is outside the supervised route')
    return Verdict(action, place)
