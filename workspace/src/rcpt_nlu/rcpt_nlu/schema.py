"""The structured contract between the SLM and the rest of the system."""
from __future__ import annotations

import json
import re
from dataclasses import dataclass

ACTIONS = ('directions', 'escort', 'question', 'greeting', 'remark', 'request', 'abuse', 'unknown_place', 'unclear')
# The fixed rule baseline may request the FSM's existing confirmation. Keep the
# learned backends' schema and label inventory unchanged.
CONFIRM_ACTIONS = ('confirm_directions', 'confirm_escort', 'clarify_directions', 'clarify_escort', 'answer')

# Passed to llama-server as a JSON schema so decoding is grammar-constrained.
INTENT_SCHEMA = {
    'type': 'object',
    'properties': {
        'action': {'type': 'string', 'enum': list(ACTIONS)},
        'destination': {'type': 'string'},
    },
    'required': ['action', 'destination'],
    'additionalProperties': False,
}


@dataclass
class ParsedIntent:
    action: str = 'unclear'
    destination: str = ''
    query: str = ''
    item: str = ''        # generic format only: the thing sought, copied from the words (checked by the safety node)
    valid: bool = False   # False = model output could not be parsed; counts as an NLU failure


def parse_intent_json(raw: str) -> ParsedIntent:
    """Never raises: malformed model output becomes an 'unclear' intent with valid=False."""
    m = re.search(r'\{.*\}', raw or '', re.DOTALL)
    if not m:
        return ParsedIntent()
    try:
        obj = json.loads(m.group(0))
    except json.JSONDecodeError:
        return ParsedIntent()
    if not isinstance(obj, dict):
        return ParsedIntent()
    action = obj.get('action')
    if action not in ACTIONS + CONFIRM_ACTIONS:
        return ParsedIntent()
    dest, query, item = obj.get('destination', ''), obj.get('query', ''), obj.get('item', '')
    if not isinstance(dest, str) or not isinstance(query, str):
        return ParsedIntent()
    item = item.strip() if isinstance(item, str) else ''
    return ParsedIntent(action, dest.strip(), query.strip(), item, valid=True)
