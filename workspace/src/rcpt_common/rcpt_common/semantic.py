"""Small multilingual route vocabulary shared by NLU and contextual dialogue.

Places and choice families always come from the active map, never from a robot
or simulator preset. These deterministic hints also run before learned NLU.
"""
import re

from .floor_map import normalize


def words(text):
    return ' '.join(re.findall(r'\w+(?:\.\d+)?', normalize(text)))


def contains(text, name):
    text, name = words(text), words(name)
    # Common Basque allative/locative endings; no unrestricted substring match.
    forms = [name]
    if re.search(r'\b(?:eraman|lagundu|joan|nahi|non|nola)\b', text):
        if name.endswith('ak') and len(name)>4:forms.append(name[:-2])
        elif name.endswith('a') and len(name)>3:forms.append(name[:-1])
    return bool(name) and any(re.search(rf'(?<!\w){re.escape(n)}(?:a|ak|ra|era|tara|etara|an|ean|aren|ko)?(?!\w)', text) for n in forms)


def find_name(text, names):
    return next((name for name in sorted(names, key=len, reverse=True) if contains(text, name)), '')


def requested_action(text):
    t = words(text)
    if any(contains(t, p) for p in ('take me', 'bring me', 'escort me', 'lead me', 'walk me',
                                  'llevame', 'acompaname', 'eraman nazazu', 'lagundu', 'joan nahi dut')):
        return 'escort'
    if re.match(r'^(?:por favor )?(?:ve(?:te)?|acercate|dirigete) (?:a|al|hacia|hasta)\b', t):
        return 'escort'
    if re.match(r'^(?:please )?(?:go|head|walk) to\b', t):
        return 'escort'
    if re.search(r'\b(?:quiero|necesito|quisiera|me gustaria) (?:ir|llegar|comer|beber|tomar|un|una|algo)\b', t):
        return 'escort'
    if any(contains(t, p) for p in ('tengo hambre', 'tengo sed', 'i am hungry', 'i am thirsty',
                                  'i want to go', 'i want something', 'i want a coffee',
                                  'gose naiz', 'egarri naiz', 'jan nahi dut', 'edan nahi dut', 'kafe bat nahi dut')):
        return 'escort'
    if any(contains(t, p) for p in ('where', 'directions', 'how do i get', 'how to get',
                                  'donde', 'como llego', 'como ir', 'non', 'nola')):
        return 'directions'
    return None


def bare_escort(text):
    text = re.sub(r'^(?:por favor|please|mesedez) | (?:por favor|please|mesedez)$', '', words(text))
    return text in {'llevame', 'llevame alli', 'acompaname', 'take me', 'take me there',
                           'lead me', 'escort me', 'eraman nazazu', 'eraman nazazu hara', 'lagundu nazazu'}


def other_reference(text):
    return any(contains(text, p) for p in ('otra', 'otro', 'other', 'bestea', 'beste', 'bestera'))


def correction(text):
    return bool(re.match(r'^(?:no|not|instead|rather|ez|mejor)\b', words(text)))


def route_hint(text, place_names, ambiguities):
    """Return only contextual route requests; explicit places use normal NLU."""
    if bare_escort(text):
        return 'clarify_escort', ''
    if find_name(text, place_names):
        return None
    family = find_name(text, ambiguities)
    if family:
        return 'clarify_' + (requested_action(text) or 'directions'), family
    return None
