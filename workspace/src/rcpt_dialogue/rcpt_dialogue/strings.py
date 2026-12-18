"""Spoken phrases. The Basque ones still need a native speaker's review.
{place} is the place's name in the language (the map's `names`), {place_to} the "to <place>" form, both built from
the map's article-free Spanish noun + `es_art` and bare Basque noun (place_forms)."""
import re

PHRASES = {
    'en': {
        'greet': "Hi, I'm {name}. I can help you find what you're looking for.",
        'directions': 'To get to {place}: {steps}.',
        'no_route': "Sorry, I couldn't find a route to {place}.",
        'here': "We're at {place}.",
        'guide_start': 'Please follow me to {place}.',
        'guide_resume': "Let's go on to {place}.",
        'guide_done': 'We have arrived at {place}.',
        'guide_fail': "Sorry, I can't take you there right now.",
        'guide_abandoned': "I'm going back to my place.",
        'busy': "Wait a moment, I'm guiding.",
        'stopped': "OK, I'm stopping. Say \"continue\" when you want to go on.",
        'repeat': 'Sorry, could you say that again?',
        'not_understood': "Sorry, I didn't understand.",
        'cant_do': "Sorry, I can't do that.",
        'dont_know': "Sorry, I don't know that.",
        'unknown_place': "Sorry, that's not a place that I know of.",
        'excuse_me': 'Excuse me.',
        'confirm_place': 'Do you mean {place}? Please say yes or no.',
        'confirm_no': 'OK. Where would you like to go?',
        'choose_place': 'Would you like {choices}?',
        'where_go': 'Where would you like to go?',
    },
    'es': {
        'greet': 'Hola, soy {name}. Te ayudo a encontrar lo que buscas.',
        'directions': 'Para llegar {place_to}: {steps}.',
        'no_route': 'Lo siento, no encuentro una ruta {place_to}.',
        'here': 'Aquí está {place}.',
        'guide_start': 'Por favor, sígueme hasta {place}.',
        'guide_resume': 'Seguimos hacia {place}.',
        'guide_done': 'Hemos llegado {place_to}.',
        'guide_fail': 'Lo siento, ahora mismo no puedo acompañarte.',
        'guide_abandoned': 'Vuelvo a mi sitio.',
        'busy': 'Espera un poco, estoy guiando.',
        'stopped': 'Vale, me paro. Di "sigue" cuando quieras continuar.',
        'repeat': 'Perdona, ¿puedes repetirlo?',
        'not_understood': 'Lo siento, no te he entendido.',
        'cant_do': 'Lo siento, no sé hacer eso.',
        'dont_know': 'Lo siento, no lo sé.',
        'unknown_place': 'Lo siento, no conozco ese sitio.',
        'excuse_me': 'Con permiso.',
        'confirm_place': '¿Te refieres a {place}? Di sí o no.',
        'confirm_no': 'Vale. ¿A dónde quieres ir?',
        'choose_place': '¿Prefieres {choices}?',
        'where_go': '¿A dónde quieres ir?',
    },
    'eu': {
        'greet': 'Kaixo, {name} naiz. Bilatzen ari zarena aurkitzen lagunduko dizut.',
        'directions': '{place_to} iristeko: {steps}.',
        'no_route': 'Ez dut biderik aurkitu {place_to} heltzeko.',
        'here': 'Hau {place} da.',
        'guide_start': 'Jarraitu iezadazu {place_to}, mesedez.',
        'guide_resume': '{place_to} goaz.',
        'guide_done': '{place_to} iritsi gara.',
        'guide_fail': 'Barkatu, ezin zaitut gidatu orain.',
        'guide_abandoned': 'Nire lekura bueltatzen naiz.',
        'busy': 'Itxaron pixka bat, mesedez, gidatzen ari naiz.',
        'stopped': 'Bale, gelditzen naiz. Esan "jarraitu" segitu nahi duzunean.',
        'repeat': 'Barkatu, errepika diezadakezu hori, mesedez?',
        'not_understood': 'Barkatu, ez dizut esandakoa ulertu.',
        'cant_do': 'Barkatu, ez dakit hori egiten.',
        'dont_know': 'Barkatu, ez dakit hori.',
        'unknown_place': 'Barkatu, ez dut leku hori ezagutzen.',
        'excuse_me': 'Barkatu.',
        'confirm_place': '{place} esan nahi duzu? Esan bai edo ez, mesedez.',
        'confirm_no': 'Ados. Nora joan nahi duzu?',
        'choose_place': '{choices}: nora joan nahi duzu?',
        'where_go': 'Nora joan nahi duzu?',
    },
}

_STEP_ES = [(r'^Walk ([\d.]+) m$', r'camina \1 metros'), (r'^Turn left$', 'gira a la izquierda'),
            (r'^Turn right$', 'gira a la derecha'), (r'^Turn around$', 'date la vuelta')]
_STEP_EU = [(r'^Walk ([\d.]+) m$', r'\1 metro ibili'), (r'^Turn left$', 'ezkerrera biratu'),
            (r'^Turn right$', 'eskuinera biratu'), (r'^Turn around$', 'buelta eman')]

_STEP_PATTERNS = {'es': _STEP_ES, 'eu': _STEP_EU}

ES_ARTICLES = ('el', 'la', 'los', 'las')


def _es_forms(noun: str, article: str | None) -> tuple[str, str]:
    """"la biblioteca", "a la biblioteca" from biblioteca + la; "el" contracts: "al aula". No article = proper name."""
    if not article:
        return noun, f'a {noun}'
    return f'{article} {noun}', f'al {noun}' if article == 'el' else f'a {article} {noun}'


def _eu_forms(stem: str) -> tuple[str, str]:
    """Definite and allative ("to") singular of a bare Basque noun phrase: liburutegi -> liburutegia, liburutegira;
    gela -> gela, gelara; komun -> komuna, komunera. A final -r may double (lur -> lurra), so maps must not use one."""
    if stem[-1] in 'aeiou':
        return stem if stem.endswith('a') else stem + 'a', stem + 'ra'
    return stem + 'a', stem + 'era'


def place_forms(place: str, names: dict[str, str], lang: str) -> dict[str, str]:
    """{place} and {place_to} from a place's map `names` (en: full phrase, es: noun + `es_art`, eu: bare noun);
    the id itself when it has no name in lang, '' for phrases without a place."""
    name = names.get(lang)
    if lang == 'es' and name:
        place_, to = _es_forms(name, names.get('es_art'))
    elif lang == 'eu' and name:
        place_, to = _eu_forms(name)
    elif name:
        place_, to = name, name   # English templates say "to {place}"
    else:
        place_, to = place, place
    return {'place': place_, 'place_to': to}


def phrase(lang: str, key: str, **kw) -> str:
    table = PHRASES.get(lang) or PHRASES['en']   # unsupported languages fall back to English
    text = table[key].format(**kw)
    return text[:1].upper() + text[1:]           # Basque phrases can start with the place name

def localize_step(step: str, lang: str) -> str:
    for pat, rep in _STEP_PATTERNS.get(lang, []):
        if re.match(pat, step):
            return re.sub(pat, rep, step)
    return step[0].lower() + step[1:]

def join_steps(steps: list[str], lang: str) -> str:
    sep = ', luego ' if lang == 'es' else '; ondoren ' if lang == 'eu' else ', then '
    return sep.join(localize_step(s, lang) for s in steps)
