"""Map-driven destination clarification, before the existing guide FSM.

A resolution is an intent, not permission to move. The ROS shell sends it back
through safety; only the checked result can reach the original Escort action.
"""
from dataclasses import dataclass
import math

from rcpt_common.semantic import bare_escort, correction, find_name, other_reference, requested_action, route_hint
from .strings import phrase, place_forms


@dataclass(frozen=True)
class Question:
    text: str
    lang: str


@dataclass(frozen=True)
class Resolution:
    action: str
    place: str
    lang: str
    correction: bool = False


@dataclass
class Pending:
    action: str
    members: tuple[str, ...]
    group: str
    deadline: float
    lang: str
    offered: str = ''


class DestinationContext:
    def __init__(self, floor, *, answer_s=30., history_s=120.):
        self.floor = floor
        self.answer_s, self.history_s = answer_s, history_s
        self.pending = None
        self.last = None  # canonical place, action, timestamp; set only after safety

    def active(self, now):
        if self.pending is not None and now >= self.pending.deadline:
            self.pending = None
        return self.pending is not None

    def remember(self, place, action, now):
        if place in self.floor.places and action in ('escort', 'directions'):
            self.last = (place, action, now)

    def arrived(self, place, now):
        self.remember(place, 'escort', now)

    def _recent(self, now):
        return self.last if self.last is not None and now-self.last[2] <= self.history_s else None

    def _group(self, place):
        return next((gid for gid, spec in self.floor.semantic_groups.items() if place in spec['members']), '')

    def _ask(self, pending):
        self.pending = pending
        lang = pending.lang
        if pending.offered:
            forms = place_forms(pending.offered, self.floor.names.get(pending.offered, {}), lang)
            return Question(phrase(lang, 'confirm_place', **forms), lang)
        spec = self.floor.semantic_groups.get(pending.group, {})
        text = spec.get('questions', {}).get(lang)
        if text:
            return Question(text, lang)
        if pending.group:
            names = [place_forms(p, self.floor.names.get(p, {}), lang)['place'] for p in pending.members]
            sep = ' o ' if lang == 'es' else ' ala ' if lang == 'eu' else ' or '
            return Question(phrase(lang, 'choose_place', choices=sep.join(names)), lang)
        return Question(phrase(lang, 'where_go'), lang)

    def _choose(self, action, place, lang, *, changed=False):
        self.pending = None
        return Resolution(action, place, lang, changed)

    def _anchor(self, members, group, now, pose):
        spec = self.floor.semantic_groups.get(group, {})
        radius = float(spec.get('arrival_radius_m', 1.0))
        if pose is not None:
            nearby = []
            for place in members:
                targets = self.floor.candidates.get(place, {place:self.floor.poses.get(place)})
                if any(p is not None and math.dist(pose[:2], p[:2]) <= radius for p in targets.values()):
                    nearby.append(place)
            if len(nearby) == 1:
                return nearby[0]
            if len(nearby) > 1:
                return ''
        recent = self._recent(now)
        return recent[0] if recent is not None and recent[0] in members else ''

    def handle(self, action, destination, text, lang, now, pose=None):
        self.active(now)
        if action in ('stop', 'abuse'):
            self.pending = None
            return None
        if action == 'resume' or (action in ('greeting', 'remark')
                                 and not (self.pending or correction(text))):
            return None
        lang = lang if lang in ('es', 'en', 'eu') else (self.pending.lang if self.pending else 'en')
        if action in ('confirm_escort', 'confirm_directions'):
            place = self.floor.resolve(destination)
            if place is None:
                return None
            group = self._group(place)
            members = tuple(self.floor.semantic_groups[group]['members']) if group else (place,)
            return self._ask(Pending(action.removeprefix('confirm_'), members, group,
                                     now+self.answer_s, lang, place))

        hint = route_hint(text, list(self.floor.aliases), self.floor.ambiguities)
        if hint and action not in ('answer', 'yes', 'no'):
            action, destination = hint
        group = self.floor.resolve_group(destination) or ''
        if action in ('clarify_escort', 'clarify_directions'):
            then = action.removeprefix('clarify_')
            if not group:
                recent = self._recent(now)
                if recent is not None and bare_escort(text):
                    return self._choose(then, recent[0], lang)
                return self._ask(Pending(then, tuple(self.floor.places), '', now+self.answer_s, lang))
            members = tuple(self.floor.semantic_groups[group]['members'])
            if other_reference(text):
                anchor = self._anchor(members, group, now, pose)
                alternatives = [p for p in members if p != anchor]
                if anchor and len(alternatives) == 1:
                    return self._choose(then, alternatives[0], lang, changed=True)
            return self._ask(Pending(then, members, group, now+self.answer_s, lang))

        pending = self.pending
        if pending is not None:
            explicit = find_name(text, self.floor.aliases)
            selected = self.floor.resolve(explicit)
            if selected is None:
                aliases = {a:p for a,p in self.floor.selection_aliases.items() if p in pending.members}
                selected = aliases.get(find_name(text, aliases))
            if selected:
                return self._choose(requested_action(text) or pending.action, selected, lang,
                                    changed=correction(text))
            if other_reference(text):
                anchor = pending.offered or self._anchor(pending.members, pending.group, now, pose)
                alternatives = [p for p in pending.members if p != anchor]
                if anchor and len(alternatives) == 1:
                    return self._choose(pending.action, alternatives[0], lang, changed=True)
            if action == 'yes' and pending.offered:
                return self._choose(pending.action, pending.offered, pending.lang)
            if action == 'no' and pending.offered:
                remaining = tuple(p for p in pending.members if p != pending.offered)
                if not remaining:
                    self.pending = None
                    return Question(phrase(pending.lang, 'confirm_no'), pending.lang)
                pending.members, pending.offered = remaining, remaining[0] if len(remaining)==1 else ''
            elif requested_action(text) and not hint and not other_reference(text) and not bare_escort(text):
                # A new unknown named destination must never reuse the old one.
                self.pending = None
                return Question(phrase(lang, 'unknown_place'), lang)
            pending.deadline = now+self.answer_s
            return self._ask(pending)

        if correction(text):
            recent = self._recent(now)
            if recent is not None:
                family = self._group(recent[0])
                aliases = dict(self.floor.aliases)
                if family:
                    aliases.update({a:p for a,p in self.floor.selection_aliases.items()
                                    if p in self.floor.semantic_groups[family]['members']})
                selected = self.floor.resolve(find_name(text, self.floor.aliases)) or aliases.get(find_name(text, aliases))
                if selected:
                    return self._choose(requested_action(text) or recent[1], selected, lang, changed=True)
                if other_reference(text) and family:
                    members = tuple(self.floor.semantic_groups[family]['members'])
                    # A correction rejects the destination just discussed. A
                    # fresh "take me to the other entrance" uses pose instead.
                    anchor = recent[0]
                    alternatives = [p for p in members if p != anchor]
                    if anchor and len(alternatives)==1:
                        return self._choose(recent[1], alternatives[0], lang, changed=True)
        if action in ('answer', 'yes', 'no'):
            return Question(phrase(lang, 'where_go'), lang)
        return None
