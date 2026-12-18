"""Dialogue state machine. Pure logic, no ROS: the node feeds it events and executes the effects it returns.

The person never converses with the SLM; it only labels what they said. Everything the robot says is a
fixed phrase chosen here (see strings.py).

    idle --guide--> guiding --directions (once per guide)--> paused --pause_s or resume--> guiding
                      |--arrived/failed--> idle                |
                      +--stop--> stopped <---------stop--------+
                                   |--resume--> guiding
                                   +--stop_timeout_s--> idle

conversation_language() is the visitor's language while a conversation is going on (a guide in any state, or within
conversation_s of their last utterance or of arriving), '' otherwise. The ASR keeps to it when an utterance is
ambiguous (short phrases, stop commands); outside a conversation each utterance is detected afresh, so a new visitor
is not held to the previous one's language. The robot's own greeting on presence does not set it.

With `conversation` on (the cloud/server LLM backend, docs/conversation_backend.md), an utterance in IDLE whose label
would only get a fixed phrase (handover_labels) is handed to the conversation node instead (HandOver). During a guide
(guiding, paused or stopped) only guide_handover_labels are ("unclear": often a misheard "para"), with the guide's place,
so the LLM can call its stop/resume tools. Its tool calls come back as ordinary intents with handover=False, as do its
fallbacks (API down: the fixed phrase after all).

confirm_directions / confirm_escort (the LLM's confirm_place, or an escort to a place the visitor never named,
rcpt_conversation.session): in IDLE the robot asks the fixed "Do you mean {place}?" and waits `confirm_s` for a fixed
yes/no (the NLU matches them only while confirming() is True); yes -> the directions or the guide, no -> a fixed
"OK" + question, anything else drops the question and is handled as usual. The LLM can never start a guide to a place
the visitor did not ask for without the visitor's own yes.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class State(str, Enum):
    IDLE = 'idle'          # greets on presence, no SLM involved
    GUIDING = 'guiding'
    PAUSED = 'paused'      # stopped for a moment mid-guide to give directions, resumes by itself
    STOPPED = 'stopped'    # told to stop; waits for "resume" or times out


# Effects: what the node has to do. `key` is a phrase key from strings.py.
@dataclass(frozen=True)
class Say:
    key: str
    lang: str
    place: str = ''


@dataclass(frozen=True)
class GiveDirections:
    place: str
    lang: str


@dataclass(frozen=True)
class StartGuide:
    guide_id: int          # every goal sent gets a new id, so results of cancelled goals can be ignored
    place: str


@dataclass(frozen=True)
class CancelGuide:
    guide_id: int


@dataclass(frozen=True)
class HandOver:
    label: str             # the local label, a hint for the LLM and the fallback if it fails
    text: str
    lang: str
    guide: str = ''        # place of the guide under way (guiding, paused or stopped), '' in idle


Effect = Say | GiveDirections | StartGuide | CancelGuide | HandOver

# NLU action -> what the robot does with it. 'stop'/'resume' come from fixed commands (rcpt_nlu.commands).
KIND = {
    'directions': 'directions', 'escort': 'guide', 'stop': 'stop', 'resume': 'resume',
    'question': 'info', 'greeting': 'greet', 'remark': 'silent', 'request': 'unsupported',
    'unknown_place': 'unknown_place', 'abuse': 'offensive',
    'confirm_directions': 'confirm', 'confirm_escort': 'confirm', 'yes': 'yes', 'no': 'no',
}


@dataclass
class Config:
    default_language: str = 'en'
    greet_cooldown_s: float = 30.0
    pause_s: float = 8.0               # how long a mid-guide stop for directions lasts
    stop_timeout_s: float = 60.0       # stopped without "resume" for this long -> give up the guide
    repeat_window_s: float = 20.0      # a second unclear request within this window -> "didn't understand"
    conversation_s: float = 15.0       # the visitor's language holds this long after they spoke (covers the reply)
    interrupts_per_guide: int = 1
    conversation: bool = False         # hand handover_labels in IDLE to the conversation backend
    handover_labels: tuple[str, ...] = ('greeting', 'unknown_place', 'question', 'request', 'unclear')
    guide_handover_labels: tuple[str, ...] = ('unclear',)   # the same during a guide
    excuse_me_cooldown_s: float = 10.0  # at most one "Con permiso" in this time
    confirm_s: float = 12.0            # how long "Do you mean ...?" waits for yes/no


class DialogueFSM:
    def __init__(self, cfg: Config | None = None):
        self.cfg = cfg or Config()
        self.state = State.IDLE
        self.place = ''                 # destination of the current guide
        self.lang = self.cfg.default_language
        self._guide_id = 0
        self._interrupts_left = 0
        self._deadline = 0.0            # end of the pause (PAUSED) or of the wait (STOPPED)
        self._last_greet: float | None = None
        self._asked_repeat_at: float | None = None
        self._conv_lang = ''
        self._conv_until = float('-inf')
        self._last_excuse: float | None = None
        self._confirm: tuple[str, str, float, str] | None = None   # (directions | escort, place, deadline, language)

    # -- events --------------------------------------------------------------------------------
    def on_presence(self, now: float) -> list[Effect]:
        if self.state is not State.IDLE:
            return []
        if self._last_greet is not None and now - self._last_greet < self.cfg.greet_cooldown_s:
            return []
        self._last_greet = now
        return [Say('greet', self.cfg.default_language)]

    def on_excuse_me(self, now: float) -> list[Effect]:
        """The escort waited for someone who now stands in its way (people_tracker): ask to pass, while guiding only."""
        if self.state is not State.GUIDING:
            return []
        if self._last_excuse is not None and now - self._last_excuse < self.cfg.excuse_me_cooldown_s:
            return []
        self._last_excuse = now
        return [Say('excuse_me', self.lang, self.place)]

    def confirming(self, now: float) -> bool:
        """Waiting for a yes/no to "Do you mean ...?" (the NLU then matches fixed answers)."""
        return self._confirm is not None and now < self._confirm[2]

    def conversation_language(self, now: float) -> str:
        if self.state is not State.IDLE or now < self._conv_until:
            return self._conv_lang
        return ''

    def on_intent(self, action: str, place: str, lang: str, now: float, text: str = '',
                  handover: bool = True, replace: bool = False) -> list[Effect]:
        if lang:   # what the visitor spoke (typed input may carry none)
            self._conv_lang, self._conv_until = lang, now + self.cfg.conversation_s
        lang = lang or self.cfg.default_language
        if replace and action == 'escort' and place != self.place and self.state in (State.GUIDING, State.PAUSED):
            effects = [CancelGuide(self._guide_id)] if self.state is State.GUIDING else []
            self.state = State.STOPPED
            return effects + self._guide(place, lang)
        kind = KIND.get(action, 'unclear')
        label = action if action in KIND else 'unclear'
        idle = self.state is State.IDLE
        pending, self._confirm = (self._confirm if self.confirming(now) else None), None
        if kind in ('yes', 'no'):
            if pending is None:
                return []           # a stray answer (the NLU only sends them while confirming)
            # in the question's language: a bare "sí"/"bai" is too short to tell the language from
            then, place, _, asked_in = pending
            if kind == 'no':
                return [Say('confirm_no', asked_in)]
            return self._directions(place, asked_in, now) if then == 'directions' else self._guide(place, asked_in)
        if kind == 'confirm':
            if not idle:
                return [Say('busy', lang)]
            self._confirm = ('escort' if action == 'confirm_escort' else 'directions', place,
                             now + self.cfg.confirm_s, lang)
            return [Say('confirm_place', lang, place)]
        if handover and self.cfg.conversation and label in (
                self.cfg.handover_labels if idle else self.cfg.guide_handover_labels):
            self._asked_repeat_at = None
            if kind == 'greet':
                self._last_greet = now
            return [HandOver(label, text, lang, '' if idle else self.place)]
        if kind == 'unclear':
            return self._unclear(lang, now)
        self._asked_repeat_at = None
        if kind in ('offensive', 'silent'):
            return []
        if kind == 'greet':
            self._last_greet = now      # they greeted first: presence should not greet them again
            return [Say('greet', lang)]
        if kind == 'info':
            return [Say('dont_know', lang)]
        if kind == 'unsupported':
            return [Say('cant_do', lang)]
        if kind == 'unknown_place':
            return [Say('unknown_place', lang)]
        if kind == 'stop':
            return self._stop(lang, now)
        if kind == 'resume':
            return self._resume()
        if kind == 'directions':
            return self._directions(place, lang, now)
        return self._guide(place, lang)

    def on_guide_finished(self, guide_id: int, success: bool, now: float | None = None) -> list[Effect]:
        if self.state is not State.GUIDING or guide_id != self._guide_id:
            return []   # result of a goal we cancelled (pause/stop) or replaced
        self.state = State.IDLE
        if now is not None:   # "we have arrived": the visitor may answer ("thanks", "and the toilets?")
            self._conv_until = now + self.cfg.conversation_s
        return [Say('guide_done' if success else 'guide_fail', self.lang, self.place)]

    def tick(self, now: float) -> list[Effect]:
        if self.state is State.PAUSED and now >= self._deadline:
            return self._continue()
        if self.state is State.STOPPED and now >= self._deadline:
            self.state = State.IDLE
            return [Say('guide_abandoned', self.lang, self.place)]
        return []

    # -- transitions ---------------------------------------------------------------------------
    def _unclear(self, lang: str, now: float) -> list[Effect]:
        if self._asked_repeat_at is not None and now - self._asked_repeat_at <= self.cfg.repeat_window_s:
            self._asked_repeat_at = None
            return [Say('not_understood', lang)]
        self._asked_repeat_at = now
        return [Say('repeat', lang)]

    def _directions(self, place: str, lang: str, now: float) -> list[Effect]:
        if self.state in (State.IDLE, State.STOPPED):
            return [GiveDirections(place, lang)]
        if self.state is State.GUIDING and self._interrupts_left > 0:
            self._interrupts_left -= 1
            self.state, self._deadline = State.PAUSED, now + self.cfg.pause_s
            return [CancelGuide(self._guide_id), GiveDirections(place, lang)]
        return [Say('busy', lang)]

    def _guide(self, place: str, lang: str) -> list[Effect]:
        if self.state in (State.GUIDING, State.PAUSED):
            return [Say('busy', lang)]
        # From STOPPED the old goal is already cancelled: "take me to X instead" starts a new guide.
        self.place, self.lang = place, lang
        self._interrupts_left = self.cfg.interrupts_per_guide
        return self._send('guide_start')

    def _stop(self, lang: str, now: float) -> list[Effect]:
        if self.state not in (State.GUIDING, State.PAUSED):
            return []
        effects: list[Effect] = [CancelGuide(self._guide_id)] if self.state is State.GUIDING else []
        self.state, self._deadline = State.STOPPED, now + self.cfg.stop_timeout_s
        return effects + [Say('stopped', lang)]

    def _resume(self) -> list[Effect]:
        if self.state not in (State.PAUSED, State.STOPPED):
            return []
        return self._continue()

    def _continue(self) -> list[Effect]:
        return self._send('guide_resume')

    def _send(self, key: str) -> list[Effect]:
        self._guide_id += 1
        self.state = State.GUIDING
        return [Say(key, self.lang, self.place), StartGuide(self._guide_id, self.place)]
