"""Semantic turns through the real rule parser, safety gate and dialogue FSM."""
import json
from pathlib import Path

import pytest

from rcpt_common.floor_map import load_floor_map
from rcpt_dialogue.context import DestinationContext, Question, Resolution
from rcpt_dialogue.fsm import DialogueFSM, StartGuide, CancelGuide, GiveDirections
from rcpt_nlu.backends import RuleBackend
from rcpt_nlu.commands import match_answer, match_command
from rcpt_safety.validator import validate

ROOT = Path(__file__).resolve().parents[3]
HALL = ROOT/'environments/hall_mu/navigation/places.yaml'
UNIVERSITY = ROOT/'src/rcpt_bringup/maps/g1_mainfloor.yaml'


class Conversation:
    def __init__(self, path=HALL, allowed=None):
        self.floor = load_floor_map(path)
        self.context = DestinationContext(self.floor)
        self.fsm = DialogueFSM()
        self.rule = RuleBackend(self.floor.ambiguities)
        self.now = 0
        self.allowed = allowed

    def say(self, text, lang='es', pose=None, model_intent=None):
        self.now += 1
        control = match_command(text)
        answer = match_answer(text) if self.context.active(self.now) else None
        raw = model_intent or json.loads(self.rule.infer(text,list(self.floor.aliases)))
        if self.context.active(self.now) and raw['action']!='abuse' and not control and not answer:
            raw={'action':'answer','destination':''}
        if control or answer:raw={'action':control or answer,'destination':''}
        checked = validate(raw['action'],raw['destination'],self.floor,self.allowed)
        result = self.context.handle(checked.action,checked.destination,text,lang,self.now,pose)
        if isinstance(result,Question):return result
        replace=False
        if isinstance(result,Resolution):
            checked=validate(result.action,result.place,self.floor,self.allowed)
            lang=result.lang;replace=result.correction
        effects=self.fsm.on_intent(checked.action,checked.destination,lang,self.now,text,handover=False,replace=replace)
        if any(isinstance(e,(StartGuide,GiveDirections)) for e in effects):
            self.context.remember(checked.destination,checked.action,self.now)
        return effects

    def arrived(self):
        self.fsm.on_guide_finished(self.fsm._guide_id,True,self.now)
        self.context.arrived(self.fsm.place,self.now)


def goal(effects):
    return next(e.place for e in effects if isinstance(e,StartGuide))


@pytest.mark.parametrize('lang,need,cafe,machines',[
    ('es','Tengo hambre.','A la cafetería.','A las máquinas.'),
    ('en','I am hungry.','The cafeteria.','The machines.'),
    ('eu','Gose naiz.','Kafetegira.','Makinetara.'),
])
def test_food_choice_keeps_escort_in_all_languages(lang,need,cafe,machines):
    for reply,expected in [(cafe,'cafeteria'),(machines,'vending_machines')]:
        c=Conversation();question=c.say(need,lang)
        assert isinstance(question,Question) and question.lang==lang
        assert goal(c.say(reply,lang))==expected


@pytest.mark.parametrize('lang,utterance,reply,expected',[
    ('es','Llévame a la entrada.','A la del parking.','parking_entrance'),
    ('es','Llévame a la entrada.','No, a la del parking.','parking_entrance'),
    ('es','Llévame a la entrada.','Sí, a la principal.','main_entrance'),
    ('en','Take me to the entrance.','No, the parking one.','parking_entrance'),
    ('en','Take me to the entrance.','Yes, the main one.','main_entrance'),
    ('eu','Eraman nazazu sarrerara.','Ez, aparkalekukora.','parking_entrance'),
    ('eu','Eraman nazazu sarrerara.','Bai, nagusira.','main_entrance'),
])
def test_entrance_choice(lang,utterance,reply,expected):
    c=Conversation();assert isinstance(c.say(utterance,lang),Question)
    assert goal(c.say(reply,lang))==expected


@pytest.mark.parametrize('lang,text',[
    ('es','Llévame a la otra entrada.'),('en','Take me to the other entrance.'),
    ('eu','Eraman nazazu beste sarrerara.'),
])
@pytest.mark.parametrize('at,other',[('main_entrance','parking_entrance'),('parking_entrance','main_entrance')])
def test_other_uses_actual_position_even_with_no_history(lang,text,at,other):
    c=Conversation();assert goal(c.say(text,lang,pose=c.floor.poses[at]))==other


def test_other_without_a_reference_asks_and_does_not_move():
    c=Conversation();assert isinstance(c.say('Llévame a la otra entrada.',pose=(17.8,8.3)),Question)
    assert isinstance(c.say('No, la otra.'),Question)
    assert c.fsm.place==''


def test_no_other_after_an_offer_or_a_known_destination():
    c=Conversation()
    c.say('Entrada',model_intent={'action':'confirm_escort','destination':'main_entrance'})
    assert goal(c.say('No, la otra.'))=='parking_entrance'
    c.arrived();assert goal(c.say('No, la otra.'))=='main_entrance'


def test_elliptic_correction_rejects_the_proposal_not_the_current_location():
    c=Conversation();c.say('Llévame a la entrada principal.')
    # Standing near parking does not turn "No, the other one" into a request
    # for the same principal entrance that the visitor has just rejected.
    assert goal(c.say('No, la otra.',pose=c.floor.poses['parking_entrance']))=='parking_entrance'


@pytest.mark.parametrize('lang,utterance,followup',[
    ('es','¿Dónde está la cafetería?','Llévame.'),
    ('en','Where is the cafeteria?','Take me there.'),
    ('eu','Kafetegia non dago?','Eraman nazazu hara.'),
])
def test_destination_recall_after_directions(lang,utterance,followup):
    c=Conversation();assert GiveDirections('cafeteria',lang) in c.say(utterance,lang)
    assert goal(c.say(followup,lang))=='cafeteria'


def test_expired_history_unknown_place_and_stop_never_reuse_old_goal():
    c=Conversation();c.say('¿Dónde está la cafetería?');c.now=200
    assert isinstance(c.say('Llévame.'),Question)
    assert isinstance(c.say('Llévame al laboratorio de química.'),Question)
    assert c.fsm.place==''
    c.say('Llévame a la entrada.');c.say('para')
    assert not any(isinstance(e,StartGuide) for e in c.say('Sí.'))


def test_explicit_correction_cancels_the_old_guide_after_safety():
    c=Conversation();assert goal(c.say('Llévame a la entrada principal.'))=='main_entrance'
    effects=c.say('No, a la del parking.')
    assert CancelGuide(1) in effects and goal(effects)=='parking_entrance'


def test_context_resolution_traverses_safety_again():
    c=Conversation(allowed=['reception'])
    c.say('Llévame a la entrada.')
    effects=c.say('A la del parking.')
    assert not any(isinstance(e,StartGuide) for e in effects)
    assert GiveDirections('parking_entrance','es') in effects


@pytest.mark.parametrize('lang,utterance',[
    ('es','Llévame al baño.'),('en','Take me to the toilets.'),('eu','Eraman nazazu komunera.'),
])
def test_university_uses_its_own_ids_and_can_recall_them(lang,utterance):
    c=Conversation(UNIVERSITY);assert goal(c.say(utterance,lang))=='toilets'
    c.arrived();assert goal(c.say({'es':'Llévame.','en':'Take me there.','eu':'Eraman nazazu hara.'}[lang],lang))=='toilets'


def test_existing_llm_canonical_intents_still_use_the_same_context_and_gate():
    c=Conversation();c.say('Llévame a la entrada.')
    # A one-turn model may label a short selection as directions. The original
    # action survives; this is a contract test, not an LLM inference claim.
    out=c.say('Sí, a la entrada principal.',model_intent={'action':'directions','destination':'main_entrance'})
    assert goal(out)=='main_entrance'


def test_contextual_correction_is_not_lost_when_a_one_turn_model_says_remark():
    c=Conversation();c.say('Llévame a la entrada principal.');c.arrived()
    out=c.say('No, la otra.',model_intent={'action':'remark','destination':''})
    assert goal(out)=='parking_entrance'


@pytest.mark.parametrize('lang,utterance,expected',[
    ('es','Llévame a la cafetería.','cafeteria'),('en','Take me to the cafeteria.','cafeteria'),
    ('eu','Eraman nazazu kafetegira.','cafeteria'),
    ('es','Llévame a las máquinas expendedoras.','vending_machines'),
    ('en','Take me to the vending machines.','vending_machines'),
    ('eu','Eraman nazazu salmenta-makinetara.','vending_machines'),
])
def test_explicit_food_requests_do_not_ask(lang,utterance,expected):
    assert goal(Conversation().say(utterance,lang))==expected


def test_directions_stay_directions_and_an_explicit_action_can_change_them():
    c=Conversation();assert isinstance(c.say('Where is the entrance?','en'),Question)
    assert GiveDirections('parking_entrance','en') in c.say('The parking one.','en')
    c=Conversation();c.say('Llévame a la entrada.')
    assert GiveDirections('main_entrance','es') in c.say('¿Dónde está la entrada principal?')


def test_yes_to_two_choices_does_not_pick_a_default():
    c=Conversation();c.say('Llévame a la entrada.')
    assert isinstance(c.say('Sí.'),Question)
    assert isinstance(c.say('No.'),Question)
    assert c.fsm.place==''


def test_invalid_family_is_rejected_by_safety():
    c=Conversation()
    checked=validate('clarify_escort','unknown_family',c.floor)
    assert checked.action=='unknown_place'
