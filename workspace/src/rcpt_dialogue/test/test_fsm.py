from rcpt_dialogue.fsm import CancelGuide, Config, DialogueFSM, GiveDirections, HandOver, Say, StartGuide, State


def fsm(**kw):
    return DialogueFSM(Config(default_language='es', **kw))


def guiding(**kw):
    f = fsm(**kw)
    f.on_intent('escort', 'library', 'es', 0.0)
    return f


def test_presence_greets_only_when_idle_and_after_cooldown():
    f = fsm(greet_cooldown_s=30)
    assert f.on_presence(0) == [Say('greet', 'es')]
    assert f.on_presence(10) == []
    assert f.on_presence(31) == [Say('greet', 'es')]
    f.on_intent('escort', 'library', 'es', 40)
    assert f.on_presence(100) == []


def test_directions_when_idle_stay_idle():
    f = fsm()
    assert f.on_intent('directions', 'library', 'en', 0) == [GiveDirections('library', 'en')]
    assert f.state is State.IDLE


def test_guide_starts_and_arrival_returns_to_idle():
    f = fsm()
    assert f.on_intent('escort', 'library', 'es', 0) == [Say('guide_start', 'es', 'library'), StartGuide(1, 'library')]
    assert f.state is State.GUIDING
    assert f.on_guide_finished(1, True) == [Say('guide_done', 'es', 'library')]
    assert f.state is State.IDLE


def test_guide_failure_is_announced():
    f = guiding()
    assert f.on_guide_finished(1, False) == [Say('guide_fail', 'es', 'library')]
    assert f.state is State.IDLE


def test_one_directions_interrupt_per_guide_then_busy():
    f = guiding(pause_s=8)
    assert f.on_intent('directions', 'toilets', 'en', 1) == [CancelGuide(1), GiveDirections('toilets', 'en')]
    assert f.state is State.PAUSED
    assert f.on_intent('directions', 'cafeteria', 'en', 2) == [Say('busy', 'en')]
    assert f.tick(5) == []
    assert f.tick(9) == [Say('guide_resume', 'es', 'library'), StartGuide(2, 'library')]
    assert f.state is State.GUIDING
    assert f.on_intent('directions', 'cafeteria', 'en', 10) == [Say('busy', 'en')]
    assert f.state is State.GUIDING


def test_interrupt_budget_resets_with_a_new_guide():
    f = guiding()
    f.on_intent('directions', 'toilets', 'es', 1)
    f.on_intent('resume', '', 'es', 2)
    f.on_guide_finished(2, True)
    f.on_intent('escort', 'cafeteria', 'es', 3)
    assert f.on_intent('directions', 'toilets', 'es', 4)[0] == CancelGuide(3)


def test_new_guide_while_guiding_is_busy():
    f = guiding()
    assert f.on_intent('escort', 'cafeteria', 'es', 1) == [Say('busy', 'es')]
    assert f.place == 'library'


def test_stop_and_resume():
    f = guiding()
    assert f.on_intent('stop', '', 'es', 1) == [CancelGuide(1), Say('stopped', 'es')]
    assert f.state is State.STOPPED
    assert f.on_intent('resume', '', 'es', 5) == [Say('guide_resume', 'es', 'library'), StartGuide(2, 'library')]
    assert f.state is State.GUIDING


def test_stop_during_pause_does_not_cancel_twice():
    f = guiding()
    f.on_intent('directions', 'toilets', 'es', 1)
    assert f.on_intent('stop', '', 'es', 2) == [Say('stopped', 'es')]
    assert f.tick(10) == []   # the pause deadline no longer resumes the guide
    assert f.state is State.STOPPED


def test_resume_cuts_a_pause_short():
    f = guiding(pause_s=8)
    f.on_intent('directions', 'toilets', 'es', 1)
    assert f.on_intent('resume', '', 'es', 2) == [Say('guide_resume', 'es', 'library'), StartGuide(2, 'library')]


def test_stopped_times_out_to_idle():
    f = guiding(stop_timeout_s=60)
    f.on_intent('stop', '', 'es', 1)
    assert f.tick(30) == []
    assert f.tick(62) == [Say('guide_abandoned', 'es', 'library')]
    assert f.state is State.IDLE


def test_stopped_accepts_a_new_destination():
    f = guiding()
    f.on_intent('stop', '', 'es', 1)
    assert f.on_intent('escort', 'cafeteria', 'es', 2) == [Say('guide_start', 'es', 'cafeteria'),
                                                         StartGuide(2, 'cafeteria')]


def test_stop_and_resume_are_ignored_when_they_mean_nothing():
    f = fsm()
    assert f.on_intent('stop', '', 'es', 0) == []
    assert f.on_intent('resume', '', 'es', 0) == []
    g = guiding()
    assert g.on_intent('resume', '', 'es', 1) == []


def test_results_of_cancelled_goals_are_ignored():
    f = guiding()
    f.on_intent('stop', '', 'es', 1)
    f.on_intent('resume', '', 'es', 2)
    assert f.on_guide_finished(1, False) == []
    assert f.state is State.GUIDING


def test_ask_to_repeat_once_then_give_up():
    f = fsm(repeat_window_s=20)
    assert f.on_intent('unclear', '', 'es', 0) == [Say('repeat', 'es')]
    assert f.on_intent('unclear', '', 'es', 5) == [Say('not_understood', 'es')]
    assert f.on_intent('unclear', '', 'es', 6) == [Say('repeat', 'es')]


def test_repeat_request_expires_and_resets_on_understood_input():
    f = fsm(repeat_window_s=20)
    f.on_intent('unclear', '', 'es', 0)
    assert f.on_intent('unclear', '', 'es', 30) == [Say('repeat', 'es')]
    f.on_intent('question', '', 'es', 31)
    assert f.on_intent('unclear', '', 'es', 32) == [Say('repeat', 'es')]


def test_fixed_replies_and_silence():
    f = fsm()
    assert f.on_intent('question', '', 'en', 0) == [Say('dont_know', 'en')]
    assert f.on_intent('request', '', 'en', 0) == [Say('cant_do', 'en')]
    assert f.on_intent('abuse', '', 'en', 0) == []
    assert f.on_intent('remark', '', 'en', 0) == []
    assert f.on_intent('unknown_place', '', 'es', 0) == [Say('unknown_place', 'es')]
    assert f.on_intent('greeting', '', 'eu', 0) == [Say('greet', 'eu')]
    assert f.on_intent('open_door', '', 'en', 0) == [Say('repeat', 'en')]


def test_spoken_greeting_counts_for_presence_cooldown():
    f = fsm(greet_cooldown_s=30)
    assert f.on_intent('greeting', '', 'en', 0) == [Say('greet', 'en')]
    assert f.on_presence(10) == []


def test_missing_language_uses_default():
    assert fsm().on_intent('question', '', '', 0) == [Say('dont_know', 'es')]


def test_conversation_language_follows_the_visitor_and_expires():
    f = fsm(conversation_s=15)
    assert f.conversation_language(0) == ''
    f.on_presence(0)                        # the robot's own greeting sets no language
    assert f.conversation_language(1) == ''
    f.on_intent('directions', 'library', 'eu', 10)
    assert f.conversation_language(24) == 'eu'
    assert f.conversation_language(26) == ''
    f.on_intent('remark', '', 'es', 30)     # silent replies keep the conversation going too
    assert f.conversation_language(40) == 'es'
    f.on_intent('unclear', '', '', 41)      # typed input without a language changes nothing
    assert f.conversation_language(44) == 'es'


def test_conversation_language_holds_for_the_whole_guide_and_after_arrival():
    f = fsm(conversation_s=15)
    f.on_intent('escort', 'library', 'eu', 0)
    assert f.conversation_language(100) == 'eu'
    f.on_intent('stop', '', 'eu', 101)
    assert f.conversation_language(150) == 'eu'          # stopped, waiting for "jarraitu"
    f.on_intent('resume', '', 'eu', 151)
    f.on_guide_finished(2, True, now=200)
    assert f.conversation_language(214) == 'eu'
    assert f.conversation_language(216) == ''


def test_conversation_off_keeps_fixed_phrases():
    assert fsm().on_intent('question', '', 'es', 0, text='¿qué hora es?') == [Say('dont_know', 'es')]


def test_conversation_hands_over_fixed_phrase_labels_in_idle():
    f = fsm(conversation=True)
    assert f.on_intent('question', '', 'es', 0, text='¿qué hora es?') == [HandOver('question', '¿qué hora es?', 'es')]
    assert f.on_intent('garbage', '', 'eu', 1, text='zzz') == [HandOver('unclear', 'zzz', 'eu')]
    assert f.on_intent('remark', '', 'es', 2, text='gracias') == []
    assert f.on_intent('abuse', '', 'es', 3, text='tonto') == []
    assert f.on_intent('directions', 'library', 'es', 4) == [GiveDirections('library', 'es')]
    assert f.state is State.IDLE


def test_conversation_greeting_counts_as_greeted():
    f = fsm(conversation=True, greet_cooldown_s=30)
    f.on_intent('greeting', '', 'es', 0, text='hola')
    assert f.on_presence(10) == []


def test_conversation_results_and_fallbacks_do_not_hand_over_again():
    f = fsm(conversation=True)
    assert f.on_intent('unknown_place', '', 'es', 0, handover=False) == [Say('unknown_place', 'es')]


def test_conversation_not_while_guiding():
    f = guiding(conversation=True)
    assert f.on_intent('question', '', 'es', 1, text='¿y la cafetería?') == [Say('dont_know', 'es')]


def test_conversation_takes_unclear_during_a_guide_with_its_place():
    f = guiding(conversation=True)
    assert f.on_intent('unclear', '', 'es', 1, text='oye robos para') == [HandOver('unclear', 'oye robos para', 'es',
                                                                                    'library')]
    assert f.on_intent('question', '', 'es', 2, text='¿qué hora es?') == [Say('dont_know', 'es')]
    assert f.state is State.GUIDING
    # its stop tool comes back as an ordinary stop intent (handover=False)
    assert f.on_intent('stop', '', 'es', 3, handover=False)[-1] == Say('stopped', 'es')
    assert f.state is State.STOPPED
    assert f.on_intent('unclear', '', 'es', 4, text='sige') == [HandOver('unclear', 'sige', 'es', 'library')]


def test_unclear_during_a_guide_without_conversation_asks_again():
    assert guiding().on_intent('unclear', '', 'es', 1) == [Say('repeat', 'es')]


def test_excuse_me_only_while_guiding_and_not_too_often():
    from rcpt_dialogue.fsm import DialogueFSM, Say, State
    fsm = DialogueFSM()
    assert fsm.on_excuse_me(0.0) == []                       # idle: nobody to ask
    fsm.on_intent('escort', 'library', 'es', 1.0)
    assert fsm.state is State.GUIDING
    assert fsm.on_excuse_me(2.0) == [Say('excuse_me', 'es', 'library')]
    assert fsm.on_excuse_me(5.0) == []                       # cooldown
    assert fsm.on_excuse_me(12.5) == [Say('excuse_me', 'es', 'library')]


def test_confirm_asks_then_acts_on_yes():
    f = fsm()
    assert f.on_intent('confirm_escort', 'library', 'es', 0) == [Say('confirm_place', 'es', 'library')]
    assert f.confirming(1) and f.state is State.IDLE
    effects = f.on_intent('yes', '', 'es', 3)
    assert effects == [Say('guide_start', 'es', 'library'), StartGuide(1, 'library')] and f.state is State.GUIDING
    assert not f.confirming(4)


def test_confirm_no_timeout_or_something_else():
    f = fsm()
    f.on_intent('confirm_directions', 'library', 'es', 0)
    assert f.on_intent('no', '', 'es', 2) == [Say('confirm_no', 'es')] and not f.confirming(2)
    f.on_intent('confirm_directions', 'library', 'es', 10)
    assert f.on_intent('yes', '', 'es', 10 + 13) == []                      # too late: nothing happens
    f.on_intent('confirm_directions', 'library', 'es', 30)
    assert f.on_intent('directions', '2.14', 'es', 31) == [GiveDirections('2.14', 'es')]   # they asked for another
    assert not f.confirming(31) and f.on_intent('yes', '', 'es', 32) == []
    assert f.on_intent('confirm_directions', '2.14', 'es', 40) == [Say('confirm_place', 'es', '2.14')]
    assert f.on_intent('yes', '', 'es', 41) == [GiveDirections('2.14', 'es')]


def test_confirm_while_guiding_is_busy():
    f = guiding()
    assert f.on_intent('confirm_escort', '2.14', 'es', 1) == [Say('busy', 'es')] and not f.confirming(1)


def test_answer_uses_the_questions_language():
    f = fsm()
    f.on_intent('confirm_directions', 'library', 'eu', 0)
    assert f.on_intent('yes', '', 'en', 1) == [GiveDirections('library', 'eu')]   # "bai" read as English
    f.on_intent('confirm_directions', 'library', 'eu', 5)
    assert f.on_intent('no', '', 'es', 6) == [Say('confirm_no', 'eu')]
