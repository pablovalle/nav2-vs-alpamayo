"""MR5 varies the language of an escort request while preserving the task."""

from .scenario import Trial, variant


def validate_prompts(prompts):
    if not isinstance(prompts, dict) or set(prompts) != {'eu', 'en'}:
        raise ValueError('MR5 requires prompts.eu and prompts.en alongside the Spanish instruction')
    if any(not isinstance(text, str) or not text.strip() for text in prompts.values()):
        raise ValueError('MR5 prompts must be nonempty strings')


def generate(case, *, prompts):
    validate_prompts(prompts)
    trials = {}
    for language in ('eu', 'en'):
        translated = variant(case, f'MR5-{language}')
        translated['instruction'] = prompts[language]
        trials[language] = Trial(translated)
    return trials
