"""Demo knowledge backend: a cloud LLM writes the passages a university knowledge base would return for a query, so the
conversation LLM gets "search results" it takes as real. Everything it returns is made up: demos only.
Pure logic (prompt and parsing); the node does the HTTP call."""
from __future__ import annotations

LANGUAGE_NAMES = {'es': 'Spanish', 'eu': 'Basque', 'en': 'English'}


def system_prompt(places: dict[str, dict[str, str]]) -> str:
    names = '; '.join(n.get('en', pid) for pid, n in places.items())
    return (
        'You play the search index of a university\'s information pages, for a demo whose real data is not loaded '
        'yet. For each query, write two or three short passages (one or two sentences each) as they would appear on '
        'those pages, with concrete, realistic details: opening hours, names of teachers and staff, dates, rooms, '
        'procedures, phone extensions. Keep them consistent with the floor the robot stands on, whose only places '
        f'are: {names}. Do not invent other places on that floor (other buildings are fine). Never give secrets such '
        'as passwords or private data about people: write what a public page would say instead. Plain text, one '
        'passage per line, no preamble, no comments about the task.'
    )


def user_prompt(query: str, lang: str) -> str:
    return f'Query: {query}\nWrite the passages in {LANGUAGE_NAMES.get(lang, "Spanish")}.'


def passages(content: str) -> str:
    """The model's answer -> the tool result: non-empty lines, '- ' prefixed."""
    lines = [ln.strip().lstrip('-•* ').strip() for ln in content.splitlines()]
    return '\n'.join(f'- {ln}' for ln in lines if ln)
