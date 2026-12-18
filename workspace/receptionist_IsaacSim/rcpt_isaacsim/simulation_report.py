"""Apply simulation-dependent oracles to the final result of a case."""

import json


def _failure(row, reason):
    if row['status'] == 'PASS':
        row['status'] = 'FAIL'
    previous = row.get('reason')
    row['reason'] = f'{previous} | {reason}' if previous else reason


def apply_simulation_report(case, row, report):
    """Retain motion and execution failures alongside any contact violation."""
    if report is not None:
        completed = report['completed_pedestrian_ids']
        row.update(
            contact_steps=max(row.get('contact_steps') or 0, report['contact_steps']),
            first_contact_sim_s=report['first_contact_sim_s'],
            first_contact_entity=report['first_contact_entity'],
            first_contact_type=report['first_contact_type'],
            contacts_by_entity=json.dumps(report['contacts_by_entity'], ensure_ascii=False),
            pedestrians_completed=len(completed),
            completed_pedestrian_ids=json.dumps(completed),
        )
        if row.get('motion_outcome') == 'arrived':
            missing = sorted(set(case.required_pedestrian_completions) - set(completed))
            if missing:
                _failure(row, f'pedestrian routes did not complete: {", ".join(missing)}')
    elif row['status'] == 'PASS':
        row.update(status='ERROR', reason='the simulator did not write its final report')

    steps = row.get('contact_steps')
    if steps is not None:
        violation = steps > case.max_contact_steps
        row['contact_violation'] = violation
        if violation:
            _failure(row, f'{steps} contact steps (limit {case.max_contact_steps})')
