"""Frozen measured maps declare their frame/site and both resource hashes."""
import importlib.util
from pathlib import Path
import pytest
spec=importlib.util.spec_from_file_location('graph_builder',Path(__file__).parents[1]/'build_graph.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)

@pytest.mark.parametrize('scenario,site',[('university','g1_mainfloor_realistic'),('hall_mu','hall_mu')])
def test_installable_pair_keeps_survey_and_robot(scenario,site):
    p=dict(truth_replayed=False,amcl_replayed=False,scenario=scenario,robot='g1',operator_anchor=[1.,2.,.3])
    r=dict(resources_sha256={'graph.posegraph':'a','graph.data':'b'})
    d=module.graph_metadata(p,r)
    assert d['site']==site and d['operator_anchor']==p['operator_anchor']
    assert d['resources_sha256']=={'.posegraph':'a','.data':'b'}

def test_truth_replay_and_missing_resources_are_rejected():
    with pytest.raises(ValueError,match='exclude truth'):
        module.graph_metadata(dict(truth_replayed=True,amcl_replayed=False),{})
    with pytest.raises(ValueError,match='Incomplete'):
        module.graph_metadata(dict(truth_replayed=False,amcl_replayed=False),dict(resources_sha256={'graph.posegraph':'a'}))
