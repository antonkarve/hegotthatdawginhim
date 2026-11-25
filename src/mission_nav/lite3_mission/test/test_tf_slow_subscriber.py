"""
A slow reliable /tf subscriber cannot stall odom_bridge (overnight plan L1).

Runs tf_stall_scenario.py in a private network namespace (unshare -rn, no
root, no route out) twice: without a Fast DDS profile, where the throttled
subscriber must reproduce the stall (otherwise the test proves nothing), and
with src/mission_nav/tools/fastdds_robot.xml, where the median age of
odom -> base_footprint seen by a fast listener must stay under 0.1 s.
"""

import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

HERE = Path(__file__).resolve().parent
SCENARIO = HERE / 'tf_stall_scenario.py'
PARAMS = HERE.parent / 'config' / 'mission_nav.yaml'
PROFILE = HERE.parents[1] / 'tools' / 'fastdds_robot.xml'
MAX_MEDIAN_AGE_S = 0.1
STALL_MEDIAN_AGE_S = 1.0


def _namespaces_work() -> bool:
    if not (shutil.which('unshare') and shutil.which('tc')):
        return False
    r = subprocess.run(['unshare', '-rn', 'tc', 'qdisc', 'show'],
                       capture_output=True, timeout=10)
    return r.returncode == 0


def _run(profile: str) -> dict:
    r = subprocess.run(
        ['unshare', '-rn', sys.executable, str(SCENARIO),
         '--profile', profile, '--params', str(PARAMS)],
        capture_output=True, text=True, timeout=180, env=dict(os.environ))
    lines = r.stdout.strip().splitlines()
    assert lines, f'no output; stderr: {r.stderr[-800:]}'
    result = json.loads(lines[-1])
    assert 'error' not in result, result['error']
    return result


@pytest.mark.skipif(not _namespaces_work(),
                    reason='unshare -rn with tc not available (not a pass)')
def test_profile_prevents_stall():
    """Without the profile the stall shows; with it the transform is fresh."""
    assert PROFILE.is_file(), PROFILE
    without = _run('none')
    print('without profile:', without)
    assert without['median_age_s'] > STALL_MEDIAN_AGE_S, (
        f'stall not reproduced without the profile: {without}')
    with_profile = _run(str(PROFILE))
    print('with profile:', with_profile)
    assert with_profile['median_age_s'] < MAX_MEDIAN_AGE_S, with_profile
    assert with_profile['rate_hz'] > 10.0, with_profile
