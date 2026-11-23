"""
Rule C1 and the owner-run session tools (owner decision D1, 2026-11-23).

C1 (only the locomotion manager commands the Lite 3) covers the mission
stack. The robot-session tools in src/mission_nav/tools are run by the
owner, never by a launch file, and may publish motion-host codes directly
only to stop the robot or leave the AI state.
"""

import glob
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
SECTION = os.path.normpath(os.path.join(HERE, '..', '..'))
TOOLS = os.path.join(SECTION, 'tools')
# Soft stops (manual and sdk_deploy variants) and exit AI.
DIRECT_CODES_ALLOWED = {0x21020C0E, 0x21010C0E, 0x2101052B}
PUBLISHING_TOOLS = ('p2_g3_session.py', 'sim_data_session.py')


def _tool_names():
    return [os.path.splitext(os.path.basename(p))[0]
            for p in glob.glob(os.path.join(TOOLS, '*.py'))]


def test_no_launch_file_or_entry_point_starts_a_tool():
    names = _tool_names()
    assert 'p2_g3_session' in names and 'sim_data_session' in names
    files = glob.glob(os.path.join(SECTION, '*', 'launch', '*.py')) + \
        glob.glob(os.path.join(SECTION, '*', 'setup.py'))
    assert files
    for path in files:
        text = open(path).read()
        for name in names:
            assert name not in text, f'{path} refers to tool {name}'
        assert 'mission_nav/tools' not in text, path


def test_tools_publish_only_stop_and_exit_ai_codes_directly():
    for tool in PUBLISHING_TOOLS:
        text = open(os.path.join(TOOLS, tool)).read()
        code = '\n'.join(ln.split('#')[0] for ln in text.splitlines())
        found = {int(m, 16) for m in re.findall(r'0x21[0-9A-Fa-f]{6}', code)}
        assert found <= DIRECT_CODES_ALLOWED, \
            f'{tool}: {sorted(hex(c) for c in found - DIRECT_CODES_ALLOWED)}'
