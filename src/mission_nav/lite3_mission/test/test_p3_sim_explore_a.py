"""P3 G6, G5 and G8: closed-loop exploration of synthetic arena_a."""

import unittest

import launch_testing
import launch_testing.asserts
import pytest
from sim_checks import run_and_check
from sim_helpers import sim_description

ARENA = 'arena_a'


@pytest.mark.rostest
def generate_test_description():
    """Launch the fake robot and mission_nav."""
    return sim_description(ARENA)


class TestExplore(unittest.TestCase):
    """Run exploration to completion and check the record."""

    def test_explore(self, proc_info):
        """Explores every enterable cell and stays inside."""
        run_and_check(self, ARENA, check_first_goal=True)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(
            proc_info)
