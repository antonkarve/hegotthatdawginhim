"""Make test helpers importable and load the shipped config for core tests."""

import os
import sys

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
CONFIG = os.path.join(os.path.dirname(HERE), 'config', 'launch_seq.yaml')


@pytest.fixture
def cfg():
    """Load the align_node parameters from config/launch_seq.yaml."""
    with open(CONFIG, 'r', encoding='utf-8') as f:
        return yaml.safe_load(f)['align_node']['ros__parameters']
