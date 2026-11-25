"""Shared fixtures: the package's own config file."""

import os

import pytest
import yaml

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'dashboard.yaml')


@pytest.fixture(scope='session')
def cfg():
    """Return the dashboard config as committed."""
    with open(CONFIG, encoding='utf-8') as f:
        return yaml.safe_load(f)
