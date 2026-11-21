"""P3 Q2: scene names in QR messages (core/qr_text.py)."""

import os

from lite3_perception.core.competition import load_competition
from lite3_perception.core.qr_text import scene_in_message
import pytest

SYN = load_competition(os.path.join(
    os.path.dirname(__file__), '..', 'config',
    'competition.yaml')).scene_synonyms


@pytest.mark.parametrize('text, scene', [
    ('My friend is in the market.', 'market'),          # booklet p. 12
    ('MY FRIEND IS IN THE MARKET', 'market'),
    ('Second survivor in the clinic', 'clinic'),
    ('Look in the cleaning room!', 'cleaning_room'),
    ('look in the cleaning_room', 'cleaning_room'),
    ('Look in the cleaning  room', 'cleaning_room'),
    ('Not the kitchen: the workshop.', 'kitchen'),        # first by position
    ('the workshop, not the kitchen', 'workshop'),
    ('supermarkets are closed', None),                    # whole words only
    ('kitchens', None),
    ('J', None),
    ('', None),
])
def test_scene_in_message(text, scene):
    assert scene_in_message(text, SYN) == scene


def test_synonyms_from_config_and_longest_match():
    syn = {'kitchen': ['kitchen', 'galley'], 'cleaning_room': ['room']}
    assert scene_in_message('in the galley', syn) == 'kitchen'
    assert scene_in_message('a room', syn) == 'cleaning_room'


def test_is_message():
    from lite3_perception.core.qr_text import is_message
    syn = {'market': ('market',), 'clinic': ('first aid',)}
    assert is_message('My friend is in the market.', syn, 3)
    assert is_message('market', syn, 3)                      # names a scene
    assert is_message('The rescue team needs medical supplies', syn, 3)
    assert not is_message('J', syn, 3)
    assert not is_message('27199', syn, 3)
    assert not is_message('A B', syn, 3)
