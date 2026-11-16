"""Start-up loading of competition.yaml for the nodes that need it."""

from rclpy.node import Node

from lite3_perception.core.competition import (
    Competition, CompetitionError, load_competition)


def load_or_exit(node: Node, path: str) -> Competition:
    """
    Load and validate competition.yaml, or log the reason and exit.

    A node must not run on an invalid file (SPEC_PERCEPTION.md section 14).
    """
    try:
        competition = load_competition(path)
    except CompetitionError as e:
        node.get_logger().fatal(f'invalid competition file: {e}')
        raise SystemExit(1) from e
    node.get_logger().info(
        f'competition file loaded: {len(competition.tasks)} tasks '
        f'({", ".join(t.task_id for t in competition.tasks)})')
    return competition
