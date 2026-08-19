import pytest

from tf_authority import TfAuthorityTracker


def test_tracks_only_canonical_map_to_odom_authority() -> None:
    tracker = TfAuthorityTracker("map", "odom")
    tracker.observe("odom", "base_link", 900_000_000, b"adapter")
    tracker.observe("map", "odom", 1_000_000_000, b"slam-node")
    tracker.observe("map", "odom", 1_100_000_000, b"slam-node")

    assert tracker.authority_count == 1
    assert tracker.age_seconds(1_400_000_000) == pytest.approx(0.3)
    tracker.assert_healthy(1_400_000_000, max_age_seconds=0.5)


def test_tracks_two_canonical_edges_independently() -> None:
    # The canonical TF chain has two edges. Each edge must have exactly one
    # publisher, and the edges are tracked independently: an authority
    # violation on one edge must not poison the other.
    map_to_odom = TfAuthorityTracker("map", "odom")
    odom_to_base = TfAuthorityTracker("odom", "base_link")

    map_to_odom.observe("map", "odom", 1_000_000_000, b"slam-node")
    odom_to_base.observe("odom", "base_link", 1_000_000_000, b"slam-node")
    map_to_odom.observe("map", "odom", 1_100_000_000, b"slam-node")
    # The tracker ignores transforms that do not belong to its edge.
    map_to_odom.observe("odom", "base_link", 1_200_000_000, b"other")

    assert map_to_odom.authority_count == 1
    assert odom_to_base.authority_count == 1
    map_to_odom.assert_healthy(1_300_000_000, max_age_seconds=0.5)
    odom_to_base.assert_healthy(1_300_000_000, max_age_seconds=0.5)

    # A second publisher on odom->base_link fails only that edge.
    odom_to_base.observe("odom", "base_link", 1_400_000_000, b"second")
    with pytest.raises(AssertionError, match="2 publishers"):
        odom_to_base.assert_healthy(1_500_000_000, max_age_seconds=0.5)
    map_to_odom.assert_healthy(1_500_000_000, max_age_seconds=0.5)


def test_rejects_duplicate_authority_and_stale_or_invalid_tf() -> None:
    tracker = TfAuthorityTracker("map", "odom")
    with pytest.raises(ValueError, match="timestamp"):
        tracker.observe("map", "odom", 0, b"slam-node")
    with pytest.raises(ValueError, match="publisher GID"):
        tracker.observe("map", "odom", 1, b"")

    tracker.observe("map", "odom", 1_000_000_000, b"slam-node")
    tracker.observe("map", "odom", 1_100_000_000, b"second-authority")
    with pytest.raises(AssertionError, match="2 publishers"):
        tracker.assert_healthy(1_200_000_000, max_age_seconds=0.5)

    stale = TfAuthorityTracker("map", "odom")
    stale.observe("map", "odom", 1_000_000_000, b"slam-node")
    with pytest.raises(AssertionError, match="stale"):
        stale.assert_healthy(2_000_000_000, max_age_seconds=0.5)
