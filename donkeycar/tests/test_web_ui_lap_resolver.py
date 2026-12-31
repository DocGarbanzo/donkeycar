"""
Tests for web UI segment-cycle-based lap resolver.

Validates that the lap resolver used by the web UI for segment statistics
correctly identifies laps based on segment cycle completions.
"""

import pytest
import numpy as np
from donkeycar.course_analysis import PathData
from donkeycar.web.imupath_data import (
    IMUPathDataBuilder, _find_segment_cycle_indices)

# seeds of the position noise; whether the first record lies just before
# or after the start line depends on the noise and on the platform's
# numerics, so the tests hold for either
SEEDS = [0, 3]


def generate_multilap_course(num_laps=3, points_per_lap=100, radius=1.0,
                             seed=0):
    """Generate a multi-lap circular course with seeded position noise."""
    rng = np.random.default_rng(seed)
    total_points = num_laps * points_per_lap
    theta = np.linspace(0, num_laps * 2 * np.pi, total_points, endpoint=False)
    x = radius * np.cos(theta) + rng.normal(0, 0.01, total_points)
    y = radius * np.sin(theta) + rng.normal(0, 0.01, total_points)
    heading = theta + np.pi / 2
    velocity = np.ones(total_points) * 2.0
    timestamps = np.arange(total_points) * 0.1
    return PathData(timestamps, x, y, heading, velocity)


def segmented_course(num_laps, seed=0):
    """ The web UI builder of a generated course, segmented by hybrid. """
    path_data = generate_multilap_course(num_laps=num_laps, seed=seed)
    builder = IMUPathDataBuilder(path_data, segment_method='hybrid')
    assert builder.multilap_data.num_laps > 0, "no laps detected"
    return builder


def course_and_resolver(num_laps, seed=0):
    """ The builder of a generated course and its resolver with lap 0. """
    builder = segmented_course(num_laps, seed)
    return builder, builder._build_segment_cycle_lap_resolver(use_lap_0=True)


def cycles_of(builder):
    return _find_segment_cycle_indices(builder.segment_ids,
                                       builder.segmentation.num_segments)


def segments_per_lap(builder, resolver):
    lap_segments = {}
    for idx, segment in enumerate(builder.segment_ids):
        lap = resolver(idx)
        if lap is None:
            continue
        lap_segments.setdefault(lap, set()).add(int(segment))
    return lap_segments


class TestSegmentCycleLapResolver:
    """Test the segment-cycle-based lap resolver."""

    def test_lap_count_matches_segment_cycles(self):
        """Test lap count equals number of complete segment cycles."""
        builder = segmented_course(num_laps=10)
        cycle_count = len(cycles_of(builder))
        assert cycle_count > 1
        assert builder._count_segment_cycle_laps(use_lap_0=True) \
            == cycle_count
        assert builder._count_segment_cycle_laps(use_lap_0=False) \
            == cycle_count - 1

    def test_lap_resolver_assigns_correct_laps(self):
        """Test lap resolver assigns correct lap numbers to records."""
        builder, resolver = course_and_resolver(5)
        cycle_indices = cycles_of(builder)
        assert resolver(0) == 0, "First record should be lap 0"
        for lap_idx, cycle_idx in enumerate(cycle_indices[:-1]):
            assert resolver(cycle_idx - 1) == lap_idx
            assert resolver(cycle_idx) == lap_idx + 1

    def test_trailing_partial_lap_excluded(self):
        """Test that trailing partial lap is excluded from resolver."""
        builder, resolver = course_and_resolver(5)
        last_cycle_idx = cycles_of(builder)[-1]
        assert len(builder.segment_ids) - last_cycle_idx > 50, \
            "the course has no trailing partial lap to exclude"
        laps = [resolver(idx) for idx in range(len(builder.segment_ids))]
        assert None not in laps[:last_cycle_idx]
        assert set(laps[last_cycle_idx:]) == {None}

    def test_use_lap_0_parameter(self):
        """Test use_lap_0 parameter correctly filters lap 0."""
        builder = segmented_course(num_laps=5)
        with_lap0 = builder._build_segment_cycle_lap_resolver(use_lap_0=True)
        without_lap0 = builder._build_segment_cycle_lap_resolver(
            use_lap_0=False)
        first_lap_1 = cycles_of(builder)[0]
        for idx in range(first_lap_1 + 10):
            lap = with_lap0(idx)
            expected = None if lap == 0 else lap
            assert without_lap0(idx) == expected, f"record {idx}"
        assert with_lap0(first_lap_1) == 1

    @pytest.mark.parametrize("seed", SEEDS)
    @pytest.mark.parametrize("num_laps", [3, 5, 10, 20])
    def test_all_complete_laps_have_all_segments(self, num_laps, seed):
        """
        Test that each lap after lap 0 has all segments. Lap 0 starts at
        the first record, in any segment, so it has the segments from
        there to the last one.
        """
        builder, resolver = course_and_resolver(num_laps, seed=seed)
        lap_segments = segments_per_lap(builder, resolver)
        num_segments = builder.segmentation.num_segments
        first_segment = int(builder.segment_ids[0])
        assert lap_segments.pop(0) == set(range(first_segment, num_segments))
        assert len(lap_segments) == len(cycles_of(builder)) - 1
        for lap, segments in lap_segments.items():
            assert segments == set(range(num_segments)), (
                f"Lap {lap} has segments {sorted(segments)}")

    @pytest.mark.parametrize("first", ['first', 'middle', 'last'])
    def test_lap_0_has_the_segments_from_the_first_record_on(self, first):
        """ A recording that starts in a later segment makes a partial lap
        0; the lap after it has all segments.  The segment of each record
        is given, two records each, after the course's own segmentation.
        """
        builder = segmented_course(3)
        count = builder.segmentation.num_segments
        start = {'first': 0, 'middle': count // 2, 'last': count - 1}[first]
        lap_0 = list(range(start, count))
        builder.segment_ids = np.repeat(lap_0 + list(range(count)) * 2 + [0], 2)
        resolver = builder._build_segment_cycle_lap_resolver(use_lap_0=True)
        assert segments_per_lap(builder, resolver) == {
            0: set(lap_0), 1: set(range(count)), 2: set(range(count))}

    def test_resolver_moves_forward_only(self):
        """ The resolver keeps the lap it reached: once it is past the
        start of lap 1, a record of lap 0 gives no lap. """
        builder, resolver = course_and_resolver(5)
        first_lap_1 = cycles_of(builder)[0]
        assert resolver(0) == 0
        assert resolver(first_lap_1) == 1
        assert resolver(0) is None


class TestIntegrationWithTubStatistics:
    """Test integration between lap resolver and TubStatistics."""

    def test_segment_statistics_use_correct_lap_boundaries(self):
        """
        Test that the laps of the segment-cycle lap resolver increment at
        each cycle boundary.
        """
        builder, resolver = course_and_resolver(10)
        # the resolver moves forward only, so it is called in record order
        for cycle_idx in cycles_of(builder)[:-1]:
            lap_before = resolver(cycle_idx - 1)
            assert resolver(cycle_idx) == lap_before + 1, (
                f"Lap should increment at cycle boundary {cycle_idx}")


if __name__ == '__main__':
    pytest.main([__file__, '-v', '--tb=short'])
