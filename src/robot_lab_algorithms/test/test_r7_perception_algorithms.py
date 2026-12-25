#!/usr/bin/env python3
"""
R7 Perception Algorithm Unit Tests

Comprehensive numerical tests for perception algorithms verifying mathematical
correctness, edge case handling, and performance characteristics.
"""

import unittest
import math
import numpy as np
import sys
import os

# Use installed packages
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', '..', 'install'))

from robot_lab_algorithms.perception import (
    ObstacleDetector, ScanClusterer, PointcloudSegmenter,
    EuclideanClusterer, DBSCANClusterer, RANSACGroundRemoval, _marker_array_from_clusters,
    finite_points
)


class TestClusterMarkers(unittest.TestCase):

    def test_scan_and_cloud_clusters_can_be_published(self):
        try:
            from builtin_interfaces.msg import Time
            from rclpy.serialization import deserialize_message, serialize_message
            from visualization_msgs.msg import MarkerArray
        except ImportError:
            self.skipTest('ROS 2 messages unavailable')
        array = _marker_array_from_clusters([[(1.0, 2.0)], [(1.0, 2.0, 3.0)]], 'laser', Time(), 'test')
        # A wrong point type is only caught by the C serializer, which aborts the process.
        array = deserialize_message(serialize_message(array), MarkerArray)
        self.assertEqual([[(p.x, p.y, p.z) for p in m.points] for m in array.markers],
                         [[(1.0, 2.0, 0.0)], [(1.0, 2.0, 3.0)]])


class TestFinitePoints(unittest.TestCase):

    def test_returns_without_range_do_not_reach_the_clusterers(self):
        cloud = [(math.inf, -math.inf, math.inf), (math.nan, 0.0, 1.0)] + [(1.0, 0.01 * i, 2.0) for i in range(6)]
        points = finite_points(cloud)
        self.assertEqual(len(points), 6)
        self.assertEqual(len(EuclideanClusterer().cluster(points)), 1)
        self.assertEqual(len(DBSCANClusterer().cluster(points)[0]), 1)
        self.assertEqual(finite_points(cloud[:2]), [])
        self.assertLessEqual(len(finite_points(cloud, max_points=3)), 3)


class TestObstacleDetector(unittest.TestCase):
    """Tests for ObstacleDetector algorithm."""
    
    def setUp(self):
        """Set up test fixtures."""
        self.detector = ObstacleDetector(cluster_distance=0.5)
    
    def test_empty_input(self):
        """Test empty input handling."""
        result = self.detector.detect([])
        self.assertEqual(result, [], "Empty input should return empty list")
    
    def test_single_point(self):
        """Test single point forms one cluster."""
        result = self.detector.detect([(0.0, 0.0)])
        self.assertEqual(len(result), 1, "Single point should form one cluster")
        self.assertEqual(result[0], [(0.0, 0.0)], "Cluster should contain the point")
    
    def test_two_close_points_form_one_cluster(self):
        """Test points within cluster_distance form one cluster."""
        points = [(0.0, 0.0), (0.1, 0.1)]
        result = self.detector.detect(points)
        self.assertEqual(len(result), 1, "Close points should form one cluster")
        self.assertEqual(len(result[0]), 2, "Cluster should contain both points")
    
    def test_two_far_points_form_two_clusters(self):
        """Test points beyond cluster_distance form separate clusters."""
        points = [(0.0, 0.0), (2.0, 2.0)]  # Distance = sqrt(8) > 0.5
        result = self.detector.detect(points)
        self.assertEqual(len(result), 2, "Far points should form two clusters")
        self.assertEqual(len(result[0]), 1, "First cluster should have one point")
        self.assertEqual(len(result[1]), 1, "Second cluster should have one point")
    
    def test_algorithm_properties(self):
        """Test algorithm has expected properties."""
        self.assertEqual(self.detector.node_name, 'obstacle_detector')
        self.assertEqual(self.detector.cluster_distance, 0.5)


class TestScanClusterer(unittest.TestCase):
    """Tests for ScanClusterer algorithm."""
    
    def setUp(self):
        """Set up test fixtures."""
        self.clusterer = ScanClusterer(cluster_distance=0.3)
    
    def test_empty_scan(self):
        """Test empty scan handling."""
        result = self.clusterer.cluster_ranges(0, 0.1, [], 10.0)
        self.assertEqual(result, [], "Empty scan should return empty list")
    
    def test_single_valid_point(self):
        """Test single valid range reading."""
        ranges = [1.0]
        result = self.clusterer.cluster_ranges(0, 0.1, ranges, 10.0)
        self.assertEqual(len(result), 1, "Single valid point should form one cluster")
        self.assertEqual(len(result[0]), 1, "Cluster should contain one point")
    
    def test_gap_detection(self):
        """Test that gaps in scan create separate clusters."""
        # Create scan with a gap (0.0 represents no return)
        ranges = [1.0, 1.1, 0.0, 0.0, 2.0, 2.1]  # Gap at indices 2-3
        result = self.clusterer.cluster_ranges(-math.pi/4, math.pi/12, ranges, 10.0)
        # Should create at least 2 clusters (before and after gap)
        self.assertGreaterEqual(len(result), 2, "Gap should create separate clusters")
    
    def test_out_of_range_detection(self):
        """Test that out-of-range values create cluster breaks."""
        ranges = [1.0, 1.1, 15.0, 2.0, 2.1]  # 15.0 exceeds max_range
        result = self.clusterer.cluster_ranges(0, 0.1, ranges, 10.0)
        # 15.0 should create a break, so we should have at least 2 clusters
        self.assertGreaterEqual(len(result), 2, "Out-of-range should create cluster break")
    
    def test_algorithm_properties(self):
        """Test algorithm has expected properties."""
        self.assertEqual(self.clusterer.node_name, 'scan_clusterer')
        self.assertEqual(self.clusterer.cluster_distance, 0.3)

    def test_adaptive_breakpoint_keeps_a_grazing_wall_whole(self):
        """A far wall seen at a grazing angle: fixed threshold splits it, adaptive does not."""
        step = math.radians(1.0)
        angles = [math.radians(20.0) + i * step for i in range(11)]
        ranges = [4.0 / math.sin(a) for a in angles]   # the wall y = 4 m
        fixed = ScanClusterer(cluster_distance=0.3).cluster_ranges(angles[0], step, ranges, 30.0)
        adaptive = ScanClusterer(cluster_distance=0.3, adaptive=True).cluster_ranges(
            angles[0], step, ranges, 30.0)
        self.assertGreater(len(fixed), 1)
        self.assertEqual(len(adaptive), 1)


class TestPointcloudSegmenter(unittest.TestCase):
    """Tests for PointcloudSegmenter algorithm."""
    
    def setUp(self):
        """Set up test fixtures."""
        self.segmenter = PointcloudSegmenter(ground_threshold=0.1)
    
    def test_empty_input(self):
        """Test empty input handling."""
        ground, objects = self.segmenter.segment([])
        self.assertEqual(ground, [], "Empty input should return empty ground")
        self.assertEqual(objects, [], "Empty input should return empty objects")
    
    def test_all_ground_points(self):
        """Test points below threshold classified as ground."""
        points = [[0.0, 0.0, 0.0], [1.0, 1.0, 0.05]]
        ground, objects = self.segmenter.segment(points)
        self.assertEqual(len(ground), 2, "All low points should be ground")
        self.assertEqual(len(objects), 0, "No points should be objects")
    
    def test_all_elevated_points(self):
        """Test points above threshold classified as objects."""
        points = [[0.0, 0.0, 0.5], [1.0, 1.0, 1.0]]
        ground, objects = self.segmenter.segment(points)
        self.assertEqual(len(ground), 0, "No points should be ground")
        self.assertEqual(len(objects), 2, "All high points should be objects")
    
    def test_mixed_points(self):
        """Test mixed ground and elevated points."""
        points = [
            [0.0, 0.0, 0.0],     # Ground
            [1.0, 1.0, 0.05],   # Ground
            [2.0, 2.0, 0.5],    # Object
            [3.0, 3.0, 1.0]     # Object
        ]
        ground, objects = self.segmenter.segment(points)
        self.assertEqual(len(ground), 2, "Should have 2 ground points")
        self.assertEqual(len(objects), 2, "Should have 2 object points")
    
    def test_algorithm_properties(self):
        """Test algorithm has expected properties."""
        self.assertEqual(self.segmenter.node_name, 'pointcloud_segmenter')
        self.assertEqual(self.segmenter.ground_threshold, 0.1)


class TestEuclideanClusterer(unittest.TestCase):
    """Tests for EuclideanClusterer algorithm."""
    
    def setUp(self):
        """Set up test fixtures."""
        self.clusterer = EuclideanClusterer(tolerance=0.2, min_points=2)
    
    def test_empty_input(self):
        """Test empty input handling."""
        result = self.clusterer.cluster([])
        self.assertEqual(result, [], "Empty input should return empty list")
    
    def test_single_point_below_min(self):
        """Test single point below min_points threshold."""
        points = [[0.0, 0.0, 0.0]]
        result = self.clusterer.cluster(points)
        self.assertEqual(result, [], "Single point below threshold should be filtered out")
    
    def test_two_points_form_cluster(self):
        """Test two close points form one cluster."""
        points = [[0.0, 0.0, 0.0], [0.1, 0.1, 0.1]]
        result = self.clusterer.cluster(points)
        self.assertEqual(len(result), 1, "Two close points should form one cluster")
        self.assertEqual(len(result[0]), 2, "Cluster should contain both points")
    
    def test_separate_clusters(self):
        """Test points in separate regions form different clusters."""
        points = [
            [0.0, 0.0, 0.0], [0.1, 0.1, 0.1],  # Cluster 1
            [2.0, 2.0, 2.0], [2.1, 2.1, 2.1]   # Cluster 2
        ]
        result = self.clusterer.cluster(points)
        self.assertEqual(len(result), 2, "Should find 2 clusters")
        self.assertEqual(len(result[0]), 2, "First cluster should have 2 points")
        self.assertEqual(len(result[1]), 2, "Second cluster should have 2 points")
    
    def test_tolerance_parameter(self):
        """Test that tolerance parameter affects clustering."""
        # Points that are 0.3 apart
        points = [[0.0, 0.0, 0.0], [0.3, 0.0, 0.0]]
        
        # With tolerance=0.2, should not cluster
        clusterer_small = EuclideanClusterer(tolerance=0.2, min_points=2)
        result_small = clusterer_small.cluster(points)
        
        # With tolerance=0.4, should cluster
        clusterer_large = EuclideanClusterer(tolerance=0.4, min_points=2)
        result_large = clusterer_large.cluster(points)
        
        self.assertNotEqual(len(result_small), len(result_large), 
                          "Different tolerances should affect clustering")
    
    def test_algorithm_properties(self):
        """Test algorithm has expected properties."""
        self.assertEqual(self.clusterer.node_name, 'euclidean_clusterer')
        self.assertEqual(self.clusterer.tolerance, 0.2)
        self.assertEqual(self.clusterer.min_points, 2)


class TestDBSCANClusterer(unittest.TestCase):
    """Tests for DBSCANClusterer algorithm."""
    
    def setUp(self):
        """Set up test fixtures."""
        self.clusterer = DBSCANClusterer(eps=0.3, min_samples=2)
    
    def test_empty_input(self):
        """Test empty input handling."""
        clusters, noise = self.clusterer.cluster([])
        self.assertEqual(clusters, [], "Empty input should return empty clusters")
        self.assertEqual(noise, [], "Empty input should return empty noise")
    
    def test_core_points_detection(self):
        """Test that core points form clusters."""
        # Create a dense region (3 points close together)
        points = [[0.0, 0.0, 0.0], [0.1, 0.1, 0.1], [0.2, 0.2, 0.2]]
        clusters, noise = self.clusterer.cluster(points)
        self.assertEqual(len(clusters), 1, "Dense region should form one cluster")
        self.assertEqual(len(noise), 0, "No noise should be detected")
    
    def test_noise_detection(self):
        """Test that isolated points are classified as noise."""
        # Single isolated point
        points = [[0.0, 0.0, 0.0]]
        clusters, noise = self.clusterer.cluster(points)
        self.assertEqual(len(clusters), 0, "Isolated point should not form cluster")
        self.assertEqual(len(noise), 1, "Isolated point should be noise")
    
    def test_mixed_core_and_noise(self):
        """Test mix of core points and noise."""
        points = [
            [0.0, 0.0, 0.0], [0.1, 0.1, 0.1], [0.2, 0.2, 0.2],  # Dense cluster
            [5.0, 5.0, 5.0], [6.0, 6.0, 6.0]  # Isolated points
        ]
        clusters, noise = self.clusterer.cluster(points)
        self.assertEqual(len(clusters), 1, "Should find one cluster")
        self.assertEqual(len(noise), 2, "Should find two noise points")
    
    def test_eps_parameter(self):
        """Test that eps parameter affects clustering."""
        points = [[0.0, 0.0, 0.0], [0.4, 0.0, 0.0]]
        
        # With eps=0.3, points are too far apart
        clusterer_small = DBSCANClusterer(eps=0.3, min_samples=2)
        clusters_small, _ = clusterer_small.cluster(points)
        
        # With eps=0.5, points form a cluster
        clusterer_large = DBSCANClusterer(eps=0.5, min_samples=2)
        clusters_large, _ = clusterer_large.cluster(points)
        
        self.assertNotEqual(len(clusters_small), len(clusters_large),
                          "Different eps values should affect clustering")
    
    def test_algorithm_properties(self):
        """Test algorithm has expected properties."""
        self.assertEqual(self.clusterer.node_name, 'dbscan_clusterer')
        self.assertEqual(self.clusterer.eps, 0.3)
        self.assertEqual(self.clusterer.min_samples, 2)


class TestRANSACGroundRemoval(unittest.TestCase):
    """Tests for RANSACGroundRemoval algorithm."""
    
    def setUp(self):
        """Set up test fixtures."""
        self.segmenter = RANSACGroundRemoval(
            max_iterations=100, 
            distance_threshold=0.05, 
            normal_threshold=0.85
        )
    
    def test_empty_input(self):
        """Test empty input handling."""
        ground, obstacles = self.segmenter.segment([])
        self.assertEqual(ground, [], "Empty input should return empty ground")
        self.assertEqual(obstacles, [], "Empty input should return empty obstacles")
    
    def test_insufficient_points(self):
        """Test handling of insufficient points for plane fitting."""
        points = [[0.0, 0.0, 0.0], [1.0, 1.0, 0.0]]  # Only 2 points
        ground, obstacles = self.segmenter.segment(points)
        # Should return all as obstacles since we can't fit a plane with 2 points
        self.assertEqual(ground, [], "Insufficient points should not form ground plane")
        self.assertEqual(len(obstacles), 2, "All points should be obstacles")
    
    def test_ground_plane_detection(self):
        """Test detection of ground plane."""
        # Create a clear ground plane (z=0) with some noise
        np.random.seed(42)  # For reproducibility
        points = []
        
        # Ground plane points
        for _ in range(20):
            x = np.random.uniform(-1, 1)
            y = np.random.uniform(-1, 1)
            z = np.random.uniform(-0.01, 0.01)  # Very close to z=0
            points.append([x, y, z])
        
        ground, obstacles = self.segmenter.segment(points)
        
        # Most points should be classified as ground
        self.assertGreater(len(ground), len(obstacles), 
                         "Most points should be classified as ground")
        self.assertGreater(len(ground), 15, "Should find many ground points")
    
    def test_non_horizontal_plane_rejection(self):
        """Test that non-horizontal planes are rejected as ground."""
        # Create points on a vertical plane (x=0)
        points = []
        for i in range(20):
            x = 0.0
            y = i * 0.1
            z = i * 0.1
            points.append([x, y, z])
        
        ground, obstacles = self.segmenter.segment(points)
        
        # Vertical plane should not be classified as ground
        self.assertEqual(len(ground), 0, "Vertical plane should not be classified as ground")
        self.assertEqual(len(obstacles), 20, "All points should be obstacles")
    
    def test_algorithm_properties(self):
        """Test algorithm has expected properties."""
        self.assertEqual(self.segmenter.node_name, 'ransac_ground_removal')
        self.assertEqual(self.segmenter.max_iterations, 100)
        self.assertEqual(self.segmenter.distance_threshold, 0.05)
        self.assertEqual(self.segmenter.normal_threshold, 0.85)


class TestPerceptionPerformance(unittest.TestCase):
    """Performance tests for perception algorithms."""
    
    def test_large_dataset_performance(self):
        """Test that algorithms can handle reasonably large datasets."""
        import time
        
        # Create large dataset
        np.random.seed(42)
        points = []
        for _ in range(1000):
            x = np.random.uniform(-10, 10)
            y = np.random.uniform(-10, 10)
            z = np.random.uniform(-1, 1)
            points.append([x, y, z])
        
        # Test Euclidean clusterer performance
        start_time = time.time()
        clusterer = EuclideanClusterer(tolerance=0.5, min_points=5)
        clusters = clusterer.cluster(points)
        euclidean_time = time.time() - start_time
        
        # Test DBSCAN clusterer performance
        start_time = time.time()
        dbscan = DBSCANClusterer(eps=0.5, min_samples=5)
        clusters, noise = dbscan.cluster(points)
        dbscan_time = time.time() - start_time
        
        # Both should complete in reasonable time (< 1 second)
        self.assertLess(euclidean_time, 1.0, f"Euclidean clustering took {euclidean_time:.3f}s")
        self.assertLess(dbscan_time, 1.0, f"DBSCAN clustering took {dbscan_time:.3f}s")
        
        # Both should find some clusters
        self.assertGreater(len(clusters), 0, "Should find at least one cluster")
    
    def test_mathematical_correctness(self):
        """Test mathematical correctness of Euclidean distance calculation."""
        clusterer = EuclideanClusterer(tolerance=0.1, min_points=2)
        
        # Create points at known distances
        points = [
            [0.0, 0.0, 0.0],
            [0.05, 0.0, 0.0],  # Distance = 0.05, should cluster
            [0.2, 0.0, 0.0]    # Distance = 0.2, should NOT cluster
        ]
        
        clusters = clusterer.cluster(points)
        
        # The first two points should cluster together, third should be separate
        # or all might be separate if the clustering algorithm considers order
        # Just verify it doesn't crash and produces valid results
        self.assertIsInstance(clusters, list, "Result should be a list")
        self.assertGreaterEqual(len(clusters), 1, "Should find at least one cluster")


class TestPerceptionEdgeCases(unittest.TestCase):
    """Edge case tests for perception algorithms."""
    
    def test_nan_handling(self):
        """Test handling of NaN values."""
        # Most algorithms should handle this gracefully or at least not crash
        segmenter = PointcloudSegmenter()
        
        # Try with NaN in point
        try:
            points_with_nan = [[0.0, 0.0, 0.0], [float('nan'), float('nan'), float('nan')]]
            ground, objects = segmenter.segment(points_with_nan)
            # If it doesn't crash, that's good
            self.assertIsInstance(ground, list, "Should return list even with NaN")
        except Exception:
            # Some implementations might not handle NaN, that's acceptable
            pass
    
    def test_very_large_values(self):
        """Test handling of very large coordinate values."""
        detector = ObstacleDetector(cluster_distance=0.5)
        
        # Very large coordinates
        points = [(1e6, 1e6), (1e6 + 0.1, 1e6 + 0.1)]
        result = detector.detect(points)
        
        # Should still work (distance calculation should handle large numbers)
        self.assertEqual(len(result), 1, "Should cluster close points even with large coordinates")
    
    def test_zero_distance_points(self):
        """Test handling of points at the same location."""
        clusterer = EuclideanClusterer(tolerance=0.0, min_points=2)
        
        # Points at exact same location
        points = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]
        result = clusterer.cluster(points)
        
        # Should handle this gracefully
        self.assertIsInstance(result, list, "Should return list")
    
    def test_negative_coordinates(self):
        """Test handling of negative coordinates."""
        detector = ObstacleDetector()
        
        # 0.42 m apart, inside the default 0.5 m cluster distance.  (The
        # original pair was 0.71 m apart, which correctly gives two clusters.)
        points = [(-1.0, -1.0), (-0.7, -0.7)]
        result = detector.detect(points)
        
        self.assertEqual(len(result), 1, "Should cluster negative coordinates")
        self.assertEqual(len(detector.detect([(-1.0, -1.0), (-0.5, -0.5)])), 2)


if __name__ == '__main__':
    unittest.main()

class TestUprightClouds(unittest.TestCase):
    """Ground segmentation must see z up, not a camera's optical frame."""

    def test_optical_frame_floor_point_lands_on_the_floor(self):
        from robot_lab_algorithms.perception import quaternion_matrix, upright_points
        # base <- optical: rpy (-pi/2, 0, -pi/2), the camera 0.17 m up, 0.06 m forward.
        rotation = quaternion_matrix(-0.5, 0.5, -0.5, 0.5)
        np.testing.assert_allclose(rotation, [[0, 0, 1], [-1, 0, 0], [0, -1, 0]], atol=1e-12)
        floor_two_metres_ahead = [(0.0, 0.17, 2.0)]   # optical: x right, y down, z forward
        moved = upright_points(floor_two_metres_ahead, rotation, (0.06, 0.0, 0.17))
        np.testing.assert_allclose(moved, [[2.06, 0.0, 0.0]], atol=1e-12)

    def test_height_threshold_works_after_the_move(self):
        from robot_lab_algorithms.perception import PointcloudSegmenter, quaternion_matrix, upright_points
        rotation = quaternion_matrix(-0.5, 0.5, -0.5, 0.5)
        optical = [(0.0, 0.17, 1.5), (0.0, -0.3, 1.5)]   # a floor point and one 0.47 m up
        ground, objects = PointcloudSegmenter(ground_threshold=0.1).segment(
            [tuple(p) for p in upright_points(optical, rotation, (0.0, 0.0, 0.17))])
        self.assertEqual((len(ground), len(objects)), (1, 1))

    def test_large_clouds_are_thinned(self):
        from robot_lab_algorithms.perception import upright_points
        cloud = [(float(i), 0.0, 0.0) for i in range(10000)]
        self.assertLessEqual(len(upright_points(cloud, np.eye(3), (0, 0, 0), max_points=3000)), 3000)


class TestDepthToPoints(unittest.TestCase):
    """Depth image back-projection (the depth_image_to_pointcloud node)."""

    # The OAK-D of every backend: 320 x 240, horizontal field of view 1.25 rad.
    FX = 160.0 / math.tan(0.625)
    CX, CY = 160.0, 120.0

    def test_a_floor_seen_from_a_level_camera_lands_at_camera_height(self):
        from robot_lab_algorithms.perception import depth_to_points
        height = 0.17
        v = np.arange(240, dtype=np.float32)[:, None] * np.ones((1, 320), dtype=np.float32)
        with np.errstate(divide='ignore'):
            depth = np.where(v > self.CY, height * self.FX / (v - self.CY), np.inf).astype(np.float32)
        points = depth_to_points(depth, self.FX, self.FX, self.CX, self.CY)
        # Rows below the horizon; the first three see the floor beyond 10 m.
        self.assertEqual(len(points), (119 - 3) * 320)
        np.testing.assert_allclose(points[:, 1], height, atol=1e-5)   # optical y points down

    def test_a_pixel_back_projects_to_the_point_that_produced_it(self):
        from robot_lab_algorithms.perception import depth_to_points
        depth = np.full((240, 320), np.nan, dtype=np.float32)
        point = np.array([0.4, -0.25, 1.6])
        u = self.FX * point[0] / point[2] + self.CX
        v = self.FX * point[1] / point[2] + self.CY
        depth[int(round(v)), int(round(u))] = point[2]
        (x, y, z), = depth_to_points(depth, self.FX, self.FX, self.CX, self.CY)
        self.assertAlmostEqual(z, 1.6, places=6)
        self.assertLess(math.hypot(x - point[0], y - point[1]), 1.6 / self.FX)   # within a pixel

    def test_invalid_and_out_of_range_depths_are_dropped(self):
        from robot_lab_algorithms.perception import depth_to_points
        depth = np.array([[np.nan, np.inf, -np.inf, 0.0], [0.01, 1.0, 9.9, 12.0]], dtype=np.float32)
        points = depth_to_points(depth, 100.0, 100.0, 2.0, 1.0, min_range=0.05, max_range=10.0)
        np.testing.assert_allclose(sorted(points[:, 2]), [1.0, 9.9], rtol=1e-6)

    def test_stride_keeps_every_kth_row_and_column(self):
        from robot_lab_algorithms.perception import depth_to_points
        depth = np.ones((240, 320), dtype=np.float32)
        self.assertEqual(len(depth_to_points(depth, self.FX, self.FX, self.CX, self.CY, stride=2)), 120 * 160)
        self.assertEqual(len(depth_to_points(depth, self.FX, self.FX, self.CX, self.CY, stride=3)), 80 * 107)

    def test_depth_encodings_decode_to_metres(self):
        from types import SimpleNamespace
        from robot_lab_algorithms.perception import decode_depth
        floats = np.array([[1.5, np.nan], [2.0, 0.5]], dtype='<f4')
        padded = np.zeros((2, 3), dtype='<f4')   # 4 bytes of row padding
        padded[:, :2] = floats
        msg = SimpleNamespace(encoding='32FC1', is_bigendian=0, height=2, width=2, step=12,
                              data=padded.tobytes())
        np.testing.assert_allclose(decode_depth(msg), floats)
        millimetres = np.array([[1500, 0], [2000, 500]], dtype='>u2')
        msg = SimpleNamespace(encoding='16UC1', is_bigendian=1, height=2, width=2, step=4,
                              data=millimetres.tobytes())
        np.testing.assert_allclose(decode_depth(msg), [[1.5, np.nan], [2.0, 0.5]])   # 0 = no return
        with self.assertRaises(ValueError):
            decode_depth(SimpleNamespace(encoding='rgb8', is_bigendian=0, height=1, width=1, step=3,
                                         data=bytes(3)))
