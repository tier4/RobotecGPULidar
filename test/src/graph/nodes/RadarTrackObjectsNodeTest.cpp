#include <api/apiCommon.hpp>
#include <helpers/testPointCloud.hpp>

#include <bit>
#include <cmath>
#include <random>

#if RGL_BUILD_ROS2_EXTENSION
#include <rgl/api/extensions/ros2.h>
#endif

class RadarTrackObjectsNodeTest : public RGLTest
{};

template<typename Type, Type MinV, Type MaxV>
Type getRandomValue()
{
	static_assert(std::is_arithmetic_v<Type>, "Template arguments are not numbers.");
	static std::uniform_real_distribution<float> distribution(MinV, MaxV);

	const auto seed = std::random_device{}();
	std::mt19937 generator(seed);

	return distribution(generator);
}

Vec3f getRandomVector()
{
	std::uniform_real_distribution<> distribution(0, 2 * M_PI);

	const auto seed = std::random_device{}();
	std::mt19937 generator(seed);

	double theta = distribution(generator), phi = distribution(generator);
	return Vec3f{std::sin(theta) * std::cos(phi), std::sin(theta) * std::sin(phi), std::cos(theta)};
}

void generateDetectionFields(const Vec3f& clusterCenter, const Vec3f& clusterSpread, size_t clusterPointsCount,
                             Field<ENTITY_ID_I32>::type clusterId, std::vector<Vec3f>& xyz, std::vector<float>& distance,
                             std::vector<float>& azimuth, std::vector<float>& elevation, std::vector<float>& radialSpeed,
                             std::vector<Field<ENTITY_ID_I32>::type>& entityIds,
                             std::vector<Field<ABSOLUTE_VELOCITY_VEC3_F32>::type>& absVelocities,
                             std::vector<Field<RELATIVE_VELOCITY_VEC3_F32>::type>& relVelocities)
{
	const auto clusterXYZ = generateFieldValues(clusterPointsCount, genNormal);
	for (const auto& detectionXYZ : clusterXYZ) {
		const auto worldXYZ = detectionXYZ * clusterSpread + clusterCenter;
		const auto worldSph = worldXYZ.toSpherical();

		xyz.emplace_back(worldXYZ);
		distance.emplace_back(worldSph[0]);
		azimuth.emplace_back(worldSph[1]);
		elevation.emplace_back(worldSph[2]);
		radialSpeed.emplace_back(getRandomValue<float, 4.8f, 5.2f>());
		entityIds.emplace_back(clusterId);
		absVelocities.emplace_back(Vec3f{0});
		relVelocities.emplace_back(Vec3f{0});
	}
}

void generateDetectionCluster(const Vec3f& clusterCenter, const Vec3f& clusterSpread, size_t clusterPointsCount,
                              Field<ENTITY_ID_I32>::type clusterId, TestPointCloud& pointCloud)
{
	std::vector<Vec3f> xyz;
	std::vector<float> distance, azimuth, elevation, radialSpeed;
	std::vector<Field<ENTITY_ID_I32>::type> entityIds;
	std::vector<Field<ABSOLUTE_VELOCITY_VEC3_F32>::type> absVelocities;
	std::vector<Field<RELATIVE_VELOCITY_VEC3_F32>::type> relVelocities;
	generateDetectionFields(clusterCenter, clusterSpread, clusterPointsCount, clusterId, xyz, distance, azimuth, elevation,
	                        radialSpeed, entityIds, absVelocities, relVelocities);

	pointCloud.setFieldValues<XYZ_VEC3_F32>(xyz);
	pointCloud.setFieldValues<DISTANCE_F32>(distance);
	pointCloud.setFieldValues<AZIMUTH_F32>(azimuth);
	pointCloud.setFieldValues<ELEVATION_F32>(elevation);
	pointCloud.setFieldValues<RADIAL_SPEED_F32>(radialSpeed);
	pointCloud.setFieldValues<ENTITY_ID_I32>(entityIds);
	pointCloud.setFieldValues<ABSOLUTE_VELOCITY_VEC3_F32>(absVelocities);
	pointCloud.setFieldValues<RELATIVE_VELOCITY_VEC3_F32>(relVelocities);
}

void generateFixedDetectionClusters(TestPointCloud& pointCloud, size_t clusterCount, size_t clusterPointsCount)
{
	constexpr float centerScale = 10.0f;
	const Vec3f clusterSpread = {1.0f};

	std::vector<Vec3f> xyz;
	std::vector<float> distance, azimuth, elevation, radialSpeed;
	std::vector<Field<ENTITY_ID_I32>::type> entityIds;
	std::vector<Field<ABSOLUTE_VELOCITY_VEC3_F32>::type> absVelocities;
	std::vector<Field<RELATIVE_VELOCITY_VEC3_F32>::type> relVelocities;

	for (int i = 0; i < clusterCount; ++i) {
		const auto angle = i * 2 * M_PI / static_cast<double>(clusterCount);
		const auto clusterCenter = Vec3f{std::cos(angle), std::sin(angle), 0.0f} * centerScale;
		generateDetectionFields(clusterCenter, clusterSpread, clusterPointsCount, i, xyz, distance, azimuth, elevation,
		                        radialSpeed, entityIds, absVelocities, relVelocities);
	}

	pointCloud.setFieldValues<XYZ_VEC3_F32>(xyz);
	pointCloud.setFieldValues<DISTANCE_F32>(distance);
	pointCloud.setFieldValues<AZIMUTH_F32>(azimuth);
	pointCloud.setFieldValues<ELEVATION_F32>(elevation);
	pointCloud.setFieldValues<RADIAL_SPEED_F32>(radialSpeed);
	pointCloud.setFieldValues<ENTITY_ID_I32>(entityIds);
	pointCloud.setFieldValues<ABSOLUTE_VELOCITY_VEC3_F32>(absVelocities);
	pointCloud.setFieldValues<RELATIVE_VELOCITY_VEC3_F32>(relVelocities);
}

void generateRandomDetectionClusters(TestPointCloud& pointCloud, size_t clusterCount, size_t clusterPointsCount)
{
	constexpr float centerScale = 10.0f;
	const Vec3f clusterSpread = {1.0f};
	const Vec3f centerOffset = Vec3f{20.0f, 0.0f, 0.0f};

	std::vector<Vec3f> xyz;
	std::vector<float> distance, azimuth, elevation, radialSpeed;
	std::vector<Field<ENTITY_ID_I32>::type> entityIds;
	std::vector<Field<ABSOLUTE_VELOCITY_VEC3_F32>::type> absVelocities;
	std::vector<Field<RELATIVE_VELOCITY_VEC3_F32>::type> relVelocities;

	for (int i = 0; i < clusterCount; ++i) {
		const auto clusterCenter = getRandomVector() * centerScale + centerOffset;
		generateDetectionFields(clusterCenter, clusterSpread, clusterPointsCount, i, xyz, distance, azimuth, elevation,
		                        radialSpeed, entityIds, absVelocities, relVelocities);
	}

	pointCloud.setFieldValues<XYZ_VEC3_F32>(xyz);
	pointCloud.setFieldValues<DISTANCE_F32>(distance);
	pointCloud.setFieldValues<AZIMUTH_F32>(azimuth);
	pointCloud.setFieldValues<ELEVATION_F32>(elevation);
	pointCloud.setFieldValues<RADIAL_SPEED_F32>(radialSpeed);
	pointCloud.setFieldValues<ENTITY_ID_I32>(entityIds);
	pointCloud.setFieldValues<ABSOLUTE_VELOCITY_VEC3_F32>(absVelocities);
	pointCloud.setFieldValues<RELATIVE_VELOCITY_VEC3_F32>(relVelocities);
}

rgl_radar_object_class_t getObjectClass(const RadarTrackObjectsNode::ObjectState& objectState)
{
	if (objectState.classificationProbabilities.classCar > 0) {
		return RGL_RADAR_CLASS_CAR;
	}
	if (objectState.classificationProbabilities.classTruck > 0) {
		return RGL_RADAR_CLASS_TRUCK;
	}
	if (objectState.classificationProbabilities.classMotorcycle > 0) {
		return RGL_RADAR_CLASS_MOTORCYCLE;
	}
	if (objectState.classificationProbabilities.classBicycle > 0) {
		return RGL_RADAR_CLASS_BICYCLE;
	}
	if (objectState.classificationProbabilities.classPedestrian > 0) {
		return RGL_RADAR_CLASS_PEDESTRIAN;
	}
	if (objectState.classificationProbabilities.classAnimal > 0) {
		return RGL_RADAR_CLASS_ANIMAL;
	}
	if (objectState.classificationProbabilities.classHazard > 0) {
		return RGL_RADAR_CLASS_HAZARD;
	}
	return RGL_RADAR_CLASS_UNKNOWN;
}

// UE5 basis (Z-up, forward=X, left=-Y): orientation and size must follow the configured axes.
TEST_F(RadarTrackObjectsNodeTest, configure_axes_ue5_basis)
{
	rgl_node_t trackObjectsNode = nullptr;
	ASSERT_RGL_SUCCESS(rgl_node_points_radar_track_objects(&trackObjectsNode, 2.0f, 0.5f, 0.5f, 0.5f, 5.0f, 500.0f, 0.01f));
	const rgl_vec3f forward = {1.0f, 0.0f, 0.0f};
	const rgl_vec3f left = {0.0f, -1.0f, 0.0f};
	ASSERT_RGL_SUCCESS(rgl_node_points_radar_track_objects_configure_axes(trackObjectsNode, &forward, &left));

	// Two frames of one cluster moving along +X (UE5 forward) at 10 m/s.
	std::vector<rgl_field_t> pointFields =
	    Node::validatePtr<RadarTrackObjectsNode>(trackObjectsNode)->getRequiredFieldList();
	constexpr size_t detectionsCount = 10;
	constexpr uint64_t frameTimeNs = 100'000'000;
	const Vec3f velocity = {10.0f, 0.0f, 0.0f};

	for (int frame = 0; frame < 2; ++frame) {
		TestPointCloud pointCloud(pointFields, detectionsCount);
		const Vec3f center = Vec3f{10.0f, 0.0f, 0.0f} + velocity * (frame * 0.1f);
		generateDetectionCluster(center, Vec3f{1.0f}, detectionsCount, 1, pointCloud);
		// Override velocities so movement/orientation logic sees the +X motion.
		pointCloud.setFieldValues<ABSOLUTE_VELOCITY_VEC3_F32>(
		    std::vector<Field<ABSOLUTE_VELOCITY_VEC3_F32>::type>(detectionsCount, velocity));
		pointCloud.setFieldValues<RELATIVE_VELOCITY_VEC3_F32>(
		    std::vector<Field<RELATIVE_VELOCITY_VEC3_F32>::type>(detectionsCount, velocity));
		const auto usePointsNode = pointCloud.createUsePointsNode();
		ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(usePointsNode, trackObjectsNode));
		ASSERT_RGL_SUCCESS(rgl_scene_set_time(nullptr, frame * frameTimeNs));
		ASSERT_RGL_SUCCESS(rgl_graph_run(trackObjectsNode));
		ASSERT_RGL_SUCCESS(rgl_graph_node_remove_child(usePointsNode, trackObjectsNode));
	}

	const auto& states = Node::validatePtr<RadarTrackObjectsNode>(trackObjectsNode)->getObjectStates();
	ASSERT_EQ(states.size(), 1);
	// orientation = atan2(dot(v, left), dot(v, forward)) = atan2(0, 10) = 0 for +X motion in UE5 basis.
	EXPECT_NEAR(states.front().orientation.getLastSample(), 0.0f, 1e-3f);
}

// Invalid axes are rejected.
TEST_F(RadarTrackObjectsNodeTest, configure_axes_validation)
{
	rgl_node_t trackObjectsNode = nullptr;
	ASSERT_RGL_SUCCESS(rgl_node_points_radar_track_objects(&trackObjectsNode, 2.0f, 0.5f, 0.5f, 0.5f, 1.0f, 500.0f, 0.01f));
	const rgl_vec3f zero = {0.0f, 0.0f, 0.0f};
	const rgl_vec3f forward = {1.0f, 0.0f, 0.0f};
	EXPECT_EQ(rgl_node_points_radar_track_objects_configure_axes(trackObjectsNode, &zero, &forward), RGL_INVALID_ARGUMENT);
	EXPECT_EQ(rgl_node_points_radar_track_objects_configure_axes(trackObjectsNode, nullptr, &forward), RGL_INVALID_ARGUMENT);
	// Non-orthogonal pair rejected.
	EXPECT_EQ(rgl_node_points_radar_track_objects_configure_axes(trackObjectsNode, &forward, &forward), RGL_INVALID_ARGUMENT);
}

// Default axes (configure_axes NEVER called) must reproduce the legacy Unity-basis behavior
// bit-for-bit: forward={0,0,1}, left={-1,0,0} => orientation = atan2(dot(v,left), dot(v,forward))
// = atan2(-v.x, v.z). This guards the axis refactor (Step 3d) against changing default output.
TEST_F(RadarTrackObjectsNodeTest, default_axes_bit_compatibility)
{
	// Build a fresh tracker, run 2 frames of one cluster moving at `velocity` WITHOUT calling
	// configure_axes, and return the resulting object orientation.
	auto orientationForVelocity = [&](const Vec3f& velocity) -> float {
		rgl_node_t trackObjectsNode = nullptr;
		EXPECT_RGL_SUCCESS(rgl_node_points_radar_track_objects(&trackObjectsNode, 2.0f, 0.5f, 0.5f, 0.5f, 5.0f, 500.0f, 0.01f));
		// NOTE: rgl_node_points_radar_track_objects_configure_axes is intentionally NOT called.

		std::vector<rgl_field_t> pointFields =
		    Node::validatePtr<RadarTrackObjectsNode>(trackObjectsNode)->getRequiredFieldList();
		constexpr size_t detectionsCount = 10;
		constexpr uint64_t frameTimeNs = 100'000'000;

		for (int frame = 0; frame < 2; ++frame) {
			TestPointCloud pointCloud(pointFields, detectionsCount);
			const Vec3f center = Vec3f{10.0f, 0.0f, 0.0f} + velocity * (frame * 0.1f);
			generateDetectionCluster(center, Vec3f{1.0f}, detectionsCount, 1, pointCloud);
			pointCloud.setFieldValues<ABSOLUTE_VELOCITY_VEC3_F32>(
			    std::vector<Field<ABSOLUTE_VELOCITY_VEC3_F32>::type>(detectionsCount, velocity));
			pointCloud.setFieldValues<RELATIVE_VELOCITY_VEC3_F32>(
			    std::vector<Field<RELATIVE_VELOCITY_VEC3_F32>::type>(detectionsCount, velocity));
			const auto usePointsNode = pointCloud.createUsePointsNode();
			EXPECT_RGL_SUCCESS(rgl_graph_node_add_child(usePointsNode, trackObjectsNode));
			EXPECT_RGL_SUCCESS(rgl_scene_set_time(nullptr, frame * frameTimeNs));
			EXPECT_RGL_SUCCESS(rgl_graph_run(trackObjectsNode));
			EXPECT_RGL_SUCCESS(rgl_graph_node_remove_child(usePointsNode, trackObjectsNode));
		}
		const auto& states = Node::validatePtr<RadarTrackObjectsNode>(trackObjectsNode)->getObjectStates();
		EXPECT_EQ(states.size(), 1);
		return states.front().orientation.getLastSample();
	};

	// Legacy forward is +Z: motion along +Z -> orientation = atan2(-0, 10) = 0.
	EXPECT_NEAR(orientationForVelocity(Vec3f{0.0f, 0.0f, 10.0f}), 0.0f, 1e-3f);
	// Motion along -X -> orientation = atan2(-(-10), 0) = atan2(10, 0) = +pi/2.
	EXPECT_NEAR(orientationForVelocity(Vec3f{-10.0f, 0.0f, 0.0f}), static_cast<float>(M_PI) / 2.0f, 1e-3f);
}

// Regression for the component-select fix (FIX-A2): with DEFAULT axes (configure_axes NEVER called),
// orientation must be computed by selecting a single velocity component - NOT via a full Vec3f dot
// product. A dot product canonicalizes signed zero: leftAxis={-1,0,0} dotted with a velocity whose
// x is +0.0f yields (-1*+0.0) + 0 + 0 = +0.0 (the -0.0 is lost to the +0.0 additions). With the
// forward component negative this flips atan2 from -pi (correct/legacy) to +pi. The component-select
// form keeps leftSign * v.x = -0.0, reproducing the legacy atan2(-v.x, v.z) bit-for-bit.
TEST_F(RadarTrackObjectsNodeTest, default_axes_signed_zero_orientation)
{
	// velocity.x == +0.0f (so leftSign * x = -0.0f) and velocity.z < 0 (negative forward component).
	const Vec3f velocity{+0.0f, 0.0f, -1.0f};

	rgl_node_t trackObjectsNode = nullptr;
	ASSERT_RGL_SUCCESS(rgl_node_points_radar_track_objects(&trackObjectsNode, 2.0f, 0.5f, 0.5f, 0.5f, 5.0f, 500.0f, 0.01f));
	// NOTE: rgl_node_points_radar_track_objects_configure_axes is intentionally NOT called (defaults).

	std::vector<rgl_field_t> pointFields =
	    Node::validatePtr<RadarTrackObjectsNode>(trackObjectsNode)->getRequiredFieldList();
	constexpr size_t detectionsCount = 10;
	constexpr uint64_t frameTimeNs = 100'000'000;

	for (int frame = 0; frame < 2; ++frame) {
		TestPointCloud pointCloud(pointFields, detectionsCount);
		const Vec3f center = Vec3f{10.0f, 0.0f, 0.0f} + velocity * (frame * 0.1f);
		generateDetectionCluster(center, Vec3f{1.0f}, detectionsCount, 1, pointCloud);
		pointCloud.setFieldValues<ABSOLUTE_VELOCITY_VEC3_F32>(
		    std::vector<Field<ABSOLUTE_VELOCITY_VEC3_F32>::type>(detectionsCount, velocity));
		pointCloud.setFieldValues<RELATIVE_VELOCITY_VEC3_F32>(
		    std::vector<Field<RELATIVE_VELOCITY_VEC3_F32>::type>(detectionsCount, velocity));
		const auto usePointsNode = pointCloud.createUsePointsNode();
		ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(usePointsNode, trackObjectsNode));
		ASSERT_RGL_SUCCESS(rgl_scene_set_time(nullptr, frame * frameTimeNs));
		ASSERT_RGL_SUCCESS(rgl_graph_run(trackObjectsNode));
		ASSERT_RGL_SUCCESS(rgl_graph_node_remove_child(usePointsNode, trackObjectsNode));
	}

	const auto& states = Node::validatePtr<RadarTrackObjectsNode>(trackObjectsNode)->getObjectStates();
	ASSERT_EQ(states.size(), 1);
	const float orientation = states.front().orientation.getLastSample();

	// Legacy single-component selection: atan2(leftSign * v.x, forwardSign * v.z) = atan2(-0.0f, neg) = -pi.
	// A dot product would have produced atan2(+0.0f, neg) = +pi. Prove the sign of zero survived: the
	// result must be -pi bit-for-bit, and in particular strictly negative (would be +pi under a dot product).
	const float legacyExpected = std::atan2(-0.0f, -1.0f); // == -pi (float)
	EXPECT_LT(orientation, 0.0f);
	EXPECT_EQ(std::bit_cast<uint32_t>(orientation), std::bit_cast<uint32_t>(legacyExpected));
}

TEST_F(RadarTrackObjectsNodeTest, objects_number_test)
{
	constexpr float distanceThreshold = 2.0f;
	constexpr float azimuthThreshold = 0.5f;
	constexpr float elevationThreshold = 0.5f;
	constexpr float radialSpeedThreshold = 0.5f;

	constexpr float maxMatchingDistance = 1.0f;
	constexpr float maxPredictionTimeFrame = 500.0f;
	constexpr float movementSensitivity = 0.01;

	rgl_node_t trackObjectsNode = nullptr;
	ASSERT_RGL_SUCCESS(rgl_node_points_radar_track_objects(&trackObjectsNode, distanceThreshold, azimuthThreshold,
	                                                       elevationThreshold, radialSpeedThreshold, maxMatchingDistance,
	                                                       maxPredictionTimeFrame, movementSensitivity));

	constexpr size_t objectsCount = 5;
	constexpr size_t detectionsCountPerObject = 10;
	std::vector<rgl_field_t> pointFields = Node::validatePtr<RadarTrackObjectsNode>(trackObjectsNode)->getRequiredFieldList();
	TestPointCloud inPointCloud(pointFields, objectsCount * detectionsCountPerObject);
	generateFixedDetectionClusters(inPointCloud, objectsCount, detectionsCountPerObject);

	std::set<Field<ENTITY_ID_I32>::type> uniqueEntityIds;
	for (auto entityId : inPointCloud.getFieldValues<ENTITY_ID_I32>()) {
		uniqueEntityIds.insert(entityId);
	}

	std::vector<Field<ENTITY_ID_I32>::type> entityIds;
	std::vector<rgl_radar_object_class_t> objectClasses;
	for (auto entityId : uniqueEntityIds) {
		// Object class is assigned just in some arbitrary way.
		entityIds.push_back(entityId);
		objectClasses.push_back(static_cast<rgl_radar_object_class_t>(entityId % RGL_RADAR_CLASS_COUNT));
	}
	ASSERT_RGL_SUCCESS(
	    rgl_node_points_radar_set_classes(trackObjectsNode, entityIds.data(), objectClasses.data(), entityIds.size()));

	const auto usePointsNode = inPointCloud.createUsePointsNode();
	ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(usePointsNode, trackObjectsNode));
	ASSERT_RGL_SUCCESS(rgl_graph_run(trackObjectsNode));

	// Verify objects count on the output.
	int32_t detectedObjectsCount = 0, objectsSize = 0;
	ASSERT_RGL_SUCCESS(rgl_graph_get_result_size(trackObjectsNode, XYZ_VEC3_F32, &detectedObjectsCount, &objectsSize));
	ASSERT_EQ(detectedObjectsCount, objectsCount);

	// Verify object classes - matching between entity ids and object classes is hold internally but not exposed through public interface.
	// Object states are not directly connected to entities - they have their own ids. These are reasons behind following checkouts.
	auto trackObjectsNodePtr = Node::validatePtr<RadarTrackObjectsNode>(trackObjectsNode);
	const auto& objectStates = trackObjectsNodePtr->getObjectStates();
	std::unordered_map<rgl_radar_object_class_t, int> objectClassDeclaredCounts, objectClassDetectedCounts;
	for (auto objectClass : objectClasses) {
		++objectClassDeclaredCounts[objectClass];
	}
	for (const auto& objectState : objectStates) {
		++objectClassDetectedCounts[getObjectClass(objectState)];
	}
	for (const auto& declaredClassCounts : objectClassDeclaredCounts) {
		const auto it = objectClassDetectedCounts.find(declaredClassCounts.first);
		ASSERT_TRUE(it != objectClassDetectedCounts.cend());
		ASSERT_EQ(it->second, declaredClassCounts.second);
	}
}

TEST_F(RadarTrackObjectsNodeTest, tracking_kinematic_object_test)
{
	constexpr float distanceThreshold = 2.0f;
	constexpr float azimuthThreshold = 0.5f;
	constexpr float elevationThreshold = 0.5f;
	constexpr float radialSpeedThreshold = 0.5f;

	constexpr float maxMatchingDistance = 1.0f;
	constexpr float maxPredictionTimeFrame = 500.0f;
	constexpr float movementSensitivity = 0.01;

	rgl_node_t trackObjectsNode = nullptr;
	ASSERT_RGL_SUCCESS(rgl_node_points_radar_track_objects(&trackObjectsNode, distanceThreshold, azimuthThreshold,
	                                                       elevationThreshold, radialSpeedThreshold, maxMatchingDistance,
	                                                       maxPredictionTimeFrame, movementSensitivity));

	constexpr size_t detectionsCount = 10;
	const Vec3f clusterSpread = {1.0f};
	const Vec3f& initialCloudTranslation = Vec3f{5.0f, -3.0f, 0.0f};
	const Vec3f iterationTranslation = Vec3f{0.0f, 0.1f, 0.0f};
	const uint64_t frameTimeNs = 5 * 1e6; // ms

	const int numberOfIterations = 60;
	int iterationCounter = 0;
	while (iterationCounter < numberOfIterations) {
		auto trackObjectsNodePtr = Node::validatePtr<RadarTrackObjectsNode>(trackObjectsNode);
		TestPointCloud inPointCloud(trackObjectsNodePtr->getRequiredFieldList(), detectionsCount);
		generateDetectionCluster(initialCloudTranslation + static_cast<float>(iterationCounter) * iterationTranslation,
		                         clusterSpread, detectionsCount, 0, inPointCloud);

		auto usePointsNode = inPointCloud.createUsePointsNode();
		ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(usePointsNode, trackObjectsNode));

		ASSERT_RGL_SUCCESS(rgl_scene_set_time(nullptr, iterationCounter * frameTimeNs));
		ASSERT_RGL_SUCCESS(rgl_graph_run(trackObjectsNode));

		ASSERT_RGL_SUCCESS(rgl_graph_node_remove_child(usePointsNode, trackObjectsNode));

		{
			const auto& objectStates = trackObjectsNodePtr->getObjectStates();
			ASSERT_EQ(objectStates.size(),
			          1); // Only one group of detections is generated, and they are assumed to be part of the same object.

			const auto& checkedObjectState = objectStates.front();
			ASSERT_NEAR(checkedObjectState.lastMeasuredTime, 1e-6 * iterationCounter * frameTimeNs, 1e-6);

			if (iterationCounter > 0) {
				ASSERT_EQ(checkedObjectState.objectStatus, RadarTrackObjectsNode::ObjectStatus::Measured);
				// Fix providing absolute velocity to make it work
				// ASSERT_EQ(checkedObjectState.movementStatus, RadarTrackObjectsNode::MovementStatus::Moved);
			}
		}

		++iterationCounter;
	}
}

#if RGL_BUILD_ROS2_EXTENSION
#include <rgl/api/extensions/ros2.h>
TEST_F(RadarTrackObjectsNodeTest, creating_random_objects_test)
{
	GTEST_SKIP_("Debug test on development stage.");

	std::vector<rgl_field_t> fields{XYZ_VEC3_F32};

	constexpr float distanceThreshold = 2.0f;
	constexpr float azimuthThreshold = 0.1f;
	constexpr float elevationThreshold = 0.1f;
	constexpr float radialSpeedThreshold = 0.5f;

	constexpr float maxMatchingDistance = 1.0f;
	constexpr float maxPredictionTimeFrame = 500.0f;
	constexpr float movementSensitivity = 0.01;

	size_t iterationCounter = 0;
	while (true) {
		// Setup objects tracking node
		rgl_node_t trackObjectsNode = nullptr, ros2DetectionsNode = nullptr, ros2ObjectsNode = nullptr,
		           detectionsFormat = nullptr, objectsFormat = nullptr;
		ASSERT_RGL_SUCCESS(rgl_node_points_radar_track_objects(&trackObjectsNode, distanceThreshold, azimuthThreshold,
		                                                       elevationThreshold, radialSpeedThreshold, maxMatchingDistance,
		                                                       maxPredictionTimeFrame, movementSensitivity));
		ASSERT_RGL_SUCCESS(rgl_node_points_ros2_publish(&ros2DetectionsNode, "radar_detections", "world"));
		ASSERT_RGL_SUCCESS(rgl_node_points_ros2_publish(&ros2ObjectsNode, "radar_objects", "world"));
		ASSERT_RGL_SUCCESS(rgl_node_points_format(&detectionsFormat, fields.data(), fields.size()));
		ASSERT_RGL_SUCCESS(rgl_node_points_format(&objectsFormat, fields.data(), fields.size()));

		const size_t objectsCount = getRandomValue<int, 5, 10>();
		const size_t detectionsCountPerObject = getRandomValue<int, 10, 20>();
		std::vector<rgl_field_t> pointFields =
		    Node::validatePtr<RadarTrackObjectsNode>(trackObjectsNode)->getRequiredFieldList();
		TestPointCloud inPointCloud(pointFields, objectsCount * detectionsCountPerObject);

		generateRandomDetectionClusters(inPointCloud, objectsCount, detectionsCountPerObject);

		const auto usePointsNode = inPointCloud.createUsePointsNode();
		ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(usePointsNode, trackObjectsNode));

		ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(usePointsNode, detectionsFormat));
		ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(detectionsFormat, ros2DetectionsNode));

		ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(trackObjectsNode, objectsFormat));
		ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(objectsFormat, ros2ObjectsNode));

		ASSERT_RGL_SUCCESS(rgl_graph_run(trackObjectsNode));
		std::this_thread::sleep_for(std::chrono::milliseconds(1000));

		int32_t detectedObjectsCount = 0, objectsSize = 0;
		rgl_graph_get_result_size(trackObjectsNode, fields.at(0), &detectedObjectsCount, &objectsSize);

		if (detectedObjectsCount != objectsCount) {
			printf("[%lu] Detected / given objects: %d / %lu\n", iterationCounter++, detectedObjectsCount, objectsCount);
		}

		EXPECT_RGL_SUCCESS(rgl_cleanup());
	}
}

TEST_F(RadarTrackObjectsNodeTest, tracking_objects_test)
{
	GTEST_SKIP_("Debug test on development stage.");

	std::vector<rgl_field_t> detectionFields{XYZ_VEC3_F32};
	std::vector<rgl_field_t> objectFields{XYZ_VEC3_F32, ENTITY_ID_I32};

	constexpr float distanceThreshold = 2.0f;
	constexpr float azimuthThreshold = 0.1f;
	constexpr float elevationThreshold = 0.1f;
	constexpr float radialSpeedThreshold = 0.5f;

	constexpr float maxMatchingDistance = 1.0f;
	constexpr float maxPredictionTimeFrame = 500.0f;
	constexpr float movementSensitivity = 0.01;

	// Setup objects tracking node
	rgl_node_t trackObjectsNode = nullptr, ros2DetectionsNode = nullptr, ros2ObjectsNode = nullptr, detectionsFormat = nullptr,
	           objectsFormat = nullptr;
	ASSERT_RGL_SUCCESS(rgl_node_points_radar_track_objects(&trackObjectsNode, distanceThreshold, azimuthThreshold,
	                                                       elevationThreshold, radialSpeedThreshold, maxMatchingDistance,
	                                                       maxPredictionTimeFrame, movementSensitivity));
	ASSERT_RGL_SUCCESS(rgl_node_points_ros2_publish(&ros2DetectionsNode, "radar_detections", "world"));
	ASSERT_RGL_SUCCESS(rgl_node_points_ros2_publish(&ros2ObjectsNode, "radar_objects", "world"));
	ASSERT_RGL_SUCCESS(rgl_node_points_format(&detectionsFormat, detectionFields.data(), detectionFields.size()));
	ASSERT_RGL_SUCCESS(rgl_node_points_format(&objectsFormat, objectFields.data(), objectFields.size()));

	constexpr size_t objectsCount = 5;
	constexpr size_t detectionsCountPerObject = 10;
	std::vector<rgl_field_t> pointFields = Node::validatePtr<RadarTrackObjectsNode>(trackObjectsNode)->getRequiredFieldList();
	TestPointCloud inPointCloud(pointFields, objectsCount * detectionsCountPerObject);

	generateFixedDetectionClusters(inPointCloud, objectsCount, detectionsCountPerObject);

	auto usePointsNode = inPointCloud.createUsePointsNode();
	ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(usePointsNode, trackObjectsNode));

	ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(usePointsNode, detectionsFormat));
	ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(detectionsFormat, ros2DetectionsNode));

	ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(trackObjectsNode, objectsFormat));
	ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(objectsFormat, ros2ObjectsNode));

	const uint64_t frameTime = 5 * 1e6; // ms
	int iterationCounter = 0;
	while (true) {
		ASSERT_RGL_SUCCESS(rgl_scene_set_time(nullptr, iterationCounter * frameTime));
		ASSERT_RGL_SUCCESS(rgl_graph_run(trackObjectsNode));

		std::this_thread::sleep_for(std::chrono::milliseconds(1000));

		rgl_graph_node_remove_child(usePointsNode, trackObjectsNode);
		rgl_graph_node_remove_child(usePointsNode, detectionsFormat);

		inPointCloud.transform(Mat3x4f::rotationDeg(0.0f, 0.0f, 5.0f));
		usePointsNode = inPointCloud.createUsePointsNode();

		ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(usePointsNode, trackObjectsNode));
		ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(usePointsNode, detectionsFormat));

		++iterationCounter;
	}
}
#endif

TEST_F(RadarTrackObjectsNodeTest, tracks_survive_zero_detection_frames)
{
	// Tracker with short prediction window so the lost transition is testable.
	constexpr float maxPredictionTimeFrame = 200.0f; // ms
	constexpr uint64_t frameTimeNs = 100'000'000;    // 100 ms
	rgl_node_t trackObjectsNode = nullptr;
	ASSERT_RGL_SUCCESS(rgl_node_points_radar_track_objects(&trackObjectsNode, 2.0f, 0.5f, 0.5f, 0.5f, 1.0f,
	                                                       maxPredictionTimeFrame, 0.01f));

	rgl_node_t compactNode = nullptr;
	ASSERT_RGL_SUCCESS(rgl_node_points_compact_by_field(&compactNode, IS_HIT_I32));
	ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(compactNode, trackObjectsNode));

	// Required fields + IS_HIT_I32 so that compact can drop everything in the "empty" frame.
	std::vector<rgl_field_t> pointFields =
	    Node::validatePtr<RadarTrackObjectsNode>(trackObjectsNode)->getRequiredFieldList();
	pointFields.push_back(IS_HIT_I32);

	constexpr size_t detectionsCount = 10;
	auto makeFrame = [&](int32_t isHit) {
		TestPointCloud pointCloud(pointFields, detectionsCount);
		generateDetectionCluster(Vec3f{10.0f, 0.0f, 0.0f}, Vec3f{1.0f}, detectionsCount, /*clusterId=*/1, pointCloud);
		pointCloud.setFieldValues<IS_HIT_I32>(std::vector<Field<IS_HIT_I32>::type>(detectionsCount, isHit));
		return pointCloud;
	};

	auto trackObjectsNodePtr = Node::validatePtr<RadarTrackObjectsNode>(trackObjectsNode);
	uint64_t time = 0;

	// Frame 1: detections present -> one tracked object.
	{
		TestPointCloud frame = makeFrame(1);
		const auto usePointsNode = frame.createUsePointsNode();
		ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(usePointsNode, compactNode));
		ASSERT_RGL_SUCCESS(rgl_scene_set_time(nullptr, time));
		ASSERT_RGL_SUCCESS(rgl_graph_run(trackObjectsNode));
		// rgl_graph_run() is asynchronous; remove_child() forces a full graph sync (see Node::removeChild),
		// so it must happen before inspecting trackObjectsNode's internal state below.
		ASSERT_RGL_SUCCESS(rgl_graph_node_remove_child(usePointsNode, compactNode));
		ASSERT_EQ(trackObjectsNodePtr->getObjectStates().size(), 1);
	}

	// Frame 2: zero detections while a track exists -> must NOT crash; object becomes Predicted.
	{
		TestPointCloud frame = makeFrame(0);
		const auto usePointsNode = frame.createUsePointsNode();
		ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(usePointsNode, compactNode));
		time += frameTimeNs;
		ASSERT_RGL_SUCCESS(rgl_scene_set_time(nullptr, time));
		ASSERT_RGL_SUCCESS(rgl_graph_run(trackObjectsNode));
		{
			// rgl_graph_run() is asynchronous; synchronize trackObjectsNode before inspecting its
			// internal state below (usePointsNode/compactNode stay attached for the frames that follow).
			int32_t syncCount = -1, syncSize = -1;
			ASSERT_RGL_SUCCESS(rgl_graph_get_result_size(trackObjectsNode, XYZ_VEC3_F32, &syncCount, &syncSize));
		}
		const auto& states = trackObjectsNodePtr->getObjectStates();
		ASSERT_EQ(states.size(), 1);
		ASSERT_EQ(states.front().objectStatus, RadarTrackObjectsNode::ObjectStatus::Predicted);

		// Frame 3..N: keep zero detections past maxPredictionTimeFrame -> object is lost, publish continues.
		for (int i = 0; i < 3; ++i) {
			time += frameTimeNs;
			ASSERT_RGL_SUCCESS(rgl_scene_set_time(nullptr, time));
			ASSERT_RGL_SUCCESS(rgl_graph_run(trackObjectsNode));
		}

		// Output is still queryable (empty) - publish continuity. This also synchronizes trackObjectsNode
		// before inspecting its internal state below (rgl_graph_run() is asynchronous).
		int32_t count = -1, size = -1;
		ASSERT_RGL_SUCCESS(rgl_graph_get_result_size(trackObjectsNode, XYZ_VEC3_F32, &count, &size));
		ASSERT_EQ(count, 0);
		ASSERT_TRUE(trackObjectsNodePtr->getObjectStates().empty());
		ASSERT_RGL_SUCCESS(rgl_graph_node_remove_child(usePointsNode, compactNode));
	}
}

// Frame with detections -> zero -> detections again: tracking resumes with a new object.
TEST_F(RadarTrackObjectsNodeTest, tracking_resumes_after_zero_detection_frame)
{
	rgl_node_t trackObjectsNode = nullptr;
	ASSERT_RGL_SUCCESS(rgl_node_points_radar_track_objects(&trackObjectsNode, 2.0f, 0.5f, 0.5f, 0.5f, 1.0f, 200.0f, 0.01f));
	rgl_node_t compactNode = nullptr;
	ASSERT_RGL_SUCCESS(rgl_node_points_compact_by_field(&compactNode, IS_HIT_I32));
	ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(compactNode, trackObjectsNode));

	std::vector<rgl_field_t> pointFields =
	    Node::validatePtr<RadarTrackObjectsNode>(trackObjectsNode)->getRequiredFieldList();
	pointFields.push_back(IS_HIT_I32);
	constexpr size_t detectionsCount = 10;

	auto runFrame = [&](int32_t isHit, uint64_t timeNs) {
		TestPointCloud pointCloud(pointFields, detectionsCount);
		generateDetectionCluster(Vec3f{10.0f, 0.0f, 0.0f}, Vec3f{1.0f}, detectionsCount, 1, pointCloud);
		pointCloud.setFieldValues<IS_HIT_I32>(std::vector<Field<IS_HIT_I32>::type>(detectionsCount, isHit));
		const auto usePointsNode = pointCloud.createUsePointsNode();
		ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(usePointsNode, compactNode));
		ASSERT_RGL_SUCCESS(rgl_scene_set_time(nullptr, timeNs));
		ASSERT_RGL_SUCCESS(rgl_graph_run(trackObjectsNode));
		ASSERT_RGL_SUCCESS(rgl_graph_node_remove_child(usePointsNode, compactNode));
	};

	runFrame(1, 0);            // establish track
	runFrame(0, 100'000'000);  // zero detections
	runFrame(1, 200'000'000);  // detections return
	auto trackObjectsNodePtr = Node::validatePtr<RadarTrackObjectsNode>(trackObjectsNode);
	ASSERT_GE(trackObjectsNodePtr->getObjectStates().size(), 1);
}

#if RGL_BUILD_ROS2_EXTENSION
// Publish-continuity: exercise the REAL ROS2 RadarTracks publisher across the zero-detection
// sequence. rgl_graph_run must succeed on EVERY frame, including after all tracks are lost.
// Requires the ROS2-extension build (same as Task 3). Modeled on Ros2PublishRadarScanNodeTest.
TEST_F(RadarTrackObjectsNodeTest, publish_ros2_radartracks_survives_zero_detections)
{
	rgl_node_t trackObjectsNode = nullptr;
	ASSERT_RGL_SUCCESS(rgl_node_points_radar_track_objects(&trackObjectsNode, 2.0f, 0.5f, 0.5f, 0.5f, 1.0f, 200.0f, 0.01f));
	rgl_node_t compactNode = nullptr;
	ASSERT_RGL_SUCCESS(rgl_node_points_compact_by_field(&compactNode, IS_HIT_I32));

	// Identity change-of-basis (row-major 3x4).
	rgl_mat3x4f identity;
	for (int r = 0; r < 3; ++r) {
		for (int c = 0; c < 4; ++c) {
			identity.value[r][c] = (r == c) ? 1.0f : 0.0f;
		}
	}
	rgl_node_t publishNode = nullptr;
	ASSERT_RGL_SUCCESS(rgl_node_publish_ros2_radartracks(
	    &publishNode, "test_radar_tracks", "world",
	    QOS_POLICY_RELIABILITY_BEST_EFFORT, QOS_POLICY_DURABILITY_VOLATILE, QOS_POLICY_HISTORY_KEEP_LAST, 1,
	    &identity));

	ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(compactNode, trackObjectsNode));
	ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(trackObjectsNode, publishNode));

	std::vector<rgl_field_t> pointFields =
	    Node::validatePtr<RadarTrackObjectsNode>(trackObjectsNode)->getRequiredFieldList();
	pointFields.push_back(IS_HIT_I32);
	constexpr size_t detectionsCount = 10;
	constexpr uint64_t frameTimeNs = 100'000'000;
	uint64_t time = 0;

	auto runFrame = [&](int32_t isHit) {
		TestPointCloud pointCloud(pointFields, detectionsCount);
		generateDetectionCluster(Vec3f{10.0f, 0.0f, 0.0f}, Vec3f{1.0f}, detectionsCount, 1, pointCloud);
		pointCloud.setFieldValues<IS_HIT_I32>(std::vector<Field<IS_HIT_I32>::type>(detectionsCount, isHit));
		const auto usePointsNode = pointCloud.createUsePointsNode();
		ASSERT_RGL_SUCCESS(rgl_graph_node_add_child(usePointsNode, compactNode));
		ASSERT_RGL_SUCCESS(rgl_scene_set_time(nullptr, time));
		// The publisher node runs as part of the graph; it must not throw on any frame.
		ASSERT_RGL_SUCCESS(rgl_graph_run(trackObjectsNode));
		ASSERT_RGL_SUCCESS(rgl_graph_node_remove_child(usePointsNode, compactNode));
		time += frameTimeNs;
	};

	runFrame(1);                 // establish a track -> publish one track
	for (int i = 0; i < 5; ++i) {
		runFrame(0);             // zero detections past prediction window -> track lost -> publish empty
	}
	// Every frame (incl. after all tracks were lost) ran the publisher without error.
	ASSERT_TRUE(Node::validatePtr<RadarTrackObjectsNode>(trackObjectsNode)->getObjectStates().empty());
}
#endif // RGL_BUILD_ROS2_EXTENSION
