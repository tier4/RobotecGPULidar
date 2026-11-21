#include <RGLFields.hpp>
#include <helpers/commonHelpers.hpp>
#include <helpers/lidarHelpers.hpp>
#include <helpers/sceneHelpers.hpp>
#include <helpers/testPointCloud.hpp>
class LidarVisibilityTest : public RGLTest
{
public:
	std::vector<rgl_field_t> fields = {XYZ_VEC3_F32, IS_HIT_I32, DISTANCE_F32,};
};

TEST_F(LidarVisibilityTest, UseCase)
{
	// Scene
	rgl_entity_t smallCube = makeEntity(makeCubeMesh());
	rgl_mat3x4f smallCubePose = Mat3x4f::TRS(Vec3f(0, 0, 0), Vec3f(0, 0, 0), Vec3f(1, 1, 1)).toRGL();
	EXPECT_RGL_SUCCESS(rgl_entity_set_transform(smallCube, &smallCubePose));

	rgl_entity_t midCube = makeEntity(makeCubeMesh());
	rgl_mat3x4f midCubePose = Mat3x4f::TRS(Vec3f(0, 0, 4), Vec3f(0, 0, 0), Vec3f(1, 1, 1)).toRGL();
	EXPECT_RGL_SUCCESS(rgl_entity_set_transform(midCube, &midCubePose));


	rgl_entity_t bigCube = makeEntity(makeCubeMesh());
	rgl_mat3x4f bigCubePose = Mat3x4f::TRS(Vec3f(0, 0, 11), Vec3f(0, 0, 0), Vec3f(1, 1, 1)).toRGL();
	EXPECT_RGL_SUCCESS(rgl_entity_set_transform(bigCube, &bigCubePose));

	// Rays
	std::vector<rgl_mat3x4f> rays = makeGridOfParallelRays(Vec2f(0, 0), Vec2f(0, 0), Vec2i(1, 1));

	rgl_node_t useRaysNode = nullptr;
	rgl_node_t raytraceNode = nullptr;
	rgl_node_t compactNode = nullptr;
	rgl_node_t yieldNode = nullptr;

	// Prepare graph
	EXPECT_RGL_SUCCESS(rgl_node_rays_from_mat3x4f(&useRaysNode, rays.data(), rays.size()));
	EXPECT_RGL_SUCCESS(rgl_node_raytrace(&raytraceNode, nullptr));
	EXPECT_RGL_SUCCESS(rgl_node_points_compact_by_field(&compactNode, IS_HIT_I32));
	EXPECT_RGL_SUCCESS(rgl_node_points_yield(&yieldNode, fields.data(), fields.size()));

	EXPECT_RGL_SUCCESS(rgl_graph_node_add_child(useRaysNode, raytraceNode));
	EXPECT_RGL_SUCCESS(rgl_graph_node_add_child(raytraceNode, compactNode));
	EXPECT_RGL_SUCCESS(rgl_graph_node_add_child(compactNode, yieldNode));

	EXPECT_RGL_SUCCESS(rgl_node_raytrace_configure_id(raytraceNode, -2));

	EXPECT_RGL_SUCCESS(rgl_entity_set_ignored_by_sensor(smallCube, -2));
	EXPECT_RGL_SUCCESS(rgl_entity_set_ignored_by_sensor(midCube, -2));

	EXPECT_RGL_SUCCESS(rgl_graph_run(raytraceNode));

	TestPointCloud outputPointCloud = TestPointCloud::createFromNode(yieldNode, fields);
	auto cloudSize = outputPointCloud.getPointCount();
	EXPECT_EQ(cloudSize, 1);

	auto distances = outputPointCloud.getFieldValues<DISTANCE_F32>();
	EXPECT_NEAR(distances[0], 10.0, 0.0001);
}
// A sensor that ignores a whole vehicle (not just its own housing) can pass many skipped faces in a row.
// Each of the cubes below has two faces on the ray, so these rays cross 200 ignored faces.
namespace {
constexpr int IGNORED_SENSOR_ID = -2;
constexpr int IGNORED_CUBE_COUNT = 100;
constexpr float TARGET_DISTANCE = 3.0f * IGNORED_CUBE_COUNT + 9.0f; // Front face of the target cube, behind the last ignored cube.

void spawnIgnoredCubes(int count = IGNORED_CUBE_COUNT)
{
	for (int i = 1; i <= count; ++i) {
		rgl_entity_t cube = makeEntity(makeCubeMesh());
		rgl_mat3x4f pose = Mat3x4f::TRS(Vec3f(0, 0, 3.0f * i), Vec3f(0, 0, 0), Vec3f(1, 1, 1)).toRGL();
		EXPECT_RGL_SUCCESS(rgl_entity_set_transform(cube, &pose));
		EXPECT_RGL_SUCCESS(rgl_entity_set_ignored_by_sensor(cube, IGNORED_SENSOR_ID));
	}
}

void spawnTargetCube(float distance = TARGET_DISTANCE)
{
	rgl_entity_t target = makeEntity(makeCubeMesh());
	rgl_mat3x4f pose = Mat3x4f::TRS(Vec3f(0, 0, distance + 1.0f), Vec3f(0, 0, 0), Vec3f(1, 1, 1)).toRGL();
	EXPECT_RGL_SUCCESS(rgl_entity_set_transform(target, &pose));
}

struct SingleRayGraph
{
	rgl_node_t useRays = nullptr;
	rgl_node_t offsets = nullptr;
	rgl_node_t raytrace = nullptr;
	rgl_node_t compact = nullptr;
	rgl_node_t yield = nullptr;

	rgl_node_t range = nullptr;

	SingleRayGraph(const std::vector<rgl_field_t>& fields, std::optional<int> sensorId, bool withTimeOffset,
	               std::optional<rgl_vec2f> rayRange = std::nullopt, bool compactHits = true)
	{
		std::vector<rgl_mat3x4f> rays = makeGridOfParallelRays(Vec2f(0, 0), Vec2f(0, 0), Vec2i(1, 1));
		EXPECT_RGL_SUCCESS(rgl_node_rays_from_mat3x4f(&useRays, rays.data(), rays.size()));
		EXPECT_RGL_SUCCESS(rgl_node_raytrace(&raytrace, nullptr));
		EXPECT_RGL_SUCCESS(rgl_node_points_yield(&yield, fields.data(), fields.size()));
		rgl_node_t last = useRays;
		if (rayRange.has_value()) {
			EXPECT_RGL_SUCCESS(rgl_node_rays_set_range(&range, &rayRange.value(), 1));
			EXPECT_RGL_SUCCESS(rgl_graph_node_add_child(last, range));
			last = range;
		}
		if (withTimeOffset) {
			const float offsetMs = -50.0f;
			EXPECT_RGL_SUCCESS(rgl_node_rays_set_time_offsets(&offsets, &offsetMs, 1));
			EXPECT_RGL_SUCCESS(rgl_graph_node_add_child(last, offsets));
			last = offsets;
		}
		EXPECT_RGL_SUCCESS(rgl_graph_node_add_child(last, raytrace));
		if (compactHits) {
			EXPECT_RGL_SUCCESS(rgl_node_points_compact_by_field(&compact, IS_HIT_I32));
			EXPECT_RGL_SUCCESS(rgl_graph_node_add_child(raytrace, compact));
			EXPECT_RGL_SUCCESS(rgl_graph_node_add_child(compact, yield));
		} else {
			EXPECT_RGL_SUCCESS(rgl_graph_node_add_child(raytrace, yield));
		}
		if (sensorId.has_value()) {
			EXPECT_RGL_SUCCESS(rgl_node_raytrace_configure_id(raytrace, sensorId.value()));
		}
	}
};
} // namespace

TEST_F(LidarVisibilityTest, ManyIgnoredFacesAreSkipped)
{
	spawnIgnoredCubes();
	spawnTargetCube();
	SingleRayGraph graph(fields, IGNORED_SENSOR_ID, false);

	ASSERT_RGL_SUCCESS(rgl_graph_run(graph.raytrace));

	TestPointCloud cloud = TestPointCloud::createFromNode(graph.yield, fields);
	ASSERT_EQ(cloud.getPointCount(), 1);
	EXPECT_NEAR(cloud.getFieldValues<DISTANCE_F32>()[0], TARGET_DISTANCE, 1e-3);
}

TEST_F(LidarVisibilityTest, ManyIgnoredFacesWithNothingBehindGiveNoHit)
{
	spawnIgnoredCubes();
	SingleRayGraph graph(fields, IGNORED_SENSOR_ID, false);

	ASSERT_RGL_SUCCESS(rgl_graph_run(graph.raytrace));

	TestPointCloud cloud = TestPointCloud::createFromNode(graph.yield, fields);
	EXPECT_EQ(cloud.getPointCount(), 0);
}

TEST_F(LidarVisibilityTest, OtherSensorIdStillSeesIgnoredEntities)
{
	spawnIgnoredCubes();
	spawnTargetCube();
	SingleRayGraph graph(fields, -3, false);

	ASSERT_RGL_SUCCESS(rgl_graph_run(graph.raytrace));

	TestPointCloud cloud = TestPointCloud::createFromNode(graph.yield, fields);
	ASSERT_EQ(cloud.getPointCount(), 1);
	EXPECT_NEAR(cloud.getFieldValues<DISTANCE_F32>()[0], 2.0f, 1e-3); // Front face of the first cube.
}

TEST_F(LidarVisibilityTest, ManyIgnoredFacesAreSkippedByBeamSamples)
{
	spawnIgnoredCubes();
	spawnTargetCube();
	SingleRayGraph graph(fields, IGNORED_SENSOR_ID, false);
	const float divergenceRad = 0.001f;
	ASSERT_RGL_SUCCESS(rgl_node_raytrace_configure_beam_divergence(graph.raytrace, divergenceRad, divergenceRad));
	ASSERT_RGL_SUCCESS(rgl_node_raytrace_configure_return_mode(graph.raytrace, RGL_RETURN_FIRST));

	ASSERT_RGL_SUCCESS(rgl_graph_run(graph.raytrace));

	TestPointCloud cloud = TestPointCloud::createFromNode(graph.yield, fields);
	ASSERT_EQ(cloud.getPointCount(), 1);
	EXPECT_NEAR(cloud.getFieldValues<DISTANCE_F32>()[0], TARGET_DISTANCE, 1e-2);
}

TEST_F(LidarVisibilityTest, ManyIgnoredFacesAreSkippedWithVelocityDistortion)
{
	spawnIgnoredCubes();
	spawnTargetCube();
	SingleRayGraph graph(fields, IGNORED_SENSOR_ID, true);
	// Moving forward at 2 m/s, the ray fired 50 ms earlier starts 0.1 m behind the sensor's current position.
	const rgl_vec3f linearVelocity = {0.0f, 0.0f, 2.0f};
	const rgl_vec3f angularVelocity = {0.0f, 0.0f, 0.0f};
	ASSERT_RGL_SUCCESS(rgl_node_raytrace_configure_velocity(graph.raytrace, &linearVelocity, &angularVelocity));
	ASSERT_RGL_SUCCESS(rgl_node_raytrace_configure_distortion(graph.raytrace, true));

	ASSERT_RGL_SUCCESS(rgl_graph_run(graph.raytrace));

	TestPointCloud cloud = TestPointCloud::createFromNode(graph.yield, fields);
	ASSERT_EQ(cloud.getPointCount(), 1);
	EXPECT_NEAR(cloud.getFieldValues<DISTANCE_F32>()[0], TARGET_DISTANCE + 0.1f, 1e-3);
}

TEST_F(LidarVisibilityTest, SamplesPassExactlyTheIgnoredFacesLimit)
{
	int32_t limit = 0;
	ASSERT_RGL_SUCCESS(rgl_get_ignored_faces_limit(&limit));
	ASSERT_EQ(limit % 2, 0);
	const int cubeCount = limit / 2; // Exactly `limit` faces.
	spawnIgnoredCubes(cubeCount);
	const float targetDistance = 3.0f * cubeCount + 9.0f;
	spawnTargetCube(targetDistance);
	SingleRayGraph graph(fields, IGNORED_SENSOR_ID, false);

	ASSERT_RGL_SUCCESS(rgl_graph_run(graph.raytrace));

	TestPointCloud cloud = TestPointCloud::createFromNode(graph.yield, fields);
	ASSERT_EQ(cloud.getPointCount(), 1);
	EXPECT_NEAR(cloud.getFieldValues<DISTANCE_F32>()[0], targetDistance, 1e-2);
}

TEST_F(LidarVisibilityTest, SamplesBeyondTheIgnoredFacesLimitAreFarNonHits)
{
	int32_t limit = 0;
	ASSERT_RGL_SUCCESS(rgl_get_ignored_faces_limit(&limit));
	const int cubeCount = limit / 2 + 1; // Two faces more than the limit.
	spawnIgnoredCubes(cubeCount);
	spawnTargetCube(3.0f * cubeCount + 9.0f);
	SingleRayGraph graph(fields, IGNORED_SENSOR_ID, false, std::nullopt, false);
	const float nearNonHit = 0.5f;
	const float farNonHit = 123.0f;
	ASSERT_RGL_SUCCESS(rgl_node_raytrace_configure_non_hits(graph.raytrace, nearNonHit, farNonHit));

	ASSERT_RGL_SUCCESS(rgl_graph_run(graph.raytrace));

	TestPointCloud cloud = TestPointCloud::createFromNode(graph.yield, fields);
	ASSERT_EQ(cloud.getPointCount(), 1);
	EXPECT_EQ(cloud.getFieldValues<IS_HIT_I32>()[0], 0);
	EXPECT_EQ(cloud.getFieldValues<DISTANCE_F32>()[0], farNonHit);
}

TEST_F(LidarVisibilityTest, MaxRangeCountsTheDistanceAlreadyTravelledThroughIgnoredFaces)
{
	spawnIgnoredCubes();
	spawnTargetCube();
	// The range ends before the target, but after the last ignored face (z = 301).
	const rgl_vec2f range = {0.0f, TARGET_DISTANCE - 5.0f};
	SingleRayGraph graph(fields, IGNORED_SENSOR_ID, false, range);

	ASSERT_RGL_SUCCESS(rgl_graph_run(graph.raytrace));

	TestPointCloud cloud = TestPointCloud::createFromNode(graph.yield, fields);
	EXPECT_EQ(cloud.getPointCount(), 0);
}

TEST_F(LidarVisibilityTest, MaxRangeBeyondTheTargetStillHitsIt)
{
	spawnIgnoredCubes();
	spawnTargetCube();
	const rgl_vec2f range = {0.0f, TARGET_DISTANCE + 5.0f};
	SingleRayGraph graph(fields, IGNORED_SENSOR_ID, false, range);

	ASSERT_RGL_SUCCESS(rgl_graph_run(graph.raytrace));

	TestPointCloud cloud = TestPointCloud::createFromNode(graph.yield, fields);
	ASSERT_EQ(cloud.getPointCount(), 1);
	EXPECT_NEAR(cloud.getFieldValues<DISTANCE_F32>()[0], TARGET_DISTANCE, 1e-3);
}

TEST_F(LidarVisibilityTest, MinRangeCountsTheDistanceAlreadyTravelledThroughIgnoredFaces)
{
	spawnIgnoredCubes();
	spawnTargetCube();
	// Only the target's total distance is beyond the minimum; its last segment alone is not.
	const rgl_vec2f closeRange = {TARGET_DISTANCE - 1.0f, 1000.0f};
	SingleRayGraph hitGraph(fields, IGNORED_SENSOR_ID, false, closeRange);
	ASSERT_RGL_SUCCESS(rgl_graph_run(hitGraph.raytrace));
	TestPointCloud hitCloud = TestPointCloud::createFromNode(hitGraph.yield, fields);
	ASSERT_EQ(hitCloud.getPointCount(), 1);
	EXPECT_NEAR(hitCloud.getFieldValues<DISTANCE_F32>()[0], TARGET_DISTANCE, 1e-3);
}

TEST_F(LidarVisibilityTest, MinRangeBeyondTheTargetGivesNoHit)
{
	spawnIgnoredCubes();
	spawnTargetCube();
	const rgl_vec2f farRange = {TARGET_DISTANCE + 1.0f, 1000.0f};
	SingleRayGraph graph(fields, IGNORED_SENSOR_ID, false, farRange);
	ASSERT_RGL_SUCCESS(rgl_graph_run(graph.raytrace));
	TestPointCloud cloud = TestPointCloud::createFromNode(graph.yield, fields);
	EXPECT_EQ(cloud.getPointCount(), 0);
}
