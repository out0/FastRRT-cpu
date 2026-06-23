#include <gtest/gtest.h>
#include <cmath>
#include <chrono>
#include <thread>
#include <cuda_runtime.h>
#include <driveless/coord_conversion.h>
#include <driveless/world_pose.h>
#include <driveless/cuda_ptr.h>
#include "test_utils.h"

#define PHYS_SIZE 34.641016151377535


TEST(TestGraphConsistencyCheck, CheckEmptyGraph)
{
    CpuGraph *graph = buildTestGraph();
    ASSERT_TRUE(graph->checkGraphIsConsistent());
    delete graph;
}

TEST(TestGraphConsistencyCheck, CheckOneNodeGraph)
{
    CpuGraph *graph = buildTestGraph();
    graph->add(128, 128, angle::rad(0), -1, -1, 0);
    ASSERT_TRUE(graph->checkGraphIsConsistent());
    delete graph;
}


TEST(TestGraphConsistencyCheck, CheckTwoNodesGraph)
{
    CpuGraph *graph = buildTestGraph();
    graph->add(128, 128, angle::rad(0), -1, -1, 0);
    graph->add(128, 78, angle::rad(0), 128, 128, 0);
    ASSERT_TRUE(graph->checkGraphIsConsistent());
    delete graph;
}


TEST(TestGraphConsistencyCheck, CheckCircle)
{
    CpuGraph *graph = buildTestGraph();
    //
    //  (78, 90) ---> (128, 78) ----> (128, 48)
    //   /\                               |
    //   |--------------------------------+
    graph->add(128, 128, angle::rad(0), -1, -1, 0);
    graph->add(128, 48, angle::rad(0), 78, 90, 0);
    graph->add(78, 90, angle::rad(0), 128, 78, 0);
    graph->add(128, 78, angle::rad(0), 128, 48, 0);   
    ASSERT_FALSE(graph->checkGraphIsConsistent());
    delete graph;
}

TEST(TestGraphConsistencyCheck, CheckTwoNodeCircle)
{
    CpuGraph *graph = buildTestGraph();
    //
    //  (78, 90) ---> (128, 78)
    //   /\             |
    //   |--------------+
    graph->add(128, 128, angle::rad(0), -1, -1, 0);
    graph->add(78, 90, angle::rad(0), 128, 78, 0);
    graph->add(128, 78, angle::rad(0), 78, 90, 0);   
    ASSERT_FALSE(graph->checkGraphIsConsistent());
    delete graph;
}


TEST(TestGraphConsistencyCheck, CheckPointSelf)
{
    CpuGraph *graph = buildTestGraph();
    //
    //  (78, 90) ---> (128, 78)
    //   /\             |
    //   |--------------+
    graph->add(128, 128, angle::rad(0), -1, -1, 0);
    graph->add(78, 90, angle::rad(0), 78, 90, 0);
    ASSERT_FALSE(graph->checkGraphIsConsistent());
    delete graph;
}

TEST(TestGraphConsistencyCheck, RegularDAGWithBranches)
{
    CpuGraph *graph = buildTestGraph();
    angle p = angle::rad(0);

    graph->add(128, 128, p, -1, -1, 0);
    /**/ graph->add(100, 100, p, 128, 128, 0);
    /**/ graph->add(135, 100, p, 128, 128, 0);
    /******/ graph->add(110, 70, p, 135, 100, 0);
    /******/ graph->add(145, 70, p, 135, 100, 0);
    ASSERT_TRUE(graph->checkGraphIsConsistent());
    delete graph;
}