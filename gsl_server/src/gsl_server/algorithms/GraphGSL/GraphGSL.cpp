#include "GraphGSL.hpp"
#include "NACCompare.hpp"
#include "gsl_server/algorithms/Common/Utils/Math.hpp"
#include "gsl_server/algorithms/Common/Utils/Pointers.hpp"
#include "gsl_server/algorithms/Common/Utils/ThreadPool.hpp"
#include "gsl_server/algorithms/GraphGSL/MovingStateGraph.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <dbscan/dbscan.hpp>
#include <fmt/ranges.h>
#include <gsl_server/algorithms/Common/Utils/Collections.hpp>
#include <gsl_server/algorithms/Common/Utils/RosUtils.hpp>

#define MEASUREMENT_SORTING 0

namespace GSL
{

    GraphGSL::GraphGSL(std::shared_ptr<rclcpp::Node> _node)
        : Algorithm(_node),
          gui(this),
          visualizationCD(0.1),
          naiveSimulationSystem(simulationSystem.filamentOptions)
    {}

    void GraphGSL::Initialize()
    {
        Algorithm::Initialize();

        float cellSize = rclnode->declare_parameter<float>("cell_size", 0.15);

        // GMRF
        gmrfw::CGMRF_map::Parameters gmrfParams;
        gmrfParams.cell_size = cellSize;
        gmrfParams.lambdaPrior_advection = rclnode->declare_parameter<float>("GMRF_lambdaPrior_advection");
        gmrfParams.lambdaPrior_diffusion = rclnode->declare_parameter<float>("GMRF_lambdaPrior_diffusion");
        gmrfParams.lambdaPrior_mass_conservation = rclnode->declare_parameter<float>("GMRF_lambdaPrior_mass_conservation");
        gmrfParams.lambdaPrior_obstacles = rclnode->declare_parameter<float>("GMRF_lambdaPrior_obstacles");
        gmrfParams.picard_convergence_thr = rclnode->declare_parameter<float>("GMRF_picard_convergence_thr");
        gmrfParams.lambda_regularization = rclnode->declare_parameter<float>("GMRF_lambda_regularization");

        // kernel
        KernelDMVW::GasMap::Params kernelParams;
        kernelParams.kernelSigma = rclnode->declare_parameter<float>("kernel_sigma", 0.3);
        kernelParams.kernelStretchConstant = rclnode->declare_parameter<float>("kernel_stretch_constant", 0.5);
        kernelParams.sigmaOmega = rclnode->declare_parameter<float>("kernel_sigma_omega", 0.1);
        kernelParams.omegaConcentrationSpatial = rclnode->declare_parameter<float>("kernel_omega_concentration_spatial", 5.0);

        // graph creation
        std::filesystem::path path =
            rclnode->declare_parameter<std::string>("graph_path",
                                                    std::filesystem::path(ament_index_cpp::get_package_share_directory("graphgsl_env")) / "second_graph");
#if USE_GADEN
        bool useGMRF = false;
#else
        bool useGMRF = true;
#endif
        graph = Graph::ReadFromDisk(path, cellSize, gmrfParams, kernelParams, useGMRF);
        float artificialSeparation = rclnode->declare_parameter<float>("node_separation_mult", 1);
        graph.vizOptions.nodeSeparationViz = artificialSeparation;
        simulationSystem.graph = &graph;

#if ENABLE_NAIVE_EVALUATION
        naiveEntireMap = std::make_shared<RoomNode>(graph.completeMap.AsGrid(), kernelParams);
#endif
        // GUI
        IF_GUI(gui.Run());

        // publishers
        pubs.graphPub = rclnode->create_publisher<MarkerArray>("/gsl_graph", rclcpp::QoS(1).transient_local());
        pubs.occupancyPub = rclnode->create_publisher<MarkerArray>("/gsl_occupancy", 1);
        pubs.windPub = rclnode->create_publisher<MarkerArray>("/gsl_wind", rclcpp::QoS(1).durability_volatile().best_effort());
        pubs.simGasMapsPub = rclnode->create_publisher<MarkerArray>("simGasMaps", 1);
        pubs.simUncertaintyPub = rclnode->create_publisher<MarkerArray>("simUncertainty", 1);
        pubs.measuredGasMapsPub = rclnode->create_publisher<MarkerArray>("measuredGasMaps", 1);
        pubs.quadtreePub = rclnode->create_publisher<MarkerArray>("quadtree", 1);
        pubs.sourceProbPub = rclnode->create_publisher<MarkerArray>("sourceProb", 1);
        pubs.infoGainPub = rclnode->create_publisher<MarkerArray>("infoGain", 1);
        pubs.doorwaysPub = rclnode->create_publisher<MarkerArray>("doorways", 1);
        pubs.evalDataPub = rclnode->create_publisher<MarkerArray>("evalData", 1);
#if ENABLE_NAIVE_EVALUATION
        naiveMapsPub = rclnode->create_publisher<MarkerArray>("/gsl_naive_maps", 1);
#endif

#if USE_GADEN
        windClient = rclnode->create_client<WindEstimation>("/wind_value");
#endif

        NACCeres::defaultResidual = 30.f / graph.TotalFreeCellsCount();

        // state machine
        waitForGasState = std::make_unique<WaitForGasState>(this);
        waitForMapState = std::make_unique<WaitForMapState>(this);
        waitForMapState->shouldWaitForGas = false;

        stopAndMeasureState = std::make_unique<StopAndMeasureState>(this);
        movingState = std::make_unique<MovingStateGraph>(this);

        std::string simulatedMeasurementsPath = rclnode->declare_parameter<std::string>("sim_measurements_path", "?");
        if (simulatedMeasurementsPath != "?")
        {
            GSL_INFO("Reading serialized measurements from '{}'", simulatedMeasurementsPath);
            SimulateMeasurements(simulatedMeasurementsPath);
            UpdateWindMaps();
        }

        UpdateExpectedValue();
        stateMachine.forceSetState(movingState.get());
    }

    void GraphGSL::OnUpdate()
    {
        Algorithm::OnUpdate();

        if (visualizationCD.isDone())
        {
            Visualize();
            visualizationCD.Restart();
        }
    }

    void GraphGSL::processGasAndWindMeasurements(double concentration, double windSpeed, double windDirection)
    {
        Algorithm::processGasAndWindMeasurements(concentration, windSpeed, windDirection);
        graph.AddObservation(currentRobotPosition, Utils::polarToCartesian(windSpeed, windDirection), concentration);

#if ENABLE_NAIVE_EVALUATION
        naiveEntireMap->AddObservation(currentRobotPosition, Utils::polarToCartesian(windSpeed, windDirection), concentration);
#endif

        stateMachine.forceSetState(movingState.get());
    }

    void GraphGSL::UpdateWindMaps()
    {
        ScopedStopwatch watch("Wind update");

#if USE_GADEN
        auto request = std::make_shared<WindEstimation::Request>();
        auto freeCells = graph.GetAllFreeCells();
        for (const auto& cell : freeCells)
        {
            Vector2 coords = As<RoomNode>(cell.node)->GetOccupancy().metadata.indicesToCoordinates(cell.indices);
            request->x.push_back(coords.x);
            request->y.push_back(coords.y);
            request->z.push_back(0.5);
        }

        auto future = windClient->async_send_request(request);
        auto result = rclcpp::spin_until_future_complete(rclnode, future, std::chrono::seconds(5));
        if (result == rclcpp::FutureReturnCode::SUCCESS)
        {
            auto response = future.get();
            for (int ind = 0; ind < request->x.size(); ind++)
            {
                CellIdentifier cell = freeCells.at(ind);
                auto room = As<RoomNode>(cell.node);
                room->GetWindMap().dataAt(cell.indices) = Vector2(response->u[ind], response->v[ind]);

                Vector2 coords = As<RoomNode>(cell.node)->GetOccupancy().metadata.indicesToCoordinates(cell.indices);
                naiveEntireMap->GetWindMap().dataAt(coords) = Vector2(response->u[ind], response->v[ind]);
            }
        }
        else
            GSL_WARN("CANNOT READ ESTIMATED WIND VECTORS");

#else
        graph.UpdateAllWindMaps();
        naiveEntireMap->UpdateWindMap(graph.gmrf);
#endif
    }

    void GraphGSL::EvaluateRoomProbabilities()
    {
        if (auto move = As<MovingStateGraph>(movingState))
            move->ResetVariances();

        UpdateWindMaps();
        lastEvaluationData.clear();

        ScopedStopwatch watch("Total evaluation time");
        simulationSystem.Reset();
        bestResidualPerCell.clear();
        ThreadPool pool;

        // Run the simulations
        {
            ScopedStopwatch watch("Room level simulations");
            // simulate all possible room sources
            std::vector<std::shared_ptr<DoorwayNode>> simsToRun;
            for (const auto& node : graph.nodes)
            {
                auto roomNode = As<RoomNode>(node);
                if (roomNode)
                {
                    std::vector<Vector2> representativePoints = roomNode->RepresentativePoints();

                    for (auto& point : representativePoints)
                        pool.QueueJob([&, node, point]()
                                      {
                                          simulationSystem.SimulateEntireGraph(node, point);
                                      });
                }
                else
                {
                    for (auto& doorway : node->doorways)
                        pool.QueueJob([&, node, doorway]()
                                      {
                                          simulationSystem.SimulateEntireGraph(doorway);
                                      });
                }
            }
            pool.Wait();
            GSL_INFO("Total simulations run: {}", simulationSystem.GetSimCount());
        }

        // calculate the residuals
        std::vector<NodeResult> nodeResiduals;
        {
            ScopedStopwatch watch("Room residuals");

            nodeResiduals.reserve(graph.nodes.size());
            std::mutex mtx;
            for (const auto& node : graph.nodes)
                pool.QueueJob([&]()
                              {
                                  float bestResidual = std::numeric_limits<float>::max();
                                  float scaleBest;
                                  for (const auto& map : simulationSystem.gasMapsWithRoomSource.at(node))
                                  {
                                      auto [residual, scale] = ResidualSingleSimulation(map);
                                      if (residual < bestResidual)
                                      {
                                          bestResidual = residual;
                                          scaleBest = scale;
                                      }
                                  }

                                  mtx.lock();
                                  GSL_INFO("Best residual for node {}: {:.2e} (scale: {:.2e})", node->id, bestResidual, scaleBest);
                                  nodeResiduals.push_back({.node = node, .residual = bestResidual});
                                  mtx.unlock();
                              });
            pool.Wait();
        }

        // turn the residuals into probabilities
        CalculateNodeProbabilities(nodeResiduals);

        // now, fine level estimations
        // starting with the most promising room, do fine-level estimations
        // if the fine-level simulations are not as good as the first (room-level) estimates, we might need to look at the second-best room as well
        // and so on, until we find an actually good candidate
        std::ranges::sort(nodeResiduals, [](const auto& a, const auto& b)
                          {
                              return a.residual < b.residual;
                          });

        constexpr float doFineLevelThreshold = 0.15;
        std::vector<std::shared_ptr<RoomNode>> simulatedFineLevel;
        // if (roomSourceProbabilities.at(nodeResiduals.at(0).node.get()) > doFineLevelThreshold)
        // {
        //     size_t i = 0;
        //     bool done = false;
        //     do
        //     {
        //         auto room = As<RoomNode>(nodeResiduals.at(i).node);
        //         if (room)
        //         {
        //             GSL_INFO("Running fine-level simulations in node: {} (residual: {:.2e})", room->id, nodeResiduals.at(i).residual);
        //             simulatedFineLevel.push_back(room);
        //             float lowestResidual = EvaluateSourceProbabilitiesInRooms({room});
        //             nodeResiduals.at(i).residual = lowestResidual; // if no candidate position matched the ideal doorway distribution, overwrite the room residual with this more realistic value
        //             GSL_TRACE("Lowest residual for node {}: {:.2e}", room->id, lowestResidual);

        //             constexpr float toleranceFactor = 0.8;
        //             if (i + 1 == nodeResiduals.size())
        //             {
        //                 GSL_TRACE("No more nodes available for fine-level simulation");
        //                 done = true;
        //             }
        //             else if (lowestResidual <= nodeResiduals.at(i + 1).residual * toleranceFactor)
        //             {
        //                 GSL_TRACE("Stopping fine-level simulation (next residual: {:.2e} -- {})",
        //                           nodeResiduals.at(i + 1).residual,
        //                           nodeResiduals.at(i + 1).node->id);
        //                 done = true;
        //             }
        //         }
        //         else
        //         {
        //             GSL_TRACE("Stopping at node {} (residual: {:.2e}) -- not a room", nodeResiduals.at(i).node->id, nodeResiduals.at(i).residual);
        //             done = true;
        //         }

        //         i++;
        //     } while (!done);

        //     // re-calculate the probabilities from the optimization residuals, including the fine level results
        //     CalculateNodeProbabilities(nodeResiduals);
        // }

        // normalize the conditional probabilities -- p(s|r)
        for (auto node : graph.nodes)
        {
            auto room = As<RoomNode>(node);
            if (!room)
                continue;

            Grid2D<float> sourceProbs = room->GetSourceProbabilities();

            // if we did simulations in this room, calculate the probabilities from the residuals
            if (Utils::contains(simulatedFineLevel, room))
            {
                std::vector<long double> tempProbs(sourceProbs.data.size());
                // residual -> prob
                for (size_t i = 0; i < sourceProbs.data.size(); i++)
                    if (sourceProbs.occupancy.at(i))
                        tempProbs.at(i) = ProbFromResidual(sourceProbs.data.at(i));
                // normalize
                Utils::NormalizeDistribution(tempProbs, room->GetSourceProbabilities().occupancy);

                // asign the probs to the room grid
                for (size_t i = 0; i < sourceProbs.data.size(); i++)
                    room->GetSourceProbabilities().data.at(i) = roomSourceProbabilities.at(room.get()) * tempProbs.at(i);
            }
            // otherwise, set all the cells in the room to the same probability (old probs might not be reliable anymore)
            else
            {
                for (size_t i = 0; i < sourceProbs.data.size(); i++)
                    if (sourceProbs.occupancy.at(i))
                        sourceProbs.data.at(i) = roomSourceProbabilities.at(room.get()) / sourceProbs.metadata.numFreeCells;
            }
        }

        UpdateExpectedValue();
        if (auto move = As<MovingStateGraph>(movingState))
        {
            ZoneScopedN("UpdateExpectedVariance");
            move->UpdateExpectedVariance();
            move->UpdateInfoGain(); // TODO this probably wants to be removed once we are not triggering evaluation from the GUI
        }
    }

    float GraphGSL::EvaluateSourceProbabilitiesInRooms(std::vector<std::shared_ptr<RoomNode>> roomNodes)
    {
        ZoneScopedN("Fine level");

        ScopedStopwatch watch("Fine level simulations");
        ThreadPool pool;
        std::mutex mtx;

        struct Region
        {
            std::shared_ptr<RoomNode> room;
            NQA::Node nqaNode;

            Vector2 center()
            {
                return room->GetOccupancy().metadata.indicesToCoordinates(nqaNode.getAABB()).center();
            }
        };
        std::map<std::shared_ptr<Region>, float> finalResiduals;

        // start by using all the leaves in all the rooms of interest
        std::deque<Region> queue;
        for (const auto& roomNode : roomNodes)
            for (const auto& nqaNode : roomNode->GetQuadtreeLeaves())
                queue.push_back({roomNode, nqaNode});

        size_t numSimulations = 0;
        do
        {
            struct Result
            {
                std::shared_ptr<Region> region;
                Graph_internal::CompleteMap* map;
                float scale;
            };
            // run the queued up simulations and register the results
            std::vector<std::pair<Result, float>> residualsThisLevel;
            while (!queue.empty())
            {
                Region region = queue.front();
                auto roomNode = region.room;
                auto nqaNode = region.nqaNode;
                queue.pop_front();
                pool.QueueJob([&, this, roomNode, nqaNode]()
                              {
                                  AABB2D aabb = roomNode->GetOccupancy().metadata.indicesToCoordinates(nqaNode.getAABB());
                                  Vector2 sourcePoint = aabb.center();
                                  Graph_internal::CompleteMap& map = simulationSystem.SimulateEntireGraph(roomNode, sourcePoint);
                                  auto [residual, scale] = ResidualSingleSimulation(map);
                                  Result result{std::make_shared<Region>(roomNode, nqaNode), &map, scale};
                                  GSL_ASSERT(std::isfinite(residual));

                                  {
                                      std::scoped_lock lock(mtx);
                                      numSimulations++;
                                      residualsThisLevel.push_back({result, residual});
                                  } //
                              });
            }
            pool.Wait();

            // sort the results by the residuals
            std::ranges::sort(residualsThisLevel, [](const auto& a, const auto& b)
                              {
                                  return a.second < b.second;
                              });

            constexpr float proportionBest = 0.1;
            // subdivide the nodes with the best residuals and add the smaller bits to the queue
            for (size_t i = 0; i < residualsThisLevel.size(); i++)
            {
                auto& [result, residual] = residualsThisLevel.at(i);
                bool subdivided = false;
                if (i < residualsThisLevel.size() * proportionBest)
                {
                    subdivided = result.region->nqaNode.ForceSubdivide();
                    if (subdivided)
                    {
                        for (const auto& child : result.region->nqaNode.children)
                            if (child)
                                queue.push_back({result.region->room, *child});
                    }
                }

                if (!subdivided)
                {
                    finalResiduals[result.region] = residual;

                    if (auto move = As<MovingStateGraph>(movingState))
                    {
                        RegionIdentifier id{.node = result.region->room.get(),
                                            .indices = result.region->room->GetOccupancy().metadata.coordinatesToIndices(result.region->center()),
                                            .size = result.region->nqaNode.size};

                        move->UpdateExpectedGasGeometricLevel(mtx, id, result.scale, *result.map);
                    }
                }
            }
            GSL_TRACE("Completed a simulation level -- total simulations: {}", numSimulations);
        } while (!queue.empty());
        GSL_INFO("Ran {} simulations at the geometric level", numSimulations);

        // Assign the fine-level residuals to the corresponding cells
        float lowestResidual = std::numeric_limits<float>::max();
        for (const auto& [region, residual] : finalResiduals)
        {
            if (residual < lowestResidual)
                lowestResidual = residual;
            AABB2DInt aabbi = region->nqaNode.getAABB();
            AABB2D aabb = region->room->GetOccupancy().metadata.indicesToCoordinates(aabbi);
            Vector2Int centerIndices = region->room->GetOccupancy().metadata.coordinatesToIndices(aabb.center());
            RegionIdentifier centerID{.node = region->room.get(),
                                      .indices = centerIndices,
                                      .size = region->nqaNode.size};
            for (Vector2Int pos : aabbi)
                region->room->GetSourceProbabilities().dataAt(pos) = residual;
        }

        return lowestResidual;
    }

    void GraphGSL::GetNodeResidual(std::shared_ptr<PlaceNode> sourceNode, std::vector<NodeResult>& nodeResiduals, std::mutex& mtx)
    {
        std::vector<RegionIdentifier> cellIDs;

        // to make the layout convenient for the optimization, each row corresponds to a cell in the map, and each column to a simulation
        std::vector<std::vector<float>> simulated;
        simulated.reserve(300);

        // while we fill a row of the matrix for each simulation out of this node, we only want one copy of the measurements and their uncertainty
        // if we are done recording those, skip them on the next iteration
        std::vector<float> measured;
        std::vector<float> measurementUncertainty;
        std::vector<float> simUncertainty;

        float skippedCellsResidual = 0; // to reduce computational complexity, we are going to avoid adding 0-confidence cells to the optimization problem
                                        // we can calculate what their residual should be anyways, since at 0 confidence it is actually a constant

        // iterate over all the simulated maps and record the simulated-measured-confidence triplets
        {
            size_t simIndex = 0;
            for (const Graph_internal::CompleteMap& simulation : simulationSystem.gasMapsWithRoomSource.at(sourceNode))
            {
                size_t cellIdx = 0; // count the valid cells
                for (const auto& [room, localSimMap] : simulation.gasMaps)
                {
                    if (room == sourceNode)
                        continue;

                    Grid2D<KernelDMVW::KernelCell> measuredLocal = room->GetGasMap();
                    for (size_t i = 0; i < localSimMap.size(); i++)
                    {
                        if (!measuredLocal.occupancy.at(i))
                            continue;
                        KernelDMVW::KernelCell& cell = measuredLocal.data.at(i);

                        if (cell.confidence < 0.05)
                        {
                            if (simIndex == 0)
                                skippedCellsResidual += NACCeres::defaultResidual;
                            continue;
                        }

                        if (simIndex == 0)
                        {
                            cellIDs.push_back(room->GetCellIdentifier(i));
                            simulated.push_back(std::vector<float>());
                            measured.push_back(cell.meanAndVariance.mean);
                            measurementUncertainty.push_back(1 - measuredLocal.data.at(i).confidence);
                            simUncertainty.push_back(1 - std::exp(-simulation.uncertaintyMaps.at(room).at(i) / uncertaintySigma));
                        }

                        simulated.at(cellIdx).push_back(localSimMap.at(i));

                        cellIdx++;
                    }
                }
                simIndex++;
            }
        }

        float confidenceSum = 0;
        for (const auto& u : measurementUncertainty)
            confidenceSum += 1 - u;

        NACCeres::MultipleScales result = GSL::NACCeres::FitDoorwayScales(simulated, measured, measurementUncertainty, simUncertainty);

        // if the optimization failed
        if (result.result.residuals.empty())
        {
            result.result.residuals.resize(measured.size(), 0);
            result.scales.resize(simulationSystem.gasMapsWithRoomSource.at(sourceNode).size(), 0.0);
            GSL_ERROR("Failed to optimize scales for node {}", sourceNode->id);
        }

#if !MEASUREMENT_SORTING
        mtx.lock();

        nodeResiduals.push_back({sourceNode, 0, 0});
        nodeResiduals.back().residual = result.result.TotalResidual() + skippedCellsResidual;
        nodeResiduals.back().confidenceSum = confidenceSum;
        GSL_INFO("Residual at {}: {:.2e}. Scales: {:.2f}",
                 sourceNode->id,
                 nodeResiduals.back().residual / graph.TotalFreeCellsCount(),
                 //  nodeResiduals.back().confidenceSum,
                 fmt::join(result.scales.begin(), result.scales.end(), ", "));

        if (auto move = As<MovingStateGraph>(movingState))
            move->UpdateExpectedGasRoomLevel(sourceNode, result.scales, simulationSystem.gasMapsWithRoomSource.at(sourceNode));

        for (size_t i = 0; i < cellIDs.size(); i++)
        {
            float residual = result.result.residuals.at(i);
            if (bestResidualPerCell.contains(cellIDs.at(i)))
            {
                float& existingValue = bestResidualPerCell.at(cellIDs.at(i));
                existingValue = std::min(existingValue, residual);
            }
            else
                bestResidualPerCell[cellIDs.at(i)] = residual;
        }

        mtx.unlock();
#else
        Graph_internal::CompleteMap scaledMap{.source = std::make_shared<Graph_internal::NodeSource>(sourceNode)};

        // calculate the combined scaled map
        size_t doorwayIndex = 0;
        for (const Graph_internal::CompleteMap& simulation : simulationSystem.gasMapsWithRoomSource.at(sourceNode))
        {
            for (const auto& [room, localSimMap] : simulation.gasMaps)
            {
                if (!scaledMap.gasMaps.contains(room))
                    scaledMap.gasMaps[room] = std::vector<float>(localSimMap.size(), 0.0f);

                for (size_t j = 0; j < localSimMap.size(); j++)
                    scaledMap.gasMaps.at(room).at(j) += localSimMap.at(j) * result.scales.at(doorwayIndex);
            }
            doorwayIndex++;
        }
        auto [residual, nothing] = ResidualSingleSimulation(scaledMap);

        nodeResiduals.push_back({sourceNode, 0, 0});
        nodeResiduals.back().residual = residual;
        nodeResiduals.back().confidenceSum = confidenceSum;
        GSL_INFO("Residual at {}: {:.2e}, Confidence Sum: {:.2e}. Scales: {:.2f}",
                 sourceNode->id,
                 nodeResiduals.back().residual,
                 nodeResiduals.back().confidenceSum,
                 fmt::join(result.scales.begin(), result.scales.end(), ", "));
#endif
    }

    std::pair<float, float> GraphGSL::ResidualSingleSimulation(const Graph_internal::CompleteMap& simMap)
    {
        ZoneScopedN("Residual calculation");

#if MEASUREMENT_SORTING
        // this whole thing comes from here: https://arxiv.org/abs/2605.13208

        struct CellValue
        {
            const KernelDMVW::KernelCell* kernelCell;
            float value;
        };
        std::vector<CellValue> measuredValues;
        std::vector<CellValue> simulatedValues;

        struct NormalizedOrder
        {
            float measured;
            float simulated;
        };

        std::map<const KernelDMVW::KernelCell*, NormalizedOrder> normalizedOrders;
        auto EvaluateSorting = [&]() -> float
        {
            auto ordering = [](const CellValue& a, const CellValue& b)
            {
                return a.value < b.value || (a.value == b.value && a.kernelCell < b.kernelCell); // if the values are the exact same (usually, 0), keep an arbitrary but *consistent* ordering to avoid issues
            };
            std::ranges::sort(measuredValues, ordering);
            std::ranges::sort(simulatedValues, ordering);

            for (size_t i = 0; i < measuredValues.size(); i++)
                normalizedOrders[measuredValues[i].kernelCell].measured = float(i) / measuredValues.size();

            for (size_t i = 0; i < simulatedValues.size(); i++)
                normalizedOrders[simulatedValues[i].kernelCell].simulated = float(i) / simulatedValues.size();

            float sum = 0;
            size_t n = 0;
            for (const auto& [kernelCell, normalizedOrder] : normalizedOrders)
            {
                float diff = normalizedOrder.measured - normalizedOrder.simulated;
                sum += diff * diff;
                n++;
            }
            return 0.5f * (float(n) / n + 1) * sum;
        };

        constexpr float confidenceThr = 0.3;
#else
        constexpr float confidenceThr = 0.05;
#endif
        std::vector<RegionIdentifier> points;
        std::vector<float> measured;
        std::vector<float> simulated;
        std::vector<float> measurementUncertainty;
        std::vector<float> simUncertainty;

        float skippedCellsResidual = 0;
        for (const auto& [room, localSimMap] : simMap.gasMaps)
        {
            // add any relevant cells to the comparison arrays
            // we skip the cells with very low measurement confidence for optimization, since they shouldn't really affect the result anyways
            Grid2D<KernelDMVW::KernelCell> measuredLocal = room->GetGasMap();
            for (size_t i = 0; i < measuredLocal.data.size(); i++)
            {
                if (!measuredLocal.occupancy.at(i))
                    continue;
                KernelDMVW::KernelCell& cell = measuredLocal.data.at(i);
                if (cell.confidence < confidenceThr)
                {
                    skippedCellsResidual += NACCeres::defaultResidual;
                    continue;
                }

                points.push_back(RegionIdentifier{.node = room.get(), .indices = measuredLocal.metadata.indices2D(i)});
                measured.push_back(cell.meanAndVariance.mean);
                simulated.push_back(localSimMap.at(i));
                measurementUncertainty.push_back(1 - measuredLocal.data.at(i).confidence);
                simUncertainty.push_back(1 - std::exp(-simMap.uncertaintyMaps.at(room).at(i) / uncertaintySigma));
#if MEASUREMENT_SORTING
                if (auto nodeSource = As<Graph_internal::NodeSource>(simMap.source))
                    if (nodeSource->node == room)
                        continue;
                measuredValues.push_back({&cell, measured.back()});
                simulatedValues.push_back({&cell, simulated.back()});
#endif
            }
        }

#if MEASUREMENT_SORTING
        return {EvaluateSorting(), 1.0f};
#else
        NACCeres::SingleScale result = NACCeres::FitSingleScale(simulated, measured, measurementUncertainty, simUncertainty);

        std::vector<dbscan::point3> data(measured.size());
        for (size_t i = 0; i < measured.size(); i++)
        {
            Vector2 coords = As<RoomNode>(points.at(i).node)->GetOccupancy().metadata.indicesToCoordinates(points.at(i).indices);
            data.at(i) = dbscan::point3(coords.x, coords.y, result.result.residuals.at(i) * dbscanErrorScale);
        }

        std::vector<std::vector<size_t>> clusters = dbscan::dbscan(data, dbscanEps, 1);
        // GSL_INFO("Source {} -- {} clusters", simMap.source->GetPoint(), clusters.size());

        float finalResidual = skippedCellsResidual;
        for (const auto& cluster : clusters)
        {
            Utils::RunningWeightedMean averageResidual;
            for (size_t i : cluster)
                averageResidual.Update(result.result.residuals.at(i), 1.0);
            finalResidual += std::pow(averageResidual.Mean(), residualPow);
        }

        lastEvaluationData[simMap.source] = EvaluationData{points, measured, simulated, result.result.residuals, clusters};
        size_t numCells = graph.TotalFreeCellsCount() - measured.size() + clusters.size();
        return {finalResidual / numCells, result.scale};
#endif
    }

    long double GraphGSL::ProbFromResidual(long double residual)
    {
        if (!std::isfinite(residual))
            return 0.0;
        return Utils::EvaluatePareto(residual, likelihoodSigma);
    }

    void GraphGSL::CalculateNodeProbabilities(const std::vector<NodeResult>& results)
    {
        mostRecentRoomResults = results;
        roomSourceProbabilities.clear();

        // std::vector<float> residuals;
        // for (const auto& result : results)
        //     residuals.push_back(result.residual);

        // likelihoodSigma = Utils::MAD(residuals);
        GSL_INFO("Results with sigma={:.2e}", likelihoodSigma);
        std::vector<long double> scores(results.size());
        long double scoresSum = 0;
        for (size_t i = 0; i < results.size(); i++)
        {
            const auto& result = results.at(i);
            scores.at(i) = ProbFromResidual(result.residual);
            scoresSum += scores.at(i);
        }

        for (size_t i = 0; i < results.size(); i++)
        {
            const auto& result = results.at(i);
            double prob = scores.at(i) / scoresSum;
            roomSourceProbabilities[result.node.get()] = prob;
            mostRecentRoomResults.at(i).normalizedProb = prob;
            GSL_INFO("\t{}: {:.2f}", result.node->id, prob);
        }
    }

    void GraphGSL::UpdateExpectedValue()
    {
        MultiGrid mgrid = graph.GetAllSourceProbs();
        expectedValue = Utils::ExpectedValue(mgrid, expectedValueProportion);
        cov = Utils::Covariance(mgrid);
    }

#if ENABLE_NAIVE_EVALUATION
    void GraphGSL::EvaluateSourceProbabilitiesInAllRooms()
    {
        simulationSystem.Reset();
        naiveEntireMap->UpdateWindMap(graph.gmrf);
        // TODO store the results for visualization?
        std::vector<std::shared_ptr<RoomNode>> roomNodes;
        for (const auto& node : graph.nodes)
        {
            auto room = As<RoomNode>(node);
            if (room)
                roomNodes.push_back(room);
        }
        EvaluateSourceProbabilitiesInRooms(roomNodes);
    }

    void GraphGSL::EvaluateProbabilitiesNaive()
    {
        simulationSystem.Reset();
        naiveEntireMap->UpdateWindMap(graph.gmrf);
        // TODO store the results for visualization?
        EvaluateSourceProbabilitiesInRooms({naiveEntireMap});
    }
#endif

    void GraphGSL::Visualize()
    {
        static Utils::Time::Countdown lowFreqTimer(1.0);

        if (lowFreqTimer.isDone())
        {
            pubs.windPub->publish(graph.VisualizeWind(naiveEntireMap));
            pubs.quadtreePub->publish(graph.VisualizeMapSegmentation());
            lowFreqTimer.Restart();
        }

        pubs.graphPub->publish(graph.VisualizeGraph(roomSourceProbabilities));
        pubs.doorwaysPub->publish(graph.VisualizeDoorwayCells());
        pubs.occupancyPub->publish(graph.VisualizeOccupancy());
        pubs.measuredGasMapsPub->publish(graph.VisualizeGasReadings());
        {
            auto gasMapMarkers = simulationSystem.VisualizeCachedResults(simulationViz.selectedNode, simulationViz.simulationIndex, graph.vizOptions.nodeSeparationViz);
            pubs.simGasMapsPub->publish(gasMapMarkers.gasMarkers);
            pubs.simUncertaintyPub->publish(gasMapMarkers.uncertaintyMarkers);
        }
#if ENABLE_NAIVE_EVALUATION
        if (naiveSimulationIndex < naiveCompleteMaps.size())
        {
            auto markers = Graph_internal::VisualizeCompleteMap(naiveCompleteMaps.at(naiveSimulationIndex), {naiveEntireMap}, graph.vizOptions.nodeSeparationViz, 0.2);
            naiveMapsPub->publish(markers.gasMarkers);
        }
#endif
        pubs.sourceProbPub->publish(graph.VisualizeSourceProbs());
        VisualizeEvalData();
        UpdateExpectedValue();
        Utils::publishPositionWCovariance(vmath::WithZ(expectedValue, 0.6), cov, "/expected_source_position");

        if (auto move = As<MovingStateGraph>(movingState))
            pubs.infoGainPub->publish(move->VisualizeInfoGain());
    }

    void GraphGSL::VisualizeEvalData()
    {
        if (!simulationSystem.gasMapsWithRoomSource.contains(simulationViz.selectedNode))
            return;

        auto& gasMaps = simulationSystem.gasMapsWithRoomSource.at(simulationViz.selectedNode);
        if (simulationViz.simulationIndex >= gasMaps.size())
            return;

        Graph_internal::CompleteMap& map = gasMaps.at(simulationViz.simulationIndex);
        if (!lastEvaluationData.contains(map.source))
            return;

        EvaluationData data = lastEvaluationData.at(map.source);

        MarkerArray markers;
        auto residualColor = [&](float residual)
        {
            return Utils::valueToColor(residual, 0, graph.vizOptions.maxResidual, Utils::ValueColorMode::Linear, Utils::Colors::ColorMaps::Plasma);
        };
        // residuals
        Marker residualsMarker;
        residualsMarker.header.frame_id = "map";
        residualsMarker.type = Marker::POINTS;
        residualsMarker.action = Marker::ADD;
        residualsMarker.id = 0;

        for (size_t i = 0; i < data.points.size(); ++i)
        {
            const auto& point = data.points.at(i);
            if (!Is<RoomNode>(point.node))
                continue;
            auto roomNode = As<RoomNode>(point.node);
            Grid2DMetadata vizMetadata = roomNode->GetSourceProbabilities().metadata;
            vizMetadata.origin = vizMetadata.origin * graph.vizOptions.nodeSeparationViz;

            Vector2 coords = vizMetadata.indicesToCoordinates(point.indices);
            residualsMarker.points.push_back(Point{}.set__x(coords.x).set__y(coords.y));
            residualsMarker.colors.push_back(residualColor(data.residuals.at(i)));
            residualsMarker.scale.x = roomNode->GetOccupancy().metadata.cellSize;
            residualsMarker.scale.y = roomNode->GetOccupancy().metadata.cellSize;
        }
        markers.markers.push_back(residualsMarker);

        // clusters
        for (size_t i = 0; i < data.clusters.size(); ++i)
        {
            const auto& cluster = data.clusters.at(i);
            Marker clusterMarker;
            clusterMarker.header.frame_id = "map";
            clusterMarker.type = Marker::SPHERE;
            clusterMarker.action = Marker::ADD;
            clusterMarker.scale.set__x(0.2).set__y(0.2).set__z(0.2);
            clusterMarker.id = i + 1;

            Vector2 coords = {0, 0};
            float residual = 0;
            for (size_t index : cluster)
            {
                const auto& node = data.points.at(index).node;
                if (!Is<RoomNode>(node))
                    continue;
                auto roomNode = As<RoomNode>(node);
                Grid2DMetadata vizMetadata = roomNode->GetSourceProbabilities().metadata;
                vizMetadata.origin = vizMetadata.origin * graph.vizOptions.nodeSeparationViz;

                const auto& point = data.points.at(index);
                Vector2 coord = vizMetadata.indicesToCoordinates(point.indices);
                coords += coord;
                residual += data.residuals.at(index);
            }
            coords = coords / cluster.size();
            residual = residual / cluster.size();

            clusterMarker.pose.position.set__x(coords.x).set__y(coords.y);
            clusterMarker.color = residualColor(residual);

            markers.markers.push_back(clusterMarker);
        }

        static size_t numMarkersLastIt = markers.markers.back().id;
        if (markers.markers.back().id != numMarkersLastIt)
        {
            Utils::ClearMarkers(pubs.evalDataPub);
            numMarkersLastIt = markers.markers.back().id;
        }
        pubs.evalDataPub->publish(markers);
    }

} // namespace GSL