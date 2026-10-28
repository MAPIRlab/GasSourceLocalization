#pragma once
#include "Graph.hpp"
#include "GraphUI.hpp"
#include "NaiveSimulationSystem.hpp"
#include "SimulationSystem.hpp"
#include "gsl_server/algorithms/Common/Utils/Time.hpp"
#include <gsl_server/algorithms/Common/Algorithm.hpp>
#include <gsl_server/core/ConditionalMacros.hpp>
IF_GADEN(#include "GadenWind.hpp")

namespace GSL
{
    class GraphGSL : public Algorithm
    {
    public:
        GraphGSL(std::shared_ptr<rclcpp::Node> _node);
        void Initialize() override;
        void OnUpdate() override;

        void processGasAndWindMeasurements(double concentration, double windSpeed, double windDirection) override; // called from StopAndMeasure once we have enough data for this position
        // Vector2 windCallback(const olfaction_msgs::msg::Anemometer::SharedPtr msg) override;

        void UpdateWindMaps();
        void Visualize();

    private:
        void EvaluateRoomProbabilities();
        float EvaluateSourceProbabilitiesInRooms(std::vector<std::shared_ptr<RoomNode>> roomNodes); // returns the lowest residual found in the fine level
        std::pair<float, float> ResidualSingleSimulation(const Graph_internal::CompleteMap& simMap);
        long double ProbFromResidual(long double residual);
        void UpdateExpectedValue();

        struct NodeResult
        {
            std::shared_ptr<PlaceNode> node;
            float residual;
            float confidenceSum;
            float normalizedProb;
        };
        std::vector<NodeResult> mostRecentRoomResults;

        void GetNodeResidual(std::shared_ptr<PlaceNode> sourceNode, std::vector<NodeResult>& nodeResiduals, std::mutex& mtx);
        void CalculateNodeProbabilities(const std::vector<NodeResult>& nodeResiduals);

        void VisualizeEvalData();
    private:
        Graph graph;
        Graph_internal::SimulationSystem simulationSystem;
        
        float likelihoodSigma = 2e4;
        float uncertaintySigma = 1e2;
        float residualPow = 1.3;

        float dbscanEps = 1.5;
        float dbscanErrorScale = 5;

        std::map<const PlaceNode*, float> roomSourceProbabilities;
        std::map<RegionIdentifier, float> bestResidualPerCell; // to generate an optimistic estimation of the residual in the source node at the coarse level
        
        Vector2 expectedValue;
        Utils::CovarianceMatrix cov;
        float expectedValueProportion = 1.0;

        // Visualization
        //-----------------------------------
        struct EvaluationData
        {
            std::vector<RegionIdentifier> points;
            std::vector<float> measured;
            std::vector<float> simulated;
            std::vector<float> residuals;
            std::vector<std::vector<size_t>> clusters;
        };
        std::map<std::shared_ptr<Graph_internal::Source>, EvaluationData> lastEvaluationData;

        struct Pubs
        {
            rclcpp::Publisher<MarkerArray>::SharedPtr graphPub;
            rclcpp::Publisher<MarkerArray>::SharedPtr occupancyPub;
            rclcpp::Publisher<MarkerArray>::SharedPtr windPub;
            rclcpp::Publisher<MarkerArray>::SharedPtr simGasMapsPub;
            rclcpp::Publisher<MarkerArray>::SharedPtr simUncertaintyPub;
            rclcpp::Publisher<MarkerArray>::SharedPtr measuredGasMapsPub;
            rclcpp::Publisher<MarkerArray>::SharedPtr quadtreePub;
            rclcpp::Publisher<MarkerArray>::SharedPtr sourceProbPub;
            rclcpp::Publisher<MarkerArray>::SharedPtr infoGainPub;
            rclcpp::Publisher<MarkerArray>::SharedPtr doorwaysPub;
            rclcpp::Publisher<MarkerArray>::SharedPtr evalDataPub;
        } pubs;

        struct SimulationViz
        {
            std::shared_ptr<PlaceNode> selectedNode;
            size_t simulationIndex;
        } simulationViz;
        Utils::Time::Countdown visualizationCD;

        //----------------------------------
        //----------------------------------
        friend class MovingStateGraph;
        friend class SimpleMovingStateGraph;
#if USE_GUI
        friend class GraphUI;
        GraphUI gui;
#endif

#if USE_GADEN
        rclcpp::Client<WindEstimation>::SharedPtr windClient;
#endif

#define ENABLE_NAIVE_EVALUATION 1
#if ENABLE_NAIVE_EVALUATION
        void EvaluateSourceProbabilitiesInAllRooms();
        void EvaluateProbabilitiesNaive();
        Graph_internal::NaiveSimulationSystem naiveSimulationSystem;
        std::shared_ptr<RoomNode> naiveEntireMap;
        std::vector<Graph_internal::CompleteMap> naiveCompleteMaps;
        rclcpp::Publisher<MarkerArray>::SharedPtr naiveMapsPub;
        size_t naiveSimulationIndex;
#endif
    };
} // namespace GSL