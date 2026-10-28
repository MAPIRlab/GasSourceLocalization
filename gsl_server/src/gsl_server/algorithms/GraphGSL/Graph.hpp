#pragma once
#include "Node.hpp"
#include "gsl_server/algorithms/Common/Grid2D.hpp"
#include "gsl_server/core/ros_typedefs.hpp"
#include <filesystem>
#include <gmrf_wind_core/gmrf_map.h>
#include <gsl_server/core/Vectors.hpp>
#include <vector>

namespace GSL
{
    class Graph
    {
    public:
        static Graph ReadFromDisk(const std::filesystem::path& folder, float cellSize, gmrfw::CGMRF_map::Parameters gmrfParams,
                                  KernelDMVW::GasMap::Params kernelParams, bool initialize = true);
        size_t GetCorrespondingNodeIdx(Vector2 position);
        void AddObservation(Vector2 position, Vector2 wind, float gasConcentration);
        void UpdateAllWindMaps();
        void ResetObservations();

        static gmrfw::TOccupancyMap ToGMRFOcc(const Grid2D<Occupancy> occupancy);
        std::shared_ptr<gmrfw::CGMRF_map> gmrf;
        gmrfw::CGMRF_map::Parameters gmrf_parameters;
        Map2D completeMap;

        size_t TotalFreeCellsCount();
        std::vector<RegionIdentifier> GetAllFreeCells();
        MultiGrid<float> GetAllSourceProbs();
        MultiGrid<KernelDMVW::KernelCell> GetAllKernelCells();

        // visualization
        MarkerArray VisualizeGraph(const std::map<const PlaceNode*, float>& roomSourceProbabilities);
        MarkerArray VisualizeOccupancy();
        MarkerArray VisualizeGasReadings();
        MarkerArray VisualizeWind(std::shared_ptr<class RoomNode> roomNode);
        MarkerArray VisualizeMapSegmentation();
        MarkerArray VisualizeDoorwayCells();
        MarkerArray VisualizeSourceProbs();

    public:
        std::vector<std::shared_ptr<class PlaceNode>> nodes;

        struct VisualizationOptions
        {
            float nodeSeparationViz = 1; // multiplier for the origin of each node (for visualization only) Makes it easier to see which area corresponds to which node
            float nodeProbMax = 0.3;
            float cellProbMax = 5e-3;
            float cellProbMin = 1e-5;
            float maxConcentration = 10.0;
            float maxInfoGain = 1e-2;
            float maxResidual = 1;
        } vizOptions;

    private:
        void MergeWindMarkers(MarkerArray& all, const MarkerArray& _new);
        std::vector<Vector2> _entireWindMap; // for visualization only
    };
} // namespace GSL