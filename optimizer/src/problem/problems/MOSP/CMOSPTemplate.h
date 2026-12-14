//
// Created by Jakub Cebula on 11.12.2026.
//

#ifndef IMOPSE_CMOSPTEMPLATE_H
#define IMOPSE_CMOSPTEMPLATE_H


#pragma once

#include <string>
#include <vector>
#include <array>
#include <cstddef>
#include <cstdint>

struct SMOSPNode {
    std::size_t idx = 0;
    std::int64_t osmId = 0;
    double lon = 0.0;
    double lat = 0.0;
    double utmX = 0.0;
    double utmY = 0.0;
};

struct SMOSPEdge {
    std::size_t edgeIdx = 0;
    std::size_t u = 0;
    std::size_t v = 0;
    std::vector<double> costs;                  // Wszystkie 5 kryteriów z pliku .mosp
    std::array<double, 3> objectives{0.0, 0.0, 0.0}; // [0]: length_m, [1]: pm25_dose_ug, [2]: danger_cost
};

struct SMODPoint {
    std::string pointId;
    std::size_t nodeIdx = 0;
    std::int64_t osmId = 0;
    std::string zone;
    double lon = 0.0;
    double lat = 0.0;
    std::string shortName;
};

struct SMODPair {
    std::string pairId;
    std::string originId;
    std::string destinationId;
    std::size_t originNodeIdx = 0;
    std::size_t destinationNodeIdx = 0;
    std::int64_t originOsmId = 0;
    std::int64_t destinationOsmId = 0;
    std::string tripType;
};

class CMOSPTemplate {
public:
    static constexpr std::size_t NUM_OBJECTIVES = 3;

private:
    std::string m_FileName;
    std::vector<std::string> m_CriteriaNames;
    std::array<std::size_t, NUM_OBJECTIVES> m_ObjectiveColumnIndices{0, 2, 4};

    std::vector<SMOSPNode> m_Nodes;
    std::vector<SMOSPEdge> m_Edges;
    std::vector<std::vector<std::size_t>> m_AdjacencyList; // u -> lista indeksów krawędzi w m_Edges

    std::vector<SMODPoint> m_ODPoints;
    std::vector<SMODPair> m_ODPairs;

    std::vector<std::size_t> m_WaypointNodeIndices; // [Start, opcjonalne punkty pośrednie..., Cel]
    std::vector<std::string> m_WaypointLabels;      // np. ["P01", "P19", "P23"]

    std::array<double, NUM_OBJECTIVES> m_TotalCostUpperBounds{0.0, 0.0, 0.0};
    bool m_IsInitialized = false;

    void ResolveObjectiveIndices();

public:
    CMOSPTemplate() = default;

    // Settery wywoływane przez CMOSPFactory
    void SetFileName(const std::string &fileName) { m_FileName = fileName; }
    void SetCriteriaNames(const std::vector<std::string> &criteria) { m_CriteriaNames = criteria; }
    void SetGraphData(std::vector<SMOSPNode> &nodes, std::vector<SMOSPEdge> &edges);
    void SetODData(std::vector<SMODPoint> &odPoints, std::vector<SMODPair> &odPairs);
    void SetRouteWaypoints(const std::vector<std::size_t> &indices, const std::vector<std::string> &labels);

    // Buduje listę sąsiedztwa, mapuje 3 cele i wylicza górne ograniczenia kosztów
    void Initialize();

    // Gettery struktury grafu i celów
    const std::string& GetFileName() const { return m_FileName; }
    const std::vector<std::string>& GetCriteriaNames() const { return m_CriteriaNames; }
    std::array<std::string, NUM_OBJECTIVES> GetActiveObjectiveNames() const {
        return {"length_m", "pm25_dose_ug", "danger_cost"};
    }

    const std::vector<SMOSPNode>& GetNodes() const { return m_Nodes; }
    const std::vector<SMOSPEdge>& GetEdges() const { return m_Edges; }
    const std::vector<std::vector<std::size_t>>& GetAdjacencyList() const { return m_AdjacencyList; }
    const std::vector<std::size_t>& GetOutgoingEdges(std::size_t nodeIdx) const { return m_AdjacencyList[nodeIdx]; }

    std::size_t GetNodesCount() const { return m_Nodes.size(); }
    std::size_t GetEdgesCount() const { return m_Edges.size(); }

    const std::vector<SMODPoint>& GetODPoints() const { return m_ODPoints; }
    const std::vector<SMODPair>& GetODPairs() const { return m_ODPairs; }

    // Gettery aktywnej trasy (Start -> [Pośrednie] -> Cel)
    const std::vector<std::size_t>& GetWaypointNodeIndices() const { return m_WaypointNodeIndices; }
    const std::vector<std::string>& GetWaypointLabels() const { return m_WaypointLabels; }
    std::size_t GetOriginNodeIdx() const { return m_WaypointNodeIndices.front(); }
    std::size_t GetDestinationNodeIdx() const { return m_WaypointNodeIndices.back(); }
    bool HasIntermediateWaypoints() const { return m_WaypointNodeIndices.size() > 2; }

    const std::array<double, NUM_OBJECTIVES>& GetUpperBounds() const { return m_TotalCostUpperBounds; }
};


#endif //IMOPSE_CMOSPTEMPLATE_H


