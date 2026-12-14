//
// Created by Jakub Cebula on 11.12.2026.
//

#include "CMOSPTemplate.h"

#include "CMOSPTemplate.h"
#include <stdexcept>
#include <algorithm>

void CMOSPTemplate::SetGraphData(std::vector<SMOSPNode> &nodes, std::vector<SMOSPEdge> &edges) {
    m_Nodes = std::move(nodes);
    m_Edges = std::move(edges);
    m_IsInitialized = false;
}

void CMOSPTemplate::SetODData(std::vector<SMODPoint> &odPoints, std::vector<SMODPair> &odPairs) {
    m_ODPoints = std::move(odPoints);
    m_ODPairs = std::move(odPairs);
}

void CMOSPTemplate::SetRouteWaypoints(const std::vector<std::size_t> &indices, const std::vector<std::string> &labels) {
    if (indices.size() < 2) {
        throw std::invalid_argument("MOSP route must contain at least origin and destination nodes.");
    }
    m_WaypointNodeIndices = indices;
    m_WaypointLabels = labels;
}

void CMOSPTemplate::ResolveObjectiveIndices() {
    // Domyślne pozycje dla: length_m travel_time_min pm25_dose_ug pm10_dose_ug danger_cost
    m_ObjectiveColumnIndices = {0, 2, 4};

    if (m_CriteriaNames.empty()) {
        return;
    }

    const std::array<std::string, NUM_OBJECTIVES> targetNames = {
            "length_m",
            "pm25_dose_ug",
            "danger_cost"
    };

    for (std::size_t objIdx = 0; objIdx < NUM_OBJECTIVES; ++objIdx) {
        const auto it = std::find(m_CriteriaNames.begin(), m_CriteriaNames.end(), targetNames[objIdx]);
        if (it == m_CriteriaNames.end()) {
            throw std::runtime_error("Missing required criterion in .mosp CRITERIA header: " + targetNames[objIdx]);
        }
        m_ObjectiveColumnIndices[objIdx] = static_cast<std::size_t>(std::distance(m_CriteriaNames.begin(), it));
    }
}

void CMOSPTemplate::Initialize() {
    if (m_IsInitialized) {
        return;
    }

    ResolveObjectiveIndices();

    m_AdjacencyList.clear();
    m_AdjacencyList.resize(m_Nodes.size());
    m_TotalCostUpperBounds = {0.0, 0.0, 0.0};

    const std::size_t idxLength = m_ObjectiveColumnIndices[0];
    const std::size_t idxPm25 = m_ObjectiveColumnIndices[1];
    const std::size_t idxDanger = m_ObjectiveColumnIndices[2];
    const std::size_t maxRequiredCol = std::max({idxLength, idxPm25, idxDanger});

    for (std::size_t eIdx = 0; eIdx < m_Edges.size(); ++eIdx) {
        SMOSPEdge &edge = m_Edges[eIdx];
        edge.edgeIdx = eIdx;

        if (edge.u >= m_Nodes.size() || edge.v >= m_Nodes.size()) {
            throw std::out_of_range("Edge node index out of range in MOSP graph.");
        }
        if (edge.costs.size() <= maxRequiredCol) {
            throw std::runtime_error("Edge does not have enough cost columns for selected MOSP criteria.");
        }

        edge.objectives[0] = edge.costs[idxLength];
        edge.objectives[1] = edge.costs[idxPm25];
        edge.objectives[2] = edge.costs[idxDanger];

        m_AdjacencyList[edge.u].push_back(eIdx);

        for (std::size_t k = 0; k < NUM_OBJECTIVES; ++k) {
            if (edge.objectives[k] < 1e8) {
                m_TotalCostUpperBounds[k] += edge.objectives[k];
            }
        }
    }

    for (std::size_t wp : m_WaypointNodeIndices) {
        if (wp >= m_Nodes.size()) {
            throw std::out_of_range("Route waypoint node index out of range in MOSP graph.");
        }
    }

    m_IsInitialized = true;
}