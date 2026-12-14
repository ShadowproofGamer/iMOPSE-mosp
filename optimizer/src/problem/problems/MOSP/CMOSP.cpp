//
// Created by Jakub Cebula on 11.12.2026.
//

#include "CMOSP.h"
#include <iostream>
#include <queue>
#include <limits>
#include <cmath>
#include <algorithm>
#include <stdexcept>

CMOSP::CMOSP(CMOSPTemplate *mospTemplate, bool ownsTemplate)
        : m_Template(mospTemplate), m_OwnsTemplate(ownsTemplate) {
    if (m_Template == nullptr) {
        throw std::invalid_argument("CMOSPTemplate pointer cannot be null.");
    }
    m_Template->Initialize();
    BuildProblemEncoding();
    ComputeNormalizationScalesAndBounds();
}

CMOSP::~CMOSP() {
    if (m_OwnsTemplate && m_Template != nullptr) {
        delete m_Template;
        m_Template = nullptr;
    }
}

void CMOSP::BuildProblemEncoding() {
    m_ProblemEncoding.m_objectivesNumber = static_cast<int>(NUM_OBJECTIVES);
    m_ProblemEncoding.m_Encoding.clear();

    SEncodingSection section;
    section.m_SectionType = EEncodingType::FLOAT;
    section.m_SectionDescription.reserve(GENOTYPE_SIZE);

    for (std::size_t i = 0; i < GENOTYPE_SIZE; ++i) {
        SEncodingDescriptor desc;
        desc.m_MinValue = 0.0f;
        desc.m_MaxValue = 1.0f;
        section.m_SectionDescription.push_back(desc);
    }

    m_ProblemEncoding.m_Encoding.push_back(std::move(section));
}

void CMOSP::ComputeNormalizationScalesAndBounds() {
    const auto &waypoints = m_Template->GetWaypointNodeIndices();
    const auto &nodes = m_Template->GetNodes();

    for (std::size_t obj = 0; obj < NUM_OBJECTIVES; ++obj) {
        std::array<double, NUM_OBJECTIVES> unitWeights{1e-9, 1e-9, 1e-9};
        unitWeights[obj] = 1.0;

        std::vector<std::size_t> fullPath;
        for (std::size_t i = 0; i + 1 < waypoints.size(); ++i) {
            std::vector<std::size_t> seg = RunWeightedDijkstraSegment(waypoints[i], waypoints[i + 1], unitWeights);
            fullPath.insert(fullPath.end(), seg.begin(), seg.end());
        }

        SMOSPEvaluationResult anchor = EvaluateEdgePath(fullPath);
        m_ExtremeAnchors[obj] = anchor;
        m_ObjectiveScales[obj] = (anchor.isValid && anchor.objectives[obj] > 1e-6)
                                 ? anchor.objectives[obj]
                                 : 1.0;
    }

    double minX = std::numeric_limits<double>::max();
    double maxX = std::numeric_limits<double>::lowest();
    double minY = std::numeric_limits<double>::max();
    double maxY = std::numeric_limits<double>::lowest();

    for (std::size_t wpIdx : waypoints) {
        minX = std::min(minX, nodes[wpIdx].utmX);
        maxX = std::max(maxX, nodes[wpIdx].utmX);
        minY = std::min(minY, nodes[wpIdx].utmY);
        maxY = std::max(maxY, nodes[wpIdx].utmY);
    }

    const double span = std::max({maxX - minX, maxY - minY, 1000.0});
    const double margin = 0.35 * span;
    m_BoxMinX = minX - margin;
    m_BoxMaxX = maxX + margin;
    m_BoxMinY = minY - margin;
    m_BoxMaxY = maxY + margin;
}

SProblemEncoding &CMOSP::GetProblemEncoding() {
    return m_ProblemEncoding;
}

void CMOSP::Evaluate(AIndividual &individual) {
    const std::vector<float> &genotype = individual.m_Genotype.m_FloatGenotype;
    const std::vector<std::size_t> edgePath = DecodeGenotypeToEdgePath(genotype);
    const SMOSPEvaluationResult evalRes = EvaluateEdgePath(edgePath);

    individual.m_isValid = evalRes.isValid;
    individual.m_Evaluation.resize(NUM_OBJECTIVES);
    for (std::size_t k = 0; k < NUM_OBJECTIVES; ++k) {
        individual.m_Evaluation[k] = static_cast<float>(evalRes.objectives[k]);
    }
}

void CMOSP::LogSolution(AIndividual &individual) {
    const std::vector<float> &genotype = individual.m_Genotype.m_FloatGenotype;
    const std::vector<std::size_t> edgePath = DecodeGenotypeToEdgePath(genotype);
    const SMOSPEvaluationResult evalRes = EvaluateEdgePath(edgePath);

    std::cout << "VALID: " << (evalRes.isValid ? "true" : "false") << "\n";
    std::cout << "OBJECTIVES (length_m, pm25_dose_ug, danger_cost): "
              << evalRes.objectives[0] << " "
              << evalRes.objectives[1] << " "
              << evalRes.objectives[2] << "\n";

    std::cout << "EDGES_COUNT: " << edgePath.size() << "\n";
    if (!edgePath.empty()) {
        const auto &edges = m_Template->GetEdges();
        const auto &nodes = m_Template->GetNodes();

        std::cout << "OSM_NODE_PATH: " << nodes[edges[edgePath.front()].u].osmId;
        for (std::size_t eIdx : edgePath) {
            std::cout << " -> " << nodes[edges[eIdx].v].osmId;
        }
        std::cout << "\n";
    }
    std::cout << "---\n";
}

void CMOSP::LogAdditionalData() {
    std::cout << "MOSP_INSTANCE: " << m_Template->GetFileName() << "\n";
    std::cout << "NODES: " << m_Template->GetNodesCount()
              << " | EDGES: " << m_Template->GetEdgesCount() << "\n";

    std::cout << "ROUTE_WAYPOINTS:";
    const auto &labels = m_Template->GetWaypointLabels();
    const auto &wpNodes = m_Template->GetWaypointNodeIndices();
    for (std::size_t i = 0; i < wpNodes.size(); ++i) {
        const std::string lbl = (i < labels.size()) ? labels[i] : "WP";
        std::cout << " " << lbl << "(idx=" << wpNodes[i] << ")";
    }
    std::cout << "\n";

    const auto objNames = m_Template->GetActiveObjectiveNames();
    for (std::size_t k = 0; k < NUM_OBJECTIVES; ++k) {
        std::cout << "EXTREME_ANCHOR[" << objNames[k] << "]: "
                  << "length_m=" << m_ExtremeAnchors[k].objectives[0] << ", "
                  << "pm25_dose_ug=" << m_ExtremeAnchors[k].objectives[1] << ", "
                  << "danger_cost=" << m_ExtremeAnchors[k].objectives[2] << "\n";
    }
}

std::vector<std::size_t> CMOSP::RunWeightedDijkstraSegment(
        std::size_t startNode,
        std::size_t goalNode,
        const std::array<double, NUM_OBJECTIVES> &weights
) const {
    if (startNode == goalNode) {
        return {};
    }

    const std::size_t numNodes = m_Template->GetNodesCount();
    const auto &edges = m_Template->GetEdges();
    const auto &adj = m_Template->GetAdjacencyList();

    constexpr double INF = std::numeric_limits<double>::infinity();
    constexpr std::size_t NONE = std::numeric_limits<std::size_t>::max();

    std::vector<double> dist(numNodes, INF);
    std::vector<std::size_t> parentEdge(numNodes, NONE);

    using QueueEntry = std::pair<double, std::size_t>;
    std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry>> pq;

    dist[startNode] = 0.0;
    pq.emplace(0.0, startNode);

    while (!pq.empty()) {
        const auto [d, u] = pq.top();
        pq.pop();

        if (d > dist[u]) {
            continue;
        }
        if (u == goalNode) {
            break;
        }

        for (std::size_t eIdx : adj[u]) {
            const SMOSPEdge &edge = edges[eIdx];
            if (edge.objectives[0] >= 1e8 || edge.objectives[1] >= 1e8 || edge.objectives[2] >= 1e8) {
                continue;
            }

            const double stepCost =
                    weights[0] * (edge.objectives[0] / m_ObjectiveScales[0]) +
                    weights[1] * (edge.objectives[1] / m_ObjectiveScales[1]) +
                    weights[2] * (edge.objectives[2] / m_ObjectiveScales[2]);

            const double nextDist = d + std::max(stepCost, 1e-12);
            if (nextDist < dist[edge.v]) {
                dist[edge.v] = nextDist;
                parentEdge[edge.v] = eIdx;
                pq.emplace(nextDist, edge.v);
            }
        }
    }

    if (parentEdge[goalNode] == NONE) {
        return {};
    }

    std::vector<std::size_t> path;
    std::size_t curr = goalNode;
    while (curr != startNode && parentEdge[curr] != NONE) {
        const std::size_t eIdx = parentEdge[curr];
        path.push_back(eIdx);
        curr = edges[eIdx].u;
    }
    std::reverse(path.begin(), path.end());
    return path;
}

std::size_t CMOSP::FindNearestNodeUTM(double targetX, double targetY) const {
    const auto &nodes = m_Template->GetNodes();
    std::size_t bestIdx = 0;
    double bestDistSq = std::numeric_limits<double>::max();

    for (std::size_t i = 0; i < nodes.size(); ++i) {
        const double dx = nodes[i].utmX - targetX;
        const double dy = nodes[i].utmY - targetY;
        const double dSq = dx * dx + dy * dy;
        if (dSq < bestDistSq) {
            bestDistSq = dSq;
            bestIdx = i;
        }
    }
    return bestIdx;
}

std::vector<std::size_t> CMOSP::DecodeGenotypeToEdgePath(const std::vector<float> &genotype) const {
    const double g0 = (genotype.size() > 0) ? std::clamp(static_cast<double>(genotype[0]), 0.0, 1.0) : 0.33;
    const double g1 = (genotype.size() > 1) ? std::clamp(static_cast<double>(genotype[1]), 0.0, 1.0) : 0.33;
    const double g2 = (genotype.size() > 2) ? std::clamp(static_cast<double>(genotype[2]), 0.0, 1.0) : 0.33;
    const double g3 = (genotype.size() > 3) ? std::clamp(static_cast<double>(genotype[3]), 0.0, 1.0) : 0.5;
    const double g4 = (genotype.size() > 4) ? std::clamp(static_cast<double>(genotype[4]), 0.0, 1.0) : 0.5;
    const double g5 = (genotype.size() > 5) ? std::clamp(static_cast<double>(genotype[5]), 0.0, 1.0) : 0.0;

    const std::array<double, NUM_OBJECTIVES> weights{
            g0 * g0 + 1e-6,
            g1 * g1 + 1e-6,
            g2 * g2 + 1e-6
    };

    std::vector<std::size_t> activeWaypoints = m_Template->GetWaypointNodeIndices();

    if (g5 >= 0.5 && activeWaypoints.size() == 2) {
        const double viaX = m_BoxMinX + g3 * (m_BoxMaxX - m_BoxMinX);
        const double viaY = m_BoxMinY + g4 * (m_BoxMaxY - m_BoxMinY);
        const std::size_t viaNode = FindNearestNodeUTM(viaX, viaY);
        if (viaNode != activeWaypoints.front() && viaNode != activeWaypoints.back()) {
            activeWaypoints = {activeWaypoints.front(), viaNode, activeWaypoints.back()};
        }
    }

    std::vector<std::size_t> fullEdgePath;
    for (std::size_t i = 0; i + 1 < activeWaypoints.size(); ++i) {
        if (activeWaypoints[i] == activeWaypoints[i + 1]) {
            continue;
        }
        std::vector<std::size_t> segment = RunWeightedDijkstraSegment(
                activeWaypoints[i], activeWaypoints[i + 1], weights
        );
        if (segment.empty()) {
            return {};
        }
        fullEdgePath.insert(fullEdgePath.end(), segment.begin(), segment.end());
    }

    return fullEdgePath;
}

bool CMOSP::CheckWaypointsSequence(const std::vector<std::size_t> &visitedNodes) const {
    const auto &waypoints = m_Template->GetWaypointNodeIndices();
    if (visitedNodes.size() < waypoints.size()) {
        return false;
    }
    if (visitedNodes.front() != waypoints.front() || visitedNodes.back() != waypoints.back()) {
        return false;
    }

    std::size_t wpIdx = 0;
    for (std::size_t node : visitedNodes) {
        if (node == waypoints[wpIdx]) {
            ++wpIdx;
            if (wpIdx == waypoints.size()) {
                return true;
            }
        }
    }
    return false;
}

SMOSPEvaluationResult CMOSP::EvaluateEdgePath(const std::vector<std::size_t> &edgeIndices) const {
    SMOSPEvaluationResult res;
    res.objectives = {INVALID_PATH_PENALTY, INVALID_PATH_PENALTY, INVALID_PATH_PENALTY};

    if (edgeIndices.empty()) {
        return res;
    }

    const auto &edges = m_Template->GetEdges();
    const std::size_t totalEdges = edges.size();

    std::vector<std::size_t> visitedNodes;
    visitedNodes.reserve(edgeIndices.size() + 1);
    std::array<double, NUM_OBJECTIVES> acc{0.0, 0.0, 0.0};

    for (std::size_t i = 0; i < edgeIndices.size(); ++i) {
        const std::size_t eIdx = edgeIndices[i];
        if (eIdx >= totalEdges) {
            return res;
        }

        const SMOSPEdge &edge = edges[eIdx];
        if (i == 0) {
            visitedNodes.push_back(edge.u);
        } else if (edges[edgeIndices[i - 1]].v != edge.u) {
            return res;
        }

        visitedNodes.push_back(edge.v);
        acc[0] += edge.objectives[0];
        acc[1] += edge.objectives[1];
        acc[2] += edge.objectives[2];
    }

    if (!CheckWaypointsSequence(visitedNodes)) {
        return res;
    }

    res.isValid = true;
    res.objectives = acc;
    return res;
}

SMOSPEvaluationResult CMOSP::EvaluateNodePath(const std::vector<std::size_t> &nodeIndices) const {
    SMOSPEvaluationResult res;
    res.objectives = {INVALID_PATH_PENALTY, INVALID_PATH_PENALTY, INVALID_PATH_PENALTY};

    if (!CheckWaypointsSequence(nodeIndices)) {
        return res;
    }

    const auto &edges = m_Template->GetEdges();
    const auto &adj = m_Template->GetAdjacencyList();
    const std::size_t totalNodes = m_Template->GetNodesCount();

    std::array<double, NUM_OBJECTIVES> acc{0.0, 0.0, 0.0};

    for (std::size_t i = 0; i + 1 < nodeIndices.size(); ++i) {
        const std::size_t u = nodeIndices[i];
        const std::size_t v = nodeIndices[i + 1];

        if (u >= totalNodes || v >= totalNodes) {
            return res;
        }

        const SMOSPEdge *bestEdge = nullptr;
        for (std::size_t eIdx : adj[u]) {
            const SMOSPEdge &cand = edges[eIdx];
            if (cand.v == v && (bestEdge == nullptr || cand.objectives[0] < bestEdge->objectives[0])) {
                bestEdge = &cand;
            }
        }

        if (bestEdge == nullptr) {
            return res;
        }

        acc[0] += bestEdge->objectives[0];
        acc[1] += bestEdge->objectives[1];
        acc[2] += bestEdge->objectives[2];
    }

    res.isValid = true;
    res.objectives = acc;
    return res;
}