//
// Created by Jakub Cebula on 11.12.2026.
//

#ifndef IMOPSE_CMOSP_H
#define IMOPSE_CMOSP_H

#pragma once

#include "../../AProblem.h"
#include "../../SProblemEncoding.h"
#include "../../../method/individual/AIndividual.h"
#include "CMOSPTemplate.h"
#include <vector>
#include <array>
#include <cstddef>

struct SMOSPEvaluationResult {
    bool isValid = false;
    std::array<double, CMOSPTemplate::NUM_OBJECTIVES> objectives{0.0, 0.0, 0.0};
    // [0]: length_m, [1]: pm25_dose_ug, [2]: danger_cost
};

class CMOSP : public AProblem {
public:
    static constexpr std::size_t NUM_OBJECTIVES = CMOSPTemplate::NUM_OBJECTIVES;
    static constexpr std::size_t GENOTYPE_SIZE = 6; // [w_len, w_pm25, w_danger, via_x, via_y, use_via]
    static constexpr double INVALID_PATH_PENALTY = 1e9;

private:
    CMOSPTemplate *m_Template;
    bool m_OwnsTemplate;
    SProblemEncoding m_ProblemEncoding;

    std::array<double, NUM_OBJECTIVES> m_ObjectiveScales{1.0, 1.0, 1.0};
    std::array<SMOSPEvaluationResult, NUM_OBJECTIVES> m_ExtremeAnchors;

    double m_BoxMinX = 0.0;
    double m_BoxMaxX = 0.0;
    double m_BoxMinY = 0.0;
    double m_BoxMaxY = 0.0;

    void BuildProblemEncoding();
    void ComputeNormalizationScalesAndBounds();
    std::vector<std::size_t> RunWeightedDijkstraSegment(
            std::size_t startNode,
            std::size_t goalNode,
            const std::array<double, NUM_OBJECTIVES> &weights
    ) const;
    std::size_t FindNearestNodeUTM(double targetX, double targetY) const;
    std::vector<std::size_t> DecodeGenotypeToEdgePath(const std::vector<float> &genotype) const;
    bool CheckWaypointsSequence(const std::vector<std::size_t> &visitedNodes) const;

public:
    explicit CMOSP(CMOSPTemplate *mospTemplate, bool ownsTemplate = true);
    virtual ~CMOSP();

    CMOSP(const CMOSP &) = delete;
    CMOSP& operator=(const CMOSP &) = delete;

    // Implementacja metod czysto wirtualnych z AProblem
    SProblemEncoding &GetProblemEncoding() override;
    void Evaluate(AIndividual &individual) override;
    void LogSolution(AIndividual &individual) override;
    void LogAdditionalData() override;

    // Pomocnicze metody ewaluacji i dostępu do grafu
    SMOSPEvaluationResult EvaluateEdgePath(const std::vector<std::size_t> &edgeIndices) const;
    SMOSPEvaluationResult EvaluateNodePath(const std::vector<std::size_t> &nodeIndices) const;

    const CMOSPTemplate* GetTemplate() const { return m_Template; }
    std::size_t GetObjectivesCount() const { return NUM_OBJECTIVES; }
    std::size_t GetNodesCount() const { return m_Template->GetNodesCount(); }
    std::size_t GetEdgesCount() const { return m_Template->GetEdgesCount(); }
    std::size_t GetOriginNodeIdx() const { return m_Template->GetOriginNodeIdx(); }
    std::size_t GetDestinationNodeIdx() const { return m_Template->GetDestinationNodeIdx(); }
    const std::vector<std::size_t>& GetWaypointNodeIndices() const { return m_Template->GetWaypointNodeIndices(); }
};

#endif //IMOPSE_CMOSP_H
