//
// Created by Kuba on 11.12.2026.
//

#include "CFloatMutation.h"
#include <random>
#include <algorithm>

float* CFloatMutation::GetParamValue(int paramIdx) {
    if (paramIdx == 0) {
        return &m_MutProb;
    }
    if (paramIdx == 1) {
        return &m_Sigma;
    }
    return nullptr;
}

void CFloatMutation::Mutate(SProblemEncoding &problemEncoding, AIndividual &child) {
    static thread_local std::mt19937 rng(std::random_device{}());
    std::uniform_real_distribution<float> probDist(0.0f, 1.0f);
    std::normal_distribution<float> gaussDist(0.0f, m_Sigma);

    auto &genes = child.m_Genotype.m_FloatGenotype;
    if (problemEncoding.m_Encoding.empty()) {
        return;
    }

    const auto &descriptions = problemEncoding.m_Encoding[0].m_SectionDescription;
    const std::size_t count = std::min(genes.size(), descriptions.size());

    for (std::size_t i = 0; i < count; ++i) {
        if (probDist(rng) < m_MutProb) {
            const float minVal = descriptions[i].m_MinValue;
            const float maxVal = descriptions[i].m_MaxValue;
            const float mutated = genes[i] + gaussDist(rng) * (maxVal - minVal);
            genes[i] = std::clamp(mutated, minVal, maxVal);
        }
    }
}
