//
// Created by Kuba on 11.12.2026.
//

#ifndef IMOPSE_CFLOATMUTATION_H
#define IMOPSE_CFLOATMUTATION_H


#pragma once

#include "../../AMutation.h"
#include <cstddef>

class CFloatMutation : public AMutation {
private:
    float m_MutProb;
    float m_Sigma;

public:
    explicit CFloatMutation(float mutProb, float sigma = 0.15f)
            : m_MutProb(mutProb), m_Sigma(sigma) {}

    void Mutate(SProblemEncoding &problemEncoding, AIndividual &child) override;

    std::size_t GetParamCount() const override { return 2; }
    float* GetParamValue(int paramIdx) override;
};


#endif //IMOPSE_CFLOATMUTATION_H
