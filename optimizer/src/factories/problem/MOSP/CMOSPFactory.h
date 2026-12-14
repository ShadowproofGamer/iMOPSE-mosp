//
// Created by Jakub Cebula on 11.12.2026.
//

#ifndef IMOPSE_CMOSPFACTORY_H
#define IMOPSE_CMOSPFACTORY_H

#endif //IMOPSE_CMOSPFACTORY_H

#pragma once

#include "../../../utils/fileReader/CReadUtils.h"
#include "../../../problem/problems/MOSP/CMOSP.h"
#include <string>
#include <vector>
#include <unordered_map>
#include <fstream>
#include <cstddef>

class CMOSPFactory {
private:
    static const std::string s_Delimiter;
    static const std::string s_NodesKey;
    static const std::string s_EdgesKey;
    static const std::string s_OdPointsKey;
    static const std::string s_OdPairsKey;
    static const std::string s_ConnectionsKey;
    static const std::string s_CriteriaKey;

    static const std::string s_NodeCoordSectionKey;
    static const std::string s_EdgeSectionKey;
    static const std::string s_OdPointSectionKey;
    static const std::string s_OdPairSectionKey;

    static std::string Trim(const std::string &str);
    static std::vector<std::string> SplitByChar(const std::string &str, char delimiter);

    static void ReadNodes(std::ifstream &fileStream, int numNodes, std::vector<SMOSPNode> &nodes);
    static void ReadEdges(std::ifstream &fileStream, int numEdges, std::vector<SMOSPEdge> &edges);
    static void ReadODPoints(
            std::ifstream &fileStream,
            int numOdPoints,
            std::vector<SMODPoint> &odPoints,
            std::unordered_map<std::string, std::size_t> &pointIdToNodeIdx
    );
    static void ReadODPairs(std::ifstream &fileStream, int numOdPairs, std::vector<SMODPair> &odPairs);
    static std::vector<std::size_t> ResolveConnectionWaypoints(
            const std::string &connectionsRaw,
            const std::unordered_map<std::string, std::size_t> &pointIdToNodeIdx,
            const std::vector<SMODPair> &odPairs,
            std::vector<std::string> &outPointLabels
    );

public:
    static CMOSPTemplate* ReadCMOSPTemplate(const char *problemDefinitionPath);
    static CMOSP* CreateMOSP(const char *problemDefinitionPath);
};