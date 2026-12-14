//
// Created by Jakub Cebula on 11.12.2026.
//
#include "CMOSPFactory.h"
#include <sstream>
#include <stdexcept>
#include <algorithm>

const std::string CMOSPFactory::s_Delimiter = ": ";
const std::string CMOSPFactory::s_NodesKey = "NODES:";
const std::string CMOSPFactory::s_EdgesKey = "EDGES:";
const std::string CMOSPFactory::s_OdPointsKey = "OD_POINTS:";
const std::string CMOSPFactory::s_OdPairsKey = "OD_PAIRS:";
const std::string CMOSPFactory::s_ConnectionsKey = "CONNECTIONS:";
const std::string CMOSPFactory::s_CriteriaKey = "CRITERIA:";

const std::string CMOSPFactory::s_NodeCoordSectionKey = "NODE_COORD_SECTION";
const std::string CMOSPFactory::s_EdgeSectionKey = "EDGE_SECTION";
const std::string CMOSPFactory::s_OdPointSectionKey = "OD_POINT_SECTION";
const std::string CMOSPFactory::s_OdPairSectionKey = "OD_PAIR_SECTION";

std::string CMOSPFactory::Trim(const std::string &str) {
    const std::string whitespace = " \t\r\n";
    const std::size_t start = str.find_first_not_of(whitespace);
    if (start == std::string::npos) {
        return "";
    }
    const std::size_t end = str.find_last_not_of(whitespace);
    return str.substr(start, end - start + 1);
}

std::vector<std::string> CMOSPFactory::SplitByChar(const std::string &str, char delimiter) {
    std::vector<std::string> tokens;
    std::stringstream ss(str);
    std::string item;
    while (std::getline(ss, item, delimiter)) {
        std::string cleaned = Trim(item);
        if (!cleaned.empty()) {
            tokens.push_back(cleaned);
        }
    }
    return tokens;
}

CMOSP* CMOSPFactory::CreateMOSP(const char *problemDefinitionPath) {
    auto *mospTemplate = ReadCMOSPTemplate(problemDefinitionPath);
    return new CMOSP(mospTemplate);
}

CMOSPTemplate* CMOSPFactory::ReadCMOSPTemplate(const char *problemDefinitionPath) {
    std::ifstream readFileStream(problemDefinitionPath);
    if (!readFileStream.is_open()) {
        throw std::runtime_error(std::string("Cannot open MOSP file: ") + problemDefinitionPath);
    }

    auto *result = new CMOSPTemplate();

    // 1. Odczyt nagłówków liczbowych (NODES, EDGES, OD_POINTS, OD_PAIRS)
    int numNodes = 0;
    if (!CReadUtils::GotoReadIntegerByKey(readFileStream, s_NodesKey, s_Delimiter, numNodes)) {
        throw std::runtime_error("Error reading NODES count for MOSP");
    }

    int numEdges = 0;
    if (!CReadUtils::GotoReadIntegerByKey(readFileStream, s_EdgesKey, s_Delimiter, numEdges)) {
        throw std::runtime_error("Error reading EDGES count for MOSP");
    }

    int numOdPoints = 0;
    if (!CReadUtils::GotoReadIntegerByKey(readFileStream, s_OdPointsKey, s_Delimiter, numOdPoints)) {
        throw std::runtime_error("Error reading OD_POINTS count for MOSP");
    }

    int numOdPairs = 0;
    if (!CReadUtils::GotoReadIntegerByKey(readFileStream, s_OdPairsKey, s_Delimiter, numOdPairs)) {
        throw std::runtime_error("Error reading OD_PAIRS count for MOSP");
    }

    // 2. Odczyt linii CONNECTIONS: P_X, P_Y, [...] oraz CRITERIA:
    readFileStream.clear();
    readFileStream.seekg(0);

    std::string line;
    if (!CReadUtils::GotoLineByKey(readFileStream, s_ConnectionsKey, line)) {
        throw std::runtime_error("Error reading CONNECTIONS header for MOSP");
    }
    const std::size_t connDelimPos = line.find(s_Delimiter);
    if (connDelimPos == std::string::npos) {
        throw std::runtime_error("Invalid CONNECTIONS format in MOSP header");
    }
    const std::string connectionsRaw = Trim(line.substr(connDelimPos + s_Delimiter.length()));

    if (connectionsRaw.find(';') != std::string::npos) {
        throw std::runtime_error("Multiple routes (';') are not supported in a single .mosp file");
    }

    std::vector<std::string> criteriaNames;
    if (CReadUtils::GotoLineByKey(readFileStream, s_CriteriaKey, line)) {
        const std::size_t critDelimPos = line.find(s_Delimiter);
        if (critDelimPos != std::string::npos) {
            criteriaNames = CReadUtils::SplitLine(Trim(line.substr(critDelimPos + s_Delimiter.length())));
        }
    }

    // 3. Odczyt sekcji grafu i punktów OD
    readFileStream.clear();
    readFileStream.seekg(0);

    std::vector<SMOSPNode> nodes;
    ReadNodes(readFileStream, numNodes, nodes);

    std::vector<SMOSPEdge> edges;
    ReadEdges(readFileStream, numEdges, edges);

    std::vector<SMODPoint> odPoints;
    std::unordered_map<std::string, std::size_t> pointIdToNodeIdx;
    ReadODPoints(readFileStream, numOdPoints, odPoints, pointIdToNodeIdx);

    std::vector<SMODPair> odPairs;
    ReadODPairs(readFileStream, numOdPairs, odPairs);

    // 4. Rozwiązanie pojedynczej trasy z CONNECTIONS: na indeksy węzłów w grafie (0..N-1)
    std::vector<std::string> routePointLabels;
    std::vector<std::size_t> waypointNodeIndices = ResolveConnectionWaypoints(
            connectionsRaw, pointIdToNodeIdx, odPairs, routePointLabels
    );

    // 5. Zapis nazwy pliku (obsługa separatorów '/' oraz '\')
    std::string pathString(problemDefinitionPath);
    const std::size_t lastSlash = pathString.find_last_of("/\\");
    const std::size_t fileNameStartPos = (lastSlash == std::string::npos) ? 0 : lastSlash + 1;
    const std::size_t fileNameEndPos = pathString.rfind('.');
    result->SetFileName(pathString.substr(fileNameStartPos, fileNameEndPos - fileNameStartPos));

    // 6. Wypełnienie szablonu problemu MOSP
    result->SetCriteriaNames(criteriaNames);
    result->SetGraphData(nodes, edges);
    result->SetODData(odPoints, odPairs);
    result->SetRouteWaypoints(waypointNodeIndices, routePointLabels);

    readFileStream.close();
    return result;
}

void CMOSPFactory::ReadNodes(std::ifstream &fileStream, int numNodes, std::vector<SMOSPNode> &nodes) {
    std::string line;
    if (!CReadUtils::GotoLineByKey(fileStream, s_NodeCoordSectionKey, line)) {
        throw std::runtime_error("Error reading NODE_COORD_SECTION for MOSP");
    }

    nodes.reserve(static_cast<std::size_t>(numNodes));
    for (int i = 0; i < numNodes; ++i) {
        if (!std::getline(fileStream, line)) {
            throw std::runtime_error("Unexpected EOF in NODE_COORD_SECTION");
        }
        const std::vector<std::string> vec = CReadUtils::SplitLine(Trim(line));
        // Format: idx osmid lon lat utm_x utm_y
        SMOSPNode node;
        node.idx = static_cast<std::size_t>(std::stoull(vec[0]));
        node.osmId = std::stoll(vec[1]);
        node.lon = std::stod(vec[2]);
        node.lat = std::stod(vec[3]);
        node.utmX = std::stod(vec[4]);
        node.utmY = std::stod(vec[5]);
        nodes.push_back(node);
    }
}

void CMOSPFactory::ReadEdges(std::ifstream &fileStream, int numEdges, std::vector<SMOSPEdge> &edges) {
    std::string line;
    if (!CReadUtils::GotoLineByKey(fileStream, s_EdgeSectionKey, line)) {
        throw std::runtime_error("Error reading EDGE_SECTION for MOSP");
    }

    edges.reserve(static_cast<std::size_t>(numEdges));
    for (int i = 0; i < numEdges; ++i) {
        if (!std::getline(fileStream, line)) {
            throw std::runtime_error("Unexpected EOF in EDGE_SECTION");
        }
        const std::vector<std::string> vec = CReadUtils::SplitLine(Trim(line));
        // Format: u_idx v_idx length_m travel_time_min pm25_dose_ug pm10_dose_ug discomfort_cost
        SMOSPEdge edge;
        edge.u = static_cast<std::size_t>(std::stoull(vec[0]));
        edge.v = static_cast<std::size_t>(std::stoull(vec[1]));
        edge.costs.reserve(vec.size() - 2);
        for (std::size_t c = 2; c < vec.size(); ++c) {
            edge.costs.push_back(std::stod(vec[c]));
        }
        edges.push_back(std::move(edge));
    }
}

void CMOSPFactory::ReadODPoints(
        std::ifstream &fileStream,
        int numOdPoints,
        std::vector<SMODPoint> &odPoints,
        std::unordered_map<std::string, std::size_t> &pointIdToNodeIdx
) {
    std::string line;
    if (!CReadUtils::GotoLineByKey(fileStream, s_OdPointSectionKey, line)) {
        throw std::runtime_error("Error reading OD_POINT_SECTION for MOSP");
    }

    odPoints.reserve(static_cast<std::size_t>(numOdPoints));
    for (int i = 0; i < numOdPoints; ++i) {
        if (!std::getline(fileStream, line)) {
            throw std::runtime_error("Unexpected EOF in OD_POINT_SECTION");
        }
        const std::vector<std::string> vec = CReadUtils::SplitLine(Trim(line));
        // Format: point_id node_idx osmid zone lon lat short_name
        SMODPoint pt;
        pt.pointId = vec[0];
        pt.nodeIdx = static_cast<std::size_t>(std::stoull(vec[1]));
        pt.osmId = std::stoll(vec[2]);
        pt.zone = vec[3];
        pt.lon = std::stod(vec[4]);
        pt.lat = std::stod(vec[5]);
        pt.shortName = (vec.size() > 6) ? vec[6] : vec[0];

        pointIdToNodeIdx[pt.pointId] = pt.nodeIdx;
        odPoints.push_back(std::move(pt));
    }
}

void CMOSPFactory::ReadODPairs(std::ifstream &fileStream, int numOdPairs, std::vector<SMODPair> &odPairs) {
    std::string line;
    if (!CReadUtils::GotoLineByKey(fileStream, s_OdPairSectionKey, line)) {
        throw std::runtime_error("Error reading OD_PAIR_SECTION for MOSP");
    }

    odPairs.reserve(static_cast<std::size_t>(numOdPairs));
    for (int i = 0; i < numOdPairs; ++i) {
        if (!std::getline(fileStream, line)) {
            throw std::runtime_error("Unexpected EOF in OD_PAIR_SECTION");
        }
        const std::vector<std::string> vec = CReadUtils::SplitLine(Trim(line));
        // Format: pair_id origin_id destination_id origin_node_idx destination_node_idx origin_osmid destination_osmid trip_type
        SMODPair pr;
        pr.pairId = vec[0];
        pr.originId = vec[1];
        pr.destinationId = vec[2];
        pr.originNodeIdx = static_cast<std::size_t>(std::stoull(vec[3]));
        pr.destinationNodeIdx = static_cast<std::size_t>(std::stoull(vec[4]));
        pr.originOsmId = std::stoll(vec[5]);
        pr.destinationOsmId = std::stoll(vec[6]);
        pr.tripType = (vec.size() > 7) ? vec[7] : "";
        odPairs.push_back(std::move(pr));
    }
}

std::vector<std::size_t> CMOSPFactory::ResolveConnectionWaypoints(
        const std::string &connectionsRaw,
        const std::unordered_map<std::string, std::size_t> &pointIdToNodeIdx,
        const std::vector<SMODPair> &odPairs,
        std::vector<std::string> &outPointLabels
) {
    outPointLabels.clear();
    std::vector<std::size_t> waypointIndices;

    // Obsługa bezpośredniego wskazania pojedynczej pary z OD_PAIR_SECTION (np. "CONNECTIONS: OD_01_TAM")
    if (connectionsRaw.find(',') == std::string::npos) {
        for (const auto &pr : odPairs) {
            if (pr.pairId == connectionsRaw) {
                outPointLabels = { pr.originId, pr.destinationId };
                return { pr.originNodeIdx, pr.destinationNodeIdx };
            }
        }
        throw std::runtime_error("Invalid CONNECTIONS value (expected 'P_X, P_Y, [...]' or valid pair_id): " + connectionsRaw);
    }

    // Standardowy format: P_X, P_Y, [...]
    const std::vector<std::string> tokens = SplitByChar(connectionsRaw, ',');
    if (tokens.size() < 2) {
        throw std::runtime_error("CONNECTIONS must contain at least origin and destination points");
    }

    waypointIndices.reserve(tokens.size());
    outPointLabels.reserve(tokens.size());

    for (const std::string &pid : tokens) {
        const auto it = pointIdToNodeIdx.find(pid);
        if (it == pointIdToNodeIdx.end()) {
            throw std::runtime_error("Unknown point ID in CONNECTIONS: " + pid);
        }
        outPointLabels.push_back(pid);
        waypointIndices.push_back(it->second);
    }

    return waypointIndices;
}