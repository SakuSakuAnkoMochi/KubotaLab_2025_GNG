#ifndef GRAPH_HPP
#define GRAPH_HPP
#include <vector>
#include <unordered_map>
#include <functional>
#include <rclcpp/rclcpp.hpp>
struct Node
{
    std::vector<int> edges;
    float position[3];
    int id;
};
struct Edge
{
    int a;
    int b;
    int id;
};

class Graph
{
private:
    std::unordered_map<int, Node> nodes;
    std::unordered_map<int, Edge> edges;
    int nextNodeId = 0;
    int nextEdgeId = 0;

public:
    Graph() = default;
    ~Graph() = default;
    virtual int addNode(float input[3])
    {
        int nodeId = nextNodeId++;
        auto node = Node();
        node.id = nodeId;
        node.position[0] = input[0];
        node.position[1] = input[1];
        node.position[2] = input[2];
        nodes.emplace(nodeId, node);
        return nodeId;
    }
    virtual int addEdge(int a, int b)
    {
        int edgeId = nextEdgeId++;
        edges.emplace(edgeId, Edge{a, b, edgeId});
        nodes[a].edges.push_back(edgeId);
        nodes[b].edges.push_back(edgeId);
        return edgeId;
    }
    void removeEdge(int edgeId)
    {
        auto it = edges.find(edgeId);
        if (it != edges.end())
        {
            int a = it->second.a;
            int b = it->second.b;
            auto &edgesA = nodes[a].edges;
            edgesA.erase(std::remove(edgesA.begin(), edgesA.end(), edgeId), edgesA.end());
            auto &edgesB = nodes[b].edges;
            edgesB.erase(std::remove(edgesB.begin(), edgesB.end(), edgeId), edgesB.end());
            edges.erase(it);
        }
    }
    int findEdge(int a, int b)
    {
        for (auto edgeId : nodes[a].edges)
        {
            Edge &edge = edges[edgeId];
            if ((edge.a == a && edge.b == b) || (edge.a == b && edge.b == a))
            {
                return edgeId;
            }
        }
        return -1;
    }
    void removeNode(int nodeId)
    {
        auto it = nodes.find(nodeId);
        if (it != nodes.end())
        {
            auto edgesCopy = it->second.edges; // コピーを作成
            for (int edgeId : edgesCopy)
            {
                removeEdge(edgeId);
            }
            nodes.erase(it);
        }
    }

public:
    const std::unordered_map<int, Node> &getNodes() const
    {
        return nodes;
    }
    const std::unordered_map<int, Edge> &getEdges() const
    {
        return edges;
    }
};

#endif // GRAPH_HPP