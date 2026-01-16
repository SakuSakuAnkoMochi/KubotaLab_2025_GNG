#ifndef GNG_HPP
#define GNG_HPP
#include <vector>
#include <unordered_map>
#include <functional>
#include "Grid.hpp"
#include <rclcpp/rclcpp.hpp>
#include "GNGNode.hpp"
#include "GNGEdge.hpp"
#include "LazyHeap.hpp"
#include "Point.hpp"

class GNG
{
private:
    std::unordered_map<int, GNGNode> nodes;
    std::unordered_map<int, GNGEdge> edges;
    LazyHeap lazyHeap{0.0005, 100};
    Grid<GNGNode> grid{0.5f, {-30, -20, -5}, 120, 80, 20}; // セルサイズ0.5、範囲(-30,-20,-5)から(30,20,5)
    int nextNodeId = 0;
    int nextEdgeId = 0;
    int count = 0;

public:
    GNG() = default;
    ~GNG() = default;
    void init()
    {
        nodes.clear();
        edges.clear();
        nextNodeId = 0;
        nextEdgeId = 0;
        count = 0;
        Point initial_pos{0.0f, 0.0f, 0.0f};
        int a = addNode(initial_pos);
        grid.insertNode(&nodes[a]);
        initial_pos.x = 1.0f;
        int b = addNode(initial_pos);
        grid.insertNode(&nodes[b]);
        addEdge(a, b);
    }
    // void selectWinNodes(GNGNode *&n1, int &n1_id, GNGNode *&n2, int &n2_id, const float input[3]);
    // void increaseError(GNGNode *n1, const float input[3]);
    // void updateNodesPosition(const float input[3], GNGNode *n1, int n1_id);
    // void updateEdges(GNGNode *n1, int n1_id,int n2_id);
    // void removeOldEdgesAndNodes(GNGNode *n1);
    // void addGNGNode();
    // void decreaseErrors();
    float distance(GNGNode *node, const Point input)
    {
        float dx = node->position.x - input.x;
        float dy = node->position.y - input.y;
        float dz = node->position.z - input.z;
        return dx * dx + dy * dy + dz * dz;
    }
    void update(const Point input)
    {
        count++;
        GNGNode *n1 = nullptr;
        GNGNode *n2 = nullptr;

        selectWinNodes(n1, n2, input);
        increaseError(n1, input);
        updateEdges(n1, n2);
        removeOldEdgesAndNodes(n1);
        updateNodesPosition(input, n1);
        addGNGNode();
        lazyHeap.increment_cycle();
        //printf("Node count: %zu\n", nodes.size());
    }

private:
    void selectWinNodes(GNGNode *&n1, GNGNode *&n2, const Point input)
    {
        grid.find_nearest(input, n1, n2);
        // for (auto &x : nodes)
        // {
        //     if (n2 == nullptr)
        //     {
        //         n2 = &x.second;
        //         continue;
        //     }
        //     if (n1 == nullptr)
        //     {
        //         if (distance(n2, input) < distance(&x.second, input))
        //         {
        //             n1 = &x.second;
        //         }
        //         else
        //         {
        //             n1 = n2;
        //             n2 = &x.second;
        //         }
        //         continue;
        //     }

        //     float d = distance(&x.second, input);
        //     if (d >= distance(n2, input))
        //     {
        //         continue;
        //     }
        //     if (d < distance(n1, input))
        //     {
        //         n2 = n1;
        //         n1 = &x.second;
        //     }
        //     else
        //     {
        //         n2 = &x.second;
        //     }
        // }
    }
    void increaseError(GNGNode *n1, const Point input)
    {
        n1->error += distance(n1, input);
        lazyHeap.update_or_insert(n1);
    }
    void updateEdges(GNGNode *n1, GNGNode *n2)
    {
        for (auto edgeId : n1->edges)
        {
            GNGEdge &edge = edges[edgeId];
            edge.ttl++;
        }
        if (findEdge(n1->id, n2->id) == -1)
        {
            addEdge(n1->id, n2->id);
        }
    }
    void removeOldEdgesAndNodes(GNGNode *n1)
    {
        std::vector<int> edgesToRemove;
        for (auto edgeId : n1->edges)
        {
            GNGEdge &edge = edges[edgeId];
            if (edge.ttl >= 300)
            {
                edgesToRemove.push_back(edgeId);
            }
        }
        for (int edgeId : edgesToRemove)
        {
            removeEdge(edgeId);
        }

        std::vector<int> nodesToRemove;
        for (auto nodeID : nodes)
        {
            GNGNode &node = nodeID.second;
            if (node.edges.size() == 0)
            {
                nodesToRemove.push_back(nodeID.first);
            }
        }
        for (int nodeId : nodesToRemove)
        {
            grid.removeNode(&nodes[nodeId]);
            removeNode(nodeId);
        }
    }
    void updateNodesPosition(const Point input, GNGNode *n1)
    {
        float η1 = 0.05f;
        float η2 = 0.03f;
        Point new_pos;
        new_pos.x = n1->position.x + η1 * (input.x - n1->position.x);
        new_pos.y = n1->position.y + η1 * (input.y - n1->position.y);
        new_pos.z = n1->position.z + η1 * (input.z - n1->position.z);
        grid.update(n1,new_pos);
        n1->position=new_pos;

        for (auto edgeId : n1->edges)
        {
            GNGEdge &edge = edges[edgeId];
            int otherId = (edge.a == n1->id) ? edge.b : edge.a;
            GNGNode &other = nodes[otherId];
            Point other_new_pos;
            other_new_pos.x = other.position.x + η2 * (input.x - other.position.x);
            other_new_pos.y = other.position.y + η2 * (input.y - other.position.y);
            other_new_pos.z = other.position.z + η2 * (input.z - other.position.z);
            grid.update(&other,other_new_pos);
            other.position = other_new_pos;
        }
    }
    void addGNGNode()
    {
        if (count % 200 == 0)
        {
            GNGNode *q1 = lazyHeap.get_largest_error_node();
            int max_error2 = -1;
            GNGNode *q2 = nullptr;
            for (auto edgeId : q1->edges)
            {
                GNGEdge &edge = edges[edgeId];
                int otherId = (edge.a == q1->id) ? edge.b : edge.a;
                GNGNode &other = nodes[otherId];
                if (other.error > max_error2)
                {
                    max_error2 = other.error;
                    q2 = &other;
                }
            }
            if (q1 && q2)
            {
                Point new_pos;
                new_pos.x = (q1->position.x + q2->position.x) / 2.0f;
                new_pos.y = (q1->position.y + q2->position.y) / 2.0f;
                new_pos.z = (q1->position.z + q2->position.z) / 2.0f;
                int r_id = addNode(new_pos);

                GNGNode *r = &nodes[r_id];
                removeEdge(findEdge(q1->id, q2->id));
                addEdge(q1->id, r_id);
                addEdge(q2->id, r_id);
                // error adjustments
                float alpha = 0.5f;
                q1->error *= (1 - alpha);
                q2->error *= (1 - alpha);
                r->error = 0.5f * (q1->error + q2->error);
                grid.insertNode(r);
                lazyHeap.update_or_insert(q1);
                lazyHeap.update_or_insert(q2);
                lazyHeap.update_or_insert(r);
            }
        }
    }

private:
    int addNode(Point input)
    {
        int nodeId = nextNodeId++;
        auto node = GNGNode();
        node.error = 0;
        node.position = input;
        node.id = nodeId;
        nodes.emplace(nodeId, node);
        return nodeId;
    }
    int addEdge(int a, int b)
    {
        int edgeId = nextEdgeId++;
        edges.emplace(edgeId, GNGEdge{a, b, 0, edgeId});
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
            GNGEdge &edge = edges[edgeId];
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
    const std::unordered_map<int, GNGNode> &getNodes() const
    {
        return nodes;
    }
    const std::unordered_map<int, GNGEdge> &getEdges() const
    {
        return edges;
    }
};

#endif // GNG_HPP