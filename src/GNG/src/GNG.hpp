#ifndef GNG_HPP
#define GNG_HPP
#include <vector>
#include <unordered_map>
#include <functional>
#include <rclcpp/rclcpp.hpp>
struct GNGNode
{
    std::vector<int> edges;
    float position[3];
    int error;
    int last_updated;
    int id;
};
struct GNGEdge
{
    int a;
    int b;
    int ttl;
    int id;
};

class GNG
{
private:
    std::unordered_map<int, GNGNode> nodes;
    std::unordered_map<int, GNGEdge> edges;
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
        float initial_pos[3] = {0.0f, 0.0f, 0.0f};
        int a = addNode(initial_pos);
        initial_pos[0] = 1.0f;
        int b = addNode(initial_pos);
        addEdge(a, b);
    }
    // void selectWinNodes(GNGNode *&n1, int &n1_id, GNGNode *&n2, int &n2_id, const float input[3]);
    // void increaseError(GNGNode *n1, const float input[3]);
    // void updateNodesPosition(const float input[3], GNGNode *n1, int n1_id);
    // void updateEdges(GNGNode *n1, int n1_id,int n2_id);
    // void removeOldEdgesAndNodes(GNGNode *n1);
    // void addGNGNode();
    // void decreaseErrors();
    float distance(GNGNode *node, const float input[3])
    {
        float dx = node->position[0] - input[0];
        float dy = node->position[1] - input[1];
        float dz = node->position[2] - input[2];
        return dx * dx + dy * dy + dz * dz;
    }
    void update(const float input[3])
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
        decreaseErrors();
    }

private:
    void selectWinNodes(GNGNode *&n1, GNGNode *&n2, const float input[3])
    {
        for (auto &x : nodes)
        {
            if (n2 == nullptr)
            {
                n2 = &x.second;
                continue;
            }
            if (n1 == nullptr)
            {
                if (distance(n2, input) < distance(&x.second, input))
                {
                    n1 = &x.second;
                }
                else
                {
                    n1 = n2;
                    n2 = &x.second;
                }
                continue;
            }

            float d = distance(&x.second, input);
            if (d >= distance(n2, input))
            {
                continue;
            }
            if (d < distance(n1, input))
            {
                n2 = n1;
                n1 = &x.second;
            }
            else
            {
                n2 = &x.second;
            }
        }
    }
    void increaseError(GNGNode *n1, const float input[3])
    {
        n1->error += distance(n1, input);
    }
    void updateEdges(GNGNode *n1, GNGNode *n2)
    {
        for (auto edgeId : n1->edges)
        {
            GNGEdge &edge = edges[edgeId];
            edge.ttl++;
        }
        if (findEdge(n1->id, n2->id) == false)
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
            if (edge.ttl >= 1000)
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
            removeNode(nodeId);
        }
    }
    void updateNodesPosition(const float input[3], GNGNode *n1)
    {
        float η1 = 0.05f;
        float η2 = 0.03f;
        n1->position[0] += η1 * (input[0] - n1->position[0]);
        n1->position[1] += η1 * (input[1] - n1->position[1]);
        n1->position[2] += η1 * (input[2] - n1->position[2]);

        for (auto edgeId : n1->edges)
        {
            GNGEdge &edge = edges[edgeId];
            int otherId = (edge.a == n1->id) ? edge.b : edge.a;
            GNGNode &other = nodes[otherId];
            other.position[0] += η2 * (input[0] - other.position[0]);
            other.position[1] += η2 * (input[1] - other.position[1]);
            other.position[2] += η2 * (input[2] - other.position[2]);
        }
    }
    void addGNGNode()
    {
        if (count % 100 == 0)
        {
            int max_error = -1;
            GNGNode *q1 = nullptr;
            int q1_id = -1;
            for (auto &x : nodes)
            {
                if (x.second.error > max_error)
                {
                    max_error = x.second.error;
                    q1 = &x.second;
                    q1_id = x.first;
                }
            }
            int max_error2 = -1;
            GNGNode *q2 = nullptr;
            int q2_id = -1;
            for (auto edgeId : q1->edges)
            {
                GNGEdge &edge = edges[edgeId];
                int otherId = (edge.a == q1_id) ? edge.b : edge.a;
                GNGNode &other = nodes[otherId];
                if (other.error > max_error2)
                {
                    max_error2 = other.error;
                    q2 = &other;
                    q2_id = otherId;
                }
            }
            if (q1 && q2)
            {
                float new_pos[3];
                new_pos[0] = (q1->position[0] + q2->position[0]) / 2.0f;
                new_pos[1] = (q1->position[1] + q2->position[1]) / 2.0f;
                new_pos[2] = (q1->position[2] + q2->position[2]) / 2.0f;
                int r_id = addNode(new_pos);

                GNGNode &r = nodes[r_id];
                removeEdge(findEdge(q1_id, q2_id));
                addEdge(q1_id, r_id);
                addEdge(q2_id, r_id);
                // error adjustments
                float alpha = 0.5f;
                q1->error *= (1 - alpha);
                q2->error *= (1 - alpha);
                r.error = 0.5f * (q1->error + q2->error);
            }
        }
    }
    void decreaseErrors()
    {
        float beta = 0.0005f;
        for (auto &x : nodes)
        {
            x.second.error *= (1 - beta);
        }
    }

private:
    int addNode(float input[3])
    {
        int nodeId = nextNodeId++;
        auto node = GNGNode();
        node.id = nodeId;
        node.error = 0;
        node.position[0] = input[0];
        node.position[1] = input[1];
        node.position[2] = input[2];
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