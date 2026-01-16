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
    int color;
};
struct GNGEdge
{
    int a;
    int b;
    int ttl;
    int id;
};
// ヒープ内での比較用関数（誤差が大きい順）
struct CompareNode
{
    bool operator()(GNGNode *a, GNGNode *b)
    {
        return a->error < b->error;
    }
};
class LazyHeap
{
private:
    std::priority_queue<GNGNode *, std::vector<GNGNode *>, CompareNode> heap;
    std::list<GNGNode *> L; // 一時リスト L [1]
    double beta;            // 減衰率 [9]
    int lambda;             // 成長ステップ間隔 [5]
    int current_cycle;      // グローバルサイクルカウンター c

    // 誤差を最新の状態に修正する数式 (Eq. 10相当) [6, 10]
    void fix_error(GNGNode *n)
    {
        if (n->last_updated < current_cycle)
        {
            int diff = current_cycle - n->last_updated;
            n->error *= std::pow(beta, lambda * diff); // 定期的な減衰を反映
            n->last_updated = current_cycle;
        }
    }

public:
    LazyHeap(double b, int l) : beta(b), lambda(l), current_cycle(0) {}

    void increment_cycle() { current_cycle++; }

    // 挿入・更新の保留 [1]
    void update_or_insert(GNGNode *n)
    {
        // ヒープの再構築を避け、リストに追加するだけ
        L.push_back(n);
    }

    // 必要になった瞬間に整理する top 操作 [4]
    GNGNode *get_largest_error_node()
    {
        // 1. リスト L の内容をヒープに一括反映
        for (GNGNode *n : L)
        {
            // 更新前にその時点の最新状態にする（必要に応じて）
            // 実際の実装ではここでヒープ内の既存位置からの削除が必要な場合もある
            heap.push(n);
        }
        L.clear();

        // 2. 頂点ノードの再検証
        while (!heap.empty())
        {
            GNGNode *top_node = heap.top();

            // サイクルが最新なら、それが最大エラーノード [4, 8]
            if (top_node->last_updated == current_cycle)
            {
                return top_node;
            }

            // 古い場合は修正してヒープを再調整 [4]
            heap.pop();
            fix_error(top_node);
            heap.push(top_node);
        }
        return nullptr;
    }
};

class Grid
{
    std::vector<std::vector<std::vector<std::list<GNGNode *>>>> cells;
    float cell_size;
    float origin_x, origin_y, origin_z;
    int x_size, y_size, z_size;

public:
    Grid(float cell_size, float ox, float oy, float oz, int x_size, int y_size, int z_size)
        : cell_size(cell_size), origin_x(ox), origin_y(oy), origin_z(oz), x_size(x_size), y_size(y_size), z_size(z_size)
    {
        cells.resize(x_size);
        for (int i = 0; i < x_size; ++i)
        {
            cells[i].resize(y_size);
            for (int j = 0; j < y_size; ++j)
            {
                cells[i][j].resize(z_size);
            }
        }
    }
    void update(GNGNode *node, float new_x, float new_y, float new_z)
    {
        int old_px, old_py, old_pz;
        if (!CalculateCellIndices(node->position, old_px, old_py, old_pz))
            return;

        int new_px, new_py, new_pz;
        float position[3] = {new_x, new_y, new_z};
        CalculateCellIndices(position, new_px, new_py, new_pz);
        if(new_px==30&&new_py==20&&new_pz==5)
        {
            node->color=1;
        }
        else
        {
            node->color=0;
        }
        // セルが変わる場合のみリストを移動
        if (old_px != new_px || old_py != new_py || old_pz != new_pz)
        {
            cells[old_px][old_py][old_pz].remove(node);    // 古いセルから削除
            cells[new_px][new_py][new_pz].push_back(node); // 新しいセルへ挿入
        }

        // node->x = new_x;
        // node->y = new_y;

        // // ノード密度をチェックし、必要ならグリッドを再構築 [1]
        // if (static_cast<double>(node_count) / (grid_w * grid_h) > ht) {
        //     rebuild();
        // }
    }
    void find_nearest(const float target[3], GNGNode *&nearest, GNGNode *&second_nearest)
    {
        int px, py, pz;
        if (!CalculateCellIndices(target, px, py, pz))
        {
            // ターゲット自体がグリッド外の場合は、最も近い境界のセルから探索を開始するようにクランプ
            px = std::clamp(px, 0, x_size - 1);
            py = std::clamp(py, 0, y_size - 1);
            pz = std::clamp(pz, 0, z_size - 1);
        }

        nearest = nullptr;
        second_nearest = nullptr;
        float min_dist_sq = std::numeric_limits<float>::max();
        float second_min_dist_sq = std::numeric_limits<float>::max();
        //printf("Starting search at cell (%d, %d, %d)\n", px, py, pz);
        for (int r = 0; r <= std::max({x_size, y_size, z_size}); ++r)
        {
            //printf("Searching in radius %d\n", r);
            for (int dx = -r; dx <= r; ++dx)
            {
                for (int dy = -r; dy <= r; ++dy)
                {
                    //printf("Checking cell offset (%d, %d)\n", dx, dy);
                    for (int dz = -r; dz <= r; ++dz)
                    {
                        int nx = px + dx;
                        int ny = py + dy;
                        int nz = pz + dz;
                        if (nx < 0 || nx >= x_size || ny < 0 || ny >= y_size || nz < 0 || nz >= z_size)
                        {
                            continue; // グリッド外はスキップ
                        }
                        if(std::abs(dx) < r && std::abs(dy) < r && std::abs(dz) < r)
                        {
                            continue; // 既に探索済みのセルはスキップ
                        }
                        for (auto node : cells[nx][ny][nz])
                        {
                            //printf("Checking node at (%f, %f, %f)\n", node->position[0], node->position[1], node->position[2]);
                            float dx = node->position[0] - target[0];
                            float dy = node->position[1] - target[1];
                            float dz = node->position[2] - target[2];
                            float dist_sq = dx * dx + dy * dy + dz * dz;
                            if (dist_sq < min_dist_sq)
                            {
                                second_min_dist_sq = min_dist_sq;
                                second_nearest = nearest;
                                min_dist_sq = dist_sq;
                                nearest = node;
                            }
                            else if (dist_sq < second_min_dist_sq && node != nearest)
                            {
                                second_min_dist_sq = dist_sq;
                                second_nearest = node;
                            }
                        }
                    }
                }
            }
            //printf("After radius %d: nearest distance squared = %f, second nearest distance squared = %f\n", r, min_dist_sq, second_min_dist_sq);
            if (nearest != nullptr&& second_nearest != nullptr)
            {
                //printf("Nearest node found at (%f, %f, %f) with distance %f\n", nearest->position[0], nearest->position[1], nearest->position[2], std::sqrt(min_dist_sq));
                break; // 最も近いノードが見つかったら探索終了
            }
        }
        printf("error");
    }

        // 3. 負の値や範囲外をガードする計算関数
        bool CalculateCellIndices(const float position[3], int &x, int &y, int &z)
        {
            x = static_cast<int>((position[0] - origin_x) / cell_size);
            y = static_cast<int>((position[1] - origin_y) / cell_size);
            z = static_cast<int>((position[2] - origin_z) / cell_size);
            //printf("Calculated cell indices: (%d, %d, %d)\n", x, y, z);
            if (x < 0 || x >= x_size || y < 0 || y >= y_size || z < 0 || z >= z_size)
            {
                return false; // 範囲外ならfalseを返す
            }
            return true;
        }

        void insertNode(GNGNode * node)
        {
            int x, y, z;
            CalculateCellIndices(node->position, x, y, z);
            if(x==30&&y==20&&z==5)
            {
                node->color=1;
            }
            cells[x][y][z].push_back(node);
        }
        void removeNode(GNGNode * node)
        {
            int x, y, z;
            CalculateCellIndices(node->position, x, y, z);
            cells[x][y][z].remove(node);
        }
    };
    class GNG
    {
    private:
        std::unordered_map<int, GNGNode> nodes;
        std::unordered_map<int, GNGEdge> edges;
        LazyHeap lazyHeap{0.0005, 100};
        Grid grid{0.5f, -30, -20, -5, 120, 80, 20}; // セルサイズ0.5、範囲(-30,-20,-5)から(30,20,5)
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
            grid.insertNode(&nodes[a]);
            initial_pos[0] = 1.0f;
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
            lazyHeap.increment_cycle();
        }

    private:
        void selectWinNodes(GNGNode *&n1, GNGNode *&n2, const float input[3])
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
        void increaseError(GNGNode *n1, const float input[3])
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
                if (edge.ttl >= 200)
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
        void updateNodesPosition(const float input[3], GNGNode *n1)
        {
            float η1 = 0.05f;
            float η2 = 0.03f;
            grid.update(n1,
                        n1->position[0] + η1 * (input[0] - n1->position[0]),
                        n1->position[1] + η1 * (input[1] - n1->position[1]),
                        n1->position[2] + η1 * (input[2] - n1->position[2]));
            n1->position[0] += η1 * (input[0] - n1->position[0]);
            n1->position[1] += η1 * (input[1] - n1->position[1]);
            n1->position[2] += η1 * (input[2] - n1->position[2]);

            for (auto edgeId : n1->edges)
            {
                GNGEdge &edge = edges[edgeId];
                int otherId = (edge.a == n1->id) ? edge.b : edge.a;
                GNGNode &other = nodes[otherId];
                grid.update(&other,
                            other.position[0] + η2 * (input[0] - other.position[0]),
                            other.position[1] + η2 * (input[1] - other.position[1]),
                            other.position[2] + η2 * (input[2] - other.position[2]));
                other.position[0] += η2 * (input[0] - other.position[0]);
                other.position[1] += η2 * (input[1] - other.position[1]);
                other.position[2] += η2 * (input[2] - other.position[2]);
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
                    float new_pos[3];
                    new_pos[0] = (q1->position[0] + q2->position[0]) / 2.0f;
                    new_pos[1] = (q1->position[1] + q2->position[1]) / 2.0f;
                    new_pos[2] = (q1->position[2] + q2->position[2]) / 2.0f;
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
        int addNode(float input[3])
        {
            int nodeId = nextNodeId++;
            auto node = GNGNode();
            node.error = 0;
            node.position[0] = input[0];
            node.position[1] = input[1];
            node.position[2] = input[2];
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