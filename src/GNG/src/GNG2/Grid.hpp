#ifndef GRID_HPP
#define GRID_HPP
#include <vector>
#include <list>
#include <concepts>
#include "Point.hpp"
//gridがやること
//3D空間を管理する

//ノードの位置に基づいてセルのインデックスを計算する
//bool CalculateCellIndices(const float position[3], int &x, int &y, int &z)

//セルにノードを挿入・削除・更新する
//void insertNode(T* node) ノードをグリッドに挿入する
//void removeNode(T* node) ノードをグリッドから削除する
//void update(T* node, float new_x, float new_y, float new_z) ノードの位置を更新する

//指定された位置に最も近いノードを効率的に見つける
//void find_nearest(const float target[3], T*& nearest, T*& second_nearest)
template <typename T>
requires requires(T a) {
    { a.position } -> std::convertible_to<Point>;
}
class Grid
{
    std::vector<std::vector<std::vector<std::list<T *>>>> cells;
    float cell_size;
    Point origin;
    int x_size, y_size, z_size;

public:
    Grid(float cell_size, Point origin, int x_size, int y_size, int z_size)
        : cell_size(cell_size), origin(origin), x_size(x_size), y_size(y_size), z_size(z_size)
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
    void update(T *node, Point new_position)
    {
        int old_px, old_py, old_pz;
        if (!CalculateCellIndices(node->position, old_px, old_py, old_pz))
            return;

        int new_px, new_py, new_pz;
        CalculateCellIndices(new_position, new_px, new_py, new_pz);
        // セルが変わる場合のみリストを移動
        if (old_px != new_px || old_py != new_py || old_pz != new_pz)
        {
            cells[old_px][old_py][old_pz].remove(node);    // 古いセルから削除
            cells[new_px][new_py][new_pz].push_back(node); // 新しいセルへ挿入
        }

        // node->position.x = new_position.x;
        // node->position.y = new_position.y;
        // node->position.z = new_position.z;

        // // ノード密度をチェックし、必要ならグリッドを再構築 [1]
        // if (static_cast<double>(node_count) / (grid_w * grid_h) > ht) {
        //     rebuild();
        // }
    }
    void find_nearest(const Point target, T *&nearest, T *&second_nearest)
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
        // printf("Starting search at cell (%d, %d, %d)\n", px, py, pz);
        for (int r = 0; r <= std::max({x_size, y_size, z_size}); ++r)
        {
            // printf("Searching in radius %d\n", r);
            for (int dx = -r; dx <= r; ++dx)
            {
                for (int dy = -r; dy <= r; ++dy)
                {
                    // printf("Checking cell offset (%d, %d)\n", dx, dy);
                    for (int dz = -r; dz <= r; ++dz)
                    {
                        int nx = px + dx;
                        int ny = py + dy;
                        int nz = pz + dz;
                        if (nx < 0 || nx >= x_size || ny < 0 || ny >= y_size || nz < 0 || nz >= z_size)
                        {
                            continue; // グリッド外はスキップ
                        }
                        if (std::abs(dx) < r && std::abs(dy) < r && std::abs(dz) < r)
                        {
                            continue; // 既に探索済みのセルはスキップ
                        }
                        for (auto node : cells[nx][ny][nz])
                        {
                            // printf("Checking node at (%f, %f, %f)\n", node->position.x, node->position.y, node->position.z);
                            float dx = node->position.x - target.x;
                            float dy = node->position.y - target.y;
                            float dz = node->position.z - target.z;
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
            // printf("After radius %d: nearest distance squared = %f, second nearest distance squared = %f\n", r, min_dist_sq, second_min_dist_sq);
            if (nearest != nullptr && second_nearest != nullptr)
            {
                // printf("Nearest node found at (%f, %f, %f) with distance %f\n", nearest->position.x, nearest->position.y, nearest->position.z, std::sqrt(min_dist_sq));
                return; // 最も近いノードが見つかったら探索終了
            }
        }
        printf("Search finished. found: %s, %s\n", 
    nearest ? "Nearest OK" : "Nearest NULL", 
    second_nearest ? "Second OK" : "Second NULL");
        printf("error\n");
    }

    // 3. 負の値や範囲外をガードする計算関数
    bool CalculateCellIndices(const Point position, int &x, int &y, int &z)
    {
        x = static_cast<int>((position.x - origin.x) / cell_size);
        y = static_cast<int>((position.y - origin.y) / cell_size);
        z = static_cast<int>((position.z - origin.z) / cell_size);
        // printf("Calculated cell indices: (%d, %d, %d)\n", x, y, z);
        if (x < 0 || x >= x_size || y < 0 || y >= y_size || z < 0 || z >= z_size)
        {
            return false; // 範囲外ならfalseを返す
        }
        return true;
    }

    void insertNode(T *node)
    {
        int x, y, z;
        CalculateCellIndices(node->position,  x, y, z);
        cells[x][y][z].push_back(node);
    }
    void removeNode(T *node)
    {
        int x, y, z;
        CalculateCellIndices(node->position, x, y, z);
        cells[x][y][z].remove(node);
    }
};
#endif // GRID_HPP