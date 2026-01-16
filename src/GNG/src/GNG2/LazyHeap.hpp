#ifndef LazyHeap_HPP
#define LazyHeap_HPP
#include <queue>
#include <list>
#include <cmath>
#include <algorithm>
#include <rclcpp/rclcpp.hpp>
#include "GNGNode.hpp"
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
#endif // LazyHeap_HPP