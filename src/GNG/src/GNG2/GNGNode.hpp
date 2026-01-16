#ifndef GNGNODE_HPP
#define GNGNODE_HPP
#include <vector>
#include "Point.hpp"
struct GNGNode
{
    std::vector<int> edges;
    Point position;
    int error;
    int last_updated;
    int id;
    int color;
};
#endif // GNGNODE_HPP