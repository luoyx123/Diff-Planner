#include "path_searching/dyn_a_star.h"

#include <chrono>

using namespace std;
using namespace Eigen;

AStar::~AStar()
{
    for (int i = 0; i < POOL_SIZE_(0); i++)
        for (int j = 0; j < POOL_SIZE_(1); j++)
            for (int k = 0; k < POOL_SIZE_(2); k++)
                delete GridNodeMap_[i][j][k];
}

void AStar::initGridMap(GridMap::Ptr occ_map, const Eigen::Vector3i pool_size)
{
    POOL_SIZE_ = pool_size;
    CENTER_IDX_ = pool_size / 2;

    GridNodeMap_ = new GridNodePtr **[POOL_SIZE_(0)];
    for (int i = 0; i < POOL_SIZE_(0); i++)
    {
        GridNodeMap_[i] = new GridNodePtr *[POOL_SIZE_(1)];
        for (int j = 0; j < POOL_SIZE_(1); j++)
        {
            GridNodeMap_[i][j] = new GridNodePtr[POOL_SIZE_(2)];
            for (int k = 0; k < POOL_SIZE_(2); k++)
            {
                GridNodeMap_[i][j][k] = new GridNode;
            }
        }
    }

    grid_map_ = occ_map;
}

void AStar::setTerrainStepLimits(double max_step_up_height, double max_step_down_height)
{
    max_step_up_height_ = std::max(0.0, max_step_up_height);
    max_step_down_height_ = std::max(0.0, max_step_down_height);
}

double AStar::getDiagHeu(GridNodePtr node1, GridNodePtr node2)
{
    double dx = abs(node1->index(0) - node2->index(0));
    double dy = abs(node1->index(1) - node2->index(1));
    double dz = abs(node1->index(2) - node2->index(2));

    double h = 0.0;
    int diag = min(min(dx, dy), dz);
    dx -= diag;
    dy -= diag;
    dz -= diag;

    if (dx == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dy, dz) + 1.0 * abs(dy - dz);
    }
    if (dy == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dx, dz) + 1.0 * abs(dx - dz);
    }
    if (dz == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dx, dy) + 1.0 * abs(dx - dy);
    }
    return h;
}

double AStar::getManhHeu(GridNodePtr node1, GridNodePtr node2)
{
    double dx = abs(node1->index(0) - node2->index(0));
    double dy = abs(node1->index(1) - node2->index(1));
    double dz = abs(node1->index(2) - node2->index(2));

    return dx + dy + dz;
}

double AStar::getEuclHeu(GridNodePtr node1, GridNodePtr node2)
{
    return (node2->index - node1->index).norm();
}

vector<GridNodePtr> AStar::retrievePath(GridNodePtr current)
{
    vector<GridNodePtr> path;
    path.push_back(current);

    while (current->cameFrom != NULL)
    {
        current = current->cameFrom;
        path.push_back(current);
    }

    return path;
}

bool AStar::ConvertToIndexAndAdjustStartEndPoints(Vector3d start_pt, Vector3d end_pt, Vector3i &start_idx, Vector3i &end_idx)
{
    if (!Coord2Index(start_pt, start_idx) || !Coord2Index(end_pt, end_idx))
        return false;

    int occ;
    if (checkOccupancy(Index2Coord(start_idx)))
    {
        // If start is inside inflated occupancy, move it toward the goal until
        // it leaves inflated cells. Moving away from goal can create large loops.
        int guard = 0;
        do
        {
            const Eigen::Vector3d dir = (end_pt - start_pt);
            if (dir.squaredNorm() < 1e-8)
            {
                return false;
            }
            start_pt = dir.normalized() * step_size_ + start_pt;
            // cout << "start_pt=" << start_pt.transpose() << endl;
            if (!Coord2Index(start_pt, start_idx))
            {
                return false;
            }

            occ = checkOccupancy(Index2Coord(start_idx));
            if (occ == -1)
            {
                RCLCPP_WARN(rclcpp::get_logger("AStar"), "[Astar] Start point outside the map region.");
                return false;
            }
            guard++;
            if (guard > 200)
            {
                RCLCPP_WARN(rclcpp::get_logger("AStar"), "[Astar] Failed to adjust start point out of inflated occupancy.");
                return false;
            }
        } while (occ);
    }

    if (checkOccupancy(Index2Coord(end_idx)))
    {
        // Same logic for end point: move it toward start to avoid unnecessary detours.
        int guard = 0;
        do
        {
            const Eigen::Vector3d dir = (start_pt - end_pt);
            if (dir.squaredNorm() < 1e-8)
            {
                return false;
            }
            end_pt = dir.normalized() * step_size_ + end_pt;
            // cout << "end_pt=" << end_pt.transpose() << endl;
            if (!Coord2Index(end_pt, end_idx))
            {
                return false;
            }

            occ = checkOccupancy(Index2Coord(end_idx));
            if (occ == -1)
            {
                RCLCPP_WARN(rclcpp::get_logger("AStar"), "[Astar] End point outside the map region.");
                return false;
            }
            guard++;
            if (guard > 200)
            {
                RCLCPP_WARN(rclcpp::get_logger("AStar"), "[Astar] Failed to adjust end point out of inflated occupancy.");
                return false;
            }
        } while (checkOccupancy(Index2Coord(end_idx)));
    }

    return true;
}

ASTAR_RET AStar::AstarSearch(const double step_size, Vector3d start_pt, Vector3d end_pt)
{
    const auto time_1 = std::chrono::steady_clock::now();
    ++rounds_;

    // =======================================================
    // [2.5D 魔改] 第 1 步：强制拍扁起止点，锁定 2D 搜索平面
    // =======================================================
    start_pt(2) = 0.0;
    end_pt(2) = 0.0;

    step_size_ = step_size;
    inv_step_size_ = 1 / step_size;
    center_ = (start_pt + end_pt) / 2; // 此时 center_ 的 Z 也必然是 0.0

    Vector3i start_idx, end_idx;
    if (!ConvertToIndexAndAdjustStartEndPoints(start_pt, end_pt, start_idx, end_idx))
    {
        RCLCPP_ERROR(rclcpp::get_logger("AStar"), "Unable to handle the initial or end point, force return!");
        return ASTAR_RET::INIT_ERR;
    }

    // if ( start_pt(0) > -1 && start_pt(0) < 0 )
    //     cout << "start_pt=" << start_pt.transpose() << " end_pt=" << end_pt.transpose() << endl;

    GridNodePtr startPtr = GridNodeMap_[start_idx(0)][start_idx(1)][start_idx(2)];
    GridNodePtr endPtr = GridNodeMap_[end_idx(0)][end_idx(1)][end_idx(2)];

    std::priority_queue<GridNodePtr, std::vector<GridNodePtr>, NodeComparator> empty;
    openSet_.swap(empty);

    GridNodePtr neighborPtr = NULL;
    GridNodePtr current = NULL;

    endPtr->index = end_idx;

    startPtr->index = start_idx;
    startPtr->rounds = rounds_;
    startPtr->gScore = 0;
    startPtr->fScore = getHeu(startPtr, endPtr);
    startPtr->state = GridNode::OPENSET; //put start node in open set
    startPtr->cameFrom = NULL;
    openSet_.push(startPtr); //put start in open set

    double tentative_gScore;

    int num_iter = 0;
    while (!openSet_.empty())
    {
        num_iter++;
        current = openSet_.top();
        openSet_.pop();

        // Skip stale entries caused by re-inserting improved nodes.
        if (current->state == GridNode::CLOSEDSET)
        {
            continue;
        }

        // if ( num_iter < 10000 )
        //     cout << "current=" << current->index.transpose() << endl;

        if (current->index(0) == endPtr->index(0) && current->index(1) == endPtr->index(1) && current->index(2) == endPtr->index(2))
        {
            // ros::Time time_2 = ros::Time::now();
            // printf("\033[34mA star iter:%d, time:%.3f\033[0m\n",num_iter, (time_2 - time_1).toSec()*1000);
            // if((time_2 - time_1).toSec() > 0.1)
            //     ROS_WARN("Time consume in A star path finding is %f", (time_2 - time_1).toSec() );
            gridPath_ = retrievePath(current);
            return ASTAR_RET::SUCCESS;
        }
        current->state = GridNode::CLOSEDSET; //move current node from open set to closed set.

        for (int dx = -1; dx <= 1; dx++)
            for (int dy = -1; dy <= 1; dy++)
            {
                int dz = 0;
                if (dx == 0 && dy == 0)
                    continue;
                
                Vector3i neighborIdx;
                neighborIdx(0) = (current->index)(0) + dx;
                neighborIdx(1) = (current->index)(1) + dy;
                neighborIdx(2) = (current->index)(2) + dz;

                if (neighborIdx(0) < 1 || neighborIdx(0) >= POOL_SIZE_(0) - 1 || neighborIdx(1) < 1 || neighborIdx(1) >= POOL_SIZE_(1) - 1 || neighborIdx(2) < 1 || neighborIdx(2) >= POOL_SIZE_(2) - 1)
                {
                    continue;
                }

                neighborPtr = GridNodeMap_[neighborIdx(0)][neighborIdx(1)][neighborIdx(2)];
                neighborPtr->index = neighborIdx;

                bool flag_explored = neighborPtr->rounds == rounds_;

                if (flag_explored && neighborPtr->state == GridNode::CLOSEDSET)
                {
                    continue; //in closed set.
                }

                neighborPtr->rounds = rounds_;

                // =======================================================
                // [2.5D 魔改] 第 3 步：地形高程梯度审查 (台阶与悬崖拒止)
                // =======================================================
                Vector3d current_pos = Index2Coord(current->index);
                Vector3d neighbor_pos = Index2Coord(neighborIdx);
                
                double current_z = grid_map_->getElevation(current_pos(0), current_pos(1));
                double neighbor_z = grid_map_->getElevation(neighbor_pos(0), neighbor_pos(1));

                if (current_z != UNKNOWN_HEIGHT && neighbor_z != UNKNOWN_HEIGHT) {
                    const double dz_height = neighbor_z - current_z;
                    if (dz_height > max_step_up_height_ || dz_height < -max_step_down_height_) {
                        continue; // 物理拒止：上台阶过高或下台阶/下坎过深
                    }
                }

                if (checkOccupancy(neighbor_pos))
                {
                    continue;
                }

                double static_cost = sqrt(dx * dx + dy * dy + dz * dz);
                tentative_gScore = current->gScore + static_cost;

                if (!flag_explored)
                {
                    //discover a new node
                    neighborPtr->state = GridNode::OPENSET;
                    neighborPtr->cameFrom = current;
                    neighborPtr->gScore = tentative_gScore;
                    neighborPtr->fScore = tentative_gScore + getHeu(neighborPtr, endPtr);
                    openSet_.push(neighborPtr); //put neighbor in open set and record it.
                }
                else if (tentative_gScore < neighborPtr->gScore)
                { //in open set and need update
                    neighborPtr->cameFrom = current;
                    neighborPtr->gScore = tentative_gScore;
                    neighborPtr->fScore = tentative_gScore + getHeu(neighborPtr, endPtr);
                    // std::priority_queue has no decrease-key; push again with updated score.
                    openSet_.push(neighborPtr);
                }
            }
        const auto time_2 = std::chrono::steady_clock::now();
        const double elapsed = std::chrono::duration<double>(time_2 - time_1).count();
        if (elapsed > 0.2)
        {
            RCLCPP_WARN(rclcpp::get_logger("AStar"), "Failed in A star path searching !!! 0.2 seconds time limit exceeded.");
            return ASTAR_RET::SEARCH_ERR;
        }
    }

    const auto time_2 = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(time_2 - time_1).count();

    if (elapsed > 0.1)
        RCLCPP_WARN(rclcpp::get_logger("AStar"), "Time consume in A star path finding is %.3fs, iter=%d", elapsed, num_iter);

    return ASTAR_RET::SEARCH_ERR;
}

vector<Vector3d> AStar::getPath()
{
    vector<Vector3d> path;

    for (auto ptr : gridPath_)
    {
        Vector3d pt = Index2Coord(ptr->index);
        // =======================================================
        // [2.5D 魔改] 确保输出给 MINCO 的引导点 Z 坐标绝对为 0
        // =======================================================
        pt(2) = 0.0;
        path.push_back(pt);
    }

    reverse(path.begin(), path.end());
    return path;
}
